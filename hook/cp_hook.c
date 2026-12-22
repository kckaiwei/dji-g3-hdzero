// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * cp_hook.c — Volatile Sparrow2 CP (624 MHz Cortex-M7) offload hook for OpenOFDM
 * 30.72 MS/s -> 27.00 MS/s polyphase resampling + IQ44 packing.
 *
 * Loaded into free CP ITCM (0x0006e500, 6,912 B) by view/load.c via a 1-word branch patch in CP
 * FreeRTOS Idle (0x00004118). 100% volatile RAM; exiting open_ofdm reloads stock firmware.
 */
#include "../gen/tg_open_ofdm_contract.h"
#include <stdint.h>
#include <stddef.h>
#include "cp_offload.h"
#include "ap_mrc4.h"
#define CP_OFDM27_NEED_S8
#define CP_OFDM27_HOT __attribute__((aligned(8)))
#include "cp_ofdm27.h"
#ifdef HOOK_PAIR
#include "ap_pair.h"
#endif

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define SCB_DCCISW    0xe000ef74u
#define MPU_RNR       0xe000ed98u
#define MPU_RBAR      0xe000ed9cu
#define MPU_RASR      0xe000eda0u
#define COREDEBUG_DEM 0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

static cp_ofdm27_t g_ofdm27 __attribute__((aligned(32)));
#if TG_CP_LAYOUT != 2 && !defined(HOOK_PAIR)
static uint32_t   g_cp_tile[304] __attribute__((aligned(32)));
#endif

/* Clean+invalidate entire 8 KiB L1D (64 sets x 4 ways = 256 ops) */
static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_dcache_flush_all(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
#if TG_CP_LAYOUT == 2
    /* The cache's real size (CCSIDR), not the Goggles 3's 4 ways x 64 sets: lines left out kept old samples */
    REG32(0xe000ed84u) = 0u;                        /* CSSELR: L1 data */
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
    const uint32_t id   = REG32(0xe000ed80u);       /* CCSIDR */
    const uint32_t sets = ((id >> 13) & 0x7fffu) + 1u, ways = ((id >> 3) & 0x3ffu) + 1u, ls = (id & 7u) + 4u;
    const uint32_t wsh  = ways > 1u ? (uint32_t)__builtin_clz(ways - 1u) : 0u;
    ((volatile uint32_t *)(uintptr_t)CP_CTRL_ADDR)[0x38 / 4] = id;  /* rsv_cp[8], for the log */
    for (uint32_t w = 0u; w < ways; w++)
        for (uint32_t s = 0u; s < sets; s++)
            REG32(SCB_DCCISW) = (w << wsh) | (s << ls);
#else
    for (uint32_t w = 0u; w < 4u; w++)
        for (uint32_t s = 0u; s < 64u; s++)
            REG32(SCB_DCCISW) = (w << 30) | (s << 5);
#endif
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_mpu_r10_set(int enable)
{
    REG32(MPU_RNR) = 10u;
    if (enable) {
        REG32(MPU_RBAR) = 0x73200000u | 0x10u | 10u;
        REG32(MPU_RASR) = 0x13028329u;  /* 2 MiB, SRD=0x83 -> caches ONLY 0x73280000..0x733bffff */
    } else {
        REG32(MPU_RASR) = 0u;
    }
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

#if TG_CP_LAYOUT == 2
/* Its own stack, not the radio firmware's idle task's, which this loop and the interrupts' frames had to share */
static uint32_t g_cp_stack[704] __attribute__((aligned(8), section(".cp_stack"), used));  /* not in .bss: not cleared under itself */
#endif

static __attribute__((noinline)) CP_OFDM27_OPT_SIZE void cp_init_mpu_dwt(void)
{
    cp_dcache_flush_all();
    cp_mpu_r10_set(0);

    /* R12: 0x61180000..0x611fffff (512 KiB) -> L1 D-Cached Write-Back No-WA (CP .bss + CP_OUT_ADDR) */
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x61180000u | 0x10u | 12u;
    REG32(MPU_RASR) = 0x03030025u;

    /* R13 (overrides R12): 0x611ff000..0x611fffff (4 KiB cp_ctrl_t) -> Strictly Non-Cacheable */
    REG32(MPU_RNR)  = 13u;
    REG32(MPU_RBAR) = (CP_CTRL_ADDR & ~0xfffu) | 0x10u | 13u;
    REG32(MPU_RASR) = 0x13080017u;

    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    REG32(COREDEBUG_DEM) |= (1u << 24);
    REG32(DWT_LAR)        = 0xc5acce55u;
    REG32(DWT_CTRL)      |= 1u;
}

#if TG_CP_LAYOUT == 2
/* A fault recorder, without writing the stock vector table (writing it stopped the core, 17:57 and 18:03): the table is
 * copied to the control page, VTOR points there, and the fault entries (3 hard, 4 memory, 5 bus, 6 usage) go to
 * cp_fault_h, which notes the first fault and then runs the stock handler. Done at the first job; cpmode bit 2 skips it.
 * The record, at the page +0xe00: [0] 0xfa000000 | exception (0: no fault), [1] CFSR, [2] HFSR, [3] PC, [4] LR,
 * [5] BFAR, [6] MMFAR, [7] SP of the frame, [8] xPSR, [9] faults, [10] the stock VTOR (0: not moved), [11] the new */
#define CP_FLT          ((volatile uint32_t *)(CP_CTRL_ADDR + 0xe00u))
#define CP_VT           ((volatile uint32_t *)(CP_CTRL_ADDR + 0x800u))
static uint32_t g_vt_old;

static __attribute__((noinline, used)) uint32_t cp_fault_c(const uint32_t *sf, uint32_t ipsr)
{
    volatile uint32_t *const f = CP_FLT;
    const uint32_t n = f[9];
    if (n == 0u) {
        f[1] = REG32(0xe000ed28u); f[2] = REG32(0xe000ed2cu);
        f[3] = sf[6]; f[4] = sf[5]; f[5] = REG32(0xe000ed38u); f[6] = REG32(0xe000ed34u);
        f[7] = (uint32_t)(uintptr_t)sf; f[8] = sf[7];
        f[0] = 0xfa000000u | (ipsr & 0x1ffu);
    }
    f[9] = n + 1u;
    return ((volatile const uint32_t *)(uintptr_t)g_vt_old)[ipsr & 0xffu];
}

__attribute__((naked, used)) static void cp_fault_h(void)
{
    __asm__ volatile("tst lr, #4\n\t"
                     "ite eq\n\t"
                     "mrseq r0, msp\n\t"
                     "mrsne r0, psp\n\t"
                     "push {r4, lr}\n\t"
                     "mrs r1, ipsr\n\t"
                     "bl cp_fault_c\n\t"
                     "mov r12, r0\n\t"
                     "pop {r4, lr}\n\t"
                     "bx r12");
}

/* Every other entry too, to see whether the core still takes interrupts when its loop stands still, and where it was
 * when one came (2026-12-20: no fault, yet it stops). Page +0xc00 + 4 * exception number (0..63): how often it was
 * entered; +0xe30 all, +0xe34 xPSR of the interrupted code, +0xe40..0xe5c the last four: exception, PC */
#define CP_IRQ_CNT ((volatile uint32_t *)(CP_CTRL_ADDR + 0xc00u))
static __attribute__((noinline, used)) uint32_t cp_irq_c(const uint32_t *sf, uint32_t ipsr)
{
    volatile uint32_t *const f = CP_FLT;
    const uint32_t i = ipsr & 0x1ffu, n = f[12] + 1u;
    if (i < 64u) CP_IRQ_CNT[i]++;
    f[12] = n;
    f[13] = sf[7];
    f[16u + (n & 3u) * 2u] = i;
    f[17u + (n & 3u) * 2u] = sf[6];
    return ((volatile const uint32_t *)(uintptr_t)g_vt_old)[i & 0xffu];
}

__attribute__((naked, used)) static void cp_irq_h(void)
{
    __asm__ volatile("tst lr, #4\n\t"
                     "ite eq\n\t"
                     "mrseq r0, msp\n\t"
                     "mrsne r0, psp\n\t"
                     "push {r4, lr}\n\t"
                     "mrs r1, ipsr\n\t"
                     "bl cp_irq_c\n\t"
                     "mov r12, r0\n\t"
                     "pop {r4, lr}\n\t"
                     "bx r12");
}

static void cp_vt_relocate(void)
{
    uint32_t pm;
    const uint32_t old = REG32(0xe000ed08u);
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(pm) :: "memory");
    for (uint32_t i = 0u; i < 256u; i++) CP_VT[i] = ((volatile const uint32_t *)(uintptr_t)old)[i];
    CP_VT[3] = CP_VT[4] = CP_VT[5] = CP_VT[6] = (uint32_t)(uintptr_t)cp_fault_h;
    /* cp_irq_h (all other entries) made it freeze at the first job: not installed (2026-12-20 21:23) */
    g_vt_old = old;
    CP_FLT[10] = old;
    __asm__ volatile("dsb sy" ::: "memory");
    REG32(0xe000ed08u) = CP_CTRL_ADDR + 0x800u;
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
    CP_FLT[11] = REG32(0xe000ed08u);
    if (!(pm & 1u)) __asm__ volatile("cpsie i" ::: "memory");
}
static __attribute__((noreturn, used)) CP_OFDM27_OPT_SIZE void cp_hook_main(uint32_t sp0);
/* Onto g_cp_stack, only if it lies above the idle task's stack: FreeRTOS's overflow check (top of stack against its
 * base) must not fire. The old SP goes to cp_hook_main, for the log */
__attribute__((section(".text.entry"), naked, noreturn, used)) void cp_hook_idle(void)
{
    __asm__ volatile("mov r0, sp\n\t"
                     "ldr r1, =g_cp_stack\n\t"
                     "cmp r1, r0\n\t"
                     "bls 1f\n\t"
                     "ldr r1, =g_cp_stack + 2816\n\t"
                     "mov sp, r1\n"
                     "1:\tb cp_hook_main\n\t"
                     ".ltorg");
}
static void cp_hook_main(uint32_t sp0)
#else
__attribute__((section(".text.entry"), noreturn, used)) CP_OFDM27_OPT_SIZE
void cp_hook_idle(void)
#endif
{
    extern uint32_t __cp_bss_start, __cp_bss_end;
    for (uint32_t *p = &__cp_bss_start; p < &__cp_bss_end; p++) *p = 0u;

    cp_init_mpu_dwt();
    cp_ofdm27_reset(&g_ofdm27);

    cp_ctrl_t *const c = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    c->done_seq     = 0u;
    c->last_cycles  = 0u;
    c->out_peak     = 0u;
    c->out_rd       = 0u;
    c->cp_heartbeat = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    c->cp_ready     = CP_READY_MAGIC;

    uint32_t last_done = 0u;
    uint32_t idle_spins = 0u;

#if TG_CP_LAYOUT == 2
    c->rsv_cp[1] = 0u;
    c->rsv_cp[9] = sp0;
    {   /* how it came here: an exception's handler or a task, its interrupts masked or not */
        uint32_t ipsr, ctl, pm, bp;
        __asm__ volatile("mrs %0, ipsr\n\tmrs %1, control\n\tmrs %2, primask\n\tmrs %3, basepri"
                         : "=r"(ipsr), "=r"(ctl), "=r"(pm), "=r"(bp));
        c->rsv_cp[6] = (ipsr & 0x1ffu) | (ctl & 0xffu) << 8 | (pm & 1u) << 16 | (bp & 0xffu) << 24;
    }
    c->rsv_cp[7] = 0u;
    for (uint32_t i = 0u; i < 32u; i++) CP_FLT[i] = 0u;
    for (uint32_t i = 0u; i < 64u; i++) CP_IRQ_CNT[i] = 0u;
    uint32_t vt_done = 0u;
    uint32_t gap_cnt = 0u;
    uint32_t cp_m = 0u;     /* the AP's test (cpmode): 1 its interrupts held off during a job, 2 the ring not cached */
#endif
    for (;;) {
        if (c->magic == CP_CTRL_MAGIC) {
            const uint32_t req = c->req_seq;
            if (req != last_done) {
                __asm__ volatile("dmb sy" ::: "memory");
                const uint32_t t0 = REG32(DWT_CYCCNT);
                const uint32_t op = c->op;
#if TG_CP_LAYOUT == 2
                if (!vt_done) {
                    vt_done = 1u;
                    if (!(cp_m & 4u)) cp_vt_relocate();
                    /* No task switch from now on: the core's timer tick off (2026-12-20 21:3x: it froze right after a tick and a
                     * switch away from this loop, at 12148 jobs, never back). cpmode 8: leave it on, as before */
                    if ((cp_m & 24u) == 8u) {      /* cpmode 8: the timer tick off (not with 16: a sleeping core needs it) */
                        *(volatile uint32_t *)0xe000e010u = 0u;                 /* SysTick control: off */
                        *(volatile uint32_t *)0xe000ed04u = (1u << 27) | (1u << 25);   /* clear PendSV and SysTick pending */
                        __asm__ volatile("dsb\n\tisb" ::: "memory");
                    }
                }
                c->rsv_cp[1] = 0x10b00000u | op;    /* in a job (the AP's log: where it stopped) */
#endif
                if (op == CP_OP_RESET) {
                    cp_ofdm27_reset(&g_ofdm27);
#if TG_CP_LAYOUT != 2      /* the N3 combines four always (bw5-27M-mrc4); one antenna through here is the Goggles 3's */
                } else if (op == CP_OP_OFDM27_IQ66) {
                    const uint32_t *ring_base = (const uint32_t *)(uintptr_t)c->ring_base;
                    uint8_t *dst              = (uint8_t *)(uintptr_t)c->dst_addr;
                    const uint32_t ring_len   = c->ring_len;
                    const uint32_t n_out      = c->n_out;
                    if (ring_base && dst && ring_len > 0u && n_out > 0u) {
                        uint32_t out_rd = c->in_rd;
                        cp_mpu_r10_set(1);
                        const uint32_t pk = cp_ofdm27_run_iq66(&g_ofdm27, ring_base, ring_len, c->in_rd, n_out,
                                                              c->shift, dst, &out_rd);
                        cp_mpu_r10_set(0);
                        /* Clean dirty Write-Back dst lines to LK SRAM + invalidate R10 for next frame */
                        cp_dcache_flush_all();
                        c->out_peak = pk;
                        c->out_rd   = out_rd;
                    }
#endif
#if TG_CP_LAYOUT == 2
                } else if (op == CP_OP_MRC4_IQ44) {
                    /* The N3: four combined straight to 4 bits at 30.72 MS/s, the CP's part of the frame (the AP does the rest
                     * with the same code); no resampling here, the goggles do it. The level: the AP's, from the whole frame */
                    const uint32_t *const ring_base = (const uint32_t *)(uintptr_t)c->ring_base;
                    uint8_t *const dst              = (uint8_t *)(uintptr_t)c->dst_addr;
                    const uint32_t ring_len         = c->ring_len;
                    const uint32_t n_out            = c->n_out;
                    if (ring_base && dst && ring_len > 0u && n_out > 0u) {
                        uint32_t w[6];
                        for (uint32_t i = 0u; i < 6u; i++) w[i] = c->mrc_w[i];
                        if (cp_m & 1u) __asm__ volatile("cpsid i" ::: "memory");
                        if (!(cp_m & 2u)) cp_mpu_r10_set(1);
                        ap_mrc4_iq44_ring(w, c->shift, ring_base, ring_len, c->in_rd, n_out, dst);
                        cp_mpu_r10_set(0);
                        cp_dcache_flush_all();
                        if (cp_m & 1u) __asm__ volatile("cpsie i" ::: "memory");
                        c->out_peak = 0u;
                        c->out_rd   = 0u;
                    }
#elif defined(HOOK_PAIR)
                } else if (op == CP_OP_PAIR55) {
                    if (c->ring_base && c->dst_addr && c->ring_len > 0u && c->n_out > 0u) {
                        uint32_t w[5];
                        for (uint32_t i = 0u; i < 5u; i++) w[i] = c->mrc_w[i];
                        cp_mpu_r10_set(1);
                        ap_pair_pack(w, c->mrc_ph, (const uint32_t *)(uintptr_t)c->ring_base, c->ring_len, c->in_rd, c->n_out,
                                     (uint8_t *)(uintptr_t)c->dst_addr, (uint32_t *)0);
                        cp_mpu_r10_set(0);
                        cp_dcache_flush_all();
                    }
#else
                } else if (op == CP_OP_OFDM27_MRC4_IQ66) {
                    const uint32_t *const ring_base = (const uint32_t *)(uintptr_t)c->ring_base;
                    uint8_t *const dst              = (uint8_t *)(uintptr_t)c->dst_addr;
                    const uint32_t ring_len         = c->ring_len;
                    const uint32_t n_out            = c->n_out;
                    if (ring_base && dst && ring_len > 0u && n_out > 0u) {
                        uint32_t w[6];
                        for (uint32_t i = 0u; i < 6u; i++) w[i] = c->mrc_w[i];
                        uint32_t touch = 0u;
                        for (uint32_t i = 0u; i < 304u; i += 8u) touch ^= g_cp_tile[i];
                        __asm__ volatile("" :: "r"(touch));
#if TG_CP_LAYOUT == 2
                        if (cp_m & 1u) __asm__ volatile("cpsid i" ::: "memory");
                        if (!(cp_m & 2u))
#endif
                        cp_mpu_r10_set(1);
                        const uint32_t pk = cp_ofdm27_mrc4_iq66_tiled(w, ring_base, ring_len, c->in_rd,
                                                                     c->mrc_ph, n_out, c->shift, dst,
                                                                     g_cp_tile, (uint32_t *)0);
                        cp_mpu_r10_set(0);
                        /* Clean dirty Write-Back dst lines to LK SRAM + invalidate R12/R10 lines */
                        cp_dcache_flush_all();
#if TG_CP_LAYOUT == 2
                        if (cp_m & 1u) __asm__ volatile("cpsie i" ::: "memory");
#endif
                        c->out_peak = pk;
                        c->out_rd   = 0u;
                    }
#endif
                }
                c->last_cycles = REG32(DWT_CYCCNT) - t0;
#if TG_CP_LAYOUT == 2
                c->rsv_cp[1] = 0u;
#endif
                c->cp_heartbeat++;
                __asm__ volatile("dsb sy" ::: "memory");
                last_done   = req;
                c->done_seq = req;
                idle_spins  = 0u;
#if TG_CP_LAYOUT == 2
                /* A gap: every 8th job the core sleeps until DJI's next 1 ms tick, so its own work on this core (link
                 * management, which has more to do when the signal is weak) gets a turn. The AP's share adapts to the
                 * delay (g_mrc_dq). cpmode 32: gaps on. Measured 2026-12-20 21:21: with them on by default 20 % of the samples were lost and nothing was shown, so they are off */
                if ((cp_m & 32u) && (++gap_cnt & 7u) == 0u) __asm__ volatile("wfi" ::: "memory");
#endif
                continue;
            }
#if TG_CP_LAYOUT == 2
            /* never asleep: nothing wakes this core for the next job (analog-n3) */
            c->rsv_cp[0]++;             /* that it still comes here: the AP reads it when a job did not end */
            {   /* the test the AP asked for (view.c, OPENOFDM/test.txt cpmode) */
                const uint32_t t = REG32(CP_CTRL_ADDR + 0xf00u);
                cp_m = (t >> 16) == 0x7e57u ? t & 63u : 0u;
                c->rsv_cp[7] = cp_m;
            }
            if (!(cp_m & 16u)) {    /* default as analog PR #33 (runs on this N3): never asleep; cpmode 16: as OpenN3Display, wfi when idle */
                for (uint32_t w = 0u; w < 64u; w++) __asm__ volatile("nop" ::: "memory");
                continue;
            }
            /* else as OpenN3Display's hook, which runs on this firmware: spin while the AP streams, then sleep in wfi
             * (DJI's 1 ms tick wakes it) so the stock firmware's own work on this core is not starved */
#endif
            if (c->active_hint && idle_spins < 200000u) {
                idle_spins++;
                __asm__ volatile("nop" ::: "memory");
                continue;
            }
        }
        c->cp_heartbeat++;
#if TG_CP_LAYOUT == 2
        if (!(cp_m & 16u)) {
            for (uint32_t w = 0u; w < 64u; w++) __asm__ volatile("nop" ::: "memory");
            continue;
        }
#endif
        __asm__ volatile("wfi" ::: "memory");
        idle_spins = 0u;
    }
}
