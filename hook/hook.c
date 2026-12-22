// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/s2_ap_hook.c)
/*
 * The receive hook: a task of ours in the radio's application core (Sparrow2, Cortex-M7), which sends
 * the receiver's samples over a USB channel the firmware leaves unused. Goggles 3, fw 01.00.1600.
 *
 * view/load.c puts it into free instruction RAM at 0x51000 and into the firmware's list of start
 * functions in place of omc_init, which it calls. Its data lives where the boot loader was. It only
 * receives: writes to the transmitter and to the cores' release registers are refused.
 *
 * Reduced from OpenDJI's hook to what view/radio.c uses; the protocol is the same, so OpenDJI's
 * s2_usb3_ctl works with it (ping, read, tune, streampk, restore).
 */
#include <stdint.h>
#include <stddef.h>
#include "../gen/tg_open_ofdm_contract.h"

#ifndef HOOK_PAIR
#define IQP_NO_PAIR
#endif
#include "../view/iq_pack.h"
#include "../view/antenna.h"
#include "cp_offload.h"
#include "dsp_offload.h"
#if TG_TUNE_LAYOUT == 2
/* Goggles N3: an antenna's noise from the others (ap_mrc4.h): one of them read 3 to 15 times the others' power but
 * decoded 7 dB worse (2026-12-20), noise or interference that the plain strongest eigenvector would follow */
#define AP_MRC4_WHITEN 1
/* By the user's word (2026-12-20): all four antennas in the combine, the noise-whitened weights decide (no antenna left out by name) */
#define AP_MRC4_SKIP 0x00u
/* the weights from the mean covariance of about the last 8 frames (4 ms, some 256 records), not each block alone: they
 * stepped by the noise every 2 ms and the decoder gave up a fifth of the pictures (2026-12-21); new ones every frame,
 * of 32 records (ap_mrc4_frame), each step in two halves */
#define AP_MRC4_AVG 3u
#endif
#include "ap_mrc4.h"
#define CP_OFDM27_HOT __attribute__((aligned(8)))
#ifdef HOOK_PAIR
#include "ap_pair.h"
#endif
#include "cp_ofdm27.h"
#if TG_TUNE_LAYOUT == 2
#include "n3_scan_slot.h"
#endif

typedef int      (*omc_init_fn)(void);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);

/* The firmware's functions (Thumb: bit 0 set), per goggles model in contract.json ("symbols") */
#define STOCK_OMC_INIT   ((omc_init_fn)TG_SYMBOLS_OMC_INIT)
#define KAL_TASK_CREATE  ((kal_task_create_fn)TG_SYMBOLS_KAL_TASK_CREATE)
#define VTASK_DELAY      ((vtask_delay_fn)TG_SYMBOLS_VTASK_DELAY)
#define XTASK_GET_TICK   ((xtask_tick_fn)TG_SYMBOLS_XTASK_GET_TICK)
#define DEV_FIND_NAME    ((dev_find_name_fn)TG_SYMBOLS_DEV_FIND_NAME)
#define DEV_OPEN_ID      ((dev_open_id_fn)TG_SYMBOLS_DEV_OPEN_ID)
#define DEV_READ         ((dev_read_fn)TG_SYMBOLS_DEV_READ)
#define DEV_WRITE        ((dev_write_fn)TG_SYMBOLS_DEV_WRITE)

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
/* What runs once a request or less: small instead of fast, the image has 24 KiB */
#define COLD __attribute__((noinline, minsize))

/* Cortex-M7 MPU registers */
#define MPU_RNR   0xe000ed98u
#define MPU_RBAR  0xe000ed9cu
#define MPU_RASR  0xe000eda0u

/* The receiver's sample dump: its engine, and its control word in the physical layer core's RAM */
#define L1C_DUMP_BASE_PTR  TG_RADIO_L1C_DUMP_BASE_PTR
#define L1C_RXDFE_DUMP_CTL TG_RADIO_L1C_RXDFE_DUMP_CTL
#define IQ_DUMP_FALLBACK   TG_RADIO_IQ_DUMP_FALLBACK

#define ODJI_MAGIC           0x494a444fu
#define CMD_PING             1u
#define CMD_READ_MEM         4u     /* a0 address, a1 bytes */
#define CMD_W32_BATCH        8u     /* a0 pairs of address and value behind the request */
#define CMD_TUNE_5G          9u     /* a0 channel number */
#define CMD_RESTORE_DIGITAL  14u
#define READ_MAX             0x00100000u

/* The O4 search's channels and what is tuned, per goggles model in contract.json ("tune"). Layout 1 (Goggles 3): five
 * words, bandwidth code << 16 | channel, twice for each of two slots, the channel in the low 16 bits of cur_nf. Layout 2
 * (Goggles N3): the scan word and two slot words, the channel in the high 16 bits of cur_nf (tinkerglass-mod-analog#33). */
#define TUNE_LAYOUT          TG_TUNE_LAYOUT
#ifdef HOOK_PAIR
#define PK_N3                0      /* the pair image is the Goggles 3's */
#else
#define PK_N3                (TG_TUNE_LAYOUT == 2)
#endif
/* the N3's receivers for OpenOFDM: all four. The inner two (R0, R1) have no I/Q calibration, but decoded as well as A2 alone
 * (2026-12-20 16:14: R0 -14.8..-18.9 dB, R1 -15.6..-17.4, A2 -14.7..-17.7); bit 2 (A3) still counts 18 dB less (N3_OFDM_DOUBT) */
#define N3_OFDM_ANTS         0x0fu
#define TUNE_CUR_NF          TG_TUNE_CUR_NF
#define TUNE_CUR_NF_SHIFT    TG_TUNE_CUR_NF_SHIFT
#define TUNE_SCAN_BW         TG_TUNE_SCAN_BW
#define TUNE_SLOT_A          TG_TUNE_SLOT_A
#define TUNE_SLOT_BW         TG_TUNE_SLOT_BW
#define TUNE_SLOT_B          TG_TUNE_SLOT_B
#define TUNE_SLOT_B_BW       TG_TUNE_SLOT_B_BW
/* the Goggles 3's names for them, as the code below has them */
#define G3_SCAN_SLOT0_A      TUNE_SCAN_BW
#define G3_SCAN_SLOT1_A      TUNE_SLOT_A
#define G3_SCAN_SLOT1_BW     TUNE_SLOT_BW
#define G3_SCAN_SLOT0_B      TUNE_SLOT_B
#define G3_SCAN_SLOT1_B      TUNE_SLOT_B_BW
#define L1C_RF_CUR_NF        TUNE_CUR_NF
static const uint32_t tune_stock[5] = TG_TUNE_STOCK;
static inline uint32_t tune_cur_nf(void) { return (REG32(TUNE_CUR_NF) >> TUNE_CUR_NF_SHIFT) & 0xffffu; }
/* The four receivers: a counter of milliseconds while it is on, the mean of I^2 + Q^2 over the last one */
#define RXDFE_TICKS(i)       (TG_RXDFE_TICKS_BASE + 0x1000u * (i))
#define RXDFE_POWER(i)       (TG_RXDFE_POWER_BASE + 0x1000u * (i))
/* Two branches of L1C's O4 search: its listening and candidate-found states. HOLD sends both
 * to the search's own "keep listening" exit, so it never stops the receiver. Goggles 3 only (contract.json "search");
 * the N3's search is held by its own word (n3_hold). */
/* The search uses four antennas, but at 20 MHz two. One call computes that for the receivers: instead, the number as
 * configured. (The same for the search's O4 detector, which nobody needs here, restarts the radio.) */
#define SEARCH_HOLD_ON       TG_SEARCH_HOLD
#define L1C_RX_COUNT         TG_SEARCH_RX_COUNT
#define L1C_RX_COUNT_STOCK   TG_SEARCH_RX_COUNT_STOCK  /* bl limit */
#define L1C_RX_COUNT_ALL     TG_SEARCH_RX_COUNT_ALL    /* mov r0, r1; nop */
#define L1C_SEARCH_BR        TG_SEARCH_BR
#define L1C_SEARCH_STOCK     TG_SEARCH_STOCK
#define L1C_SEARCH_HOLD      TG_SEARCH_HOLD_WORD

/* Goggles N3 zero-seize gate flag (contract.json "seize", view/load.c installs the stub): 1 while the ring streams, 0 during
 * tune and restore, else the stock radio takes the receiver for 6 ms at a time */
#if TG_SEIZE_ENABLE
#define SEIZE_FLAG  TG_SEIZE_FLAG
#define SCB_DCCMVAC 0xe000ef68u  /* D-cache clean by MVA to PoC */
COLD static void seize_gate(uint32_t on)
{
    REG32(SEIZE_FLAG) = on;
    REG32(SCB_DCCMVAC) = SEIZE_FLAG;   /* in case the AP D-cache holds the flag: L1C must see it */
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
#else
#define seize_gate(on) ((void)(on))
#endif

struct __attribute__((packed)) odji_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct __attribute__((packed)) odji_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

/* kal_task_create's argument */
struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void    *g_task_handle;
static uint8_t  g_rx_buf[2048];
static uint8_t  g_stream_buf[65536];
static uint32_t g_usb_wide;
/* test: the two-antenna frame on this task's own stack, when the firmware gave it one in DTCM (stores in a cycle,
 * nothing taken from the 8 KiB D-cache, the driver's copy 3.5 x cheaper from there) */
#define PK_FAST_LEN 32768u
static uint8_t *g_pk_fast;

COLD static int usb_send_all(void *dev, const uint8_t *src, uint32_t len);

/* Map 0x73000000..0x733fffff (4 MiB SHARERAM/HARQRAM) RW via unused MPU region R12 */
#if TG_SEIZE_ENABLE
/* R15: 4 MiB at 0x71000000 in 512 KiB subregions, on: 0 and 1 (L1C ITCM, 1 MiB) and the seize flag's. XN, AP full,
 * normal non-cacheable (TEX 1), SIZE 21 */
#define PK_R15_FLAG_SUB (((uint32_t)TG_SEIZE_FLAG - 0x71000000u) >> 19)
_Static_assert((uint32_t)TG_SEIZE_FLAG >= 0x71000000u && (uint32_t)TG_SEIZE_FLAG < 0x71400000u, "seize flag outside R15");
#define PK_R15_RASR (0x1308002bu | ((~(3u | (1u << PK_R15_FLAG_SUB)) & 0xffu) << 8))
#else
#define PK_R15_RASR 0x13080027u
#endif
COLD static void map_shareram_mpu_r12(void)
{
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=0 C=0 B=0 S=0, SIZE=21 (4 MiB -> 0x2a), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
#if TG_SEIZE_ENABLE
    /* The N3 zero-seize gate flag (L1C DTCM alias) must be uncached, or a cached write or eviction hides it from L1C.
     * Region R15 with L1C ITCM (map_l1c_itcm_mpu_r15), so R14 stays the CP's output slots' as on the Goggles 3: without
     * it USB read those uncached, 5.3 cycles a sample against 1.5, and four antennas overran the ring (2026-12-20) */
    REG32(MPU_RNR)  = 15u;
    REG32(MPU_RBAR) = 0x71000000u | 0x10u | 15u;
    REG32(MPU_RASR) = PK_R15_RASR;
    REG32(MPU_RNR)  = 12u;
#endif
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

#if TG_CAPS_WIDE
/* Map 0x71000000..0x710fffff (1 MiB L1C ITCM) Non-Cacheable RW via unused MPU region R15 */
COLD static void map_l1c_itcm_mpu_r15(void)
{
    REG32(MPU_RNR)  = 15u;
    REG32(MPU_RBAR) = 0x71000000u | 0x10u | 15u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=1 C=0 B=0 S=0, SIZE=19 (1 MiB -> 0x26), EN=1 */
    REG32(MPU_RASR) = 0x13080027u;
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* ==== Strictly RX-only volatile L1C ITCM tuning helpers (Goggles 3 fw 01.00.1600 O4 Air Unit Pro) ====
 * Every helper signature-verifies fixed unchanged anchor words in L1C ITCM before writing anything.
 * On any mismatched firmware, all checks fail cleanly with zero writes and the hook falls back to stock.
 *
 * 1. Wideband RX passband (Door 1 RFIC analog LPF + Door 2 RXDFE ChFIR bypass):
 *    - Door 1: stock L1C @ 0x710129c0 holds the bw=5 RX-only analog baseband LPF multiplier
 *      (stock 0x0002127f -> fc ~ +/-10.1 MHz; 0x00014000 -> fc ~ +/-16.5 MHz, ~33 MHz RF BW).
 *      Only read inside L1C's [r1,#2]==1 RX SPI branch; never touches TX LPF registers.
 *      0x710129e0 low16 (0x2000 -> 0x2001) disables the freq_same && bw_same SPI cache-skip so L1C
 *      re-commits 0x7700|r7 when toggling narrowband <-> wideband on the same channel.
 *    - Door 2: stock L1C @ 0x71015d44 (`bic #8` 0x0008f020 -> `orr #8` 0x0008f040) sets RXDFE
 *      descriptor +0x18 bit 3 to bypass the +/-9.5 MHz LTE Channel FIR (+38.8 dB at +/-11.72 MHz)
 *      while preserving the /8 Half-Band Decimators.
 * 2. Native RXDFE hardware 27.000 MS/s fractional resampler:
 *    - stock L1C @ 0x71015dbc holds the bw=5 target sample rate literal (stock 30720000 Hz, bracketed
 *      by 61440000 at 0x71015db8 and 15360000 at 0x71015dc0). Writing 27000000 makes L1C program
 *      RXDFE_STEP = 0x2497b425 (247 MHz / 8 / 27 MHz * 2^29) for exact 27.000 MS/s straight out of
 *      hardware at 0% CP/AP resampling cost.
 * 3. Hardware RXDFE +500 kHz NCO:
 *    - stock L1C @ 0x71016862..0x71016869 computes desc[+0x74] (NCO step). Replacing the 8-byte
 *      bl; bl with `movw r0, #lo; movt r0, #hi` shifts Sparrow2's X.5 MHz Band 4 LO grid onto
 *      exact integer-MHz OpenOFDM channels (f_NCO = f_ADC = 247.000 MHz -> +500 kHz = 0x0084a9fa). */
#define L1C_RFIC_RC_CAL       0x7120109eu  /* uint16_t rc_cal[2] */
#define L1C_LPF_MULT_ADDR     0x710129c0u
#define L1C_LPF_MULT_STOCK    0x0002127fu  /* stock bw=5: fc ~ +/-10.1 MHz */
#define L1C_LPF_MULT_WB33M    0x00014000u  /* wideband 33 MHz: fc ~ +/-16.5 MHz (-0.87 dB @ +/-11.72 MHz) */
#define L1C_LPF_SKIP_ADDR     0x710129e0u
#define L1C_CHFIR_ADDR        0x71015d44u
#define L1C_CHFIR_ON          0x0008f020u  /* bic.w r0, r0, #8 */
#define L1C_CHFIR_BYPASS      0x0008f040u  /* orr.w r0, r0, #8 */
#define L1C_RESAMP_BW5_ADDR   0x71015dbcu
#define L1C_RESAMP_BW5_STOCK  30720000u
#define L1C_RESAMP_BW5_27M    27000000u
#define L1C_NCO_PATCH_ADDR    0x71016862u
#define AFE_PLL_FBDIV_REG     0x48058120u  /* stock 0x25 -> N=38 -> f_ADC = 52*38/8 = 247.000 MHz */
#define L1C_SEARCH_STATE_REG  0x71248f40u  /* 2=held, writing 1 opens a fresh receive window */

static uint32_t g_pk_rf_cfg;    /* active L1C RXDFE/LPF/NCO config flags for resume validation */

COLD static int l1c_set_rx_wideband(int enable)
{
    const uint32_t w_skip = REG32(L1C_LPF_SKIP_ADDR);
    const uint32_t w_fir  = REG32(L1C_CHFIR_ADDR);
    if (REG32(0x710129bcu) != 0x2000109eu || REG32(0x710129c4u) != 0x0001c2f0u ||
        (w_skip >> 16) != 0xf8b1u || (w_fir >> 16) != 0x0008u ||
        ((w_fir & 0xffffu) != 0xf020u && (w_fir & 0xffffu) != 0xf040u)) {
        return 0;
    }
    const uint32_t mult = enable ? L1C_LPF_MULT_WB33M : L1C_LPF_MULT_STOCK;
    if (enable) {
        const uint32_t rc_lo = REG32(L1C_RFIC_RC_CAL & ~3u);
        const uint32_t rc_hi = REG32((L1C_RFIC_RC_CAL & ~3u) + 4u);
        const uint32_t rc0   = rc_lo >> 16;
        const uint32_t rc1   = rc_hi & 0xffffu;
        if (rc0 > 20000u || rc1 > 20000u) return 0;
        const int32_t r7_0 = -9 + (int32_t)((mult * (rc0 + 34u)) >> 15);
        const int32_t r7_1 = -9 + (int32_t)((mult * (rc1 + 34u)) >> 15);
        if (r7_0 < 48 || r7_0 > 255 || r7_1 < 48 || r7_1 > 255) return 0;
    }
    REG32(L1C_LPF_MULT_ADDR) = mult;
    REG32(L1C_LPF_SKIP_ADDR) = (w_skip & 0xffff0000u) | (enable ? 0x2001u : 0x2000u);
    REG32(L1C_CHFIR_ADDR)    = enable ? L1C_CHFIR_BYPASS : L1C_CHFIR_ON;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

COLD static int l1c_resamp_27m_supported(void)
{
    return REG32(0x71015db8u) == 61440000u && REG32(0x71015dc0u) == 15360000u;
}

COLD static int l1c_set_rx_resamp_27m(int enable)
{
    if (!l1c_resamp_27m_supported()) return 0;
    REG32(L1C_RESAMP_BW5_ADDR) = enable ? L1C_RESAMP_BW5_27M : L1C_RESAMP_BW5_STOCK;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

COLD static int l1c_set_rx_nco_500k(int enable)
{
    if (REG32(0x7101685cu) != 0x4628221fu || REG16(0x7101686au) != 0x6760u ||
        REG32(0x7101686cu) != 0x67a06c70u) {
        return 0;
    }
    if (!enable) {
        /* Restore verbatim stock 8 bytes: bl 0x710466bc; bl 0x7104600c */
        REG16(L1C_NCO_PATCH_ADDR + 0u) = 0xf02fu;
        REG16(L1C_NCO_PATCH_ADDR + 2u) = 0xff2bu;
        REG16(L1C_NCO_PATCH_ADDR + 4u) = 0xf02fu;
        REG16(L1C_NCO_PATCH_ADDR + 6u) = 0xfbd1u;
    } else {
        const uint32_t fbdiv = REG32(AFE_PLL_FBDIV_REG) & 0xffu;
        uint32_t step;
        if (fbdiv == 0x25u)      step = 0x0084a9fau; /* +500 kHz @ f_ADC = 247.000 MHz */
        else if (fbdiv == 0x21u) step = 0x00944581u; /* +500 kHz @ f_ADC = 221.000 MHz */
        else return 0;
        const uint32_t lo = step & 0xffffu;
        const uint32_t hi = step >> 16;
        REG16(L1C_NCO_PATCH_ADDR + 0u) = (uint16_t)(0xf240u | (((lo >> 11) & 1u) << 10) | ((lo >> 12) & 0xfu));
        REG16(L1C_NCO_PATCH_ADDR + 2u) = (uint16_t)((((lo >> 8) & 7u) << 12) | (lo & 0xffu));
        REG16(L1C_NCO_PATCH_ADDR + 4u) = (uint16_t)(0xf2c0u | (((hi >> 11) & 1u) << 10) | ((hi >> 12) & 0xfu));
        REG16(L1C_NCO_PATCH_ADDR + 6u) = (uint16_t)((((hi >> 8) & 7u) << 12) | (hi & 0xffu));
    }
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    return 1;
}

COLD static void l1c_restore_rx_stock(void)
{
    (void)l1c_set_rx_wideband(0);
    (void)l1c_set_rx_resamp_27m(0);
    (void)l1c_set_rx_nco_500k(0);
    g_pk_rf_cfg = 0u;
}
#else
/* contract.json caps.wide = 0: these addresses are the Goggles 3's only. Nothing is written; narrowband only */
#define L1C_SEARCH_STATE_REG 0u
static uint32_t g_pk_rf_cfg;
#if PK_N3
/* Goggles N3: L1C ITCM mapped RW non-cacheable as on the Goggles 3, nothing written here. The viewer finds the
 * filter words there itself (CMD_READ_MEM), checks each is found once and writes them (CMD_W32_BATCH, view/radio.c) */
COLD static void map_l1c_itcm_mpu_r15(void)
{
    REG32(MPU_RNR)  = 15u;
    REG32(MPU_RBAR) = 0x71000000u | 0x10u | 15u;
    REG32(MPU_RASR) = PK_R15_RASR;
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}
#else
static void map_l1c_itcm_mpu_r15(void) {}
#endif
static __attribute__((unused)) int l1c_set_rx_wideband(int enable) { (void)enable; return 0; }
#if PK_N3
/* Goggles N3 fw 01.00.0900: experimental L1C rate-word/NCO path. An explicitly enabled viewer could set the checked
 * bw=5 rate word (0x71015a0c, stock 30720000) to 27000000 and select IQ66. The N3 hook currently rejects this mode.
 * A combined rate+NCO trial failed off-channel; rate-only and NCO-only were not isolated, so it remains disabled. */
COLD static int l1c_resamp_27m_supported(void) { return 0; }
#else
static __attribute__((unused)) int l1c_resamp_27m_supported(void) { return 0; }
#endif
static __attribute__((unused)) int l1c_set_rx_resamp_27m(int enable) { (void)enable; return 0; }
static __attribute__((unused)) int l1c_set_rx_nco_500k(int enable) { (void)enable; return 0; }
static __attribute__((unused)) void l1c_restore_rx_stock(void) { g_pk_rf_cfg = 0u; }
#endif

/* Receive only: no writes to the transmitter or to the cores' reset and release registers */
static int is_write_forbidden(uint32_t addr)
{
    if (addr >= 0x52080000u && addr < 0x520a0000u) return 1; /* TXDFETOP/TXDFE/TXSRP/TXBRP */
    if (addr >= 0x50013150u && addr < 0x50013160u) return 1; /* CP/TX core release regs */
    return 0;
}

static uint32_t get_live_dump_base(void)
{
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u) {
        base = IQ_DUMP_FALLBACK;
    }
    return base;
}

/* Receive-only 5 GHz NF band validator (5.13-5.249 GHz & expanded Band 4: 5.4705-5.9695 GHz) */
static int is_valid_nf(uint32_t nf)
{
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130.0 .. 5249.0 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5 .. 5969.5 MHz (all 48 analog FPV ch) */
    return 0;
}

#if SEARCH_HOLD_ON
/* Let the stock search run again: it is what carries out a tune or a bw change */
COLD static void search_release(void)
{
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_STOCK;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
}

/* Hold the search, but only on the channel and bw asked for (waiting up to wait_ms for the
 * radio to get there) and only if the firmware has the word we know. Otherwise nothing is
 * written and the stream runs with pauses. */
COLD static int code_swap(uint32_t addr, uint32_t from, uint32_t to)
{
    if (REG32(addr) != from) return 0;
    REG32(addr) = to;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return 1;
}
#else
/* Goggles N3: tune_5g_sync holds the search itself (n3_hold) */
static void search_release(void) {}
static __attribute__((unused)) int code_swap(uint32_t addr, uint32_t from, uint32_t to) { (void)addr; (void)from; (void)to; return 0; }
#endif

static uint32_t g_rx_on;        /* the receivers that were on in the last millisecond, a bit each */
static uint32_t g_rx_asked;     /* requests since the search was let go */

/* Two prepared windows have to close after a mode/bw/rx-count change before search_hold() locks one in. */
#define WIN_PREPARED 2u
static uint32_t g_win_old;      /* windows that have to close before one can be held */
static struct { uint32_t was, on, still; } g_win;
__attribute__((unused)) COLD static void win_watch(void)
{
    const uint32_t t = REG32(RXDFE_TICKS(0u));
    if (t != g_win.was) { g_win.on++; g_win.still = 0u; }
    else { g_win.on = 0u; if (++g_win.still == 3u && g_win_old) g_win_old--; }
    g_win.was = t;
}

#if !SEARCH_HOLD_ON
COLD static void search_hold(uint32_t wait_ms) { (void)wait_ms; (void)g_rx_asked; }
#else
COLD static void search_hold(uint32_t wait_ms)
{
    if (REG32(L1C_SEARCH_BR) != L1C_SEARCH_STOCK) return;
    /* with four receivers at 20 MHz: in a window that has all of them on. While streaming there is no time to wait: the
     * stream looks at them every millisecond, and asks again with its next request. But not for ever: held with
     * two is better than the search's pauses. With old windows left, later: some 0.6 s, they have closed by then. */
    const uint32_t all = REG32(L1C_RX_COUNT) == L1C_RX_COUNT_ALL;
    uint32_t ms = 0u;
    if (wait_ms == 0u) {
        if (++g_rx_asked > (g_win_old ? 40u : 8u)) { g_win_old = 0u; g_win.on = 3u; }
        else g_win.on = g_rx_on == 0x0fu ? 3u : 0u;
    }
    while (((REG32(L1C_RF_CUR_NF) ^ REG32(G3_SCAN_SLOT0_A)) & 0x00ffffffu) != 0u || g_win_old || (all && g_win.on < 3u)) {
        if (ms++ >= wait_ms) return;
        VTASK_DELAY(1);
        win_watch();
    }
    if (ms > 3u) VTASK_DELAY(35);   /* as in tune_5g_sync */
    REG32(L1C_SEARCH_BR) = L1C_SEARCH_HOLD;
    g_rx_asked = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
#endif

COLD static void pk_cal_align(void);
#if TUNE_LAYOUT == 2
/* L1C2's search changes between its two channel slots every 480 ms: held while a picture is received, free while tuning.
 * The hold is the search's own "same slot" branch. From OpenN3Display (via tinkerglass-mod-analog#33), as is the rule when
 * to write it: in the middle of a change it stops the L1 core for good, so only right after a channel was reached. */
static void n3_hold(uint32_t on)
{
    const uint32_t from = on ? TG_TUNE_HOLD_STOCK : TG_TUNE_HOLD_OURS, to = on ? TG_TUNE_HOLD_OURS : TG_TUNE_HOLD_STOCK;
    if (REG32(TG_TUNE_HOLD_AT) == from) REG32(TG_TUNE_HOLD_AT) = to;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
static uint32_t n3_held(void) { return REG32(TG_TUNE_HOLD_AT) == TG_TUNE_HOLD_OURS; }
static uint32_t n3_beside(uint32_t nf) { return is_valid_nf(nf + 1u) ? nf + 1u : nf - 1u; }
static uint32_t g_n3_nf;        /* the channel the goggles asked for: after a tune that failed the radio may be on the one beside it */
static uint32_t n3_wanted(void) { return is_valid_nf(g_n3_nf) ? g_n3_nf : tune_cur_nf(); }
#endif

COLD static uint32_t set_bw_code(uint32_t bw)
{
    search_release();
#if TUNE_LAYOUT == 2
    /* Goggles N3: the bandwidth is the high 16 bits of the scan word, for slot 1 only: slot 0 stays at 10 MHz (n3_bandwidth) */
    const uint32_t cur = REG32(TUNE_SCAN_BW);
    REG32(TUNE_SCAN_BW) = (cur & 0x0000ffffu) | (bw << 16);
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(TUNE_SCAN_BW);
#else
    uint32_t w_ab0 = (REG32(G3_SCAN_SLOT0_A) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac4 = (REG32(G3_SCAN_SLOT0_B) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac8 = (REG32(G3_SCAN_SLOT1_B) & 0x0000ffffu) | (bw << 16);
    REG32(G3_SCAN_SLOT0_A)  = w_ab0;
    REG32(G3_SCAN_SLOT1_BW) = bw;
    REG32(G3_SCAN_SLOT0_B)  = w_ac4;
    REG32(G3_SCAN_SLOT1_B)  = w_ac8;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(G3_SCAN_SLOT0_A);
#endif
}

COLD static void restore_digital_stock(void)
{
    seize_gate(0);
    search_release();
    l1c_restore_rx_stock();
#if TUNE_LAYOUT == 2
    n3_hold(0u);
    const uint32_t cur = REG32(TUNE_SCAN_BW);
    REG32(TUNE_SCAN_BW) = (cur & 0x0000ffffu) | (5u << 16);
    REG32(TUNE_SLOT_A)  = tune_stock[1];
    REG32(TUNE_SLOT_BW) = tune_stock[2];
#else
    REG32(TUNE_SCAN_BW)   = tune_stock[0];
    REG32(TUNE_SLOT_A)    = tune_stock[1];
    REG32(TUNE_SLOT_BW)   = tune_stock[2];
    REG32(TUNE_SLOT_B)    = tune_stock[3];
    REG32(TUNE_SLOT_B_BW) = tune_stock[4];
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

COLD static uint32_t tune_5g_sync(uint32_t nf, uint32_t *out_ms)
{
    seize_gate(0);
    search_release();
#if TUNE_LAYOUT == 2
    if (tune_cur_nf() == nf) {
        /* there already: no change to hold after. Held, all is well; else by way of the channel next to it */
        if (n3_held()) { if (out_ms) *out_ms = 0u; return nf; }
        if (tune_5g_sync(n3_beside(nf), NULL) != n3_beside(nf)) { if (out_ms) *out_ms = 0u; return 0u; }
    }
    pk_cal_align();         /* align 5.8 GHz path modes to 2 */
    n3_hold(0u);            /* the search is what carries out a tune */
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    const uint32_t nf0 = n3_slot0_nf(REG32(TUNE_SCAN_BW), nf, tune_cur_nf());
    const uint32_t wait_ms = n3_tune_wait_ms(nf0 != nf);
    REG32(TUNE_SLOT_A)  = (REG32(TUNE_SLOT_A) & 0x0000ffffu) | (nf0 << 16);
    REG32(TUNE_SLOT_BW) = (REG32(TUNE_SLOT_BW) & 0xffff0000u) | nf;
#else
    const uint32_t wait_ms = 800u;
    uint32_t bw0 = REG32(G3_SCAN_SLOT0_A) & 0xffff0000u;
    uint32_t bw1 = REG32(G3_SCAN_SLOT1_B) & 0xffff0000u;
    uint32_t flg = REG32(G3_SCAN_SLOT1_A) & 0x0000ffffu;
    REG32(G3_SCAN_SLOT0_A) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_A) = flg | (nf << 16);
    REG32(G3_SCAN_SLOT0_B) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_B) = bw1 | nf;
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    uint32_t cur = 0u;
    uint32_t ms = 0u;
    for (; ms < wait_ms; ms++) {
        cur = tune_cur_nf();
        if (cur == nf) break;
#if TUNE_LAYOUT == 2
        /* again in case the search counted on at the same moment, or went to the neighbour first */
        if (ms % 40u == 0u) REG32(TG_TUNE_SLOT_MS_AT) = n3_slot_ms((REG32(TG_TUNE_SLOT_NOW_AT) >> 8) & 0xffu);
#endif
        VTASK_DELAY(1);
    }
#if TUNE_LAYOUT == 2
    if (nf0 != nf) {
        REG32(TUNE_SLOT_A) = (REG32(TUNE_SLOT_A) & 0x0000ffffu) | (nf << 16);
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
#endif
    if (cur == nf && ms > 0u) {
        VTASK_DELAY(35); /* RFIC PLL/AGC stays muted ~15-30 ms after CUR_NF updates */
#if TUNE_LAYOUT == 2
        n3_hold(1u);
#endif
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

/* ==== Packed continuous stream: one byte per sample (iq_pack.h) ====
 *
 * The ring fills at 122.88 MB/s per antenna and USB carries about 25 MB/s, so the ring
 * cannot be handed to USB as it is. Each sample is reduced to one byte
 * here and sent in frames: 15.36 MB/s at 15.36 MSPS.
 *
 * Measured on a G3 (fw 01.00.1600), 2026-12-07: the core runs at about 620 MHz with both
 * caches off (CCR = 0x00040200; CLIDR/CCSIDR: 8 KiB 4-way D-cache, 32-byte lines), and every
 * stock MPU region is non-cacheable or device, without a background region. So each access
 * to RAM is a bus transaction of roughly 30 cycles: the first packer took 70 cycles per
 * sample for IQ44 (one load, one byte store) and 106 for PHASE8 (one more load, the table),
 * 8.9 and 5.9 MSPS against the 15.36 needed.
 *
 * Hence: the phase table is a constant in ITCM (read in a cycle), output goes out a word
 * at a time, and with IQP_F_CACHED the D-cache is switched on for the duration of the
 * command with the ring and a frame buffer next to it as the only cacheable regions
 * (MPU R13..R14 for cache, R15 for L1C ITCM; stock leaves R12..R15 unused). Stock code keeps
 * running on its own non-cacheable regions and never sees the cache; the ring area is not
 * mapped by any stock region at all.
 */
/* The ring is a whole number of 1 ms subframes: 122880 bytes at bw=4 (the DMA moves 30.72 M
 * words/s), twice that at bw=5 (measured 2026-12-08: 122.1 and 244.2 MB/s), so at bw=5 the
 * 8 subframe ring laps in 4 ms. L1C drives the dump per subframe; with a 1.5 MiB ring
 * (12.8 subframes) the stream measured 14.54 MSPS instead of 15.36 and
 * the video broke once per lap: a pause and a gain transient at every wrap. */
#define PK_SUBFRAME     122880u
#define PK_SUBFRAME_27M 216000u                  /* 27.000 MS/s * 8 B/sample * 1 ms (3 subframes = 648000 B <= PK_RING_MAX) */
/* Where the ring may live. Measured on the G3 with the capture stopped: stock keeps writing 16-bit I/Q to
 * 0x73200000..0x73277fff at 10 MHz (2026-12-07) and to twice that, 0x73200000..0x732effff, at 20 MHz (2026-12-09), and
 * from 0x733c0000 up, inside the "dump area" 0x731d8000..0x733bffff. A ring across stock's part carries its samples in
 * every lap: as 8-bit I/Q of four antennas they were 16 times too loud, torn lines every 4 ms and the gain pulled down.
 * 0x732f0000..0x733bffff is quiet at both: 6 subframes of ring and the frame buffer. */
#define PK_RING_BASE  0x732f8000u
#define PK_RING_MS    6u
#define PK_RING_MAX   (PK_RING_MS * PK_SUBFRAME) /* 0xb4000: ends at 0x733ac000 */
#define PK_RING_LEN   g_pk_len
#define PK_OUT_CACHED 0x733ac000u                /* frame buffer right after the ring, inside R13 (64 KiB, to 0x733bc000) */

#define SCB_CCR       0xe000ed14u
#define SCB_CCSIDR    0xe000ed80u
#define SCB_CSSELR    0xe000ed84u
#define SCB_DCIMVAC   0xe000ef5cu
#define SCB_DCISW     0xe000ef60u
#define SCB_DCCMVAC   0xe000ef68u
#define SCB_DCCISW    0xe000ef74u
#define SCB_CCR_DC    (1u << 16)
#define DEMCR         0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

#ifdef HOOK_PAIR                /* hook_pair.c: with four antennas two sums as they are in the ring instead of one at 27 MS/s */
static ap_pair_t g_mrc4;
#define QUAD_RESET     ap_pair_reset
#define QUAD_UPDATE    ap_pair_update
#define QUAD_STEP(ph, n)   0u      /* samples the ring is ahead of the frame's n */
#define QUAD_PH(ph, n)     0u
#define QUAD_FIT(rec)      ((rec) & ~1u)
#define QUAD_AP            10u     /* the AP's part of 25: it sends more to USB than with one sum */
#else
static ap_mrc4_t g_mrc4;
#define QUAD_RESET     ap_mrc4_reset
#define QUAD_UPDATE    ap_mrc4_update
#define QUAD_STEP(ph, n)   (((ph) + 31u * (n)) / 225u)
#define QUAD_PH(ph, n)     (((ph) + 31u * (n)) % 225u)
#define QUAD_FIT(rec)      (((rec) > 5u) ? (((rec) - 5u) * 225u / 256u) & ~1u : 0u)
#define QUAD_AP            12u
#endif
#if PK_N3
/* the weights of the frame's head, which this core combines: half way from the last frame's to g_mrc4's, the CP's for the
 * tail (ap_mrc4_frame); so the equaliser sees each step in two halves */
static uint32_t g_mrc_wap[6];
#endif
static uint32_t  g_mrc_ph;
#if PK_N3
/* the AP's share of a combined frame in 1/256: the CP late at the end of a frame, one more, else one less. The AP also sends
 * the USB and works out the weights, so its fixed 48 % (G3) overran the N3's ring (2026-12-20: 12 % lost) */
static int32_t   g_mrc_dq;          /* from 64 (25 %): zero-initialised, the image has no .data */
#define MRC_Q ((uint32_t)(64 + g_mrc_dq))     /* 25 % to start (the 4-bit combine, 2026-12-20) */
#define MRC_AP_SHARE(take) (((take) * MRC_Q / 256u & ~63u) + 32u)
#else
#define MRC_AP_SHARE(take) (((take) * 12u / 25u & ~63u) + 32u)
#define MRC_UPD_MASK 1u
#endif
static uint32_t  g_pk_len;       /* ring length of the current or last packed command */
static uint8_t  g_pk_armed;     /* ring left armed by the last packed stream (IQP_F_KEEP) */
static uint32_t g_pk_peak;      /* level of the last full frame */
static uint32_t g_pk_rd;        /* its read offset */
static uint32_t g_pk_stride;    /* ring words per sample it was read with */
static uint32_t g_pk_shift, g_pk_shift_b;     /* b: of the second antenna (IQP_FMT_PH8X2) */
static uint32_t g_pk_sub;       /* ring bytes of a 1 ms subframe at the bw of the stream */
static uint16_t g_pk_seq;

/* ---- Antennas ----
 * With ant mask 0x0f the ring gets one antenna's samples, the best one's. A change of the dump's mask written in the
 * middle of a subframe takes effect, to the sample, at the second boundary after it (measured; 2 of 24 were one
 * late). The frame before the change ends there. */
static struct {
    antenna_t a;
    uint32_t on;            /* the stream chooses */
    uint32_t sent;          /* the antenna of the samples at the read offset */
    uint32_t pending, at;   /* a change on its way, and the ring offset it takes effect at */
    uint32_t sub;           /* the subframe looked at last */
    uint32_t ticks[ANTENNAS];
    uint32_t x[ANTENNAS];   /* the meters as read last */
#if PK_N3
    uint32_t raw[ANTENNAS]; /* the same before the inner two are taken as off: what the stats report */
#endif
    uint32_t full;          /* what a meter reads at a peak of ANT_FULL, learnt from the frames (0: not yet) */
    uint32_t comb, mate;    /* IQP_F_COMBINE: the second antenna in the mask (the best itself: none) */
    uint32_t smate, next;   /* the second antenna of the samples at the read offset; of the change pending */
    uint32_t mode[ANTENNAS];/* path modes from the radio's start-up calibration: only antennas of one mode pair as [a b] */
    uint32_t dwell;         /* subframes left before a pair may change again */
    uint32_t miss;          /* receivers whose counter stood still at the last read, a bit each */
    uint32_t slow_ofdm;      /* OFDM 4-antenna switched diversity (IQP_F_ANT_SLOW) */
    uint32_t ofdm_cand, ofdm_cand_ms;
} g_pk_ant;
#define ANT_FULL 1650u      /* a peak 2 dB under full scale: 2 to 3 ms later it may clip */

#define DUMP_CTL(mask) (1u | (1u << 8) | ((mask) << 16))
#if PK_N3
/* No antenna is held back by name: one user's A3 read 3 to 15 times the others' power but decoded 7 dB worse (2026-12-20),
 * which may be that unit only. The combination (ap_mrc4.h, AP_MRC4_WHITEN) weighs each by its own noise; the choice of
 * one counts the antenna the viewer measured decoding worse 12 dB less (IQP_F_DOUBT): g_pk_doubt its index + 1, 0 none */
static uint32_t g_pk_doubt;
#define N3_OFDM_DOUBT(i) (g_pk_doubt == (uint32_t)(i) + 1u ? 4u : 0u)
#else
#define N3_OFDM_DOUBT(i) 0u
#endif
#define PK_DWELL 40u        /* ms a combined pair stays */
/* An antenna's entry in L1C's calibration table, group 2: byte 2 its path mode (2 or 3), the start-up calibration's result
 * (read only; the gain session's static analysis and 10 radio starts, 2026-12-09) */
#define L1C_CAL_MODE(a) (TG_CAL_MODE_G2 + (a) * 0x1cu)

COLD static void pk_antenna_read_meters(uint32_t x[ANTENNAS])
{
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t t = REG32(RXDFE_TICKS(i));
        /* 0: it is off. Reads come about once a millisecond, with jitter: two in one tick are a miss, not off (one
         * such took a combined pair's mate for 40 ms, 8 % of frames, 2026-12-09) */
        const uint32_t bit = 1u << i;
        if (t != g_pk_ant.ticks[i]) { x[i] = REG32(RXDFE_POWER(i)) & 0xffffffu; g_pk_ant.miss &= ~bit; }
        else if (!(g_pk_ant.miss & bit)) { x[i] = g_pk_ant.x[i]; g_pk_ant.miss |= bit; }
        else x[i] = 0u;
        g_pk_ant.ticks[i] = t;
#if PK_N3
        /* Goggles N3: only the two its stock radio runs (2 and 3, the outer ones), calibrated. The inner two have no
         * I/Q correction (pk_cal_align): their mirror image falls on the other half of the OFDM carriers. As off */
        g_pk_ant.raw[i] = x[i];
        if (!((N3_OFDM_ANTS >> i) & 1u)) x[i] = 0u;
#endif
        g_pk_ant.x[i] = x[i];
    }
    g_rx_on = (x[0] ? 1u : 0u) | (x[1] ? 2u : 0u) | (x[2] ? 4u : 0u) | (x[3] ? 8u : 0u);
}

COLD static uint32_t pk_antenna_best(void)
{
    uint32_t x[ANTENNAS];
    pk_antenna_read_meters(x);
    return antenna_pick(&g_pk_ant.a, x);
}

/* The second antenna of a combined stream: the strongest of the others that does not clip; the one it has stays until
 * another is 1.5 dB better */
COLD static uint32_t pk_antenna_mate(uint32_t best, uint32_t cur)
{
    uint32_t s[ANTENNAS], pick = best;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        s[i] = (g_pk_ant.mode[i] != g_pk_ant.mode[best]) ? 0u : g_pk_ant.a.over[i] ? (g_pk_ant.x[i] >> 14) + 1u : g_pk_ant.x[i];
        if (i != best && s[i] && (pick == best || s[i] > s[pick])) pick = i;
    }
    if (pick == best) return best;      /* none of its mode on: it alone */
    if (cur != best && s[cur] && s[pick] / 5u * 5u <= (s[cur] / 5u) * 7u) return cur;
    return pick;
}

/* The dump's mask; the ring has the lower antenna of two in the first word of a sample */
static uint32_t pk_antenna_mask(void)
{
    g_pk_ant.next = g_pk_ant.comb ? g_pk_ant.mate : g_pk_ant.a.now;
    return (1u << g_pk_ant.a.now) | (1u << g_pk_ant.next);
}

/* A full frame of one antenna with this peak: what the meters read for a level, so that antenna_pick knows which
 * antennas clip. Only from levels where neither the samples' steps nor clipping bend the ratio. */
COLD static void pk_antenna_scale(uint32_t peak)
{
    const uint32_t x = g_pk_ant.x[g_pk_ant.sent];
    if (peak < 300u || peak > 1400u || x < 4096u) return;
    const uint32_t full = (x >> 8) * ((ANT_FULL * ANT_FULL * 256u) / (peak * peak));   /* x (ANT_FULL / peak)^2 */
    g_pk_ant.full = g_pk_ant.full ? g_pk_ant.full - (g_pk_ant.full >> 4) + (full >> 4) : full;
    g_pk_ant.a.hi = g_pk_ant.full;
    g_pk_ant.a.lo = g_pk_ant.full / 2u;
}

/* Before the ring is armed: the mask to arm it with */
/* Two antennas pair cleanly ([a b] in the ring) only with the same path mode. The mode is the whole part of a delay the
 * radio's start-up I/Q calibration measures, the rest a 4-tap filter; all four come out at 4 +- 0.025 samples, so the
 * mode follows the sign of a tiny offset and differs between antennas and starts (~/goggles-fw/PATH-MODE.md). A mode 3
 * antenna is moved to mode 2 with its filter one tap later: the same delay. Into the result copy too, which the firmware
 * copies into the table again; a radio start brings the calibration back. Forced mode 2 on antenna 1 gave clean pairs
 * at once (2026-12-09). */
#define L1C_CAL_RESULT(a) (TG_CAL_RESULT_G2 + (a) * 0x24u)  /* group 2, + 0x90 receive mode, + 0x94.. taps, + 0xb0 valid */
#if PK_N3
static uint32_t g_cal_st[ANTENNAS][2], g_cal_have;   /* each antenna's I/Q correction as first seen (+0xa4, +0xa8) */
#endif
COLD static void pk_cal_align(void)
{
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t e = REG32(L1C_CAL_MODE(i));
#if PK_N3
        /* The N3 calibrates the two antennas its stock radio uses. The other two get noise for their I/Q correction
         * (+0x10: the imaginary, the real part, Q11), marked as valid: a mirror image as strong as the signal (analog#33,
         * 2026-12-19). Theirs is then none at all */
        const uint32_t iq = REG32(L1C_CAL_MODE(i) + 0x10u);
        const int32_t im = (int16_t)(iq & 0xffffu), re = (int16_t)(iq >> 16);
        if (!(e & 0xffffu) && (re < 1536 || re > 2560 || im < -512 || im > 512)) {
            const uint32_t r = L1C_CAL_RESULT(i);
            if (REG32(r + 0xb0u)) { REG32(r + 0xa4u) = 0u; REG32(r + 0xa8u) = 2048u; }
            REG32(L1C_CAL_MODE(i) + 0x10u) = 2048u << 16;
            g_win_old = WIN_PREPARED;
        }
        /* test (view.c, OPENOFDM/test.txt cal): 0x7e57ca10 no I/Q correction, 0x7e57ca11 the start-up one turned round
         * (2 x none - it), anything else the start-up one as first seen; all four alike */
        {
            const uint32_t r = L1C_CAL_RESULT(i), t = REG32(0x611fff04u);
            if (REG32(r + 0xb0u)) {
                if (!((g_cal_have >> i) & 1u)) {
                    g_cal_st[i][0] = REG32(r + 0xa4u);
                    g_cal_st[i][1] = REG32(r + 0xa8u);
                    g_cal_have |= 1u << i;
                }
                uint32_t im = g_cal_st[i][0], re = g_cal_st[i][1];
                if (t == 0x7e57ca10u)      { im = 0u; re = 2048u; }
                else if (t == 0x7e57ca11u) { im = 0u - im; re = 4096u - re; }
                else if (t == 0x7e57ca12u) {
                    /* the view's trim (cal=3): im, re for each antenna at 0x611fff08, a sum at +0x28; else the start-up one */
                    uint32_t sum = t;
                    for (uint32_t k = 0u; k < 2u * ANTENNAS; k++) sum += REG32(0x611fff08u + 4u * k);
                    const uint32_t ti = REG32(0x611fff08u + 8u * i), tr = REG32(0x611fff0cu + 8u * i);
                    if (sum == REG32(0x611fff28u) && tr - 1600u <= 1000u && ti + 400u <= 800u) { im = ti; re = tr; }
                }
                if (REG32(r + 0xa4u) != im || REG32(r + 0xa8u) != re) {
                    REG32(r + 0xa4u) = im;
                    REG32(r + 0xa8u) = re;
                    g_win_old = WIN_PREPARED;
                }
            }
        }
#endif
        if ((e & 0xffffu) || ((e >> 16) & 0xffu) != 3u) continue;    /* not calibrated, or mode 2 already */
        const uint32_t w1 = REG32(L1C_CAL_MODE(i) + 4u), w2 = REG32(L1C_CAL_MODE(i) + 8u);
        const int32_t c0 = (int16_t)(w1 & 0xffffu), c1 = (int16_t)(w1 >> 16), c2 = (int16_t)(w2 & 0xffffu), c3 = (int16_t)(w2 >> 16);
        const int32_t t3 = c2 + c3;
        if (t3 > 511 || t3 < -512) continue;
        const uint32_t r = L1C_CAL_RESULT(i);
        if ((REG32(r + 0x90u) & 0xffu) == 3u && REG32(r + 0xb0u)) {
            REG32(r + 0x90u) = (REG32(r + 0x90u) & ~0xffu) | 2u;
            REG32(r + 0x94u) = 0u;
            REG32(r + 0x98u) = (uint32_t)c0;
            REG32(r + 0x9cu) = (uint32_t)c1;
            REG32(r + 0xa0u) = (uint32_t)t3;
        }
        REG32(L1C_CAL_MODE(i) + 4u) = (uint32_t)c0 << 16;
        REG32(L1C_CAL_MODE(i) + 8u) = ((uint32_t)c1 & 0xffffu) | (uint32_t)t3 << 16;
        REG32(L1C_CAL_MODE(i)) = (e & ~0xff0000u) | 2u << 16;
        g_win_old = WIN_PREPARED;
    }
}

COLD static uint32_t pk_antenna_start(void)
{
    if (g_pk_ant.comb || g_pk_ant.slow_ofdm) pk_cal_align();
    g_pk_ant.a.started = 0u; g_pk_ant.a.now = 2u; g_pk_ant.a.stay = 0u; g_pk_ant.a.turns = 0u;
    g_pk_ant.a.hi = g_pk_ant.a.lo = g_pk_ant.full = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) g_pk_ant.a.last[i] = g_pk_ant.a.way[i] = g_pk_ant.a.fell[i] = g_pk_ant.a.over[i] = 0u;
    g_pk_ant.pending = 0u;
    g_pk_ant.sub = 99u;
    g_pk_ant.dwell = 0u;
    g_pk_ant.ofdm_cand = 0u;
    g_pk_ant.ofdm_cand_ms = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        g_pk_ant.ticks[i] = REG32(RXDFE_TICKS(i));
        g_pk_ant.mode[i] = (REG32(L1C_CAL_MODE(i)) >> 16) & 0xffu;
    }
    VTASK_DELAY(2);
    g_pk_ant.sent = pk_antenna_best();
    g_pk_ant.mate = g_pk_ant.slow_ofdm ? g_pk_ant.sent : pk_antenna_mate(g_pk_ant.sent, g_pk_ant.sent);
    const uint32_t mask = pk_antenna_mask();
    g_pk_ant.smate = g_pk_ant.next;
    return mask;
}

/* wr: the write offset, sub: bytes of a subframe, len: of the ring */
COLD static void pk_antenna_watch(uint32_t wr, uint32_t sub, uint32_t len)
{
    const uint32_t k = wr / sub, in = wr % sub;
    if (k == g_pk_ant.sub || in < sub / 8u || in > sub * 5u / 8u) return;
    g_pk_ant.sub = k;
    const uint32_t was = g_pk_ant.a.now;
    if (g_pk_ant.pending) return;
    if (g_pk_ant.slow_ofdm) {
        uint32_t x[ANTENNAS], s[ANTENNAS];
        pk_antenna_read_meters(x);
        uint32_t best = 0u;
        for (uint32_t i = 0; i < ANTENNAS; i++) {
            g_pk_ant.a.over[i] = (uint8_t)(g_pk_ant.a.hi && x[i] > g_pk_ant.a.hi ? 1u : x[i] < g_pk_ant.a.lo ? 0u : g_pk_ant.a.over[i]);
            s[i] = (g_pk_ant.a.over[i] ? (x[i] >> 14) + 1u : x[i]) >> N3_OFDM_DOUBT(i);   /* the level as the choice sees it */
            if (s[i] > s[best]) best = i;
        }
        if (g_pk_ant.dwell) g_pk_ant.dwell--;
        if (g_pk_ant.dwell && x[was]) return;
        if (!s[best] || best == was) { g_pk_ant.ofdm_cand_ms = 0u; return; }
        const uint32_t emergency = !x[was] || (g_pk_ant.a.over[was] && !g_pk_ant.a.over[best]) ||
                                   ((x[best] >> N3_OFDM_DOUBT(best)) > (x[was] >> N3_OFDM_DOUBT(was)) * 4u);
        const uint32_t better = emergency || (s[best] > s[was] * 2u);
        if (better) {
            if (best == g_pk_ant.ofdm_cand) g_pk_ant.ofdm_cand_ms++;
            else { g_pk_ant.ofdm_cand = best; g_pk_ant.ofdm_cand_ms = 1u; }
        } else {
            g_pk_ant.ofdm_cand_ms = 0u;
            return;
        }
        if (g_pk_ant.ofdm_cand_ms < (emergency ? 50u : 180u)) return;
        g_pk_ant.a.now = best;
        g_pk_ant.mate = best;
        g_pk_ant.dwell = 300u;
        g_pk_ant.ofdm_cand_ms = 0u;
        REG32(L1C_RXDFE_DUMP_CTL) = DUMP_CTL(1u << best);
        __asm__ volatile("dsb sy\n\t" ::: "memory");
        g_pk_ant.pending = 1u;
        g_pk_ant.at = ((k + 2u) * sub) % len;
        return;
    }
    const uint32_t to = pk_antenna_best();
    const uint32_t mate = g_pk_ant.comb ? pk_antenna_mate(to, g_pk_ant.mate) : g_pk_ant.mate;
    if (to == was && mate == g_pk_ant.mate) return;
    /* A pair is combined, so the weaker of the two costs little: it stays PK_DWELL ms, unless both of it fall far below the
     * best (close to the quad they changed up to 87 times a second, each change a seam in the picture, 2026-12-09) */
    if (g_pk_ant.comb) {
        const uint32_t xa = g_pk_ant.x[was], xb = g_pk_ant.x[g_pk_ant.mate], xt = g_pk_ant.x[to];
        if (g_pk_ant.dwell && (xa > xt / 8u || xb > xt / 8u)) { g_pk_ant.dwell--; g_pk_ant.a.now = was; return; }  /* the pick undone */
        g_pk_ant.dwell = PK_DWELL;
    }
    g_pk_ant.mate = mate;
    REG32(L1C_RXDFE_DUMP_CTL) = DUMP_CTL(pk_antenna_mask());
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    g_pk_ant.pending = 1u;
    g_pk_ant.at = ((k + 2u) * sub) % len;
}

/* One D-cache operation on every line of the cache, by set and way (DCISW or DCCISW) */
static void pk_dcache_all(uint32_t reg)
{
    REG32(SCB_CSSELR) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    const uint32_t id = REG32(SCB_CCSIDR);
    const uint32_t sets = (id >> 13) & 0x7fffu, ways = (id >> 3) & 0x3ffu;
    for (uint32_t st = 0; st <= sets; st++)
        for (uint32_t w = 0; w <= ways; w++) REG32(reg) = (st << 5) | (w << 30);
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* MPU R13: write-back cacheable Normal memory over the ring and the frame buffer,
 * 0x732c0000..0x733bffff (2 MiB at 0x73200000 with subregions 0, 1, 2, 7 off). It takes
 * priority over R12, the hook's non-cacheable window on all of SHARERAM.
 * MPU R14: write-through no-write-allocate over CP_OUT_SLOT0/1 (0x611d0000..0x611effff,
 * subregions 5 and 6 of 512 KiB at 0x61180000) for burst L1D reads during usb_send_all. */
COLD static void pk_cache_regions(int on)
{
    __asm__ volatile("cpsid i" ::: "memory");
    REG32(MPU_RBAR) = 0x73200000u | 0x10u | 13u;
    REG32(MPU_RASR) = on ? (uint32_t)TG_RING_MPU_RASR : 0u;
#if TG_CP_LAYOUT == 2
    /* N3: 64 KiB at 0x611f0000, subregions 0..5 (the two 24 KiB slots), not the CP's .bss and the control page */
    REG32(MPU_RBAR) = 0x611f0000u | 0x10u | 14u;   /* the N3's seize flag is in R15 */
    REG32(MPU_RASR) = on ? 0x1302c01fu : 0u;
#else
    REG32(MPU_RBAR) = 0x61180000u | 0x10u | 14u;
    REG32(MPU_RASR) = on ? 0x13029f25u : 0u;
#endif
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\tcpsie i" ::: "memory");
}

static void pk_cache_on(void)
{
    pk_cache_regions(1);
    if (!(REG32(SCB_CCR) & SCB_CCR_DC)) {
        pk_dcache_all(SCB_DCISW);               /* its contents are undefined until invalidated */
        REG32(SCB_CCR) |= SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    }
}

/* Back to how stock runs: cache off and empty, regions gone */
static void pk_cache_off(void)
{
    if (REG32(SCB_CCR) & SCB_CCR_DC) {
        pk_dcache_all(SCB_DCCISW);              /* write back what is dirty before disabling cache */
        REG32(SCB_CCR) &= ~SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    }
    pk_cache_regions(0);
}

/* Drop [addr, addr + len) from the D-cache so the next reads fetch what the DMA wrote.
 * The ring is never written by this core, so there is nothing dirty to lose. */
static void pk_dcache_invalidate(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCIMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Write [addr, addr + len) back to RAM, where the USB controller reads it */
static void pk_dcache_clean(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCCMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

static void pk_cycle_counter_start(void)
{
    REG32(DEMCR)   |= 1u << 24;         /* TRCENA */
    REG32(DWT_LAR)  = 0xc5acce55u;
    REG32(DWT_CTRL) |= 1u;              /* CYCCNTENA */
}

static uint32_t pk_cycles_per_tick(void)
{
    uint32_t t = XTASK_GET_TICK(), guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    const uint32_t c0 = REG32(DWT_CYCCNT);
    t = XTASK_GET_TICK();
    guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    return REG32(DWT_CYCCNT) - c0;
}

/* Samples after the receive filter, into a ring of PK_RING_LEN */
COLD static void pk_ring_arm(uint32_t base, uint32_t ant_mask)
{
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    seize_gate(0);
    VTASK_DELAY(2);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
    REG32(base + 0x28u) = PK_RING_LEN;
    REG32(base + 0x2cu) = PK_RING_BASE;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(base + 0x30u) = 0u;

    REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
    REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (1u << 8) | (ant_mask << 16);

    for (uint32_t w = 0; w < 100u; w++) {
        const uint32_t cur = REG32(base + 0x5cu);
        if (cur >= PK_RING_BASE && cur < PK_RING_BASE + PK_RING_LEN) { seize_gate(1); break; }
        VTASK_DELAY(1);
    }
}

COLD static void pk_ring_stop(uint32_t base)
{
    search_release();
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    seize_gate(0);          /* after the dump, as OpenN3Display: O4's detector takes the receiver */
    g_pk_armed = 0u;
}

/* Is the ring still the one a packed stream armed? (Any other capture command re-arms it
 * with its own geometry or stops it.) */
static int pk_ring_is_ours(uint32_t base)
{
    const uint32_t wr = REG32(base + 0x5cu);
    return g_pk_armed &&
           REG32(base + 0x28u) == PK_RING_LEN && REG32(base + 0x2cu) == PK_RING_BASE &&
           (REG32(L1C_RXDFE_DUMP_CTL + 0x00u) & 1u) != 0u &&
           wr >= PK_RING_BASE && wr < PK_RING_BASE + PK_RING_LEN;
}

/* The hot loops: 16 samples per round, four ring words in (one cache line at bw=4) and one
 * word out at a time, everything in registers (the stack is uncached RAM too). One instance
 * per format and ring layout. At stride 4 a step of four samples spans two cache lines, and
 * fetching them three steps ahead instead of one took the packer from 21.5 to 19.5 core cycles
 * per sample at bw=5 (measured 2026-12-08, with the whole-cache maintenance of pk_pack).
 * Returns max(|I|, |Q|) over every 16th sample. */
#define PK_B44(w, sh)  (((((w) >> (sh)) & 15u) << 4) | (((w) >> (sh) >> 16) & 15u))

#define PK_SPAN_FN(NAME, STRIDE, BYTE)                                                  \
__attribute__((noinline))                                                               \
static uint32_t NAME(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst) \
{                                                                                       \
    uint32_t pk = 0u;                                                                   \
    for (const uint32_t *const end = src + rounds * 16u * (STRIDE); src != end;) {      \
        const uint32_t w = src[0];                                                      \
        IQP_PEAK_UPDATE(pk, w);                                                         \
        for (const uint32_t *const e4 = src + 16u * (STRIDE); src != e4;) {             \
            uint32_t v, acc;                                                            \
            __builtin_prefetch((const uint8_t *)src + ((STRIDE) > 2 ? 192 : 64), 0, 0); \
            if ((STRIDE) > 2) __builtin_prefetch((const uint8_t *)src + 224, 0, 0);     \
            v = src[0];             acc  = BYTE(v, shift);                              \
            v = src[STRIDE];        acc |= BYTE(v, shift) << 8;                         \
            v = src[2 * (STRIDE)];  acc |= BYTE(v, shift) << 16;                        \
            v = src[3 * (STRIDE)];  acc |= BYTE(v, shift) << 24;                        \
            src += 4 * (STRIDE);                                                        \
            *dst++ = acc;                                                               \
        }                                                                               \
    }                                                                                   \
    return pk;                                                                          \
}
PK_SPAN_FN(pk_span44_1, 1, PK_B44)
PK_SPAN_FN(pk_span44_2, 2, PK_B44)

/* OpenOFDM 20.48 MS/s (3:2 decimation of bw=5 30.72 MS/s, stride 3 words = 12 bytes per output sample):
 * 3 input samples (s0, s1, s2 at src[0], src[2], src[4]) -> 2 output samples at uniform 1.5-sample spacing:
 *   o0 = (3*s0 + s1)/4 at t=0.25,  o1 = (s1 + 3*s2)/4 at t=1.75
 * Both phases have identical magnitude response (zero periodic image) and use 2 shadd16 instructions each. */
__attribute__((noinline))
static uint32_t pk_span44_3(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 48u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (const uint32_t *const e4 = src + 48u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 192, 0, 0);
            uint32_t s0 = src[0], s1 = src[2], s2 = src[4];
            uint32_t o0 = iqp_shadd16(s0, iqp_shadd16(s0, s1));
            uint32_t o1 = iqp_shadd16(s2, iqp_shadd16(s1, s2));
            uint32_t acc = iqp_b44_sat(o0, shift) | (iqp_b44_sat(o1, shift) << 8);
            s0 = src[6]; s1 = src[8]; s2 = src[10];
            o0 = iqp_shadd16(s0, iqp_shadd16(s0, s1));
            o1 = iqp_shadd16(s2, iqp_shadd16(s1, s2));
            acc |= (iqp_b44_sat(o0, shift) << 16) | (iqp_b44_sat(o1, shift) << 24);
            src += 12;
            *dst++ = acc;
        }
    }
    return pk;
}
/* OpenOFDM Wideband 30.72 MS/s direct (bw=5 tap=1, stride 2 words = 8 bytes per sample). */
__attribute__((noinline))
static uint32_t pk_span44_2_ofdm30(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 32u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (const uint32_t *const e4 = src + 32u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 128, 0, 0);
            uint32_t acc = iqp_b44_sat(src[0], shift) | (iqp_b44_sat(src[2], shift) << 8) |
                           (iqp_b44_sat(src[4], shift) << 16) | (iqp_b44_sat(src[6], shift) << 24);
            src += 8;
            *dst++ = acc;
        }
    }
    return pk;
}

#if !PK_N3
/* OpenOFDM Wideband native RXDFE 27.000 MS/s direct IQ66 (stride 2 words = 8 bytes/sample, 16 samples -> 24 bytes = 6 words). */
__attribute__((noinline))
static uint32_t pk_span66_2_ofdm27(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 32u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (uint32_t j = 0u; j < 2u; j++) {
            __builtin_prefetch((const uint8_t *)src + 128, 0, 0);
            __builtin_prefetch((const uint8_t *)src + 160, 0, 0);
            const uint32_t p0 = iqp_b66_sat(src[0],  shift) | (iqp_b66_sat(src[2],  shift) << 12);
            const uint32_t p1 = iqp_b66_sat(src[4],  shift) | (iqp_b66_sat(src[6],  shift) << 12);
            const uint32_t p2 = iqp_b66_sat(src[8],  shift) | (iqp_b66_sat(src[10], shift) << 12);
            const uint32_t p3 = iqp_b66_sat(src[12], shift) | (iqp_b66_sat(src[14], shift) << 12);
            src += 16;
            dst[0] = p0 | (p1 << 24);
            dst[1] = (p1 >> 8) | (p2 << 16);
            dst[2] = (p2 >> 16) | (p3 << 8);
            dst += 3;
        }
    }
    return pk;
}
#endif
static uint32_t g_pk_peak2[2];  /* unused in OpenOFDM IQ44 hook */

/* Four antennas (IQP_FMT_IQ8X4): the ring's 8-byte records as they are at bw=4 (stride 2), two of them averaged byte by
 * byte at bw=5 (stride 4). The dump engine writes 8-bit I/Q for a mask of three or four antennas (2026-12-09). */
__attribute__((noinline))
static void pk_span8x4_2(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        __asm__ volatile("pld [%0, #256]" :: "r"(src));
        d[0] = src[0]; d[1] = src[1]; d[2] = src[2]; d[3] = src[3];
        d[4] = src[4]; d[5] = src[5]; d[6] = src[6]; d[7] = src[7];
        src += 8; d += 8;
    }
}
__attribute__((noinline))
static void pk_span8x4_4(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        uint32_t a, b;
        __asm__ volatile("pld [%0, #1024]" :: "r"(src));
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[0]), "r"(src[2]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[1]), "r"(src[3]));
        d[0] = a; d[1] = b;
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[4]), "r"(src[6]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[5]), "r"(src[7]));
        d[2] = a; d[3] = b;
        src += 8; d += 4;
    }
}
/* the largest |byte| of a record, on the 16-bit scale (the engine's bytes are about the 16-bit values >> 4) */
static uint32_t pk_peak8(uint32_t w0, uint32_t w1)
{
    uint32_t m = 0u;
    for (uint32_t j = 0; j < 4u; j++) {
        const int32_t x = (int8_t)(w0 >> (8u * j)), y = (int8_t)(w1 >> (8u * j));
        const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
        m = ax > m ? ax : m; m = ay > m ? ay : m;
    }
    return m << 4;
}

static uint32_t pk_span(const uint32_t *src, uint32_t stride, uint32_t n, uint32_t fmt,
                        uint32_t shift, uint8_t *dst)
{
    if (fmt == IQP_FMT_IQ8X4) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        const uint32_t whole = stride == 4u ? n & ~1u : n & ~3u;
        if (whole) {
            if (stride == 4u) pk_span8x4_4(src, d, d + whole * 2u);
            else              pk_span8x4_2(src, d, d + whole * 2u);
        }
        for (uint32_t i = whole; i < n; i++) {
            const uint32_t *x = src + i * stride;
            uint32_t a = x[0], b = x[1];
            if (stride == 4u) { __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(x[0]), "r"(x[2])); __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(x[1]), "r"(x[3])); }
            d[2u * i] = a; d[2u * i + 1u] = b;
        }
        uint32_t pk = 0u;
        for (uint32_t i = 0; i < n; i += 32u) { const uint32_t p = pk_peak8(src[i * stride], src[i * stride + 1u]); pk = p > pk ? p : pk; }
        return pk;
    }
#if !PK_N3     /* the N3 packs IQ66 only on its second core (its radio's own 27 MS/s is off): room for the rest */
    if (fmt == IQP_FMT_IQ66_27M) {
        if (shift > IQP_SHIFT_MAX_IQ66) shift = IQP_SHIFT_MAX_IQ66;
        uint32_t pk = 0u, k = 0u;
        uint8_t *d = dst;
        /* Align d to 4 bytes (at most 3 pairs since gcd(3, 4) == 1) so the fast 16-sample loop runs even after a wrap. */
        while (k + 1u < n && ((uintptr_t)d & 3u) != 0u) {
            const uint32_t s0 = src[k * 2u], s1 = src[k * 2u + 2u];
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, s0);
            const uint32_t v = iqp_b66_sat(s0, shift) | (iqp_b66_sat(s1, shift) << 12);
            d[0] = (uint8_t)(v & 0xffu);
            d[1] = (uint8_t)((v >> 8) & 0xffu);
            d[2] = (uint8_t)((v >> 16) & 0xffu);
            d += 3;
            k += 2u;
        }
        const uint32_t rounds = (n - k) / 16u;
        if (rounds) {
            const uint32_t p = pk_span66_2_ofdm27(src + k * 2u, rounds, shift, (uint32_t *)(void *)d);
            if (p > pk) pk = p;
            k += rounds * 16u;
            d += rounds * 24u;
        }
        for (; k + 1u < n; k += 2u) {
            const uint32_t s0 = src[k * 2u], s1 = src[k * 2u + 2u];
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, s0);
            const uint32_t v = iqp_b66_sat(s0, shift) | (iqp_b66_sat(s1, shift) << 12);
            d[0] = (uint8_t)(v & 0xffu);
            d[1] = (uint8_t)((v >> 8) & 0xffu);
            d[2] = (uint8_t)((v >> 16) & 0xffu);
            d += 3;
        }
        return pk;
    }
#endif
    if (fmt == IQP_FMT_IQ44_30M || fmt == IQP_FMT_IQ44_27M) {
        if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
        uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
        if (rounds) pk = pk_span44_2_ofdm30(src, rounds, shift, (uint32_t *)(void *)dst);
        for (uint32_t k = rounds * 16u; k < n; k++) {
            const uint32_t w = src[k * 2u];
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, w);
            dst[k] = (uint8_t)iqp_b44_sat(w, shift);
        }
        return pk;
    }
    if (fmt == IQP_FMT_IQ44_20M) {
        if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
        uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
        if (rounds) pk = pk_span44_3(src, rounds, shift, (uint32_t *)(void *)dst);
        for (uint32_t k = rounds * 16u; k + 1u < n; k += 2u) {
            const uint32_t *x = src + k * 3u;
            if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, x[0]);
            const uint32_t o0 = iqp_shadd16(x[0], iqp_shadd16(x[0], x[2]));
            const uint32_t o1 = iqp_shadd16(x[4], iqp_shadd16(x[2], x[4]));
            dst[k] = (uint8_t)iqp_b44_sat(o0, shift);
            dst[k + 1u] = (uint8_t)iqp_b44_sat(o1, shift);
        }
        return pk;
    }
    if (shift > IQP_SHIFT_MAX_IQ44) shift = IQP_SHIFT_MAX_IQ44;
    uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
    if (rounds) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        if (stride == 2u)      pk = pk_span44_2(src, rounds, shift, d);
        else if (stride == 1u) pk = pk_span44_1(src, rounds, shift, d);
        /* (stride 4 is the analog mod's: the loop below does it, there is no room for its own) */
        else rounds = 0u;
    }
    for (uint32_t k = rounds * 16u; k < n; k++) {
        const uint32_t w = src[k * stride];
        if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, w);
        dst[k] = (uint8_t)PK_B44(w, shift);
    }
    return pk;
}

/* Pack n samples from ring offset *rd into dst, following the ring around its end.
 * Returns the level (max |I|, |Q| of a sparse scan).
 * The 8 KiB D-cache is cleaned and emptied by set and way (256 operations) rather than the span
 * invalidated by line (one per 32 bytes: 4088 per frame at bw=5): 25.2 against 21.5 core cycles
 * per sample at bw=5, 13.8 against 12.4 at bw=4 (measured 2026-12-08). Cleaning keeps what
 * the frame buffer already holds when a span follows the ring around its end. */
static uint32_t pk_pack(uint32_t *rd, uint32_t n, uint32_t stride, uint32_t fmt, uint32_t shift,
                        uint32_t cached, uint8_t *dst)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u, off = *rd;
    while (n > 0u) {
        uint32_t span = (PK_RING_LEN - off) / step;
        if (span == 0u) { off = 0u; continue; }
        if (span > n) span = n;
        if ((fmt == IQP_FMT_IQ44_20M || fmt == IQP_FMT_IQ66_27M) && (span & 1u) && span > 1u) span--;
        /* the ring's lines in the cache are older than what the DMA wrote: the whole cache, or for a raw frame only the
         * span about to be read (the whole cache would also write back the frame being built, 4 bytes a sample) */
        if (cached && (fmt == IQP_FMT_PH8X2 || fmt == IQP_FMT_IQ8X4)) pk_dcache_invalidate(PK_RING_BASE + off, span * step);
        else if (cached) pk_dcache_all(SCB_DCCISW);
        const uint32_t p = pk_span((const uint32_t *)(uintptr_t)(PK_RING_BASE + off), stride, span,
                                   fmt, shift, dst);
        if (p > pk) pk = p;
        dst += (fmt == IQP_FMT_IQ66_27M) ? ((span >> 1) * 3u)
             : span * (fmt == IQP_FMT_IQ8X4 ? 8u : fmt == IQP_FMT_PH8X2 ? 2u : 1u);
        n   -= span;
        off += span * step;
        if (off >= PK_RING_LEN) off = 0u;
    }
    *rd = off;
    return pk;
}

/* Level of the n samples at ring offset rd (sparse scan), to pick the shift of a
 * frame that has no previous frame to go by: the first, the first after a pause (the gain may be another one) and
 * the first of another antenna, which is stronger by what made us change (recorded: 1 to 13 dB; a shift that is too
 * small wraps every sample of the frame, and one such frame in twenty leaves no picture) */
static uint32_t pk_level(uint32_t rd, uint32_t n, uint32_t stride)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u;
    for (uint32_t k = 0; k < n; k += 16u) {
        uint32_t off = rd + k * step;
        if (off >= PK_RING_LEN) off -= PK_RING_LEN;
        const uint32_t w = *(const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + off);
        IQP_PEAK_UPDATE(pk, w);
    }
    return pk;
}

/* ---- Sparrow2 CP (624 MHz Cortex-M7) offload helpers ---- */
static uint32_t g_cp_pending_seq;

COLD static int cp_is_ready(void)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (cp->cp_ready != CP_READY_MAGIC) return 0;
    if (g_cp_pending_seq != 0u) {
        if (cp->done_seq != g_cp_pending_seq) return 0;
        g_cp_pending_seq = 0u;
    }
    return 1;
}

COLD static uint32_t cp_start_job(uint32_t op, uint32_t flg, uint32_t ring_base, uint32_t ring_len,
                                  uint32_t in_rd, uint32_t dst, uint32_t n_out, uint32_t shift, uint32_t active)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (!cp_is_ready()) return 0u;
    uint32_t seq = cp->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    cp->op          = op;
    cp->flags       = flg;
    cp->ring_base   = ring_base;
    cp->ring_len    = ring_len;
    cp->in_rd       = in_rd;
    cp->dst_addr    = dst;
    cp->n_out       = n_out;
    cp->shift       = shift;
    cp->active_hint = active;
    cp->magic       = CP_CTRL_MAGIC;
    __asm__ volatile("dsb sy" ::: "memory");
    cp->req_seq     = seq;
    return seq;
}

COLD static uint32_t cp_wait_job(uint32_t seq)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    const uint32_t t0 = XTASK_GET_TICK();
    while (cp->done_seq != seq) {
        const uint32_t dt = XTASK_GET_TICK() - t0;
        if (dt > 40u) { g_cp_pending_seq = seq; return 0u; }
        if (dt >= 10u) VTASK_DELAY(1);
    }
    __asm__ volatile("dmb sy" ::: "memory");
    return 1u;
}

COLD static uint32_t cp_run_job(uint32_t op, uint32_t active)
{
    const uint32_t seq = cp_start_job(op, 0u, 0u, 0u, 0u, 0u, 0u, 0u, active);
    return seq ? cp_wait_job(seq) : 0u;
}

static inline uint32_t ofdm27_in_bytes(uint32_t take)
{
    return (take + (224u + 31u * take) / 225u + 4u) * 8u;
}

/* Decode the common arguments of the two packed commands */
COLD static void pk_args(uint32_t *ant_mask, uint32_t *n, uint32_t flags, uint32_t *fmt, uint32_t *stride,
                         uint32_t *cp_on, uint32_t *hw27)
{
    const uint32_t bw = (flags >> 8) & 15u;
    if (*ant_mask == 0u) *ant_mask = 0x04u;
    if (*n == 0u) *n = 32752u;
    if (*n > IQP_FRAME_MAX) *n = IQP_FRAME_MAX;
    /* Quad MRC4 (IQP_F_FOUR + 0x0f) uses 30.72 MS/s ring + ap_mrc4 + CP polyphase; single-antenna
     * (or AP-only fallback when CP is absent) uses Sparrow2's native RXDFE 27.000 MS/s resampler. */
    const uint32_t want_mrc4 = ((flags & IQP_F_FOUR) && *ant_mask == 0x0fu &&
                                (flags & IQP_F_OFDM27_CP) && cp_is_ready()) ? 1u : 0u;
    *hw27  = (bw == 5u && !want_mrc4 && (flags & IQP_F_OFDM27_HW) && l1c_resamp_27m_supported()) ? 1u : 0u;
    *cp_on = (!*hw27 && (flags & IQP_F_OFDM27_CP) && cp_is_ready()) ? 1u : 0u;
#if PK_N3
    /* The N3 combines four straight to 4 bits at 30.72 MS/s, one byte a record as one antenna's IQP_FMT_IQ44_30M (the
     * goggles resample): the CP and this core share each frame. Without the CP: one antenna, the same format */
    const uint32_t n3_mrc = want_mrc4;
#else
    const uint32_t n3_mrc = 0u;
#endif
    if ((*hw27 || *cp_on) && !n3_mrc) {
        *fmt = IQP_FMT_IQ66_27M;
        uint32_t max_n = (((CP_OUT_SLOT_MAX - (uint32_t)sizeof(struct iqp_frame_hdr)) / 3u) * 2u) & ~1u;
        if (*n > max_n) *n = max_n;
        *n &= ~1u;
        if (*n < 2u) *n = 2u;
#ifdef HOOK_PAIR
        /* asked for in samples at 12 bits, sent at 20: as many as the same transfer holds, less the weights */
        if (want_mrc4) { *fmt = IQP_FMT_PAIR55; *n = *n > 128u ? (*n * 3u / 5u - 16u) & ~63u : 64u; }
#endif
    } else {
        *fmt = (n3_mrc || (flags & IQP_F_OFDM30)) ? IQP_FMT_IQ44_30M :
               (flags & IQP_F_OFDM20) ? IQP_FMT_IQ44_20M :
               (flags & IQP_F_IQ44) ? IQP_FMT_IQ44 :
               ((flags & IQP_F_FOUR) && *ant_mask == 0x0fu) ? IQP_FMT_IQ8X4 :
               ((flags & IQP_F_COMBINE) && *ant_mask == 0x0fu) ? IQP_FMT_PH8X2 : IQP_FMT_PHASE8;
        const uint32_t bpp = (*fmt == IQP_FMT_IQ8X4) ? 8u : (*fmt == IQP_FMT_PH8X2) ? 2u : 1u;
        const uint32_t pre = (*fmt == IQP_FMT_PH8X2) ? IQP_PH8X2_PRELUDE : 0u;
        uint32_t total = (*n * bpp + pre + (uint32_t)sizeof(struct iqp_frame_hdr)) & ~1023u;
        if (total < 1024u) total = 1024u;
        *n = (total - pre - (uint32_t)sizeof(struct iqp_frame_hdr)) / bpp;
    }
    *stride = (*fmt == IQP_FMT_IQ44_20M) ? 3u : (*fmt == IQP_FMT_IQ44_30M || *fmt == IQP_FMT_IQ44_27M || *fmt == IQP_FMT_IQ88_27M || *fmt == IQP_FMT_IQ66_27M) ? 2u : ((flags >> 12) & 15u);
    if (*stride != 1u && *stride != 3u && *stride != 4u) *stride = 2u;
#ifdef HOOK_PAIR
    if (*fmt == IQP_FMT_PAIR55) *stride = 2u;
#endif
}

COLD static uint32_t pk_ring_len(uint32_t flags, uint32_t hw27)
{
    if (hw27) return 3u * PK_SUBFRAME_27M;
    const uint32_t ms = (flags >> 16) & 15u;
    return (ms >= 1u && ms <= PK_RING_MS) ? ms * PK_SUBFRAME : PK_RING_MAX;
}

/* A fresh start: the ring stopped, then the bw code if one was asked for, then armed.
 * Only 4 (10 MHz) and 5 (20 MHz) are accepted by L1C; bw=3 and bw=6 crash/halt L1C. */
#if TUNE_LAYOUT == 2
/* Only slot 1 gets a bandwidth, and the search may be held on slot 0, so another one takes a tune. The byte changes while the
 * search is on slot 0: OpenN3Display saw the L1 core stop in one of 3 to 5 changes under an open slot. Where the search does
 * not go there nothing is changed, and the stream does not begin (n3_clean). From tinkerglass-mod-analog#33. */
COLD static void n3_bandwidth(uint32_t bw)
{
    const uint32_t nf = n3_wanted();
    if (n3_slot_bw(REG32(TUNE_SCAN_BW), 1u) == bw || !is_valid_nf(nf)) return;
    n3_hold(0u);
    for (uint32_t ms = 0; ((REG32(TG_TUNE_SLOT_NOW_AT) >> 8) & 0xffu) != 0u; ms++) {
        if (ms == 600u) return;
        if (ms % 40u == 0u) REG32(TG_TUNE_SLOT_MS_AT) = 0u;
        VTASK_DELAY(1);
    }
    VTASK_DELAY(35);
    (void)set_bw_code(bw);
    (void)tune_5g_sync(nf, NULL);       /* n3_clean looks whether it got there */
}
#endif

COLD static void pk_start(uint32_t base, uint32_t ant_mask, uint32_t flags, uint32_t hw27, uint32_t rf_changed)
{
    const uint32_t bw = (flags >> 8) & 15u;
    pk_ring_stop(base);
#if TUNE_LAYOUT == 2
    (void)hw27; (void)rf_changed;
    if (bw == 4u || bw == 5u) n3_bandwidth(bw);
#else
    if (bw == 5u) {
        (void)l1c_set_rx_wideband((flags & IQP_F_WIDE_RF) != 0u);
        (void)l1c_set_rx_resamp_27m(hw27 != 0u);
        (void)l1c_set_rx_nco_500k((flags & IQP_F_NCO_500K) != 0u);
    } else if (bw == 4u) {
        l1c_restore_rx_stock();
    }
    if (bw == 4u || bw == 5u) {
        if (REG32(G3_SCAN_SLOT0_A) >> 16 != bw || rf_changed) g_win_old = WIN_PREPARED;
        /* If already parked at bw=5 and LPF/ChFIR/resampler/NCO changed (e.g. probe_channel -> wideband),
         * bounce bw=4 -> bw=5 so L1C is guaranteed to rebuild RXDFE descriptors and re-commit RFIC SPI. */
        if (bw == 5u && rf_changed && (((REG32(L1C_RF_CUR_NF) >> 16) & 0xffu) == 5u)) {
            (void)set_bw_code(4u);
            VTASK_DELAY(25);
        }
        (void)set_bw_code(bw);
        if (bw == 5u ? code_swap(L1C_RX_COUNT, L1C_RX_COUNT_STOCK, L1C_RX_COUNT_ALL)
                     : code_swap(L1C_RX_COUNT, L1C_RX_COUNT_ALL, L1C_RX_COUNT_STOCK)) g_win_old = WIN_PREPARED;
        if (TG_CAPS_WIDE && bw == 5u && REG32(L1C_SEARCH_STATE_REG) == 2u) {
            REG32(L1C_SEARCH_STATE_REG) = 1u;
            __asm__ volatile("dsb sy\n\t" ::: "memory");
        }
        g_win.on = g_win.still = 0u;
        for (uint32_t i = 0; i < (bw == 5u ? 60u : 20u); i++) { VTASK_DELAY(1); win_watch(); }
    }
#endif
    if (flags & IQP_F_HOLD) search_hold(600u);
    pk_ring_arm(base, ant_mask);
}

COLD static void pk_stats_init(struct iqp_stats *st)
{
    volatile uint32_t *w = (volatile uint32_t *)st;     /* no memset in this image */
    for (uint32_t i = 0; i < sizeof(*st) / 4u; i++) w[i] = 0u;
    st->magic = IQP_STATS_MAGIC;
}

/* The frame buffer of this command and whether the cache is in play */
COLD static uint8_t *pk_buffers(uint32_t flags, uint32_t *cached)
{
    *cached = (flags & IQP_F_CACHED) ? 1u : 0u;
    if (*cached && !(flags & IQP_F_SLOWBUF)) return (uint8_t *)(uintptr_t)PK_OUT_CACHED;
    return g_stream_buf;
}

/* ---- Receiver pauses ----
 * The stock radio stops the receiver for whole milliseconds (6, 9 or 14 at a time, about
 * 13 times a second on the G3): the DMA's write pointer then stands at a subframe boundary
 * and the samples of that time are never written. The stream says where and for how long,
 * so that the video decoder can keep its line and field timing across the hole.
 * A pause is measured from the write pointer alone: whenever it is observed, the time since
 * the last observation less the time the DMA needed for the bytes written in between is
 * time it stood still. */
static struct {
    uint32_t valid;
    uint32_t w, t;          /* last observation: ring offset of the write pointer, core cycles */
    uint32_t cpt;           /* core cycles per millisecond */
    uint32_t c4k;           /* core cycles in which the DMA writes 4096 ring bytes */
    int32_t  acc;           /* cycles the pointer has stood still */
    uint32_t open;          /* a pause is being measured */
    uint32_t stood;         /* ... and the pointer has been seen standing */
    uint32_t pos;           /* ring offset it happened at */
    uint32_t pend_ms;       /* a finished pause not yet passed on to the stream (0 = none) */
    uint32_t pend_pos;
} g_pk_gw;

static void pk_gap_watch(uint32_t wr, uint32_t now)
{
    if (!g_pk_gw.valid) {
        g_pk_gw.valid = 1u; g_pk_gw.w = wr; g_pk_gw.t = now;
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const uint32_t dw = (wr >= g_pk_gw.w) ? wr - g_pk_gw.w : wr + PK_RING_LEN - g_pk_gw.w;
    const uint32_t dt = now - g_pk_gw.t;
    g_pk_gw.w = wr;
    g_pk_gw.t = now;
    const uint32_t laps = g_pk_sub ? (PK_RING_LEN / g_pk_sub) : 0u;
    const uint32_t dt_lim = (laps > 1u) ? (laps - 1u) * g_pk_gw.cpt : (g_pk_gw.cpt * 3u) / 4u;
    if (dt > dt_lim) {
        /* not looked at for most of a lap: the bytes written are no longer known */
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const int32_t slack = (int32_t)dt - (int32_t)(((dw >> 6) * g_pk_gw.c4k) >> 6);
    if (!g_pk_gw.open) {
        if (slack > (int32_t)(g_pk_gw.cpt / 16u)) g_pk_gw.acc += slack;
        else                                      g_pk_gw.acc = 0;
        if (g_pk_gw.acc <= (int32_t)(g_pk_gw.cpt / 2u)) return;
        /* Half a millisecond unaccounted for. If the pointer stands, it stands where the
         * pause began (measured: 0, 32 or 64 bytes past a subframe boundary); if it moved,
         * the pause began at the last boundary and may or may not be over: the next
         * observation tells. */
        g_pk_gw.open = 1u;
        g_pk_gw.stood = (dw == 0u) ? 1u : 0u;
        g_pk_gw.pos = (dw == 0u) ? (wr & ~15u) : wr - wr % g_pk_sub;
        return;
    }
    g_pk_gw.acc += slack;
    if (dw == 0u) {
        if (!g_pk_gw.stood) { g_pk_gw.stood = 1u; g_pk_gw.pos = wr & ~15u; }
        return;
    }
    const uint32_t ms = ((uint32_t)g_pk_gw.acc + g_pk_gw.cpt / 2u) / g_pk_gw.cpt;
    if (ms > 0u) {
        /* (a pause still waiting to be passed on cannot happen: they are 30 ms apart) */
        g_pk_gw.pend_ms  = ms;
        g_pk_gw.pend_pos = g_pk_gw.pos;
    }
    g_pk_gw.open = 0u;
    g_pk_gw.acc = 0;
}

/* Until `cycles` after `from`. A round takes more than 4 of them: ends also if the counter stands still. */
static void pk_spin(uint32_t from, uint32_t cycles)
{
    for (uint32_t i = 0; i < cycles / 4u && REG32(DWT_CYCCNT) - from < cycles; i++) { }
}

#define PK_LATE  5u              /* a frame may be this part of a ms late for the sake of the other tasks */
static uint32_t g_pk_tick;      /* core cycles at a tick */
#define PK_SPINS 4u             /* short waits for one frame, then a tick: the writer may have stopped */

#if PK_N3
/* ---- Goggles N3 (tinkerglass-mod-analog#33, from analog-n3 and OpenN3Display) ---- */
/* USB bulk IN pool widening (read in f_bulk's write on 01.00.0900: its pool calls; dev+0x98 is the pool base). Stock requests
 * hold 2 KiB; up to 4 of them get buffers in hook .bss that take a whole frame: frames on the N3 are 16 KiB at the most. */
#define USB_POOL_GET_N3 ((void *(*)(void *, uint32_t))TG_SYMBOLS_POOL_GET)
#define USB_POOL_PUT_N3 ((void (*)(void *))TG_SYMBOLS_POOL_PUT)
#define USB_N3_BIG_N    4u
#define USB_N3_BIG_SZ   16384u
static uint8_t g_n3_tx_big[USB_N3_BIG_N][USB_N3_BIG_SZ] __attribute__((aligned(32)));
static uint32_t g_n3_tx_used;
COLD static uint32_t usb_pool_widen_n3(void *dev)
{
    const uint32_t pbase = REG32((uintptr_t)dev + 0x98u);
    if (pbase < 0x20000000u || pbase >= 0x62000000u || (pbase & 3u)) return 0u;
    void *pool = (void *)(uintptr_t)(pbase + 4u);
    uint32_t *got[8];
    uint32_t n = 0u;
    while (n < 8u) { uint32_t *r = (uint32_t *)USB_POOL_GET_N3(pool, 0u); if (!r) break; got[n++] = r; }
    for (uint32_t i = 0; i < n; i++) {
        uint32_t *r = got[i];
        if (g_n3_tx_used < USB_N3_BIG_N && r[2] == 0x800u) {
            r[0] = (uint32_t)(uintptr_t)g_n3_tx_big[g_n3_tx_used++];
            r[2] = USB_N3_BIG_SZ;
        }
        USB_POOL_PUT_N3(r);
    }
    return n > 0u ? 1u : 0u;
}

/* 16 B/sample half-updated 2-antenna DMA beats ([A[k],B[k-1]], [A[k],B[k]]) against clean 8 B/sample ones: the antennas'
 * delays differ (analog-n3 detect_dual_dup2). 2: the ring does not fill, nothing to look at. */
COLD static uint32_t pk_probe_dup2(uint32_t base)
{
    VTASK_DELAY(2);     /* let the 0x0c mux latch before probing the ring */
    uint32_t off = 0u;
    for (uint32_t i = 0; off < 4096u; i++) {
        if (i) VTASK_DELAY(1);
        if (i > 200u) return 2u;
        const uint32_t at = REG32(base + 0x5cu) - PK_RING_BASE;
        if (at < PK_RING_LEN) off = at & ~31u;
    }
    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + off - 4096u);
    uint32_t eq_e = 0u, eq_o = 0u, b_nz = 0u;
    for (uint32_t k = 0u; k < 32u; k++) {
        const uint32_t i = k << 2;
        if (p[i + 3u] != 0u) b_nz++;
        if (p[i + 1u] == p[i + 3u] && p[i + 2u] == p[i + 4u]) eq_e++;
        if (p[i + 0u] == p[i + 2u] && p[i + 3u] == p[i + 5u]) eq_o++;
    }
    return (b_nz >= 16u && (eq_e >= 20u || eq_o >= 20u)) ? 1u : 0u;
}

static uint32_t g_pk_dup2;      /* 1: the ring has every sample twice; 2: no good start (n3_clean) */
/* A start on the channel asked for, held, with the bandwidth, whose samples all come once; 0: not in three tries. Each try
 * takes a new window, by way of the channel beside it. twice: only several antennas' samples can come so */
COLD static int n3_clean(uint32_t base, uint32_t ant_mask, uint32_t flags, uint32_t twice)
{
    const uint32_t bw = (flags >> 8) & 15u, nf = n3_wanted();
    for (uint32_t k = 0u; k < 3u; k++) {
        if (k) {
            if (is_valid_nf(nf) && tune_5g_sync(n3_beside(nf), NULL) == n3_beside(nf)) (void)tune_5g_sync(nf, NULL);
            pk_start(base, ant_mask, flags, 0u, 0u);
        }
        g_pk_dup2 = twice ? pk_probe_dup2(base) : 0u;
        if (!g_pk_dup2 && n3_held() && tune_cur_nf() == nf && ((bw != 4u && bw != 5u) || n3_slot_bw(REG32(TUNE_SCAN_BW), 1u) == bw)) return 1;
    }
    g_pk_dup2 |= 2u;
    return 0;
}

COLD static void pk_refuse(void *dev, uint32_t n, uint32_t fmt)
{
    struct odji_rsp e = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED, IQP_STATUS(n, fmt, 0u), 0u };
    usb_send_all(dev, (const uint8_t *)&e, sizeof e);
}
#endif

#if TG_GAIN_LAYOUT == 2
/* ---- The Goggles N3's gain (tinkerglass-mod-analog#33) ----
 * The two radio chips hang on serial buses the L1 core programs when it opens a receive window, the gain of each input in a
 * register of its own. On the N3 the L1 core's words about its window are not known, so the gain is ours from the stream's
 * start: written here on all four, read back at every request while the search is held, and written again if lost. */
#define RF_CHIP(i)       ((uint32_t)(i) >> 1 ^ TG_GAIN_RF_CHIP_FIRST)
#define RF_BUS(i)        (TG_GAIN_RF_BUS + TG_GAIN_RF_BUS_STRIDE * RF_CHIP(i))
#define RF_GAIN_REG(i)   (((i) & 1u) ? TG_GAIN_REG_ODD : TG_GAIN_REG_EVEN)
#define N3_STEPS         44u            /* the gain table's: 0 the highest gain, 2 dB each */
#define N3_STEP_DB       2
#define N3_DB0           45             /* the highest step's gain in dB, with the external amplifier */
static const uint8_t n3_gain_table[N3_STEPS] = TG_GAIN_TABLE;
static uint32_t g_n3_asked;     /* they have asked */
static uint32_t g_n3_again;     /* times the chip had lost our gain */
static uint8_t g_n3_step[4];    /* the step written on each antenna */

static int rf_write(uint32_t i, uint32_t word)
{
    const uint32_t bus = RF_BUS(i);
    REG32(bus + TG_GAIN_RF_BUS_MODE) = TG_GAIN_RF_BUS_WRITES;
    REG32(bus + TG_GAIN_RF_BUS_ACK) = 2u;       /* one left over would pass for this one */
    REG32(bus + TG_GAIN_RF_BUS_WORD) = word;
    REG32(bus + TG_GAIN_RF_BUS_GO) = (((0x52100000u + 0x1000u * RF_CHIP(i)) >> 8) << 1) | 1u;
    for (uint32_t k = 0; k < 2000u; k++)
        if (REG32(bus + TG_GAIN_RF_BUS_DONE) & 2u) { REG32(bus + TG_GAIN_RF_BUS_ACK) = 2u; return 1; }
    return 0;
}

static uint32_t rf_read(uint32_t i, uint32_t reg)
{
    const uint32_t bus = RF_BUS(i);
    REG32(bus + TG_GAIN_RF_BUS_MODE) = TG_GAIN_RF_BUS_READS;
    REG32(bus + TG_GAIN_RF_BUS_ACK) = 4u;
    REG32(bus + TG_GAIN_RF_BUS_WORD) = 0x8000u | reg;
    REG32(bus + TG_GAIN_RF_BUS_GO) = (((0x52100000u + 0x1000u * RF_CHIP(i)) >> 8) << 1) | 1u;
    for (uint32_t k = 0; k < 2000u && !(REG32(bus + TG_GAIN_RF_BUS_DONE) & 4u); k++) { }
    const uint32_t v = REG32(bus + TG_GAIN_RF_BUS_VALUE) & 0xffu;
    REG32(bus + TG_GAIN_RF_BUS_ACK) = 4u;
    return v;
}

static uint32_t n3_gain_index(int32_t db)
{
    int32_t k = (N3_DB0 - db) / N3_STEP_DB;
    if (k < 0) k = 0;
    if (k >= (int32_t)N3_STEPS) k = N3_STEPS - 1u;
    return (uint32_t)k;
}

/* The requested step on each antenna, the chip's page 0 first as in the L1 core's own lists. 1: a bus did not answer
 * in three tries */
COLD static uint32_t n3_gain_write(void)
{
    for (uint32_t n = 0; n < 3u; n++) {
        uint32_t ok = 1u;
        for (uint32_t i = 0; i < (uint32_t)TG_ANTS_COUNT; i++) {
            if (!(i & 1u)) ok &= (uint32_t)rf_write(i, 0x7c00u);
            ok &= (uint32_t)rf_write(i, RF_GAIN_REG(i) | n3_gain_table[g_n3_step[i]]);
        }
        if (ok) return 0u;
    }
    return 1u;
}

static int n3_gain_kept(void)
{
    for (uint32_t i = 0; i < (uint32_t)TG_ANTS_COUNT; i++)
        if ((!(i & 1u) && !rf_write(i, 0x7c00u)) || rf_read(i, RF_GAIN_REG(i)) != n3_gain_table[g_n3_step[i]]) return 0;
    return 1;
}

/* CMD_N3_GAIN: kept, and set at once while a stream is armed on a held search. Without one it waits for the next stream:
 * the L1 core uses the bus itself while it looks for a channel */
COLD static uint32_t n3_gain_ask(int32_t db)
{
    const uint8_t k = (uint8_t)n3_gain_index(db);
    for (uint32_t i = 0; i < 4u; i++) g_n3_step[i] = k;
    g_n3_asked = 1u;
    if (!g_pk_armed || !n3_held()) return 0u;
    return n3_gain_write();
}

COLD static uint32_t n3_gain_ask4(uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    if (a0 >= N3_STEPS || a1 >= N3_STEPS || a2 >= N3_STEPS || a3 >= N3_STEPS) return 1u;
    g_n3_step[0] = (uint8_t)a0;
    g_n3_step[1] = (uint8_t)a1;
    g_n3_step[2] = (uint8_t)a2;
    g_n3_step[3] = (uint8_t)a3;
    g_n3_asked = 1u;
    if (!g_pk_armed || !n3_held()) return 0u;
    return n3_gain_write();
}

/* At each stream request, once the search is held: a new one gets the gain, one that goes on keeps it */
COLD static void n3_gain_look(uint32_t resumed)
{
    if (!g_n3_asked || !n3_held()) return;
    if (!resumed) { (void)n3_gain_write(); return; }
    if (n3_gain_kept()) return;
    g_n3_again++;
    (void)n3_gain_write();
}
#endif

#if PK_N3
#include "fe27_run.h"
#endif

COLD static void run_iq_stream_packed(void *dev, uint32_t frames, uint32_t ant_mask, uint32_t n,
                                      uint32_t flags)
{
    const uint32_t base = get_live_dump_base();
    uint32_t fmt, stride, cp_on, hw27;
    pk_args(&ant_mask, &n, flags, &fmt, &stride, &cp_on, &hw27);
#if PK_N3
    g_pk_doubt = (flags & 0x80000000u) ? ((flags >> 26) & 3u) + 1u : 0u;
#endif
#if PK_N3
    frames &= 0xffffu;          /* the analog mod's reader puts the picture's fields above (none from OpenOFDM's) */
    ant_mask &= 0xffu;
#endif
#if PK_N3
    if (!g_usb_wide) g_usb_wide = usb_pool_widen_n3(dev);
#endif
    if (frames == 0u) frames = 256u;
    uint32_t cached;
    uint8_t *const buf0 = pk_buffers(flags, &cached);
    uint32_t frame_bytes = iqp_frame_bytes(fmt, n);
    const uint32_t mrc4 = (cp_on && (flags & IQP_F_FOUR) && ant_mask == 0x0fu) ? 1u : 0u;
    if (cp_on && frame_bytes > CP_OUT_SLOT_MAX) cp_on = 0u;
#if PK_N3
    const uint32_t n3m = mrc4;          /* combined at 30.72 MS/s: a record in, a byte out, no resampling here */
    /* or on the DSP (fe27_run.h), to 27 MS/s: whole blocks of 1536 records in, 1350 samples out; n is the frame's out */
    const uint32_t fe = n3m && g_fe.on && ((dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL)->magic == DSP_RPC_MAGIC;
    uint32_t fe_in = 0u;
    if (fe) {
        g_fe.six = 1u;                      /* N3 DSP path: 6+6 bits always (4+4 held the link at about -17 dB) */
        const uint32_t nb_max = FE27_MAX_BLK66;
        uint32_t nb = n / FE27_BLK_IN;
        if (nb < 1u) nb = 1u;
        if (nb > nb_max) nb = nb_max;
        fe_in = nb * FE27_BLK_IN;
        n = nb * FE27_BLK_OUT;
        fmt = IQP_FMT_IQ66_27M;
        frame_bytes = iqp_frame_bytes(fmt, n);
    }
#else
    const uint32_t n3m = 0u;
    const uint32_t fe = 0u, fe_in = 0u;
#endif
    const uint32_t r27 = cp_on && !n3m; /* the CP resamples to 27 MS/s */
    const uint32_t m27 = mrc4 && !n3m;
    uint8_t *const buf_base = cp_on ? (uint8_t *)(uintptr_t)CP_OUT_SLOT0
                            : (g_pk_fast && (flags & (IQP_F_COMBINE | IQP_F_FOUR | IQP_F_OFDM20 | IQP_F_OFDM30 | IQP_F_OFDM27_HW)) && frame_bytes <= PK_FAST_LEN) ? g_pk_fast : buf0;
    const uint32_t buf_cached = (!cp_on && cached && buf_base == buf0 && !(flags & IQP_F_SLOWBUF)) ? 1u : 0u;
    const uint32_t rf_cfg = (flags & (IQP_F_WIDE_RF | IQP_F_NCO_500K)) | (hw27 ? IQP_F_OFDM27_HW : 0u);

    const uint32_t resumed = ((flags & IQP_F_CONTINUE) && g_pk_len == pk_ring_len(flags, hw27) &&
                              pk_ring_is_ours(base) && g_pk_stride == stride && g_pk_rf_cfg == rf_cfg) ? 1u : 0u;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        /* once, and before the ring is armed: this takes 8 ms, a whole lap */
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    if (!resumed) {
        const uint32_t bw = (flags >> 8) & 15u;
        /* two antennas of the same path mode come as [a b] in the bytes of one, at bw=4 and bw=5 (measured 2026-12-09) */
        g_pk_ant.comb = fmt == IQP_FMT_PH8X2 && ((bw == 4u && stride == 2u) || (bw == 5u && stride == 4u));
        if (hw27) g_pk_sub = PK_SUBFRAME_27M;
        else if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
        g_pk_gw.c4k = (g_pk_gw.cpt * 64u) / (g_pk_sub / 64u);
        const uint32_t rf_changed = (g_pk_rf_cfg != rf_cfg) ? 1u : 0u;
        g_pk_len = pk_ring_len(flags, hw27);
        g_pk_rf_cfg = rf_cfg;
        g_pk_ant.on = (!mrc4 && ant_mask == 0x0fu && fmt != IQP_FMT_IQ8X4) ? 1u : 0u;
        g_pk_ant.slow_ofdm = (g_pk_ant.on && (flags & IQP_F_ANT_SLOW)) ? 1u : 0u;
        if (fmt == IQP_FMT_IQ8X4 || mrc4) pk_cal_align(); /* all four in one mode: the records clean */
        if (cp_on) cp_run_job(CP_OP_RESET, 1u);
        if (mrc4) {
            uint32_t x[ANTENNAS];
            pk_antenna_read_meters(x);
            QUAD_RESET(&g_mrc4);
            g_mrc_ph = 0u;
#if PK_N3
            g_mrc4.fast = 1u;                                  /* new weights every frame, of half the records */
            for (uint32_t i = 0u; i < 6u; i++) g_mrc_wap[i] = (&g_mrc4.wr01)[i];
#endif
        }
        const uint32_t ants = g_pk_ant.on ? pk_antenna_start() : ant_mask;
        pk_start(base, ants, flags, hw27, rf_changed);
#if PK_N3
        if (!n3_clean(base, ants, flags, fmt == IQP_FMT_IQ8X4 || mrc4)) { pk_ring_stop(base); pk_refuse(dev, n, fmt); return; }
#endif
        g_pk_rd = 0u;
        g_pk_shift = 99u;
        g_pk_shift_b = 99u;
        g_pk_stride = stride;
        g_pk_gw.valid = 0u;
        g_pk_gw.pend_ms = 0u;
    } else if (flags & IQP_F_HOLD) {
        search_hold(0u);        /* a tune between two chunks released it */
    }
#ifndef HOOK_PAIR
    g_mrc4.fast = (flags & IQP_F_MRC_FAST) ? 1u : 0u;
#endif
    g_pk_armed = 1u;
#if TG_GAIN_LAYOUT == 2
    n3_gain_look(resumed);
#endif
    const uint32_t spms = g_pk_sub / (4u * stride);         /* samples per millisecond */

    struct iqp_stats st;
    pk_stats_init(&st);
    const uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED,
                            IQP_STATUS(n, fmt, resumed) | (hw27 ? IQP_STATUS_HW27_BIT : 0u)
#if PK_N3
                            | (mrc4 ? IQP_STATUS_MRC_BIT : 0u)
#endif
                            ,
                            frames * frame_bytes + (uint32_t)sizeof(st) };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) {
        if (cp_on && !g_cp_pending_seq) ((cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR)->active_hint = 0u;
        pk_ring_stop(base);
        return;
    }

    if (cached) pk_cache_on();
    st.ccr = REG32(SCB_CCR);

    uint32_t rd = g_pk_rd, shift = g_pk_shift, shiftb = g_pk_shift_b, lost = 0u, gap = 0u, stalls = 0u, spins = 0u, other = 0u, busy = 0u;
    uint64_t cycles = 0u, usb_cycles = 0u, cp_cycles = 0u;
    uint8_t *cp_prev = (uint8_t *)0;
    uint32_t cp_slot = 0u;
#if PK_N3
    const uint32_t busy_max = (mrc4 && !n3m) ? 64u : 16u;
#else
    const uint32_t busy_max = 16u;
#endif
#if !PK_N3
    uint32_t mrc_upd_cnt = 0u;
    uint32_t mrc_tile[304] __attribute__((aligned(32)));
#ifndef HOOK_PAIR
    uint32_t mrc_out_tile[100] __attribute__((aligned(32)));
#endif
#endif
    int ok = 1;
    while (st.frames < frames) {
        const uint32_t wr = REG32(base + 0x5cu);
        const uint32_t now = REG32(DWT_CYCCNT);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + PK_RING_LEN) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { ok = 0; break; }
            continue;
        }
        pk_gap_watch(wr - PK_RING_BASE, now);
        /* whole samples at any stride (a pause leaves the pointer 0, 32 or 64 bytes past a
         * subframe boundary, and the frame before it ends exactly there) */
        const uint32_t wr_raw = wr - PK_RING_BASE;
        const uint32_t wr_off = (stride == 3u) ? (wr_raw - (wr_raw % 24u)) : (wr_raw & ~15u);
        uint32_t avail = (wr_off >= rd) ? (wr_off - rd) : (PK_RING_LEN - rd + wr_off);
        if (avail > st.max_backlog) st.max_backlog = avail;
        /* The writer is about to lap the reader: skip ahead and tell the receiver how much */
        if (avail > (PK_RING_LEN * 3u) / 4u) {
            const uint32_t keep = PK_RING_LEN / 4u;
            if (g_pk_ant.pending && (g_pk_ant.at + PK_RING_LEN - rd) % PK_RING_LEN <= avail - keep) {
                g_pk_ant.sent = g_pk_ant.a.now;         /* it took effect in what is skipped */
                g_pk_ant.smate = g_pk_ant.next;
                g_pk_ant.pending = 0u;
                other = 1u;
            }
            lost += (avail - keep) / (4u * stride);
            rd = (wr_off + PK_RING_LEN - keep) % PK_RING_LEN;
            if (stride == 3u) rd -= rd % 24u;
            avail = keep;
            if (cp_on) { other = 1u; if (mrc4) g_mrc_ph = 0u; }
        }
        /* Only now: a change takes effect up to 2 ms ahead of the writer, and with all but 2 ms of the ring unread (6 ms at
         * bw=4, 2 ms at bw=5) that would be a whole lap ahead of the reader */
        if (g_pk_ant.on && avail + 2u * g_pk_sub <= PK_RING_LEN) pk_antenna_watch(wr - PK_RING_BASE, g_pk_sub, PK_RING_LEN);
        /* A receiver pause lies ahead: the frame that reaches it ends there, and the next
         * one says how many samples the pause swallowed. While the pause is still being
         * measured, nothing past it is read. */
        uint32_t take = fe ? fe_in : n, hold = 0u;
        if (g_pk_gw.open || g_pk_gw.pend_ms != 0u) {
            const uint32_t at = g_pk_gw.open ? g_pk_gw.pos : g_pk_gw.pend_pos;
            uint32_t d = (at >= rd) ? at - rd : at + PK_RING_LEN - rd;
            /* stride 3 reads in 24-byte pairs but a pause stands 0, 32 or 64 bytes past a boundary: off the grid, d never
             * reached 0 and the frames shrank to empty ones until the ring overran */
            if (stride == 3u) d -= d % 24u;
            if (d == 0u || d > avail) {         /* reached (or skipped over by an overrun) */
                if (g_pk_gw.open) {
                    hold = (d == 0u) ? 1u : 0u;
                } else {
                    gap += g_pk_gw.pend_ms * spms;
                    st.pauses++;
                    g_pk_gw.pend_ms = 0u;
                    other = 1u;         /* a pause is how the gain changes: the level after it is another one too */
                    if (mrc4) g_mrc_ph = 0u;
                }
            } else {
                const uint32_t mrc_adv_p = m27 ? (take + QUAD_STEP(g_mrc_ph, take)) : 0u;
                const uint32_t need_d = m27 ? ((mrc_adv_p + 4u) * 8u) : r27 ? ofdm27_in_bytes(take) : (fe ? fe_in : n) * 4u * stride;
                if (d < need_d) {
                    if (m27) {
                        const uint32_t rec = d / 8u;
                        take = QUAD_FIT(rec);
                    } else {
                        take = r27 ? ((d / 8u > 4u) ? ((d / 8u - 4u) * 225u) / 256u : 0u) : (d / (4u * stride));
                    }
                    if (cp_on || fmt == IQP_FMT_IQ66_27M) {
                        take &= ~1u;
                        if (take == 0u) {
                            if (avail >= d && !g_pk_gw.open) {
                                rd = at; lost += d / 8u; other = 1u;
                                if (mrc4) g_mrc_ph = 0u;
                                continue;
                            }
                            hold = 1u;
                        }
                    }
                }
            }
        }
        if (g_pk_ant.pending && !hold) {
            const uint32_t d = (g_pk_ant.at >= rd) ? g_pk_ant.at - rd : g_pk_ant.at + PK_RING_LEN - rd;
            if (d == 0u) { g_pk_ant.sent = g_pk_ant.a.now; g_pk_ant.smate = g_pk_ant.next; g_pk_ant.pending = 0u; other = 1u; }
            else {
                const uint32_t lim = r27 ? ((d / 8u > 4u) ? (((d / 8u - 4u) * 225u) / 256u) & ~1u : 0u) : (d / (4u * stride));
                if (lim < take) take = lim;
                if (fmt == IQP_FMT_IQ66_27M) take &= ~1u;
                if ((cp_on || fmt == IQP_FMT_IQ66_27M) && take == 0u) {
                    if (avail >= d) {
                        rd = g_pk_ant.at;
                        lost += d / 8u;
                        g_pk_ant.sent = g_pk_ant.a.now; g_pk_ant.smate = g_pk_ant.next; g_pk_ant.pending = 0u;
                        other = 1u;
                        continue;
                    }
                    hold = 1u;
                }
            }
        }
        if (cp_on || fmt == IQP_FMT_IQ66_27M) take &= ~1u;
        if (stride == 3u) take &= ~1u;
        const uint32_t mrc_adv = m27 ? (take + QUAD_STEP(g_mrc_ph, take)) : take;
        const uint32_t need_take = m27 ? ((mrc_adv + 4u) * 8u) : r27 ? ofdm27_in_bytes(take) : (take * 4u * stride);
#if PK_N3
        /* (combined: after 16 frames too while under a quarter of the ring is unread, 1.5 ms, which a 1 ms sleep cannot
         * overrun: the radio's other tasks get the core about as often as before, and only when behind does it wait for 64.
         * 2026-12-20 17:22: with every 64 only, its second core stopped after 51 s) */
        const uint32_t nap = busy > busy_max || (busy > 16u && avail < PK_RING_LEN / 4u);
#else
        const uint32_t nap = busy > busy_max;
#endif
        if (cp_prev && (nap || hold || avail < need_take)) {
            const uint32_t u0 = REG32(DWT_CYCCNT);
            const int sent = usb_send_all(dev, cp_prev, frame_bytes);
            usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
            cp_prev = (uint8_t *)0;
            if (sent < 0) { ok = 0; break; }
            continue;
        }
        /* When the ring never runs dry (at bw=5 when the packer is behind) the task would never sleep, and about 5.4 s
         * later the radio resets and leaves USB (measured 6 of 6 times 2026-12-08; with a sleep every 16 frames, none in
         * 45 s). */
        /* (N3, four antennas combined: every 16 frames was 6.5 ms, in which the 5 % to spare made up 0.35 ms of the sleep's
         * up to 1 ms, and the ring overran: 3.4 % lost (2026-12-20 17:14). Every 64, 26 ms: about 1.4 ms made up) */
        if (nap) {
            busy = 0u;
            VTASK_DELAY(1);
            g_pk_tick = REG32(DWT_CYCCNT);
            continue;
        }
        if (hold || avail < need_take) {
            /* Packing and sending a frame takes most of its time, so the next one is nearly there, but a delay lasts until the next
             * tick and makes it up to 1 ms late. So only if that tick comes soon after the frame; otherwise wait here. Not
             * always: without any delay the radio restarts after 5 s (measured), its other tasks need the core too. */
            const uint32_t left = (((need_take - (hold ? 0u : avail)) >> 6) * g_pk_gw.c4k) >> 6;
            const uint32_t tick = g_pk_gw.cpt - (now - g_pk_tick) % g_pk_gw.cpt;       /* cycles until the next one */
            /* N3, four combined (as PR #33's analog stream): asleep whenever the tick comes before the data, or less than 1/5 of
             * one after it, and at least every 4th tick: the radio's other tasks on this core need a few percent of it all the
             * time, or its second core is declared dead (the freezes after 10 to 90 s, 2026-12-20) */
            const uint32_t sleep_now = n3m ? (tick < left + g_pk_gw.cpt / PK_LATE || now - g_pk_tick > 4u * g_pk_gw.cpt)
                                           : (tick >= left && tick - left < g_pk_gw.cpt / PK_LATE);
            if (hold || spins >= PK_SPINS || left > g_pk_gw.cpt * 3u / 8u || sleep_now) {
                spins = 0u;
                busy = 0u;
                VTASK_DELAY(1);
                g_pk_tick = REG32(DWT_CYCCNT);
                if (++stalls > 500u) { ok = 0; break; }
            } else {
                spins++;
                pk_spin(now, left + 64u);
            }
            continue;
        }
        spins = 0u;
        stalls = 0u;
        busy++;

        uint8_t *const buf = cp_on ? (uint8_t *)(uintptr_t)(cp_slot ? CP_OUT_SLOT1 : CP_OUT_SLOT0) : buf_base;
        struct iqp_frame_hdr *fh = (struct iqp_frame_hdr *)buf;
        const uint32_t shift_max = (fmt == IQP_FMT_IQ66_27M) ? IQP_SHIFT_MAX_IQ66
                                 : (fmt == IQP_FMT_IQ88_27M) ? IQP_SHIFT_MAX_IQ88 : IQP_SHIFT_MAX_IQ44;
#if PK_N3
        if (fe) {
            /* The DSP front end: started for the frame's whole blocks, then (while it works) the level and the next weights
             * here and the last frame to USB, then each block's slot packed as it comes. A block not whole before a pause
             * is skipped (the records said lost); a failure ends the stream and the next one is the path below */
            const uint32_t c0 = REG32(DWT_CYCCNT);
            const uint32_t *const ring = (const uint32_t *)(uintptr_t)PK_RING_BASE;
            const uint32_t nb = take / FE27_BLK_IN;
            if (nb == 0u || (rd & 15u)) {
                const uint32_t skip = (rd & 15u) ? 1u : take;
                rd = (rd + skip * 8u) % PK_RING_LEN;
                lost += skip;
                other = 1u;
                continue;
            }
            const uint32_t tin = nb * FE27_BLK_IN, tout = nb * FE27_BLK_OUT;
            if (shift > shift_max) shift = 8u;              /* (6+6 bits: from there to its own, as 4+4) */
            /* (its parts, measured 2026-12-21: DSP writes 0.15, cache 0.18, level 1.66, weights 2.12 cycles a sample;
             * their timers gave their room to the 6+6-bit pack: s[] stays 0) */
            if (cached) {
                const uint32_t bytes = tin * 8u, first = PK_RING_LEN - rd < bytes ? PK_RING_LEN - rd : bytes;
                pk_dcache_invalidate(PK_RING_BASE + rd, first);
                if (first < bytes) pk_dcache_invalidate(PK_RING_BASE, bytes - first);
            }
            if (!fe27_start(PK_RING_BASE, PK_RING_LEN, rd, nb, &g_mrc4, shift)) { fe27_fail(); ok = 0; break; }
            uint32_t peak = fe27_level(&g_mrc4.wr01, ring, PK_RING_LEN, rd, tin);
            ap_mrc4_frame(&g_mrc4, ring, PK_RING_LEN, rd, tin - 3u, !other, g_mrc_wap);
            other = 0u;
            int sent = 0;
            const uint32_t u0 = REG32(DWT_CYCCNT);
            g_fe_stats.c[0] += (uint32_t)(u0 - c0) >> 4;
            g_fe_stats.frames++;
            if (cp_prev) {
                sent = usb_send_all(dev, cp_prev, frame_bytes);
                usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
                cp_prev = (uint8_t *)0;
            }
            g_fe_stats.c[1] += (uint32_t)(REG32(DWT_CYCCNT) - u0) >> 4;
            const uint32_t limit = 2u * g_pk_gw.cpt;      /* 2 ms for a block of 50 us */
            uint32_t good = 1u;     /* (after a USB error too: the DSP ends its op, in step with this core) */
            fe27_words_begin(buf + sizeof(*fh));
            for (uint32_t b = 0u; good && b < nb; b++)       /* a block: 2025 bytes of 6+6 bits, one after the other */
                good = fe27_block(limit);
            fe27_words_end();
            if (good) good = fe27_end(limit);
            if (!good) fe27_fail();
            if (!good || sent < 0) { ok = 0; break; }
            cycles += (uint32_t)(REG32(DWT_CYCCNT) - c0);
            rd = (rd + tin * 8u) % PK_RING_LEN;
            if (tin < 1024u) peak = g_pk_peak;
            else             g_pk_peak = peak;
            fh->magic = IQP_MAGIC;
            fh->seq   = g_pk_seq++;
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_mrc4.ref << 4));
            fh->shift = (uint8_t)shift;
            fh->n     = (uint16_t)tout;
            const uint32_t hdr_peak = g_mrc4.have ? g_mrc4.rf_peak : peak >> 3;
            fh->peak  = (uint16_t)(hdr_peak > 0xffffu ? 0xffffu : hdr_peak);
            fh->lost  = ((lost + gap) * 225u) / 256u;   /* at 27 MS/s */
            st.lost   += lost;
            st.paused += gap;
            lost = 0u;
            gap  = 0u;
            /* 6+6 bits: the peak (of one record in 32, about 3.3 sigma) taken half again: iqp_pick_shift's IQ66 window, set
             * for the Goggles 3's peak of every 16th sample, then keeps sigma at 3.6..11 steps of 32 with its hysteresis (SQNR
             * 22 dB and up; at the top the clip at 2.8 sigma, 0.5 % of the samples), not up to 16 (clipped at 2 sigma). */
            shift = iqp_pick_shift(fmt, g_fe.six ? peak + (peak >> 1) : peak, shift);
            cp_prev = buf;
            cp_slot ^= 1u;
            st.frames++;
            st.samples += tout;
            g_fe_stats.samples += tout;
            continue;
        }
        if (n3m) {
            /* Four combined to 4 bits at 30.72 MS/s: the CP the frame's tail, this core its head (MRC_AP_SHARE, which moves so
             * that both end together) and the level; then the last frame to USB while the CP still works */
            const uint32_t c0 = REG32(DWT_CYCCNT);
            const uint32_t *const ring = (const uint32_t *)(uintptr_t)PK_RING_BASE;
            if (shift > IQP_SHIFT_MAX_IQ44) shift = 8u;
            uint32_t n_ap = (take >= 256u) ? MRC_AP_SHARE(take) : 0u;
            if (n_ap >= take) n_ap = 0u;
            cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
            cp->mrc_w[0] = g_mrc4.wr01;
            cp->mrc_w[1] = g_mrc4.wr23;
            cp->mrc_w[2] = g_mrc4.wi01;
            cp->mrc_w[3] = g_mrc4.wi23;
            cp->mrc_w[4] = g_mrc4.nwi01;
            cp->mrc_w[5] = g_mrc4.nwi23;
            const uint32_t seq = cp_start_job(CP_OP_MRC4_IQ44, 0u, PK_RING_BASE, PK_RING_LEN, (rd + n_ap * 8u) % PK_RING_LEN,
                                              (uint32_t)(uintptr_t)(buf + sizeof(*fh) + n_ap), take - n_ap, shift, 1u);
            if (!seq) { ok = 0; break; }
            if (cached) pk_dcache_all(SCB_DCISW);
            if (n_ap) ap_mrc4_iq44_ring(g_mrc_wap, shift, ring, PK_RING_LEN, rd, n_ap, buf + sizeof(*fh));
            uint32_t peak = ap_mrc4_level(&g_mrc4.wr01, ring, PK_RING_LEN, rd, take);
            /* the next frame's weights, every frame: from this one's second half (the covariance a running mean,
             * AP_MRC4_AVG), and the head's half way there; after a jump of the ring the new ones alone. 3 records short of
             * the frame's end: ap_mrc4_frame reads 3 on, for a resampler that this path does not have */
            if (take >= 256u) ap_mrc4_frame(&g_mrc4, ring, PK_RING_LEN, rd, take - 3u, !other, g_mrc_wap);
            other = 0u;
            cycles += (uint32_t)(REG32(DWT_CYCCNT) - c0);

            int sent = 0;
            if (cp_prev) {
                const uint32_t u0 = REG32(DWT_CYCCNT);
                sent = usb_send_all(dev, cp_prev, frame_bytes);
                usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
                cp_prev = (uint8_t *)0;
            }
            if (cp->done_seq != seq) { if (g_mrc_dq < 136) g_mrc_dq++; }
            else if (g_mrc_dq > -32) g_mrc_dq--;
            if (!cp_wait_job(seq) || sent < 0) { ok = 0; break; }
            cp_cycles += cp->last_cycles;

            rd = (rd + take * 8u) % PK_RING_LEN;
            if (take < 1024u) peak = g_pk_peak;
            else              g_pk_peak = peak;
            fh->magic = IQP_MAGIC;
            fh->seq   = g_pk_seq++;
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_mrc4.ref << 4));
            fh->shift = (uint8_t)shift;
            fh->n     = (uint16_t)take;
            /* the level the gain goes by: the antennas' own, on one antenna's scale (the sum's is the shift's) */
            const uint32_t hdr_peak = g_mrc4.have ? g_mrc4.rf_peak : peak >> 3;
            fh->peak  = (uint16_t)(hdr_peak > 0xffffu ? 0xffffu : hdr_peak);
            fh->lost  = lost + gap;
            st.lost   += lost;
            st.paused += gap;
            lost = 0u;
            gap  = 0u;
            shift = iqp_pick_shift(IQP_FMT_IQ44_30M, peak, shift);
            cp_prev = buf;
            cp_slot ^= 1u;
            st.frames++;
            st.samples += take;
            continue;
        }
#else
        if (mrc4) {
            const uint32_t c0 = REG32(DWT_CYCCNT);
            if (cached) pk_dcache_all(SCB_DCISW);
            /* every 2nd frame (1.6 ms): every one is hardly better and takes the AP close to its limit, where
             * the ring loses samples now and then (18.8 cycles a sample; 18.6 so) */
#ifdef HOOK_PAIR
            if (!g_mrc4.have || other || (mrc_upd_cnt++ & 1u) == 0u)
                QUAD_UPDATE(&g_mrc4, (const uint32_t *)(uintptr_t)PK_RING_BASE, PK_RING_LEN, rd, mrc_adv + 3u);
#else
            /* IQP_F_MRC_FAST: every frame all the same, from half the records and in one turn, about as much work as that */
            uint32_t w_half[6];
            const uint32_t *w_ap = &g_mrc4.wr01;
            if (g_mrc4.fast) {
                ap_mrc4_frame(&g_mrc4, (const uint32_t *)(uintptr_t)PK_RING_BASE, PK_RING_LEN, rd, mrc_adv, !other, w_half);
                w_ap = w_half;
            } else if (!g_mrc4.have || other || (mrc_upd_cnt++ & 1u) == 0u)
                ap_mrc4_update(&g_mrc4, (const uint32_t *)(uintptr_t)PK_RING_BASE, PK_RING_LEN, rd, mrc_adv + 3u);
            shift = ap_mrc4_pick_shift(&g_mrc4, shift);
#endif
            other = 0u;

            uint32_t n_ap = (take >= 256u) ? (((take * QUAD_AP / 25u) & ~63u) + 32u) : 0u;
            if (n_ap >= take) n_ap = 0u;
            const uint32_t n_cp   = take - n_ap;
            const uint32_t adv_ap = n_ap + QUAD_STEP(g_mrc_ph, n_ap);
            const uint32_t ph_cp  = QUAD_PH(g_mrc_ph, n_ap);
            const uint32_t rd_cp  = (rd + adv_ap * 8u) % PK_RING_LEN;
#ifdef HOOK_PAIR
            uint8_t *const out = buf + sizeof(*fh) + sizeof(struct iqp_pair_prelude);
            const uint32_t cp_dst = (uint32_t)(uintptr_t)(out + (n_ap >> 1) * 5u);     /* (on a cache line, as below) */
            (void)ph_cp;
            ap_pair_prelude(&g_mrc4, (struct iqp_pair_prelude *)(void *)(buf + sizeof(*fh)));
#else
            const uint32_t cp_dst = (uint32_t)(uintptr_t)(buf + sizeof(*fh) + (n_ap >> 1) * 3u);
#endif

            cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
#ifdef HOOK_PAIR
            cp->mrc_ph   = g_mrc4.first;
            for (uint32_t i = 0u; i < 5u; i++) cp->mrc_w[i] = (&g_mrc4.cr_a)[i];
            const uint32_t seq = cp_start_job(CP_OP_PAIR55, 0u, PK_RING_BASE, PK_RING_LEN, rd_cp, cp_dst, n_cp, 0u, 1u);
            if (!seq) { ok = 0; break; }
            if (n_ap) ap_pair_pack(&g_mrc4.cr_a, g_mrc4.first, (const uint32_t *)(uintptr_t)PK_RING_BASE, PK_RING_LEN, rd, n_ap, out, mrc_tile);
            uint32_t peak = g_mrc4.rf_peak;
#else
            cp->mrc_ph   = ph_cp;
            cp->mrc_w[0] = g_mrc4.wr01;
            cp->mrc_w[1] = g_mrc4.wr23;
            cp->mrc_w[2] = g_mrc4.wi01;
            cp->mrc_w[3] = g_mrc4.wi23;
            cp->mrc_w[4] = g_mrc4.nwi01;
            cp->mrc_w[5] = g_mrc4.nwi23;
            const uint32_t seq = cp_start_job(CP_OP_OFDM27_MRC4_IQ66, 0u, PK_RING_BASE, PK_RING_LEN, rd_cp,
                                              cp_dst, n_cp, shift + 4u, 1u);
            if (!seq) { ok = 0; break; }

            uint32_t peak = n_ap
                          ? cp_ofdm27_mrc4_iq66_tiled(w_ap, (const uint32_t *)(uintptr_t)PK_RING_BASE,
                                                     PK_RING_LEN, rd, g_mrc_ph, n_ap, shift + 4u,
                                                     buf + sizeof(*fh), mrc_tile, mrc_out_tile)
                          : g_mrc4.rf_peak;
#endif
            cycles += (uint32_t)(REG32(DWT_CYCCNT) - c0);

            int sent = 0;
            if (cp_prev) {
                const uint32_t u0 = REG32(DWT_CYCCNT);
                sent = usb_send_all(dev, cp_prev, frame_bytes);
                usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
                cp_prev = (uint8_t *)0;
            }
            if (!cp_wait_job(seq) || sent < 0) { ok = 0; break; }
            cp_cycles += cp->last_cycles;
#ifndef HOOK_PAIR
            if (n_ap == 0u) peak = cp->out_peak;
#endif

            rd       = (rd + mrc_adv * 8u) % PK_RING_LEN;
            g_mrc_ph = QUAD_PH(g_mrc_ph, take);
            if (take < 1024u) peak = g_pk_peak;
            else              g_pk_peak = peak;

            fh->magic = IQP_MAGIC;
            fh->seq   = g_pk_seq++;
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_mrc4.ref << 4));
            fh->shift = (uint8_t)shift;
            fh->n     = (uint16_t)take;
            const uint32_t hdr_peak = g_mrc4.rf_peak > peak ? g_mrc4.rf_peak : peak;
            fh->peak  = (uint16_t)(hdr_peak > 0xffffu ? 0xffffu : hdr_peak);
            fh->lost  = lost + gap;
            st.lost   += lost;
            st.paused += gap;
            lost = 0u;
            gap  = 0u;
            cp_prev = buf;
            cp_slot ^= 1u;
            st.frames++;
            st.samples += take;
            continue;
        }
#endif
        if (shift > shift_max) {
            /* first frame after arming: no previous frame to take the level from */
            if (cached) pk_dcache_invalidate(PK_RING_BASE, PK_RING_LEN);
            shift = iqp_pick_shift(fmt, pk_level(rd, n, stride), shift);
        } else if (other) {
            if (cached) {
                const uint32_t bytes = take * 4u * stride, first = PK_RING_LEN - rd < bytes ? PK_RING_LEN - rd : bytes;
                pk_dcache_invalidate(PK_RING_BASE + rd, first);
                if (first < bytes) pk_dcache_invalidate(PK_RING_BASE, bytes - first);
            }
            shift = iqp_pick_shift(fmt, pk_level(rd, take, stride), shift_max + 1u);
            if (cp_on) cp_run_job(CP_OP_RESET, 1u);
        }
        const uint32_t whole = !other && take == n;
        other = 0u;
        const uint32_t c0 = REG32(DWT_CYCCNT);
        const uint32_t ph2 = fmt == IQP_FMT_PH8X2;
        if (ph2) { g_pk_peak2[0] = g_pk_peak2[1] = 0u; if (shiftb > IQP_SHIFT_MAX_IQ44) shiftb = shift; }
        uint32_t peak;
        if (cp_on) {
            const uint32_t seq = cp_start_job(CP_OP_OFDM27_IQ66, 0u, PK_RING_BASE, PK_RING_LEN, rd,
                                              (uint32_t)(uintptr_t)(buf + sizeof(*fh)), take, shift, 1u);
            if (!seq) { ok = 0; break; }
            int sent = 0;
            if (cp_prev) {
                const uint32_t u0 = REG32(DWT_CYCCNT);
                sent = usb_send_all(dev, cp_prev, frame_bytes);
                usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
                cp_prev = (uint8_t *)0;
            }
            if (!cp_wait_job(seq) || sent < 0) { ok = 0; break; }
            cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
            peak = cp->out_peak;
            rd   = cp->out_rd;
            cycles += cp->last_cycles;
            cp_cycles += cp->last_cycles;
        } else {
            peak = pk_pack(&rd, take, stride, fmt, ph2 ? shift | shiftb << 8 : shift, cached, buf + sizeof(*fh) + (ph2 ? IQP_PH8X2_PRELUDE : 0u));
            cycles += (uint32_t)(REG32(DWT_CYCCNT) - c0);
        }
        if (take < 1024u) peak = g_pk_peak;     /* too few samples to judge the level by */
        g_pk_peak = peak;
        if (g_pk_ant.on && whole && !g_pk_ant.pending) pk_antenna_scale(peak);
        fh->magic = IQP_MAGIC;
        fh->seq   = g_pk_seq++;
        if (ph2) {
            const uint32_t a = g_pk_ant.sent, b = g_pk_ant.smate, lo = a < b ? a : b, hi = a < b ? b : a;
            uint8_t *const pre = buf + sizeof(*fh);
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | lo << 4);
            fh->shift = (uint8_t)shift;
            pre[0] = (uint8_t)hi; pre[1] = (uint8_t)shiftb; pre[2] = a != b ? IQP_PH8X2_PAIR : 0u; pre[3] = 0u;
        } else {
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_pk_ant.on ? g_pk_ant.sent << 4 : 0u));
            fh->shift = (uint8_t)shift;
        }
        fh->n     = (uint16_t)take;
        fh->peak  = (uint16_t)(peak > 0xffffu ? 0xffffu : peak);
        fh->lost  = lost + gap;
        st.lost += lost;
        st.paused += gap;
        lost = 0u;
        gap = 0u;
        if (ph2) {
            shift = iqp_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[0], shift);
            shiftb = iqp_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[1], shiftb);
        } else shift = iqp_pick_shift(fmt, peak, shift);
        if (buf_cached && !ph2) pk_dcache_clean((uint32_t)(uintptr_t)buf, frame_bytes);
        if (cp_on) {
            cp_prev = buf;
            cp_slot ^= 1u;
        } else {
            const uint32_t c1 = REG32(DWT_CYCCNT);
            const int sent = usb_send_all(dev, buf, frame_bytes);
            /* The driver copies a frame into its own buffers with the core, through the cache (the USB session, 2026-12-09):
             * a two-antenna frame's 16 KiB need no write-back, so its lines are dropped instead of cleaned */
            if (buf_cached && ph2) pk_dcache_invalidate((uint32_t)(uintptr_t)buf, frame_bytes);
            usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - c1);
            if (sent < 0) { ok = 0; break; }
        }
        st.frames++;
        st.samples += take;
    }

    if (ok && cp_prev) {
        const uint32_t u0 = REG32(DWT_CYCCNT);
        if (usb_send_all(dev, cp_prev, frame_bytes) < 0) ok = 0;
        usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - u0);
    }

    if (cached) pk_cache_off();
    if (gap != 0u) {            /* a pause found after the last frame: the next chunk passes it on */
        g_pk_gw.pend_ms  = gap / spms;
        g_pk_gw.pend_pos = rd;
        st.pauses--;
    }
    g_pk_rd = rd;
    g_pk_shift = shift;
    g_pk_shift_b = shiftb;
    if (!ok || !(flags & IQP_F_KEEP)) {
        if (cp_on && !g_cp_pending_seq) ((cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR)->active_hint = 0u;
        pk_ring_stop(base);
    }

    st.ticks = XTASK_GET_TICK() - t0;
    st.pack_cycles_lo = (uint32_t)cycles;
    st.pack_cycles_hi = (uint32_t)(cycles >> 32);
    st.usb_cycles_lo = (uint32_t)usb_cycles;
    st.usb_cycles_hi = (uint32_t)(usb_cycles >> 32);
    st.cp_cycles_lo  = (uint32_t)cp_cycles;
    st.cp_cycles_hi  = (uint32_t)(cp_cycles >> 32);
    st.cycles_per_tick = g_pk_gw.cpt;
#if PK_N3
    st.align = g_pk_dup2;
#if PK_N3
    st.align |= MRC_Q << 24;      /* bits 24..31: the AP's share of a combined frame, 1/256 */
#endif
    for (uint32_t i = 0; i < ANTENNAS; i++) st.align |= (REG32(L1C_CAL_MODE(i)) >> 16 & 15u) << (4u + 4u * i);
#if TG_GAIN_LAYOUT == 2
    st.gain_again = g_n3_again;
#endif
#if AP_MRC4_WHITEN
    st.mrc_w = (g_mrc4.out | g_mrc4.clip_early) & 0x0fu;
    for (uint32_t i = 0u; i < 21u; i++) { st.iqs[i] = g_ap_iqs[i]; g_ap_iqs[i] = 0; }
#else
    st.mrc_w = g_mrc4.out & 0x0fu;
#endif
#endif
    if (ok) {
        if (!g_pk_ant.on) {
            uint32_t x[ANTENNAS];
            pk_antenna_read_meters(x);
        }
#if PK_N3
        for (uint32_t i = 0u; i < 4u; i++) st.ant_pwr[i] = g_pk_ant.raw[i];
#else
        for (uint32_t i = 0u; i < 4u; i++) st.ant_pwr[i] = g_pk_ant.x[i];
#endif
        /* frames the receiver still expects are not coming if we bailed out; the stats
         * trailer is only meaningful after a complete stream */
        usb_send_all(dev, (const uint8_t *)&st, sizeof(st));
    }
}

COLD static int usb_send_all(void *dev, const uint8_t *src, uint32_t len)
{
    uint32_t sent = 0;
    uint32_t retries = 0;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 65536u) chunk = 65536u;
        int n = DEV_WRITE(dev, 0, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1);
        }
    }
    return (int)sent;
}

#if !PK_N3
/* The USB driver sends usb0bulk10's IN data from a pool of five 2 KiB buffers, one transfer and one
 * zero-length packet per buffer, each with an interrupt: about 31 MB/s. Pointed at bigger buffers in
 * LK SRAM nobody uses, the same writes go out in 32 KiB transfers: 94 MB/s with 8 KiB frames, measured
 * 2026-12-09 (fw 01.00.1600). Each pool entry is node + 0x10 and holds the data pointer, then the
 * capacity at +8. Only a pool exactly as stock leaves it is changed. */
#define USB_POOL        0x61021bb8u
#define USB_POOL_NODES  5u
#define USB_NODE_SIZE   0x83cu
#define USB_NODE_CAP    0x800u
#define USB_NODE_MAGIC  0x0002f0b3u
#define USB_BIG_BASE    0x61100000u     /* 0x61100000..0x6117ffff: zero and untouched under load */
#define USB_BIG_CAP     0x8000u

COLD static uint32_t usb_pool_widen(void)
{
    if (REG32(USB_POOL + 4u * USB_POOL_NODES) != USB_NODE_SIZE) return 0u;
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        if (e < 0x61000000u || e >= 0x61100000u || (e & 3u)) return 0u;
        if (REG32(e - 0x0cu) != USB_NODE_SIZE || REG32(e + 0x28u) != USB_NODE_MAGIC) return 0u;
        if (REG32(e) == USB_BIG_BASE + i * USB_BIG_CAP && REG32(e + 8u) == USB_BIG_CAP) continue;   /* done before */
        if (REG32(e) != e + 0x34u || REG32(e + 8u) != USB_NODE_CAP) return 0u;
    }
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        __asm__ volatile("cpsid i" ::: "memory");
        REG32(e) = USB_BIG_BASE + i * USB_BIG_CAP;
        REG32(e + 8u) = USB_BIG_CAP;
        __asm__ volatile("dsb sy\n\tcpsie i" ::: "memory");
    }
    return 1u;
}
#endif

#ifdef HOOK_RAW_TEST
/* ==== Raw ring test: -DHOOK_RAW_TEST builds it in place of the packed stream (both do not fit) ====
 * The ring as it is, in windows straight from SHARERAM, the first 16 bytes of each overwritten with
 * magic, sequence, bytes lost so far and the write offset. Reader: usbbench raw (analog-tools/usb).
 * With IQP_F_CACHED the ring is read through the D-cache: uncached, the copies into the USB pool
 * reach 117 MB/s, under the ring's 122.88, keep the core 98 % busy and the radio reset after 30 s. */
#define CMD_RAW_TEST  44u   /* a0 windows (0: until a write fails), a1 ant mask, a2 IQP_F_* (bw, hold), a3 window bytes */
#define RAW_MAGIC     0x57415254u   /* "TRAW" */
#define RAW_STATS     0x53574152u   /* "RAWS" */
struct raw_stats {
    uint32_t magic, windows, lost_bytes, overruns, pauses, paused_ms, ticks, cpt;
    uint32_t usb_lo, usb_hi, max_backlog, stalls, win, len, ccr, fails;
    uint32_t ring_lo, ring_hi, slot0, slot1b, cur_nf, rx_ticks2, rx_ticks3, spare;
};

COLD static void raw_test(void *dev, uint32_t windows, uint32_t ant_mask, uint32_t flags, uint32_t win)
{
    const uint32_t base = get_live_dump_base();
    struct raw_stats st;
    for (uint32_t i = 0; i < sizeof st / 4u; i++) ((volatile uint32_t *)&st)[i] = 0u;
    if (ant_mask == 0u) ant_mask = 0x0cu;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    const uint32_t bw = (flags >> 8) & 15u;
    if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
    g_pk_gw.c4k = g_pk_gw.cpt / (g_pk_sub / 4096u);
    g_pk_len = pk_ring_len(flags, 0u);
    win &= ~1023u;
    if (win < 4096u || win > 0x10000u) win = 0x10000u;
    pk_start(base, ant_mask, flags, 0u, 0u);
    g_pk_armed = 1u;
    const uint32_t cached = (flags & IQP_F_CACHED) ? 1u : 0u;       /* the ring read through the D-cache (MPU R13) */
    const uint32_t nap = ((flags >> 24) & 15u) ? ((flags >> 24) & 15u) : 16u;   /* windows between sleeps */
    if (cached) pk_cache_on();
    g_pk_gw.valid = 0u;
    g_pk_gw.pend_ms = 0u;
    const uint32_t len = PK_RING_LEN;

    struct odji_rsp hdr = { ODJI_MAGIC, CMD_RAW_TEST, win, 0xffffffffu };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof hdr) < 0) { pk_ring_stop(base); return; }

    const uint32_t t0 = XTASK_GET_TICK();
    uint64_t usb = 0u;
    uint32_t rd = 0u, seq = 0u, busy = 0u, stalls = 0u, lastw = 0xffffffffu;
    uint64_t ring = 0u;
    const uint32_t tk2 = REG32(RXDFE_TICKS(2)), tk3 = REG32(RXDFE_TICKS(3));
    while (windows == 0u || seq < windows) {
        const uint32_t wr = REG32(base + 0x5cu);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { st.fails++; break; }
            continue;
        }
        stalls = 0u;
        if (lastw != 0xffffffffu) ring += (wr >= lastw) ? wr - lastw : wr + len - lastw;
        lastw = wr;
        pk_gap_watch(wr - PK_RING_BASE, REG32(DWT_CYCCNT));
        if (g_pk_gw.pend_ms) { st.pauses++; st.paused_ms += g_pk_gw.pend_ms; g_pk_gw.pend_ms = 0u; }
        const uint32_t off = (wr - PK_RING_BASE) & ~15u;
        uint32_t avail = (off >= rd) ? off - rd : len - rd + off;
        if (avail > st.max_backlog) st.max_backlog = avail;
        if (avail > len - 2u * win) {           /* the writer is about to lap us: skip to two windows behind it */
            const uint32_t keep = win;
            const uint32_t nrd = (off + len - keep) % len;
            st.lost_bytes += (avail - keep);
            st.overruns++;
            rd = nrd - nrd % 1024u;
            continue;
        }
        if (busy >= nap) { busy = 0u; VTASK_DELAY(1); continue; }   /* the radio resets after ~5 s without a sleep */
        if (avail < win) { VTASK_DELAY(1); continue; }
        /* rd + win may cross the end of the ring: send to the end, the rest from the start */
        const uint32_t first = (len - rd < win) ? len - rd : win;
        if (cached) {
            pk_dcache_invalidate(PK_RING_BASE + rd, first);
            if (first < win) pk_dcache_invalidate(PK_RING_BASE, win - first);
        }
        uint32_t *h = (uint32_t *)(uintptr_t)(PK_RING_BASE + rd);
        h[0] = RAW_MAGIC; h[1] = seq; h[2] = st.lost_bytes; h[3] = off;
        if (cached) pk_dcache_clean(PK_RING_BASE + rd, 16u);   /* else a later eviction writes it over newer samples */
        const uint32_t c0 = REG32(DWT_CYCCNT);
        int ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)(PK_RING_BASE + rd), first) >= 0;
        if (ok && first < win) ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)PK_RING_BASE, win - first) >= 0;
        usb += (uint32_t)(REG32(DWT_CYCCNT) - c0);
        if (!ok) { st.fails++; break; }
        rd = (rd + win) % len;
        seq++;
        busy++;
    }
    if (cached) pk_cache_off();
    pk_ring_stop(base);
    st.magic = RAW_STATS; st.windows = seq; st.ticks = XTASK_GET_TICK() - t0; st.cpt = g_pk_gw.cpt;
    st.ring_lo = (uint32_t)ring; st.ring_hi = (uint32_t)(ring >> 32);
    st.slot0 = REG32(G3_SCAN_SLOT0_A); st.slot1b = REG32(G3_SCAN_SLOT1_B); st.cur_nf = REG32(L1C_RF_CUR_NF);
    st.rx_ticks2 = REG32(RXDFE_TICKS(2)) - tk2; st.rx_ticks3 = REG32(RXDFE_TICKS(3)) - tk3;
    st.usb_lo = (uint32_t)usb; st.usb_hi = (uint32_t)(usb >> 32); st.win = win; st.len = len; st.ccr = REG32(SCB_CCR);
    if (!st.fails) usb_send_all(dev, (const uint8_t *)&st, sizeof st);
}
#endif

#if TG_CAPS_S2 || PK_N3
/* ---- Clean-room CEVA-XC Radio DSP helpers (receive DSP only; Goggles 3 addresses, contract.json caps.s2).
 * The N3 has the boot and RPC commands too (not the on-chip engines): its DSP is reset through L1C (n3_dsp_boot.h). ---- */
static uint32_t g_dsp_boot_cyc;

#if !PK_N3
COLD static void dsp_spin(uint32_t n)
{
    for (volatile uint32_t i = 0u; i < n; i++) __asm__ volatile("nop");
}

COLD static void dsp_halt(void)
{
    REG32(DSP_STALL_REG)   = 1u;
    REG32(DSP_RST_ASSERT0) = 0x40u;
    dsp_spin(200u);
    REG32(DSP_RST_ASSERT1) = 0x40u;
    dsp_spin(200u);
}

COLD static void dsp_clk_init(void)
{
    REG32(DSP_PMU_UNLOCK_REG) = DSP_PMU_UNLOCK_MAGIC;
    REG32(DSP_PMU_PLL_CTRL)  |= (1u << 24);
    for (uint32_t i = 0u; i < 200000u; i++) {
        if ((REG32(DSP_PMU_PLL_CTRL) & 0x80000000u) != 0u) break;
        __asm__ volatile("nop");
    }
    REG32(DSP_PMU_CLK_DIV)    = 0xf0001000u;
    REG32(DSP_PMU_CLK_SEL)    = 0x00c00080u;
    REG32(DSP_PMU_UNLOCK_REG) = 0u;
}
#endif

COLD static int dsp_stage_range_ok(uint32_t addr, uint32_t len)
{
    if (len == 0u || len > DSP_STAGE_CHUNK) return 0;
    const uint32_t end = addr + len;
    if (end < addr) return 0;
    if (addr >= DSP_BOOT_ADDR   && end <= DSP_BOOT_ADDR   + DSP_BOOT_MAX)  return 1;
    if (addr >= DSP_STAGE_ADDR  && end <= DSP_STAGE_ADDR  + DSP_STAGE_MAX) return 1;
    if (addr >= DSP_DMEM_GLOBAL && end <= DSP_DMEM_GLOBAL + DSP_DMEM_SIZE) return 1;
    return 0;
}

#if PK_N3
#include "n3_dsp_boot.h"

/* The N3's boot (DSP_CTL_BOOT): no halt and no clock setup from this core, the DSP runs at stock's clock.
 * method 0: through the L1C trampoline (n3_dsp_boot.h); method 2: the Goggles 3's register sequence from this core,
 * once, as a fallback the view asks for separately (it may hang the radio; a restart undoes it).
 * *diag: bits 0-7 trampoline calls seen (max 255), 8-15 boots it did, 16-23 the step it ended at (1 = not fw 0900,
 * 2 = no magic, 3 = magic), 24-31 the method + 1. */
COLD static int dsp_boot_n3(uint32_t base, uint32_t method, uint32_t *boot_cyc_out, uint32_t *diag)
{
    dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
    const uint32_t m = (method == 2u) ? 2u : 0u;
    uint32_t calls = 0u, boots = 0u, step = 2u;
    pk_ring_stop(base);
    pk_cycle_counter_start();
    const uint32_t hw = REG32(N3_DSP_HOOK_ADDR);
    if (hw != N3_DSP_HOOK_ORIG && hw != N3_DSP_HOOK_PATCH) {
        *diag = ((m + 1u) << 24) | (1u << 16);
        return -1;
    }
    mb->magic  = 0u;
    mb->cmd_op = 0u;
    mb->status = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t t0 = REG32(DWT_CYCCNT);
    /* method 2 (the Goggles 3's resets from this core) is gone: never needed, it might hang the radio, and its room went
     * to the 6+6-bit pack (2026-12-21). It answers "no answer" */
    if (m == 0u) {
        for (uint32_t i = 0u; i < N3_DSP_TRAMP_WORDS; i++) REG32(N3_DSP_TRAMP_ADDR + 4u * i) = n3_dsp_tramp[i];
        REG32(N3_DSP_TRIG_ADDR) = 0u;
        __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
        const uint32_t c0 = REG32(N3_DSP_TICK_ADDR), b0 = REG32(N3_DSP_BOOTS_ADDR);
        REG32(N3_DSP_HOOK_ADDR) = N3_DSP_HOOK_PATCH;
        __asm__ volatile("dsb sy" ::: "memory");
        REG32(N3_DSP_TRIG_ADDR) = DSP_BOOT_ADDR;
        __asm__ volatile("dsb sy" ::: "memory");
        for (uint32_t t = 0u; t < 300u && mb->magic != DSP_RPC_MAGIC; t++) VTASK_DELAY(1);
        REG32(N3_DSP_TRIG_ADDR) = 0u;                 /* not pulsed yet: it must not fire later */
        REG32(N3_DSP_HOOK_ADDR) = N3_DSP_HOOK_ORIG;   /* the stock call again; the trampoline stays unused in RAM */
        __asm__ volatile("dsb sy" ::: "memory");
        calls = REG32(N3_DSP_TICK_ADDR) - c0;
        boots = REG32(N3_DSP_BOOTS_ADDR) - b0;
    }
    const uint32_t dt = REG32(DWT_CYCCNT) - t0;
    __asm__ volatile("dsb sy" ::: "memory");
    const int ok = (mb->magic == DSP_RPC_MAGIC);
    if (ok) step = 3u;
    g_dsp_boot_cyc = dt;
    if (boot_cyc_out) *boot_cyc_out = dt;
    *diag = ((m + 1u) << 24) | (step << 16) | ((boots > 255u ? 255u : boots) << 8) | (calls > 255u ? 255u : calls);
    return ok ? 0 : -1;
}
#else

COLD static int dsp_boot_clean(uint32_t base, uint32_t *boot_cyc_out)
{
    dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
    pk_ring_stop(base);
    pk_cycle_counter_start();
    dsp_halt();
    mb->magic  = 0u;
    mb->cmd_op = 0u;
    mb->status = 0u;
    __asm__ volatile("dsb sy" ::: "memory");

    dsp_clk_init();
    const uint32_t t0 = REG32(DWT_CYCCNT);
    REG32(DSP_BOOT_VEC_REG) = DSP_BOOT_ADDR;
    REG32(DSP_STALL_REG)    = 1u;
    dsp_spin(200u);
    REG32(DSP_RST_REL0)     = 3u;
    dsp_spin(200u);
    REG32(DSP_RST_REL1)     = 3u;
    dsp_spin(200u);
    REG32(DSP_STALL_REG)    = 0u;
    dsp_spin(200u);
    REG32(DSP_KICK_REG)     = 0x20u;

    uint32_t spins = 20000000u;
    while (mb->magic != DSP_RPC_MAGIC && --spins) __asm__ volatile("nop");
    const uint32_t dt = REG32(DWT_CYCCNT) - t0;
    __asm__ volatile("dsb sy" ::: "memory");
    g_dsp_boot_cyc = dt;
    if (boot_cyc_out) *boot_cyc_out = dt;
    return (mb->magic == DSP_RPC_MAGIC) ? 0 : -1;
}
#endif

COLD static int dsp_rpc_call(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2,
                             uint32_t a3, uint32_t a4, uint32_t *exec_cyc_out)
{
    dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
    if (mb->magic != DSP_RPC_MAGIC) return -1;
    if (mb->cmd_op != 0u) return -2;
    pk_cycle_counter_start();
    mb->a0 = a0; mb->a1 = a1; mb->a2 = a2; mb->a3 = a3; mb->a4 = a4;
    mb->status = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t t0 = REG32(DWT_CYCCNT);
    mb->cmd_op = op;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t spins = 4000000u;
    while (mb->cmd_op != 0u && --spins) __asm__ volatile("nop");
    const uint32_t dt = REG32(DWT_CYCCNT) - t0;
    __asm__ volatile("dsb sy" ::: "memory");
    if (exec_cyc_out) *exec_cyc_out = dt;
    if (mb->cmd_op != 0u) return -3;
    return (mb->status == DSP_RPC_STATUS_OK) ? 0 : -4;
}

#endif

COLD static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                          const void *payload, uint32_t len)
{
    struct odji_rsp hdr;
    hdr.magic  = ODJI_MAGIC;
    hdr.cmd    = cmd;
    hdr.status = status;
    hdr.len    = len;
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;
    if (len > 0 && payload != NULL) {
        usb_send_all(dev, (const uint8_t *)payload, len);
    }
}

COLD static void odji_sdr_task(void *arg);
static void odji_sdr_task_big(void *arg)
{
    uint8_t fast[PK_FAST_LEN] __attribute__((aligned(32)));
    if (((uintptr_t)fast >> 20) == 0x200u) g_pk_fast = fast;
#if !PK_N3
    REG32(0x6117fff4u) = (uint32_t)(uintptr_t)fast;     /* test: where it went */
#endif
    odji_sdr_task(arg);
}

COLD static void odji_sdr_task(void *arg)
{
    (void)arg;
    VTASK_DELAY(300);

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200);
    }
    if (!dev) {
        for (;;) VTASK_DELAY(1000);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        for (;;) VTASK_DELAY(1000);
    }

    for (;;) {
        int n = DEV_READ(opened, 0, g_rx_buf, sizeof(g_rx_buf));
        if (n < 0) {
            VTASK_DELAY(20);
            continue;
        }
        if (n < (int)sizeof(struct odji_req)) {
            continue;
        }

        const struct odji_req *req = (const struct odji_req *)g_rx_buf;
        if (req->magic != ODJI_MAGIC) {
            continue;
        }
#if !PK_N3
        if (!g_usb_wide) g_usb_wide = usb_pool_widen();
#endif

        switch (req->cmd) {
        case CMD_PING: {
            uint32_t base = get_live_dump_base();
            uint32_t info[8];
            info[0] = XTASK_GET_TICK();
            info[1] = REG32(base + 0x00u);
            info[2] = REG32(base + 0x24u);
            info[3] = REG32(base + 0x2cu);
            info[4] = REG32(0x52040000u);
            info[5] = REG32(0x5200c000u);
            info[6] = base;
            info[7] = g_usb_wide;
            send_rsp(opened, CMD_PING, IQP_PROTO, info, sizeof(info));
            break;
        }
        case CMD_READ_MEM: {
            uint32_t addr = req->a0;
            uint32_t len  = req->a1;
            if (len > READ_MAX) len = READ_MAX;
            send_rsp(opened, CMD_READ_MEM, 0u, (const void *)(uintptr_t)addr, len);
            break;
        }
        case CMD_W32_BATCH: {
            uint32_t pairs = req->a0;
            /* all that it announces, or nothing: the rest of the buffer is an older request's */
            if (pairs > 64u || (uint32_t)n < sizeof(struct odji_req) + pairs * 8u) pairs = 0u;
            const uint32_t *kv = (const uint32_t *)(g_rx_buf + sizeof(struct odji_req));
            uint32_t ok = 0u;
            for (uint32_t i = 0; i < pairs; i++) {
                uint32_t a = kv[i * 2u] & ~3u;
                if (is_write_forbidden(a)) continue;
                REG32(a) = kv[i * 2u + 1u];
                ok++;
            }
            send_rsp(opened, CMD_W32_BATCH, ok, NULL, 0u);
            break;
        }
        case CMD_TUNE_5G: {
            uint32_t nf = req->a0 & 0xffffu;
            if (!is_valid_nf(nf)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_TUNE_5G, err, &err, 4u);
                break;
            }
            uint32_t ms = 0u;
#if TUNE_LAYOUT == 2
            g_n3_nf = nf;
#endif
            uint32_t cur = tune_5g_sync(nf, &ms);
            uint32_t res[2] = { cur, ms };
            send_rsp(opened, CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000003u, res, sizeof(res));
            break;
        }
#ifdef HOOK_RAW_TEST
        case CMD_RAW_TEST: {
            raw_test(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#else
        case CMD_IQ_STREAM_PACKED: {
            run_iq_stream_packed(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#endif
#if TG_GAIN_LAYOUT == 2
        case CMD_N3_GAIN:
            send_rsp(opened, CMD_N3_GAIN, n3_gain_ask((int32_t)req->a0), NULL, 0u);
            break;
        case CMD_N3_GAIN4:
            send_rsp(opened, CMD_N3_GAIN4, n3_gain_ask4(req->a0, req->a1, req->a2, req->a3), NULL, 0u);
            break;
#endif
        case CMD_RESTORE_DIGITAL: {
            restore_digital_stock();
            uint32_t ok = REG32(G3_SCAN_SLOT0_A);
            send_rsp(opened, CMD_RESTORE_DIGITAL, 0u, &ok, 4u);
            break;
        }
#if TG_CAPS_S2 || PK_N3
        case CMD_DSP_STAGE: {
            const uint32_t addr = req->a0;
            const uint32_t len  = req->a1;
            if (!dsp_stage_range_ok(addr, len) || (uint32_t)n < sizeof(struct odji_req) + len) {
                send_rsp(opened, CMD_DSP_STAGE, 0xe0000010u, NULL, 0u);
                break;
            }
            const uint8_t *src = g_rx_buf + sizeof(struct odji_req);
            volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)addr;
            for (uint32_t i = 0u; i < len; i++) dst[i] = src[i];
            __asm__ volatile("dsb sy" ::: "memory");
            send_rsp(opened, CMD_DSP_STAGE, 0u, &len, 4u);
            break;
        }
        case CMD_DSP_CTL: {
            dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
            dsp_ctl_rsp_t r = { 0u, 0u, 0u, 0u };
            uint32_t st = 0u;
            if (req->a0 == DSP_CTL_STATUS) {
                r.w0 = mb->magic; r.w1 = mb->status; r.cycles = g_dsp_boot_cyc; r.a4 = mb->a4;
            } else if (req->a0 == DSP_CTL_BOOT) {
#if PK_N3
                uint32_t diag = 0u;
                const int rc = dsp_boot_n3(get_live_dump_base(), req->a1, &r.cycles, &diag);
                r.w0 = mb->magic; r.w1 = mb->status; r.a4 = diag;   /* the N3: how the boot went (dsp_boot_n3) */
#else
                const int rc = dsp_boot_clean(get_live_dump_base(), &r.cycles);
                r.w0 = mb->magic; r.w1 = mb->status; r.a4 = mb->a4;
#endif
                if (rc != 0) st = 0xe0000011u;
            } else if (req->a0 == DSP_CTL_RPC) {
                uint32_t a2 = 0u, a3 = 0u, a4 = 0u;
                if ((uint32_t)n >= sizeof(struct odji_req) + 12u) {
                    const uint32_t *ex = (const uint32_t *)(g_rx_buf + sizeof(struct odji_req));
                    a2 = ex[0]; a3 = ex[1]; a4 = ex[2];
                }
                const int rc = dsp_rpc_call(req->a1, req->a2, req->a3, a2, a3, a4, &r.cycles);
                r.w0 = (uint32_t)rc; r.w1 = mb->status; r.a4 = mb->a4;
                if (rc != 0) st = 0xe0000020u | (uint32_t)(-rc);
#if PK_N3
            } else if (req->a0 == DSP_CTL_FE27) {
                if (req->a1 < 2u) {
                    fe27_reset();
                    g_fe.on = (req->a1 == 1u && mb->magic == DSP_RPC_MAGIC && mb->cmd_op == 0u) ? 1u : 0u;
                    g_fe.frames = g_fe.why = g_fe.wait_max = 0u;
                    for (uint32_t k = 0u; k < sizeof g_fe_stats / 4u; k++)       /* no memset in this image */
                        ((volatile uint32_t *)&g_fe_stats)[k] = 0u;
                    g_fe_stats.magic = FE27_STATS_MAGIC;
                    if (req->a1 == 1u && !g_fe.on) st = 0xe0000013u;
                }
                /* a4: where the view reads fe27_stats_t */
                r.w0 = g_fe.on | g_fe.why << 8 | g_fe.fails << 16; r.w1 = g_fe.frames; r.cycles = g_fe.wait_max;
                r.a4 = (uint32_t)(uintptr_t)&g_fe_stats;
#endif
            } else if (req->a0 == DSP_CTL_HALT) {
#if !PK_N3
                dsp_halt();                             /* the N3: no reset from this core; a radio reset stops it */
#endif
                mb->magic = 0u;
                __asm__ volatile("dsb sy" ::: "memory");
            } else {
                st = 0xe0000012u;
            }
            send_rsp(opened, CMD_DSP_CTL, st, &r, sizeof(r));
            break;
        }
#endif
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int odji_omc_hook(void)
{
    /* Map SHARERAM 0x73000000..0x733fffff RW via R12 and L1C ITCM 0x71000000..0x710fffff RW via R15 */
    map_shareram_mpu_r12();
    map_l1c_itcm_mpu_r15();

    /* Zero .bss in already-RW former LK SRAM (0x61180000, MPU R4) */
    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) {
        *p = 0u;
    }

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr;
    attr.name       = "odji_sdr";
    attr.stack_buf  = NULL;
    attr.stack_size = 0x1000u + PK_FAST_LEN + 0x400u;
    attr.priority   = 0x1au;
    attr.flags      = 0u;
    attr.entry      = odji_sdr_task_big;
    attr.arg        = NULL;
    attr.rsv[0]     = 0u;
    attr.rsv[1]     = 0u;
    attr.rsv[2]     = 0u;

    (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    if (!g_task_handle) {               /* no room for the big stack: as before */
        attr.stack_size = 0x1000u;
        attr.entry = odji_sdr_task;
        (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    }
    return ret;
}
