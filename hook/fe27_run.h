/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Goggles N3: the DSP as the stream's front end (OP 27, fe27_live.h). The four antennas combined, DC removed, mixed by
 * +500 kHz and resampled to 27 MS/s on the DSP, block after block of 1536 ring records into FE27_SLOTS slots, each
 * copied out to SHARERAM (FE27_EXT); this core starts the op without waiting, reads each copy when its flag says so,
 * writes its packed IQP_FMT_IQ66_27M bytes into the frame and frees it. Included by
 * hook.c (PK_N3) before run_iq_stream_packed. The tables are written once by the view (assets/fe27_live.bin), which then
 * turns this on with DSP_CTL_FE27. */
#ifndef TG_OPEN_OFDM_FE27_RUN_H
#define TG_OPEN_OFDM_FE27_RUN_H

#include "fe27_live.h"

#define FE27_D(a)       (*(volatile uint32_t *)(uintptr_t)(DSP_DMEM_GLOBAL + (a)))
#define FE27_DC_SHIFT   4u      /* 16 blocks x 50 us = 0.8 ms: tracks changing MRC weights without DC lag */

static struct {
    uint32_t on;                /* DSP_CTL_FE27 1; 0 again after a failure */
    uint32_t slot;              /* the next slot the DSP fills */
    uint32_t blocks;            /* since on: the DC's running mean grows to 2^FE27_DC_SHIFT blocks */
    int64_t  mi, mq;            /* 1536 x the DC (fe27_model.Fe27.dc) */
    uint32_t frames, fails, why;
    uint32_t checked;           /* the first copy since on compared with the DSP's slot */
    uint32_t wait_max;          /* cycles, the longest wait for a slot */
    uint32_t dcw;               /* the DC last written to FE27_DCV */
    uint32_t w[4];              /* the weights last written to FE27_CVEC */
    uint32_t shw;               /* the pack shift last written to the FIR's blocks and FE27_RND (~0: none yet) */
    uint32_t six;               /* this stream is IQP_FMT_IQ66_27M (always 1 now: 4+4 is gone from this path) */
} g_fe;

/* 6+6 bits: 8 blocks a frame, 16216 bytes, 16 KiB with iqp_frame_bytes' rounding: one USB request of the N3's */
#define FE27_MAX_BLK66  8u

static fe27_stats_t g_fe_stats;
_Static_assert(sizeof(fe27_stats_t) == 64u, "fe27_stats_t: 64 bytes, as the view reads it");

/* The DSP packs each block in its slot (fe27_kernels.emit_sub_fe_pack66): 2025 bytes of 6+6 bits from the slot's
 * start, 3 zero bytes after them (507 words). In the frame the blocks follow each other, so block k starts k bytes
 * past a word (mod 4): this core writes whole words, with the bytes still to come carried in g_tail. */
#define FE27_PK_WORDS   507u
_Static_assert(4u * FE27_PK_WORDS == 2028u, "fe27: 2025 bytes and 3 of zero");
_Static_assert(sizeof(struct iqp_frame_hdr) + FE27_MAX_BLK66 * 2025u + 4u <= CP_OUT_SLOT_MAX, "fe27: frame");
static uint32_t *g_fw;          /* the next whole word of the frame */
static uint32_t g_tail, g_tn;   /* the frame's last g_tn (0..3) bytes, not yet written */

static inline void fe27_words_begin(uint8_t *dst)  /* dst: just past the slot's frame header (a word's start) */
{
    g_fw = (uint32_t *)(void *)dst;
    g_tail = 0u;
    g_tn = 0u;
}

static inline void fe27_words_end(void)
{
    if (g_tn) *g_fw++ = g_tail;             /* the frame's last bytes (up to 3 over: in the frame's slot) */
    g_tn = 0u;
}

/* One block's 507 words from src to the frame, behind the g_tn bytes carried: see fe27_model.pack66 */
__attribute__((noinline)) static void fe27_words_block(const uint32_t *src)
{
    uint32_t *w = g_fw;
    const uint32_t n = g_tn;
    if (n == 0u) {
        _Pragma("clang loop unroll(disable)")         /* (ITCM: the hook's code has about 200 bytes to spare) */
        for (uint32_t i = 0u; i < 504u; i += 8u, src += 8, w += 8) {
            __builtin_prefetch(src + 64);
            w[0] = src[0]; w[1] = src[1]; w[2] = src[2]; w[3] = src[3];
            w[4] = src[4]; w[5] = src[5]; w[6] = src[6]; w[7] = src[7];
        }
        w[0] = src[0]; w[1] = src[1];
        g_tail = src[2];                    /* its byte 0 (2024), then zeros */
        w += 2;
    } else {
        const uint32_t a = 8u * n, b = 32u - a;
        uint32_t t = g_tail;
        _Pragma("clang loop unroll(disable)")         /* (ITCM: the hook's code has about 200 bytes to spare) */
        for (uint32_t i = 0u; i < 504u; i += 4u, src += 4, w += 4) {
            if ((i & 7u) == 0u) __builtin_prefetch(src + 64);
            const uint32_t x0 = src[0], x1 = src[1], x2 = src[2], x3 = src[3];
            w[0] = (x0 << a) | t;
            w[1] = (x1 << a) | (x0 >> b);
            w[2] = (x2 << a) | (x1 >> b);
            w[3] = (x3 << a) | (x2 >> b);
            t = x3 >> b;
        }
        const uint32_t x0 = src[0], x1 = src[1], x2 = src[2];
        w[0] = (x0 << a) | t;
        w[1] = (x1 << a) | (x0 >> b);
        w += 2;
        t = (x2 << a) | (x1 >> b);          /* n bytes of x1's, byte 2024, zeros */
        if (n == 3u) { *w++ = t; t = 0u; }
        g_tail = t;
    }
    g_fw = w;
    g_tn = (n + 1u) & 3u;
}

/* [hi:lo] Q7 -> x 32 (W of fe27_kernels: the output a quarter of the AP's sum). |w| 89 x 32 = 2848: full-scale int8 on
 * all four antennas, a DC as large, the mix and the FIR stay under 2^15 (fe27_model.bound_check; x 64 could wrap) */
static inline uint32_t fe27_w32(uint32_t w)
{
    const int32_t lo = (int16_t)(w & 0xffffu) * 32, hi = (int16_t)(w >> 16) * 32;
    return ((uint32_t)hi << 16) | ((uint32_t)lo & 0xffffu);
}

/* The frame's peak as ap_mrc4_level (one record in 32), from whole cache lines: the 4 records of one line in every
 * 128. A quarter of its misses (each ~100 cycles from SHARERAM: 3.7 cycles a sample, 2026-12-21), the next line
 * on its way while this one is summed */
static uint32_t fe27_level(const uint32_t *w, const uint32_t *ring, uint32_t ring_len, uint32_t rd, uint32_t n)
{
    uint32_t pk = 0u, off = (rd + 31u) & ~31u;
    if (off >= ring_len) off -= ring_len;
    for (uint32_t k = 0u; k < n; k += 128u) {
        uint32_t nx = off + 128u * 8u;
        if (nx >= ring_len) nx -= ring_len;
        __builtin_prefetch(ring + (nx >> 2));
        for (uint32_t r = 0u; r < 4u; r++) {
            uint32_t o = off + 8u * r;
            if (o >= ring_len) o -= ring_len;
            int32_t oi, oq;
            ap_mrc4_sum1(ring[o >> 2], ring[(o >> 2) + 1u], w, &oi, &oq);
            const uint32_t ai = (uint32_t)(oi < 0 ? -oi : oi), aq = (uint32_t)(oq < 0 ? -oq : oq);
            if (ai > pk) pk = ai;
            if (aq > pk) pk = aq;
        }
        off = nx;
    }
    return pk;
}

COLD static void fe27_reset(void)
{
    for (uint32_t s = 0u; s < FE27_SLOTS; s++) FE27_D(FE27_FLAGS + 16u * s) = 0u;
    for (uint32_t l = 0u; l < 16u; l++) FE27_D(FE27_DCV + 4u * l) = 0u;
    g_fe.slot = 0u;
    g_fe.blocks = 0u;
    g_fe.mi = g_fe.mq = 0;
    g_fe.checked = 0u;
    g_fe.dcw = 0u;
    for (uint32_t v = 0u; v < 4u; v++) g_fe.w[v] = 0x80008000u;    /* |w| <= 89 * 32: never a weight, so written first */
    g_fe.shw = ~0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Copy descriptors, weights, the run block, the pack shift sh if it changed; then the op, without waiting.
 * 0: the DSP not there or busy */
static uint32_t fe27_start(uint32_t ring, uint32_t ring_len, uint32_t rd, uint32_t nblk, const ap_mrc4_t *m, uint32_t sh)
{
    dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
    if (mb->magic != DSP_RPC_MAGIC || mb->cmd_op != 0u) { g_fe.why = mb->magic != DSP_RPC_MAGIC ? 1u : 2u; return 0u; }
    const uint32_t wv[4] = { fe27_w32(m->wr01), fe27_w32(m->wi01), fe27_w32(m->wr23), fe27_w32(m->wi23) };
    uint32_t same = 1u;
    for (uint32_t v = 0u; v < 4u; v++) {        /* DMEM over the bus: only the vectors that changed */
        if (wv[v] == g_fe.w[v]) continue;
        same = 0u;
        for (uint32_t l = 0u; l < 16u; l++) FE27_D(FE27_CVEC + 64u * v + 4u * l) = wv[v];
        g_fe.w[v] = wv[v];
    }
    g_fe_stats.wskip += same;
    for (uint32_t k = 0u; k < nblk; k++) {
        const uint32_t off = (rd + k * FE27_BLK_IN * 8u) % ring_len, nb = FE27_BLK_IN * 8u;
        const uint32_t n1 = (ring_len - off < nb) ? ring_len - off : nb;
        const uint32_t d = FE27_CDESC + 32u * k;
        FE27_D(d + 0u)  = ring + off;
        FE27_D(d + 4u)  = FE27_SRC;
        FE27_D(d + 8u)  = n1;
        FE27_D(d + 12u) = ring;
        FE27_D(d + 16u) = FE27_SRC + n1;
        FE27_D(d + 20u) = nb - n1;
        FE27_D(d + 24u) = FE27_CDESC + 32u * (k + 1u);
        FE27_D(d + 28u) = 0u;
    }
    if (sh != g_fe.shw) {       /* fe27_model.pack_params(sh, 2): (y + r) >> (sh - 2) on the DSP, r in its rounding; sh < 2: y << (2 - sh) */
        const uint32_t vsh = 2u - sh, rnd = 2u + (sh >= 3u ? 1u << (sh - 3u) : 0u);
        for (uint32_t s = 0u; s < FE27_SLOTS; s++) FE27_D(FE27_PB_FIR + 32u * s + 20u) = vsh;
        for (uint32_t l = 0u; l < 16u; l++) FE27_D(FE27_RND + 4u * l) = rnd * 0x10001u;
        g_fe.shw = sh;
    }
    FE27_D(FE27_RB + 0u) = FE27_CDESC;
    FE27_D(FE27_RB + 4u) = FE27_SDESC + FE27_SDESC_BYTES * g_fe.slot;
    FE27_D(FE27_RB + 8u) = nblk;
    mb->a0 = mb->a1 = mb->a2 = mb->a3 = mb->a4 = 0u;
    mb->status = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    mb->cmd_op = FE27_OP_RUN;
    __asm__ volatile("dsb sy" ::: "memory");
    return 1u;
}

/* The next slot (its copy in SHARERAM) to 2025 bytes of 6+6 bits (the DSP has rounded, shifted, clamped and packed
 * it), its sums into the DC. Written through g_fw (fe27_words_begin). 0: the slot did not come within `limit` cycles,
 * or (once) its copy is not the DSP's slot */
_Static_assert(sizeof(struct iqp_frame_hdr) % 4u == 0u, "fe27_block: word stores");
static uint32_t fe27_block(uint32_t limit)
{
    const uint32_t s = g_fe.slot, flag = FE27_FLAGS + 16u * s;
    const uint32_t t0 = REG32(DWT_CYCCNT);
    while (FE27_D(flag) == 0u) {
        if ((uint32_t)(REG32(DWT_CYCCNT) - t0) > limit) { g_fe.why = 3u; return 0u; }
    }
    const uint32_t t1 = REG32(DWT_CYCCNT), dt = (uint32_t)(t1 - t0);
    if (dt > g_fe.wait_max) g_fe.wait_max = dt;
    g_fe_stats.c[2] += dt >> 4;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t ext = FE27_EXT + s * FE27_SLOT_BYTES;
    pk_dcache_invalidate(ext, 4u * FE27_PK_WORDS);            /* the packed words */
    pk_dcache_invalidate(ext + FE27_OUT_BYTES, 128u);         /* the sums */
    const uint32_t *src = (const uint32_t *)(uintptr_t)ext;
    if (!g_fe.checked) {                    /* DDMA out not seen on this chip before: 16 words of the first copy */
        _Pragma("clang loop unroll(disable)")
        for (uint32_t l = 0u; l < 16u; l++)
            if (src[l] != FE27_D(FE27_SLOT + s * FE27_SLOT_BYTES + 4u * l)) { g_fe.why = 6u; return 0u; }
        g_fe.checked = 1u;
    }
    /* the first lines on their way; in the loop the lines 256 bytes ahead (SHARERAM misses overlap the packing) */
    for (uint32_t o = 0u; o < 64u; o += 8u) __builtin_prefetch(src + o);
    const uint32_t t2 = REG32(DWT_CYCCNT);
    g_fe_stats.c[3] += (uint32_t)(t2 - t1) >> 4;
    fe27_words_block(src);
    const uint32_t *sums = (const uint32_t *)(uintptr_t)(ext + FE27_OUT_BYTES);
    int64_t si = 0, sq = 0;
    for (uint32_t l = 0u; l < 16u; l++) { si += (int32_t)sums[l]; sq += (int32_t)sums[16u + l]; }
    __asm__ volatile("dsb sy" ::: "memory");
    FE27_D(flag) = 0u;
    /* the DC as fe27_model: M += (sum - M) >> s, s growing to FE27_DC_SHIFT; dc = M / 1536 (43691 / 2^26) */
    uint32_t k = 0u;
    while (k < FE27_DC_SHIFT && (2u << k) <= g_fe.blocks + 1u) k++;
    g_fe.mi += (si - g_fe.mi) >> k;
    g_fe.mq += (sq - g_fe.mq) >> k;
    g_fe.blocks++;
    const int32_t di = (int32_t)((g_fe.mi * 43691) >> 26), dq = (int32_t)((g_fe.mq * 43691) >> 26);
    const uint32_t dw = ((uint32_t)dq << 16) | ((uint32_t)di & 0xffffu);
    if (dw != g_fe.dcw) {                   /* the DC settles: most blocks need no write over to DMEM */
        for (uint32_t l = 0u; l < 16u; l++) FE27_D(FE27_DCV + 4u * l) = dw;
        g_fe.dcw = dw;
    }
    g_fe.slot = (s + 1u) % FE27_SLOTS;
    g_fe_stats.c[4] += (uint32_t)(REG32(DWT_CYCCNT) - t2) >> 4;
    return 1u;
}

/* The op's end: after its last slot it ends within a few us */
static uint32_t fe27_end(uint32_t limit)
{
    dsp_rpc_mbox_t *const mb = (dsp_rpc_mbox_t *)(uintptr_t)DSP_MBOX_GLOBAL;
    const uint32_t t0 = REG32(DWT_CYCCNT);
    while (mb->cmd_op != 0u)
        if ((uint32_t)(REG32(DWT_CYCCNT) - t0) > limit) { g_fe.why = 4u; return 0u; }
    g_fe_stats.c[2] += (uint32_t)(REG32(DWT_CYCCNT) - t0) >> 4;
    __asm__ volatile("dsb sy" ::: "memory");
    if (mb->status != DSP_RPC_STATUS_OK) { g_fe.why = 5u; return 0u; }
    g_fe.frames++;
    return 1u;
}

/* A failure: no more of it until the view turns it on again (the stream ends, the next one is the CP/AP path) */
COLD static void fe27_fail(void)
{
    g_fe.on = 0u;
    g_fe.fails++;
    for (uint32_t s = 0u; s < FE27_SLOTS; s++) FE27_D(FE27_FLAGS + 16u * s) = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

#endif
