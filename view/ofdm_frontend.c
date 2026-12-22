/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM OFDM FrontEnd (ported from fpvDROID/kepyur native/dsp/hdz/frontend.cpp, mode.h, symbol_kind.h). */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif
#include "ofdm_frontend.h"
#include "ofdm_channel.h"
#include "ofdm_fft.h"
#include "ofdm_pair.h"
#include "ofdm_tables.h"
#include <math.h>
#include <stdio.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#if defined(__linux__)
#include <sched.h>
#include <unistd.h>
#endif
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RING_SZ      (1u << 19)
#define RING_MASK    (RING_SZ - 1u)
#define ACQ_SYMS     200
/* cp_start's line: the prefix is the CP places that agree to half the samples' power; and the line of a try for a
 * lock that looks first (fe_acq_prefix), a fiftieth under it */
#define PREFIX_LINE  0.5
#define LOOK_LINE    0.49
#define SEARCH_SYMS  64
#define HOLD_SYMS    512
/* A lock that has brought pictures is held for so long without a signal (2 s): the clock measured on a recorded Air65
 * was steady to 3 samples a second and the prefix has 32, so when the signal is back the picture goes on where the
 * transmitter's is, with no search and no wait for the next header. */
#define COAST_SYMS   51200
#define COAST_FRAMES 3
#define COAST_MOVE   64      /* samples: a window this little off after a gap is put right with the frame's count kept */
#define HERE_AMP     0.15f   /* pilots under so much of their running mean: the signal is gone, whatever they agree on */
#define BACK_SAMPLES 8      /* into the prefix from where the channel's mean delay is kept */
#define NO_FRAME_SYM 12800u
#define FLY_MAX      30
#define STUCK_SURE   1.5f    /* the pilots' place stands out of the other three by so much, or it has no vote */
#define UNREAD_LIM   8
#define AWAY_SYMS    8       /* symbols in a row without the pilots: no rows are handed on until they are back */
#define BACK_SYMS    4       /* agreeing symbols in a row that say the signal is back (one alone noise has now and then) */
#define UNREAD_EVERY 64
#define MOVES_UNREAD 3u
/* In symbols: new gains, each for the GAIN_EVERY symbols in the middle of the AVG_SYMS they are taken from; the roots' signs
 * anew from the pilots; the carriers' weights in the measures (the last two with new gains only).
 * Measured 2026-12-19 on a recorded Air65 through a simulated channel (PSNR against the clean picture): 32 symbols, with
 * the gains used up to 8 symbols after their middle, lost 2 to 4 dB to 16 in their middle once echoes turn 100 to 500 times
 * a second, as they do in flight. The noise of the shorter mean is what ofdm_channel.c's fit over the carriers takes out. */
#ifndef GAIN_EVERY
#define GAIN_EVERY   8
#endif
#ifndef AVG_SYMS
#define AVG_SYMS     16      /* a multiple of GAIN_EVERY and 4 */
#endif
#define SIGN_EVERY   8
/* The channel is taken at two places GAIN_EVERY symbols apart, before a symbol and after it: held for the GAIN_EVERY symbols
 * around one place, the gains were up to 4 symbols off, 0.3 radian for an echo turning 300 times a second. */
/* The scattered pilots are sent at 4/3 of the cells' mean size, so the channel taken from them gives the cells' size as
 * well. Measured from the symbols' power it read too small in noise (the outer points fell inside the line), and after
 * every gap it was wrong for some 150 symbols. A transmitter with other pilots is told by size_avg. */
#define COMB_SIZE    (4.0f / 3.0f)
#define AGREE_MIN    0.25f   /* ofdm_known_t.agree with signs that are not the transmitter's: 0.1. Then the roots do, as before */
#define STRANGE_MAX  50      /* times GAIN_EVERY symbols: 16 ms */
#define STRANGE_TRUST 16     /* once they fitted so often in a row, 4 misses in a row are a fade */
/* The samples a symbol is taken from follow the pilots from one symbol to the next, so over a flight's changing echoes
 * their place wandered off (10 samples a second and more) until the next symbol came in, and after a gap it could stay
 * wrong. The equalizer sees the channel's delay: its place is drawn back by HOME_K of what it is off a symbol, at most
 * HOME_MAX / 4 samples (PREF_ALPHA), too slow for the gains to notice. */
#define HOME_K       0.002
#define HOME_MAX     0.01
#define WEIGH_EVERY  32
#define MOVE_MAX     6.0
/* The pilots' mean a symbol is compared with. At 1/16 it was 0.6 ms old: when one echo faded and another took its place, the
 * symbols looked 2 to 3 samples moved against it and were turned that way, 10 to 20 in a row. */
#define PREF_ALPHA   (1.0f / 4.0f)
#define BAD_SYM      0.016f
#define KP_LOOP      0.1
#define KI_LOOP      0.0025
#define KF_LOOP      0.02

#define BIN(k)     ((k) + 513)
#define CARRIER(j) ((j) - 513)
#define B0         BIN(-444)
#define MID_BIN    BIN(0)
#define END_BIN    (B0 + OFDM_EQ_NB)

/* ---- Carrier layout ---- */
typedef struct {
    int      pil[24];
    int      pil_fft[24];
    int      comb[112];
    uint8_t  data[OFDM_N], scale[OFDM_N], all_data[OFDM_N], band[OFDM_N];
    uint16_t all_data_m[OFDM_N];
    float    scale_f[OFDM_N], all_data_f[OFDM_N];
    float    pil_f[24], pil_off[24], pil_k[24], pil_sk, pil_inv_denom;
    int      occupied[OFDM_N], n_occupied;
    int      hole[16], n_hole;
    int      n_scale, n_all_data;
    uint8_t  gx[4][OFDM_N], gx_cell[4][OFDM_N];
    uint16_t cell[4][OFDM_N];
    int      n_cell[4];
#if defined(__aarch64__)
    uint16_t scale_m[OFDM_EQ_NB];
    uint16_t seq_sg[2][OFDM_EQ_NB];    /* SEQ_NEG as sign bits */
    uint16_t cell_base[4][64];
    uint8_t  cell_wide[4][64];
    uint8_t  cell_idx[4][64][16];
    int      cell_blks[4];
#endif
} layout_t;

static layout_t g_lay;

/* ---- The symbols without cells, by what is in them ----
 * Measured 2026-12-19 on a recorded Air65 (720p60, 71 frames): a frame's symbol 3 and its symbols 4 to 16, 0 and 1, and
 * the few without cells inside the picture, carry two fixed sequences of signs on the real axis, the same in all four
 * pilot phases on the carriers that carry data in each of them: SEQ_FILL in all of them, SEQ_SYNC in symbol 3 alone.
 * A correlation adds up over some 700 carriers, so such a symbol is told far deeper in noise than by the shape of its
 * points, which failed first in a fade: a header missed cost its picture, a symbol misjudged inside the picture
 * shifted every cell after it.
 * With a transmitter that sends other sequences nothing changes: they count only once a header has been seen whose
 * SEQ_SYNC and the SEQ_FILLs after it all match (fe->seq_left), and for SEQ_KEEP symbols after the last such one. */
#ifndef FE_SEQ
#define FE_SEQ       1           /* 0: the decoder as it was; so does OFDM_SEQ=0 in the environment */
#endif
#define SEQ_MATCH    0.045f      /* of the squared correlation: 0.93 to 0.97 for a clean one, 1 / 700 for any other symbol */
/* A frame begun on schedule, its header not seen, was given up when more than half its symbols were worse than BAD_SYM
 * (-18 dB): with a weak signal that is every one of them, so each header missed cost its picture. With the sequences
 * known a header is missed only in a deep fade, and the frame is given up at this instead (-10.7 dB, or pilots that do
 * not agree): what a window off its place gives (-9 dB), not what noise does (-11.2 dB at an SNR of 8 dB). */
#define BAD_SEQ      0.085f
#define SEQ_AXES     (-0.5f)     /* a symbol whose points lie clearly off the axes (a clean picture symbol: -0.87) is not asked */
#define SEQ_KEEP     80000       /* symbols (3 s) */
enum { SEQ_FILL = 0, SEQ_SYNC = 1 };
static const uint32_t SEQ_NEG[2][(OFDM_EQ_NB + 31) / 32] = {   /* carrier -444 + i: bit i set: -1 */
    { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
      0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
      0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
      0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
    { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
      0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
      0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
      0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
};
static int      g_lay_ready = 0;

static void layout_init(void) {
    if (g_lay_ready) return;
    memset(&g_lay, 0, sizeof g_lay);
    for (int i = 0; i < 24; i++) g_lay.pil[i] = BIN(OFDM_PILOTS[i]);
    float pil_sk = 0.0f, pil_skk = 0.0f;
    for (int i = 0; i < 24; i++) {
        const float pk = (float)OFDM_PILOTS[i];
        g_lay.pil_f[i] = (float)g_lay.pil[i];
        g_lay.pil_k[i] = pk;
        g_lay.pil_fft[i] = (g_lay.pil[i] + OFDM_N / 2) & (OFDM_N - 1);
        g_lay.pil_off[i] = (float)(g_lay.pil[i] - OFDM_N / 2);
        pil_sk += pk;
        pil_skk += pk * pk;
    }
    g_lay.pil_sk = pil_sk;
    g_lay.pil_inv_denom = 1.0f / (24.0f * pil_skk - pil_sk * pil_sk);
    int n_comb = 0;
    for (int j = 0; j < OFDM_N; j++) {
        int k = CARRIER(j);
        int is_pil = 0;
        for (int i = 0; i < 24; i++) if (OFDM_PILOTS[i] == k) { is_pil = 1; break; }
        g_lay.band[j] = (abs(k) <= 444) ? 1 : 0;
        if (g_lay.band[j] && (((k % 8) + 8) % 8) == 4) g_lay.comb[n_comb++] = j;
        g_lay.data[j]  = (g_lay.band[j] && abs(k) >= 12 && !is_pil) ? 1 : 0;
        g_lay.scale[j] = (g_lay.data[j] && (((k % 8) + 8) % 8) != 4) ? 1 : 0;
        g_lay.all_data[j] = OFDM_DATA_CELL[0][j] & OFDM_DATA_CELL[1][j] & OFDM_DATA_CELL[2][j] & OFDM_DATA_CELL[3][j];
        if (g_lay.band[j] && !(k >= -8 && k <= 3)) g_lay.occupied[g_lay.n_occupied++] = k;
        g_lay.n_scale += g_lay.scale[j];
        g_lay.n_all_data += g_lay.all_data[j];
        g_lay.scale_f[j] = (float)g_lay.scale[j];
        g_lay.all_data_f[j] = (float)g_lay.all_data[j];
        g_lay.all_data_m[j] = g_lay.all_data[j] ? 0xffffu : 0u;
        if (k >= -8 && k <= 3 && k != 0) g_lay.hole[g_lay.n_hole++] = k;
    }
#if defined(__aarch64__)
    for (int j = 0; j < OFDM_EQ_NB; j++)
        g_lay.scale_m[j] = g_lay.scale[B0 + j] ? 0xffffu : 0u;
    for (int q = 0; q < 2; q++)
        for (int j = 0; j < OFDM_EQ_NB; j++)
            g_lay.seq_sg[q][j] = (SEQ_NEG[q][j >> 5] >> (j & 31)) & 1u ? 0x8000u : 0u;
#endif
    for (int ph = 0; ph < 4; ph++) {
        for (int j = OFDM_N - 1; j >= 0; j--) {
            int fi = OFDM_XOR_PATTERN[ph][j] >> 2;
            int fq = OFDM_XOR_PATTERN[ph][j] & 3;
            g_lay.gx[ph][j] = (uint8_t)((fi >= 2) | ((fq >= 2) << 1)
                                        | ((fi == 0 || fi == 3) << 2)
                                        | ((fq == 0 || fq == 3) << 3));
            if (OFDM_DATA_CELL[ph][j] && g_lay.band[j])
                g_lay.cell[ph][g_lay.n_cell[ph]++] = (uint16_t)j;
        }
        for (int i = 0; i < g_lay.n_cell[ph]; i++)
            g_lay.gx_cell[ph][i] = g_lay.gx[ph][g_lay.cell[ph][i]];
#if defined(__aarch64__)
        int blks = g_lay.n_cell[ph] / 16;
        if (blks > 64) blks = 64;
        g_lay.cell_blks[ph] = blks;
        for (int b = 0; b < blks; b++) {
            uint16_t min_j = OFDM_N, max_j = 0;
            for (int k = 0; k < 16; k++) {
                const uint16_t j = g_lay.cell[ph][16 * b + k];
                if (j < min_j) min_j = j;
                if (j > max_j) max_j = j;
            }
            const int span = (int)max_j - (int)min_j;
            g_lay.cell_base[ph][b] = min_j;
            if (span < 32 && (int)min_j + 32 <= OFDM_N) g_lay.cell_wide[ph][b] = 0;
            else if (span < 64 && (int)min_j + 64 <= OFDM_N) g_lay.cell_wide[ph][b] = 1;
            else g_lay.cell_wide[ph][b] = 2;
            for (int k = 0; k < 16; k++)
                g_lay.cell_idx[ph][b][k] = (uint8_t)(g_lay.cell[ph][16 * b + k] - min_j);
        }
#endif
    }
    g_lay_ready = 1;
}

/* ---- Fast math helpers ---- */
static inline double wrap_d(double a) {
    return a - 2.0 * M_PI * floor((a + M_PI) / (2.0 * M_PI));
}

static inline float atan2_fast(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y);
    float mn = ax < ay ? ax : ay, mx = ax > ay ? ax : ay;
    float t = mn / (mx + 1e-30f), u = t * t;
    float r = t * (0.999999328f + u * (-0.333263745f + u * (0.198798722f
                + u * (-0.134804056f + u * (0.0837415565f + u * (-0.0368986292f + u * 0.00782548295f))))));
    if (ay > ax) r = (float)(M_PI * 0.5) - r;
    if (x < 0.0f) r = (float)M_PI - r;
    return copysignf(r, y);
}

static inline float wrap_fast(float a) {
    return a - (float)(2.0 * M_PI) * (float)((int)(a * (float)(1.0 / (2.0 * M_PI)) + (a < 0.0f ? -0.5f : 0.5f)));
}

static inline void sincos_fast(float a, float *sn, float *cs) {
    float h = a * 0.5f, u = h * h;
    float sh = h * (0.999999996f + u * (-0.16666658f + u * (0.00833305062f
                + u * (-0.000198090464f + u * 2.60516628e-06f))));
    float ch = 0.999999953f + u * (-0.499999051f + u * (0.0416635789f
                + u * (-0.00138536669f + u * 2.31531742e-05f)));
    *sn = 2.0f * sh * ch;
    *cs = 1.0f - 2.0f * sh * sh;
}

#if !defined(__aarch64__)
static void turn_c(const float *restrict x, const float *restrict cr, const float *restrict ci,
                   float *restrict yr, float *restrict yi, int n, int conj) {
    if (!conj) {
        for (int i = 0; i < n; i++) {
            yr[i] = x[2 * i] * cr[i] - x[2 * i + 1] * ci[i];
            yi[i] = x[2 * i] * ci[i] + x[2 * i + 1] * cr[i];
        }
    } else {
        for (int i = 0; i < n; i++) {
            float xr = x[2 * i], xi = -x[2 * i + 1];
            yr[i] = xr * cr[i] - xi * ci[i];
            yi[i] = xr * ci[i] + xi * cr[i];
        }
    }
}

static void turn_to(const float *restrict xr, const float *restrict xi,
                    const float *restrict cr, const float *restrict ci,
                    float *restrict y, int n) {
    for (int i = 0; i < n; i++) {
        y[2 * i]     = xr[i] * cr[i] - xi[i] * ci[i];
        y[2 * i + 1] = xr[i] * ci[i] + xi[i] * cr[i];
    }
}
#endif

static float corr_add(const float *restrict x, const float *restrict y,
                      float *restrict fr, float *restrict fi, int n) {
    float pw = 0.0f;
    for (int i = 0; i < n; i++) {
        float xr = x[2 * i], xi = x[2 * i + 1], yr = y[2 * i], yi = y[2 * i + 1];
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    return pw;
}

#if defined(__aarch64__)
#define OFDM_FP16 __attribute__((target("fullfp16")))
_Static_assert((int)OFDM_RING_F16_SCALE == (int)OFDM_FFT_H_SCALE, "f16 ring scale must match FFT scale");

OFDM_FP16 static float corr_add_f16(const ofdm_cf16_t *restrict x, const ofdm_cf16_t *restrict y,
                                   float *restrict fr, float *restrict fi, int n) {
    const float16_t *xp = (const float16_t *)x, *yp = (const float16_t *)y;
    float32x4_t pwv = vdupq_n_f32(0.0f);
    int i = 0;
    for (; i + 8 <= n; i += 8) {
        const float16x8x2_t xv = vld2q_f16(xp + 2 * i), yv = vld2q_f16(yp + 2 * i);
        for (int h = 0; h < 2; h++) {
            const float32x4_t xr = h ? vcvt_f32_f16(vget_high_f16(xv.val[0])) : vcvt_f32_f16(vget_low_f16(xv.val[0]));
            const float32x4_t xi = h ? vcvt_f32_f16(vget_high_f16(xv.val[1])) : vcvt_f32_f16(vget_low_f16(xv.val[1]));
            const float32x4_t yr = h ? vcvt_f32_f16(vget_high_f16(yv.val[0])) : vcvt_f32_f16(vget_low_f16(yv.val[0]));
            const float32x4_t yi = h ? vcvt_f32_f16(vget_high_f16(yv.val[1])) : vcvt_f32_f16(vget_low_f16(yv.val[1]));
            const int off = i + 4 * h;
            vst1q_f32(fr + off, vfmaq_f32(vfmaq_f32(vld1q_f32(fr + off), xr, yr), xi, yi));
            vst1q_f32(fi + off, vfmsq_f32(vfmaq_f32(vld1q_f32(fi + off), xi, yr), xr, yi));
            pwv = vfmaq_f32(vfmaq_f32(pwv, xr, xr), xi, xi);
        }
    }
    float pw = vaddvq_f32(pwv);
    for (; i < n; i++) {
        const float xr = (float)x[i].re, xi = (float)x[i].im, yr = (float)y[i].re, yi = (float)y[i].im;
        fr[i] += xr * yr + xi * yi;
        fi[i] += xi * yr - xr * yi;
        pw += xr * xr + xi * xi;
    }
    return pw;
}
/* exp(i(a + b k)) for k = 0..7 in two vectors and the turn to k + 8: the rotations below make their oscillator as
 * they go, where a separate pass of ofdm_ramp wrote and read back 8 KB a symbol (on the goggles it cost the tracker
 * as much as the rotations themselves). Chains of 128 steps: a float error of about 1e-5, far below the signal's. */
typedef struct { float32x4_t r[2], i[2]; float wr, wi; } osc8_t;

static osc8_t osc8_scaled(double a, double b, double scale) {
    osc8_t o;
    float r[8], q[8];
    double cr = cos(a) * scale, ci = sin(a) * scale;
    const double wr = cos(b), wi = sin(b);
    for (int k = 0; k < 8; k++) {
        r[k] = (float)cr; q[k] = (float)ci;
        const double t = cr * wr - ci * wi;
        ci = cr * wi + ci * wr; cr = t;
    }
    const double w2r = wr * wr - wi * wi, w2i = 2.0 * wr * wi;
    const double w4r = w2r * w2r - w2i * w2i, w4i = 2.0 * w2r * w2i;
    o.wr = (float)(w4r * w4r - w4i * w4i); o.wi = (float)(2.0 * w4r * w4i);
    o.r[0] = vld1q_f32(r); o.r[1] = vld1q_f32(r + 4);
    o.i[0] = vld1q_f32(q); o.i[1] = vld1q_f32(q + 4);
    return o;
}

static osc8_t osc8(double a, double b) { return osc8_scaled(a, b, 1.0); }

static inline void osc8_step(osc8_t *o) {
    for (int h = 0; h < 2; h++) {
        const float32x4_t r = o->r[h], q = o->i[h];
        o->r[h] = vfmsq_n_f32(vmulq_n_f32(r, o->wr), q, o->wi);
        o->i[h] = vfmaq_n_f32(vmulq_n_f32(r, o->wi), q, o->wr);
    }
}

/* y = x (ofdm_cf16_t, pre-scaled by OFDM_RING_F16_SCALE, conjugated when conj) * exp(i(a + b k)) / OFDM_RING_F16_SCALE, into split float32 arrays */
OFDM_FP16 static void turn_c_ramp_from_f16(const ofdm_cf16_t *restrict x, float *restrict yr, float *restrict yi,
                                          int n, int conj, double a, double b) {
    osc8_t o = osc8_scaled(a, b, 1.0 / (double)OFDM_RING_F16_SCALE);
    const float32x4_t sg = vdupq_n_f32(conj ? -1.0f : 1.0f);
    int k = 0;
    for (; k + 8 <= n; k += 8, osc8_step(&o)) {
        const float16x8x2_t v = vld2q_f16((const float16_t *)(x + k));
        for (int h = 0; h < 2; h++) {
            const float32x4_t p = h ? vcvt_f32_f16(vget_high_f16(v.val[0])) : vcvt_f32_f16(vget_low_f16(v.val[0]));
            const float32x4_t q = vmulq_f32(h ? vcvt_f32_f16(vget_high_f16(v.val[1])) : vcvt_f32_f16(vget_low_f16(v.val[1])), sg);
            vst1q_f32(yr + k + 4 * h, vfmsq_f32(vmulq_f32(p, o.r[h]), q, o.i[h]));
            vst1q_f32(yi + k + 4 * h, vfmaq_f32(vmulq_f32(p, o.i[h]), q, o.r[h]));
        }
    }
    float cr[8], ci[8];
    vst1q_f32(cr, o.r[0]); vst1q_f32(cr + 4, o.r[1]); vst1q_f32(ci, o.i[0]); vst1q_f32(ci + 4, o.i[1]);
    for (int t = 0; k < n; k++, t++) {
        const float p = (float)x[k].re, q = conj ? -(float)x[k].im : (float)x[k].im;
        yr[k] = p * cr[t] - q * ci[t];
        yi[k] = p * ci[t] + q * cr[t];
    }
}

/* y = x (ofdm_cf16_t already scaled by OFDM_RING_F16_SCALE == OFDM_FFT_H_SCALE, conjugated when conj) * exp(i(a + b k)), into split FP16 arrays */
OFDM_FP16 static void turn_c_ramp_f16(const ofdm_cf16_t *restrict x, float16_t *restrict yr, float16_t *restrict yi,
                                     int n, int conj, double a, double b) {
    float sa, ca, sb, cb;
    sincos_fast(wrap_fast((float)a), &sa, &ca);
    sincos_fast(wrap_fast((float)b), &sb, &cb);
    double cr = (double)ca, ci = (double)sa;
    const double wr = (double)cb, wi = (double)sb;
    float u_r[8], u_i[8];
    double pr = 1.0, pi = 0.0;
    for (int q = 0; q < 8; q++) {
        u_r[q] = (float)pr; u_i[q] = (float)pi;
        const double nr = pr * wr - pi * wi;
        pi = pr * wi + pi * wr; pr = nr;
    }
    const double w8r = pr, w8i = pi;
    const double w16r = w8r * w8r - w8i * w8i, w16i = 2.0 * w8r * w8i;
    const double w32r = w16r * w16r - w16i * w16i, w32i = 2.0 * w16r * w16i;
    const double w64r = w32r * w32r - w32i * w32i, w64i = 2.0 * w32r * w32i;
    const double w128r = w64r * w64r - w64i * w64i, w128i = 2.0 * w64r * w64i;
    const float32x4_t ur0 = vld1q_f32(u_r), ur1 = vld1q_f32(u_r + 4);
    const float32x4_t ui0 = vld1q_f32(u_i), ui1 = vld1q_f32(u_i + 4);
    const float16x8_t w8r_h = vdupq_n_f16((float16_t)w8r), w8i_h = vdupq_n_f16((float16_t)w8i);
    int k = 0;
    while (k < n) {
        const float c_r = (float)cr, c_i = (float)ci;
        const float32x4_t r0 = vfmsq_n_f32(vmulq_n_f32(ur0, c_r), ui0, c_i);
        const float32x4_t r1 = vfmsq_n_f32(vmulq_n_f32(ur1, c_r), ui1, c_i);
        const float32x4_t q0 = vfmaq_n_f32(vmulq_n_f32(ur0, c_i), ui0, c_r);
        const float32x4_t q1 = vfmaq_n_f32(vmulq_n_f32(ur1, c_i), ui1, c_r);
        float16x8_t or_h = vcombine_f16(vcvt_f16_f32(r0), vcvt_f16_f32(r1));
        float16x8_t oi_h = vcombine_f16(vcvt_f16_f32(q0), vcvt_f16_f32(q1));
        int blk_end = k + 128;
        if (blk_end > n) blk_end = n;
        if (!conj) {
            for (; k + 8 <= blk_end; k += 8) {
                const float16x8x2_t v = vld2q_f16((const float16_t *)(x + k));
                const float16x8_t p_h = v.val[0], q_h = v.val[1];
                vst1q_f16(yr + k, vfmsq_f16(vmulq_f16(p_h, or_h), q_h, oi_h));
                vst1q_f16(yi + k, vfmaq_f16(vmulq_f16(p_h, oi_h), q_h, or_h));
                const float16x8_t nr = vfmsq_f16(vmulq_f16(or_h, w8r_h), oi_h, w8i_h);
                oi_h = vfmaq_f16(vmulq_f16(or_h, w8i_h), oi_h, w8r_h);
                or_h = nr;
            }
        } else {
            for (; k + 8 <= blk_end; k += 8) {
                const float16x8x2_t v = vld2q_f16((const float16_t *)(x + k));
                const float16x8_t p_h = v.val[0], q_h = v.val[1];
                vst1q_f16(yr + k, vfmaq_f16(vmulq_f16(p_h, or_h), q_h, oi_h));
                vst1q_f16(yi + k, vfmsq_f16(vmulq_f16(p_h, oi_h), q_h, or_h));
                const float16x8_t nr = vfmsq_f16(vmulq_f16(or_h, w8r_h), oi_h, w8i_h);
                oi_h = vfmaq_f16(vmulq_f16(or_h, w8i_h), oi_h, w8r_h);
                or_h = nr;
            }
        }
        if (k < blk_end) {
            float16_t cr_h[8], ci_h[8];
            vst1q_f16(cr_h, or_h); vst1q_f16(ci_h, oi_h);
            for (int q = 0; k < blk_end; k++, q++) {
                const float xp = (float)x[k].re;
                const float xq = conj ? -(float)x[k].im : (float)x[k].im;
                const float rc = (float)cr_h[q], ic = (float)ci_h[q];
                yr[k] = (float16_t)(xp * rc - xq * ic);
                yi[k] = (float16_t)(xp * ic + xq * rc);
            }
            break;
        }
        const double ncr = cr * w128r - ci * w128i;
        ci = cr * w128i + ci * w128r; cr = ncr;
    }
}

/* y (split FP16) = x (split FP16) * exp(i(a + b k)); returns scaled band power (0.0625^2 * sum |y|^2). */
OFDM_FP16 static float turn_to_ramp_f16(const float16_t *restrict xr, const float16_t *restrict xi,
                                       float16_t *restrict yr, float16_t *restrict yi, int n, double a, double b) {
    float sa, ca, sb, cb;
    sincos_fast(wrap_fast((float)a), &sa, &ca);
    sincos_fast(wrap_fast((float)b), &sb, &cb);
    double cr = (double)ca, ci = (double)sa;
    const double wr = (double)cb, wi = (double)sb;
    float u_r[8], u_i[8];
    double pr = 1.0, pi = 0.0;
    for (int q = 0; q < 8; q++) {
        u_r[q] = (float)pr; u_i[q] = (float)pi;
        const double nr = pr * wr - pi * wi;
        pi = pr * wi + pi * wr; pr = nr;
    }
    const double w8r = pr, w8i = pi;
    const double w16r = w8r * w8r - w8i * w8i, w16i = 2.0 * w8r * w8i;
    const double w32r = w16r * w16r - w16i * w16i, w32i = 2.0 * w16r * w16i;
    const double w64r = w32r * w32r - w32i * w32i, w64i = 2.0 * w32r * w32i;
    const double w128r = w64r * w64r - w64i * w64i, w128i = 2.0 * w64r * w64i;
    const float32x4_t ur0 = vld1q_f32(u_r), ur1 = vld1q_f32(u_r + 4);
    const float32x4_t ui0 = vld1q_f32(u_i), ui1 = vld1q_f32(u_i + 4);
    const float16x8_t w8r_h = vdupq_n_f16((float16_t)w8r), w8i_h = vdupq_n_f16((float16_t)w8i);
    const float16x8_t w16r_h = vdupq_n_f16((float16_t)w16r), w16i_h = vdupq_n_f16((float16_t)w16i);
    const float16x8_t s0625 = vdupq_n_f16((float16_t)0.0625f);
    float32x4_t acc = vdupq_n_f32(0.0f);
    float tail_bp = 0.0f;
    int k = 0;
    while (k < n) {
        const float c_r = (float)cr, c_i = (float)ci;
        const float c1_r = (float)(cr * w8r - ci * w8i), c1_i = (float)(cr * w8i + ci * w8r);
        float16x8_t or0 = vcombine_f16(vcvt_f16_f32(vfmsq_n_f32(vmulq_n_f32(ur0, c_r), ui0, c_i)),
                                      vcvt_f16_f32(vfmsq_n_f32(vmulq_n_f32(ur1, c_r), ui1, c_i)));
        float16x8_t oi0 = vcombine_f16(vcvt_f16_f32(vfmaq_n_f32(vmulq_n_f32(ur0, c_i), ui0, c_r)),
                                      vcvt_f16_f32(vfmaq_n_f32(vmulq_n_f32(ur1, c_i), ui1, c_r)));
        float16x8_t or1 = vcombine_f16(vcvt_f16_f32(vfmsq_n_f32(vmulq_n_f32(ur0, c1_r), ui0, c1_i)),
                                      vcvt_f16_f32(vfmsq_n_f32(vmulq_n_f32(ur1, c1_r), ui1, c1_i)));
        float16x8_t oi1 = vcombine_f16(vcvt_f16_f32(vfmaq_n_f32(vmulq_n_f32(ur0, c1_i), ui0, c1_r)),
                                      vcvt_f16_f32(vfmaq_n_f32(vmulq_n_f32(ur1, c1_i), ui1, c1_r)));
        float16x8_t acc0 = vdupq_n_f16((float16_t)0.0f), acc1 = vdupq_n_f16((float16_t)0.0f);
        int blk_end = k + 128;
        if (blk_end > n) blk_end = n;
        for (; k + 16 <= blk_end; k += 16) {
            const float16x8_t hr0 = vld1q_f16(xr + k), hi0 = vld1q_f16(xi + k);
            const float16x8_t hr1 = vld1q_f16(xr + k + 8), hi1 = vld1q_f16(xi + k + 8);
            const float16x8_t yr0 = vfmsq_f16(vmulq_f16(hr0, or0), hi0, oi0);
            const float16x8_t yi0 = vfmaq_f16(vmulq_f16(hr0, oi0), hi0, or0);
            const float16x8_t yr1 = vfmsq_f16(vmulq_f16(hr1, or1), hi1, oi1);
            const float16x8_t yi1 = vfmaq_f16(vmulq_f16(hr1, oi1), hi1, or1);
            vst1q_f16(yr + k, yr0); vst1q_f16(yi + k, yi0);
            vst1q_f16(yr + k + 8, yr1); vst1q_f16(yi + k + 8, yi1);
            const float16x8_t yr0s = vmulq_f16(yr0, s0625), yi0s = vmulq_f16(yi0, s0625);
            const float16x8_t yr1s = vmulq_f16(yr1, s0625), yi1s = vmulq_f16(yi1, s0625);
            acc0 = vaddq_f16(acc0, vfmaq_f16(vmulq_f16(yr0s, yr0s), yi0s, yi0s));
            acc1 = vaddq_f16(acc1, vfmaq_f16(vmulq_f16(yr1s, yr1s), yi1s, yi1s));
            const float16x8_t nr0 = vfmsq_f16(vmulq_f16(or0, w16r_h), oi0, w16i_h);
            oi0 = vfmaq_f16(vmulq_f16(or0, w16i_h), oi0, w16r_h);
            or0 = nr0;
            const float16x8_t nr1 = vfmsq_f16(vmulq_f16(or1, w16r_h), oi1, w16i_h);
            oi1 = vfmaq_f16(vmulq_f16(or1, w16i_h), oi1, w16r_h);
            or1 = nr1;
        }
        for (; k + 8 <= blk_end; k += 8) {
            const float16x8_t hr = vld1q_f16(xr + k), hi = vld1q_f16(xi + k);
            const float16x8_t yr_v = vfmsq_f16(vmulq_f16(hr, or0), hi, oi0);
            const float16x8_t yi_v = vfmaq_f16(vmulq_f16(hr, oi0), hi, or0);
            vst1q_f16(yr + k, yr_v);
            vst1q_f16(yi + k, yi_v);
            const float16x8_t yr_s = vmulq_f16(yr_v, s0625), yi_s = vmulq_f16(yi_v, s0625);
            acc0 = vaddq_f16(acc0, vfmaq_f16(vmulq_f16(yr_s, yr_s), yi_s, yi_s));
            const float16x8_t nr = vfmsq_f16(vmulq_f16(or0, w8r_h), oi0, w8i_h);
            oi0 = vfmaq_f16(vmulq_f16(or0, w8i_h), oi0, w8r_h);
            or0 = nr;
        }
        acc0 = vaddq_f16(acc0, acc1);
        acc = vaddq_f32(acc, vaddq_f32(vcvt_f32_f16(vget_low_f16(acc0)), vcvt_f32_f16(vget_high_f16(acc0))));
        if (k < blk_end) {
            float16_t cr_h[8], ci_h[8];
            vst1q_f16(cr_h, or0); vst1q_f16(ci_h, oi0);
            for (int q = 0; k < blk_end; k++, q++) {
                const float pr_f = (float)xr[k], pi_f = (float)xi[k];
                const float rc = (float)cr_h[q], ic = (float)ci_h[q];
                const float16_t yo_r = (float16_t)(pr_f * rc - pi_f * ic);
                const float16_t yo_i = (float16_t)(pr_f * ic + pi_f * rc);
                yr[k] = yo_r;
                yi[k] = yo_i;
                const float rs = (float)yo_r * 0.0625f, is = (float)yo_i * 0.0625f;
                tail_bp += rs * rs + is * is;
            }
            break;
        }
        const double ncr = cr * w128r - ci * w128i;
        ci = cr * w128i + ci * w128r; cr = ncr;
    }
    return vaddvq_f32(acc) + tail_bp;
}

static inline float32x4_t fe_neon_div1(float32x4_t a, float32x4_t b) {
    float32x4_t r = vrecpeq_f32(b);
    r = vmulq_f32(r, vrecpsq_f32(b, r));
    return vmulq_f32(a, r);
}

static inline float32x4_t fe_neon_sqrt1(float32x4_t x) {
    const uint32x4_t nz = vcgtq_f32(x, vdupq_n_f32(0.0f));
    float32x4_t r = vrsqrteq_f32(x);
    r = vmulq_f32(r, vrsqrtsq_f32(vmulq_f32(x, r), r));
    return vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(vmulq_f32(x, r)), nz));
}

static inline float32x4_t wrap_fast_v4(float32x4_t a) {
    const float32x4_t q = vrndaq_f32(vmulq_n_f32(a, (float)(1.0 / (2.0 * M_PI))));
    return vfmsq_n_f32(a, q, (float)(2.0 * M_PI));
}

static inline void sincos_fast_v4(float32x4_t a, float32x4_t *sn, float32x4_t *cs) {
    const float32x4_t h = vmulq_n_f32(a, 0.5f), u = vmulq_f32(h, h);
    float32x4_t s = vfmaq_n_f32(vdupq_n_f32(-0.000198090464f), u, 2.60516628e-06f);
    s = vfmaq_f32(vdupq_n_f32(0.00833305062f), u, s);
    s = vfmaq_f32(vdupq_n_f32(-0.16666658f), u, s);
    s = vmulq_f32(h, vfmaq_f32(vdupq_n_f32(0.999999996f), u, s));
    float32x4_t c = vfmaq_n_f32(vdupq_n_f32(-0.00138536669f), u, 2.31531742e-05f);
    c = vfmaq_f32(vdupq_n_f32(0.0416635789f), u, c);
    c = vfmaq_f32(vdupq_n_f32(-0.499999051f), u, c);
    c = vfmaq_f32(vdupq_n_f32(0.999999953f), u, c);
    *sn = vmulq_n_f32(vmulq_f32(s, c), 2.0f);
    *cs = vfmsq_n_f32(vdupq_n_f32(1.0f), vmulq_f32(s, s), 2.0f);
}
#endif

/* ---- SymbolKinds ---- */
#define SK_WIN       128
#define SK_EVERY     16
#define SK_CLEAN     0.258f
#define SK_MIN       0.1f
#define SK_MAX       0.3f
#define SK_NOISE     0.42f
#define SK_LOUD      1.08f
#define SK_QUIET     0.14f
#define SK_AXES_QAM  (-0.15f)
#define SK_AXES_KIND 0.2f
#define SK_AXES_ON   0.45f
#define SK_AXES_EDGE 0.25f
#define SK_NEAR      0.06f
#define SK_LOUD_AXES 1.07f
#define SK_LOUDER    1.12f
#define SK_FAR       0.12f
#define SK_NONE      (~0ULL)

/* what the equalizer measures of every symbol; the share by its own power, which sk_picture_cells alone weighs, is
 * worked out only when it asks (fe_own_share) */
typedef struct { float inner, axes; } shares_t;
typedef struct { uint64_t sym; float power; } came_t;
typedef enum { PLACE_BEFORE = 0, PLACE_INSIDE = 1, PLACE_END = 2 } place_t;

typedef struct {
    float   share[SK_WIN];
    float   mid;
    int     since;
    came_t *came;
    size_t  came_n;
} sym_kinds_t;

static void sk_reset(sym_kinds_t *sk) {
    for (int i = 0; i < SK_WIN; i++) sk->share[i] = SK_CLEAN;
    sk->mid = SK_CLEAN;
    sk->since = 0;
    for (size_t i = 0; i < sk->came_n; i++) { sk->came[i].sym = SK_NONE; sk->came[i].power = 0.0f; }
}

static void sk_came(sym_kinds_t *sk, uint64_t sym, float power) {
    sk->came[sym % sk->came_n].sym = sym;
    sk->came[sym % sk->came_n].power = power;
}

static float sk_power(const sym_kinds_t *sk, uint64_t sym) {
    const came_t *c = &sk->came[sym % sk->came_n];
    return c->sym == sym ? c->power : -1.0f;
}

static float sk_line(const sym_kinds_t *sk) {
    float v = 1.5f * sk->mid - SK_CLEAN;
    if (v < SK_MIN) return SK_MIN;
    if (v > SK_MAX) return SK_MAX;
    return v;
}

static float select_kth(float *a, int n, int k) {
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        const float piv = a[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < piv) i++;
            while (a[j] > piv) j--;
            if (i <= j) {
                const float t = a[i]; a[i] = a[j]; a[j] = t;
                i++; j--;
            }
        }
        if (j < k) lo = i;
        if (k < i) hi = j;
    }
    return a[k];
}

static int sk_picture(sym_kinds_t *sk, uint64_t s, shares_t c) {
    sk->share[s % SK_WIN] = c.inner;
    if (sk->since < SK_WIN) sk->since++;
    if (s % SK_EVERY == 0) {
        float w[SK_WIN];
        memcpy(w, sk->share, sizeof w);
        sk->mid = select_kth(w, SK_WIN, SK_WIN / 2);
    }
    return c.axes < SK_AXES_QAM || (c.axes <= SK_AXES_KIND && c.inner >= sk_line(sk));
}

static float sk_loudness(const sym_kinds_t *sk, uint64_t s) {
    if (s < 2) return -1.0f;
    float a[4] = { sk_power(sk, s - 2), sk_power(sk, s - 1), sk_power(sk, s + 1), sk_power(sk, s + 2) };
#define SWP_F(x, y) do { if ((x) > (y)) { float t_ = (x); (x) = (y); (y) = t_; } } while (0)
    SWP_F(a[0], a[1]); SWP_F(a[2], a[3]);
    SWP_F(a[0], a[2]); SWP_F(a[1], a[3]);
#undef SWP_F
    float me = sk_power(sk, s), mid = 0.5f * (a[1] + a[2]);
    return (me < 0.0f || a[0] < 0.0f || !(mid > 0.0f)) ? -1.0f : (me / mid);
}

/* own(arg): the share by the symbol's own power. Only the two rules that weigh how far over the line the share is ask
 * for it (points on the axes of a symbol that is not loud: NEAR; a LOUDER symbol: FAR), so it is worked out for those
 * symbols alone (fpvDROID #89) */
static int sk_picture_cells(const sym_kinds_t *sk, uint64_t s, shares_t c, place_t at,
                            float (*own)(const void *), const void *arg) {
    if (c.axes < SK_AXES_QAM) return 1;
    if (at == PLACE_BEFORE && c.axes > SK_AXES_EDGE) return 0;
    float loud = sk_loudness(sk, s);
    const int on_axes = c.axes > SK_AXES_ON;
    if (on_axes && loud >= SK_LOUD_AXES) return 0;
    if (on_axes || loud >= SK_LOUDER) {
        const float o = own(arg), mn = c.inner < o ? c.inner : o;
        if (mn - sk_line(sk) < (on_axes ? SK_NEAR : SK_FAR)) return 0;
    }
    if (c.inner >= sk_line(sk)) return 1;
    if (at == PLACE_INSIDE && c.inner >= SK_MIN && loud >= 0.0f && loud < SK_LOUD) return 1;
    return 0;
}

static inline int sk_quiet(const sym_kinds_t *sk) { return sk->since == SK_WIN && sk_line(sk) < SK_QUIET; }
static inline int sk_neither(shares_t c) { return c.axes >= SK_AXES_QAM && c.axes <= SK_AXES_ON; }

/* ---- Mode tracking (ModeReader, ModeVote, VtxMode, PictureStart) ---- */
#define MR_SHORT_FROM 19
#define MR_SHORT_TO   26
#define MR_LONG_FROM  43
#define MR_LONG_TO    50
#define MODE_FIRST    3
#define MODE_CHANGE   60

typedef struct { int header_like, picture; } mode_reader_t;

static const ofdm_mode_t *mr_symbol(mode_reader_t *mr, int s, int picture) {
    if (s >= MR_SHORT_FROM && s <= MR_SHORT_TO && !picture) mr->header_like++;
    if (s == MR_SHORT_TO && mr->header_like < 5) return &OFDM_MODE_720P60;
    if (s >= MR_LONG_FROM && s <= MR_LONG_TO && picture) mr->picture++;
    if (s == MR_LONG_TO && mr->header_like >= 5) return mr->picture >= 4 ? &OFDM_MODE_1080P30 : &OFDM_MODE_540P90CROP;
    return NULL;
}

static int mr_tells(const ofdm_mode_t *m) {
    return m == &OFDM_MODE_720P60 || m == &OFDM_MODE_1080P30 || m == &OFDM_MODE_540P90CROP;
}

typedef struct {
    const ofdm_mode_t *mode;
    int               settled;
    int               agree;
    int               other[OFDM_NUM_MODES];
} mode_vote_t;

static int mv_told(mode_vote_t *mv, const ofdm_mode_t *m) {
    if (m == mv->mode) {
        for (int i = 0; i < OFDM_NUM_MODES; i++) if (mv->other[i] > 0) mv->other[i]--;
        if (!mv->settled && ++mv->agree >= MODE_FIRST) mv->settled = 1;
        return 0;
    }
    mv->agree = 0;
    int idx = 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++) if (OFDM_MODES[i] == m) { idx = i; break; }
    if (++mv->other[idx] < (mv->settled ? MODE_CHANGE : MODE_FIRST)) return 0;
    mv->mode = m;
    mv->settled = 1;
    memset(mv->other, 0, sizeof mv->other);
    return 1;
}

typedef struct {
    mode_vote_t       vote;
    const ofdm_mode_t *told;
    mode_reader_t     reader;
    const ofdm_mode_t *said;
    int               agreed;
} vtx_mode_t;

static const ofdm_mode_t *vm_mode(const vtx_mode_t *vm) { return vm->told ? vm->told : vm->vote.mode; }

static int vm_told(vtx_mode_t *vm, const ofdm_mode_t *m) {
    int other = (m != vm_mode(vm));
    vm->told = m;
    if (other) vm->said = NULL;
    return other;
}

static int vm_frame_begins(vtx_mode_t *vm, int header_seen, uint64_t gap) {
    const ofdm_mode_t *said = vm->said;
    vm->said = NULL;
    memset(&vm->reader, 0, sizeof vm->reader);
    if (!header_seen || !said || vm->told) return 0;
    uint64_t frame = (uint64_t)said->frame;
    return (gap == frame || gap == frame + 1) && mv_told(&vm->vote, said);
}

/* sure: the frame's header was told by its sequences. Then a mode the transmitter itself has named is not doubted: some
 * of 1080p30's symbols 20 to 34 are neither of the header's kind nor picture, which reads as 720p60 here, and every
 * frame was given up for it. */
static int vm_symbol(vtx_mode_t *vm, int s, int picture, int sure) {
    const ofdm_mode_t *said = mr_symbol(&vm->reader, s, picture);
    if (!said) return 1;
    vm->said = said;
    vm->agreed = (said == vm_mode(vm)) || (vm->told && (sure || !mr_tells(vm->told)));
    return vm->agreed;
}

typedef struct {
    uint16_t began[64];
    int      learn, header;
    int      first, from, run;
    unsigned n;
} pic_start_t;

static void ps_mode(pic_start_t *ps, const ofdm_mode_t *m) {
    memset(ps->began, 0, sizeof ps->began);
    ps->first = ps->from = m->picture_from;
    ps->learn = !m->measured;
    ps->n = 0;
}

static void ps_symbol(pic_start_t *ps, int s, int picture, int quiet) {
    if (ps->run >= 3) return;
    ps->run = picture ? ps->run + 1 : 0;
    if (ps->run == 3 && ps->header && quiet && ps->learn) {
        int at = s - 2 - ps->first;
        if (at < 0) at = 0;
        if (at > 63) at = 63;
        ps->began[at]++;
        if (++ps->n == 4096u) {
            ps->n = 0;
            for (int i = 0; i < 64; i++) { ps->began[i] /= 2; ps->n += ps->began[i]; }
        }
        if (ps->n < 256u) return;
        unsigned least = ps->n / 256u;
        if (least < 2u) least = 2u;
        int i = 0;
        while (i < 63 && ps->began[i] < least) i++;
        if (ps->n == 256u || ps->first + i < ps->from || ps->began[ps->from - ps->first] < least / 2u)
            ps->from = ps->first + i;
    }
}

static const ofdm_status_mode_t *find_status_mode(uint8_t code) {
    for (size_t i = 0; i < sizeof(OFDM_STATUS_MODES) / sizeof(OFDM_STATUS_MODES[0]); i++)
        if (OFDM_STATUS_MODES[i].code == code) return &OFDM_STATUS_MODES[i];
    return NULL;
}

static int is_undecoded_mode(const ofdm_osd_t *o) {
    if (!o->have_status) return 0;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return 0;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0) return 0;
    return 1;
}

static const ofdm_mode_t *told_mode_from_osd(const ofdm_osd_t *o, ofdm_band_t band) {
    if (!o->have_status || o->status_repeats < 2) return NULL;
    const ofdm_status_mode_t *sm = find_status_mode(o->status[0]);
    if (!sm) return NULL;
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (strcmp(OFDM_MODES[i]->name, sm->name) == 0 && OFDM_MODES[i]->band == band)
            return OFDM_MODES[i];
    return NULL;
}

/* ---- Frame timing math ---- */
typedef struct { int64_t n, longs; } frames_in_t;

static frames_in_t frames_in(const ofdm_mode_t *m, uint64_t gap) {
    uint64_t cyc = (uint64_t)ofdm_mode_cycle(m);
    int64_t n = (int64_t)((gap * (uint64_t)m->long_every + cyc / 2u) / cyc);
    frames_in_t r = { n, (int64_t)gap - n * m->frame };
    return r;
}

static int whole_frames_mode(const ofdm_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    return f.n >= 1 && f.longs >= 0 && f.longs <= f.n / m->long_every + 1;
}

static int whole_frames_band(uint64_t gap, ofdm_band_t band) {
    for (int i = 0; i < OFDM_NUM_MODES; i++)
        if (OFDM_MODES[i]->band == band && whole_frames_mode(OFDM_MODES[i], gap)) return 1;
    return 0;
}

static int late_header(const ofdm_mode_t *m, uint64_t gap) {
    frames_in_t f = frames_in(m, gap);
    int64_t late = f.longs - (f.n / m->long_every + 1);
    return f.n >= 1 && late > 0 && late <= m->picture_from - 16;
}

/* ---- EqIn & FrontEnd struct ---- */
typedef struct {
#if defined(__aarch64__)
    float16_t br[OFDM_N], bi[OFDM_N];     /* raw FFT output from fe_track, rotated in-place to [0..OFDM_EQ_NB-1] */
#else
    float     tr[OFDM_N], ti[OFDM_N];
    ofdm_cf_t  band[OFDM_EQ_NB];
#endif
    double    A, B;
    float     dc, bp, hole_pw;
    uint64_t  sym;
    uint32_t  epoch;    /* the tracker's resets so far: a slot from before the last one is not this symbol's past */
    uint8_t   good;
    uint64_t  came_us;                        /* ofdm_frontend_came */
} eq_in_t;

#if defined(__aarch64__)
OFDM_FP16 static inline ofdm_cf_t in_band_at(const eq_in_t *in, int idx) {
    ofdm_cf_t v = { (float)in->br[idx], (float)in->bi[idx] };
    return v;
}
#else
static inline ofdm_cf_t in_band_at(const eq_in_t *in, int idx) { return in->band[idx]; }
#endif

/* cp_start's sums (fe_prefix_sums) */
#define PS_NONE (~(uint64_t)0)
typedef struct {
    float    re[OFDM_T], im[OFDM_T];
    double   power;
    int      syms;
    uint64_t at;       /* PS_NONE: no samples */
} prefix_sums_t;

/* Tracker -> equalizer, in order: a symbol (its slot in `own`) or a reset of the equalizer's state */
enum { EQ_SYM = 0, EQ_RESET = 1 };
typedef struct {
    uint8_t  kind, is_lock, is_moved;
    uint32_t move_n;
    uint64_t slot;
} eq_msg_t;
#define EQ_Q 32u
/* A thread that sleeps is woken after so many symbols, or when a radio block's have all been handed over. The first symbol of
 * a block is the one that has waited longest, and it is what the panel's sync has to wait for: with 16, it lay there while
 * the 15 after it were tracked, and again while they were turned (about 0.2 ms). Fewer still: more wakes than work. */
#define EQ_WAKE 4u

#if defined(__aarch64__)
#define OFDM_DOUBT_T float16_t
#else
#define OFDM_DOUBT_T float
#endif

typedef struct {
    float scale[2];
    float err;
    shares_t shares;
    float seq[2];     /* squared correlation with SEQ_FILL, SEQ_SYNC */
    float t_own;      /* the inner points' bound by the symbol's own power (fe_own_share) */
} equalized_t;

struct ofdm_frontend {
    ofdm_band_t band;
    double     fs, sp, offset_hz;
    int        avg, look;

    ofdm_resampler_t rs;
    ofdm_cf_t  *rs_out;
    size_t     rs_out_cap;
#if defined(__aarch64__)
    ofdm_cf16_t *ring;
    ofdm_cf16_t *ring2;                     /* ofdm_frontend_push_pair: the antennas' second sum; else NULL */
    ofdm_pair_t *pair;
    ofdm_cf16_t  fft_buf[OFDM_N];
#else
    ofdm_cf_t   *ring;
    ofdm_cf_t    fft_buf[OFDM_N];
#endif
    uint64_t   ny, acq_from;

    int        locked, conj, acq_d;
    int        coast;                       /* this lock has brought pictures: COAST_SYMS */
    int        gone, good_run;              /* symbols since the signal was there for certain; agreeing ones in a row */
    uint64_t   lock_frames;
    float      acq_cp, acq_hole, acq_pil;
    double     sym_t, drift, cfo, nco_phase, nco_at, last_c, last_w;
    int        have_ref, bad;
    float      pref_r[24], pref_i[24];
    uint64_t   sym_in;

    eq_in_t   *own;
    ofdm_cf_t  *sq;
    uint8_t   *win_ph;
    float      ph_votes[4];
    float      h2_sum_r[112], h2_sum_i[112];
    int        h2_cnt[112];
    float      pil_sum_r[24], pil_sum_i[24];   /* the continual pilots, their signs off, over h2's window */
    float     *pil_win;                         /* avg * 48: what they are the sums of */
    float      pil_sg[24];                      /* their signs */
    float      pil_w[24];                       /* sign x channel power: how each counts for a symbol's sign */
    float      noise;

    ofdm_cf_t   eq[OFDM_N];
    float      fr[OFDM_N], fi[OFDM_N], tr[OFDM_N], ti[OFDM_N];
#if defined(__aarch64__)
    float16_t  fr_h[OFDM_N], fi_h[OFDM_N], tr_h[OFDM_N], ti_h[OFDM_N];
#endif
    float      cr[OFDM_N], ci[OFDM_N];
    float      rot_cr[OFDM_N], rot_ci[OFDM_N];
    double     pow_bins[OFDM_N];
    double     pow_avg;

    uint8_t    eq_qcode[OFDM_N];

    uint64_t   last_frame_sym, seen_frames;

    sym_kinds_t kinds;
    int         seq_on;                          /* FE_SEQ */
    int         seq_left, seq_run, seq_not;               /* SEQ_KEEP; SEQ_FILLs in a row up to this symbol */
    uint64_t    sync_at;                         /* 1 + the last symbol that was SEQ_SYNC; 0: none since the reset */
    int         special_run;
    int         gain_ok, in_frame, have_start, rhythm, have_odd, frame_sched;
    uint64_t    frame_start, odd_start;
    vtx_mode_t  vtx_mode;
    pic_start_t picture;
    unsigned    cycle;
    int         fly, frame_syms, frame_bad, frame_noise, frame_skips;
    /* what the log tells of the pictures (ofdm_frontend_diag): why frames were given up, how many symbols of a delivered
     * picture took no cells (a misjudged one shifts every cell after it), and the channel's size around DC */
    struct { uint32_t d_bad, d_struct, d_overlap, d_told, d_lock, ok, ok_noisy; uint32_t skips[16]; float dc_at;
             float prof_sum[17]; uint32_t prof_n; } dg;
    int         away;                        /* symbols in a row up to this one whose pilots did not agree */
    uint64_t    told_packets;

    float       g_amp[113], g_ur[112], g_ui[112], g_a2[896];
    float       turn_sure;                  /* ofdm_channel_gain's */
    int32_t     late_q8;                    /* its delay in 1/256 samples, for the tracker */
    float       eq_scale_w[OFDM_EQ_NB], eq_data_w[OFDM_EQ_NB], eq_n_scale, eq_n_all;
#if defined(__aarch64__)
    float16_t   eq_r[OFDM_N], eq_i[OFDM_N];
    uint16_t    eq_scale_m[OFDM_EQ_NB], eq_data_m[OFDM_EQ_NB];
#endif
    OFDM_GAIN_T  g_re[896], g_im[896];
    ofdm_carriers_t chan[4];                /* the channel at four places: g_re, g_im are from between two of them */
    uint8_t         chan_lo, chan_hi;       /* before the next GAIN_EVERY symbols and after them */
    uint8_t         chan_old, chan_new;     /* with a leap between: before it, from the symbols up to it, and after it */
    uint32_t        chan_piece;             /* what chan_hi is from (ofdm_known_piece) */
    int64_t         chan_s, chan_leap;      /* the first of those symbols; the first after the leap, or before chan_s: none */
    ofdm_known_t known;                     /* the channel from the scattered pilots' known signs */
    float        size_avg;                  /* what brings a clean signal's cells to their size, measured */
    int          strange;                   /* how often those signs did not fit, below 0: fitted. STRANGE_MAX, and they are not used */
    OFDM_DOUBT_T eq_worse[OFDM_EQ_NB + 7];   /* each carrier's noise against its symbol's, from the channel (fe_doubts) */
    int         doubt;                       /* ofdm_frontend_set_doubt */
    float       doubt_ev;                    /* the noise the doubts go by */
    uint8_t    *cells;
    size_t      n_cells;
    int         rows_emitted;
    ofdm_datalink_t dl;

    uint64_t   frames, dropped, held;
    uint64_t   track_us, rot_us, eq_us, wait_us;
    uint64_t   fit_us;                  /* of eq_us: the channel fits (only the equalizer thread writes it) */
    double     evm_acc;
    link_evm_t evm_seen;
    float      signal;
    const ofdm_mode_t *shown_mode;

    int        unread;
    uint32_t   prefix_asks, asks_seen, moves, lock_moves, eq_move, moves_read;
    int        read_run;
    uint64_t   unread_from;
    prefix_sums_t kept;   /* fe_acq_prefix: the last try's second half, when it found no prefix */

    /* The equalizer (fe_equalize_in on) can run on a thread of its own: on the goggles' A55 tracker and equalizer
     * together needed two cores (2026-12-12). The tracker reads only prefix_asks, moves_read and frames of its
     * state, a few symbols late; `own` holds the symbols it still reads besides those in the queue. */
    size_t                n_own;
    uint64_t              prod;
    uint32_t              epoch;
    uint64_t              eq_sym_in;
    float                 eq_h2r[OFDM_EQ_NC], eq_h2i[OFDM_EQ_NC], eq_cnt[OFDM_EQ_NC];
    eq_msg_t              rot_q[EQ_Q];
    _Alignas(64) uint64_t rot_head;
    uint64_t              rot_tail_cache;
    _Alignas(64) uint64_t rot_tail;
    uint64_t              rot_head_cache;
    _Alignas(64) int      rot_waits;
    _Alignas(64) int      tr_waits;
    int                   rot_stop;
    pthread_t             rot_th;
    pthread_mutex_t       rot_mu;
    pthread_cond_t        rot_cv;

    eq_msg_t              q[EQ_Q];
    _Alignas(64) uint64_t q_head;
    uint64_t              q_tail_cache;
    _Alignas(64) uint64_t q_tail;
    uint64_t              q_head_cache;
    _Alignas(64) int      eq_waits;
    _Alignas(64) int      eq_prod_waits;
    int                   threaded, eq_stop;
    pthread_t             eq_th;
    pthread_mutex_t       q_mu;
    pthread_cond_t        q_cv;
    ofdm_frame_cb_t        on_frame;
    void                 *on_ctx;
    ofdm_row_cb_t          on_row;
    uint64_t               came_us;         /* the tracker's: of the samples that are pushed */
    uint64_t               row_us;          /* the equalizer's: of the symbol that it is at */
    void                 *row_ctx;
};

static inline uint64_t fe_mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull;
}

static inline double fe_carrier_hz(const ofdm_frontend_t *fe) {
    return fe->offset_hz + fe->cfo + fe->sp;
}

static void fe_fresh_symbols(ofdm_frontend_t *fe) {
    fe->have_ref = 0;
    fe->bad = 0;
    fe->sym_in = fe->last_frame_sym = 0;
    fe->seen_frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
}

static void fe_eq_reset(ofdm_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    if (!is_lock && fe->in_frame) { fe->dropped++; fe->dg.d_lock++; }
    fe->in_frame = 0;
    fe->rows_emitted = 0;
    fe->away = 0;
    fe->special_run = 0;
    fe->seq_run = 0;
    fe->sync_at = 0;
    fe->unread = 0;
    fe->have_start = fe->have_odd = fe->rhythm = 0;
    fe->cycle = (1u << vm_mode(&fe->vtx_mode)->long_every) - 1u;
    fe->fly = 0;
    sk_reset(&fe->kinds);
    fe->vtx_mode.vote.agree = 0;
    fe->vtx_mode.said = NULL;
    fe->vtx_mode.agreed = 0;
    fe->gain_ok = 0;
    fe->turn_sure = 0.0f;
    ofdm_known_reset(&fe->known);
    fe->chan_lo = 0; fe->chan_hi = 1; fe->chan_old = 2; fe->chan_new = 3;
    fe->chan_piece = 0;
    if (is_lock) { fe->strange = 0; fe->size_avg = COMB_SIZE; }
    __atomic_store_n(&fe->late_q8, 0, __ATOMIC_RELAXED);
    fe->eq_sym_in = 0;
    memset(fe->ph_votes, 0, sizeof fe->ph_votes);
    memset(fe->h2_sum_r, 0, sizeof fe->h2_sum_r);
    memset(fe->h2_sum_i, 0, sizeof fe->h2_sum_i);
    memset(fe->h2_cnt, 0, sizeof fe->h2_cnt);
    memset(fe->pil_sum_r, 0, sizeof fe->pil_sum_r);
    memset(fe->pil_sum_i, 0, sizeof fe->pil_sum_i);
    if (is_lock) { fe->signal = 0.0f; fe->noise = -1.0f; }
    ofdm_datalink_reset(&fe->dl);
    fe->unread_from = is_moved ? 0u : (uint64_t)(ACQ_SYMS / 2);
    fe->eq_move = move_n;
    fe->read_run = 0;
}

static void fe_rotate_in(ofdm_frontend_t *fe, uint64_t slot);
static void fe_equalize_in(ofdm_frontend_t *fe, uint64_t slot);

static void eq_run(ofdm_frontend_t *fe, const eq_msg_t *m) {
    if (m->kind == EQ_RESET) fe_eq_reset(fe, m->is_lock, m->is_moved, m->move_n);
    else fe_equalize_in(fe, m->slot);
}

static inline void eq_wait_space(ofdm_frontend_t *fe) {
    if (!fe->threaded) return;
    if (fe->rot_head - fe->rot_tail_cache >= EQ_Q) {
        fe->rot_tail_cache = __atomic_load_n(&fe->rot_tail, __ATOMIC_ACQUIRE);
        if (fe->rot_head - fe->rot_tail_cache >= EQ_Q) {
            pthread_mutex_lock(&fe->rot_mu);
            __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
            const uint64_t w0 = fe_mono_us();
            while (fe->rot_head - __atomic_load_n(&fe->rot_tail, __ATOMIC_SEQ_CST) >= EQ_Q) {
                if (__atomic_load_n(&fe->rot_waits, __ATOMIC_RELAXED)) pthread_cond_broadcast(&fe->rot_cv);
                pthread_cond_wait(&fe->rot_cv, &fe->rot_mu);
            }
            fe->rot_tail_cache = __atomic_load_n(&fe->rot_tail, __ATOMIC_RELAXED);
            fe->wait_us += fe_mono_us() - w0;
            __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELEASE);
            pthread_mutex_unlock(&fe->rot_mu);
        }
    }
}

static inline void eq_flush_wake(ofdm_frontend_t *fe) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);        /* as in eq_send: else a thread about to sleep can be missed until the next block */
    if (fe->threaded && __atomic_load_n(&fe->rot_waits, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&fe->rot_mu);
        pthread_cond_broadcast(&fe->rot_cv);
        pthread_mutex_unlock(&fe->rot_mu);
    }
}

static void rot_send_to_eq(ofdm_frontend_t *fe, eq_msg_t m) {
    if (fe->q_head - fe->q_tail_cache >= EQ_Q) {
        fe->q_tail_cache = __atomic_load_n(&fe->q_tail, __ATOMIC_ACQUIRE);
        if (fe->q_head - fe->q_tail_cache >= EQ_Q) {
            pthread_mutex_lock(&fe->q_mu);
            __atomic_store_n(&fe->eq_prod_waits, 1, __ATOMIC_SEQ_CST);
            while (fe->q_head - __atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) >= EQ_Q) {
                if (__atomic_load_n(&fe->eq_waits, __ATOMIC_RELAXED)) pthread_cond_broadcast(&fe->q_cv);
                pthread_cond_wait(&fe->q_cv, &fe->q_mu);
            }
            fe->q_tail_cache = __atomic_load_n(&fe->q_tail, __ATOMIC_RELAXED);
            __atomic_store_n(&fe->eq_prod_waits, 0, __ATOMIC_RELEASE);
            pthread_mutex_unlock(&fe->q_mu);
        }
    }
    fe->q[fe->q_head % EQ_Q] = m;
    const uint64_t nh = fe->q_head + 1;
    __atomic_store_n(&fe->q_head, nh, __ATOMIC_RELEASE);
    if (m.kind == EQ_RESET || nh % EQ_WAKE == 0u) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (__atomic_load_n(&fe->eq_waits, __ATOMIC_ACQUIRE)) {
            pthread_mutex_lock(&fe->q_mu);
            pthread_cond_broadcast(&fe->q_cv);
            pthread_mutex_unlock(&fe->q_mu);
        }
    }
}

/* on the tracker's side: hand a message over, or run it here when there is no rotator/equalizer thread */
static void eq_send(ofdm_frontend_t *fe, eq_msg_t m) {
    if (!fe->threaded) {
        if (m.kind == EQ_SYM) fe_rotate_in(fe, m.slot);
        eq_run(fe, &m);
        return;
    }
    eq_wait_space(fe);
    fe->rot_q[fe->rot_head % EQ_Q] = m;
    const uint64_t nh = fe->rot_head + 1;
    __atomic_store_n(&fe->rot_head, nh, __ATOMIC_RELEASE);
    if (m.kind == EQ_RESET || nh % EQ_WAKE == 0u) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (__atomic_load_n(&fe->rot_waits, __ATOMIC_ACQUIRE)) {
            pthread_mutex_lock(&fe->rot_mu);
            pthread_cond_broadcast(&fe->rot_cv);
            pthread_mutex_unlock(&fe->rot_mu);
        }
    }
}

static void eq_reset(ofdm_frontend_t *fe, int is_lock, int is_moved, uint32_t move_n) {
    fe->epoch++;
    eq_msg_t m = { EQ_RESET, (uint8_t)is_lock, (uint8_t)is_moved, move_n, 0 };
    eq_send(fe, m);
}

static void fe_pin_core(int core) {
#if defined(__linux__)
    if (sysconf(_SC_NPROCESSORS_ONLN) >= 4) {
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(core, &cs);
        sched_setaffinity(0, sizeof cs, &cs);
    }
#else
    (void)core;
#endif
}

static void *rot_thread(void *arg) {
    ofdm_frontend_t *fe = (ofdm_frontend_t *)arg;
    pthread_setname_np(pthread_self(), "oo_rot");
    fe_pin_core(3);
    int need_wake_eq = 0;
    for (;;) {
        uint64_t t = fe->rot_tail;
        if (t == fe->rot_head_cache) {
            fe->rot_head_cache = __atomic_load_n(&fe->rot_head, __ATOMIC_ACQUIRE);
            if (t == fe->rot_head_cache) {
                if (need_wake_eq) {
                    need_wake_eq = 0;
                    __atomic_thread_fence(__ATOMIC_SEQ_CST);
                    if (__atomic_load_n(&fe->eq_waits, __ATOMIC_ACQUIRE)) {
                        pthread_mutex_lock(&fe->q_mu);
                        pthread_cond_broadcast(&fe->q_cv);
                        pthread_mutex_unlock(&fe->q_mu);
                    }
                }
                for (int sp = 0; sp < 64; sp++) {
#if defined(__aarch64__)
                    __asm__ volatile("yield" ::: "memory");
#endif
                    fe->rot_head_cache = __atomic_load_n(&fe->rot_head, __ATOMIC_ACQUIRE);
                    if (t != fe->rot_head_cache || __atomic_load_n(&fe->rot_stop, __ATOMIC_RELAXED)) break;
                }
                if (t == fe->rot_head_cache) {
                    pthread_mutex_lock(&fe->rot_mu);
                    __atomic_store_n(&fe->rot_waits, 1, __ATOMIC_SEQ_CST);
                    while (t == (fe->rot_head_cache = __atomic_load_n(&fe->rot_head, __ATOMIC_SEQ_CST)) && !fe->rot_stop)
                        pthread_cond_wait(&fe->rot_cv, &fe->rot_mu);
                    __atomic_store_n(&fe->rot_waits, 0, __ATOMIC_RELEASE);
                    const int stop = fe->rot_stop && t == fe->rot_head_cache;
                    pthread_mutex_unlock(&fe->rot_mu);
                    if (stop) break;
                }
                continue;
            }
        }
        const uint64_t lim = fe->rot_head_cache;
        uint64_t r_us = 0;
        while (t < lim) {
            const eq_msg_t m = fe->rot_q[t % EQ_Q];
            if (m.kind == EQ_SYM) {
                const uint64_t rt0 = fe_mono_us();
                fe_rotate_in(fe, m.slot);
                r_us += fe_mono_us() - rt0;
            }
            rot_send_to_eq(fe, m);
            need_wake_eq = 1;
            t++;
            __atomic_store_n(&fe->rot_tail, t, __ATOMIC_RELEASE);
            if ((t & 15u) == 0u || t == lim) {
                __atomic_thread_fence(__ATOMIC_SEQ_CST);
                if (__atomic_load_n(&fe->tr_waits, __ATOMIC_ACQUIRE)) {
                    pthread_mutex_lock(&fe->rot_mu);
                    pthread_cond_broadcast(&fe->rot_cv);
                    pthread_mutex_unlock(&fe->rot_mu);
                }
            }
        }
        if (r_us) __atomic_fetch_add(&fe->rot_us, r_us, __ATOMIC_RELAXED);
    }
    if (__atomic_load_n(&fe->eq_waits, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&fe->q_mu);
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
    }
    return NULL;
}

static void *eq_thread(void *arg) {
    ofdm_frontend_t *fe = (ofdm_frontend_t *)arg;
    pthread_setname_np(pthread_self(), "oo_eq");
    fe_pin_core(2);
#if defined(__linux__)
    {
        int pol = 0;
        struct sched_param sp;
        if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0 && pol == SCHED_FIFO && sp.sched_priority < 6) {
            sp.sched_priority = 6;
            pthread_setschedparam(pthread_self(), pol, &sp);
        }
    }
#endif
    for (;;) {
        uint64_t t = fe->q_tail;
        if (t == fe->q_head_cache) {
            fe->q_head_cache = __atomic_load_n(&fe->q_head, __ATOMIC_ACQUIRE);
            if (t == fe->q_head_cache) {
                for (int sp = 0; sp < 32; sp++) {
#if defined(__aarch64__)
                    __asm__ volatile("yield" ::: "memory");
#endif
                    fe->q_head_cache = __atomic_load_n(&fe->q_head, __ATOMIC_ACQUIRE);
                    if (t != fe->q_head_cache || __atomic_load_n(&fe->eq_stop, __ATOMIC_RELAXED)) break;
                }
                if (t == fe->q_head_cache) {
                    pthread_mutex_lock(&fe->q_mu);
                    __atomic_store_n(&fe->eq_waits, 1, __ATOMIC_SEQ_CST);
                    while (t == (fe->q_head_cache = __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST)) && !fe->eq_stop)
                        pthread_cond_wait(&fe->q_cv, &fe->q_mu);
                    __atomic_store_n(&fe->eq_waits, 0, __ATOMIC_RELEASE);
                    const int stop = fe->eq_stop && t == fe->q_head_cache;
                    pthread_mutex_unlock(&fe->q_mu);
                    if (stop) break;
                }
                continue;
            }
        }
        const uint64_t lim = fe->q_head_cache;
        const uint64_t eq0 = fe_mono_us();
        while (t < lim) {
            eq_run(fe, &fe->q[t % EQ_Q]);
            t++;
            __atomic_store_n(&fe->q_tail, t, __ATOMIC_RELEASE);
            if ((t & 15u) == 0u || t == lim) {
                __atomic_thread_fence(__ATOMIC_SEQ_CST);
                if (__atomic_load_n(&fe->eq_prod_waits, __ATOMIC_ACQUIRE)) {
                    pthread_mutex_lock(&fe->q_mu);
                    pthread_cond_broadcast(&fe->q_cv);
                    pthread_mutex_unlock(&fe->q_mu);
                }
            }
        }
        __atomic_fetch_add(&fe->eq_us, fe_mono_us() - eq0, __ATOMIC_RELAXED);
    }
    return NULL;
}

static void fe_transition_log(const ofdm_frontend_t *fe, const char *state, const char *reason,
                              float coherence, float amp, double slope) {
    fprintf(stderr, "open_ofdm: FE transition=%s t_us=%llu reason=%s bad=%d gone=%d coast=%d coh=%.2f amp=%.2f "
                    "slope=%+.5f cf=%.0fHz d=%d conj=%d acq_pil=%.2f acq_hr=%.2f moves=%u sym=%llu frames=%llu\n",
            state, (unsigned long long)fe_mono_us(), reason, fe->bad, fe->gone, fe->coast, coherence, amp, slope,
            fe_carrier_hz(fe), fe->acq_d, fe->conj, fe->acq_pil, fe->acq_hole, fe->moves, (unsigned long long)fe->sym_in,
            (unsigned long long)fe->frames);
}

static void fe_unlock(ofdm_frontend_t *fe, const char *reason, float coherence, float amp, double slope) {
    eq_reset(fe, 0, 0, 0);
    fe->locked = 0;
    fe->acq_from = fe->sym_t > 0.0 ? (uint64_t)fe->sym_t : 0u;
    fe_transition_log(fe, "lost", reason, coherence, amp, slope);
}

/* ofdm.cp_start's sums of `syms` symbols of samples from `at` on: per place in the symbol period, every sample against
 * the one N later, and the samples' power */
static void fe_prefix_sums(const ofdm_frontend_t *fe, uint64_t at, int syms, prefix_sums_t *ps) {
#if defined(__aarch64__)
    const ofdm_cf16_t *const ring2 = fe->ring2;     /* the prefix is in both, whatever their phases */
#endif
    memset(ps->re, 0, sizeof ps->re);
    memset(ps->im, 0, sizeof ps->im);
    ps->power = 0.0;
    ps->syms = syms;
    ps->at = at;
    for (int s = 0; s < syms; s++) {
        for (int n = 0; n < OFDM_T;) {
            uint64_t i = (at + (uint64_t)s * OFDM_T + (uint64_t)n) & RING_MASK;
            uint64_t j = (i + OFDM_N) & RING_MASK;
            uint64_t mx = i > j ? i : j;
            uint64_t rem = RING_SZ - mx;
            int len = (int)((uint64_t)(OFDM_T - n) < rem ? (uint64_t)(OFDM_T - n) : rem);
#if defined(__aarch64__)
            ps->power += corr_add_f16(&fe->ring[i], &fe->ring[j], ps->re + n, ps->im + n, len);
            if (ring2) ps->power += corr_add_f16(&ring2[i], &ring2[j], ps->re + n, ps->im + n, len);
#else
            ps->power += corr_add((const float *)&fe->ring[i], (const float *)&fe->ring[j], ps->re + n, ps->im + n, len);
#endif
            n += len;
        }
    }
}

/* with the sums of the symbols after these: the sums of both */
static void ps_add(prefix_sums_t *ps, const prefix_sums_t *next) {
    for (int n = 0; n < OFDM_T; n++) { ps->re[n] += next->re[n]; ps->im[n] += next->im[n]; }
    ps->power += next->power;
    ps->syms += next->syms;
}

/* ofdm.cp_start's search: the place from which the CP places agree best; false when under `line` of the power */
static int ps_search(const prefix_sums_t *ps, double line, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    double wr = 0.0, wi = 0.0, bwr = 0.0, bwi = 0.0, bmag2 = -1.0;
    int bi = 0;
    /* What every place has alike is no prefix but a tone: the receiver's own (its DC, moved by the 500 kHz of the NCO),
     * all there is at a low level. It passed for a prefix (0.5 to 0.95 in the log of 2026-12-19), and the search
     * behind this one, run on it every time, was too slow for the goggles: they lost a radio frame in six, and with
     * them the signal's place when it was back. So it is taken off, from the sums and from the power. */
    double tr = 0.0, ti = 0.0;
    for (int m = 0; m < OFDM_T; m++) { tr += ps->re[m]; ti += ps->im[m]; }
    const double ar = tr / OFDM_T, ai = ti / OFDM_T;
    for (int m = 0; m < OFDM_CP; m++) { wr += ps->re[m] - ar; wi += ps->im[m] - ai; }
    for (int i = 0; i < OFDM_T; i++) {
        double m2 = wr * wr + wi * wi;
        if (m2 > bmag2) { bmag2 = m2; bwr = wr; bwi = wi; bi = i; }
        int j = (i + OFDM_CP) % OFDM_T;
        wr += (double)ps->re[j] - (double)ps->re[i];
        wi += (double)ps->im[j] - (double)ps->im[i];
    }
    /* the mean again without the prefix found, which is part of it */
    const double pr = bwr + OFDM_CP * ar, pi = bwi + OFDM_CP * ai;
    const double or = (tr - pr) / (OFDM_T - OFDM_CP), oi = (ti - pi) / (OFDM_T - OFDM_CP);
    bwr = pr - OFDM_CP * or; bwi = pi - OFDM_CP * oi;
    *best_i = bi; *best_wr = bwr; *best_wi = bwi;
    double power = (ps->power / OFDM_T - sqrt(or * or + oi * oi)) / (double)ps->syms;
    if (power < 1e-3 * ps->power / ((double)ps->syms * OFDM_T)) power = 1e-3 * ps->power / ((double)ps->syms * OFDM_T);
    double ratio = sqrt(bwr * bwr + bwi * bwi) / ((double)OFDM_CP * (double)ps->syms * power + 1e-30);
    if (out_ratio) *out_ratio = (float)ratio;
    return ratio >= line;
}

static int fe_cp_start(const ofdm_frontend_t *fe, uint64_t a, int syms,
                       int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    prefix_sums_t ps;
    fe_prefix_sums(fe, a, syms, &ps);
    return ps_search(&ps, PREFIX_LINE, best_i, best_wr, best_wi, out_ratio);
}

/* cp_start over acquire's 200 symbols at `a` (fpvDROID #90). With no signal the tries come 100 symbols apart, so
 * cp_start summed every sample twice; on the goggles that search kept the tracking thread busy, reading the ring
 * back from memory. A try that finds no prefix keeps its second half's sums, and the next try, whose first half that
 * is, sums its own second half alone and looks first, at LOOK_LINE: the two sums differ by rounding alone (0.65 % of
 * the line at the very most), so where cp_start would find the prefix the look does, and cp_start is then asked as
 * always: every lock is the one it was. */
static int fe_acq_prefix(ofdm_frontend_t *fe, uint64_t a, int *best_i, double *best_wr, double *best_wi, float *out_ratio) {
    const uint64_t second = a + (uint64_t)(ACQ_SYMS / 2) * OFDM_T;
    if (fe->kept.at == a) {
        prefix_sums_t both = fe->kept;
        fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
        ps_add(&both, &fe->kept);
        int at;
        double wr, wi;
        if (!ps_search(&both, LOOK_LINE, &at, &wr, &wi, out_ratio)) return 0;
    }
    if (fe_cp_start(fe, a, ACQ_SYMS, best_i, best_wr, best_wi, out_ratio)) {
        fe->kept.at = PS_NONE;
        return 1;
    }
    if (fe->kept.at != second) fe_prefix_sums(fe, second, ACQ_SYMS / 2, &fe->kept);
    return 0;
}

#if defined(__aarch64__)
static const ofdm_cf16_t *fe_window(ofdm_frontend_t *fe, const ofdm_cf16_t *ring, uint64_t at0) {
    if (at0 + OFDM_N <= RING_SZ) return &ring[at0];
    const size_t first = (size_t)(RING_SZ - at0);
    memcpy(fe->fft_buf, &ring[at0], first * sizeof(ofdm_cf16_t));
    memcpy(fe->fft_buf + first, ring, (OFDM_N - first) * sizeof(ofdm_cf16_t));
    return fe->fft_buf;
}
#endif
static double fe_fft_symbol(ofdm_frontend_t *fe, double start, int second) {
    double w = start + OFDM_CP - BACK_SAMPLES;
    uint64_t i = (uint64_t)floor(w);
    double frac = w - (double)i;
    fe->nco_phase = wrap_d(fe->nco_phase + 2.0 * M_PI * fe->cfo * ((double)i - fe->nco_at) / fe->fs);
    fe->nco_at = (double)i;
    uint64_t at0 = i & RING_MASK;
#if !defined(__aarch64__)
    (void)second;
    ofdm_ramp(fe->cr, fe->ci, OFDM_N, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
#endif
#if defined(__aarch64__)
    const ofdm_cf16_t *x = fe_window(fe, second ? fe->ring2 : fe->ring, at0);
    turn_c_ramp_from_f16(x, fe->fr, fe->fi, OFDM_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
    ofdm_fft1024_h(fe->fr, fe->fi, fe->tr, fe->ti);
#else
    const ofdm_cf_t *x = &fe->ring[at0];
    if (at0 + OFDM_N > RING_SZ) {
        size_t first = (size_t)(RING_SZ - at0);
        memcpy(fe->fft_buf, &fe->ring[at0], first * sizeof(ofdm_cf_t));
        memcpy(fe->fft_buf + first, fe->ring, (OFDM_N - first) * sizeof(ofdm_cf_t));
        x = fe->fft_buf;
    }
    turn_c((const float *)x, fe->cr, fe->ci, fe->fr, fe->fi, OFDM_N, fe->conj);
    ofdm_fft1024(fe->fr, fe->fi, fe->tr, fe->ti);
#endif
    return 2.0 * M_PI * (frac + BACK_SAMPLES) / OFDM_N;
}

#if defined(__aarch64__)
static double fe_fft_symbol_track(ofdm_frontend_t *fe, double start, float16_t *tr_out, float16_t *ti_out) {
    double w = start + OFDM_CP - BACK_SAMPLES;
    uint64_t i = (uint64_t)floor(w);
    double frac = w - (double)i;
    fe->nco_phase = wrap_d(fe->nco_phase + 2.0 * M_PI * fe->cfo * ((double)i - fe->nco_at) / fe->fs);
    fe->nco_at = (double)i;
    uint64_t at0 = i & RING_MASK;
    turn_c_ramp_f16(fe_window(fe, fe->ring, at0), fe->fr_h, fe->fi_h, OFDM_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
    ofdm_fft1024_h_f16(fe->fr_h, fe->fi_h, tr_out, ti_out);
    if (fe->ring2) {
        turn_c_ramp_f16(fe_window(fe, fe->ring2, at0), fe->fr_h, fe->fi_h, OFDM_N, fe->conj, -fe->nco_phase, -2.0 * M_PI * fe->cfo / fe->fs);
        ofdm_fft1024_h_f16(fe->fr_h, fe->fi_h, fe->tr_h, fe->ti_h);
        ofdm_pair_mix(fe->pair, i, tr_out, ti_out, fe->tr_h, fe->ti_h);
    }
    return 2.0 * M_PI * (frac + BACK_SAMPLES) / OFDM_N;
}
#else
static double fe_fft_symbol_track(ofdm_frontend_t *fe, double start, float *tr_out, float *ti_out) {
    const double wph = fe_fft_symbol(fe, start, 0);
    memcpy(tr_out, fe->tr, sizeof fe->tr);
    memcpy(ti_out, fe->ti, sizeof fe->ti);
    return wph;
}
#endif

/* Search integer bin offset d in [-36..+36] for BOTH normal (c=0) and mirrored/conjugated (c=1)
 * spectrum using both the asymmetric DC hole and the 24 asymmetric continual pilots' symbol-to-symbol
 * coherence (PDF Section 6). Wide range covers Sparrow2's +500 kHz X.5 MHz LO grid (d ~ -19 at 27M, -30 at 17M) plus CFO.
 * It runs every 3.9 ms while a signal is there that does not lock, when the tracker is behind as it is (12 % of the
 * blocks dropped, logs of 2026-12-19). So each bin's coherence is worked out once, and the occupied carriers, all of
 * -444..444 but the hole and its middle, are the band's running sum less those 12. */
static void acq_offset(const double *pow_bins, const double *coh_r, const double *coh_i,
                       int *out_d, int *out_conj, double *out_hr, double *out_pil) {
    enum { EDGE = OFDM_EQ_NB / 2, REACH = 36 };
    double coh[OFDM_N], run[OFDM_N + 1], best_score = -1e300;
    run[0] = 0.0;
    for (int n = 0; n < OFDM_N; n++) {
        coh[n] = sqrt(coh_r[n] * coh_r[n] + coh_i[n] * coh_i[n]) / (pow_bins[n] + 1e-30);
        run[n + 1] = run[n] + pow_bins[(n + OFDM_N / 2) & (OFDM_N - 1)];        /* from the lowest frequency up */
    }
    for (int c = 0; c < 2; c++) {
        for (int d = -REACH; d <= REACH; d++) {
            const int mid = c ? d - 1 : d + 1;                                  /* where carrier 0 lands */
            const int lo = mid - EDGE + OFDM_N / 2, hi = mid + EDGE + OFDM_N / 2;       /* 31 .. 993: inside run[] */
            double h = 0.0, pc = 0.0;
            for (int i = 0; i < g_lay.n_hole; i++)
                h += pow_bins[(c ? mid - g_lay.hole[i] : mid + g_lay.hole[i]) & (OFDM_N - 1)];
            double o = run[hi + 1] - run[lo] - h - pow_bins[mid & (OFDM_N - 1)];
            for (int i = 0; i < 24; i++)
                pc += coh[(c ? mid - OFDM_PILOTS[i] : mid + OFDM_PILOTS[i]) & (OFDM_N - 1)];
            o /= g_lay.n_occupied;
            h /= g_lay.n_hole;
            pc /= 24.0;
            const double hr = h / (o + 1e-30), score = pc + 0.5 * (1.0 - hr);
            if (score > best_score) {
                best_score = score; *out_d = d; *out_conj = c; *out_hr = hr; *out_pil = pc;
            }
        }
    }
}

static int fe_acquire(ofdm_frontend_t *fe) {
    uint64_t need = (uint64_t)ACQ_SYMS * OFDM_T + OFDM_N + OFDM_CP;
    if (fe->ny > RING_SZ / 2 && fe->acq_from < fe->ny - RING_SZ / 2)
        fe->acq_from = fe->ny - RING_SZ / 2;
    if (fe->ny < fe->acq_from + need) return 0;

    uint64_t a = fe->acq_from;
    int best_i = 0;
    double bwr = 0.0, bwi = 0.0;
    float cp_ratio = 0.0f;
    if (!fe_acq_prefix(fe, a, &best_i, &bwr, &bwi, &cp_ratio)) {
        fe->acq_cp = cp_ratio;
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * OFDM_T;
        return 0;
    }
    fe->acq_cp = cp_ratio;
    double fine = -atan2(bwi, bwr) / (2.0 * M_PI) * fe->fs / OFDM_N;
    memset(fe->pow_bins, 0, sizeof fe->pow_bins);
    float prev_r[OFDM_N], prev_i[OFDM_N];
    double coh_r[OFDM_N], coh_i[OFDM_N];
    memset(coh_r, 0, sizeof coh_r);
    memset(coh_i, 0, sizeof coh_i);

    double cfo_before = fe->cfo;
    int conj_before = fe->conj;
#if defined(__aarch64__)
    const int sums = fe->ring2 ? 2 : 1;     /* power and coherence add up over the antennas' sums */
#else
    const int sums = 1;
#endif
    for (int q = 0; q < sums; q++) {
    fe->cfo = fine; fe->conj = 0; fe->nco_at = (double)a; fe->nco_phase = 0.0;
    for (int s = 0; s < SEARCH_SYMS; s++) {
        fe_fft_symbol(fe, (double)(a + (uint64_t)best_i + (uint64_t)s * OFDM_T), q);
        for (int n = 0; n < OFDM_N; n++) {
            double tr = fe->tr[n], ti = fe->ti[n];
            fe->pow_bins[n] += tr * tr + ti * ti;
            if (s > 0) {
                coh_r[n] += tr * prev_r[n] + ti * prev_i[n];
                coh_i[n] += ti * prev_r[n] - tr * prev_i[n];
            }
            prev_r[n] = (float)tr;
            prev_i[n] = (float)ti;
        }
    }
    }
    fe->cfo = cfo_before;
    fe->conj = conj_before;

    int best_d = 0, best_conj = 0;
    double best_hr = 1.0, best_pil = 0.0;
    acq_offset(fe->pow_bins, coh_r, coh_i, &best_d, &best_conj, &best_hr, &best_pil);
    fe->acq_hole = (float)best_hr;
    fe->acq_pil  = (float)best_pil;
    fe->acq_d    = best_d;
    /* The pilots decide: true locks of the flights of 2026-12-19 had 0.64 and more, false ones (mirrored, d -20 or -36,
     * the hole often good enough) 0.46 and less, and a false one held noise on the display for up to 10 s. */
    if (best_pil < 0.55) {
        fe->acq_from += (uint64_t)(ACQ_SYMS / 2) * OFDM_T;
        return 0;
    }
    fe->locked = 1;
    fe->conj = best_conj;
    fe->cfo = best_conj ? (-fine - best_d * fe->sp) : (fine + best_d * fe->sp);
    fe->sym_t = (double)(a + (uint64_t)best_i);
    fe->drift = 0.0;
    fe->nco_at = (double)a;
    fe->nco_phase = 0.0;
    fe_fresh_symbols(fe);
    fe->coast = fe->gone = fe->good_run = 0;
    fe->lock_frames = fe->seen_frames;
    fe->noise = -1.0f;
#if defined(__aarch64__)
    if (fe->pair) ofdm_pair_restart(fe->pair);
#endif
    fe->lock_moves = fe->moves;
    eq_reset(fe, 1, 0, 0);
    fe_transition_log(fe, "acquired", "pilot-search", -1.0f, -1.0f, fe->cfo);
    return 1;
}

#if defined(__aarch64__)
OFDM_FP16 static float eq_pass1_f16(const float16_t *restrict br, const float16_t *restrict bi,
                                   const float16_t *restrict gr_h, const float16_t *restrict gi_h,
                                   const uint16_t *restrict scale_m, float16_t *restrict eq_r, float16_t *restrict eq_i) {
    float32x4_t pw0 = vdupq_n_f32(0.0f), pw1 = vdupq_n_f32(0.0f);
    for (int jb = 0; jb < OFDM_EQ_NB; jb += 64) {
        const int je = (jb + 64 <= OFDM_EQ_NB) ? (jb + 64) : OFDM_EQ_NB;
        float16x8_t acc0 = vdupq_n_f16((float16_t)0.0f), acc1 = vdupq_n_f16((float16_t)0.0f);
        int j = jb;
        for (; j + 16 <= je; j += 16) {
            const float16x8_t xr0 = vld1q_f16(br + j), xi0 = vld1q_f16(bi + j);
            const float16x8_t gr0 = vld1q_f16(gr_h + j), gi0 = vld1q_f16(gi_h + j);
            const float16x8_t xr1 = vld1q_f16(br + j + 8), xi1 = vld1q_f16(bi + j + 8);
            const float16x8_t gr1 = vld1q_f16(gr_h + j + 8), gi1 = vld1q_f16(gi_h + j + 8);
            const float16x8_t er0 = vfmsq_f16(vmulq_f16(xr0, gr0), xi0, gi0);
            const float16x8_t ei0 = vfmaq_f16(vmulq_f16(xr0, gi0), xi0, gr0);
            const float16x8_t er1 = vfmsq_f16(vmulq_f16(xr1, gr1), xi1, gi1);
            const float16x8_t ei1 = vfmaq_f16(vmulq_f16(xr1, gi1), xi1, gr1);
            vst1q_f16(eq_r + j, er0); vst1q_f16(eq_i + j, ei0);
            vst1q_f16(eq_r + j + 8, er1); vst1q_f16(eq_i + j + 8, ei1);
            const float16x8_t p0 = vfmaq_f16(vmulq_f16(er0, er0), ei0, ei0);
            const float16x8_t p1 = vfmaq_f16(vmulq_f16(er1, er1), ei1, ei1);
            const float16x8_t pm0 = vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(p0), vld1q_u16(scale_m + j)));
            const float16x8_t pm1 = vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(p1), vld1q_u16(scale_m + j + 8)));
            acc0 = vfmaq_n_f16(acc0, pm0, (float16_t)0.125f);
            acc1 = vfmaq_n_f16(acc1, pm1, (float16_t)0.125f);
        }
        for (; j + 8 <= je; j += 8) {
            const float16x8_t xr = vld1q_f16(br + j), xi = vld1q_f16(bi + j);
            const float16x8_t gr = vld1q_f16(gr_h + j), gi = vld1q_f16(gi_h + j);
            const float16x8_t er = vfmsq_f16(vmulq_f16(xr, gr), xi, gi);
            const float16x8_t ei = vfmaq_f16(vmulq_f16(xr, gi), xi, gr);
            vst1q_f16(eq_r + j, er); vst1q_f16(eq_i + j, ei);
            const float16x8_t p = vfmaq_f16(vmulq_f16(er, er), ei, ei);
            const float16x8_t pm = vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(p), vld1q_u16(scale_m + j)));
            acc0 = vfmaq_n_f16(acc0, pm, (float16_t)0.125f);
        }
        acc0 = vaddq_f16(acc0, acc1);
        pw0 = vaddq_f32(pw0, vcvt_f32_f16(vget_low_f16(acc0)));
        pw1 = vaddq_f32(pw1, vcvt_f32_f16(vget_high_f16(acc0)));
    }
    return 8.0f * vaddvq_f32(vaddq_f32(pw0, pw1));
}

#ifndef EQ_WALK
#define EQ_WALK(n) ((void)0)   /* (a test counts the carriers gone through) */
#endif
/* Adds to the decisions how much each of the two sign bits is doubted (ofdm_mode.h OFDM_GRADE_*). doubt: |x| / worse at a
 * log-likelihood ratio of 3, which is linear in |x| (fe_doubts). */
OFDM_FP16 static void eq_grades_f16(const float16_t *restrict eq_r, const float16_t *restrict eq_i, int j0, int j1, float k,
                                   uint8_t *restrict qc, const float16_t *restrict worse, float doubt) {
    EQ_WALK(j1 - j0);
    const float t = doubt / (fabsf(k) + 1e-30f);            /* (the carriers as they are, before the scale k) */
    const float16x8_t T = vdupq_n_f16((float16_t)(t < 40000.0f ? t : 40000.0f));
    const float16x8_t A = vdupq_n_f16((float16_t)(4.0f / 3.0f)), B = vdupq_n_f16((float16_t)(2.0f / 3.0f)), C = vdupq_n_f16((float16_t)(0.8f / 3.0f));
    for (int j = j0; j < j1; j += 8) {
        const int n = j1 - j < 8 ? j1 - j : 8;
        float16_t re[8] = { 0 }, im[8] = { 0 }, wo[8] = { 0 };
        float16x8_t r, i, w;
        if (n == 8) { r = vld1q_f16(eq_r + j); i = vld1q_f16(eq_i + j); w = vld1q_f16(worse + j - B0); }
        else {
            for (int q = 0; q < n; q++) { re[q] = eq_r[j + q]; im[q] = eq_i[j + q]; wo[q] = worse[j + q - B0]; }
            r = vld1q_f16(re); i = vld1q_f16(im); w = vld1q_f16(wo);
        }
        const float16x8_t l = vmulq_f16(w, T), a = vmulq_f16(l, A), b = vmulq_f16(l, B), c = vmulq_f16(l, C);
        const uint16x8_t gr = vaddq_u16(vaddq_u16(vcaltq_f16(r, a), vcaltq_f16(r, b)), vcaltq_f16(r, c));      /* 0 .. -3 */
        const uint16x8_t gi = vaddq_u16(vaddq_u16(vcaltq_f16(i, a), vcaltq_f16(i, b)), vcaltq_f16(i, c));
        const uint16x8_t z = vdupq_n_u16(0);
        const uint16x8_t o = vorrq_u16(vshlq_n_u16(vsubq_u16(z, gr), OFDM_GRADE_I), vshlq_n_u16(vsubq_u16(z, gi), OFDM_GRADE_Q));
        if (n == 8) vst1_u8(qc + j, vorr_u8(vld1_u8(qc + j), vmovn_u16(o)));
        else {
            uint8_t t8[8];
            vst1_u8(t8, vmovn_u16(o));
            for (int q = 0; q < n; q++) qc[j + q] |= t8[q];
        }
    }
}

OFDM_FP16 static void eq_pass2_f16(const float16_t *restrict eq_r, const float16_t *restrict eq_i,
                                  const uint16_t *restrict data_m,
                                  int j0, int j1, float k, int calc_err, uint8_t *restrict qc,
                                  const float16_t *restrict worse, float doubt, int levels, float grade,
                                  float *out_inner, float *out_axes, float *out_err) {
    const float16x8_t K = vdupq_n_f16((float16_t)k), P = vdupq_n_f16((float16_t)0.67f);
    const float16x8_t N = vdupq_n_f16((float16_t)-0.67f), Z = vdupq_n_f16((float16_t)0.0f);
    const float16x8_t HI = vdupq_n_f16((float16_t)0.894f), LO = vdupq_n_f16((float16_t)0.447f);
    const float16x8_t TAN = vdupq_n_f16((float16_t)0.41421356f);
    const uint16x8_t U1 = vdupq_n_u16(1), U2 = vdupq_n_u16(2), U4 = vdupq_n_u16(4), U8 = vdupq_n_u16(8);
    uint16x8_t a_in = vdupq_n_u16(0), a_ax = vdupq_n_u16(0);
    float16x8_t a_err_h = vdupq_n_f16((float16_t)0.0f);
    int j = j0;
    EQ_WALK(j1 - j0);
    const uint16x8_t DS = vdupq_n_u16(OFDM_DOUBT_SIGN), DL = vdupq_n_u16(OFDM_DOUBT_LEVEL);
/* adds to the code of 8 carriers whether their less sure sign / level bit is in doubt (fe_doubts) */
#define EQ_DOUBT(C, AR, AI, LV, AT, PP, T) do { if (doubt > 0.0f) { \
        const float16x8_t t_ = vmulq_f16(vld1q_f16(worse + (AT) - B0), (T)); \
        (C) = vorrq_u16((C), vandq_u16(vcltq_f16((LV), t_), DS)); \
        if (levels) (C) = vorrq_u16((C), vandq_u16(vcltq_f16(vminq_f16(vabdq_f16((AR), (PP)), vabdq_f16((AI), (PP))), vaddq_f16(t_, t_)), DL)); } } while (0)
    /* grade > 0: OFDM_GRADE_* as eq_grades_f16 adds them, the same values, from RR and RI as they came (only |x| counts) */
    const float tg_ = grade > 0.0f ? grade / (fabsf(k) + 1e-30f) : 0.0f;
    const float16x8_t GT = vdupq_n_f16((float16_t)(tg_ < 40000.0f ? tg_ : 40000.0f));
    const float16x8_t GA = vdupq_n_f16((float16_t)(4.0f / 3.0f)), GB = vdupq_n_f16((float16_t)(2.0f / 3.0f)), GC = vdupq_n_f16((float16_t)(0.8f / 3.0f));
#define EQ_GRADE(C, RR, RI, AT) do { if (grade > 0.0f) { \
        const float16x8_t l_ = vmulq_f16(vld1q_f16(worse + (AT) - B0), GT); \
        const float16x8_t a_ = vmulq_f16(l_, GA), b_ = vmulq_f16(l_, GB), c_ = vmulq_f16(l_, GC); \
        const uint16x8_t gr_ = vaddq_u16(vaddq_u16(vcaltq_f16((RR), a_), vcaltq_f16((RR), b_)), vcaltq_f16((RR), c_)); \
        const uint16x8_t gi_ = vaddq_u16(vaddq_u16(vcaltq_f16((RI), a_), vcaltq_f16((RI), b_)), vcaltq_f16((RI), c_)); \
        (C) = vorrq_u16((C), vorrq_u16(vshlq_n_u16(vsubq_u16(vdupq_n_u16(0), gr_), OFDM_GRADE_I), vshlq_n_u16(vsubq_u16(vdupq_n_u16(0), gi_), OFDM_GRADE_Q))); } } while (0)
    if (calc_err) {
        const float16x8_t T = vdupq_n_f16((float16_t)doubt);
        for (; j + 16 <= j1; j += 16) {
            const float16x8_t re0 = vmulq_f16(vld1q_f16(eq_r + j), K),     im0 = vmulq_f16(vld1q_f16(eq_i + j), K);
            const float16x8_t re1 = vmulq_f16(vld1q_f16(eq_r + j + 8), K), im1 = vmulq_f16(vld1q_f16(eq_i + j + 8), K);
            const uint16x8_t m0 = vld1q_u16(&data_m[j - B0]), m1 = vld1q_u16(&data_m[j + 8 - B0]);
            const float16x8_t ar0 = vabsq_f16(re0), ai0 = vabsq_f16(im0);
            const float16x8_t ar1 = vabsq_f16(re1), ai1 = vabsq_f16(im1);
            const float16x8_t hv0 = vmaxq_f16(ar0, ai0), lv0 = vminq_f16(ar0, ai0);
            const float16x8_t hv1 = vmaxq_f16(ar1, ai1), lv1 = vminq_f16(ar1, ai1);
            const uint16x8_t in0 = vbicq_u16(vcleq_f16(hv0, P), vceqq_f16(vminq_f16(re0, im0), N));
            const uint16x8_t in1 = vbicq_u16(vcleq_f16(hv1, P), vceqq_f16(vminq_f16(re1, im1), N));
            const uint16x8_t ax0 = vcltq_f16(lv0, vmulq_f16(hv0, TAN));
            const uint16x8_t ax1 = vcltq_f16(lv1, vmulq_f16(hv1, TAN));
            a_in = vsubq_u16(a_in, vaddq_u16(vandq_u16(in0, m0), vandq_u16(in1, m1)));
            a_ax = vsubq_u16(a_ax, vaddq_u16(vandq_u16(ax0, m0), vandq_u16(ax1, m1)));
            const float16x8_t er0 = vsubq_f16(ar0, vbslq_f16(vcgtq_f16(ar0, P), HI, LO));
            const float16x8_t ei0 = vsubq_f16(ai0, vbslq_f16(vcgtq_f16(ai0, P), HI, LO));
            const float16x8_t er1 = vsubq_f16(ar1, vbslq_f16(vcgtq_f16(ar1, P), HI, LO));
            const float16x8_t ei1 = vsubq_f16(ai1, vbslq_f16(vcgtq_f16(ai1, P), HI, LO));
            const float16x8_t sq0 = vfmaq_f16(vmulq_f16(er0, er0), ei0, ei0);
            const float16x8_t sq1 = vfmaq_f16(vmulq_f16(er1, er1), ei1, ei1);
            a_err_h = vaddq_f16(a_err_h, vaddq_f16(
                vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(sq0), m0)),
                vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(sq1), m1))));
            uint16x8_t c0 = vorrq_u16(vandq_u16(vcgtq_f16(re0, Z), U1), vandq_u16(vcgtq_f16(im0, Z), U2));
            c0 = vorrq_u16(c0, vandq_u16(vorrq_u16(vcleq_f16(re0, N), vcgtq_f16(re0, P)), U4));
            c0 = vorrq_u16(c0, vandq_u16(vorrq_u16(vcleq_f16(im0, N), vcgtq_f16(im0, P)), U8));
            uint16x8_t c1 = vorrq_u16(vandq_u16(vcgtq_f16(re1, Z), U1), vandq_u16(vcgtq_f16(im1, Z), U2));
            c1 = vorrq_u16(c1, vandq_u16(vorrq_u16(vcleq_f16(re1, N), vcgtq_f16(re1, P)), U4));
            c1 = vorrq_u16(c1, vandq_u16(vorrq_u16(vcleq_f16(im1, N), vcgtq_f16(im1, P)), U8));
            EQ_DOUBT(c0, ar0, ai0, lv0, j, P, T);
            EQ_DOUBT(c1, ar1, ai1, lv1, j + 8, P, T);
            EQ_GRADE(c0, vld1q_f16(eq_r + j), vld1q_f16(eq_i + j), j);
            EQ_GRADE(c1, vld1q_f16(eq_r + j + 8), vld1q_f16(eq_i + j + 8), j + 8);
            vst1q_u8(&qc[j], vcombine_u8(vmovn_u16(c0), vmovn_u16(c1)));
        }
        for (; j + 8 <= j1; j += 8) {
            const float16x8_t re = vmulq_f16(vld1q_f16(eq_r + j), K), im = vmulq_f16(vld1q_f16(eq_i + j), K);
            const uint16x8_t m16 = vld1q_u16(&data_m[j - B0]);
            const float16x8_t ar = vabsq_f16(re), ai = vabsq_f16(im);
            const float16x8_t hv = vmaxq_f16(ar, ai), lv = vminq_f16(ar, ai);
            const uint16x8_t in = vbicq_u16(vcleq_f16(hv, P), vceqq_f16(vminq_f16(re, im), N));
            const uint16x8_t ax = vcltq_f16(lv, vmulq_f16(hv, TAN));
            a_in = vsubq_u16(a_in, vandq_u16(in, m16));
            a_ax = vsubq_u16(a_ax, vandq_u16(ax, m16));
            const float16x8_t er = vsubq_f16(ar, vbslq_f16(vcgtq_f16(ar, P), HI, LO));
            const float16x8_t ei = vsubq_f16(ai, vbslq_f16(vcgtq_f16(ai, P), HI, LO));
            const float16x8_t sq = vfmaq_f16(vmulq_f16(er, er), ei, ei);
            a_err_h = vaddq_f16(a_err_h, vreinterpretq_f16_u16(vandq_u16(vreinterpretq_u16_f16(sq), m16)));
            uint16x8_t code = vorrq_u16(vandq_u16(vcgtq_f16(re, Z), U1), vandq_u16(vcgtq_f16(im, Z), U2));
            code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(re, N), vcgtq_f16(re, P)), U4));
            code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(im, N), vcgtq_f16(im, P)), U8));
            EQ_DOUBT(code, ar, ai, lv, j, P, T);
            EQ_GRADE(code, vld1q_f16(eq_r + j), vld1q_f16(eq_i + j), j);
            vst1_u8(&qc[j], vmovn_u16(code));
        }
    } else {
        const float ak = fabsf(k);
        const float p_inv = (ak > 0.0f) ? (0.67f / ak) : 65504.0f;
        const float16x8_t Pr = vdupq_n_f16((float16_t)p_inv), Nr = vdupq_n_f16((float16_t)(-p_inv));
        const float t_raw = doubt / (ak + 1e-30f);
        const float16x8_t T = vdupq_n_f16((float16_t)(t_raw < 60000.0f ? t_raw : 60000.0f));
        const uint16x8_t sgn = vdupq_n_u16(k < 0.0f ? 0x8000u : 0x0000u);
        for (; j + 16 <= j1; j += 16) {
            const float16x8_t re0 = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_r + j)), sgn));
            const float16x8_t im0 = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_i + j)), sgn));
            const float16x8_t re1 = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_r + j + 8)), sgn));
            const float16x8_t im1 = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_i + j + 8)), sgn));
            const uint16x8_t m0 = vld1q_u16(&data_m[j - B0]), m1 = vld1q_u16(&data_m[j + 8 - B0]);
            const float16x8_t ar0 = vabsq_f16(re0), ai0 = vabsq_f16(im0);
            const float16x8_t ar1 = vabsq_f16(re1), ai1 = vabsq_f16(im1);
            const float16x8_t hv0 = vmaxq_f16(ar0, ai0), lv0 = vminq_f16(ar0, ai0);
            const float16x8_t hv1 = vmaxq_f16(ar1, ai1), lv1 = vminq_f16(ar1, ai1);
            const uint16x8_t in0 = vbicq_u16(vcleq_f16(hv0, Pr), vceqq_f16(vminq_f16(re0, im0), Nr));
            const uint16x8_t in1 = vbicq_u16(vcleq_f16(hv1, Pr), vceqq_f16(vminq_f16(re1, im1), Nr));
            const uint16x8_t ax0 = vcltq_f16(lv0, vmulq_f16(hv0, TAN));
            const uint16x8_t ax1 = vcltq_f16(lv1, vmulq_f16(hv1, TAN));
            a_in = vsubq_u16(a_in, vaddq_u16(vandq_u16(in0, m0), vandq_u16(in1, m1)));
            a_ax = vsubq_u16(a_ax, vaddq_u16(vandq_u16(ax0, m0), vandq_u16(ax1, m1)));
            uint16x8_t c0 = vorrq_u16(vandq_u16(vcgtq_f16(re0, Z), U1), vandq_u16(vcgtq_f16(im0, Z), U2));
            c0 = vorrq_u16(c0, vandq_u16(vorrq_u16(vcleq_f16(re0, Nr), vcgtq_f16(re0, Pr)), U4));
            c0 = vorrq_u16(c0, vandq_u16(vorrq_u16(vcleq_f16(im0, Nr), vcgtq_f16(im0, Pr)), U8));
            uint16x8_t c1 = vorrq_u16(vandq_u16(vcgtq_f16(re1, Z), U1), vandq_u16(vcgtq_f16(im1, Z), U2));
            c1 = vorrq_u16(c1, vandq_u16(vorrq_u16(vcleq_f16(re1, Nr), vcgtq_f16(re1, Pr)), U4));
            c1 = vorrq_u16(c1, vandq_u16(vorrq_u16(vcleq_f16(im1, Nr), vcgtq_f16(im1, Pr)), U8));
            EQ_DOUBT(c0, ar0, ai0, lv0, j, Pr, T);
            EQ_DOUBT(c1, ar1, ai1, lv1, j + 8, Pr, T);
            EQ_GRADE(c0, re0, im0, j);
            EQ_GRADE(c1, re1, im1, j + 8);
            vst1q_u8(&qc[j], vcombine_u8(vmovn_u16(c0), vmovn_u16(c1)));
        }
        for (; j + 8 <= j1; j += 8) {
            const float16x8_t re = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_r + j)), sgn));
            const float16x8_t im = vreinterpretq_f16_u16(veorq_u16(vreinterpretq_u16_f16(vld1q_f16(eq_i + j)), sgn));
            const uint16x8_t m16 = vld1q_u16(&data_m[j - B0]);
            const float16x8_t ar = vabsq_f16(re), ai = vabsq_f16(im);
            const float16x8_t hv = vmaxq_f16(ar, ai), lv = vminq_f16(ar, ai);
            const uint16x8_t in = vbicq_u16(vcleq_f16(hv, Pr), vceqq_f16(vminq_f16(re, im), Nr));
            const uint16x8_t ax = vcltq_f16(lv, vmulq_f16(hv, TAN));
            a_in = vsubq_u16(a_in, vandq_u16(in, m16));
            a_ax = vsubq_u16(a_ax, vandq_u16(ax, m16));
            uint16x8_t code = vorrq_u16(vandq_u16(vcgtq_f16(re, Z), U1), vandq_u16(vcgtq_f16(im, Z), U2));
            code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(re, Nr), vcgtq_f16(re, Pr)), U4));
            code = vorrq_u16(code, vandq_u16(vorrq_u16(vcleq_f16(im, Nr), vcgtq_f16(im, Pr)), U8));
            EQ_DOUBT(code, ar, ai, lv, j, Pr, T);
            EQ_GRADE(code, re, im, j);
            vst1_u8(&qc[j], vmovn_u16(code));
        }
    }
    const float32x4_t a_err = vaddq_f32(vcvt_f32_f16(vget_low_f16(a_err_h)),
                                        vcvt_f32_f16(vget_high_f16(a_err_h)));
    float innerf = (float)vaddvq_u16(a_in), axesf = (float)vaddvq_u16(a_ax);
    float err = calc_err ? vaddvq_f32(a_err) : 0.0f;
    const int tail = j;
    for (; j < j1; j++) {
        const float re = (float)eq_r[j] * k, im = (float)eq_i[j] * k;
        const float m = data_m[j - B0] ? 1.0f : 0.0f;
        const float ar = fabsf(re), ai = fabsf(im);
        const float hi_v = ar > ai ? ar : ai, lo_v = ar < ai ? ar : ai;
        if (hi_v <= 0.67f && (re < im ? re : im) != -0.67f) innerf += m;
        if (lo_v < 0.41421356f * hi_v) axesf += m;
        if (calc_err) {
            const float er = ar - (ar > 0.67f ? 0.894f : 0.447f);
            const float ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
            err += m * (er * er + ei * ei);
        }
        qc[j] = (uint8_t)((re > 0.0f) | ((im > 0.0f) << 1)
                  | (((re <= -0.67f) | (re > 0.67f)) << 2)
                  | (((im <= -0.67f) | (im > 0.67f)) << 3));
        if (doubt > 0.0f) {
            const float tj = doubt * (float)worse[j - B0], lr = fabsf(ar - 0.67f), li = fabsf(ai - 0.67f);
            qc[j] |= (uint8_t)((lo_v < tj ? OFDM_DOUBT_SIGN : 0) | (levels && (lr < li ? lr : li) < 2.0f * tj ? OFDM_DOUBT_LEVEL : 0));
        }
    }
    if (grade > 0.0f && tail < j1) eq_grades_f16(eq_r, eq_i, tail, j1, k, qc, worse, grade);      /* (after the tail's codes) */
    *out_inner += innerf; *out_axes += axesf;
    if (calc_err) *out_err += err;
#undef EQ_GRADE
#undef EQ_DOUBT
}

/* The decisions of a half of the symbol and what goes with them; mode: ofdm_frontend_set_doubt */
OFDM_FP16 static void eq_decide_f16(const float16_t *restrict eq_r, const float16_t *restrict eq_i, const uint16_t *restrict data_m,
                                   int j0, int j1, float k, int calc_err, uint8_t *restrict qc, const float16_t *restrict worse,
                                   float doubt, int mode, float *out_inner, float *out_axes, float *out_err) {
    const int graded = mode == 3;
    /* graded: in the same walk, so the equalizer's thread goes over the carriers once (it had some 13 % more to do) */
    eq_pass2_f16(eq_r, eq_i, data_m, j0, j1, k, calc_err, qc, worse, graded ? 0.0f : doubt, mode != 2, graded ? doubt : 0.0f,
                 out_inner, out_axes, out_err);
}
#endif


/* ---- How sure each cell is (the idea and the threshold are fpvDROID's, native/dsp/hdz/doubt.h) ----
 * The equalizer divides by the channel, so a carrier's noise is the symbol's times (mean of |h|^2) / |h|^2: in a notch
 * its cells are doubted although the symbol is clean. thr: the power under which a carrier is left out of the error. */
static void fe_carrier_noise(ofdm_frontend_t *fe, float thr) {
    float sum = 0.0f, n = 0.0f;
#if defined(__aarch64__)
    {   /* 1 / |h|^2 once, good to 1/300 */
        float inv[OFDM_EQ_NB + 7];
        const float32x4_t lim = vdupq_n_f32(thr), eps = vdupq_n_f32(1e-30f), top = vdupq_n_f32(1000.0f);
        float32x4_t s4 = vdupq_n_f32(0.0f);
        uint32x4_t n4 = vdupq_n_u32(0);
        int j = 0;
        for (; j + 4 <= OFDM_EQ_NB; j += 4) {
            const float32x4_t a2 = vaddq_f32(vld1q_f32(&fe->g_a2[j]), eps);
            const float32x4_t e = vrecpeq_f32(a2);
            const float32x4_t iv = vmulq_f32(e, vrecpsq_f32(a2, e));
            const uint32x4_t ok = vcgeq_f32(a2, lim);
            vst1q_f32(inv + j, iv);
            s4 = vaddq_f32(s4, vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(iv), ok)));
            n4 = vsubq_u32(n4, ok);
        }
        sum = vaddvq_f32(s4); n = (float)vaddvq_u32(n4);
        for (; j < OFDM_EQ_NB; j++) {
            inv[j] = 1.0f / (fe->g_a2[j] + 1e-30f);
            if (fe->g_a2[j] >= thr) { sum += inv[j]; n += 1.0f; }
        }
        const float k = n > 0.0f ? n / (sum + 1e-30f) : 0.0f;
        for (j = 0; j + 8 <= OFDM_EQ_NB; j += 8)
            vst1q_f16(&fe->eq_worse[j], vcombine_f16(vcvt_f16_f32(vminq_f32(vmulq_n_f32(vld1q_f32(inv + j), k), top)),
                                                     vcvt_f16_f32(vminq_f32(vmulq_n_f32(vld1q_f32(inv + j + 4), k), top))));
        for (; j < OFDM_EQ_NB; j++) fe->eq_worse[j] = (float16_t)(inv[j] * k > 1000.0f ? 1000.0f : inv[j] * k);
        return;
    }
#endif
    for (int j = 0; j < OFDM_EQ_NB; j++) {
        const float a2 = fe->g_a2[j], w = a2 >= thr ? 1.0f : 0.0f;
        sum += w / (a2 + 1e-30f);
        n += w;
    }
    const float k = n > 0.0f ? n / (sum + 1e-30f) : 0.0f;
    for (int j = 0; j < OFDM_EQ_NB; j++) {
        const float q = k / (fe->g_a2[j] + 1e-30f);
        fe->eq_worse[j] = (OFDM_DOUBT_T)(q > 1000.0f ? 1000.0f : q);
    }
}

/* Adds to the decisions in eq_qcode OFDM_DOUBT_SIGN / _LEVEL where the less sure sign / level bit of the cell has a
 * log-likelihood ratio under 3 (a chance of 1 in 21 or more of being wrong): |x| < 3 s2 / 2a, ||x| - 1.5 a| < 3 s2 / a,
 * a the inner level, s2 the noise per coordinate. The error to the nearest point reads low in heavy noise: corrected
 * (16QAM in white noise: exact to -16 dB, 1.18 x at -14, 1.6 x at -10, 2 x at -6). */
#if !defined(__aarch64__)
static void fe_doubts(ofdm_frontend_t *fe, const equalized_t *e) {
    float ev = e->err / (fe->eq_n_all + 1e-30f);
    if (ev > 0.02f) ev *= 1.0f + 11.0f * (ev - 0.02f);
    const float t = 1.678f * ev;
    for (int half = 0; half < 2; half++) {
        const int j1 = half ? END_BIN : MID_BIN;
        const float ak = fabsf(e->scale[half]);
        for (int j = half ? MID_BIN : B0; j < j1; j++) {
            const float ar = fabsf(fe->eq[j].re) * ak, ai = fabsf(fe->eq[j].im) * ak, tj = t * fe->eq_worse[j - B0];
            const float lr = fabsf(ar - 0.67f), li = fabsf(ai - 0.67f);
            fe->eq_qcode[j] |= (uint8_t)(((ar < ai ? ar : ai) < tj ? OFDM_DOUBT_SIGN : 0) | ((lr < li ? lr : li) < 2.0f * tj ? OFDM_DOUBT_LEVEL : 0));
        }
    }
}
#endif

/* The squared correlations of the symbol in eq_r/eq_i (fe->eq), whose mean power is pw, with the two sequences, each
 * from 0 to 1; whatever the symbol's phase is taken for. From every other 64 carriers: half the time for 3 of some 25 dB */
#if defined(__aarch64__)
OFDM_FP16 static void fe_seq(const ofdm_frontend_t *fe, float pw, float out[2]) {
    float32x4_t s[4] = { vdupq_n_f32(0.0f), vdupq_n_f32(0.0f), vdupq_n_f32(0.0f), vdupq_n_f32(0.0f) };
    const uint16_t *const zr = (const uint16_t *)&fe->eq_r[B0], *const zi = (const uint16_t *)&fe->eq_i[B0];
    for (int jb = 0; jb + 8 <= OFDM_EQ_NB; jb += 128) {
        const int je = jb + 64;
        float16x8_t a0 = vdupq_n_f16((float16_t)0.0f), a1 = a0, a2 = a0, a3 = a0;
        for (int j = jb; j + 8 <= je; j += 8) {
            const uint16x8_t m = vld1q_u16(&fe->eq_data_m[j]), g0 = vld1q_u16(&g_lay.seq_sg[0][j]), g1 = vld1q_u16(&g_lay.seq_sg[1][j]);
            const uint16x8_t r = vandq_u16(vld1q_u16(zr + j), m), q = vandq_u16(vld1q_u16(zi + j), m);
            a0 = vaddq_f16(a0, vreinterpretq_f16_u16(veorq_u16(r, g0)));
            a1 = vaddq_f16(a1, vreinterpretq_f16_u16(veorq_u16(q, g0)));
            a2 = vaddq_f16(a2, vreinterpretq_f16_u16(veorq_u16(r, g1)));
            a3 = vaddq_f16(a3, vreinterpretq_f16_u16(veorq_u16(q, g1)));
        }
        s[0] = vaddq_f32(s[0], vaddq_f32(vcvt_f32_f16(vget_low_f16(a0)), vcvt_f32_f16(vget_high_f16(a0))));
        s[1] = vaddq_f32(s[1], vaddq_f32(vcvt_f32_f16(vget_low_f16(a1)), vcvt_f32_f16(vget_high_f16(a1))));
        s[2] = vaddq_f32(s[2], vaddq_f32(vcvt_f32_f16(vget_low_f16(a2)), vcvt_f32_f16(vget_high_f16(a2))));
        s[3] = vaddq_f32(s[3], vaddq_f32(vcvt_f32_f16(vget_low_f16(a3)), vcvt_f32_f16(vget_high_f16(a3))));
    }
    const float n = 0.5f * fe->eq_n_all, k = 1.0f / (n * n * pw + 1e-30f);
    for (int q = 0; q < 2; q++) {
        const float r = vaddvq_f32(s[2 * q]), i = vaddvq_f32(s[2 * q + 1]);
        out[q] = (r * r + i * i) * k;
    }
}
#else
static void fe_seq(const ofdm_frontend_t *fe, float pw, float out[2]) {
    for (int q = 0; q < 2; q++) {
        float r = 0.0f, i = 0.0f;
        for (int j = 0; j < OFDM_EQ_NB; j++) {
            if (j & 64) continue;
            const float w = (SEQ_NEG[q][j >> 5] >> (j & 31)) & 1u ? -fe->eq_data_w[j] : fe->eq_data_w[j];
            r += w * fe->eq[B0 + j].re; i += w * fe->eq[B0 + j].im;
        }
        out[q] = (r * r + i * i) / (0.25f * fe->eq_n_all * fe->eq_n_all * pw + 1e-30f);
    }
}
#endif

/* (with few carriers left beside the notches chance alone comes higher: never over once in e^18 symbols) */
static inline int seq_match(const ofdm_frontend_t *fe, float v) {
    return v >= SEQ_MATCH && v * fe->eq_n_all >= 36.0f;
}

static equalized_t fe_equalize_symbol(ofdm_frontend_t *fe, uint64_t s, const eq_in_t *then,
                                      const float *h2r, const float *h2i, const float *cnt, float dc, int calc_err) {
    /* the doubts follow the channel's notches, so they need the carriers' weights more often */
    const uint64_t came = s + (uint64_t)fe->look + 1u;      /* (symbols in the sums: whole blocks of the pilots' when fresh) */
    const int weigh = !fe->gain_ok || (came % (fe->doubt == 1 ? 8 : WEIGH_EVERY) == 0), fresh = weigh || (came % GAIN_EVERY == 0), first = !fe->gain_ok;
    fe->gain_ok = 1;
    const uint64_t fit0 = fresh ? fe_mono_us() : 0u;
    if (fresh) {
        float late;
        const uint8_t lo = fe->chan_hi;
        fe->chan_hi = fe->chan_lo;
        fe->chan_lo = lo;
        fe->chan_s = (int64_t)s;
        fe->chan_leap = (int64_t)s - 1;
        ofdm_carriers_t *const c = &fe->chan[fe->chan_hi];
        const int64_t end = (int64_t)s + GAIN_EVERY;
        const uint32_t was = fe->chan_piece;
        uint32_t is = fe->strange < STRANGE_MAX ? ofdm_known_piece(&fe->known, end) : 0u;
        if (is) {
            if (is != was && !first) {
                int64_t leap = fe->known.start[is & 7u];
                leap = leap < (int64_t)s ? (int64_t)s : leap > end ? end : leap;
                if (was && leap > (int64_t)s) ofdm_known_gain(&fe->known, leap, was, dc, fe->noise, fe->g_amp, &fe->chan[fe->chan_old], NULL);
                else fe->chan[fe->chan_old] = fe->chan[lo];
                ofdm_known_gain(&fe->known, leap, is, dc, fe->noise, fe->g_amp, &fe->chan[fe->chan_new], NULL);
                fe->chan_leap = leap;
            }
            late = ofdm_known_gain(&fe->known, end, is, dc, fe->noise, fe->g_amp, c, weigh ? fe->g_a2 : NULL);
            const int fits = fe->known.agree >= AGREE_MIN;
            if (fits) fe->strange = fe->strange > 0 ? 0 : fe->strange > -STRANGE_TRUST ? fe->strange - 1 : -STRANGE_TRUST;
            else if (then->good) fe->strange += fe->strange < 0 ? STRANGE_TRUST / 4 : 1;
            if (!fits && fe->strange >= 0) is = 0;
        }
        fe->chan_piece = is;
        if (!is) {
            fe->chan_leap = (int64_t)s - 1;
            float pr[24], pi[24];
            const float inv_n = 1.0f / (float)(fe->eq_sym_in < (uint64_t)fe->avg ? fe->eq_sym_in : (uint64_t)fe->avg);     /* (only its size is off within a block) */
            for (int i = 0; i < 24; i++) { pr[i] = fe->pil_sum_r[i] * inv_n; pi[i] = fe->pil_sum_i[i] * inv_n; }
            late = ofdm_channel_gain(h2r, h2i, cnt, pr, pi, weigh || came % SIGN_EVERY == 0, &fe->turn_sure, dc, fe->noise,
                                     fe->g_amp, fe->g_ur, fe->g_ui, c, weigh ? fe->g_a2 : NULL);
        }
        if (first) fe->chan[lo] = *c;
        __atomic_store_n(&fe->late_q8, (int32_t)(late * 256.0f), __ATOMIC_RELAXED);
        float p = 0.0f;
        for (int n = 0; n < 112; n++) p += fe->g_amp[n] * fe->g_amp[n];
        p /= 112.0f;
        if (weigh) {        /* the channel's size at the 17 comb carriers around DC, against its mean: a notch shows */
            const int c = (int)lroundf((dc + 444.0f) / 8.0f);
            if (c >= 8 && c <= 103 && p > 0.0f) {
                for (int i = -8; i <= 8; i++) fe->dg.prof_sum[i + 8] += fe->g_amp[c + i] * fe->g_amp[c + i] / p;
                fe->dg.prof_n++;
            }
            fe->dg.dc_at = dc;
        }
        fe->signal = fe->signal <= 0.0f ? p : fe->signal + (p - fe->signal) * (1.0f / 64.0f);

        float sa2 = 0.0f;
        for (int n = 16; n < 96; n++) sa2 += fe->g_amp[n] * fe->g_amp[n];
        const float thr = 0.12f * (sa2 / 80.0f);
#if defined(__aarch64__)
        int j = 0;
        if (weigh) {
        const float32x4_t thr_v = vdupq_n_f32(thr);
        const uint16x8_t one16 = vdupq_n_u16(1);
        uint16x8_t ns_u = vdupq_n_u16(0), na_u = vdupq_n_u16(0);
        for (; j + 8 <= OFDM_EQ_NB; j += 8) {
            const uint32x4_t c0 = vcgeq_f32(vld1q_f32(&fe->g_a2[j]), thr_v);
            const uint32x4_t c1 = vcgeq_f32(vld1q_f32(&fe->g_a2[j + 4]), thr_v);
            const uint16x8_t m16 = vcombine_u16(vmovn_u32(c0), vmovn_u32(c1));
            const uint16x8_t sm = vandq_u16(vld1q_u16(&g_lay.scale_m[j]), m16);
            const uint16x8_t dm = vandq_u16(vld1q_u16(&g_lay.all_data_m[B0 + j]), m16);
            vst1q_u16(&fe->eq_scale_m[j], sm);
            vst1q_u16(&fe->eq_data_m[j], dm);
            ns_u = vaddq_u16(ns_u, vandq_u16(sm, one16));
            na_u = vaddq_u16(na_u, vandq_u16(dm, one16));
        }
        float ns = (float)vaddvq_u16(ns_u), na = (float)vaddvq_u16(na_u);
        for (; j < OFDM_EQ_NB; j++) {
            const uint16_t ok = (fe->g_a2[j] >= thr) ? 0xffffu : 0u;
            const uint16_t sm = g_lay.scale_m[j] & ok;
            const uint16_t dm = g_lay.all_data_m[B0 + j] & ok;
            fe->eq_scale_m[j] = sm;
            fe->eq_data_m[j]  = dm;
            if (sm) ns += 1.0f;
            if (dm) na += 1.0f;
        }
        if (na < 100.0f || ns < 50.0f) {
            memcpy(fe->eq_scale_m, g_lay.scale_m, sizeof fe->eq_scale_m);
            memcpy(fe->eq_data_m, &g_lay.all_data_m[B0], sizeof fe->eq_data_m);
            ns = (float)g_lay.n_scale;
            na = (float)g_lay.n_all_data;
        }
        fe->eq_n_scale = ns;
        fe->eq_n_all   = na;
        for (int i = 0; i < 24; i++) fe->pil_w[i] = fe->g_a2[g_lay.pil[i] - B0] * (float)OFDM_PILOT_SIGNS[i];
        }
#else
        if (weigh) {
        float ns = 0.0f, na = 0.0f;
        for (int j = 0; j < OFDM_EQ_NB; j++) {
            const float w = (fe->g_a2[j] >= thr) ? 1.0f : 0.0f;
            const float sw = g_lay.scale_f[B0 + j] * w;
            const float dw = g_lay.all_data_f[B0 + j] * w;
            fe->eq_scale_w[j] = sw;
            fe->eq_data_w[j]  = dw;
            ns += sw;
            na += dw;
        }
        if (na < 100.0f || ns < 50.0f) {
            for (int j = 0; j < OFDM_EQ_NB; j++) {
                fe->eq_scale_w[j] = g_lay.scale_f[B0 + j];
                fe->eq_data_w[j]  = g_lay.all_data_f[B0 + j];
            }
            ns = (float)g_lay.n_scale;
            na = (float)g_lay.n_all_data;
        }
        fe->eq_n_scale = ns;
        fe->eq_n_all   = na;
        for (int i = 0; i < 24; i++) fe->pil_w[i] = fe->g_a2[g_lay.pil[i] - B0] * (float)OFDM_PILOT_SIGNS[i];
        }
#endif
        if (fe->doubt && weigh) fe_carrier_noise(fe, thr);
        __atomic_fetch_add(&fe->fit_us, fe_mono_us() - fit0, __ATOMIC_RELAXED);
    }

    {
        const int64_t at = (int64_t)s, end = fe->chan_s + GAIN_EVERY, leap = fe->chan_leap;
        int a = fe->chan_lo, b = fe->chan_hi;
        int64_t from = fe->chan_s, to = end;
        if (leap >= from) {
            if (at < leap) { b = fe->chan_old; to = leap; } else { a = fe->chan_new; from = leap; }
        }
        /* (in a slow channel the gains of the middle of 4 or 2 symbols do for them all) */
        const int hold = fe->known.turn2 < 0.004f ? 4 : fe->known.turn2 < 0.03f ? 2 : 1;
        if (fresh || at == leap || (at - from) % hold == 0) {
            const int64_t next = at + hold - (at - from) % hold, till = next < to ? next : to;
            ofdm_gains_between(&fe->chan[a], &fe->chan[b], (float)(at + till - 2 * from) / (float)(2 * (to - from)), fe->g_re, fe->g_im);
        }
    }
    float pw = 0.0f;
#if defined(__aarch64__)
    pw = eq_pass1_f16(then->br, then->bi, fe->g_re, fe->g_im, fe->eq_scale_m, &fe->eq_r[B0], &fe->eq_i[B0]);
#else
    const float *x = (const float *)then->band;
    float *o = (float *)&fe->eq[B0];
    const float *sf = fe->eq_scale_w;
    for (int j = 0; j < OFDM_EQ_NB; j++) {
        float a = x[2 * j], b = x[2 * j + 1];
        float re = a * fe->g_re[j] - b * fe->g_im[j];
        float im = a * fe->g_im[j] + b * fe->g_re[j];
        o[2 * j] = re; o[2 * j + 1] = im;
        pw += sf[j] * (re * re + im * im);
    }
#endif

    /* the data link's carriers, each weighed by its channel's power (against the slow mean): its Viterbi decoder then
     * goes by the symbols and carriers that came in well and takes a notch's noise for what it is worth */
    ofdm_cf_t dl[3];
    for (int i = 0; i < 3; i++) {
        const int at = BIN(-9 - i) - B0;
        const ofdm_cf_t v = in_band_at(then, at);
        const float hr = (float)fe->g_re[at], hi = (float)fe->g_im[at];
        float w = 1.0f / ((hr * hr + hi * hi) * fe->signal + 1e-6f);
        if (w > 8.0f) w = 8.0f;
        dl[i].re = (v.re * hr - v.im * hi) * w;
        dl[i].im = (v.re * hi + v.im * hr) * w;
    }

    pw /= fe->eq_n_scale;
    fe->pow_avg = (s == 0) ? (double)pw : fe->pow_avg + ((double)pw - fe->pow_avg) / 64.0;

    /* the symbol's sign from all its continual pilots, each by its channel's power (the halves and every run of
     * carriers between notches have one sign already: ofdm_channel_gain) */
    float sgn = 0.0f;
    for (int i = 0; i < 24; i++) {
#if defined(__aarch64__)
        sgn += fe->pil_w[i] * (float)fe->eq_r[g_lay.pil[i]];
#else
        sgn += fe->pil_w[i] * fe->eq[g_lay.pil[i]].re;
#endif
    }
    float sc[2];
    float size = (float)(1.0 / sqrt(fe->pow_avg + 1e-30));
    if (then->good && fe->noise < 0.01f * fe->signal && fe->doubt_ev < 0.015f) fe->size_avg += (size - fe->size_avg) * (1.0f / 4096.0f);
    if (fe->strange < STRANGE_MAX && fabsf(fe->size_avg - COMB_SIZE) < 0.08f) size = COMB_SIZE;
    sc[0] = sc[1] = copysignf(size, sgn);

    ofdm_cf_t dlc[3];
    for (int i = 0; i < 3; i++) { dlc[i].re = dl[i].re * sc[0]; dlc[i].im = dl[i].im * sc[0]; }
    ofdm_datalink_push(&fe->dl, dlc);

    /* the inner points, re and im in (-0.67, 0.67], are the larger of |re| and |im| up to 0.67 but for a part at -0.67
     * itself: the same count from what `axes` needs anyway */
    float innerf = 0.0f, err = 0.0f, axesf = 0.0f;
#if defined(__aarch64__)
    /* the doubts go by the error of the last symbol it was counted for: at most three ago */
    const float doubt = fe->doubt && fe->doubt_ev > 0.0f ? 1.678f * fe->doubt_ev : 0.0f;
    const int graded = fe->doubt == 3;
#endif
    float t_own = 0.67f * size * sqrtf(pw);
    for (int half = 0; half < 2; half++) {
        float k = sc[half];
        int j0 = half ? MID_BIN : B0, j1 = half ? END_BIN : MID_BIN;
#if defined(__aarch64__)
        eq_decide_f16(fe->eq_r, fe->eq_i, fe->eq_data_m, j0, j1, k, calc_err, fe->eq_qcode, fe->eq_worse, doubt, fe->doubt, &innerf, &axesf, &err);
#else
        (void)calc_err;
        const float *z = (const float *)fe->eq;
        for (int j = j0; j < j1; j++) {
            float re = z[2 * j] * k, im = z[2 * j + 1] * k;
            float m = fe->eq_data_w[j - B0];
            float ar = fabsf(re), ai = fabsf(im);
            float hi_v = ar > ai ? ar : ai, lo_v = ar < ai ? ar : ai;
            if (hi_v <= 0.67f && (re < im ? re : im) != -0.67f) innerf += m;
            if (lo_v < 0.41421356f * hi_v) axesf += m;
            float er = ar - (ar > 0.67f ? 0.894f : 0.447f);
            float ei = ai - (ai > 0.67f ? 0.894f : 0.447f);
            err += m * (er * er + ei * ei);
            fe->eq_qcode[j] = (uint8_t)((re > 0.0f) | ((im > 0.0f) << 1)
                              | (((re <= -0.67f) | (re > 0.67f)) << 2)
                              | (((im <= -0.67f) | (im > 0.67f)) << 3));
        }
#endif
    }
    float nf = fe->eq_n_all;
    if (calc_err) {     /* (reads low in heavy noise: see fe_doubts) */
        const float ev = err / (nf + 1e-30f);
        fe->doubt_ev = ev > 0.02f ? ev * (1.0f + 11.0f * (ev - 0.02f)) : ev;
    }
    equalized_t res = { { sc[0], sc[1] }, err, { innerf / nf, 2.0f * axesf / nf - 1.0f }, { 0.0f, 0.0f }, t_own };
    if (fe->seq_on && res.shares.axes > SEQ_AXES) fe_seq(fe, pw, res.seq);
    return res;
}

/* The share of the cells every phase carries on the inner points by the symbol's own power, of the symbol
 * fe_equalize_symbol has just left in fe->eq (sk_picture_cells' own(), for few symbols) */
typedef struct { const ofdm_frontend_t *fe; const equalized_t *e; } own_arg_t;

#if defined(__aarch64__)
OFDM_FP16 static float fe_own_share(const void *arg) {
    const own_arg_t *oa = (const own_arg_t *)arg;
    uint16x8_t acc = vdupq_n_u16(0);
    int tail_n = 0;
    for (int half = 0; half < 2; half++) {
        const float kf = oa->e->scale[half], ak = fabsf(kf);
        const float16x8_t thr = vdupq_n_f16((float16_t)(ak > 0.0f ? oa->e->t_own / ak : 65504.0f));
        int j = half ? MID_BIN : B0;
        const int j1 = half ? END_BIN : MID_BIN;
        for (; j + 8 <= j1; j += 8) {
            const float16x8_t ar = vabsq_f16(vld1q_f16(&oa->fe->eq_r[j]));
            const float16x8_t ai = vabsq_f16(vld1q_f16(&oa->fe->eq_i[j]));
            const uint16x8_t le = vcleq_f16(vmaxq_f16(ar, ai), thr);
            acc = vsubq_u16(acc, vandq_u16(le, vld1q_u16(&g_lay.all_data_m[j])));
        }
        for (; j < j1; j++) {
            const float ar = fabsf((float)oa->fe->eq_r[j] * kf), ai = fabsf((float)oa->fe->eq_i[j] * kf);
            tail_n += ((ar > ai ? ar : ai) <= oa->e->t_own) & g_lay.all_data[j];
        }
    }
    return (float)((int)vaddvq_u16(acc) + tail_n) / (float)g_lay.n_all_data;
}
#else
static float fe_own_share(const void *arg) {
    const own_arg_t *oa = (const own_arg_t *)arg;
    int n = 0;
    for (int half = 0; half < 2; half++) {
        const float k = oa->e->scale[half];
        for (int j = half ? MID_BIN : B0; j < (half ? END_BIN : MID_BIN); j++) {
            const float *z = (const float *)oa->fe->eq;
            const float ar = fabsf(z[2 * j] * k), ai = fabsf(z[2 * j + 1] * k);
            n += ((ar > ai ? ar : ai) <= oa->e->t_own) & g_lay.all_data[j];
        }
    }
    return (float)n / (float)g_lay.n_all_data;
}
#endif

static void fe_mode_changed(ofdm_frontend_t *fe) {
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    fe->cycle = (1u << m->long_every) - 1u;
    fe->shown_mode = m;
    ps_mode(&fe->picture, m);
}

static void fe_take_cells(ofdm_frontend_t *fe, int ph) {
    const uint16_t *at = g_lay.cell[ph];
    const uint8_t *gxc = g_lay.gx_cell[ph];
    const uint8_t *qc = fe->eq_qcode;
    size_t max_stream = ofdm_mode_stream(vm_mode(&fe->vtx_mode));
    size_t avail = max_stream > fe->n_cells ? max_stream - fe->n_cells : 0;
    size_t n = (size_t)g_lay.n_cell[ph] < avail ? (size_t)g_lay.n_cell[ph] : avail;
    uint8_t *restrict dst = fe->cells + fe->n_cells;   /* a local: byte stores through fe made it reload fe->cells */
    size_t i = 0;
#if defined(__aarch64__)
    const int n_blks = g_lay.cell_blks[ph];
    for (int b = 0; (size_t)(b * 16 + 16) <= n && b < n_blks; b++, i += 16u) {
        const uint8_t w = g_lay.cell_wide[ph][b];
        const size_t base = g_lay.cell_base[ph][b];
        if (w == 0) {
            const uint8x16x2_t tbl2 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16) } };
            const uint8x16_t v = vqtbl2q_u8(tbl2, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else if (w == 1) {
            const uint8x16x4_t tbl4 = { { vld1q_u8(qc + base), vld1q_u8(qc + base + 16),
                                          vld1q_u8(qc + base + 32), vld1q_u8(qc + base + 48) } };
            const uint8x16_t v = vqtbl4q_u8(tbl4, vld1q_u8(g_lay.cell_idx[ph][b]));
            vst1q_u8(dst + i, veorq_u8(v, vld1q_u8(gxc + i)));
        } else {
            for (size_t k = 0; k < 16u; k++) dst[i + k] = qc[at[i + k]] ^ gxc[i + k];
        }
    }
#endif
    for (; i + 4 <= n; i += 4) {
        dst[i]     = qc[at[i]]     ^ gxc[i];
        dst[i + 1] = qc[at[i + 1]] ^ gxc[i + 1];
        dst[i + 2] = qc[at[i + 2]] ^ gxc[i + 2];
        dst[i + 3] = qc[at[i + 3]] ^ gxc[i + 3];
    }
    for (; i < n; i++) dst[i] = qc[at[i]] ^ gxc[i];
    fe->n_cells += n;
}

/* Whether symbol k of the frame brings picture cells. One judged wrongly moves every later cell of the picture by a
 * symbol: coloured noise from there down. */
static int fe_takes(ofdm_frontend_t *fe, uint64_t s, int k, int ph, const equalized_t *e, place_t at) {
    /* (Guessing which symbol carries no cells from its loudness and points worked on a simulated transmitter and broke
     * every picture of a real one: an Air65's, recorded 2026-12-19.) */
    (void)k; (void)ph;
    /* (points clearly on the axes are no cells either, whatever their signs: the sequences are known from one transmitter) */
    if (fe->seq_left > 0) {
        if (seq_match(fe, e->seq[SEQ_FILL]) || e->shares.axes > 0.7f) return 0;
        /* (a mode with a long header: what comes before the picture may be of neither kind, see vm_symbol) */
        if (at != PLACE_BEFORE || fe->picture.run > 1 || vm_mode(&fe->vtx_mode)->picture_from <= MR_SHORT_TO) return 1;
    }
    return sk_picture_cells(&fe->kinds, s, e->shares, at, fe_own_share, &(own_arg_t){ fe, e });
}

static void fe_start_frame(ofdm_frontend_t *fe, uint64_t s, int picture) {
    fe->special_run = picture ? 0 : fe->special_run + 1;
    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    int le = m->long_every, cyc = ofdm_mode_cycle(m);
    uint64_t start = s >= 15 ? s - 15 : 0;
    int seen = (fe->special_run == 13 && s >= 15), sync = 0;
    if (fe->seq_left > 0) {       /* 12 symbols after the sync, however many of those were read */
        sync = s >= 15 && fe->sync_at == s - 11u;
        seen = sync;
    }
    uint64_t gap = fe->have_start ? start - fe->frame_start : 0;
    int long_hdr = (fe->vtx_mode.said == m && m->picture_from > MR_SHORT_TO);
    uint64_t own_span = long_hdr ? (uint64_t)(m->frame - (m->picture_from - 16)) : (uint64_t)OFDM_HEADER_SPAN;
    if (seen && fe->have_start && gap < own_span) {
        if (gap == 1 && fe->in_frame && fe->frame_sched) { fe->frame_sched = 0; fe->fly = 0; }
        return;
    }
    int fits = whole_frames_band(gap, fe->band);
    int moved = 0;
    if (seen && !sync && fe->rhythm && !fits && gap < 64ULL * (uint64_t)cyc) {
        if (late_header(m, gap)) {
            seen = 0;
        } else {
            seen = moved = (fe->have_odd && whole_frames_band(start - fe->odd_start, fe->band));
            fe->have_odd = 1; fe->odd_start = start;
        }
    }
    int known = (fe->cycle & (fe->cycle - 1u)) == 0u;
    int due = !seen && known && fe->vtx_mode.agreed && fe->fly < FLY_MAX
              && s == fe->frame_start + (uint64_t)m->frame + (uint64_t)(fe->cycle == (1u << (le - 1))) + 15u;
    if (!seen && !due) return;

    if (vm_frame_begins(&fe->vtx_mode, seen, gap)) {
        fe_mode_changed(fe);
    } else {
        frames_in_t fi = frames_in(m, gap);
        unsigned next = 0;
        for (int c = 0; c < le; c++)
            if (((fe->cycle >> c) & 1u) && (c + fi.n) / le == fi.longs)
                next |= 1u << ((c + fi.n) % le);
        fe->cycle = (fe->have_start && gap < 64ULL * (uint64_t)cyc && next) ? next : ((1u << le) - 1u);
    }
    fe->have_odd = 0;
    if (!due) fe->rhythm = fits || moved;
    fe->fly = !due ? 0 : fe->away >= AWAY_SYMS ? fe->fly : fe->fly + 1;     /* (the tracker limits a fade) */
    fe->frame_sched = due;
    fe->frame_syms = fe->frame_bad = fe->frame_noise = fe->frame_skips = 0;
    fe->picture.run = 0;
    fe->picture.header = seen;
    if (fe->in_frame) { fe->dropped++; fe->dg.d_overlap++; }
    fe->in_frame = 1;
    fe->have_start = 1;
    fe->frame_start = start;
    fe->n_cells = 0;
    fe->rows_emitted = 0;
    if (fe->on_row) fe->on_row(fe->row_ctx, -1, NULL, 0, vm_mode(&fe->vtx_mode));   /* begins; the one before is over */
}

static void fe_rotate_in(ofdm_frontend_t *fe, uint64_t slot) {
    eq_in_t *in = &fe->own[slot % fe->n_own];
    const int lo = OFDM_N / 2 - B0;
#if defined(__aarch64__)
    float16_t lo_r[448], lo_i[448];
    memcpy(lo_r, in->br, (size_t)(OFDM_EQ_NB - lo) * sizeof(float16_t));
    memcpy(lo_i, in->bi, (size_t)(OFDM_EQ_NB - lo) * sizeof(float16_t));
    float bp = turn_to_ramp_f16(&in->br[OFDM_N - lo], &in->bi[OFDM_N - lo], in->br, in->bi, lo, in->A + in->B * B0, in->B);
    bp += turn_to_ramp_f16(lo_r, lo_i, in->br + lo, in->bi + lo, OFDM_EQ_NB - lo, in->A + in->B * (B0 + lo), in->B);
#else
    float *o = (float *)in->band;
    ofdm_ramp(fe->rot_cr, fe->rot_ci, OFDM_EQ_NB, in->A + in->B * B0, in->B);
    turn_to(&in->tr[OFDM_N - lo], &in->ti[OFDM_N - lo], fe->rot_cr, fe->rot_ci, o, lo);
    turn_to(in->tr, in->ti, &fe->rot_cr[lo], &fe->rot_ci[lo], o + 2 * lo, OFDM_EQ_NB - lo);
    float bp = 0.0f;
    for (int bfi = 0; bfi < 2 * OFDM_EQ_NB; bfi++) bp += o[bfi] * o[bfi];
#endif
    float pw = 0.0f;
    for (int i = 0; i < g_lay.n_hole; i++) {
        const ofdm_cf_t v = in_band_at(in, BIN(g_lay.hole[i]) - B0);
        pw += v.re * v.re + v.im * v.im;
    }
    in->bp = bp;
    in->hole_pw = pw / (float)g_lay.n_hole;
}

static void fe_equalize_in(ofdm_frontend_t *fe, uint64_t slot) {
    eq_in_t *in = &fe->own[slot % fe->n_own];
    ofdm_frame_cb_t on_frame = fe->on_frame;
    void *ctx = fe->on_ctx;
    const float bp = in->bp;
    {
        const float pw = in->hole_pw;
        fe->noise = fe->noise < 0.0f ? pw : fe->noise + (pw - fe->noise) * (1.0f / 64.0f);
    }
    const uint64_t sym_in = fe->eq_sym_in;
    ofdm_cf_t *sq = &fe->sq[(size_t)(sym_in % (uint64_t)fe->avg) * 28u];
    if (sym_in >= (uint64_t)fe->avg) {
        const int ph_old = fe->win_ph[sym_in % (uint64_t)fe->avg];
        for (int n = ph_old; n < 112; n += 4) {
            fe->h2_sum_r[n] -= sq[n / 4].re;
            fe->h2_sum_i[n] -= sq[n / 4].im;
            fe->h2_cnt[n]--;
        }
    }
    /* a gap of nearly whole symbols leaves the window in place but the pilots' place in the cycle wrong: the votes took
     * 1100 symbols (2.6 pictures, all garbage) to change. While the points cannot be read, every third symbol votes, and
     * the votes are forgotten in a few. */
    const int stuck = fe->seq_on && fe->unread >= UNREAD_LIM;
    const int ask = (sym_in < 64u || sym_in % 32u == 0u || (stuck && sym_in % 3u == 0u));
    float next = 0.0f;
    int meas = 0;
    float best = -1.0f;
    for (int b = 0; ask && b < 4; b++) {
        float pw[28];
        for (int n = 0; n < 28; n++) {
            const ofdm_cf_t v = in_band_at(in, g_lay.comb[b + 4 * n] - B0);
            pw[n] = v.re * v.re + v.im * v.im;
        }
        const float med = select_kth(pw, 28, 13) + select_kth(pw, 28, 14);
        if (med > best) { next = best; best = med; meas = b; } else if (med > next) next = med;
    }
    const int off = (int)(((uint64_t)meas + sym_in) % 4u);
    if (in->good && ask && (!stuck || best > STUCK_SURE * next))        /* (in a fade they say nothing) */
        for (int o = 0; o < 4; o++) fe->ph_votes[o] = fe->ph_votes[o] * (stuck ? 0.75f : 0.98f) + (o == off ? 1.0f : 0.0f);
    int best_off = 0;
    for (int o = 1; o < 4; o++) if (fe->ph_votes[o] > fe->ph_votes[best_off]) best_off = o;
    const int ph_cur = (((best_off - (int)(sym_in % 4u)) % 4) + 4) % 4;
    fe->win_ph[sym_in % (uint64_t)fe->avg] = (uint8_t)ph_cur;
    {
        float x[2][28];
        for (int i = 0; i < 28; i++) {
            const ofdm_cf_t v = in_band_at(in, g_lay.comb[ph_cur + 4 * i] - B0);
            x[0][i] = v.re; x[1][i] = v.im;
        }
        ofdm_known_push(&fe->known, (const float (*)[28])x, ph_cur, fe->noise);
    }
    for (int n = ph_cur; n < 112; n += 4) {
        const ofdm_cf_t v = in_band_at(in, g_lay.comb[n] - B0);
        const ofdm_cf_t sqv = { v.re * v.re - v.im * v.im, 2.0f * v.re * v.im };
        sq[n / 4] = sqv;
        fe->h2_sum_r[n] += sqv.re;
        fe->h2_sum_i[n] += sqv.im;
        fe->h2_cnt[n]++;
    }
    {   /* the continual pilots' sums over the window, in blocks of GAIN_EVERY symbols (the gains are taken once a block) */
        const int blocks = fe->avg / GAIN_EVERY > 0 ? fe->avg / GAIN_EVERY : 1;
        float *restrict const pb = &fe->pil_win[(size_t)((sym_in / GAIN_EVERY) % (uint64_t)blocks) * 48u];
        if (sym_in % GAIN_EVERY == 0u) {
            for (int i = 0; i < 24; i++) {
                if (sym_in >= (uint64_t)blocks * GAIN_EVERY) { fe->pil_sum_r[i] -= pb[i]; fe->pil_sum_i[i] -= pb[24 + i]; }
                pb[i] = pb[24 + i] = 0.0f;
            }
        }
#if defined(__aarch64__)
        float16_t vr[24], vi[24];
        for (int i = 0; i < 24; i++) { const int at = g_lay.pil[i] - B0; vr[i] = in->br[at]; vi[i] = in->bi[at]; }
        for (int i = 0; i < 24; i += 4) {
            const float32x4_t sg = vld1q_f32(&fe->pil_sg[i]);
            const float32x4_t a = vmulq_f32(vcvt_f32_f16(vld1_f16(vr + i)), sg), b = vmulq_f32(vcvt_f32_f16(vld1_f16(vi + i)), sg);
            vst1q_f32(pb + i, vaddq_f32(vld1q_f32(pb + i), a));
            vst1q_f32(pb + 24 + i, vaddq_f32(vld1q_f32(pb + 24 + i), b));
            vst1q_f32(fe->pil_sum_r + i, vaddq_f32(vld1q_f32(fe->pil_sum_r + i), a));
            vst1q_f32(fe->pil_sum_i + i, vaddq_f32(vld1q_f32(fe->pil_sum_i + i), b));
        }
#else
        for (int i = 0; i < 24; i++) {
            const ofdm_cf_t v = in_band_at(in, g_lay.pil[i] - B0);
            const float a = v.re * (float)OFDM_PILOT_SIGNS[i], b = v.im * (float)OFDM_PILOT_SIGNS[i];
            pb[i] += a; pb[24 + i] += b;
            fe->pil_sum_r[i] += a; fe->pil_sum_i[i] += b;
        }
#endif
    }
    fe->eq_sym_in++;

    sk_came(&fe->kinds, in->sym, bp);
    if (in->sym < (uint64_t)fe->look) return;
    uint64_t s = in->sym - (uint64_t)fe->look;
    const eq_in_t *then = &fe->own[(slot - (uint64_t)fe->look) % fe->n_own];
    if (then->sym != s || then->epoch != in->epoch) return;
    fe->row_us = then->came_us;
    {   /* the next symbol to equalize was stored `look` symbols ago and has left the cache since: fetch it now, while
         * this one runs (on the goggles the equalizer otherwise waited on memory) */
        const char *nx = (const char *)&fe->own[(slot + 1u - (uint64_t)fe->look) % fe->n_own];
#if defined(__aarch64__)
        const size_t pf_lim = (size_t)OFDM_EQ_NB * sizeof(float16_t);
        for (size_t o = 0; o < pf_lim; o += 64) {
            __builtin_prefetch(nx + offsetof(eq_in_t, br) + o);
            __builtin_prefetch(nx + offsetof(eq_in_t, bi) + o);
        }
#else
        for (size_t o = 0; o < sizeof(in->band); o += 64)
            __builtin_prefetch(nx + offsetof(eq_in_t, band) + o);
#endif
    }

    if (!fe->gain_ok || ((sym_in + 1u) % GAIN_EVERY == 0)) {
        memcpy(fe->eq_h2r, fe->h2_sum_r, sizeof fe->eq_h2r);
        memcpy(fe->eq_h2i, fe->h2_sum_i, sizeof fe->eq_h2i);
        for (int n = 0; n < OFDM_EQ_NC; n++) fe->eq_cnt[n] = (float)fe->h2_cnt[n];
    }
    const int all_err = fe->frame_sched, calc_err = all_err || ((s & 3u) == 0u);
    equalized_t e = fe_equalize_symbol(fe, s, then, fe->eq_h2r, fe->eq_h2i, fe->eq_cnt, in->dc, calc_err);
    const int ph = fe->win_ph[s % (uint64_t)fe->avg];

    int unread = sk_neither(e.shares);
    fe->unread = (s >= fe->unread_from && unread) ? fe->unread + 1 : 0;
    if (fe->unread % UNREAD_EVERY == UNREAD_LIM) __atomic_fetch_add(&fe->prefix_asks, 1u, __ATOMIC_RELAXED);
    if (fe->eq_move) {
        fe->read_run = unread ? 0 : fe->read_run + 1;
        if (fe->read_run == UNREAD_LIM) { __atomic_store_n(&fe->moves_read, fe->eq_move, __ATOMIC_RELAXED); fe->eq_move = 0; }
    }

    fe->away = then->good ? 0 : fe->away + 1;
    int picture = sk_picture(&fe->kinds, s, e.shares);
    if (fe->seq_on) {
        const int fill = seq_match(fe, e.seq[SEQ_FILL]), sync = seq_match(fe, e.seq[SEQ_SYNC]);
        fe->seq_run = fill ? fe->seq_run + 1 : 0;
        if (sync) fe->sync_at = s + 1u;
        if (fe->seq_run == 12 && fe->sync_at == s - 11u) fe->seq_left = SEQ_KEEP;
        else if (fe->seq_left > 0) fe->seq_left--;
        /* symbols of the header's kind beyond doubt that are neither: another transmitter */
        fe->seq_not = (e.shares.axes > 0.7f && !fill && !sync) ? fe->seq_not + 1 : 0;
        if (fe->seq_not >= 4) fe->seq_left = 0;
        if (fe->seq_left > 0) picture = !(fill || sync);
    }
    if (picture && calc_err) {
        double err = (double)e.err / (double)fe->eq_n_all;
        if ((s & 3u) == 0u) ls_evm(&fe->evm_seen, err);
        const double div = all_err ? 256.0 : 64.0;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / div : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture, fe->seq_left > 0)) {
        fe->in_frame = 0; fe->dropped++; fe->dg.d_struct++;
    }

    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        int noise = e.shares.inner > SK_NOISE;
        fe->frame_syms++;
        if (fe->frame_sched && ((fe->seq_left > 0 && !then->good) || e.err > (fe->seq_left > 0 ? BAD_SEQ : BAD_SYM) * fe->eq_n_all)) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        place_t at = (fe->picture.run < 3) ? PLACE_BEFORE
                   : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        if (s >= fe->frame_start + (uint64_t)fe->picture.from && fe_takes(fe, s, (int)(s - fe->frame_start), ph, &e, at)) {
#if !defined(__aarch64__)
            if (fe->doubt) fe_doubts(fe, &e);     /* (else eq_pass2_f16 has done it) */
#endif
            fe_take_cells(fe, ph);
        } else if (s >= fe->frame_start + (uint64_t)fe->picture.from) {
            fe->frame_skips++;
        }

        if (fe->on_row && !is_undecoded_mode(&fe->dl.osd) && !(fe->frame_sched && fe->away >= AWAY_SYMS)) {
            const size_t rc = ofdm_mode_row_cells(m);
            while (fe->rows_emitted < m->rows && fe->n_cells >= (size_t)(fe->rows_emitted + 1) * rc) {
                fe->on_row(fe->row_ctx, fe->rows_emitted, fe->cells + (size_t)fe->rows_emitted * rc, rc, m);
                fe->rows_emitted++;
            }
        }

        if (fe->n_cells >= ofdm_mode_stream(m) || s == fe->frame_start + (uint64_t)m->frame + OFDM_TAIL_END + 1u) {
            fe->in_frame = 0;
            if ((fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms) || 2 * fe->frame_noise > fe->frame_syms) {
                fe->dropped++; fe->dg.d_bad++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
                fe->dg.ok++;
                if (5 * fe->frame_noise > fe->frame_syms) fe->dg.ok_noisy++;
                fe->dg.skips[fe->frame_skips < 15 ? fe->frame_skips : 15]++;
            }
        }
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const ofdm_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
        if (tm && vm_told(&fe->vtx_mode, tm)) {
            if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; fe->dg.d_told++; }
            fe_mode_changed(fe);
            return;
        }
    }

    if (deliver) {
        if (!is_undecoded_mode(&fe->dl.osd)) {
            if (on_frame) on_frame(ctx, fe->cells, fe->n_cells, m);
        } else {
            fe->held++;
        }
    }
}

/* The symbol's common phase c and its phase slope over the carriers g against the averaged continual pilots: c + g K is
 * the phase at carrier K. Every pilot counts by its own strength (z = v conj(p): |z| falls with both), so one in a
 * fade of the channel, whose phase is noise, neither bends the slope nor wraps it by a whole turn. Returns how well the
 * pilots agree with the two (0..1). */
static void fe_pilot_turn(const float *restrict zr, const float *restrict zi, const float *restrict k, float c, float g,
                          float *restrict yr, float *restrict yi) {      /* y = z exp(-i (c + g k)) */
#if defined(__aarch64__)
    for (int i = 0; i < 24; i += 4) {
        float32x4_t sn, cs;
        sincos_fast_v4(wrap_fast_v4(vfmaq_n_f32(vdupq_n_f32(c), vld1q_f32(k + i), g)), &sn, &cs);
        const float32x4_t a = vld1q_f32(zr + i), b = vld1q_f32(zi + i);
        vst1q_f32(yr + i, vfmaq_f32(vmulq_f32(a, cs), b, sn));
        vst1q_f32(yi + i, vfmsq_f32(vmulq_f32(b, cs), a, sn));
    }
#else
    for (int i = 0; i < 24; i++) {
        float sn, cs;
        sincos_fast(wrap_fast(c + g * k[i]), &sn, &cs);
        yr[i] = zr[i] * cs + zi[i] * sn;
        yi[i] = zi[i] * cs - zr[i] * sn;
    }
#endif
}

static float fe_pilot_fit(const float *restrict vr, const float *restrict vi, const float *restrict pr,
                          const float *restrict pi, float wph, double *c_out, double *g_out, float *amp) {
    const float *restrict k = g_lay.pil_k;
    float xr[24], xi[24], zr[24], zi[24], m[24], yr[24], yi[24];
    float s0r = 0.0f, s0i = 0.0f, w = 0.0f, wk = 0.0f, wkk = 0.0f;
    for (int i = 0; i < 24; i++) {
        xr[i] = vr[i] * pr[i] + vi[i] * pi[i];
        xi[i] = vi[i] * pr[i] - vr[i] * pi[i];
    }
#if defined(__aarch64__)
    for (int i = 0; i < 24; i += 4) {
        const float32x4_t a = vld1q_f32(xr + i), b = vld1q_f32(xi + i);
        vst1q_f32(m + i, fe_neon_sqrt1(vfmaq_f32(vmulq_f32(a, a), b, b)));
    }
#else
    for (int i = 0; i < 24; i++) m[i] = sqrtf(xr[i] * xr[i] + xi[i] * xi[i]);
#endif
    fe_pilot_turn(xr, xi, g_lay.pil_off, 0.0f, -wph, zr, zi);       /* the window's place */
    for (int i = 0; i < 24; i++) {
        s0r += zr[i]; s0i += zi[i];
        w += m[i]; wk += m[i] * k[i]; wkk += m[i] * k[i] * k[i];
    }
    /* Start from no slope (the window follows the symbols). Only when that fits badly, from the neighbours' mean turn,
     * if it fits far better. */
    float g = 0.0f;
    if (s0r * s0r + s0i * s0i < 0.5f * w * w) {
        float rr = 0.0f, ri = 0.0f, gap = 0.0f, wg = 0.0f;
        for (int i = 0; i < 23; i++) {
            if (i == 11) continue;      /* over the empty centre */
            const float a = zr[i + 1] * zr[i] + zi[i + 1] * zi[i], b = zi[i + 1] * zr[i] - zr[i + 1] * zi[i];
            const float u = fabsf(a) + fabsf(b);
            rr += a; ri += b; wg += u; gap += u * (k[i + 1] - k[i]);
        }
        const float ga = atan2_fast(ri, rr) * wg / (gap + 1e-30f);
        float s1r = 0.0f, s1i = 0.0f;
        fe_pilot_turn(zr, zi, k, 0.0f, ga, yr, yi);
        for (int i = 0; i < 24; i++) { s1r += yr[i]; s1i += yi[i]; }
        if (s1r * s1r + s1i * s1i > 1.5f * (s0r * s0r + s0i * s0i)) { g = ga; s0r = s1r; s0i = s1i; }
    }
    /* least squares of what is left, |z| times its angle taken as the imaginary part */
    float c = atan2_fast(s0i, s0r), sr = 0.0f, si = 0.0f;
    const float det = w * wkk - wk * wk, inv = det > 0.0f ? 1.0f / det : 0.0f;
    float qk = 0.0f;
    fe_pilot_turn(zr, zi, k, c, g, yr, yi);
    for (int i = 0; i < 24; i++) { sr += yr[i]; si += yi[i]; qk += yi[i] * k[i]; }
    c += (si * wkk - qk * wk) * inv;
    g += (qk * w - si * wk) * inv;
    *c_out = (double)wrap_fast(c);
    *g_out = (double)g;
    /* and the symbol's strength in terms of the mean's, from what agrees with it */
    float pp = 0.0f;
    for (int i = 0; i < 24; i++) pp += pr[i] * pr[i] + pi[i] * pi[i];
    const float a = sqrtf(sr * sr + si * si);
    *amp = a / (pp + 1e-30f);
    return a / (w + 1e-30f);
}

static void fe_track(ofdm_frontend_t *fe) {
    while (fe->locked) {
        double w = fe->sym_t + OFDM_CP - BACK_SAMPLES;
        if ((double)fe->ny < w + OFDM_N + 1.0) break;

        eq_wait_space(fe);
        eq_in_t *in = &fe->own[fe->prod % fe->n_own];

#if defined(__aarch64__)
        double wph = fe_fft_symbol_track(fe, fe->sym_t, in->br, in->bi);
#else
        double wph = fe_fft_symbol_track(fe, fe->sym_t, in->tr, in->ti);
#endif

        float vr[24], vi[24];
        for (int i = 0; i < 24; i++) {
            const int f = g_lay.pil_fft[i];
#if defined(__aarch64__)
            vr[i] = (float)in->br[f]; vi[i] = (float)in->bi[f];
#else
            vr[i] = in->tr[f]; vi[i] = in->ti[f];
#endif
        }
        if (!fe->have_ref) {
            for (int i = 0; i < 24; i++) {
                const float a = (float)(wph * (double)g_lay.pil_off[i]);
                const float cs = cosf(a), sn = sinf(a);
                fe->pref_r[i] = vr[i] * cs - vi[i] * sn;
                fe->pref_i[i] = vr[i] * sn + vi[i] * cs;
            }
            fe->have_ref = 1;
        }
        double c, g;
        float amp;
        const float coherence = fe_pilot_fit(vr, vi, fe->pref_r, fe->pref_i, (float)wph, &c, &g, &amp);

        /* a symbol does not move by more than a few samples from one to the next: after a gap in the samples the pilots
         * can agree with a window far off (seen: 29 samples late for good, 7 dB worse), and the prefix must be asked */
        int good = (coherence >= 0.5f && amp >= HERE_AMP && fabs(g) * OFDM_N / (2.0 * M_PI) < MOVE_MAX), was_good = (fe->bad == 0);
        fe->bad = good ? 0 : fe->bad + 1;
        fe->good_run = good ? fe->good_run + 1 : 0;
        fe->gone = fe->good_run >= BACK_SYMS ? 0 : fe->gone + 1;
        /* in a fade noise that agrees for a symbol must not move the loops: it took the window 30 samples off in 50 ms */
        if (fe->coast && fe->gone) good = 0;
        const int absent = fe->coast ? fe->gone : fe->bad;
        uint32_t asks = __atomic_load_n(&fe->prefix_asks, __ATOMIC_RELAXED);
        int pilots_ask = (absent >= 8 && absent % 64 == 8);
        int eq_asks = (asks != fe->asks_seen && fe->sym_in >= 8);
        fe->asks_seen = asks;
        if (pilots_ask || eq_asks) {
            int at = 0; double bwr = 0.0, bwi = 0.0;
            uint64_t base = fe->sym_t >= 8.0 * OFDM_T ? (uint64_t)fe->sym_t - 8u * OFDM_T : 0u;
            if (fe_cp_start(fe, base, 8, &at, &bwr, &bwi, NULL)) {
                int move = (at <= OFDM_T / 2) ? at : (at - OFDM_T);
                const int lim = absent > 8 ? 8 : 20;
                if (pilots_ask && fe->coast && abs(move) > lim && abs(move) <= COAST_MOVE) {
                    fe->sym_t += (double)move;
                    fe->have_ref = 0;
                    continue;
                }
                /* at first only what is more than an echo's delay: in a short fade of the direct path the prefix lies where the
                 * echoes do, and the move cost the picture. Symbols that did come in off stay bad and ask again. */
                if (abs(move) > (pilots_ask ? lim : OFDM_CP)) {
                    const uint32_t mr = __atomic_load_n(&fe->moves_read, __ATOMIC_RELAXED);
                    uint32_t ref_m = fe->lock_moves > mr ? fe->lock_moves : mr;
                    if (fe->moves - ref_m < MOVES_UNREAD) {
                        fe->sym_t = floor(fe->sym_t) + (double)move;
                        fe_fresh_symbols(fe);
                        eq_reset(fe, 0, 1, ++fe->moves);
                        continue;
                    }
                    fe_unlock(fe, "window-move-budget", coherence, amp, g);
                    break;
                }
                if (pilots_ask) fe->have_ref = 0;
            }
        }
        if (fe->coast ? fe->gone >= COAST_SYMS : fe->bad >= HOLD_SYMS) {
            fe_unlock(fe, fe->coast ? "coast-signal-absent" : "bad-pilots", coherence, amp, g);
            break;
        }

        /* the symbols are turned as if they came a little off, the reference follows them and the loop it */
        double home = -HOME_K / 256.0 * (double)__atomic_load_n(&fe->late_q8, __ATOMIC_RELAXED);
        home = (home > HOME_MAX ? HOME_MAX : home < -HOME_MAX ? -HOME_MAX : home) * (2.0 * M_PI / OFDM_N);
        const double B = wph - g - home;
        const double A = -wph * (OFDM_N / 2) - c - (g + home) * CARRIER(0);
        if (good) {
#if defined(__aarch64__)
            const float32x4_t alpha = vdupq_n_f32(PREF_ALPHA);
            for (int i = 0; i < 24; i += 4) {
                const float32x4_t ang = vfmaq_n_f32(vdupq_n_f32((float)A), vld1q_f32(g_lay.pil_f + i), (float)B);
                float32x4_t sn, cs;
                sincos_fast_v4(wrap_fast_v4(ang), &sn, &cs);
                const float32x4_t vrv = vld1q_f32(vr + i), viv = vld1q_f32(vi + i);
                const float32x4_t pr = vld1q_f32(fe->pref_r + i), pi = vld1q_f32(fe->pref_i + i);
                const float32x4_t rr = vfmsq_f32(vmulq_f32(vrv, cs), viv, sn);
                const float32x4_t ri = vfmaq_f32(vmulq_f32(vrv, sn), viv, cs);
                vst1q_f32(fe->pref_r + i, vfmaq_f32(pr, vsubq_f32(rr, pr), alpha));
                vst1q_f32(fe->pref_i + i, vfmaq_f32(pi, vsubq_f32(ri, pi), alpha));
            }
#else
            for (int i = 0; i < 24; i++) {
                const int f = g_lay.pil_fft[i];
                const float ang = wrap_fast((float)(A + B * (double)g_lay.pil[i]));
                float sn, cs;
                sincos_fast(ang, &sn, &cs);
                const float rr = in->tr[f] * cs - in->ti[f] * sn;
                const float ri = in->tr[f] * sn + in->ti[f] * cs;
                fe->pref_r[i] += (rr - fe->pref_r[i]) * PREF_ALPHA;
                fe->pref_i[i] += (ri - fe->pref_i[i]) * PREF_ALPHA;
            }
#endif
        }

        if (fe->sym_in > 0 && good && was_good)
            fe->cfo += KF_LOOP * wrap_d(c - fe->last_c - 2.0 * M_PI * (w - fe->last_w) / OFDM_N) / (2.0 * M_PI) * fe->fs / OFDM_T;
        if (good) { fe->last_c = c; fe->last_w = w; }

        double delta = good ? g * OFDM_N / (2.0 * M_PI) : 0.0;
        fe->drift -= KI_LOOP * delta;
        fe->sym_t += OFDM_T + fe->drift - KP_LOOP * delta;

        const uint64_t slot = fe->prod++;
        in->sym = fe->sym_in++;
        in->epoch = fe->epoch;
        in->A = A;
        in->B = B;
        in->dc = (float)(-fe_carrier_hz(fe) / fe->sp);
        in->good = (uint8_t)good;
        in->came_us = fe->came_us;
        eq_msg_t msg = { EQ_SYM, 0, 0, 0, slot };
        eq_send(fe, msg);

        const uint64_t out = (fe->sym_in > (uint64_t)fe->look) ? (fe->sym_in - (uint64_t)fe->look) : 0u;
        const uint64_t frames = __atomic_load_n(&fe->frames, __ATOMIC_RELAXED);
        if (frames != fe->seen_frames) {
            fe->seen_frames = frames;
            fe->last_frame_sym = out ? out - 1u : 0u;
            if (frames - fe->lock_frames >= COAST_FRAMES) fe->coast = 1;
        }
        if (fe->coast && fe->gone) fe->last_frame_sym++;      /* (the wait for a picture stands still meanwhile) */
        if (out > fe->last_frame_sym + NO_FRAME_SYM) {
            fe_unlock(fe, "no-frame-output", coherence, amp, g);
            break;
        }
    }
}

ofdm_frontend_t *ofdm_frontend_create(uint32_t in_hz, double offset_hz, int avg_cycles, ofdm_band_t band) {
    layout_init();
    ofdm_fft_init();
    ofdm_channel_init();
    void *mem = NULL;
    if (posix_memalign(&mem, 64, sizeof(ofdm_frontend_t)) != 0 || !mem) return NULL;
    ofdm_frontend_t *fe = (ofdm_frontend_t *)mem;
    memset(fe, 0, sizeof *fe);
    pthread_mutex_init(&fe->rot_mu, NULL);
    pthread_cond_init(&fe->rot_cv, NULL);
    pthread_mutex_init(&fe->q_mu, NULL);
    pthread_cond_init(&fe->q_cv, NULL);
    fe->band = band;
    fe->fs = (double)ofdm_band_msps(band) * 1e6;
    fe->sp = fe->fs / OFDM_N;
    fe->offset_hz = offset_hz;
    fe->avg = 4 * avg_cycles < AVG_SYMS ? GAIN_EVERY * ((4 * avg_cycles + GAIN_EVERY - 1) / GAIN_EVERY) : AVG_SYMS;
    if (fe->avg < 2 * GAIN_EVERY) fe->avg = 2 * GAIN_EVERY;     /* (look, below, has to stay within the window) */
    fe->look = fe->avg / 2 + GAIN_EVERY - 1;
    fe->evm_acc = -1.0;
    {
        const char *const e = getenv("OFDM_SEQ");
        fe->seq_on = FE_SEQ && !(e && e[0] == '0');
    }
    fe->kept.at = PS_NONE;

    if (ofdm_resampler_init(&fe->rs, in_hz, offset_hz, band) < 0) { free(fe); return NULL; }
    fe->rs_out_cap = ofdm_resampler_capacity(&fe->rs, 4096);
    fe->rs_out     = (ofdm_cf_t *)malloc(fe->rs_out_cap * sizeof(ofdm_cf_t));
#if defined(__aarch64__)
    fe->ring       = (ofdm_cf16_t *)calloc(RING_SZ, sizeof(ofdm_cf16_t));
#else
    fe->ring       = (ofdm_cf_t *)calloc(RING_SZ, sizeof(ofdm_cf_t));
#endif
    fe->n_own      = (size_t)fe->look + 1u + 2u * EQ_Q;
    fe->own        = (eq_in_t *)calloc(fe->n_own, sizeof(eq_in_t));
    fe->sq         = (ofdm_cf_t *)calloc((size_t)fe->avg * 28u, sizeof(ofdm_cf_t));
    fe->win_ph     = (uint8_t *)calloc((size_t)fe->avg, 1);
    fe->pil_win    = (float *)calloc((size_t)fe->avg * 48u, sizeof(float));
    for (int i = 0; i < 24; i++) fe->pil_sg[i] = (float)OFDM_PILOT_SIGNS[i];
    fe->kinds.came_n = (size_t)fe->look + 3u;
    fe->kinds.came = (came_t *)calloc(fe->kinds.came_n, sizeof(came_t));
    fe->cells      = (uint8_t *)malloc(OFDM_MAX_STREAM);
    if (!fe->rs_out || !fe->ring || !fe->own || !fe->sq || !fe->win_ph || !fe->pil_win || !fe->kinds.came || !fe->cells) {
        ofdm_frontend_destroy(fe);
        return NULL;
    }

    fe->vtx_mode.vote.mode = &OFDM_MODE_720P60;
    fe->vtx_mode.told = (band == OFDM_BAND_NARROW) ? &OFDM_MODE_540P60 : NULL;
    fe->shown_mode = vm_mode(&fe->vtx_mode);
    ps_mode(&fe->picture, fe->shown_mode);
    fe->cycle = (1u << fe->shown_mode->long_every) - 1u;
    sk_reset(&fe->kinds);
    ofdm_datalink_init(&fe->dl);
    return fe;
}

int ofdm_frontend_start_thread(ofdm_frontend_t *fe) {
    if (fe->threaded) return 0;
    if (pthread_create(&fe->eq_th, NULL, eq_thread, fe) != 0) return -1;
    if (pthread_create(&fe->rot_th, NULL, rot_thread, fe) != 0) {
        pthread_mutex_lock(&fe->q_mu);
        fe->eq_stop = 1;
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
        pthread_join(fe->eq_th, NULL);
        return -1;
    }
    fe->threaded = 1;
    return 0;
}

void ofdm_frontend_drain(ofdm_frontend_t *fe) {
    if (!fe->threaded) return;
    pthread_mutex_lock(&fe->rot_mu);
    pthread_cond_broadcast(&fe->rot_cv);
    __atomic_store_n(&fe->tr_waits, 1, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&fe->rot_tail, __ATOMIC_SEQ_CST) != fe->rot_head) pthread_cond_wait(&fe->rot_cv, &fe->rot_mu);
    __atomic_store_n(&fe->tr_waits, 0, __ATOMIC_RELAXED);
    pthread_mutex_unlock(&fe->rot_mu);

    pthread_mutex_lock(&fe->q_mu);
    pthread_cond_broadcast(&fe->q_cv);
    while (__atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) != __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST)) {
        __atomic_store_n(&fe->eq_prod_waits, 1, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&fe->q_tail, __ATOMIC_SEQ_CST) != __atomic_load_n(&fe->q_head, __ATOMIC_SEQ_CST))
            pthread_cond_wait(&fe->q_cv, &fe->q_mu);
        __atomic_store_n(&fe->eq_prod_waits, 0, __ATOMIC_RELAXED);
    }
    pthread_mutex_unlock(&fe->q_mu);
}

void ofdm_frontend_destroy(ofdm_frontend_t *fe) {
    if (!fe) return;
    if (fe->threaded) {
        pthread_mutex_lock(&fe->rot_mu);
        fe->rot_stop = 1;
        pthread_cond_broadcast(&fe->rot_cv);
        pthread_mutex_unlock(&fe->rot_mu);
        pthread_join(fe->rot_th, NULL);

        pthread_mutex_lock(&fe->q_mu);
        fe->eq_stop = 1;
        pthread_cond_broadcast(&fe->q_cv);
        pthread_mutex_unlock(&fe->q_mu);
        pthread_join(fe->eq_th, NULL);
    }
    pthread_mutex_destroy(&fe->rot_mu);
    pthread_cond_destroy(&fe->rot_cv);
    pthread_mutex_destroy(&fe->q_mu);
    pthread_cond_destroy(&fe->q_cv);
    ofdm_resampler_free(&fe->rs);
    free(fe->rs_out);
#if defined(__aarch64__)
    free(fe->ring2);
    free(fe->pair);
#endif
    free(fe->ring);
    free(fe->own);
    free(fe->sq);
    free(fe->win_ph);
    free(fe->pil_win);
    free(fe->kinds.came);
    free(fe->cells);
    free(fe);
}

#if defined(__aarch64__)
OFDM_FP16 static void cf32_to_cf16_scaled(const ofdm_cf_t *restrict src, ofdm_cf16_t *restrict dst, size_t n) {
    const float32x4_t sc = vdupq_n_f32(OFDM_RING_F16_SCALE);
    size_t i = 0;
    for (; i + 4 <= n; i += 4)
        vst1q_f16((float16_t *)(dst + i), vcombine_f16(vcvt_f16_f32(vmulq_f32(vld1q_f32(&src[i].re), sc)),
                                                       vcvt_f16_f32(vmulq_f32(vld1q_f32(&src[i + 2].re), sc))));
    for (; i < n; i++) {
        dst[i].re = (float16_t)(src[i].re * OFDM_RING_F16_SCALE);
        dst[i].im = (float16_t)(src[i].im * OFDM_RING_F16_SCALE);
    }
}

void ofdm_frontend_push_resampled_f16(ofdm_frontend_t *fe, const ofdm_cf16_t *y, size_t rem,
                                     ofdm_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;
    fe->on_ctx = ctx;
    while (rem > 0) {
        size_t m = rem < 2048u ? rem : 2048u;
        size_t at = (size_t)(fe->ny & RING_MASK);
        size_t first = m < (RING_SZ - at) ? m : (RING_SZ - at);
        memcpy(&fe->ring[at], y, first * sizeof(ofdm_cf16_t));
        if (m > first) memcpy(fe->ring, y + first, (m - first) * sizeof(ofdm_cf16_t));
        fe->ny += m; y += m; rem -= m;

        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
    eq_flush_wake(fe);
}
#endif

void ofdm_frontend_push_resampled(ofdm_frontend_t *fe, const ofdm_cf_t *y, size_t rem,
                                 ofdm_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;    /* the equalizer calls it, on its thread when it has one */
    fe->on_ctx = ctx;
    while (rem > 0) {
        /* a couple of symbols at a time, so the FFT reads them from the cache they were just copied into (on the
         * goggles, larger steps left it waiting on memory for most of each symbol) */
        size_t m = rem < 2048u ? rem : 2048u;
        size_t at = (size_t)(fe->ny & RING_MASK);
        size_t first = m < (RING_SZ - at) ? m : (RING_SZ - at);
#if defined(__aarch64__)
        cf32_to_cf16_scaled(y, &fe->ring[at], first);
        if (m > first) cf32_to_cf16_scaled(y + first, fe->ring, m - first);
#else
        memcpy(&fe->ring[at], y, first * sizeof(ofdm_cf_t));
        if (m > first) memcpy(fe->ring, y + first, (m - first) * sizeof(ofdm_cf_t));
#endif
        fe->ny += m; y += m; rem -= m;

        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
    eq_flush_wake(fe);
}

#if defined(__aarch64__)
int ofdm_frontend_push_pair(ofdm_frontend_t *fe, const struct iqp_pair_prelude *w, const ofdm_cf16_t *a, const ofdm_cf16_t *b,
                            size_t rem, ofdm_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;
    fe->on_ctx = ctx;
    if (!fe->pair) {
        void *m = NULL;
        ofdm_cf16_t *const r = (ofdm_cf16_t *)calloc(RING_SZ, sizeof(ofdm_cf16_t));
        if (!r || posix_memalign(&m, 64, sizeof(ofdm_pair_t)) != 0) { free(r); return -1; }
        ofdm_pair_init((ofdm_pair_t *)m);
        fe->pair = (ofdm_pair_t *)m;
        fe->ring2 = r;
    }
    ofdm_pair_weights(fe->pair, w, fe->ny);
    while (rem > 0) {
        const size_t got = rem < 2048u ? rem : 2048u;
        const size_t at = (size_t)(fe->ny & RING_MASK), first = got < RING_SZ - at ? got : RING_SZ - at;
        memcpy(&fe->ring[at], a, first * sizeof *a);
        memcpy(&fe->ring2[at], b, first * sizeof *b);
        memcpy(fe->ring, a + first, (got - first) * sizeof *a);
        memcpy(fe->ring2, b + first, (got - first) * sizeof *b);
        fe->ny += got;
        a += got; b += got;
        rem -= got;
        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
    eq_flush_wake(fe);
    return 0;
}
#endif

static void fe_push_packed_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                  const uint8_t *src, size_t rem, unsigned shift, int mode,
                                  ofdm_frame_cb_t on_frame, void *ctx) {
    fe->on_frame = on_frame;
    fe->on_ctx = ctx;
    while (rem > 0) {
        const size_t at = (size_t)(fe->ny & RING_MASK);
        size_t m = rem < 2048u ? rem : 2048u;
        if (RING_SZ - at < m) m = RING_SZ - at;
        if (mode == 3) {
            if (m < rem && (m & 1u)) {
                if (m > 1u) {
                    m &= ~1u;
                } else {
#if defined(__aarch64__)
                    ofdm_cf16_t tmp[2];
                    const size_t n2 = rem >= 2u ? 2u : 1u;
                    const size_t got = ofdm_resampler_process_iq66_f16(rs, src, n2, shift, tmp);
#else
                    ofdm_cf_t tmp[2];
                    const size_t n2 = rem >= 2u ? 2u : 1u;
                    const size_t got = ofdm_resampler_process_iq66(rs, src, n2, shift, tmp);
#endif
                    for (size_t k = 0; k < got; k++) fe->ring[(size_t)((fe->ny + k) & RING_MASK)] = tmp[k];
                    fe->ny += got;
                    src += (n2 >> 1) * 3u;
                    rem -= n2;
                    goto track_step;
                }
            }
#if defined(__aarch64__)
            const size_t got = ofdm_resampler_process_iq66_f16(rs, src, m, shift, &fe->ring[at]);
#else
            const size_t got = ofdm_resampler_process_iq66(rs, src, m, shift, &fe->ring[at]);
#endif
            fe->ny += got;
            src += (m >> 1) * 3u;
        } else {
#if defined(__aarch64__)
            const size_t got = (mode == 2)
                             ? ofdm_resampler_process_iq88_f16(rs, src, m, shift, &fe->ring[at])
                             : ofdm_resampler_process_iq44_f16(rs, src, m, shift, &fe->ring[at]);
#else
            const size_t got = (mode == 2)
                             ? ofdm_resampler_process_iq88(rs, src, m, shift, &fe->ring[at])
                             : ofdm_resampler_process_iq44(rs, src, m, shift, &fe->ring[at]);
#endif
            fe->ny += got;
            src += m * (size_t)mode;
        }
        rem -= m;

    track_step:
        for (;;) {
            if (!fe->locked && !fe_acquire(fe)) break;
            if (fe->locked) {
                const uint64_t t0 = fe_mono_us();
                fe_track(fe);
                fe->track_us += fe_mono_us() - t0;
                if (fe->locked) break;
            }
        }
    }
    eq_flush_wake(fe);
}

void ofdm_frontend_push_iq44_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                   const uint8_t *iq44, size_t rem, unsigned shift,
                                   ofdm_frame_cb_t on_frame, void *ctx) {
    fe_push_packed_direct(fe, rs, iq44, rem, shift, 1, on_frame, ctx);
}

void ofdm_frontend_push_iq88_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                   const uint8_t *iq88, size_t rem, unsigned shift,
                                   ofdm_frame_cb_t on_frame, void *ctx) {
    fe_push_packed_direct(fe, rs, iq88, rem, shift, 2, on_frame, ctx);
}

void ofdm_frontend_push_iq66_direct(ofdm_frontend_t *fe, ofdm_resampler_t *rs,
                                   const uint8_t *iq66, size_t rem, unsigned shift,
                                   ofdm_frame_cb_t on_frame, void *ctx) {
    fe_push_packed_direct(fe, rs, iq66, rem, shift, 3, on_frame, ctx);
}

void ofdm_frontend_came(ofdm_frontend_t *fe, uint64_t t_us) { fe->came_us = t_us; }
uint64_t ofdm_frontend_row_came(const ofdm_frontend_t *fe) { return fe->row_us; }

void ofdm_frontend_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx) {
    if (!fe) return;
    fe->on_row = on_row;
    fe->row_ctx = ctx;
}

void ofdm_frontend_push(ofdm_frontend_t *fe, const int16_t *iq, size_t pairs,
                       ofdm_frame_cb_t on_frame, void *ctx) {
    while (pairs > 0) {
        size_t n = pairs < 4096u ? pairs : 4096u;
        size_t got = ofdm_resampler_process(&fe->rs, iq, n, fe->rs_out);
        iq += 2 * n;
        pairs -= n;
        ofdm_frontend_push_resampled(fe, fe->rs_out, got, on_frame, ctx);
    }
}

void ofdm_frontend_set_doubt(ofdm_frontend_t *fe, int on) {
    if (fe) __atomic_store_n(&fe->doubt, on, __ATOMIC_RELAXED);
}

/* One line of what the pictures looked like since the last call (then reset): given up by reason, delivered, delivered
 * with a fifth or more of the symbols noisy, how many symbols of a delivered picture took no cells (a misjudged one
 * shows as a count off its usual by one), and the channel power at the 17 comb carriers around DC in dB against its mean
 * (a notch from a DC filter shows as a dip; "dc" is where DC lies, in carriers from the middle). */
int ofdm_frontend_diag(ofdm_frontend_t *fe, char *out, size_t cap) {
    int n = snprintf(out, cap, "gave up: bad=%u struct=%u overlap=%u told=%u lock=%u; delivered=%u noisy=%u; skips:",
                     fe->dg.d_bad, fe->dg.d_struct, fe->dg.d_overlap, fe->dg.d_told, fe->dg.d_lock, fe->dg.ok, fe->dg.ok_noisy);
    for (int i = 0; i < 16 && n > 0 && (size_t)n < cap; i++)
        if (fe->dg.skips[i]) n += snprintf(out + n, cap - (size_t)n, " %d:%u", i, fe->dg.skips[i]);
    if (n > 0 && (size_t)n < cap) n += snprintf(out + n, cap - (size_t)n, "; dc=%.1f", (double)fe->dg.dc_at);
    if (fe->dg.prof_n && n > 0 && (size_t)n < cap) {
        n += snprintf(out + n, cap - (size_t)n, " around dc dB:");
        for (int i = 0; i < 17 && n > 0 && (size_t)n < cap; i++)
            n += snprintf(out + n, cap - (size_t)n, " %.1f", 10.0 * log10((double)fe->dg.prof_sum[i] / (double)fe->dg.prof_n + 1e-9));
    }
    memset(&fe->dg, 0, sizeof fe->dg);
    return n;
}

/* The last acquisition's power by FFT bin (its SEARCH_SYMS symbols), in 16 pieces of 64 bins from the lowest carrier
 * frequency up, in dB from the strongest piece: where the radio's filter cuts the signal. 0 when there was none */
int ofdm_frontend_spectrum(const ofdm_frontend_t *fe, float out[16]) {
    double p[16], top = 0.0;
    for (int s = 0; s < 16; s++) {
        double a = 0.0;
        for (int k = -512 + 64 * s; k < -512 + 64 * (s + 1); k++) a += fe->pow_bins[k & (OFDM_N - 1)];
        p[s] = a;
        if (a > top) top = a;
    }
    if (!(top > 0.0)) return 0;
    for (int s = 0; s < 16; s++) out[s] = (float)(10.0 * log10(p[s] / top + 1e-12));
    return 1;
}

/* Fewer symbols are looked ahead: every one leaves sooner by as many, and the channel between two of its places is fitted
 * from less of what comes after. Before the first samples only; 0 and more than it has been made for: as it is. */
void ofdm_frontend_set_look(ofdm_frontend_t *fe, int symbols) {
    if (symbols > 0 && symbols < fe->look && fe->ny == 0u) fe->look = symbols;
}

void ofdm_frontend_status(const ofdm_frontend_t *fe, ofdm_status_t *out) {
    out->locked     = fe->locked && (fe->coast ? fe->gone : fe->bad) < HOLD_SYMS;
    out->conj       = fe->conj;
    out->acq_d      = fe->acq_d;
    out->acq_cp     = fe->acq_cp;
    out->acq_hole   = fe->acq_hole;
    out->acq_pil    = fe->acq_pil;
    out->carrier_hz = fe_carrier_hz(fe);
    out->clock_ppm  = fe->drift / OFDM_T * 1e6;
    out->evm_db     = fe->evm_acc >= 0.0 ? 10.0 * log10(fe->evm_acc) : 0.0;
    out->frames     = fe->frames;
    out->dropped    = fe->dropped;
    out->held       = fe->held;
    ls_read(&fe->evm_seen, &out->evm);
    out->snr_db     = (fe->locked && fe->signal > 0.0f && fe->noise > 0.0f)
                    ? 10.0f * log10f(fe->signal / fe->noise) : 0.0f;
    out->mode       = fe->shown_mode;
    out->track_us   = fe->track_us;
    out->rot_us     = __atomic_load_n(&fe->rot_us, __ATOMIC_RELAXED);
    out->eq_us      = __atomic_load_n(&fe->eq_us, __ATOMIC_RELAXED);
    out->fit_us     = __atomic_load_n(&fe->fit_us, __ATOMIC_RELAXED);
    out->wait_us    = fe->wait_us;
}

const ofdm_osd_t *ofdm_frontend_osd(const ofdm_frontend_t *fe) {
    return &fe->dl.osd;
}

void ofdm_frontend_antenna_changed(ofdm_frontend_t *fe) {
    if (!fe || !fe->locked) return;
    fe_fresh_symbols(fe);
    eq_reset(fe, 0, 1, ++fe->moves);
}

static float s2_own_const(const void *arg) {
    return *(const float *)arg;
}

void ofdm_frontend_push_s2_pkt(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                              uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                              const int16_t dl_iq[6], const uint8_t nib[448],
                              ofdm_frame_cb_t on_frame, void *ctx) {
    (void)sym_idx;
    if (!fe || !nib) return;

    if (flags & 4u) { /* S2_OFDM_SYM_FLAG_LOCK_RESET */
        fe->in_frame    = 0;
        fe->special_run = 0;
        fe->have_start  = 0;
        fe->rhythm      = 0;
        fe->fly         = 0;
        fe->have_odd    = 0;
        fe->n_cells     = 0;
        fe->rows_emitted = 0;
        fe->frame_sched = 0;
        fe->frame_syms  = fe->frame_bad = fe->frame_noise = 0;
        sk_reset(&fe->kinds);
        ofdm_datalink_reset(&fe->dl);
    }

    const uint64_t s = fe->eq_sym_in++;
    const int good = (flags & 1u) != 0u; /* S2_OFDM_SYM_FLAG_GOOD */
    fe->bad = good ? 0 : (fe->bad + 1);
    if (good) {
        fe->locked = 1;
        fe->acq_cp = 0.95f;
        fe->acq_pil = 0.95f;
        fe->acq_hole = 0.02f;
    } else if (fe->bad >= HOLD_SYMS) {
        fe->locked = 0;
    }

    /* Unpack 889 4-bit 16-QAM nibbles into fe->eq_qcode[B0..END_BIN-1] and compute exact
     * full-carrier inner-ring share over all ~744 data carriers (eliminating 40-bin jitter). */
    uint32_t in_cnt = 0u;
    for (int j = 0; j < OFDM_EQ_NB; j++) {
        const uint8_t b = (j & 1) ? (uint8_t)(nib[j >> 1] >> 4) : (uint8_t)(nib[j >> 1] & 0x0fu);
        const int idx = B0 + j;
        fe->eq_qcode[idx] = b;
        if (g_lay.all_data[idx] && (b & 0x0cu) == 0u) in_cnt++;
    }
    const float inner = (g_lay.n_all_data > 0)
                      ? ((float)in_cnt / (float)g_lay.n_all_data)
                      : ((float)inner_q15 / 32768.0f);

    if (dl_iq) {
        ofdm_cf_t dlc[3];
        for (int i = 0; i < 3; i++) {
            dlc[i].re = (float)dl_iq[2 * i]     * (1.0f / 4096.0f);
            dlc[i].im = (float)dl_iq[2 * i + 1] * (1.0f / 4096.0f);
        }
        ofdm_datalink_push(&fe->dl, dlc);
    }

    sk_came(&fe->kinds, s, band_pwr);
    const shares_t sh = { inner, 0.0f };
    const int picture = sk_picture(&fe->kinds, s, sh);
    const double err = (double)evm_q15 / 32768.0;
    if (picture && good) {
        const double div = fe->frame_sched ? 256.0 : 64.0;
        fe->evm_acc = fe->evm_acc >= 0.0 ? fe->evm_acc + (err - fe->evm_acc) / div : err;
    }

    fe_start_frame(fe, s, picture);
    if (fe->in_frame && !fe->frame_sched && !vm_symbol(&fe->vtx_mode, (int)(s - fe->frame_start), picture, 0)) {
        fe->in_frame = 0;
        fe->dropped++;
    }

    const ofdm_mode_t *m = vm_mode(&fe->vtx_mode);
    int deliver = 0;
    if (fe->in_frame && s >= fe->frame_start + (uint64_t)m->picture_from) {
        const int noise = inner > SK_NOISE;
        fe->frame_syms++;
        if (fe->frame_sched && err > (double)BAD_SYM) fe->frame_bad++;
        if (noise) fe->frame_noise++;
        ps_symbol(&fe->picture, (int)(s - fe->frame_start), picture, sk_quiet(&fe->kinds));
        const place_t at = (fe->picture.run < 3) ? PLACE_BEFORE
                         : (s + 2 < fe->frame_start + (uint64_t)m->frame) ? PLACE_INSIDE : PLACE_END;
        if (s >= fe->frame_start + (uint64_t)fe->picture.from &&
            sk_picture_cells(&fe->kinds, s, sh, at, s2_own_const, &inner)) {
            fe_take_cells(fe, (int)(ph & 3u));
        }

        if (fe->on_row && !is_undecoded_mode(&fe->dl.osd)) {
            const size_t rc = ofdm_mode_row_cells(m);
            while (fe->rows_emitted < m->rows && fe->n_cells >= (size_t)(fe->rows_emitted + 1) * rc) {
                fe->on_row(fe->row_ctx, fe->rows_emitted, fe->cells + (size_t)fe->rows_emitted * rc, rc, m);
                fe->rows_emitted++;
            }
        }

        if (fe->n_cells >= ofdm_mode_stream(m) || s == fe->frame_start + (uint64_t)m->frame + OFDM_TAIL_END + 1u) {
            fe->in_frame = 0;
            if ((fe->frame_sched && 2 * fe->frame_bad > fe->frame_syms) || 2 * fe->frame_noise > fe->frame_syms) {
                fe->dropped++;
            } else {
                __atomic_store_n(&fe->frames, fe->frames + 1u, __ATOMIC_RELAXED);
                deliver = 1;
            }
        }
    }

    if (fe->dl.osd.packets != fe->told_packets) {
        fe->told_packets = fe->dl.osd.packets;
        const ofdm_mode_t *tm = told_mode_from_osd(&fe->dl.osd, fe->band);
        if (tm && vm_told(&fe->vtx_mode, tm)) {
            if (fe->in_frame) { fe->in_frame = 0; fe->dropped++; }
            fe_mode_changed(fe);
            return;
        }
    }

    if (deliver) {
        if (!is_undecoded_mode(&fe->dl.osd)) {
            if (on_frame) on_frame(ctx, fe->cells, fe->n_cells, m);
        } else {
            fe->held++;
        }
    }
}
