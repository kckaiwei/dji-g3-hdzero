/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp). */
#include "ofdm_blocks.h"
#include "ofdm_tables.h"
#include "ofdm_vec.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#define OFDM_FP16 __attribute__((target("fullfp16")))
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct {
    unsigned __int128 x;
} bits128_t;

static inline uint64_t bits_from(bits128_t b, int p) {
    return p < 128 ? (uint64_t)((b.x << p) >> 64) : 0ULL;
}

static inline uint64_t halve64(uint64_t t) {
    t = (t | (t >> 6))  & 0x000f000f000f000fULL;
    t = (t | (t >> 12)) & 0x000000ff000000ffULL;
    return (t | (t >> 24)) & 0xffffULL;
}

static inline uint64_t gather8(const uint8_t *cells) {
    uint64_t w;
    __builtin_memcpy(&w, cells, 8);
    w = __builtin_bswap64(w);
    w = ((w & 0x0505050505050505ULL) << 1) | ((w >> 1) & 0x0505050505050505ULL);
    return halve64(w & 0x0303030303030303ULL) | (halve64((w >> 2) & 0x0303030303030303ULL) << 16);
}

static inline bits128_t block_bits(const uint8_t *cells, int n) {
    uint64_t s = 0, m = 0;
    if (n == 9) {
        const uint64_t g = gather8(cells);
        const uint32_t b = (((uint32_t)cells[8] & 0x05u) << 1) | (((uint32_t)cells[8] >> 1) & 0x05u);
        s = ((g & 0xffffULL) << 2) | (b & 3u);
        m = ((g >> 16) << 2) | ((b >> 2) & 3u);
    } else {
        for (int c = 0; c + 8 <= n; c += 8) {
            uint64_t g = gather8(cells + c);
            s = (s << 16) | (g & 0xffffULL);
            m = (m << 16) | (g >> 16);
        }
        if (n % 8 != 0) {
            int r = 2 * (n % 8);
            uint64_t mask = (1ULL << r) - 1ULL;
            uint64_t g = gather8(cells + n - 8);
            s = (s << r) | (g & mask);
            m = (m << r) | ((g >> 16) & mask);
        }
    }
    bits128_t res;
    res.x = ((((unsigned __int128)s) << (2 * n)) | (unsigned __int128)m) << (128 - 4 * n);
    return res;
}

typedef struct { int32_t plus, minus; } zero_t;

static inline int32_t dec_val(int neg, int32_t mag, int32_t step, zero_t z) {
    int32_t v = mag ? (mag * step) : (neg ? z.minus : z.plus);
    return neg ? -v : v;
}

static inline int win_at(uint64_t g, int o) { return (int)((g << o) >> 63); }
static inline int win_num(uint64_t g, int o, int w) { return w <= 0 ? 0 : (int)(((g << o) >> 1) >> (63 - w)); }

static inline int dec_head(bits128_t x, int s, ofdm_lw_t lw, int32_t mean_step, int32_t step, zero_t z, int32_t *out) {
    zero_t znone = { 0, 0 };
    const uint64_t g = bits_from(x, s);
    out[0] = dec_val(win_at(g, 0), win_num(g, 4, lw.L), mean_step, znone);
    for (int k = 0; k < 3; k++) {
        out[1 + k] = dec_val(win_at(g, 1 + k), win_num(g, 4 + lw.L + k * lw.w, lw.w), step, z);
    }
    return s + 4 + lw.L + 3 * lw.w;
}

static inline int dec_group(bits128_t x, int p, int32_t *out, int cnt, int a, int b, int32_t step, zero_t z) {
    if (a + b == 0) {
        memset(out, 0, (size_t)cnt * sizeof(int32_t));
        return p;
    }
    uint64_t g = bits_from(x, p);
    const int h = cnt / 2;
    uint64_t m = g << cnt;
    for (int k = 0; k < h; k++) {
        const int32_t mag = a > 0 ? (int32_t)((m >> 1) >> (63 - a)) : 0;
        out[k] = dec_val((int)((g >> (63 - k)) & 1ULL), mag, step, z);
        m <<= a;
    }
    for (int k = h; k < cnt; k++) {
        const int32_t mag = b > 0 ? (int32_t)((m >> 1) >> (63 - b)) : 0;
        out[k] = dec_val((int)((g >> (63 - k)) & 1ULL), mag, step, z);
        m <<= b;
    }
    return p + cnt + h * (a + b);
}

#define LOW_1    256
#define LOW      512
#define LOW_HIGH 768
#define CLOW     40

static inline int32_t step_8(int p)  { return p > 64 ? (LOW << 3) : (LOW << 2); }
static inline int32_t step_16(int p) { return p > 64 ? (LOW_HIGH << 2) : (p > 48 ? (LOW_HIGH << 1) : LOW_HIGH); }

static int dec_luma(bits128_t x, int32_t out[32]) {
    zero_t z1 = { LOW_1 * 3 / 2, LOW_1 * 2 };
    zero_t z  = { LOW * 3 / 2, LOW * 2 };
    zero_t z0 = { 0, 0 };
    const uint64_t g = bits_from(x, 0);
    int w4 = win_num(g, 6, 3), w12 = win_num(g, 13, 3), w16 = win_num(g, 16, 3), w24 = win_num(g, 19, 2);
    ofdm_ab_t w8 = OFDM_CFIELD[win_num(g, 9, 4)];
    const int max_k = w24 ? 32 : w16 ? 24 : w12 ? 16 : (w8.a + w8.b) ? 12 : w4 ? 8 : 4;
    int p = dec_head(x, 21, OFDM_LUMA_TAB[win_num(g, 0, 6)], OFDM_DC_STEP * 8, LOW_1 << 2, z1, out);
    if (max_k > 4)  p = dec_group(x, p, out + 4,  4, w4, w4,   LOW << 2,  z);
    if (max_k > 8)  p = dec_group(x, p, out + 8,  4, w8.a, w8.b, step_8(p), z);
    if (max_k > 12) p = dec_group(x, p, out + 12, 4, w12, w12, step_8(p), z);
    if (max_k > 16) p = dec_group(x, p, out + 16, 8, w16, w16, step_16(p), z0);
    if (max_k > 24) dec_group(x, p, out + 24, 8, w24, w24, LOW_HIGH, z0);
    return max_k;
}

/* Are the top bits of all n values 0? They begin at p, behind n signs; the first half has a bits each, the second b */
static int group_odd(bits128_t x, int p, int n, int a, int b) {
    const uint64_t v = bits_from(x, p) << n;
    uint64_t top = 0;
    for (int k = 0; k < n / 2; k++) {
        if (a) top |= v << (k * a);
        if (b) top |= v << (n / 2 * a + k * b);
    }
    return !(top >> 63);
}

static int luma_odd(bits128_t x) {
    const uint64_t g = bits_from(x, 0);
    const ofdm_lw_t lw = OFDM_LUMA_TAB[win_num(g, 0, 6)];
    const ofdm_ab_t w8 = OFDM_CFIELD[win_num(g, 9, 4)];
    const int w4 = win_num(g, 6, 3), w12 = win_num(g, 13, 3), w16 = win_num(g, 16, 3), w24 = win_num(g, 19, 2);
    int p = 25 + lw.L + 3 * lw.w, odd = 0;
    if (p > 88) return 1;                       /* (a long block is cut at its end, so only whole groups tell) */
    if (lw.w) {
        const uint64_t v = bits_from(x, 25 + lw.L);
        odd = !((v | v << lw.w | v << (2 * lw.w)) >> 63);
    }
    if (w4) { const int e = p + 4 + 4 * w4; odd |= e <= 88 && group_odd(x, p, 4, w4, w4); p = e; }
    if (w8.a + w8.b) p += 4 + 2 * (w8.a + w8.b);
    if (w12) { const int e = p + 4 + 4 * w12; odd |= e <= 88 && group_odd(x, p, 4, w12, w12); p = e; }
    if (w16) { const int e = p + 8 + 8 * w16; odd |= e <= 88 && group_odd(x, p, 8, w16, w16); p = e; }
    if (w24) odd |= p + 8 + 8 * w24 <= 88 && group_odd(x, p, 8, w24, w24);
    return odd;
}

unsigned ofdm_row_odd(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells) {
    if (mode->unit.luma != 22) return 0;        /* (known for 720p60's blocks only) */
    const size_t ucells = (size_t)ofdm_unit_cells(mode->unit);
    unsigned odd = 0;
    for (int u = 0; u < mode->units && ((size_t)u + 1) * ucells <= n_cells; u++)
        for (int j = 0; j < 2; j++) odd += (unsigned)luma_odd(block_bits(row_cells + (size_t)u * ucells + 22 * j, 22));
    return odd;
}

int ofdm_luma_odd(const ofdm_mode_t *mode, const uint8_t *block) {
    return mode->unit.luma == 22 && luma_odd(block_bits(block, 22));
}

static int dec_chroma(bits128_t x, int32_t out[16]) {
    zero_t cz1 = { CLOW * 3 / 2, CLOW * 2 };
    zero_t cz4 = { CLOW / 2, CLOW };
    zero_t z0  = { 0, 0 };
    const uint64_t g = bits_from(x, 0);
    int code = win_num(g, 0, 5), w4 = win_num(g, 5, 3), w8 = win_num(g, 8, 2);
    int colour = (code != 0);
    const int max_k = w8 ? 16 : (w4 ? 8 : 4);
    ofdm_lw_t lw_zero = { 0, 0 };
    int p = dec_head(x, 10, colour ? OFDM_LUMA_TAB[code] : lw_zero, OFDM_CDC_STEP * 8, CLOW << 2, colour ? cz1 : z0, out);
    if (max_k > 4) p = dec_group(x, colour ? p : 10, out + 4, 4, w4, w4, CLOW << 1, cz4);
    if (max_k > 8) dec_group(x, p, out + 8, 8, w8, w8, CLOW, z0);
    return max_k;
}

#if defined(__aarch64__)
/* The same as dec_luma/dec_chroma (which stay as the reference and for other hosts), four coefficients at a time. */
typedef struct { int32x4_t l, r; } sh_t;
static sh_t SHW[9], SHAB[16];
static void dec_neon_init(void){
  for(int w=0;w<9;w++){ int32_t l[4]={0,w,2*w,3*w}, r[4]={w-32,w-32,w-32,w-32}; SHW[w].l=vld1q_s32(l);SHW[w].r=vld1q_s32(r);}
  for(int i=0;i<16;i++){ int a=OFDM_CFIELD[i].a,b=OFDM_CFIELD[i].b; int32_t l[4]={0,a,2*a,2*a+b}, r[4]={a-32,a-32,b-32,b-32}; SHAB[i].l=vld1q_s32(l);SHAB[i].r=vld1q_s32(r);}
}
/* 4 coefficients: sg = signs in bits 31..28, m = magnitudes from bit 31 down */
static inline __attribute__((always_inline)) int32x4_t kern4(uint32_t sg, uint32_t m, const sh_t *t, int32_t step, int32_t plus, int32_t minus){
  static const int32_t SG[4]={0,1,2,3};
  const int32x4_t neg = vshrq_n_s32(vreinterpretq_s32_u32(vshlq_u32(vdupq_n_u32(sg), vld1q_s32(SG))),31);
  const int32x4_t mag = vreinterpretq_s32_u32(vshlq_u32(vshlq_u32(vdupq_n_u32(m), t->l), t->r));
  int32x4_t v = vmulq_n_s32(mag, step);
  if (plus | minus) {
    const int32x4_t z = vbslq_s32(vreinterpretq_u32_s32(neg), vdupq_n_s32(minus), vdupq_n_s32(plus));
    v = vbslq_s32(vceqzq_s32(mag), z, v);
  }
  return vsubq_s32(veorq_s32(v, neg), neg);
}
#define GRP4(P,O,T,S,ZP,ZM) do{ const uint64_t g=bits_from(x,(P)); vst1q_s32((O), kern4((uint32_t)(g>>32),(uint32_t)((g<<4)>>32),(T),(S),(ZP),(ZM))); }while(0)
#define GRP8(P,O,W,S) do{ const uint64_t g=bits_from(x,(P)); \
  vst1q_s32((O), kern4((uint32_t)(g>>32),(uint32_t)((g<<8)>>32),&SHW[W],(S),0,0)); \
  vst1q_s32((O)+4, kern4((uint32_t)(g>>28),(uint32_t)((g<<(8+4*(W)))>>32),&SHW[W],(S),0,0)); }while(0)
/* ---- A whole block at once ----
 * What dec_luma_neon / dec_chroma_neon and coef8_to_f16 come to, for the picture's ordinary blocks: nearly all of them
 * have every group, so all groups' places are worked out first and their values then taken side by side, eight at a time
 * in 16 bits (the goggles' A55 runs in order and waited for each group's place, branch and store before the next).
 * The values in steps of 128 (chroma: 20) have 8 bits at most and a shift, so they are exact in float16; times the scale
 * in two parts, the first of them exact too, they are rounded once and come out as through int32 and float: the same
 * bits for every value there is (test/fast_paths_test.c). Not so chroma's larger ones, which go through both. */
typedef struct { int16x4_t plus, more; } zero4_t;        /* what stands for size 0: plus, or for a minus sign plus + more */
static sh_t SHH[9];                                      /* SHW for the three values after a block's mean */
static zero4_t ZG[2], ZC[2];                             /* luma, chroma; [0] a group that is not there */
static int16x8_t FB_UP, FB_HP, FB_HM, FB_CP, FB_CM, FB_CUP, FB_BIT;
static float16_t FB_DC[512], FB_CDC[512], FB_K[4];       /* the mean by its sign and size; the scales' two parts */
static void __attribute__((target("fullfp16"))) fast_init(void) {
    for (int w = 0; w < 9; w++) {
        const int32_t l[4] = { 32, 0, w, 2 * w }, r[4] = { -32, w - 32, w - 32, w - 32 };
        SHH[w].l = vld1q_s32(l); SHH[w].r = vld1q_s32(r);
    }
    for (int i = 0; i < 2; i++) {
        ZG[i].plus = vdup_n_s16((int16_t)(6 * i)); ZG[i].more = vdup_n_s16((int16_t)(2 * i));
        ZC[i].plus = vdup_n_s16((int16_t)i);       ZC[i].more = vdup_n_s16((int16_t)i);
    }
    static const int16_t UP[8] = { 0, 3, 3, 3, 4, 4, 4, 4 }, CUP[8] = { 0, 3, 3, 3, 2, 2, 2, 2 };
    static const int16_t HP[8] = { 0, 3, 3, 3, 0, 0, 0, 0 }, HM[8] = { 0, 1, 1, 1, 0, 0, 0, 0 };
    static const int16_t BIT[8] = { 128, 64, 32, 16, 8, 4, 2, 1 };
    FB_UP = vld1q_s16(UP); FB_CUP = vld1q_s16(CUP); FB_BIT = vld1q_s16(BIT);
    FB_HP = FB_CP = vld1q_s16(HP); FB_HM = FB_CM = vld1q_s16(HM);
    for (int i = 0; i < 512; i++) {
        const int32_t v = (i & 255) * (OFDM_DC_STEP * 8), c = (i & 255) * (OFDM_CDC_STEP * 8);
        FB_DC[i]  = (float16_t)((float)(i & 256 ? -v : v) * (128.0f / 24576.0f));
        FB_CDC[i] = (float16_t)((float)(i & 256 ? -c : c) * (127.0f / 1920.0f));
    }
    FB_K[0] = (float16_t)0.625f; FB_K[1] = (float16_t)(128.0 * 128.0 / 24576.0 - 0.625);
    FB_K[2] = (float16_t)1.25f;  FB_K[3] = (float16_t)(20.0 * 127.0 / 1920.0 - 1.25);
}
/* sizes of two groups of four, m0 and m1 from bit 31 down */
static inline __attribute__((always_inline)) int16x8_t sizes8(uint32_t m0, const sh_t *t0, uint32_t m1, const sh_t *t1) {
    const uint32x4_t a = vshlq_u32(vshlq_u32(vdupq_n_u32(m0), t0->l), t0->r);
    const uint32x4_t b = vshlq_u32(vshlq_u32(vdupq_n_u32(m1), t1->l), t1->r);
    return vreinterpretq_s16_u16(vuzp1q_u16(vreinterpretq_u16_u32(a), vreinterpretq_u16_u32(b)));
}
static inline __attribute__((always_inline)) int16x8_t signs8(uint32_t sg) {
    return vreinterpretq_s16_u16(vtstq_s16(vdupq_n_s16((int16_t)sg), FB_BIT));
}
static inline __attribute__((always_inline)) int16x8_t signed8(int16x8_t v, int16x8_t neg) { return vsubq_s16(veorq_s16(v, neg), neg); }
static inline __attribute__((always_inline)) int16x8_t filled8(int16x8_t mag, int16x8_t neg, int16x8_t up, int16x8_t plus, int16x8_t more) {
    return signed8(vbslq_s16(vceqzq_s16(mag), vaddq_s16(plus, vandq_s16(neg, more)), vshlq_s16(mag, up)), neg);
}
__attribute__((target("fullfp16"))) static inline float16x8_t scaled8(int16x8_t v, float16x4_t k, const int at) {
    const float16x8_t f = vcvtq_f16_s16(v);
    return at ? vfmaq_lane_f16(vmulq_lane_f16(f, k, 2), f, k, 3) : vfmaq_lane_f16(vmulq_lane_f16(f, k, 0), f, k, 1);
}
__attribute__((target("fullfp16"))) static inline float16x8_t chroma8(int16x8_t v) {
    const float32x4_t sc = vdupq_n_f32(127.0f / 1920.0f);
    return vcombine_f16(vcvt_f16_f32(vmulq_f32(vcvtq_f32_s32(vmull_n_s16(vget_low_s16(v), 20)), sc)),
                        vcvt_f16_f32(vmulq_f32(vcvtq_f32_s32(vmull_n_s16(vget_high_s16(v), 20)), sc)));
}

/* the last group is there (its size in the header) */
static inline int luma_whole(bits128_t x) { return ((uint32_t)(x.x >> 96) >> 11 & 3) != 0; }
static inline int chroma_whole(bits128_t x) { return ((uint32_t)(x.x >> 96) >> 22 & 3) != 0; }

static inline __attribute__((always_inline)) bits128_t luma_bits(const uint8_t *cells, int n) {
#if defined(__ARM_FEATURE_DOTPROD)
    if (n > 16 && n <= 24) {        /* four cells' pairs of bits to a byte; the unit's later cells are read along and cut off */
        static const uint8_t SG[16] = { 0, 2, 1, 3, 0, 2, 1, 3, 0, 2, 1, 3, 0, 2, 1, 3 };
        static const uint8_t LV[16] = { 0, 0, 0, 0, 2, 2, 2, 2, 1, 1, 1, 1, 3, 3, 3, 3 };
        const uint8x16_t low = vdupq_n_u8(15), sg = vld1q_u8(SG), lv = vld1q_u8(LV), w = vreinterpretq_u8_u32(vdupq_n_u32(0x01041040u));
        const uint8x16_t a = vandq_u8(vld1q_u8(cells), low), b = vandq_u8(vcombine_u8(vld1_u8(cells + 16), vdup_n_u8(0)), low);
        const uint32x4_t z = vdupq_n_u32(0);
        const uint32x4_t sa = vdotq_u32(z, vqtbl1q_u8(sg, a), w), sb = vdotq_u32(z, vqtbl1q_u8(sg, b), w);
        const uint32x4_t ma = vdotq_u32(z, vqtbl1q_u8(lv, a), w), mb = vdotq_u32(z, vqtbl1q_u8(lv, b), w);
        const uint16x8_t s = vuzp1q_u16(vreinterpretq_u16_u32(sa), vreinterpretq_u16_u32(sb));
        const uint16x8_t m = vuzp1q_u16(vreinterpretq_u16_u32(ma), vreinterpretq_u16_u32(mb));
        const uint64x2_t r = vreinterpretq_u64_u8(vrev64q_u8(vuzp1q_u8(vreinterpretq_u8_u16(s), vreinterpretq_u8_u16(m))));
        const uint64_t cut = ~(uint64_t)0 << (64 - 2 * n), hs = vgetq_lane_u64(r, 0) & cut, hm = vgetq_lane_u64(r, 1) & cut;
        return (bits128_t){ ((unsigned __int128)(hs | (hm >> (2 * n))) << 64) | (hm << (64 - 2 * n)) };
    }
#endif
    return block_bits(cells, n);
}

__attribute__((target("fullfp16"))) static inline __attribute__((always_inline)) void luma_f16(bits128_t x, float16x8_t cv[4]) {
    const uint64_t hi = (uint64_t)(x.x >> 64), lo = (uint64_t)x.x;
    const uint32_t h = (uint32_t)(hi >> 32);
    const int w4 = (h >> 23) & 7, c8 = (h >> 19) & 15, w12 = (h >> 16) & 7, w16 = (h >> 13) & 7, w24 = (h >> 11) & 3;
    const ofdm_ab_t w8 = OFDM_CFIELD[c8];
    const ofdm_lw_t lw = OFDM_LUMA_TAB[h >> 26];
    const int n8 = w8.a + w8.b;
    const int p4 = 25 + lw.L + 3 * lw.w, p8 = p4 + (w4 ? 4 + 4 * w4 : 0), p12 = p8 + (n8 ? 4 + 2 * n8 : 0);
    const int p16 = p12 + (w12 ? 4 + 4 * w12 : 0), p24 = p16 + (w16 ? 8 + 8 * w16 : 0);
    const uint64_t g0 = (hi << 21) | (lo >> 43), g4 = (hi << p4) | ((lo >> 1) >> (63 - p4));      /* (p4 is 57 at most) */
    const uint64_t g8 = bits_from(x, p8), g12 = bits_from(x, p12), g16 = bits_from(x, p16), g24 = bits_from(x, p24);

    const float16x4_t k = vld1_f16(FB_K);
    const int16x8_t n0 = signs8((uint32_t)(g0 >> 60) << 4 | (uint32_t)(g4 >> 60));
    const int16x8_t m0 = sizes8((uint32_t)((g0 << (4 + lw.L)) >> 32), &SHH[lw.w], (uint32_t)((g4 << 4) >> 32), &SHW[w4]);
    const zero4_t *const z4 = &ZG[w4 != 0], *const z8 = &ZG[n8 != 0], *const z12 = &ZG[w12 != 0];
    const int16x8_t v0 = filled8(m0, n0, FB_UP, vcombine_s16(vget_low_s16(FB_HP), z4->plus), vcombine_s16(vget_low_s16(FB_HM), z4->more));
    const uint32_t dc = (uint32_t)(((g0 << 4) >> 1) >> (63 - lw.L)) | (uint32_t)(g0 >> 63) << 8;
    cv[0] = vld1q_lane_f16(&FB_DC[dc], scaled8(v0, k, 0), 0);

    const int16x8_t n1 = signs8((uint32_t)(g8 >> 60) << 4 | (uint32_t)(g12 >> 60));
    const int16x8_t m1 = sizes8((uint32_t)((g8 << 4) >> 32), &SHAB[c8], (uint32_t)((g12 << 4) >> 32), &SHW[w12]);
    const int16x8_t up1 = vcombine_s16(vdup_n_s16((int16_t)(4 + (p8 > 64))), vdup_n_s16((int16_t)(4 + (p12 > 64))));
    cv[1] = scaled8(filled8(m1, n1, up1, vcombine_s16(z8->plus, z12->plus), vcombine_s16(z8->more, z12->more)), k, 0);

    /* steps of 4, 8 or 16 levels after scaling, and nothing stands for size 0 */
    const int16x8_t m2 = sizes8((uint32_t)((g16 << 8) >> 32), &SHW[w16], (uint32_t)((g16 << (8 + 4 * w16)) >> 32), &SHW[w16]);
    const int16x8_t m3 = sizes8((uint32_t)((g24 << 8) >> 32), &SHW[w24], (uint32_t)((g24 << (8 + 4 * w24)) >> 32), &SHW[w24]);
    cv[2] = vcvtq_f16_s16(signed8(vshlq_s16(m2, vdupq_n_s16((int16_t)(2 + (p16 > 48) + (p16 > 64)))), signs8((uint32_t)(g16 >> 56))));
    cv[3] = vcvtq_f16_s16(signed8(vshlq_n_s16(m3, 2), signs8((uint32_t)(g24 >> 56))));
}

/* (a chroma block of the goggles' modes has 36 bits) */
__attribute__((target("fullfp16"))) static inline __attribute__((always_inline)) void chroma_f16(bits128_t x, float16x8_t cv[2]) {
    const uint64_t hi = (uint64_t)(x.x >> 64);
    const uint32_t h = (uint32_t)(hi >> 32);
    const int code = h >> 27, w4 = (h >> 24) & 7, w8 = (h >> 22) & 3;
    const ofdm_lw_t lw = OFDM_LUMA_TAB[code];                 /* code 0: nothing, L = w = 0 */
    const int p4 = code ? 14 + lw.L + 3 * lw.w : 10, p8 = p4 + (w4 ? 4 + 4 * w4 : 0);
    const uint64_t g0 = code ? hi << 10 | (uint64_t)x.x >> 54 : 0u, g4 = bits_from(x, p4), g8 = bits_from(x, p8);
    const float16x4_t k = vld1_f16(FB_K);
    const int16x4_t there = vdup_n_s16((int16_t)-(code != 0));
    const zero4_t *const z4 = &ZC[w4 != 0];
    const int16x8_t n0 = signs8((uint32_t)(g0 >> 60) << 4 | (uint32_t)(g4 >> 60));
    const int16x8_t m0 = sizes8((uint32_t)((g0 << (4 + lw.L)) >> 32), &SHH[lw.w], (uint32_t)((g4 << 4) >> 32), &SHW[w4]);
    const int16x8_t v0 = filled8(m0, n0, FB_CUP, vcombine_s16(vand_s16(vget_low_s16(FB_CP), there), z4->plus), vcombine_s16(vand_s16(vget_low_s16(FB_CM), there), z4->more));
    const uint32_t dc = (uint32_t)(((g0 << 4) >> 1) >> (63 - lw.L)) | (uint32_t)(g0 >> 63) << 8;
    cv[0] = vld1q_lane_f16(&FB_CDC[dc], chroma8(v0), 0);
    const int16x8_t m1 = sizes8((uint32_t)((g8 << 8) >> 32), &SHW[w8], (uint32_t)((g8 << (8 + 4 * w8)) >> 32), &SHW[w8]);
    cv[1] = scaled8(signed8(vshlq_n_s16(m1, 1), signs8((uint32_t)(g8 >> 56))), k, 1);
}

static int dec_luma_neon(bits128_t x, int32_t out[32]) {
    const uint32_t h=(uint32_t)(x.x>>96);
    const int w4=(h>>23)&7, c8=(h>>19)&15, w12=(h>>16)&7, w16=(h>>13)&7, w24=(h>>11)&3;
    const ofdm_ab_t w8=OFDM_CFIELD[c8];
    const int max_k = w24 ? 32 : w16 ? 24 : w12 ? 16 : (w8.a + w8.b) ? 12 : w4 ? 8 : 4;
    const ofdm_lw_t lw=OFDM_LUMA_TAB[h>>26];
    /* head: s dc, s x3, L, 3*w */
    const uint64_t hd=bits_from(x,21);
    const int32_t dm=(int32_t)(((hd<<4)>>1)>>(63-lw.L))*(OFDM_DC_STEP*8);
    vst1q_s32(out+1, kern4((uint32_t)((hd<<1)>>32),(uint32_t)((hd<<(4+lw.L))>>32),&SHW[lw.w],LOW_1<<2,LOW_1*3/2,LOW_1*2)); /* out[4] overwritten below */
    out[0]=(int64_t)hd<0?-dm:dm;
    int p=25+lw.L+3*lw.w;
    const int32x4_t zero=vdupq_n_s32(0);
    if(max_k>4){ if(w4){GRP4(p,out+4,&SHW[w4],LOW<<2,LOW*3/2,LOW*2);p+=4+4*w4;} else vst1q_s32(out+4,zero); }
    if(max_k>8){ if(w8.a+w8.b){GRP4(p,out+8,&SHAB[c8],step_8(p),LOW*3/2,LOW*2);p+=4+2*(w8.a+w8.b);} else vst1q_s32(out+8,zero); }
    if(max_k>12){ if(w12){GRP4(p,out+12,&SHW[w12],step_8(p),LOW*3/2,LOW*2);p+=4+4*w12;} else vst1q_s32(out+12,zero); }
    if(max_k>16){ if(w16){GRP8(p,out+16,w16,step_16(p));p+=8+8*w16;} else {vst1q_s32(out+16,zero);vst1q_s32(out+20,zero);} }
    if(max_k>24) GRP8(p,out+24,w24,LOW_HIGH);
    return max_k;
}
static int dec_chroma_neon(bits128_t x, int32_t out[16]) {
    const uint32_t h=(uint32_t)(x.x>>96);
    const int code=h>>27, w4=(h>>24)&7, w8=(h>>22)&3, colour=code!=0;
    const int max_k = w8?16:(w4?8:4);
    const int32x4_t zero=vdupq_n_s32(0);
    int p=10;
    if(colour){
      const ofdm_lw_t lw=OFDM_LUMA_TAB[code];
      const uint64_t hd=bits_from(x,10);
      const int32_t dm=(int32_t)(((hd<<4)>>1)>>(63-lw.L))*(OFDM_CDC_STEP*8);
      vst1q_s32(out+1, kern4((uint32_t)((hd<<1)>>32),(uint32_t)((hd<<(4+lw.L))>>32),&SHW[lw.w],CLOW<<2,CLOW*3/2,CLOW*2));
      out[0]=(int64_t)hd<0?-dm:dm;
      p=14+lw.L+3*lw.w;
    } else vst1q_s32(out,zero);
    if(max_k>4){ if(w4){GRP4(p,out+4,&SHW[w4],CLOW<<1,CLOW/2,CLOW);p+=4+4*w4;} else vst1q_s32(out+4,zero); }
    if(max_k>8) GRP8(p,out+8,w8,CLOW);
    return max_k;
}
#endif

static float   g_dct_d[8][8];
static float   g_dct_d2[8][16];
static float   g_dct_ch[6][8];
static float   g_dct_cv[5][2];
static uint8_t g_dct_at[8][8];
#if defined(__aarch64__)
static float16_t g_dct_d_h[8][8];
static float16_t g_dct_ch_h[6][8];
static float16_t g_dct_cv_h[5][2];
#endif
static int     g_dct_ready = 0;

void ofdm_blocks_init(void) {
    if (g_dct_ready) return;
    for (int k = 0; k < 8; k++) {
        double norm = sqrt(2.0 / 8.0) / (k ? 1.0 : sqrt(2.0));
        for (int n = 0; n < 8; n++)
            g_dct_d[k][n] = (float)(norm * cos(M_PI * (n + 0.5) * k / 8.0));
        for (int m = 0; m < 16; m++)
            g_dct_d2[k][m] = (float)(norm * cos(M_PI * (((m - 0.5) / 2.0) + 0.5) * k / 8.0));
    }
    for (int u = 0; u <= 5; u++) {
        for (int x = 0; x < 8; x++)
            g_dct_ch[u][x] = 0.5f * (g_dct_d2[u][2 * x] + g_dct_d2[u][2 * x + 1]);
    }
    for (int v = 0; v <= 4; v++) {
        for (int i = 0; i < 2; i++)
            g_dct_cv[v][i] = 0.5f * (g_dct_d[v][2 * i] + g_dct_d[v][2 * i + 1]);
    }
#if defined(__aarch64__)
    for (int k = 0; k < 8; k++)
        for (int n = 0; n < 8; n++)
            g_dct_d_h[k][n] = (float16_t)g_dct_d[k][n];
    for (int u = 0; u <= 5; u++)
        for (int x = 0; x < 8; x++)
            g_dct_ch_h[u][x] = (float16_t)g_dct_ch[u][x];
    for (int v = 0; v <= 4; v++)
        for (int i = 0; i < 2; i++)
            g_dct_cv_h[v][i] = (float16_t)g_dct_cv[v][i];
#endif
    for (int k = 0; k < 64; k++)
        g_dct_at[OFDM_ZIGZAG[k].v][OFDM_ZIGZAG[k].u] = (uint8_t)k;
#if defined(__aarch64__)
    dec_neon_init();
    fast_init();
#endif
    g_dct_ready = 1;
}

static inline void idct_8x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 32; k++) c[k] = (float)coef[k] * scale;
    for (int k = 32; k < 64; k++) c[k] = 0.0f;
    ofdm_f4 sum[7][2];
    const float *h = &g_dct_d[0][0];
    for (int v = 0; v <= 6; v++) {
        for (int n = 0; n < 2; n++) {
            ofdm_f4 acc = ofdm_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 7; u++)
                acc += ofdm_load4(h + u * 8 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 2; n++) {
            ofdm_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i] + sum[6][n] * g_dct_d[6][i];
            ofdm_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i]
                        + sum[5][n] * g_dct_d[5][i];
            ofdm_f4 top = even + odd, bot = even - odd;
            ofdm_store4(o + i * stride + 4 * n, top);
            ofdm_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline void idct_16x8(const int32_t *coef, float scale, float *o, ptrdiff_t stride) {
    float c[64];
    for (int k = 0; k < 16; k++) c[k] = (float)coef[k] * scale;
    for (int k = 16; k < 64; k++) c[k] = 0.0f;
    ofdm_f4 sum[5][4];
    const float *h = &g_dct_d2[0][0];
    for (int v = 0; v <= 4; v++) {
        for (int n = 0; n < 4; n++) {
            ofdm_f4 acc = ofdm_load4(h + 4 * n) * c[g_dct_at[v][0]];
            for (int u = 1; u + v <= 5; u++)
                acc += ofdm_load4(h + u * 16 + 4 * n) * c[g_dct_at[v][u]];
            sum[v][n] = acc;
        }
    }
    for (int i = 0; i < 4; i++) {
        for (int n = 0; n < 4; n++) {
            ofdm_f4 even = sum[0][n] * g_dct_d[0][i] + sum[2][n] * g_dct_d[2][i]
                        + sum[4][n] * g_dct_d[4][i];
            ofdm_f4 odd  = sum[1][n] * g_dct_d[1][i] + sum[3][n] * g_dct_d[3][i];
            ofdm_f4 top = even + odd, bot = even - odd;
            ofdm_store4(o + i * stride + 4 * n, top);
            ofdm_store4(o + (7 - i) * stride + 4 * n, bot);
        }
    }
}

static inline uint8_t clip_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)v;
}

static void decode_row_ycbcr(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                             float Y[8][OFDM_MAX_W], float Cb[8][OFDM_MAX_W], float Cr[8][OFDM_MAX_W]) {
    int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = ofdm_unit_cells(mode->unit);
    uint8_t pad[80];
    int32_t coef[32];
    for (int u = 0; u < mode->units; u++) {
        size_t at = (size_t)u * (size_t)ucells;
        const uint8_t *unit = row_cells + at;
        if (at + (size_t)ucells > n_cells) {
            memset(pad, 0, (size_t)ucells);
            if (at < n_cells) memcpy(pad, row_cells + at, n_cells - at);
            unit = pad;
        }
        for (int j = 0; j < 2; j++) {
            const int mk = dec_luma(block_bits(unit + lc * j, lc), coef);
            for (int k = mk; k < 32; k++) coef[k] = 0;
            idct_8x8(coef, 128.0f / 24576.0f, &Y[0][u * 16 + 8 * j], OFDM_MAX_W);
            const int mkc = dec_chroma(block_bits(unit + 2 * lc + cc * j, cc), coef);
            for (int k = mkc; k < 16; k++) coef[k] = 0;
            idct_16x8(coef, 127.0f / 1920.0f, j ? &Cr[0][u * 16] : &Cb[0][u * 16], OFDM_MAX_W);
        }
    }
}

#if !defined(__aarch64__)
static void nv12_store_row(int w, int r, float Y[8][OFDM_MAX_W], float Cb[8][OFDM_MAX_W], float Cr[8][OFDM_MAX_W],
                           uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    for (int i = 0; i < 8; i++) {
        uint8_t *yp = y_dst + (size_t)(r * 8 + i) * (size_t)stride;
        for (int x = 0; x < w; x++) yp[x] = clip_u8(128.0f + Y[i][x]);
    }
    for (int i = 0; i < 8; i += 2) {
        uint8_t *uvp = uv_dst + (size_t)(r * 4 + i / 2) * (size_t)stride;
        for (int x = 0; x < w; x += 2) {
            float cb = 0.25f * (Cb[i][x] + Cb[i][x + 1] + Cb[i + 1][x] + Cb[i + 1][x + 1]);
            float cr = 0.25f * (Cr[i][x] + Cr[i][x + 1] + Cr[i + 1][x] + Cr[i + 1][x + 1]);
            uvp[x]     = clip_u8(128.0f + cb);
            uvp[x + 1] = clip_u8(128.0f + cr);
        }
    }
}
#endif

#if defined(__aarch64__)
OFDM_FP16 static inline float16x4_t coef4_to_f16(const int32_t *coef, float32x4_t sc) {
    return vcvt_f16_f32(vmulq_f32(vcvtq_f32_s32(vld1q_s32(coef)), sc));
}

OFDM_FP16 static inline float16x8_t coef8_to_f16(const int32_t *coef, float32x4_t sc) {
    return vcombine_f16(coef4_to_f16(coef, sc), coef4_to_f16(coef + 4, sc));
}

/* all: the last eight values count */
OFDM_FP16 static inline __attribute__((always_inline)) void idct_8x8_all(float16x8_t cv0, float16x8_t cv1, float16x8_t cv2, float16x8_t cv3, int all,
                                         const float16x8_t dd[8], const float16x4_t drow[7], uint8_t *y_dst, int stride) {
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);
    float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
    s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
    s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
    s0 = vfmaq_laneq_f16(s0, dd[4], cv1, 6);
    s0 = vfmaq_laneq_f16(s0, dd[5], cv1, 7);

    float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
    s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
    s1 = vfmaq_laneq_f16(s1, dd[3], cv1, 5);
    s1 = vfmaq_laneq_f16(s1, dd[4], cv2, 0);

    float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 3), dd[1], cv1, 0);
    s2 = vfmaq_laneq_f16(s2, dd[2], cv1, 4);
    s2 = vfmaq_laneq_f16(s2, dd[3], cv2, 1);

    float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 1), dd[1], cv1, 3);
    s3 = vfmaq_laneq_f16(s3, dd[2], cv2, 2);

    float16x8_t s4 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 2), dd[1], cv2, 3);
    s4 = vfmaq_laneq_f16(s4, dd[2], cv2, 7);

    const float16x8_t s5 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv2, 4), dd[1], cv2, 6);
    const float16x8_t s6 = vmulq_laneq_f16(dd[0], cv2, 5);

    if (all) {
        s0 = vfmaq_laneq_f16(s0, dd[6], cv3, 3);
        s0 = vfmaq_laneq_f16(s0, dd[7], cv3, 4);
        s1 = vfmaq_laneq_f16(s1, dd[5], cv3, 2);
        s1 = vfmaq_laneq_f16(s1, dd[6], cv3, 5);
        s2 = vfmaq_laneq_f16(s2, dd[4], cv3, 1);
        s2 = vfmaq_laneq_f16(s2, dd[5], cv3, 6);
        s3 = vfmaq_laneq_f16(s3, dd[3], cv3, 0);
        s3 = vfmaq_laneq_f16(s3, dd[4], cv3, 7);
    }

    const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2], d3 = drow[3], d4 = drow[4], d5 = drow[5], d6 = drow[6];
#define IDCT8_ROW7(I) do {                                                                                  \
        float16x8_t even = vfmaq_lane_f16(off, s0, d0, I);                                                 \
        even = vfmaq_lane_f16(even, s2, d2, I);                                                            \
        even = vfmaq_lane_f16(even, s4, d4, I);                                                            \
        even = vfmaq_lane_f16(even, s6, d6, I);                                                            \
        float16x8_t odd = vmulq_lane_f16(s1, d1, I);                                                        \
        odd = vfmaq_lane_f16(odd, s3, d3, I);                                                              \
        odd = vfmaq_lane_f16(odd, s5, d5, I);                                                              \
        const uint8x8_t top = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                             \
        const uint8x8_t bot = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                             \
        vst1_u8(y_dst + (size_t)(I) * (size_t)stride, top);                                                 \
        vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, bot);                                           \
    } while (0)
    IDCT8_ROW7(0); IDCT8_ROW7(1); IDCT8_ROW7(2); IDCT8_ROW7(3);
#undef IDCT8_ROW7
}

OFDM_FP16 static inline void idct_8x8_u8_f16(const int32_t *coef, int max_k, const float16x8_t dd[8],
                                            const float16x4_t drow[7], uint8_t *y_dst, int stride) {
    const float32x4_t sc = vdupq_n_f32(128.0f / 24576.0f);
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);

#define IDCT8_ROW3(I) do {                                                                                  \
        const float16x8_t even = vfmaq_lane_f16(vfmaq_lane_f16(off, s0, d0, I), s2, d2, I);                 \
        const float16x8_t odd  = vmulq_lane_f16(s1, d1, I);                                                 \
        vst1_u8(y_dst + (size_t)(I) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd))));    \
        vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)))); \
    } while (0)

    if (max_k <= 4) {
        const float16x4_t c4 = coef4_to_f16(coef, sc);
        const float16x8_t s0 = vfmaq_lane_f16(vmulq_lane_f16(dd[0], c4, 0), dd[1], c4, 1);
        const float16x8_t s1 = vmulq_lane_f16(dd[0], c4, 2);
        const float16x8_t s2 = vmulq_lane_f16(dd[0], c4, 3);
        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2];
        IDCT8_ROW3(0); IDCT8_ROW3(1); IDCT8_ROW3(2); IDCT8_ROW3(3);
        return;
    }

    const float16x8_t cv0 = coef8_to_f16(coef, sc);
    if (max_k <= 8) {
        /* Zigzag k = 0..7 only populates v = 0..2 with u + v <= 3. */
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
        const float16x8_t s2 = vmulq_laneq_f16(dd[0], cv0, 3);
        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2];
        IDCT8_ROW3(0); IDCT8_ROW3(1); IDCT8_ROW3(2); IDCT8_ROW3(3);
        return;
    }
#undef IDCT8_ROW3

    const float16x8_t cv1 = (max_k <= 12)
                          ? vcombine_f16(coef4_to_f16(coef + 8, sc), vdup_n_f16((float16_t)0.0f))
                          : coef8_to_f16(coef + 8, sc);
    if (max_k <= 16) {
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 0), dd[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dd[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dd[3], cv0, 6);
        s0 = vfmaq_laneq_f16(s0, dd[4], cv1, 6);
        s0 = vfmaq_laneq_f16(s0, dd[5], cv1, 7);

        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 2), dd[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dd[2], cv0, 7);
        s1 = vfmaq_laneq_f16(s1, dd[3], cv1, 5);

        float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv0, 3), dd[1], cv1, 0);
        s2 = vfmaq_laneq_f16(s2, dd[2], cv1, 4);

        const float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], cv1, 1), dd[1], cv1, 3);
        const float16x8_t s4 = vmulq_laneq_f16(dd[0], cv1, 2);

        const float16x4_t d0 = drow[0], d1 = drow[1], d2 = drow[2], d3 = drow[3], d4 = drow[4];
#define IDCT8_ROW5(I) do {                                                                                  \
            float16x8_t even = vfmaq_lane_f16(off, s0, d0, I);                                             \
            even = vfmaq_lane_f16(even, s2, d2, I);                                                        \
            even = vfmaq_lane_f16(even, s4, d4, I);                                                        \
            const float16x8_t odd = vfmaq_lane_f16(vmulq_lane_f16(s1, d1, I), s3, d3, I);                  \
            vst1_u8(y_dst + (size_t)(I) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)))); \
            vst1_u8(y_dst + (size_t)(7 - (I)) * (size_t)stride, vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)))); \
        } while (0)
        IDCT8_ROW5(0); IDCT8_ROW5(1); IDCT8_ROW5(2); IDCT8_ROW5(3);
#undef IDCT8_ROW5
        return;
    }

    const float16x8_t cv2 = coef8_to_f16(coef + 16, sc);
    idct_8x8_all(cv0, cv1, cv2, max_k > 24 ? coef8_to_f16(coef + 24, sc) : cv2, max_k > 24, dd, drow, y_dst, stride);
}

OFDM_FP16 static inline __attribute__((always_inline)) void idct_8x4_all(float16x8_t cv0, float16x8_t cv1, const float16x8_t dc[6], const float16x4_t cvh[5], uint8x8_t out_rows[4]) {
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);
    float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 0), dc[1], cv0, 1);
    s0 = vfmaq_laneq_f16(s0, dc[2], cv0, 5);
    s0 = vfmaq_laneq_f16(s0, dc[3], cv0, 6);
    s0 = vfmaq_laneq_f16(s0, dc[4], cv1, 6);
    s0 = vfmaq_laneq_f16(s0, dc[5], cv1, 7);

    float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 2), dc[1], cv0, 4);
    s1 = vfmaq_laneq_f16(s1, dc[2], cv0, 7);
    s1 = vfmaq_laneq_f16(s1, dc[3], cv1, 5);

    float16x8_t s2 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 3), dc[1], cv1, 0);
    s2 = vfmaq_laneq_f16(s2, dc[2], cv1, 4);

    const float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv1, 1), dc[1], cv1, 3);
    const float16x8_t s4 = vmulq_laneq_f16(dc[0], cv1, 2);

#define IDCT4_ROW5(I) do {                                                                                  \
        float16x8_t even = vfmaq_lane_f16(off, s0, cvh[0], I);                                              \
        even = vfmaq_lane_f16(even, s2, cvh[2], I);                                                         \
        even = vfmaq_lane_f16(even, s4, cvh[4], I);                                                         \
        const float16x8_t odd = vfmaq_lane_f16(vmulq_lane_f16(s1, cvh[1], I), s3, cvh[3], I);               \
        out_rows[I]     = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                                 \
        out_rows[3 - I] = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                                 \
    } while (0)
    IDCT4_ROW5(0); IDCT4_ROW5(1);
#undef IDCT4_ROW5
}

OFDM_FP16 static inline void idct_8x4_u8_f16(const int32_t *coef, int max_k, const float16x8_t dc[6],
                                            const float16x4_t cvh[5], uint8x8_t out_rows[4]) {
    const float32x4_t sc = vdupq_n_f32(127.0f / 1920.0f);
    const float16x8_t off = vdupq_n_f16((float16_t)128.0f);

#define IDCT4_ROW3(I) do {                                                                                  \
        const float16x8_t even = vfmaq_lane_f16(vfmaq_lane_f16(off, s0, cvh[0], I), s2, cvh[2], I);         \
        const float16x8_t odd  = vmulq_lane_f16(s1, cvh[1], I);                                             \
        out_rows[I]     = vqmovun_s16(vcvtq_s16_f16(vaddq_f16(even, odd)));                                \
        out_rows[3 - I] = vqmovun_s16(vcvtq_s16_f16(vsubq_f16(even, odd)));                                \
    } while (0)

    if (max_k <= 4) {
        const float16x4_t c4 = coef4_to_f16(coef, sc);
        const float16x8_t s0 = vfmaq_lane_f16(vmulq_lane_f16(dc[0], c4, 0), dc[1], c4, 1);
        const float16x8_t s1 = vmulq_lane_f16(dc[0], c4, 2);
        const float16x8_t s2 = vmulq_lane_f16(dc[0], c4, 3);
        IDCT4_ROW3(0); IDCT4_ROW3(1);
        return;
    }

    const float16x8_t cv0 = coef8_to_f16(coef, sc);
    if (max_k <= 8) {
        float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 0), dc[1], cv0, 1);
        s0 = vfmaq_laneq_f16(s0, dc[2], cv0, 5);
        s0 = vfmaq_laneq_f16(s0, dc[3], cv0, 6);
        float16x8_t s1 = vfmaq_laneq_f16(vmulq_laneq_f16(dc[0], cv0, 2), dc[1], cv0, 4);
        s1 = vfmaq_laneq_f16(s1, dc[2], cv0, 7);
        const float16x8_t s2 = vmulq_laneq_f16(dc[0], cv0, 3);
        IDCT4_ROW3(0); IDCT4_ROW3(1);
        return;
    }
#undef IDCT4_ROW3

    const float16x8_t cv1 = (max_k <= 12)
                          ? vcombine_f16(coef4_to_f16(coef + 8, sc), vdup_n_f16((float16_t)0.0f))
                          : coef8_to_f16(coef + 8, sc);
    idct_8x4_all(cv0, cv1, dc, cvh, out_rows);
}

/* ---- What a block's doubted bits would do to it (fpvDROID blocks.cpp Damage): d = the doubted bits laid out as the
 * stream's, v = the block's values. A sign bit moves its value by twice itself, a bit of a size by its place's worth of
 * steps, a bit of the header (which moves every field after it) by what such a bit does on average; each with a chance
 * of 0.2. The RMS change of the block's pixels, in levels. */
static const float LUMA_HEADER[21] = { 70.5f, 61.9f, 53.5f, 42.3f, 43.9f, 34.7f, 94.9f, 41.1f, 25.9f, 20.9f, 14.2f,
                                       16.7f, 15.0f, 67.2f, 13.6f, 9.3f, 15.4f, 3.6f, 2.4f, 0.2f, 0.2f };
static const float CHROMA_HEADER[10] = { 51.7f, 41.6f, 22.9f, 13.7f, 11.2f, 26.1f, 4.5f, 3.1f, 0.1f, 0.1f };

static inline __attribute__((always_inline)) int32x4_t dmg4(uint32_t sg, uint32_t m, const sh_t *t, int32_t step, const int32_t *v) {
    static const int32_t SG[4] = { 0, 1, 2, 3 };
    const int32x4_t s = vshrq_n_s32(vreinterpretq_s32_u32(vshlq_u32(vdupq_n_u32(sg), vld1q_s32(SG))), 31);
    const int32x4_t mag = vreinterpretq_s32_u32(vshlq_u32(vshlq_u32(vdupq_n_u32(m), t->l), t->r));
    return vmlaq_n_s32(vandq_s32(s, vshlq_n_s32(vabsq_s32(vld1q_s32(v)), 1)), mag, step);
}
#define DMG4(P, O, T, S) do { const uint64_t g = bits_from(d, (P)); \
        sum = vaddq_s32(sum, dmg4((uint32_t)(g >> 32), (uint32_t)((g << 4) >> 32), (T), (S), (O))); } while (0)
#define DMG8(P, O, W, S) do { const uint64_t g = bits_from(d, (P)); \
        sum = vaddq_s32(sum, dmg4((uint32_t)(g >> 32), (uint32_t)((g << 8) >> 32), &SHW[W], (S), (O))); \
        sum = vaddq_s32(sum, dmg4((uint32_t)(g >> 28), (uint32_t)((g << (8 + 4 * (W))) >> 32), &SHW[W], (S), (O) + 4)); } while (0)

static inline float dmg_header(uint32_t top, int n, const float *cost) {
    float h = 0.0f;
    for (uint32_t b = top >> (32 - n); b; b &= b - 1u) h += cost[n - 1 - __builtin_ctz(b)];
    return h;
}

static float dmg_luma(bits128_t x, bits128_t d, const int32_t *v) {
    if (!d.x) return 0.0f;
    const uint32_t h = (uint32_t)(x.x >> 96);
    const int w4 = (h >> 23) & 7, c8 = (h >> 19) & 15, w12 = (h >> 16) & 7, w16 = (h >> 13) & 7, w24 = (h >> 11) & 3;
    const ofdm_ab_t w8 = OFDM_CFIELD[c8];
    const ofdm_lw_t lw = OFDM_LUMA_TAB[h >> 26];
    const uint64_t hd = bits_from(d, 21);
    int32x4_t sum = dmg4((uint32_t)((hd << 1) >> 32), (uint32_t)((hd << (4 + lw.L)) >> 32), &SHW[lw.w], LOW_1 << 2, v + 1);
    sum = vsetq_lane_s32(0, sum, 3);
    const int32_t dc = (int32_t)(((hd << 4) >> 1) >> (63 - lw.L)) * (OFDM_DC_STEP * 8) + (int32_t)(hd >> 63) * 2 * abs(v[0]);
    int p = 25 + lw.L + 3 * lw.w;
    if (w4)          { DMG4(p, v + 4, &SHW[w4], LOW << 2);      p += 4 + 4 * w4; }
    if (w8.a + w8.b) { DMG4(p, v + 8, &SHAB[c8], step_8(p));    p += 4 + 2 * (w8.a + w8.b); }
    if (w12)         { DMG4(p, v + 12, &SHW[w12], step_8(p));   p += 4 + 4 * w12; }
    if (w16)         { DMG8(p, v + 16, w16, step_16(p));        p += 8 + 8 * w16; }
    if (w24)         { DMG8(p, v + 24, w24, LOW_HIGH); }
    return 0.2f * ((float)(vaddvq_s32(sum) + dc) * (128.0f / 24576.0f / 8.0f) + dmg_header((uint32_t)(d.x >> 96), 21, LUMA_HEADER));
}

static float dmg_chroma(bits128_t x, bits128_t d, const int32_t *v) {
    if (!d.x) return 0.0f;
    const uint32_t h = (uint32_t)(x.x >> 96);
    const int code = h >> 27, w4 = (h >> 24) & 7, w8 = (h >> 22) & 3;
    int32x4_t sum = vdupq_n_s32(0);
    int32_t dc = 0;
    int p = 10;
    if (code) {
        const ofdm_lw_t lw = OFDM_LUMA_TAB[code];
        const uint64_t hd = bits_from(d, 10);
        sum = dmg4((uint32_t)((hd << 1) >> 32), (uint32_t)((hd << (4 + lw.L)) >> 32), &SHW[lw.w], CLOW << 2, v + 1);
        sum = vsetq_lane_s32(0, sum, 3);
        dc = (int32_t)(((hd << 4) >> 1) >> (63 - lw.L)) * (OFDM_CDC_STEP * 8) + (int32_t)(hd >> 63) * 2 * abs(v[0]);
        p = 14 + lw.L + 3 * lw.w;
    }
    if (w4) { DMG4(p, v + 4, &SHW[w4], CLOW << 1); p += 4 + 4 * w4; }
    if (w8) DMG8(p, v + 8, w8, CLOW);
    return 0.2f * ((float)(vaddvq_s32(sum) + dc) * (127.0f / 1920.0f / 8.0f) + dmg_header((uint32_t)(d.x >> 96), 10, CHROMA_HEADER));
}

#define HIDE_FRAMES  2
#define HIDE_COLOUR_FRAMES 4
#define HIDE_AGREE   20.0f     /* levels, RMS: two receptions do not go wrong alike, so colour that near is right */
#define HIDE_RUIN    2.5f      /* times the limit: nothing of the block is left, so it is kept away for longer */
#define HIDE_RUIN_FRAMES 6
#define HIDE_NOTHING 255

static inline uint8_t unit_doubts(const uint8_t *u, int n, uint8_t of) {
    uint8x16_t o = vld1q_u8(u + n - 16);
    for (int c = 0; c + 16 <= n; c += 16) o = vorrq_u8(o, vld1q_u8(u + c));
    return vmaxvq_u8(vandq_u8(o, vdupq_n_u8(of)));
}
/* Whether a block's doubts can add up to a limit: one in its first cells (header and mean), or a sign. Size bits of the
 * other values alone come to a few levels, and most doubted blocks have no more than one or two of those. */
static inline int matters(const uint8_t *b, int n, int first) {
    uint8x8_t sg = vorr_u8(vld1_u8(b + n - 8), vld1_u8(b));
    if (n > 16) sg = vorr_u8(sg, vld1_u8(b + 8));
    uint64_t head;
    memcpy(&head, b, 8);
    if (first < 8) head &= (1ull << (8 * first)) - 1u;
    return ((vget_lane_u64(vreinterpret_u64_u8(sg), 0) & 0x1010101010101010ull) | (head & 0x3030303030303030ull)) != 0;
}
static inline int same_cells(const uint8_t *a, const uint8_t *b, int n) {
    uint8_t o = 0;
    for (int c = 0; c < n; c++) o |= (uint8_t)(a[c] ^ b[c]);
    return !(o & 0x0fu);
}
/* a block's coefficients, zeros past those sent (chroma_far compares all 16) */
static inline int chroma_of(const uint8_t *cells, int cc, int32_t out[16]) {
    const int mk = dec_chroma_neon(block_bits(cells, cc), out);
    for (int k = mk; k < 16; k += 4) vst1q_s32(out + k, vdupq_n_s32(0));
    return mk;
}
static int chroma_far(const int32_t *a, const int32_t *b) {
    float32x4_t s = vdupq_n_f32(0.0f);
    for (int k = 0; k < 16; k += 4) {
        const float32x4_t e = vcvtq_f32_s32(vsubq_s32(vld1q_s32(a + k), vld1q_s32(b + k)));
        s = vfmaq_f32(s, e, e);
    }
    const float lim = HIDE_AGREE * 8.0f * 1920.0f / 127.0f;
    return vaddvq_f32(s) > lim * lim;
}

typedef struct { int32_t l[2][32], c[2][16]; int ml[2], mc[2]; } unit_coef_t;

/* A unit with doubted cells: its four blocks' coefficients, each as it came (and then remembered) or as last shown.
 * The rules are fpvDROID's (blocks.cpp keep; HIDE_RUIN is not): a luma block and the unit's colour go together, because noise comes in
 * bursts; a colour block by itself on less doubt and for longer, since old colour shows far less than a standing block. */
static void __attribute__((noinline)) unit_keep(const ofdm_hide_t *h, size_t n, const uint8_t *unit, int lc, int cc, unit_coef_t *q) {
    static const uint8_t PAIR[16] = { 0, 3, 12, 15, 0, 3, 12, 15, 0, 3, 12, 15, 0, 3, 12, 15 };
    const int uc = 2 * (lc + cc);
    uint8_t *const age = h->age + 4 * n, *const was = h->shown + (size_t)uc * n, *const came = h->came + (size_t)uc * n;
    uint8_t dd[96];
    const uint8x16_t pair = vld1q_u8(PAIR);
    for (int c = 0; c < uc; c += 16) {                      /* (reads up to 15 bytes on: unit is in a buffer with room) */
        vst1q_u8(dd + c, vqtbl1q_u8(pair, vshrq_n_u8(vld1q_u8(unit + c), 4)));
    }
    float dl[2], dc[2];
    for (int j = 0; j < 2; j++) {
        const bits128_t xc = block_bits(unit + 2 * lc + cc * j, cc), xl = block_bits(unit + lc * j, lc);
        q->mc[j] = chroma_of(unit + 2 * lc + cc * j, cc, q->c[j]);
        dc[j] = matters(unit + 2 * lc + cc * j, cc, 4) ? dmg_chroma(xc, block_bits(dd + 2 * lc + cc * j, cc), q->c[j]) : 0.0f;
        q->ml[j] = dec_luma_neon(xl, q->l[j]);
        dl[j] = matters(unit + lc * j, lc, 8) ? dmg_luma(xl, block_bits(dd + lc * j, lc), q->l[j]) : 0.0f;
    }
    const float colour = dc[0] + dc[1];
    const int whole[2] = { dl[0] + colour > h->limit, dl[1] + colour > h->limit }, any = whole[0] | whole[1];
    for (int j = 0; j < 2; j++) {
        uint8_t *const wl = was + lc * j, *const wc = was + 2 * lc + cc * j, *const pc = came + 2 * lc + cc * j;
        const uint8_t *const ul = unit + lc * j, *const ucb = unit + 2 * lc + cc * j;
        if (whole[j] && age[j] < (dl[j] + colour > HIDE_RUIN * h->limit ? HIDE_RUIN_FRAMES : HIDE_FRAMES)) {
            age[j]++;
            q->ml[j] = dec_luma_neon(block_bits(wl, lc), q->l[j]);
        } else {
            age[j] = 0;
            memcpy(wl, ul, (size_t)lc);
        }
        int keep = (any || dc[j] > h->colour) && age[2 + j] < HIDE_COLOUR_FRAMES && !same_cells(ucb, wc, cc);
        if (keep) {
            int32_t old[16], other[16];
            const int mo = chroma_of(wc, cc, old);
            keep = chroma_far(q->c[j], old);
            if (keep && age[2 + j] > 0) {
                chroma_of(pc, cc, other);
                keep = chroma_far(q->c[j], other);
            }
            if (keep) {
                memcpy(pc, ucb, (size_t)cc);
                memcpy(q->c[j], old, sizeof old);
                q->mc[j] = mo;
            }
        }
        if (keep) {
            age[2 + j]++;
        } else {
            age[2 + j] = 0;
            memcpy(wc, ucb, (size_t)cc);
        }
    }
}

/* ---- Softening (ofdm_hide_t soft) ----
 * What a cell's doubted pair of sign bits costs the block on average, in levels: LUMA_HEADER / CHROMA_HEADER and the mean's
 * sign and first size bits, at a chance of 0.2. The sign bits lead every block's stream, so the header and the mean are in
 * them; the level bits carry the fine detail and are left as they came. Cells past 19 (the shortest luma block): 0. */
static const uint8_t SOFT_LUMA[24] = { 26, 19, 16, 27, 9, 6, 16, 5, 4, 1, 20, 4, 10, 6, 2, 2, 2, 2, 1, 0, 0, 0, 0, 0 };
static const uint8_t SOFT_CHROMA[8] = { 19, 7, 7, 2, 0, 10, 2, 6 };
#define SOFT_LUMA_LIMIT   16
#define SOFT_CHROMA_LIMIT 4

static inline int soft_luma(const uint8_t *b) {
    const uint8x16_t s = vdupq_n_u8(OFDM_DOUBT_SIGN);
    return vaddlvq_u8(vandq_u8(vtstq_u8(vld1q_u8(b), s), vld1q_u8(SOFT_LUMA)))
         + vaddlv_u8(vand_u8(vtst_u8(vld1_u8(b + 16), vget_low_u8(s)), vld1_u8(SOFT_LUMA + 16)));
}
static inline int soft_chroma(const uint8_t *b) {
    return vaddlv_u8(vand_u8(vtst_u8(vld1_u8(b), vdup_n_u8(OFDM_DOUBT_SIGN)), vld1_u8(SOFT_CHROMA)));
}
static inline int32_t median3(int32_t a, int32_t b, int32_t c) {
    const int32_t lo = a < b ? a : b, hi = a < b ? b : a;
    return c < lo ? lo : c > hi ? hi : c;
}
/* a luma block's mean and first three ripples, as dec_luma_neon */
static inline void dec_luma_head(bits128_t x, int32_t out[4]) {
    const ofdm_lw_t lw = OFDM_LUMA_TAB[(uint32_t)(x.x >> 122)];
    const uint64_t hd = bits_from(x, 21);
    const int32_t dm = (int32_t)(((hd << 4) >> 1) >> (63 - lw.L)) * (OFDM_DC_STEP * 8);
    const int32x4_t v = kern4((uint32_t)((hd << 1) >> 32), (uint32_t)((hd << (4 + lw.L)) >> 32), &SHW[lw.w], LOW_1 << 2, LOW_1 * 3 / 2, LOW_1 * 2);
    vst1q_s32(out, vextq_s32(vdupq_n_s32((int64_t)hd < 0 ? -dm : dm), v, 3));
}

static void __attribute__((noinline)) unit_soften(const ofdm_hide_t *h, int row, int u, const uint8_t *unit, int lc, int cc, unit_coef_t *q) {
    int32_t *const at = h->mean + 4 * ((size_t)row * (size_t)h->units + (size_t)u);
    const int32_t *const up = row ? at - 4 * h->units : NULL, *const left = u ? at - 4 : NULL;
    const int s0 = soft_luma(unit), s1 = soft_luma(unit + lc), bad = (s0 > SOFT_LUMA_LIMIT) | (s1 > SOFT_LUMA_LIMIT);
    for (int j = 0; j < 2; j++) {
        int32_t *const v = q->l[j];
        const bits128_t x = block_bits(unit + lc * j, lc);
        if ((j ? s1 : s0) > SOFT_LUMA_LIMIT) {
            dec_luma_head(x, v);
            const int32_t a = up ? up[j] : v[0], b = j ? at[0] : left ? left[1] : a;
            v[0] = median3(v[0], a, b);
            for (int k = 1; k < 4; k++) v[k] /= 2;
            q->ml[j] = 4;
        } else {
            q->ml[j] = dec_luma_neon(x, v);
        }
        at[j] = v[0];
    }
    for (int j = 0; j < 2; j++) {
        int32_t *const v = q->c[j];
        const uint8_t *const b = unit + 2 * lc + cc * j;
        q->mc[j] = dec_chroma_neon(block_bits(b, cc), v);
        if (bad || soft_chroma(b) > SOFT_CHROMA_LIMIT) {
            const int32_t a = up ? up[2 + j] : 0, l = left ? left[2 + j] : a;
            v[0] = median3(v[0], a, l);
            v[1] = v[2] = v[3] = 0;
            q->mc[j] = 4;
        }
        at[2 + j] = v[0];
    }
}

/* ---- Mending (ofdm_hide_t graded) ----
 * A wrong bit in a block's header or mean ruins it, and nearly all wrong sign bits are among those the receiver was unsure
 * of (92 in 100). So where a block with such bits does not fit the picture above and left of it, the same bits are read
 * again with one of them turned, and the reading that fits best, for what it takes to believe it, is taken.
 * Where that still fits badly it is mixed with the softened block. Only bits of the picture being received are used: the
 * picture before is never looked at. The numbers were found with a real recording and flight pictures under noise and fading. */
static const float M_SCALE = 18.0f, M_HALF = 38.0f;    /* a step of s levels at the edges costs SCALE * s / (s + HALF), as a log-likelihood */
static const float M_MEAN = 2.4f, M_RIPPLE = 1.8f;     /* sizes are as small as they can be: the first bit of the mean's and one of the ripples' is set */
static const float M_HARM = 2.0f, M_LOOK = 2.0f;       /* looked at from this harm expected, and from this cost on */
static const float M_NEAR = 7.5f;                      /* a reading with edges this good is taken at once */
static const float M_WELL = 2.5f, M_ROUNDS = 1.0f;     /* with more rounds, more bits are turned together, unless it is this good */
static const float M_BITS = 5.0f;                      /* turned at most, one at a time */
static const float M_SOFT = 1.5f, M_MIX = 0.5f;        /* what the softened block costs to begin with; how sharply the two are mixed */
static const float M_LIMIT = 14.0f, M_CSOFT = 0.9f;    /* softened unseen from this harm on; colour: from this step and ripples on, in levels */
/* Time, in tenths of a microsecond of a Cortex-A55 at 1.2 GHz (estimated): given at a row's start and with each unit, saved
 * up at most; KEEN: how much worse a block must be to be looked at when none is left. Some 28 us a row, of 186 from one to
 * the next. */
static const float M_START = 100.0f, M_SPARE = 3.0f, M_SAVED = 700.0f, M_KEEN = 4.0f;
#define T_EDGES 2
#define T_LIST  5
#define T_FULL  5
#define T_HEAD  2
#define T_SOFT  4
typedef struct { uint8_t at[16]; float cost[16]; int n; } doubts_t;
typedef struct { float16x8_t top, side; } edges_t;
typedef struct {
    const float16x8_t *dd; const float16x4_t *drow;
    const uint8_t *above, *left;            /* the line over the block; the column before it, 16 bytes a line; NULL: none */
    float16x8_t up, lt;                     /* the same, once needed */
    float16x4_t first;                      /* the first four values' bases in the corner */
    float scale;
    int spare;
} luma_at_t;

/* The doubted among a block's most telling sign bits: the least sure first, then in the order of the cells `from`, which is
 * that of the damage. cost: what it takes to believe the other value (measured: wrong 40, 21, 8 times in 100). */
static inline void doubts_of(uint8x16_t cells, uint8x16_t from, uint32_t not_these, int most, doubts_t *l) {
    static const float COST[4] = { 0.0f, 2.5f, 1.3f, 0.4f };
    static const uint8_t BITS[16] = { 1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128 };
    const uint8x16_t i = vandq_u8(vshrq_n_u8(cells, 4), vdupq_n_u8(3)), q = vshrq_n_u8(cells, 6), bits = vld1q_u8(BITS);
    const uint8x16_t a = vzip1q_u8(i, q), b = vzip2q_u8(i, q), p0 = vshlq_n_u8(from, 1), p1 = vaddq_u8(p0, vdupq_n_u8(1));
    uint8_t at[32];
    vst1q_u8(at, vzip1q_u8(p0, p1));
    vst1q_u8(at + 16, vzip2q_u8(p0, p1));
    int n = 0;
    for (int grade = 3; grade > 0; grade--) {
        const uint8x16_t g = vdupq_n_u8((uint8_t)grade);
        uint8x16_t s = vpaddq_u8(vandq_u8(vceqq_u8(a, g), bits), vandq_u8(vceqq_u8(b, g), bits));
        s = vpaddq_u8(s, s);
        s = vpaddq_u8(s, s);
        uint32_t m = vgetq_lane_u32(vreinterpretq_u32_u8(s), 0) & ~not_these;
        for (; m && n < most; m &= m - 1u) { l->at[n] = at[__builtin_ctz(m)]; l->cost[n++] = COST[grade]; }
    }
    l->n = n;
}
static inline void luma_doubts(const uint8_t *b, int most, doubts_t *l) {
    static const uint8_t FROM[16] = { 3, 0, 12, 10, 1, 6, 2, 13, 4, 11, 14, 5, 7, 8, 15, 16 };
    const uint8x16_t from = vld1q_u8(FROM);
    const uint8x16x2_t t = { { vld1q_u8(b), vcombine_u8(vld1_u8(b + 16), vdup_n_u8(0)) } };
    doubts_of(vqtbl2q_u8(t, from), from, 1u << 6, most, l);      /* bit 20, the header's last, moves nothing */
}

/* what a block's head says against it: see M_MEAN */
static inline float head_odd(bits128_t x, int at, ofdm_lw_t lw) {
    const uint64_t g = bits_from(x, at);
    return (lw.L && !win_at(g, 4) ? M_MEAN : 0.0f)
         + (lw.w && !(win_at(g, 4 + lw.L) | win_at(g, 4 + lw.L + lw.w) | win_at(g, 4 + lw.L + 2 * lw.w)) ? M_RIPPLE : 0.0f);
}
/* A block's upper line and left column: its inverse transform (idct_8x8_u8_f16), but for these two only. */
OFDM_FP16 static inline __attribute__((always_inline)) void edges_of(const int32_t *v, int mk, const luma_at_t *a, edges_t *e) {
    const float32x4_t sc = vdupq_n_f32(128.0f / 24576.0f);
    const float16x8_t *const dd = a->dd;
    const float16x8_t c0 = mk > 4 ? coef8_to_f16(v, sc) : vcombine_f16(coef4_to_f16(v, sc), vdup_n_f16((float16_t)0.0f));
    float16x8_t s0 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], c0, 0), dd[1], c0, 1), s1 = vmulq_laneq_f16(dd[0], c0, 2);
    float16x8_t s2 = vmulq_laneq_f16(dd[0], c0, 3), top = vdupq_n_f16((float16_t)128.0f), side = top;
#define EDGE(S, V) do { top = vfmaq_lane_f16(top, S, a->drow[V], 0); side = vfmaq_laneq_f16(side, dd[V], S, 0); } while (0)
    if (mk > 4) {
        s0 = vfmaq_laneq_f16(vfmaq_laneq_f16(s0, dd[2], c0, 5), dd[3], c0, 6);
        s1 = vfmaq_laneq_f16(vfmaq_laneq_f16(s1, dd[1], c0, 4), dd[2], c0, 7);
    }
    if (mk > 8) {
        const float16x8_t c1 = mk > 12 ? coef8_to_f16(v + 8, sc) : vcombine_f16(coef4_to_f16(v + 8, sc), vdup_n_f16((float16_t)0.0f));
        s0 = vfmaq_laneq_f16(vfmaq_laneq_f16(s0, dd[4], c1, 6), dd[5], c1, 7);
        s1 = vfmaq_laneq_f16(s1, dd[3], c1, 5);
        s2 = vfmaq_laneq_f16(vfmaq_laneq_f16(s2, dd[1], c1, 0), dd[2], c1, 4);
        float16x8_t s3 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], c1, 1), dd[1], c1, 3), s4 = vmulq_laneq_f16(dd[0], c1, 2);
        if (mk > 16) {
            const float16x8_t c2 = coef8_to_f16(v + 16, sc);
            s1 = vfmaq_laneq_f16(s1, dd[4], c2, 0);
            s2 = vfmaq_laneq_f16(s2, dd[3], c2, 1);
            s3 = vfmaq_laneq_f16(s3, dd[2], c2, 2);
            s4 = vfmaq_laneq_f16(vfmaq_laneq_f16(s4, dd[1], c2, 3), dd[2], c2, 7);
            const float16x8_t s5 = vfmaq_laneq_f16(vmulq_laneq_f16(dd[0], c2, 4), dd[1], c2, 6), s6 = vmulq_laneq_f16(dd[0], c2, 5);
            if (mk > 24) {
                const float16x8_t c3 = coef8_to_f16(v + 24, sc);
                s0 = vfmaq_laneq_f16(vfmaq_laneq_f16(s0, dd[6], c3, 3), dd[7], c3, 4);
                s1 = vfmaq_laneq_f16(vfmaq_laneq_f16(s1, dd[5], c3, 2), dd[6], c3, 5);
                s2 = vfmaq_laneq_f16(vfmaq_laneq_f16(s2, dd[4], c3, 1), dd[5], c3, 6);
                s3 = vfmaq_laneq_f16(vfmaq_laneq_f16(s3, dd[3], c3, 0), dd[4], c3, 7);
            }
            EDGE(s5, 5); EDGE(s6, 6);
        }
        EDGE(s3, 3); EDGE(s4, 4);
    }
    EDGE(s0, 0); EDGE(s1, 1); EDGE(s2, 2);
#undef EDGE
    e->top = top;
    e->side = side;
}
/* moves the edges by a change of the first four values: the mean, across, down, down twice as fast */
OFDM_FP16 static inline __attribute__((always_inline)) void edges_move(edges_t *e, const int32_t *now, const int32_t *was, const luma_at_t *a) {
    const float16x4_t d = vcvt_f16_f32(vmulq_n_f32(vcvtq_f32_s32(vsubq_s32(vld1q_s32(now), vld1q_s32(was))), 128.0f / 24576.0f));
    const float16x4_t c = vmul_f16(d, a->first), k = vmul_f16(d, vget_low_f16(a->dd[0]));        /* (dd[0] is flat) */
    const float16x8_t c0 = vdupq_lane_f16(c, 0);
    e->top  = vfmaq_lane_f16(vaddq_f16(e->top, vaddq_f16(c0, vaddq_f16(vdupq_lane_f16(c, 2), vdupq_lane_f16(c, 3)))), a->dd[1], k, 1);
    e->side = vfmaq_lane_f16(vfmaq_lane_f16(vaddq_f16(e->side, vaddq_f16(c0, vdupq_lane_f16(c, 1))), a->dd[1], k, 2), a->dd[2], k, 3);
}
/* what the picture around says against a block: the mean step over the two edges (M_SCALE), and a mean out of range */
OFDM_FP16 static inline __attribute__((always_inline)) float edges_cost(const edges_t *b, const luma_at_t *a, int32_t mean) {
    const float16x8_t z = vdupq_n_f16((float16_t)0.0f), w = vdupq_n_f16((float16_t)255.0f);
    float16x8_t e = z;
    if (a->above) e = vabdq_f16(vminq_f16(vmaxq_f16(b->top, z), w), a->up);
    if (a->left)  e = vaddq_f16(e, vabdq_f16(vminq_f16(vmaxq_f16(b->side, z), w), a->lt));
    e = vpaddq_f16(e, e);
    e = vpaddq_f16(e, e);
    e = vpaddq_f16(e, e);
    const float s = (float)vgetq_lane_f16(e, 0) * a->scale, m = fabsf((float)mean) * (128.0f / 24576.0f / 8.0f);
    return M_SCALE * s / (s + M_HALF) + (m > 130.0f ? 0.2f * (m - 130.0f) : 0.0f);
}

/* soft_luma for graded cells: the harm their bits would do, in levels, by how often they are wrong */
static inline float soft_graded(const uint8_t *b) {
    static const uint8_t OFTEN[16] = { 0, 2, 5, 10, 2, 4, 7, 12, 5, 7, 10, 15, 10, 12, 15, 20 };       /* of 25 */
    const uint8x16_t o = vld1q_u8(OFTEN), g = vqtbl1q_u8(o, vshrq_n_u8(vld1q_u8(b), 4));
    const uint8x8_t h = vqtbl1_u8(o, vshr_n_u8(vld1_u8(b + 16), 4));
    const uint16x8_t s = vmlal_u8(vmull_u8(vget_low_u8(g), vld1_u8(SOFT_LUMA)), vget_high_u8(g), vld1_u8(SOFT_LUMA + 8));
    return (float)vaddvq_u16(vmlal_u8(s, h, vld1_u8(SOFT_LUMA + 16))) * 0.2f;
}
float ofdm_luma_harm(const uint8_t *block, int graded) { return graded ? soft_graded(block) : (float)soft_luma(block); }
/* OFDM_DOUBT_CELL (the slicer's doubts) as doubted level bits, or with sign as both: what they would do to the block, as Hide's
 * dmg_luma / dmg_chroma reckon it from the block's own values */
static inline bits128_t cell_doubt_bits(const uint8_t *b, int n, int sign) {
    uint8_t d[32];
    const uint8_t m = sign ? 15u : 12u;
    for (int i = 0; i < n; i++) d[i] = (b[i] & OFDM_DOUBT_CELL) ? m : 0u;
    for (int i = n; i < 32; i++) d[i] = 0u;
    return block_bits(d, n);
}
float ofdm_luma_damage(const uint8_t *block, int lc, int sign) {
    const bits128_t d = cell_doubt_bits(block, lc, sign);
    if (!d.x) return 0.0f;
    int32_t v[32];
    const bits128_t x = block_bits(block, lc);
    (void)dec_luma_neon(x, v);
    return dmg_luma(x, d, v);
}
float ofdm_chroma_damage(const uint8_t *block, int cc, int sign) {
    const bits128_t d = cell_doubt_bits(block, cc, sign);
    if (!d.x) return 0.0f;
    int32_t v[16];
    const bits128_t x = block_bits(block, cc);
    (void)dec_chroma_neon(x, v);
    return dmg_chroma(x, d, v);
}
float ofdm_chroma_harm(const uint8_t *block, int graded) {
    static const uint8_t OFTEN[16] = { 0, 2, 5, 10, 2, 4, 7, 12, 5, 7, 10, 15, 10, 12, 15, 20 };       /* of 25, as in soft_graded */
    if (!graded) return (float)soft_chroma(block);
    return (float)vaddvq_u16(vmull_u8(vqtbl1_u8(vld1q_u8(OFTEN), vshr_n_u8(vld1_u8(block), 4)), vld1_u8(SOFT_CHROMA))) * 0.2f;
}
/* Draws a luma block with doubted cells into px (16 bytes a line); returns its mean. up, lt: those above and left of it. */
OFDM_FP16 static int32_t __attribute__((noinline)) mend_luma(const uint8_t *b, int lc, luma_at_t *a, const int32_t *up, const int32_t *lt, uint8_t *px) {
    int32_t v[32], w[32], head[4];
    bits128_t x = block_bits(b, lc);
    int mk = dec_luma_neon(x, v);
    doubts_t l;
    edges_t e;
    float best = 0.0f;
    l.n = 0;
    const float harm = soft_graded(b);
    if (harm > M_HARM && (a->above || a->left) && a->spare > 0) {
        a->scale = a->above && a->left ? 1.0f / 16.0f : 1.0f / 8.0f;
        if (a->above) a->up = vcvtq_f16_u16(vmovl_u8(vld1_u8(a->above)));
        if (a->left) {
            const uint8_t *q = a->left, o[8] = { q[0], q[16], q[32], q[48], q[64], q[80], q[96], q[112] };
            a->lt = vcvtq_f16_u16(vmovl_u8(vld1_u8(o)));
        }
        a->spare -= T_EDGES;
        edges_of(v, mk, a, &e);
        best = edges_cost(&e, a, v[0]) + head_odd(x, 21, OFDM_LUMA_TAB[(uint32_t)(x.x >> 122)]);
        if (best > M_LOOK + M_KEEN * (1.0f - (float)a->spare / M_SAVED)) { a->spare -= T_LIST; luma_doubts(b, (int)M_BITS, &l); }
        if (!l.n) {
            idct_8x8_u8_f16(v, mk, a->dd, a->drow, px, 16);
            return v[0];
        }
    } else {                                                /* no time, or nothing to go by: softened by its doubts alone */
        if (harm > M_LIMIT) {
            v[0] = median3(v[0], up ? *up : v[0], lt ? *lt : up ? *up : v[0]);
            for (int k = 1; k < 4; k++) v[k] /= 2;
            mk = 4;
        }
        idct_8x8_u8_f16(v, mk, a->dd, a->drow, px, 16);
        return v[0];
    }
    float paid = 0.0f;
    uint32_t turned = 0;
    vst1q_s32(head, vld1q_s32(v));
    for (int round = 0; round < (int)M_ROUNDS && best > M_WELL; round++) {
        const bits128_t from = x;
        const edges_t efrom = e;
        const ofdm_lw_t lw = OFDM_LUMA_TAB[(uint32_t)(from.x >> 122)];
        const int end = 25 + lw.L + 3 * lw.w;
        const int32x4_t hfrom = vld1q_s32(head);
        int at = -1;
        for (int i = 0; i < l.n && a->spare > 0; i++) {
            const int p = l.at[i], light = p >= 21 && p < end;        /* the mean or a ripple: the rest of the block stays */
            float cost = paid + l.cost[i];
            if ((turned >> i & 1u) || cost >= best) continue;
            bits128_t y = from;
            y.x ^= (unsigned __int128)1 << (127 - p);
            cost += head_odd(y, 21, light ? lw : OFDM_LUMA_TAB[(uint32_t)(y.x >> 122)]);
            if (cost >= best) continue;
            edges_t t;
            int mw = mk;
            if (light) {
                a->spare -= T_HEAD;
                int32_t was[4];
                vst1q_s32(was, hfrom);
                dec_luma_head(y, w);
                t = efrom;
                edges_move(&t, w, was, a);
            } else {
                a->spare -= T_FULL;
                mw = dec_luma_neon(y, w);
                edges_of(w, mw, a, &t);
            }
            const float odds = cost;
            cost += edges_cost(&t, a, w[0]);
            if (cost < best) {
                best = cost; at = i; x = y; e = t; mk = mw;
                vst1q_s32(head, vld1q_s32(w));
                if (cost < odds + M_NEAR) break;
            }
        }
        if (at < 0) break;
        paid += l.cost[at];
        turned |= 1u << at;
    }
    if (turned) mk = dec_luma_neon(x, v);
    if (best >= M_SOFT) {                                   /* mixed with it softened, by how well the two fit */
        a->spare -= T_SOFT;
        dec_luma_head(block_bits(b, lc), w);
        w[0] = median3(w[0], up ? *up : w[0], lt ? *lt : up ? *up : w[0]);
        for (int k = 1; k < 4; k++) w[k] /= 2;
        edges_of(w, 4, a, &e);
        const float d = M_MIX * (M_SOFT + edges_cost(&e, a, 0) - best);
        const int32_t m = (int32_t)(128.0f - 128.0f * d / (1.0f + fabsf(d)));                   /* its part, of 256 */
        vst1q_s32(w + 4, vdupq_n_s32(0));
        vst1q_s32(v, vshrq_n_s32(vmlaq_n_s32(vmulq_n_s32(vld1q_s32(v), 256 - m), vld1q_s32(w), m), 8));
        for (int k = 4; k < mk; k += 4) vst1q_s32(v + k, vshrq_n_s32(vmulq_n_s32(vld1q_s32(v + k), 256 - m), 8));
    }
    idct_8x8_u8_f16(v, mk, a->dd, a->drow, px, 16);
    return v[0];
}

/* A colour block with doubted cells: turning bits gains nothing here, so it is flat with the median of the means unless it fits. */
static inline int mend_chroma(const uint8_t *b, int cc, const int32_t *up, const int32_t *lt, int32_t v[16]) {
    const int mk = dec_chroma_neon(block_bits(b, cc), v);
    const uint64_t sure = vget_lane_u64(vreinterpret_u64_u8(vand_u8(vld1_u8(b), vdup_n_u8(0xf0))), 0);
    if (!(sure & 0xffffff00ffffffffull)) return mk;
    const int32_t u = up ? *up : 0, l = lt ? *lt : u;
    const float s = (0.5f * (float)(abs(v[0] - u) + abs(v[0] - l)) + 2.0f * (float)(abs(v[1]) + abs(v[2]) + abs(v[3]))) * (127.0f / 1920.0f / 8.0f);
    if (s < M_CSOFT) return mk;
    v[0] = median3(v[0], u, l);
    v[1] = v[2] = v[3] = 0;
    return 4;
}

OFDM_FP16 static void decode_row_mend(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells, int row, int to,
                                     uint8_t *y_dst, uint8_t *uv_dst, int stride, const ofdm_hide_t *hide) {
    float16x8_t dd[8], dc[6];
    float16x4_t drow[7], cvh[5];
    for (int u = 0; u < 8; u++) dd[u] = vld1q_f16(g_dct_d_h[u]);
    for (int u = 0; u < 7; u++) drow[u] = vld1_f16(g_dct_d_h[u]);
    for (int u = 0; u < 6; u++) dc[u] = vld1q_f16(g_dct_ch_h[u]);
    for (int u = 0; u < 5; u++) {
        const float16_t tmp[4] = { g_dct_cv_h[u][0], g_dct_cv_h[u][1], 0, 0 };
        cvh[u] = vld1_f16(tmp);
    }
    const float r = g_dct_d[0][0], corner[4] = { r * r, r * g_dct_d[1][0], r * g_dct_d[1][0], r * g_dct_d[2][0] };
    const float16x4_t first = vcvt_f16_f32(vld1q_f32(corner));
    const int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = ofdm_unit_cells(mode->unit);
    uint8_t *const y_row = y_dst + (size_t)(to * 8) * (size_t)stride, *const uv_row = uv_dst + (size_t)(to * 4) * (size_t)stride;
    uint8_t *const line = hide->line + 16u * (size_t)row * (size_t)mode->units;
    uint32_t *const drawn = hide->drawn;
    const int hurry = __atomic_load_n(&hide->hurry, __ATOMIC_RELAXED);
    uint8_t pad[96], two[2][128];                           /* this unit's luma and the one's before */
    int spare = (int)M_START;
    for (int u = 0; u < mode->units; u++) {
        const size_t off = (size_t)u * (size_t)ucells;
        const uint8_t *unit = row_cells + off;
        const int whole = off + (size_t)ucells <= n_cells;
        if (!whole) {
            memset(pad, 0, (size_t)ucells);
            if (off < n_cells) memcpy(pad, row_cells + off, n_cells - off);
            unit = pad;
        }
        int32_t *const m = hide->mean + 4 * ((size_t)row * (size_t)mode->units + (size_t)u);
        /* the row above may be another thread's: only what it has drawn of this picture counts */
        const int above = row && __atomic_load_n(&drawn[row - 1], __ATOMIC_ACQUIRE) > (hide->pic << 8 | (uint32_t)u)
                              && __atomic_load_n(&drawn[row - 1], __ATOMIC_RELAXED) >> 8 == hide->pic;
        const int32_t *const up = above ? m - 4 * mode->units : NULL, *const lt = u ? m - 4 : NULL;
        uint8_t *const px = two[u & 1], *const was = two[~u & 1];
        uint8x8_t cb[4], cr[4];
        int32_t v[32], c[2][16];
        int ck[2];
        spare += (int)M_SPARE;
        if (spare > (int)M_SAVED) spare = (int)M_SAVED;
        if (hurry) spare = 0;
        if (whole && unit_doubts(unit, ucells, 0xf0)) {
            for (int j = 0; j < 2; j++) {
                luma_at_t a = { .dd = dd, .drow = drow, .first = first, .spare = spare,
                                .above = above ? line - 16 * mode->units + 16 * u + 8 * j : NULL, .left = j ? px + 7 : u ? was + 15 : NULL };
                m[j] = mend_luma(unit + lc * j, lc, &a, up ? up + j : NULL, j ? m : lt ? lt + 1 : NULL, px + 8 * j);
                spare = a.spare;
            }
            for (int j = 0; j < 2; j++)
                ck[j] = mend_chroma(unit + 2 * lc + cc * j, cc, up ? up + 2 + j : NULL, lt ? lt + 2 + j : NULL, c[j]);
        } else {
            for (int j = 0; j < 2; j++) {
                const int mk = dec_luma_neon(block_bits(unit + lc * j, lc), v);
                idct_8x8_u8_f16(v, mk, dd, drow, px + 8 * j, 16);
                m[j] = v[0];
                ck[j] = dec_chroma_neon(block_bits(unit + 2 * lc + cc * j, cc), c[j]);
            }
        }
        m[2] = c[0][0];
        m[3] = c[1][0];
        for (int i = 0; i < 8; i++) vst1q_u8(y_row + (size_t)i * (size_t)stride + 16u * (size_t)u, vld1q_u8(px + 16 * i));
        vst1q_u8(line + 16 * u, vld1q_u8(px + 112));
        idct_8x4_u8_f16(c[0], ck[0], dc, cvh, cb);
        idct_8x4_u8_f16(c[1], ck[1], dc, cvh, cr);
        for (int i = 0; i < 4; i++) {
            const uint8x8x2_t uv = { { cb[i], cr[i] } };
            vst2_u8(uv_row + (size_t)i * (size_t)stride + 16u * (size_t)u, uv);
        }
        __atomic_store_n(&drawn[row], hide->pic << 8 | (uint32_t)(u + 1), __ATOMIC_RELEASE);
    }
}

OFDM_FP16 void ofdm_decode_row_nv12_hide(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells, int row, int to,
                                        uint8_t *y_dst, uint8_t *uv_dst, int stride, const ofdm_hide_t *hide) {
    if (!g_dct_ready) ofdm_blocks_init();
    if (row < 0 || row >= mode->rows) return;
    static const uint8_t NONE[(OFDM_MAX_W / 16) * 66] = { 0 };
    if (!row_cells) { n_cells = 0; row_cells = NONE; }
    if (hide && hide->soft && hide->graded) { decode_row_mend(mode, row_cells, n_cells, row, to, y_dst, uv_dst, stride, hide); return; }
    float16x8_t dd[8], dc[6];
    float16x4_t drow[7], cvh[5];
    for (int u = 0; u < 8; u++) dd[u] = vld1q_f16(g_dct_d_h[u]);
    for (int u = 0; u < 7; u++) drow[u] = vld1_f16(g_dct_d_h[u]);
    for (int u = 0; u < 6; u++) dc[u] = vld1q_f16(g_dct_ch_h[u]);
    for (int u = 0; u < 5; u++) {
        const float16_t tmp[4] = { g_dct_cv_h[u][0], g_dct_cv_h[u][1], 0, 0 };
        cvh[u] = vld1_f16(tmp);
    }
    const int lc = mode->unit.luma, cc = mode->unit.chroma, ucells = ofdm_unit_cells(mode->unit);
    uint8_t pad[96];
    int32_t coef[32];
    unit_coef_t q;
    uint8_t *const y_row  = y_dst  + (size_t)(to * 8) * (size_t)stride;
    uint8_t *const uv_row = uv_dst + (size_t)(to * 4) * (size_t)stride;
    for (int u = 0; u < mode->units; u++) {
        const size_t at = (size_t)u * (size_t)ucells;
        const uint8_t *unit = row_cells + at;
        if (at + (size_t)ucells > n_cells) {
            memset(pad, 0, (size_t)ucells);
            if (at < n_cells) memcpy(pad, row_cells + at, n_cells - at);
            unit = pad;
        }
        const size_t nu = (size_t)row * (size_t)mode->units + (size_t)u;
        uint8x8_t cb_rows[4], cr_rows[4];
        int kept = 0;
        int32_t *const mean = hide && hide->soft ? hide->mean + 4 * nu : NULL;
        if (mean) {
            if (unit != pad && unit_doubts(unit, ucells, OFDM_DOUBT_SIGN)) {     /* (the rest may be OFDM_SYMBOL_*) */
                unit_soften(hide, row, u, unit, lc, cc, &q);
                kept = 1;
            }
        } else if (hide) {
            uint8_t *const was = hide->shown + nu * (size_t)ucells, *const age = hide->age + 4 * nu;
            if (unit == pad) {                              /* (some of) it never came: as it was, however long that was ago */
                if (age[0] != HIDE_NOTHING) unit = was;
            } else if (unit_doubts(unit, ucells, OFDM_DOUBT_ALL) && age[0] != HIDE_NOTHING) {
                const uint8_t *from = unit;
                if (u + 2 > mode->units) { memcpy(pad, unit, (size_t)ucells); from = pad; }   /* nothing to read on into */
                unit_keep(hide, nu, from, lc, cc, &q);
                kept = 1;
            } else {
                memcpy(was, unit, (size_t)ucells);
                memset(age, 0, 4);
            }
        }
        if (kept) {
            for (int j = 0; j < 2; j++)
                idct_8x8_u8_f16(q.l[j], q.ml[j], dd, drow, y_row + (size_t)u * 16u + (size_t)j * 8u, stride);
            idct_8x4_u8_f16(q.c[0], q.mc[0], dc, cvh, cb_rows);
            idct_8x4_u8_f16(q.c[1], q.mc[1], dc, cvh, cr_rows);
        } else if (!mean) {
            /* a block without its last group, one in twenty, goes the old way: -ffast-math rounds its shorter IDCT
             * differently, so not even the same values would give the same picture */
            float16x8_t cv[4];
            for (int j = 0; j < 2; j++) {
                const bits128_t x = luma_bits(unit + lc * j, lc);
                uint8_t *const to8 = y_row + (size_t)u * 16u + (size_t)j * 8u;
                if (luma_whole(x)) {
                    luma_f16(x, cv);
                    idct_8x8_all(cv[0], cv[1], cv[2], cv[3], 1, dd, drow, to8, stride);
                } else {
                    const int mk = dec_luma_neon(x, coef);
                    idct_8x8_u8_f16(coef, mk, dd, drow, to8, stride);
                }
            }
            for (int j = 0; j < 2; j++) {
                const bits128_t x = block_bits(unit + 2 * lc + cc * j, cc);
                if (chroma_whole(x)) {
                    chroma_f16(x, cv);
                    idct_8x4_all(cv[0], cv[1], dc, cvh, j ? cr_rows : cb_rows);
                } else {
                    const int mk = dec_chroma_neon(x, coef);
                    idct_8x4_u8_f16(coef, mk, dc, cvh, j ? cr_rows : cb_rows);
                }
            }
        } else {
        for (int j = 0; j < 2; j++) {
            const int mk = dec_luma_neon(block_bits(unit + lc * j, lc), coef);
            mean[j] = coef[0];
            idct_8x8_u8_f16(coef, mk, dd, drow, y_row + (size_t)u * 16u + (size_t)j * 8u, stride);
        }
        const int mk_cb = dec_chroma_neon(block_bits(unit + 2 * lc, cc), coef);
        mean[2] = coef[0];
        idct_8x4_u8_f16(coef, mk_cb, dc, cvh, cb_rows);
        const int mk_cr = dec_chroma_neon(block_bits(unit + 2 * lc + cc, cc), coef);
        mean[3] = coef[0];
        idct_8x4_u8_f16(coef, mk_cr, dc, cvh, cr_rows);
        }
        for (int i = 0; i < 4; i++) {
            const uint8x8x2_t uv = { { cb_rows[i], cr_rows[i] } };
            vst2_u8(uv_row + (size_t)i * (size_t)stride + (size_t)u * 16u, uv);
        }
    }
}

void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    ofdm_decode_row_nv12_hide(mode, row_cells, n_cells, row, row, y_dst, uv_dst, stride, NULL);
}
#else
/* other hosts (tests): nothing is hidden */
float ofdm_luma_harm(const uint8_t *block, int graded) { (void)block; (void)graded; return 0.0f; }
float ofdm_luma_damage(const uint8_t *block, int lc, int sign) { (void)block; (void)lc; (void)sign; return 0.0f; }
float ofdm_chroma_damage(const uint8_t *block, int cc, int sign) { (void)block; (void)cc; (void)sign; return 0.0f; }
float ofdm_chroma_harm(const uint8_t *block, int graded) { (void)block; (void)graded; return 0.0f; }
void ofdm_decode_row_nv12_hide(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells, int row, int to,
                              uint8_t *y_dst, uint8_t *uv_dst, int stride, const ofdm_hide_t *hide) {
    (void)hide; (void)row;
    ofdm_decode_row_nv12(mode, row_cells, row_cells ? n_cells : 0u, to, y_dst, uv_dst, stride);
}

void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) ofdm_blocks_init();
    if (row < 0 || row >= mode->rows) return;
    float Y[8][OFDM_MAX_W], Cb[8][OFDM_MAX_W], Cr[8][OFDM_MAX_W];
    decode_row_ycbcr(mode, row_cells, n_cells, Y, Cb, Cr);
    nv12_store_row(mode->w, row, Y, Cb, Cr, y_dst, uv_dst, stride);
}
#endif

int ofdm_hide_init(ofdm_hide_t *h) {
    const size_t units = (size_t)OFDM_MAX_ROWS * (OFDM_MAX_W / 16), cells = units * 66u;
    memset(h, 0, sizeof *h);
    h->mem = (uint8_t *)calloc(1, units * (4u + 4u * sizeof(int32_t) + 16u) + OFDM_MAX_ROWS * sizeof(uint32_t) + 2u * cells + 64u);
    if (!h->mem) return -1;
    h->mean = (int32_t *)h->mem;
    h->drawn = (uint32_t *)(h->mean + 4u * units);
    h->age = (uint8_t *)(h->drawn + OFDM_MAX_ROWS);
    h->shown = h->age + units * 4u;
    h->came = h->shown + cells;
    h->line = h->came + cells;
    h->limit = 64.0f;
    h->colour = 20.0f;
    memset(h->age, 255, units * 4u);
    return 0;
}

void ofdm_hide_free(ofdm_hide_t *h) {
    free(h->mem);
    memset(h, 0, sizeof *h);
}

void ofdm_hide_mode(ofdm_hide_t *h, const ofdm_mode_t *mode) {
    const int uc = ofdm_unit_cells(mode->unit);
    h->pic = (h->pic + 1u) & 0xffffffu;
    if (h->pic == 1u) memset(h->drawn, 0, OFDM_MAX_ROWS * sizeof(uint32_t));
    if (h->units == mode->units && h->ucells == uc) return;
    h->units = mode->units;
    h->ucells = uc;
    memset(h->age, 255, (size_t)OFDM_MAX_ROWS * (OFDM_MAX_W / 16) * 4u);
}

void ofdm_decode_frame_nv12(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride) {
    if (!g_dct_ready) ofdm_blocks_init();
    size_t max_c = ofdm_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;
    const size_t rc = ofdm_mode_row_cells(mode);
    for (int r = 0; r < mode->rows; r++) {
        const size_t at = (size_t)r * rc;
        const size_t avail = at < n_cells ? n_cells - at : 0u;
        ofdm_decode_row_nv12(mode, cells + at, avail < rc ? avail : rc, r, y_dst, uv_dst, stride);
    }
}

void ofdm_decode_frame_rgbx(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx) {
    if (!g_dct_ready) ofdm_blocks_init();
    size_t max_c = ofdm_mode_stream(mode);
    if (n_cells > max_c) n_cells = max_c;

    float Y[8][OFDM_MAX_W], Cb[8][OFDM_MAX_W], Cr[8][OFDM_MAX_W];
    int w = mode->w;
    const size_t rc = ofdm_mode_row_cells(mode);
    for (int r = 0; r < mode->rows; r++) {
        const size_t at = (size_t)r * rc;
        const size_t avail = at < n_cells ? n_cells - at : 0u;
        decode_row_ycbcr(mode, cells + at, avail < rc ? avail : rc, Y, Cb, Cr);
        for (int i = 0; i < 8; i++) {
            uint8_t *p = rgbx + (size_t)(r * 8 + i) * (size_t)w * 4u;
            for (int x = 0; x < w; x++) {
                float L = 128.0f + Y[i][x], cb = Cb[i][x], cr = Cr[i][x];
                uint32_t px = (uint32_t)clip_u8(L + 1.402f * cr)
                            | ((uint32_t)clip_u8(L - 0.344f * cb - 0.714f * cr) << 8)
                            | ((uint32_t)clip_u8(L + 1.772f * cb) << 16)
                            | (0xffu << 24);
                __builtin_memcpy(p + 4 * x, &px, 4);
            }
        }
    }
}
