/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * s2_ofdm_refine.h: what the weights did not foresee, taken out after the antennas are combined (runs on the AP).
 *
 * The weights come three to five banks after the pilots they were made from, and in fast motion the channel is another one
 * by then. The combined symbol still holds its own pilots: 24 continual ones, and 28 scattered ones that nobody looked at
 * after the combining. Over the four symbols of a bank they lie 8 carriers apart, so they tell for every 32 carriers by
 * which size and phase the bank is off, at the time it was received and not from before. This file works that out; the
 * DSP turns the bank back with it (CMUL_CONJ) before ROT_SLICE.
 *
 * Standing still there is nothing to take out, and the pilots' noise would be added to every cell. So what is found is
 * compared with what noise alone would give, over some 16 banks, and only the rest of it is used.
 *
 * It cannot give back the noise and the fading that better weights would have avoided.
 *
 * Complex values are packed 16-bit pairs {low: real, high: imaginary}.
 */
#ifndef S2_OFDM_REFINE_H
#define S2_OFDM_REFINE_H

#include "s2_ofdm_demod.h"

#define S2_REFINE_BANDS     30          /* 32 bins each: -480..-1, 0..479 */
#define S2_REFINE_STEPS     60          /* what the DSP gets: 16 bins each */
#define S2_REFINE_COMB_AT   68          /* scattered pilots in the gathered bins after the 68 of GATHER_POST */
#define S2_REFINE_COMB_N    28          /* 27 (the lowest one of the symbol is left out) and a pad */
#define S2_REFINE_ONE       16384.0f    /* size 1 of the factors: half, so that a weak place can be made larger */
#define S2_REFINE_NONE      0x00004000u /* the factor that changes nothing but the size */
#define S2_REFINE_SIDE      0.3f        /* share of the bands next to one */
#define S2_REFINE_BANKS     16.0f       /* what is found and what noise gives are averaged over so many */
#define S2_REFINE_LEVEL_MIN 24.0f       /* pilots weaker than this: no signal */

struct s2_ofdm_refine {
    float    found, noise;              /* mean square of what was found, and of what noise gives */
    float    used;                      /* share of it that is used, 0..1 */
    float    comb;                      /* size of a scattered pilot over a continual one */
    uint32_t banks;
    int32_t  sh;
    uint32_t rot[4][S2_REFINE_BANDS];   /* the turn ROT_SLICE makes in each band, of every symbol of the bank */
    uint32_t drot[4];                   /* and from band to band */
    int32_t  half[4][2];                /* sign of either half of the band */
    uint32_t by[S2_REFINE_BANDS];       /* the factors in the middle of each band */
    uint32_t which;                     /* pilots that the next four are for: they are the same in every bank */
    float    dof, share;                /* pilots beyond one a band; noise of the bands' means, of one pilot's */
    float    one[S2_REFINE_BANDS];      /* 1 / pilots in a band */
    float    all[S2_REFINE_BANDS];      /* the same with the shares of its neighbours */
    uint8_t  pil[24];                   /* band of every continual pilot */
    uint8_t  post[68];                  /* step of every bin of GATHER_POST */
    uint8_t  data[S2_OFDM_POST_DATA_N]; /* band of its cells */
};

/* lo(a) * hi(b) - hi(a) * lo(b) */
static inline int32_t s2_refine_smusdx(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t v;
    __asm__("smusdx %0, %1, %2" : "=r"(v) : "r"(a), "r"(b));
    return v;
#else
    return (int32_t)((uint32_t)((int32_t)(int16_t)a * ((int32_t)b >> 16)) - (uint32_t)(((int32_t)a >> 16) * (int32_t)(int16_t)b));
#endif
}

/* lo(a) * lo(b) + hi(a) * hi(b), also where that is just over 31 bits */
static inline uint32_t s2_refine_smuad(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    return (uint32_t)s2_smuad(a, b);
#else
    return (uint32_t)((int32_t)(int16_t)a * (int32_t)(int16_t)b) + (uint32_t)(((int32_t)a >> 16) * ((int32_t)b >> 16));
#endif
}

/* The mean of two pairs */
static inline uint32_t s2_refine_mean(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    uint32_t v;
    __asm__("shadd16 %0, %1, %2" : "=r"(v) : "r"(a), "r"(b));
    return v;
#else
    const int32_t re = ((int32_t)(int16_t)a + (int32_t)(int16_t)b) >> 1, im = (((int32_t)a >> 16) + ((int32_t)b >> 16)) >> 1;
    return ((uint32_t)re & 0xffffu) | ((uint32_t)im << 16);
#endif
}

/* Both halves without their sign, and the point nearest to them: big where they are over thr, small elsewhere. Pairs; a half
 * of -32768 stays what it is. */
static inline uint32_t s2_refine_point(uint32_t v, uint32_t thr, uint32_t small, uint32_t big, uint32_t *size)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    uint32_t a, n;
    __asm__("ssub16 %0, %2, %3\n\tsel %0, %0, %3\n\tssub16 %1, %4, %0\n\tsel %1, %5, %6"
            : "=&r"(a), "=&r"(n) : "r"(0u), "r"(v), "r"(thr), "r"(small), "r"(big) : "cc");
    *size = a;
    return n;
#else
    uint32_t a = 0u, n = 0u;
    for (int h = 0; h < 32; h += 16) {
        const int32_t x = (int16_t)(v >> h), y = (int16_t)(uint16_t)((x <= 0) ? -x : x);
        a |= (uint32_t)(uint16_t)y << h;
        n |= (((int16_t)(thr >> h) - y >= 0 ? small : big) >> h & 0xffffu) << h;
    }
    *size = a;
    return n;
#endif
}

static inline uint32_t s2_refine_less(uint32_t a, uint32_t b)           /* a - b, each half by itself */
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    uint32_t v;
    __asm__("ssub16 %0, %1, %2" : "=r"(v) : "r"(a), "r"(b) : "cc");
    return v;
#else
    return ((a - b) & 0xffffu) | ((a & 0xffff0000u) - (b & 0xffff0000u));
#endif
}

/* Two products of 30 fraction bits to a pair of 15 */
static inline uint32_t s2_refine_join(int32_t re, int32_t im)
{
    return (((uint32_t)re << 1) >> 16) | (((uint32_t)im << 1) & 0xffff0000u);
}

static inline uint32_t s2_refine_mul(uint32_t a, uint32_t b)            /* a * b */
{
    return s2_refine_join(s2_smusd(a, b), s2_smuadx(a, b));
}

static inline uint32_t s2_refine_mul_conj(uint32_t a, uint32_t b)       /* a * conj(b) */
{
    return s2_refine_join((int32_t)s2_refine_smuad(a, b), s2_refine_smusdx(b, a));
}

/* Power / 64 */
static inline uint32_t s2_refine_power(uint32_t v)
{
    return s2_refine_smuad(v, v) >> 6;
}

static inline uint32_t s2_refine_pack(float re, float im)
{
    return ((uint32_t)(int32_t)re & 0xffffu) | ((uint32_t)(int32_t)im << 16);
}

/* Step (16 bins) that holds an FFT bin; bins 480..543 carry nothing */
static inline uint32_t s2_refine_step(uint32_t bin)
{
    return (bin < 480u) ? 30u + (bin >> 4) : (bin >= 544u) ? ((bin - 544u) >> 4) : (bin < 512u) ? 59u : 0u;
}

/* Band of carrier k: one after the other through the middle */
static inline int s2_refine_band(int k, int sh)
{
    const int b = (k + 1 + sh + 480) >> 5;
    return (b < 0) ? 0 : (b > S2_REFINE_BANDS - 1) ? S2_REFINE_BANDS - 1 : b;
}

/* Once the carrier shift is known; tbl_post as s2_ofdm_demod_build_gather_tables made it */
static S2_DEMOD_NOINLINE void s2_ofdm_refine_init(struct s2_ofdm_refine *r, int sh, const uint32_t tbl_post[68])
{
    r->found = r->noise = r->used = 0.0f;
    r->comb  = 1.0f;
    r->banks = 0u;
    r->which = 0u;
    r->sh    = sh;
    for (int i = 0; i < 24; i++) r->pil[i] = (uint8_t)s2_refine_band(k_s2_ofdm_pilots[i], sh);
    for (int i = 0; i < 68; i++) r->post[i] = (uint8_t)s2_refine_step((tbl_post[i] >> 2) & 1023u);
    for (int i = 0; i < (int)S2_OFDM_POST_DATA_N; i++) r->data[i] = r->post[27 + i] >> 1;
}

/* The scattered pilots of one symbol: the first one's band, and the one to leave out because nothing is sent around the
 * centre. Number m of the symbol is comb place comb_ph + 4 * m; the bands go up by one with it. */
static inline int s2_refine_comb(const struct s2_ofdm_refine *r, uint32_t comb_ph, uint32_t *skip)
{
    static const uint8_t k_skip[4] = { 14u, 28u, 28u, 13u };
    *skip = k_skip[comb_ph];
    return (-444 + 8 * (int)(comb_ph + 4u) + 1 + r->sh + 480) >> 5;
}

/* How many pilots are in every band, and what follows from that */
static S2_DEMOD_SMALL void s2_refine_count(struct s2_ofdm_refine *r, uint32_t which)
{
    float n[S2_REFINE_BANDS + 2];
    for (int b = 0; b < S2_REFINE_BANDS + 2; b++) n[b] = 0.0f;
    for (uint32_t f = 0u; f < 4u; f++) {
        const uint32_t w = (which >> (4u * f)) & 15u;
        if (!(w & 8u)) continue;
        for (int i = 0; i < 24; i++) n[r->pil[i] + 1] += 1.0f;
        if (w & 4u) continue;
        uint32_t skip;
        int b = s2_refine_comb(r, w & 3u, &skip);
        for (uint32_t m = 1u; m < 28u; m++, b++) if (m != skip && b >= 0 && b < S2_REFINE_BANDS) n[b + 1] += 1.0f;
    }
    r->dof = r->share = 0.0f;
    for (int b = 0; b < S2_REFINE_BANDS; b++) {
        const float s = n[b] + n[b + 2], a = n[b + 1] + S2_REFINE_SIDE * s;
        r->one[b] = (n[b + 1] > 0.0f) ? 1.0f / n[b + 1] : 0.0f;
        r->all[b] = (a > 0.0f) ? 1.0f / a : 0.0f;
        r->share += (n[b + 1] + S2_REFINE_SIDE * S2_REFINE_SIDE * s) * r->all[b] * r->all[b];
        r->dof   += s2_fmaxf(n[b + 1] - 1.0f, 0.0f);
    }
    r->which = which;
}

/* n scattered pilots, one a band, onto the bands' sums; the sign is told by the pilot itself. Returns their power / 64. */
static S2_DEMOD_NOINLINE uint32_t s2_refine_scattered(const uint32_t *v, const uint32_t *rot, int32_t (*y)[2], int n)
{
    uint32_t p = 0u;
    S2_DEMOD_NO_UNROLL
    for (; n > 0; n--) {
        const uint32_t u = *v++, w = *rot++;
        const int32_t re = s2_smusd(u, w), im = s2_smuadx(u, w);
        int32_t a = (*y)[0], b = (*y)[1];
        if (re < 0) {
            a -= re >> 15;
            b -= im >> 15;
        } else {
            a += re >> 15;
            b += im >> 15;
        }
        (*y)[0] = a;
        (*y)[1] = b;
        y++;
        p += s2_refine_power(u);
    }
    return p;
}

/*
 * One bank. z[f]: the gathered bins of symbol f after combining; c, dg as for s2_ofdm_demod_prep_slice_dg; comb_ph[f]: which
 * scattered pilots were gathered, 0..3, or more if they are not to be used. out: the factors, S2_REFINE_ONE is size 1;
 * the DSP multiplies with their conjugate. Returns whether anything was found to go by.
 */
static S2_DEMOD_NOINLINE int s2_ofdm_refine_bank(struct s2_ofdm_refine *r, uint32_t n_syms, const int16_t *const z[4],
                                                 const float c[4], const float dg[4], const int good[4],
                                                 const uint8_t comb_ph[4], uint32_t out[S2_REFINE_STEPS])
{
    int32_t yp[S2_REFINE_BANDS][2], yc[S2_REFINE_BANDS][2];         /* continual pilots, scattered ones */
    S2_DEMOD_NO_UNROLL
    for (int b = 0; b < S2_REFINE_BANDS; b++) yp[b][0] = yp[b][1] = yc[b][0] = yc[b][1] = 0;
    const float one = (float)(1 + r->sh);
    uint32_t syms = 0u, which = 0u, pow_p = 0u, pow_c = 0u, n_c = 0u;
    int32_t sum_p = 0;
    for (uint32_t f = 0u; f < n_syms && f < 4u; f++) {
        if (!good[f]) continue;
        syms++;
        /* 1. The turn ROT_SLICE will make in each band: phase and slope of the symbol */
        uint32_t *rot = r->rot[f];
        float cs, sn;
        s2_sincosf_fast(-32.0f * dg[f], &sn, &cs);
        const uint32_t d = r->drot[f] = s2_refine_pack(cs * 32767.0f, sn * 32767.0f);
        s2_sincosf_fast(-(c[f] + dg[f] * (-464.5f - one)), &sn, &cs);
        uint32_t lo = s2_refine_pack(cs * 32767.0f, sn * 32767.0f);
        s2_sincosf_fast(-(c[f] + dg[f] * (15.5f - one)), &sn, &cs);
        uint32_t hi = s2_refine_pack(cs * 32767.0f, sn * 32767.0f);
        S2_DEMOD_NO_UNROLL
        for (int b = 0; b < 15; b++) {
            rot[b]      = lo;
            rot[b + 15] = hi;
            lo = s2_refine_mul(lo, d);
            hi = s2_refine_mul(hi, d);
        }
        /* 2. Continual pilots: the sign is known but for one of each half of the band (see prep_slice_dg) */
        const uint32_t *v = (const uint32_t *)(const void *)z[f];
        const uint8_t *at = r->pil;
        const int8_t  *sg = k_s2_ofdm_pilot_signs;
        for (int h = 0; h < 2; h++, at += 12, sg += 12) {
            int32_t e[12][2], sum = 0;
            S2_DEMOD_NO_UNROLL
            for (int i = 0; i < 12; i++) {
                const uint32_t u = *v++, w = rot[at[i]];
                const int32_t s = sg[i], re = (s2_smusd(u, w) >> 15) * s, im = (s2_smuadx(u, w) >> 15) * s;
                e[i][0] = re;
                e[i][1] = im;
                sum    += re;
                pow_p  += s2_refine_power(u);
            }
            const int32_t s = r->half[f][h] = (sum < 0) ? -1 : 1;
            sum_p += sum * s;
            S2_DEMOD_NO_UNROLL
            for (int i = 0; i < 12; i++) {
                int32_t *y = yp[at[i]];
                y[0] += e[i][0] * s;
                y[1] += e[i][1] * s;
            }
        }
        which |= (8u | (comb_ph[f] > 3u ? 4u : comb_ph[f])) << (4u * f);
        if (comb_ph[f] > 3u) continue;
        /* 3. Scattered pilots, before and after the one to leave out */
        uint32_t skip;
        const int b = s2_refine_comb(r, comb_ph[f], &skip);
        int m = (b < 0) ? 1 - b : 1, end = (b + 27 > S2_REFINE_BANDS) ? S2_REFINE_BANDS - b + 1 : 28;
        v = (const uint32_t *)(const void *)z[f] + S2_REFINE_COMB_AT - 1;
        if ((int)skip < end) {
            pow_c += s2_refine_scattered(v + m, rot + b + m - 1, yc + b + m - 1, (int)skip - m);
            n_c   += skip - (uint32_t)m;
            m      = (int)skip + 1;
        }
        pow_c += s2_refine_scattered(v + m, rot + b + m - 1, yc + b + m - 1, end - m);
        n_c   += (uint32_t)(end - m);
    }

    /* 4. Size of the pilots; how much larger the scattered ones are is measured, transmitters differ in that */
    const float level = (syms >= 2u) ? (float)sum_p / (24.0f * (float)syms) : 0.0f;
    if (!(level > S2_REFINE_LEVEL_MIN)) {
        for (int i = 0; i < S2_REFINE_STEPS; i++) out[i] = S2_REFINE_NONE;
        for (int b = 0; b < S2_REFINE_BANDS; b++) r->by[b] = S2_REFINE_NONE;
        return 0;
    }
    if (which != r->which) s2_refine_count(r, which);
    const float k_avg = (r->banks < (uint32_t)S2_REFINE_BANKS) ? 1.0f / (float)(r->banks + 1u) : 1.0f / S2_REFINE_BANKS;
    const float kp = 1.0f / level;
    if (n_c > 0u) {
        int32_t sum = 0;
        for (int b = 0; b < S2_REFINE_BANDS; b++) sum += yc[b][0];
        const float x = s2_fminf(s2_fmaxf((float)sum * kp / (float)n_c, 0.7f), 1.6f);
        r->comb += (x - r->comb) * k_avg;
    }
    r->banks++;
    const float kc = kp / r->comb;

    /* 5. Each band with some of its neighbours; how far from 1 that is, and how far noise alone would be. The noise of one
     *    pilot: the power of all less that of the bands' means. */
    float hr[S2_REFINE_BANDS], hi[S2_REFINE_BANDS], found = 0.0f, sure = 0.0f;
    float a0 = 0.0f, b0 = 0.0f;
    float a1 = (float)yp[0][0] * kp + (float)yc[0][0] * kc, b1 = (float)yp[0][1] * kp + (float)yc[0][1] * kc;
    S2_DEMOD_NO_UNROLL
    for (int b = 0; b < S2_REFINE_BANDS; b++) {
        float a2 = 0.0f, b2 = 0.0f;
        if (b < S2_REFINE_BANDS - 1) {
            a2 = (float)yp[b + 1][0] * kp + (float)yc[b + 1][0] * kc;
            b2 = (float)yp[b + 1][1] * kp + (float)yc[b + 1][1] * kc;
        }
        sure += (a1 * a1 + b1 * b1) * r->one[b];
        const float inv = r->all[b];
        const float x = (inv > 0.0f) ? (a1 + S2_REFINE_SIDE * (a0 + a2)) * inv - 1.0f : 0.0f;
        const float u = (b1 + S2_REFINE_SIDE * (b0 + b2)) * inv;
        hr[b]  = x;
        hi[b]  = u;
        found += x * x + u * u;
        a0 = a1; b0 = b1;
        a1 = a2; b1 = b2;
    }
    const float all = 64.0f * ((float)pow_p * kp * kp + (float)pow_c * kc * kc);
    const float var = s2_fmaxf(all - sure, 0.0f) / s2_fmaxf(r->dof, 1.0f);
    r->found += (found * (1.0f / (float)S2_REFINE_BANDS) - r->found) * k_avg;
    r->noise += (r->share * var * (1.0f / (float)S2_REFINE_BANDS) - r->noise) * k_avg;
    const float used = r->used = (r->found > r->noise) ? (r->found - r->noise) / r->found : 0.0f;

    /* 6. The factors: turned by the phase found, divided by the size found, at most doubled; lines from band to band */
    S2_DEMOD_NO_UNROLL
    for (int b = 0; b < S2_REFINE_BANDS; b++) {
        const float x = 1.0f + used * hr[b], u = used * hi[b], p = x * x + u * u;
        const float k = (p > 0.2504f) ? S2_REFINE_ONE / p : 32750.0f / s2_sqrtf(s2_fmaxf(p, 1e-6f));
        r->by[b] = s2_refine_pack(x * k, u * k);
    }
    uint32_t w0 = r->by[0], w1 = w0;
    S2_DEMOD_NO_UNROLL
    for (int b = 0; b < S2_REFINE_BANDS; b++) {
        const uint32_t w2 = (b < S2_REFINE_BANDS - 1) ? r->by[b + 1] : w1;
        out[2 * b]     = s2_refine_mean(w1, s2_refine_mean(w0, w1));
        out[2 * b + 1] = s2_refine_mean(w1, s2_refine_mean(w1, w2));
        w0 = w1;
        w1 = w2;
    }
    return 1;
}

/* The 68 gathered bins of a symbol as CMUL_CONJ leaves them, for s2_ofdm_demod_prep_slice_dg */
static S2_DEMOD_NOINLINE void s2_ofdm_refine_post(const struct s2_ofdm_refine *r, const int16_t *z,
                                                  const uint32_t by[S2_REFINE_STEPS], uint32_t to[68])
{
    const uint32_t *v = (const uint32_t *)(const void *)z;
    const uint8_t *at = r->post;
    S2_DEMOD_NO_UNROLL
    for (int i = 0; i < 68; i++) to[i] = s2_refine_mul_conj(v[i], by[at[i]]);
}

/*
 * What s2_ofdm_refine_post and s2_ofdm_demod_prep_slice_dg do together, for symbol f of the bank just done, in less than
 * half the time: the turns are there already, both are put into one, and the level comes from the pilots. Returns 0, with
 * nothing done, when the pilots are too weak for that; then those two have to do it.
 */
static S2_DEMOD_NOINLINE int s2_ofdm_refine_prep(const struct s2_ofdm_refine *r, struct s2_ofdm_demod *d, uint32_t f,
                                                 const int16_t *z_post,
                                                 const uint32_t by[S2_REFINE_STEPS], uint8_t ph, float bpwr, uint32_t sym_idx,
                                                 struct s2_ofdm_sym_pkt *pkt, struct s2_ofdm_rot_slice_params *dsp_p)
{
    const uint32_t *v = (const uint32_t *)(const void *)z_post, *rot = r->rot[f];
    uint32_t w[S2_REFINE_BANDS];
    int32_t level = 0;
    for (int h = 0; h < 2; h++) {
        const int32_t s = r->half[f][h];
        S2_DEMOD_NO_UNROLL
        for (int b = 15 * h; b < 15 * h + 15; b++) w[b] = s2_refine_mul_conj((s < 0) ? s2_refine_mul(rot[b], 0x8001u) : rot[b], r->by[b]);
    }
    S2_DEMOD_NO_UNROLL
    for (int i = 0; i < 24; i++) level += (s2_smusd(v[i], w[r->pil[i]]) >> 15) * k_s2_ofdm_pilot_signs[i];
    if (level <= 24 * 64) return 0;

    const float a = (float)level * (256.0f * S2_DEMOD_PILOT_RMS / 24.0f), rms = a * (1.0f / 256.0f), avg = a * a;
    const int32_t thr = (int32_t)(0.67f * rms + 0.5f), p_in = (int32_t)(0.4472136f * rms + 0.5f);
    const int32_t p_out = (int32_t)(0.8944272f * rms + 0.5f);
    d->pow_avg = avg;
    d->level_n = 0u;

    /* ROT_SLICE wants the conjugate of the first turn of each half, and the turn from band to band as it is */
    uint32_t *const to[2] = { &dsp_p->rot_lo_u32, &dsp_p->rot_hi_u32 };
    for (int h = 0; h < 2; h++) {
        const uint32_t u = rot[15 * h];
        const int32_t s = r->half[f][h];
        *to[h] = (uint32_t)(uint16_t)s2_clamp_i16((int32_t)(int16_t)u * s) |
                 ((uint32_t)(uint16_t)s2_clamp_i16(-((int32_t)u >> 16) * s) << 16);
    }
    dsp_p->thr_i32     = thr;
    dsp_p->base_f      = (uint32_t)((1 + r->sh - 444) & 1023);
    dsp_p->drot_32_u32 = r->drot[f];

    /* Datalink */
    const float dl = 4096.0f / rms;
    for (int i = 0; i < 3; i++) {
        const uint32_t at = r->post[24 + i], x = s2_refine_mul_conj(s2_refine_mul(v[24 + i], rot[at >> 1]), by[at]);
        const float k = (r->half[f][at >= 30u] < 0) ? -dl : dl;
        pkt->dl_iq[2 * i]     = s2_clamp_i16((int32_t)((float)(int16_t)x * k));
        pkt->dl_iq[2 * i + 1] = s2_clamp_i16((int32_t)((float)((int32_t)x >> 16) * k));
    }

    /* Power, points on the axes (as s2_ofdm_demod_prep_slice_dg since 67d9f44) and error of the sampled cells */
    uint32_t pw = 0u, err = 0u, axes = 0u;
    const uint32_t thr2 = (uint32_t)thr * 0x10001u, in2 = (uint32_t)p_in * 0x10001u, out2 = (uint32_t)p_out * 0x10001u;
    const uint8_t *at = r->data;
    v += 27;
    S2_DEMOD_NO_UNROLL
    for (int i = (int)S2_OFDM_POST_DATA_N; i > 0; i--) {
        const uint32_t x = s2_refine_mul(*v++, w[*at++]);
        uint32_t size;
        const uint32_t n = s2_refine_point(x, thr2, in2, out2, &size), e = s2_refine_less(size, n);
        pw    += s2_refine_smuad(x, x);
        err   += s2_refine_smuad(e, e);
        const int32_t xr = (int32_t)(int16_t)x, xi = (int32_t)x >> 16;
        const int32_t ar = (xr < 0) ? -xr : xr, ai = (xi < 0) ? -xi : xi;
        axes  += ((ar < ai ? ar : ai) * 241 < (ar > ai ? ar : ai) * 100);
    }
    const float k = 65536.0f / ((float)S2_OFDM_POST_DATA_N * avg), mean_err = (float)err * k;
    if (d->evm_avg < 0.0f) d->evm_avg = mean_err;
    else d->evm_avg += (mean_err - d->evm_avg) * (1.0f / 256.0f);

    pkt->magic     = S2_OFDM_SYM_PKT_MAGIC;
    pkt->ph        = ph;
    pkt->flags     = (uint8_t)(S2_OFDM_SYM_FLAG_GOOD | S2_OFDM_SYM_FLAG_2ANT_MRC | S2_OFDM_SYM_FLAG_4ANT_MRC |
                               S2_OFDM_SYM_FLAG_AXES | (d->need_lock_flag ? S2_OFDM_SYM_FLAG_LOCK_RESET : 0u));
    d->need_lock_flag = 0u;
    pkt->sym_idx   = sym_idx;
    pkt->inner_q15 = (uint16_t)(int16_t)((((int32_t)(2u * axes) - (int32_t)S2_OFDM_POST_DATA_N) * 32767) / (int32_t)S2_OFDM_POST_DATA_N);
    pkt->evm_q15   = (uint16_t)((mean_err > 1.99f) ? 65535u : (uint32_t)(mean_err * 32768.0f));
    pkt->band_pwr  = (d->bpwr_ref > 0.0f) ? (float)pw * k * d->bpwr_ref : bpwr;
    pkt->reserved  = 0u;
    return 1;
}

#endif /* S2_OFDM_REFINE_H */
