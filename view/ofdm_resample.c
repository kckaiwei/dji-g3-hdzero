/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Rational polyphase resampler + DC canceller + mixer (ported from fpvDROID native/dsp/hdz/resample.cpp). */
#include "ofdm_resample.h"
#include "ofdm_vec.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static uint32_t gcd_u32(uint32_t a, uint32_t b) {
    while (b) { uint32_t t = a % b; a = b; b = t; }
    return a;
}

static double bessel_i0(double x) {
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 40; k++) {
        double r = x / (2.0 * k);
        t *= r * r;
        s += t;
    }
    return s;
}

void ofdm_ramp(float *restrict cr, float *restrict ci, int n, double a, double b) {
    double wr = cos(b), wi = sin(b);
    double w2r = wr * wr - wi * wi, w2i = 2.0 * wr * wi;
    double w4r = w2r * w2r - w2i * w2i, w4i = 2.0 * w2r * w2i;
    double w8r = w4r * w4r - w4i * w4i, w8i = 2.0 * w4r * w4i;
    double w16r = w8r * w8r - w8i * w8i, w16i = 2.0 * w8r * w8i;
    double w32r = w16r * w16r - w16i * w16i, w32i = 2.0 * w16r * w16i;

    double rr = cos(a), ri = sin(a);
    int lim0 = n < 8 ? n : 8;
    for (int l = 0; l < lim0; l++) {
        cr[l] = (float)rr;
        ci[l] = (float)ri;
        double nr = rr * wr - ri * wi;
        ri = rr * wi + ri * wr;
        rr = nr;
    }
    if (n <= 8) return;
    /* each value from the one 8, 16 or 32 before it (short chains keep the float error small), 4 at a time */
    const float w[3][2] = { { (float)w8r, (float)w8i }, { (float)w16r, (float)w16i }, { (float)w32r, (float)w32i } };
    for (int s = 0, d = 8; s < 3 && d < n; s++, d *= 2) {
        const int lim = s < 2 ? (n < 2 * d ? n : 2 * d) : n;
        const float wr_ = w[s][0], wi_ = w[s][1];
        int i = d;
#if defined(__aarch64__)
        for (; i + 4 <= lim; i += 4) {
            const float32x4_t r = vld1q_f32(cr + i - d), q = vld1q_f32(ci + i - d);
            vst1q_f32(cr + i, vfmsq_n_f32(vmulq_n_f32(r, wr_), q, wi_));
            vst1q_f32(ci + i, vfmaq_n_f32(vmulq_n_f32(r, wi_), q, wr_));
        }
#endif
        for (; i < lim; i++) {
            cr[i] = cr[i - d] * wr_ - ci[i - d] * wi_;
            ci[i] = cr[i - d] * wi_ + ci[i - d] * wr_;
        }
    }
}


static void dc_sub_block(const int16_t *restrict iq, float *restrict xr, float *restrict xi,
                         int n, float di, float dq, int32_t *si, int32_t *sq) {
    int32_t sa = 0, sb = 0;
    for (int i = 0; i < n; i++) {
        int32_t ia = iq[2 * i], ib = iq[2 * i + 1];
        sa += ia; sb += ib;
        xr[i] = (float)ia - di;
        xi[i] = (float)ib - dq;
    }
    *si += sa;
    *sq += sb;
}

static void mix_block(const int16_t *restrict iq, const float *restrict cr, const float *restrict ci,
                      float *restrict xr, float *restrict xi, int n, float di, float dq,
                      int32_t *si, int32_t *sq) {
    int32_t sa = 0, sb = 0;
    for (int i = 0; i < n; i++) {
        int32_t ia = iq[2 * i], ib = iq[2 * i + 1];
        sa += ia; sb += ib;
        float a = (float)ia - di, b = (float)ib - dq;
        xr[i] = a * cr[i] - b * ci[i];
        xi[i] = a * ci[i] + b * cr[i];
    }
    *si += sa;
    *sq += sb;
}

int ofdm_resampler_init(ofdm_resampler_t *rs, uint32_t in_hz, double offset_hz, ofdm_band_t band) {
    memset(rs, 0, sizeof *rs);
    uint32_t out_hz = (uint32_t)ofdm_band_msps(band) * 1000000u;
    uint32_t g = gcd_u32(out_hz, in_hz);
    rs->up   = (int)(out_hz / g);
    rs->down = (int)(in_hz / g);
    rs->in_hz = (double)in_hz;
    rs->cycles_per_sample = -offset_hz / rs->in_hz;
    rs->fill = OFDM_RS_TAPS - 1;
    rs->t    = (int64_t)rs->up * (OFDM_RS_TAPS - 1);

    size_t len = (size_t)rs->up * OFDM_RS_TAPS;
    rs->h = (float *)malloc(len * sizeof(float));
    double *p = (double *)malloc(len * sizeof(double));
    if (!rs->h || !p) {
        free(rs->h); free(p); rs->h = NULL;
        return -1;
    }

    double fs = rs->in_hz * (double)rs->up;
    double fc_hz = (band == OFDM_BAND_NARROW) ? 8.12e6 : 12.9e6;
    if (fc_hz > 0.48 * rs->in_hz) fc_hz = 0.48 * rs->in_hz;
    double fc = fc_hz / fs;
    double beta = 2.5;
    double mid = (double)(len - 1) * 0.5;
    double ib = bessel_i0(beta);
    double sum = 0.0;
    for (size_t j = 0; j < len; j++) {
        double t = (double)j - mid;
        double r = t / mid;
        double arg = 1.0 - r * r;
        double sinc = (t == 0.0) ? (2.0 * fc) : (sin(2.0 * M_PI * fc * t) / (M_PI * t));
        p[j] = sinc * bessel_i0(beta * sqrt(arg > 0.0 ? arg : 0.0)) / ib;
        sum += p[j];
    }
    double scale = (double)rs->up / sum / 32768.0;
    for (int ph = 0; ph < rs->up; ph++) {
        for (int k = 0; k < OFDM_RS_TAPS; k++) {
            rs->h[(size_t)ph * OFDM_RS_TAPS + (OFDM_RS_TAPS - 1 - k)] = (float)(p[ph + rs->up * k] * scale);
        }
    }
    free(p);

    rs->s_ph  = (uint16_t *)malloc((size_t)rs->up * sizeof(uint16_t));
    rs->s_off = (uint16_t *)malloc((size_t)(rs->up + 3) * sizeof(uint16_t));
    rs->jof   = (uint16_t *)malloc((size_t)rs->up * sizeof(uint16_t));
    rs->hs    = (float *)malloc((size_t)(rs->up + 3) * OFDM_RS_TAPS * sizeof(float));
    if (!rs->s_ph || !rs->s_off || !rs->jof || !rs->hs) { ofdm_resampler_free(rs); return -1; }
    for (int j = 0; j < rs->up + 3; j++) {
        const int64_t t = (int64_t)j * rs->down;
        const int ph = (int)(t % rs->up);
        rs->s_off[j] = (uint16_t)(t / rs->up);
        memcpy(&rs->hs[(size_t)j * OFDM_RS_TAPS], &rs->h[(size_t)ph * OFDM_RS_TAPS], OFDM_RS_TAPS * sizeof(float));
        if (j < rs->up) { rs->s_ph[j] = (uint16_t)ph; rs->jof[ph] = (uint16_t)j; }   /* up, down coprime: each phase once */
    }
    return 0;
}

void ofdm_resampler_free(ofdm_resampler_t *rs) {
    free(rs->h); free(rs->s_ph); free(rs->s_off); free(rs->jof); free(rs->hs);
    rs->h = rs->hs = NULL; rs->s_ph = rs->s_off = rs->jof = NULL;
}

void ofdm_resampler_reset_dc(ofdm_resampler_t *rs) {
    if (!rs) return;
    rs->sum_i = 0;
    rs->sum_q = 0;
    rs->dc_blocks = 0;
    rs->mean_i = 0.0;
    rs->mean_q = 0.0;
}

size_t ofdm_resampler_capacity(const ofdm_resampler_t *rs, size_t pairs) {
    return (size_t)(((uint64_t)pairs * (uint64_t)rs->up) / (uint64_t)rs->down) + 4u;
}

size_t ofdm_resampler_process(ofdm_resampler_t *rs, const int16_t *iq, size_t pairs, ofdm_cf_t *out) {
    const int up = rs->up, down = rs->down;
    size_t n_out = 0;
    while (pairs > 0) {
        size_t at = (size_t)(rs->n % OFDM_RS_BLOCK);
        size_t m = pairs;
        if (OFDM_RS_BLOCK - at < m) m = OFDM_RS_BLOCK - at;
        size_t room = (size_t)(OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK - rs->fill);
        if (room < m) m = room;

        if (at == 0) {
            if (rs->cycles_per_sample != 0.0) {
                double ph0 = 2.0 * M_PI * fmod(rs->cycles_per_sample * (double)rs->n, 1.0);
                ofdm_ramp(rs->osc_r, rs->osc_i, OFDM_RS_BLOCK, ph0, 2.0 * M_PI * rs->cycles_per_sample);
            }
            if (rs->n > 0) {
                const int kmax = rs->dc_k ? rs->dc_k : 64;
                int k = rs->dc_blocks < kmax ? rs->dc_blocks + 1 : kmax;
                rs->mean_i += ((double)rs->sum_i / OFDM_RS_BLOCK - rs->mean_i) / k;
                rs->mean_q += ((double)rs->sum_q / OFDM_RS_BLOCK - rs->mean_q) / k;
                rs->sum_i = 0; rs->sum_q = 0;
                rs->dc_blocks = k;
            }
        }
        if (rs->cycles_per_sample == 0.0) {
            dc_sub_block(iq, &rs->re[rs->fill], &rs->im[rs->fill],
                         (int)m, (float)rs->mean_i, (float)rs->mean_q, &rs->sum_i, &rs->sum_q);
        } else {
            mix_block(iq, &rs->osc_r[at], &rs->osc_i[at], &rs->re[rs->fill], &rs->im[rs->fill],
                      (int)m, (float)rs->mean_i, (float)rs->mean_q, &rs->sum_i, &rs->sum_q);
        }
        rs->fill += (int)m;
        rs->n += m;
        iq += 2 * m;
        pairs -= m;

        int b = (int)(rs->t / up);
        int ph = (int)(rs->t % up);
        const int d_step = down / up;
        const int d_rem  = down % up;
        while (b < rs->fill) {
            const float *h  = &rs->h[(size_t)ph * OFDM_RS_TAPS];
            const float *xr = &rs->re[b - (OFDM_RS_TAPS - 1)];
            const float *xi = &rs->im[b - (OFDM_RS_TAPS - 1)];
            ofdm_f4 hk = ofdm_load4(h);
            out[n_out].re = ofdm_sum4(hk * ofdm_load4(xr));
            out[n_out].im = ofdm_sum4(hk * ofdm_load4(xi));
            n_out++;
            b += d_step;
            ph += d_rem;
            if (ph >= up) { ph -= up; b++; }
        }
        rs->t = (int64_t)b * up + ph;

        if (rs->fill == OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK) {
            memmove(rs->re, rs->re + OFDM_RS_BLOCK, (OFDM_RS_TAPS - 1) * sizeof(float));
            memmove(rs->im, rs->im + OFDM_RS_BLOCK, (OFDM_RS_TAPS - 1) * sizeof(float));
            rs->t -= (int64_t)up * OFDM_RS_BLOCK;
            rs->fill = OFDM_RS_TAPS - 1;
        }
    }
    return n_out;
}

/* Fast direct IQ44 -> resampled float path (no intermediate int16 unpack buffer). On the goggles' 1.2 GHz A55
 * (in-order) the table loads and per-output index arithmetic of a plain loop took a whole core at 17 MS/s out
 * (2026-12-12, samples dropped before the decoder): with NEON the nibbles unpack 16 at a time and four outputs share
 * one pass of loads, multiplies and pairwise adds. */
static inline void rs_dot(const float *h, const float *xr, const float *xi, ofdm_cf_t *o) {
#if defined(__aarch64__)
    const float32x4_t hk = vld1q_f32(h);
    const float32x4_t s = vpaddq_f32(vmulq_f32(hk, vld1q_f32(xr)), vmulq_f32(hk, vld1q_f32(xi)));
    vst1_f32(&o->re, vpadd_f32(vget_low_f32(s), vget_high_f32(s)));
#else
    ofdm_f4 hk = ofdm_load4(h);
    o->re = ofdm_sum4(hk * ofdm_load4(xr));
    o->im = ofdm_sum4(hk * ofdm_load4(xi));
#endif
}

static inline void rs_update_dc(ofdm_resampler_t *rs, size_t at) {
    if (at == 0 && rs->n > 0) {
        const int kmax = rs->dc_k ? rs->dc_k : 64;
        const int k = rs->dc_blocks < kmax ? rs->dc_blocks + 1 : kmax;
        rs->mean_i += ((double)rs->sum_i / OFDM_RS_BLOCK - rs->mean_i) / k;
        rs->mean_q += ((double)rs->sum_q / OFDM_RS_BLOCK - rs->mean_q) / k;
        rs->sum_i = rs->sum_q = 0;
        rs->dc_blocks = k;
    }
}

static size_t rs_polyphase_flush(ofdm_resampler_t *rs, ofdm_cf_t *out, size_t n_out) {
    const int up = rs->up, down = rs->down;
    const float *restrict HS = rs->hs;
    const float *restrict XR = rs->re - (OFDM_RS_TAPS - 1), *restrict XI = rs->im - (OFDM_RS_TAPS - 1);
    const uint16_t *restrict SOFF = rs->s_off;
    const int fill = rs->fill;
    ofdm_cf_t *restrict o = out + n_out;
    int j = rs->jof[(int)(rs->t % up)];
    int b0 = (int)(rs->t / up) - SOFF[j];
#if defined(__aarch64__)
    for (;;) {
        const int o3 = b0 + SOFF[j + 3];
        if (o3 >= fill) break;
        const int o0 = b0 + SOFF[j], o1 = b0 + SOFF[j + 1], o2 = b0 + SOFF[j + 2];
        const float32x4x4_t h = vld1q_f32_x4(&HS[(size_t)j * OFDM_RS_TAPS]);
        const float32x4_t p0 = vpaddq_f32(vmulq_f32(h.val[0], vld1q_f32(XR + o0)), vmulq_f32(h.val[0], vld1q_f32(XI + o0)));
        const float32x4_t p1 = vpaddq_f32(vmulq_f32(h.val[1], vld1q_f32(XR + o1)), vmulq_f32(h.val[1], vld1q_f32(XI + o1)));
        const float32x4_t p2 = vpaddq_f32(vmulq_f32(h.val[2], vld1q_f32(XR + o2)), vmulq_f32(h.val[2], vld1q_f32(XI + o2)));
        const float32x4_t p3 = vpaddq_f32(vmulq_f32(h.val[3], vld1q_f32(XR + o3)), vmulq_f32(h.val[3], vld1q_f32(XI + o3)));
        vst1q_f32(&o[0].re, vpaddq_f32(p0, p1));
        vst1q_f32(&o[2].re, vpaddq_f32(p2, p3));
        o += 4;
        j += 4;
        while (j >= up) { j -= up; b0 += down; }    /* up < 4 (27 MS/s in, 27 out: up 1) passes it more than once */
    }
#endif
    for (;;) {
        const int b = b0 + SOFF[j];
        if (b >= fill) break;
        rs_dot(&HS[(size_t)j * OFDM_RS_TAPS], &XR[b], &XI[b], o++);
        if (++j == up) { j = 0; b0 += down; }
    }
    n_out = (size_t)(o - out);
    rs->t = (int64_t)(b0 + SOFF[j]) * up + rs->s_ph[j];

    if (rs->fill == OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK) {
        memmove(rs->re, rs->re + OFDM_RS_BLOCK, (OFDM_RS_TAPS - 1) * sizeof(float));
        memmove(rs->im, rs->im + OFDM_RS_BLOCK, (OFDM_RS_TAPS - 1) * sizeof(float));
        rs->t -= (int64_t)up * OFDM_RS_BLOCK;
        rs->fill = OFDM_RS_TAPS - 1;
    }
    return n_out;
}

#if defined(__aarch64__)
#define OFDM_RS_FP16 __attribute__((target("fullfp16")))
static inline void iq_unpack16_s8(const uint8_t *src, size_t i, int mode, int8x16_t *vi, int8x16_t *vq) {
    if (mode == 2) {
        const int8x16x2_t v = vld2q_s8((const int8_t *)(src + 2u * i));
        *vi = v.val[0]; *vq = v.val[1];
    } else if (mode == 3) {
        const uint8x8x3_t t = vld3_u8(src + (i >> 1) * 3u);
        const int8x8_t i0 = vshr_n_s8(vshl_n_s8(vreinterpret_s8_u8(t.val[0]), 2), 2);
        const int8x8_t q0 = vshr_n_s8(vshl_n_s8(vreinterpret_s8_u8(vorr_u8(vshr_n_u8(t.val[0], 6), vshl_n_u8(t.val[1], 2))), 2), 2);
        const int8x8_t i1 = vshr_n_s8(vshl_n_s8(vreinterpret_s8_u8(vorr_u8(vshr_n_u8(t.val[1], 4), vshl_n_u8(t.val[2], 4))), 2), 2);
        const int8x8_t q1 = vshr_n_s8(vreinterpret_s8_u8(t.val[2]), 2);
        const uint8x8x2_t zi = vzip_u8(vreinterpret_u8_s8(i0), vreinterpret_u8_s8(i1));
        const uint8x8x2_t zq = vzip_u8(vreinterpret_u8_s8(q0), vreinterpret_u8_s8(q1));
        *vi = vreinterpretq_s8_u8(vcombine_u8(zi.val[0], zi.val[1]));
        *vq = vreinterpretq_s8_u8(vcombine_u8(zq.val[0], zq.val[1]));
    } else {
        const int8x16_t b = vreinterpretq_s8_u8(vld1q_u8(src + i));
        *vi = vshrq_n_s8(b, 4); *vq = vshrq_n_s8(vshlq_n_s8(b, 4), 4);
    }
}

OFDM_RS_FP16 static inline void iq_store16_interleaved_f16(ofdm_cf16_t *restrict o, int8x16_t vi, int8x16_t vq,
                                                          float16x8_t oi, float16x8_t oq, float16_t k) {
    float16x8x2_t v0, v1;
    v0.val[0] = vfmaq_n_f16(oi, vcvtq_f16_s16(vmovl_s8(vget_low_s8(vi))), k);
    v0.val[1] = vfmaq_n_f16(oq, vcvtq_f16_s16(vmovl_s8(vget_low_s8(vq))), k);
    v1.val[0] = vfmaq_n_f16(oi, vcvtq_f16_s16(vmovl_high_s8(vi)), k);
    v1.val[1] = vfmaq_n_f16(oq, vcvtq_f16_s16(vmovl_high_s8(vq)), k);
    vst2q_f16((float16_t *)&o[0].re, v0);
    vst2q_f16((float16_t *)&o[8].re, v1);
}

/* 16 int8 samples v (-128..127 or -8..7) scaled to float split array: (2*v+1)*h - mean = v*(2*h) + off */
static inline void iq_store16_f32(float *d, int8x16_t v, float32x4_t off, float k) {
    const int16x8_t lo = vmovl_s8(vget_low_s8(v)), hi = vmovl_high_s8(v);
    vst1q_f32(d,      vfmaq_n_f32(off, vcvtq_f32_s32(vmovl_s16(vget_low_s16(lo))), k));
    vst1q_f32(d + 4,  vfmaq_n_f32(off, vcvtq_f32_s32(vmovl_high_s16(lo)), k));
    vst1q_f32(d + 8,  vfmaq_n_f32(off, vcvtq_f32_s32(vmovl_s16(vget_low_s16(hi))), k));
    vst1q_f32(d + 12, vfmaq_n_f32(off, vcvtq_f32_s32(vmovl_high_s16(hi)), k));
}

static inline void iq_store16_interleaved_f32(ofdm_cf_t *restrict o, int8x16_t vi, int8x16_t vq,
                                              float32x4_t oi, float32x4_t oq, float k) {
    const int16x8_t ilo = vmovl_s8(vget_low_s8(vi)), ihi = vmovl_high_s8(vi);
    const int16x8_t qlo = vmovl_s8(vget_low_s8(vq)), qhi = vmovl_high_s8(vq);
    float32x4x2_t v0, v1, v2, v3;
    v0.val[0] = vfmaq_n_f32(oi, vcvtq_f32_s32(vmovl_s16(vget_low_s16(ilo))), k);
    v0.val[1] = vfmaq_n_f32(oq, vcvtq_f32_s32(vmovl_s16(vget_low_s16(qlo))), k);
    v1.val[0] = vfmaq_n_f32(oi, vcvtq_f32_s32(vmovl_high_s16(ilo)), k);
    v1.val[1] = vfmaq_n_f32(oq, vcvtq_f32_s32(vmovl_high_s16(qlo)), k);
    v2.val[0] = vfmaq_n_f32(oi, vcvtq_f32_s32(vmovl_s16(vget_low_s16(ihi))), k);
    v2.val[1] = vfmaq_n_f32(oq, vcvtq_f32_s32(vmovl_s16(vget_low_s16(qhi))), k);
    v3.val[0] = vfmaq_n_f32(oi, vcvtq_f32_s32(vmovl_high_s16(ihi)), k);
    v3.val[1] = vfmaq_n_f32(oq, vcvtq_f32_s32(vmovl_high_s16(qhi)), k);
    vst2q_f32(&o[0].re, v0);
    vst2q_f32(&o[4].re, v1);
    vst2q_f32(&o[8].re, v2);
    vst2q_f32(&o[12].re, v3);
}
#endif

/* The mean of one whole radio frame of IQ66, for this frame itself. The radio cuts every antenna's 8-bit samples off
 * downwards, which leaves half a step on I and Q; the combiner turns that by its weights, and those are new every frame
 * or two. At full gain with a weak signal (2 steps rms) this offset is as strong as many carriers and the slow mean of
 * rs_update_dc (10 ms) does not follow it: it spoilt about six carriers round -19. A frame is long enough for a mean
 * of its own (21152 samples: what it takes out of the signal is 13 dB under one carrier). */
#define RS_MEAN_MIN 4096u       /* in a shorter frame (before a pause) the last one's mean does */
static void rs_frame_mean(ofdm_resampler_t *rs, const uint8_t *src, size_t pairs, float h) {
    rs->sum_i = rs->sum_q = 0;
    if (pairs < RS_MEAN_MIN) return;
    int32_t si = 0, sq = 0;
    size_t i = 0;
#if defined(__aarch64__) && defined(__ARM_FEATURE_DOTPROD)
    {   /* without taking the samples apart: every byte holds parts of one or two of them, shifted to four times their
         * worth as a signed byte (weight 1) or to their worth (weight 4) */
        static const int8_t SI[3] = { 2, -4, 6 }, SQ[3] = { -6, 4, 0 }, WI[3] = { 1, 4, 1 }, WQ[3] = { 4, 1, 1 };
        int8_t t[5][48];
        for (int b = 0; b < 48; b++) {
            t[0][b] = SI[b % 3]; t[1][b] = SQ[b % 3]; t[2][b] = WI[b % 3]; t[3][b] = WQ[b % 3]; t[4][b] = b % 3 == 2 ? -4 : -1;
        }
        const int8x16x3_t si3 = vld1q_s8_x3(t[0]), sq3 = vld1q_s8_x3(t[1]), wi3 = vld1q_s8_x3(t[2]), wq3 = vld1q_s8_x3(t[3]), m3 = vld1q_s8_x3(t[4]);
        int32x4_t ai = vdupq_n_s32(0), aq = vdupq_n_s32(0);
        const uint8_t *p = src;
        for (; i + 32 <= pairs; i += 32, p += 48) {
            for (int b = 0; b < 3; b++) {
                const uint8x16_t v = vld1q_u8(p + 16 * b);
                ai = vdotq_s32(ai, vreinterpretq_s8_u8(vshlq_u8(v, si3.val[b])), wi3.val[b]);
                aq = vdotq_s32(aq, vandq_s8(vreinterpretq_s8_u8(vshlq_u8(v, sq3.val[b])), m3.val[b]), wq3.val[b]);
            }
        }
        si = vaddvq_s32(ai) / 4; sq = vaddvq_s32(aq) / 4;
    }
#endif
    for (; i < pairs; i++) {
        const uint8_t *p = src + (i >> 1) * 3u;
        const uint32_t w = ((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16)) >> ((i & 1u) ? 12 : 0);
        si += (int8_t)((w & 0x3fu) << 2) >> 2;
        sq += (int8_t)(((w >> 6) & 0x3fu) << 2) >> 2;
    }
    rs->mean_i = (2.0 * si / (double)pairs + 1.0) * (double)h;      /* h: half a step */
    rs->mean_q = (2.0 * sq / (double)pairs + 1.0) * (double)h;
}

static size_t rs_process_packed(ofdm_resampler_t *rs, const uint8_t *src, size_t pairs,
                                unsigned shift, unsigned max_shift, int mode, ofdm_cf_t *out) {
    /* a signed value v at `shift` stands for int16 sample (v + 0.5) << shift. mode: 1=IQ44, 2=IQ88, 3=IQ66 */
    if (shift > max_shift) shift = max_shift;
    const float h = ldexpf(1.0f, (int)shift - 1);   /* half a step */
    const int direct = (rs->up == 1 && rs->down == 1 && rs->cycles_per_sample == 0.0);
    const float inv = 1.0f / 32768.0f;
    const float k = 2.0f * h * (direct ? inv : 1.0f);
    size_t n_out = 0;
    const int frame_mean = rs->frame_mean && direct && mode == 3;
    if (frame_mean) rs_frame_mean(rs, src, pairs, h);

    while (pairs > 0) {
        const size_t at = (size_t)(rs->n % OFDM_RS_BLOCK);
        size_t m = pairs;
        if (OFDM_RS_BLOCK - at < m) m = OFDM_RS_BLOCK - at;
        if (!direct) {
            const size_t room = (size_t)(OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK - rs->fill);
            if (room < m) m = room;
        }
        /* Two IQ66 samples share three bytes. After an odd count a block can end on the first one: the second is dropped,
         * and the count is even again (all the rest at once, as it was, ran over re and im) */
        const size_t drop = mode == 3 && m == 1u && pairs > 1u;
        if (mode == 3 && m > 1u && m < pairs) m &= ~(size_t)1;
        if (!frame_mean) rs_update_dc(rs, at);
        const float mi = (float)rs->mean_i, mq = (float)rs->mean_q;
        int32_t si = 0, sq = 0;
        size_t i = 0;

        if (direct) {
            ofdm_cf_t *restrict o = out + n_out;
#if defined(__aarch64__)
            {
                const float32x4_t oi = vdupq_n_f32((h - mi) * inv), oq = vdupq_n_f32((h - mq) * inv);
                int32x4_t ai = vdupq_n_s32(0), aq = vdupq_n_s32(0);
                for (; i + 16 <= m; i += 16) {
                    int8x16_t vi, vq;
                    iq_unpack16_s8(src, i, mode, &vi, &vq);
                    ai = vpadalq_s16(ai, vpaddlq_s8(vi));
                    aq = vpadalq_s16(aq, vpaddlq_s8(vq));
                    iq_store16_interleaved_f32(o + i, vi, vq, oi, oq, k);
                }
                si = 2 * vaddvq_s32(ai) + (int32_t)i;
                sq = 2 * vaddvq_s32(aq) + (int32_t)i;
            }
#else
            (void)k;
#endif
            if (mode == 3) {
                for (; i < m; i++) {
                    const uint8_t *p = src + (i >> 1) * 3u;
                    const uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
                    const int s = (i & 1u) ? 12 : 0;
                    const int vi = 2 * ((int8_t)(((w >> s) & 0x3fu) << 2) >> 2) + 1;
                    const int vq = 2 * ((int8_t)(((w >> (s + 6)) & 0x3fu) << 2) >> 2) + 1;
                    si += vi; sq += vq;
                    o[i].re = ((float)vi * h - mi) * inv;
                    o[i].im = ((float)vq * h - mq) * inv;
                }
            } else {
                for (; i < m; i++) {
                    const int vi = 2 * (mode == 2 ? (int8_t)src[2u * i] : ((int8_t)src[i] >> 4)) + 1;
                    const int vq = 2 * (mode == 2 ? (int8_t)src[2u * i + 1u] : ((int8_t)(src[i] << 4) >> 4)) + 1;
                    si += vi; sq += vq;
                    o[i].re = ((float)vi * h - mi) * inv;
                    o[i].im = ((float)vq * h - mq) * inv;
                }
            }
            n_out += m;
        } else {
            float *restrict dr = &rs->re[rs->fill];
            float *restrict di = &rs->im[rs->fill];
#if defined(__aarch64__)
            {
                const float32x4_t oi = vdupq_n_f32(h - mi), oq = vdupq_n_f32(h - mq);
                int32x4_t ai = vdupq_n_s32(0), aq = vdupq_n_s32(0);
                for (; i + 16 <= m; i += 16) {
                    int8x16_t vi, vq;
                    iq_unpack16_s8(src, i, mode, &vi, &vq);
                    ai = vpadalq_s16(ai, vpaddlq_s8(vi));
                    aq = vpadalq_s16(aq, vpaddlq_s8(vq));
                    iq_store16_f32(dr + i, vi, oi, 2.0f * h);
                    iq_store16_f32(di + i, vq, oq, 2.0f * h);
                }
                si = 2 * vaddvq_s32(ai) + (int32_t)i;
                sq = 2 * vaddvq_s32(aq) + (int32_t)i;
            }
#endif
            if (mode == 3) {
                for (; i < m; i++) {
                    const uint8_t *p = src + (i >> 1) * 3u;
                    const uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
                    const int s = (i & 1u) ? 12 : 0;
                    const int vi = 2 * ((int8_t)(((w >> s) & 0x3fu) << 2) >> 2) + 1;
                    const int vq = 2 * ((int8_t)(((w >> (s + 6)) & 0x3fu) << 2) >> 2) + 1;
                    si += vi; sq += vq;
                    dr[i] = (float)vi * h - mi;
                    di[i] = (float)vq * h - mq;
                }
            } else {
                for (; i < m; i++) {
                    const int vi = 2 * (mode == 2 ? (int8_t)src[2u * i] : ((int8_t)src[i] >> 4)) + 1;
                    const int vq = 2 * (mode == 2 ? (int8_t)src[2u * i + 1u] : ((int8_t)(src[i] << 4) >> 4)) + 1;
                    si += vi; sq += vq;
                    dr[i] = (float)vi * h - mi;
                    di[i] = (float)vq * h - mq;
                }
            }
            rs->fill += (int)m;
        }
        /* in half steps: int16 units */
        rs->sum_i += (int32_t)(((int64_t)si << shift) / 2);
        rs->sum_q += (int32_t)(((int64_t)sq << shift) / 2);
        rs->n += m;
        src += (mode == 3) ? (((m + drop) >> 1) * 3u) : (m * (size_t)mode);
        pairs -= m + drop;
        if (!direct) n_out = rs_polyphase_flush(rs, out, n_out);
    }
    return n_out;
}

size_t ofdm_resampler_process_iq44(ofdm_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, ofdm_cf_t *out) {
    return rs_process_packed(rs, iq44, pairs, shift, 12u, 1, out);
}

size_t ofdm_resampler_process_iq66(ofdm_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, ofdm_cf_t *out) {
    return rs_process_packed(rs, iq66, pairs, shift, 10u, 3, out);
}

size_t ofdm_resampler_process_iq88(ofdm_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, ofdm_cf_t *out) {
    return rs_process_packed(rs, iq88, pairs, shift, 8u, 2, out);
}

#if defined(__aarch64__)
/* IQ66 straight to interleaved float16, o = off + v k: each of the 8 parts of 4 samples is picked out of its two bytes,
 * shifted up against the sign and down again. Returns how many samples are done (a multiple of 16; it reads up to 4
 * bytes past them, so the last ones are left to the caller). */
OFDM_RS_FP16 static size_t iq66_f16(const uint8_t *restrict src, size_t pairs, ofdm_cf16_t *restrict out, float16_t oi, float16_t oq, float16_t k) {
    static const uint8_t AT[2][16] = { { 0, 1, 0, 1, 1, 2, 2, 255, 3, 4, 3, 4, 4, 5, 5, 255 },
                                       { 6, 7, 6, 7, 7, 8, 8, 255, 9, 10, 9, 10, 10, 11, 11, 255 } };
    static const int16_t UP[8] = { 10, 4, 6, 8, 10, 4, 6, 8 };
    const uint8x16_t at0 = vld1q_u8(AT[0]), at1 = vld1q_u8(AT[1]);
    const int16x8_t up = vld1q_s16(UP);
    const float16x8_t off = vzip1q_f16(vdupq_n_f16(oi), vdupq_n_f16(oq));
    float16_t *o = (float16_t *)out;
    size_t i = 0;
#define IQ66_8(V, AT) vfmaq_n_f16(off, vcvtq_f16_s16(vshrq_n_s16(vshlq_s16(vreinterpretq_s16_u8(vqtbl1q_u8(V, AT)), up), 10)), k)
    for (; i + 19 <= pairs; i += 16, src += 24, o += 32) {
        const uint8x16_t a = vld1q_u8(src), b = vld1q_u8(src + 12);
        const float16x8_t o0 = IQ66_8(a, at0), o1 = IQ66_8(a, at1), o2 = IQ66_8(b, at0), o3 = IQ66_8(b, at1);
        vst1q_f16(o, o0); vst1q_f16(o + 8, o1);
        vst1q_f16(o + 16, o2); vst1q_f16(o + 24, o3);
    }
#undef IQ66_8
    return i;
}

OFDM_RS_FP16 static size_t rs_process_packed_f16(ofdm_resampler_t *rs, const uint8_t *src, size_t pairs,
                                                unsigned shift, unsigned max_shift, int mode, ofdm_cf16_t *out) {
    if (!(rs->up == 1 && rs->down == 1 && rs->cycles_per_sample == 0.0)) {
        size_t n_out = 0;
        ofdm_cf_t tmp[512];
        const float32x4_t sc = vdupq_n_f32(OFDM_RING_F16_SCALE);
        while (pairs > 0) {
            size_t n = pairs < 512u ? pairs : 512u;
            if (mode == 3 && n < pairs && (n & 1u)) n &= ~1u;
            const size_t got = rs_process_packed(rs, src, n, shift, max_shift, mode, tmp);
            size_t k = 0;
            for (; k + 4 <= got; k += 4)
                vst1q_f16((float16_t *)(out + n_out + k), vcombine_f16(vcvt_f16_f32(vmulq_f32(vld1q_f32(&tmp[k].re), sc)),
                                                                        vcvt_f16_f32(vmulq_f32(vld1q_f32(&tmp[k + 2].re), sc))));
            for (; k < got; k++) {
                out[n_out + k].re = (float16_t)(tmp[k].re * OFDM_RING_F16_SCALE);
                out[n_out + k].im = (float16_t)(tmp[k].im * OFDM_RING_F16_SCALE);
            }
            n_out += got;
            src += (mode == 3) ? ((n >> 1) * 3u) : (n * (size_t)mode);
            pairs -= n;
        }
        return n_out;
    }

    if (shift > max_shift) shift = max_shift;
    const float h = ldexpf(1.0f, (int)shift - 1);
    const float inv = OFDM_RING_F16_SCALE / 32768.0f;
    const float16_t k_h = (float16_t)(2.0f * h * inv);
    size_t n_out = 0;
    const int frame_mean = rs->frame_mean && mode == 3;
    if (frame_mean) {
        rs_frame_mean(rs, src, pairs, h);
        const size_t done = iq66_f16(src, pairs, out, (float16_t)((h - (float)rs->mean_i) * inv), (float16_t)((h - (float)rs->mean_q) * inv), k_h);
        rs->n += done;                  /* (the sums for rs_update_dc are not kept: the mean is the frame's own) */
        src += (done >> 1) * 3u;
        pairs -= done;
        n_out = done;
    }

    while (pairs > 0) {
        const size_t at = (size_t)(rs->n % OFDM_RS_BLOCK);
        size_t m = pairs;
        if (OFDM_RS_BLOCK - at < m) m = OFDM_RS_BLOCK - at;
        const size_t drop = mode == 3 && m == 1u && pairs > 1u;     /* as in rs_process_packed */
        if (mode == 3 && m > 1u && m < pairs) m &= ~(size_t)1;
        if (!frame_mean) rs_update_dc(rs, at);
        const float mi = (float)rs->mean_i, mq = (float)rs->mean_q;
        int32_t si = 0, sq = 0;
        size_t i = 0;
        ofdm_cf16_t *restrict o = out + n_out;
        const float16x8_t oi = vdupq_n_f16((float16_t)((h - mi) * inv));
        const float16x8_t oq = vdupq_n_f16((float16_t)((h - mq) * inv));
        int32x4_t ai = vdupq_n_s32(0), aq = vdupq_n_s32(0);
        for (; i + 16 <= m; i += 16) {
            int8x16_t vi, vq;
            iq_unpack16_s8(src, i, mode, &vi, &vq);
            ai = vpadalq_s16(ai, vpaddlq_s8(vi));
            aq = vpadalq_s16(aq, vpaddlq_s8(vq));
            iq_store16_interleaved_f16(o + i, vi, vq, oi, oq, k_h);
        }
        si = 2 * vaddvq_s32(ai) + (int32_t)i;
        sq = 2 * vaddvq_s32(aq) + (int32_t)i;
        if (mode == 3) {
            for (; i < m; i++) {
                const uint8_t *p = src + (i >> 1) * 3u;
                const uint32_t w = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
                const int s = (i & 1u) ? 12 : 0;
                const int vi = 2 * ((int8_t)(((w >> s) & 0x3fu) << 2) >> 2) + 1;
                const int vq = 2 * ((int8_t)(((w >> (s + 6)) & 0x3fu) << 2) >> 2) + 1;
                si += vi; sq += vq;
                o[i].re = (float16_t)(((float)vi * h - mi) * inv);
                o[i].im = (float16_t)(((float)vq * h - mq) * inv);
            }
        } else {
            for (; i < m; i++) {
                const int vi = 2 * (mode == 2 ? (int8_t)src[2u * i] : ((int8_t)src[i] >> 4)) + 1;
                const int vq = 2 * (mode == 2 ? (int8_t)src[2u * i + 1u] : ((int8_t)(src[i] << 4) >> 4)) + 1;
                si += vi; sq += vq;
                o[i].re = (float16_t)(((float)vi * h - mi) * inv);
                o[i].im = (float16_t)(((float)vq * h - mq) * inv);
            }
        }
        n_out += m;
        rs->sum_i += (int32_t)(((int64_t)si << shift) / 2);
        rs->sum_q += (int32_t)(((int64_t)sq << shift) / 2);
        rs->n += m;
        src += (mode == 3) ? (((m + drop) >> 1) * 3u) : (m * (size_t)mode);
        pairs -= m + drop;
    }
    return n_out;
}

size_t ofdm_resampler_process_iq44_f16(ofdm_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, ofdm_cf16_t *out) {
    return rs_process_packed_f16(rs, iq44, pairs, shift, 12u, 1, out);
}

size_t ofdm_resampler_process_iq66_f16(ofdm_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, ofdm_cf16_t *out) {
    return rs_process_packed_f16(rs, iq66, pairs, shift, 10u, 3, out);
}

size_t ofdm_resampler_process_iq88_f16(ofdm_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, ofdm_cf16_t *out) {
    return rs_process_packed_f16(rs, iq88, pairs, shift, 8u, 2, out);
}
#endif
