/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Rational polyphase resampler + DC canceller + mixer (ported from fpvDROID native/dsp/hdz/resample.*).
 * Generalized to support Sparrow2 20.48 MS/s, 30.72 MS/s, and RTL8812BU/ofdm_tx 40 MS/s inputs. */
#ifndef OFDM_RESAMPLE_H
#define OFDM_RESAMPLE_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_mode.h"

#define OFDM_RS_TAPS  4
#define OFDM_RS_BLOCK 4096

#if defined(__aarch64__)
#include <arm_neon.h>
#define OFDM_RING_F16_SCALE 16.0f
typedef struct { float16_t re, im; } ofdm_cf16_t;
#endif

typedef struct { float re, im; } ofdm_cf_t;

typedef struct {
    int      up, down;
    double   in_hz;
    double   cycles_per_sample;
    float   *h;        /* up * OFDM_RS_TAPS */
    float    re[OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK];
    float    im[OFDM_RS_TAPS - 1 + OFDM_RS_BLOCK];
    float    osc_r[OFDM_RS_BLOCK];
    float    osc_i[OFDM_RS_BLOCK];
    int      fill;
    int64_t  t;
    uint64_t n;
    int32_t  sum_i, sum_q;
    double   mean_i, mean_q;
    int      dc_blocks;
    int      dc_k;      /* blocks the DC average spans; 0: 64 */
    int      frame_mean;       /* 1: the DC of IQ66 frames is each frame's own mean (off after ofdm_resampler_init) */
    /* IQ44 path: output j of a period of `up` uses phase (j*down)%up at input offset (j*down)/up; jof: j of a phase.
     * s_off and hs (that phase's taps) run 3 outputs into the next period, so 4 outputs go at once across its end */
    uint16_t *s_ph, *s_off, *jof;
    float    *hs;
} ofdm_resampler_t;

void   ofdm_ramp(float *cr, float *ci, int n, double a, double b);
int    ofdm_resampler_init(ofdm_resampler_t *rs, uint32_t in_hz, double offset_hz, ofdm_band_t band);
void   ofdm_resampler_free(ofdm_resampler_t *rs);
void   ofdm_resampler_reset_dc(ofdm_resampler_t *rs);
size_t ofdm_resampler_capacity(const ofdm_resampler_t *rs, size_t pairs);
size_t ofdm_resampler_process(ofdm_resampler_t *rs, const int16_t *iq, size_t pairs, ofdm_cf_t *out);
/* iq44/iq66/iq88: one radio frame's bytes; shift: its header's (iqp_frame_hdr.shift) */
size_t ofdm_resampler_process_iq44(ofdm_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, ofdm_cf_t *out);
size_t ofdm_resampler_process_iq66(ofdm_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, ofdm_cf_t *out);
size_t ofdm_resampler_process_iq88(ofdm_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, ofdm_cf_t *out);
#if defined(__aarch64__)
size_t ofdm_resampler_process_iq44_f16(ofdm_resampler_t *rs, const uint8_t *iq44, size_t pairs, unsigned shift, ofdm_cf16_t *out);
size_t ofdm_resampler_process_iq66_f16(ofdm_resampler_t *rs, const uint8_t *iq66, size_t pairs, unsigned shift, ofdm_cf16_t *out);
size_t ofdm_resampler_process_iq88_f16(ofdm_resampler_t *rs, const uint8_t *iq88, size_t pairs, unsigned shift, ofdm_cf16_t *out);
#endif

#endif /* OFDM_RESAMPLE_H */
