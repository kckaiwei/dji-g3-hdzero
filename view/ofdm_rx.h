/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Three receiver front ends in one viewer, chosen in settings (Receiver), changed with a new tune.
 * Each is its own build of ofdm_frontend.c with its own channel estimation, so none costs the others any time; what
 * they share (resampler, FFT, data link, blocks) is the same code in all three. The gain control goes with them (view.c):
 *   Flown  the old lock rule and channel estimation; the Flown gain policy is used on wide-capability builds only
 *   v3     the new gain control (agc.h), lock by the pilots, headers told by their sequences
 *   v4     and the channel fitted over 8 comb carriers, a lock held through a fade, a faster search */
#ifndef OFDM_RX_H
#define OFDM_RX_H
#include "ofdm_frontend.h"

enum { OFDM_RX_FLOWN, OFDM_RX_V3, OFDM_RX_V4, OFDM_RX_N };

typedef struct {
    const char *name;           /* for the log and the status screen */
    ofdm_frontend_t *(*create)(uint32_t in_hz, double offset_hz, int avg_cycles, ofdm_band_t band);
    void (*destroy)(ofdm_frontend_t *fe);
    void (*push_resampled)(ofdm_frontend_t *fe, const ofdm_cf_t *y, size_t n, ofdm_frame_cb_t on_frame, void *ctx);
#if defined(__aarch64__)
    void (*push_resampled_f16)(ofdm_frontend_t *fe, const ofdm_cf16_t *y, size_t n, ofdm_frame_cb_t on_frame, void *ctx);
#endif
    void (*push_iq44_direct)(ofdm_frontend_t *fe, ofdm_resampler_t *rs, const uint8_t *iq, size_t pairs, unsigned shift,
                             ofdm_frame_cb_t on_frame, void *ctx);
    void (*push_iq88_direct)(ofdm_frontend_t *fe, ofdm_resampler_t *rs, const uint8_t *iq, size_t pairs, unsigned shift,
                             ofdm_frame_cb_t on_frame, void *ctx);
    void (*push_iq66_direct)(ofdm_frontend_t *fe, ofdm_resampler_t *rs, const uint8_t *iq, size_t pairs, unsigned shift,
                             ofdm_frame_cb_t on_frame, void *ctx);
    void (*set_row_cb)(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx);
    void (*came)(ofdm_frontend_t *fe, uint64_t t_us);
    uint64_t (*row_came)(const ofdm_frontend_t *fe);
    void (*set_doubt)(ofdm_frontend_t *fe, int on);
    int  (*start_thread)(ofdm_frontend_t *fe);
    void (*drain)(ofdm_frontend_t *fe);
    void (*antenna_changed)(ofdm_frontend_t *fe);
    void (*status)(const ofdm_frontend_t *fe, ofdm_status_t *out);
    const ofdm_osd_t *(*osd)(const ofdm_frontend_t *fe);
    int (*diag)(ofdm_frontend_t *fe, char *out, size_t cap);   /* why frames were given up (each receiver its own) */
} ofdm_rx_t;

extern const ofdm_rx_t OFDM_RX[OFDM_RX_N];

#endif
