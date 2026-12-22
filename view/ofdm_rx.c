// SPDX-License-Identifier: AGPL-3.0-or-later
#include "ofdm_rx.h"

/* A header without the other two builds' names: their types are the same, the contents of ofdm_frontend_t their own */
#define DECLARE(P) \
    ofdm_frontend_t *P##create(uint32_t, double, int, ofdm_band_t); \
    void P##destroy(ofdm_frontend_t *); \
    void P##push_resampled(ofdm_frontend_t *, const ofdm_cf_t *, size_t, ofdm_frame_cb_t, void *); \
    void P##push_iq44_direct(ofdm_frontend_t *, ofdm_resampler_t *, const uint8_t *, size_t, unsigned, ofdm_frame_cb_t, void *); \
    void P##push_iq88_direct(ofdm_frontend_t *, ofdm_resampler_t *, const uint8_t *, size_t, unsigned, ofdm_frame_cb_t, void *); \
    void P##push_iq66_direct(ofdm_frontend_t *, ofdm_resampler_t *, const uint8_t *, size_t, unsigned, ofdm_frame_cb_t, void *); \
    void P##set_row_cb(ofdm_frontend_t *, ofdm_row_cb_t, void *); \
    void P##came(ofdm_frontend_t *, uint64_t); \
    uint64_t P##row_came(const ofdm_frontend_t *); \
    void P##set_doubt(ofdm_frontend_t *, int); \
    int  P##start_thread(ofdm_frontend_t *); \
    void P##drain(ofdm_frontend_t *); \
    void P##antenna_changed(ofdm_frontend_t *); \
    void P##status(const ofdm_frontend_t *, ofdm_status_t *); \
    const ofdm_osd_t *P##osd(const ofdm_frontend_t *); \
    int P##diag(ofdm_frontend_t *, char *, size_t);
DECLARE(ofdm_flown_)
DECLARE(ofdm_v3_)
#if defined(__aarch64__)
void ofdm_flown_push_resampled_f16(ofdm_frontend_t *, const ofdm_cf16_t *, size_t, ofdm_frame_cb_t, void *);
void ofdm_v3_push_resampled_f16(ofdm_frontend_t *, const ofdm_cf16_t *, size_t, ofdm_frame_cb_t, void *);
#define F16(P) .push_resampled_f16 = P##push_resampled_f16,
#else
#define F16(P)
#endif
#define RX(NAME, P) { .name = NAME, .create = P##create, .destroy = P##destroy, .push_resampled = P##push_resampled, F16(P) \
    .push_iq44_direct = P##push_iq44_direct, .push_iq88_direct = P##push_iq88_direct, .push_iq66_direct = P##push_iq66_direct, \
    .set_row_cb = P##set_row_cb, .came = P##came, .row_came = P##row_came, .set_doubt = P##set_doubt, .start_thread = P##start_thread, .drain = P##drain, \
    .antenna_changed = P##antenna_changed, .status = P##status, .osd = P##osd, .diag = P##diag }

const ofdm_rx_t OFDM_RX[OFDM_RX_N] = {
    [OFDM_RX_FLOWN] = RX("flown", ofdm_flown_),
    [OFDM_RX_V3]    = RX("v3", ofdm_v3_),
    [OFDM_RX_V4]    = RX("v4", ofdm_frontend_),
};
