/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The host's half of the DSP engine, see ofdm_rx_dsp.c. Its ofdm_frontend_t is its own: never pass it to another receiver. */
#ifndef OFDM_RX_DSP_H
#define OFDM_RX_DSP_H
#include "ofdm_rx.h"

ofdm_frontend_t  *ofdm_dsp_create(ofdm_band_t band);
void              ofdm_dsp_destroy(ofdm_frontend_t *fe);
/* One demodulated symbol (hook/s2/s2_usb_proto.h, struct s2_ofdm_sym_pkt); rows and frames come on the caller's thread. */
void              ofdm_dsp_push(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                                uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                                const int16_t dl_iq[6], const uint8_t nib[448],
                                ofdm_frame_cb_t on_frame, void *ctx);
/* The same with the slicer's doubts (s2_usb_proto.h S2_OFDM_SYM_FLAG_DOUBT, OP_OFDM_ROT_SLICE_DOUBT): a bit for each
 * of 896 bins, carrier j at k = j + (b & 7), b = ph >> 4 = base_f & 15: word k >> 5, bit ((b & 8) + k) & 15 | k & 16.
 * NULL: none. Used only with ofdm_dsp_set_doubt 5 and when flags has S2_OFDM_SYM_FLAG_DOUBT. */
#define S2_DOUBT_BYTES 112
/* Symbol s (0..31) of a chunk's doubt block (s2_radio_doubts): a bank's four lie as 4 x 64 B, then 4 x 48 B */
void              ofdm_dsp_doubt_of(const uint8_t *block, unsigned s, uint8_t out[S2_DOUBT_BYTES]);
/* OFDM_DOUBT_CELL into q[0 .. OFDM_EQ_NB - 1] (carrier j's cell) where the 112 B have the carrier in doubt */
void              ofdm_dsp_doubt_cells(uint8_t *q, const uint8_t doubt[S2_DOUBT_BYTES], unsigned ph);
/* Carrier j's doubt bit, of the 112 B as above */
int               ofdm_dsp_doubt_bit(const uint8_t doubt[S2_DOUBT_BYTES], unsigned ph, unsigned j);
void              ofdm_dsp_push_doubts(ofdm_frontend_t *fe, uint32_t sym_idx, uint8_t ph, uint8_t flags,
                                       uint16_t inner_q15, uint16_t evm_q15, float band_pwr,
                                       const int16_t dl_iq[6], const uint8_t nib[448], const uint8_t doubt[S2_DOUBT_BYTES],
                                       ofdm_frame_cb_t on_frame, void *ctx);
void              ofdm_dsp_set_row_cb(ofdm_frontend_t *fe, ofdm_row_cb_t on_row, void *ctx);
void              ofdm_dsp_came(ofdm_frontend_t *fe, uint64_t t_us);      /* ofdm_frontend_came */
uint64_t          ofdm_dsp_row_came(const ofdm_frontend_t *fe);
/* != 0: the cells of a symbol received badly are marked OFDM_DOUBT_SIGN, for drawing them soft (ofdm_blocks.h soft);
 * 4: and all with how badly, OFDM_SYMBOL_* (ofdm_mode.h), for hiding broken blocks (ofdm_conceal.h);
 * 5: OFDM_SYMBOL_* as 4, and OFDM_DOUBT_CELL from the slicer's doubts (ofdm_dsp_push_doubts) in place of OFDM_DOUBT_SIGN */
void              ofdm_dsp_set_doubt(ofdm_frontend_t *fe, int on);
/* 1: "DSP 4 antennas (upstream)", earlynerd's firmware of 67d9f44 (ant4u/): as his view of that commit, the share on the
 * axes his AP sends (flag 0x20) is used to tell the symbols' kinds, and a picture begun on schedule counts a symbol as
 * bad from -10.7 dB on instead of -13 dB while the header sequences are known. 0 (the default): unchanged. */
void              ofdm_dsp_set_upstream(ofdm_frontend_t *fe, int on);
/* fly_keep: while the picture's place is known (the sequences), drop a picture only for noise or symbols worse than -5 dB */
void              ofdm_dsp_set_fly_keep(ofdm_frontend_t *fe, int on);
/* The menu's Video mode: 0 Auto, 1 720p60, 2 1080p30, 3 540p90; decoded so until the VTX's status names another */
void              ofdm_dsp_set_mode(ofdm_frontend_t *fe, int which);
/* carrier_marks (on unless dev.conf carrier_marks=0): the places in a symbol that come wrong in every symbol are found from
 * the pictures, and their cells marked for "Hide broken blocks" (bad_carriers.h). How many places are bad now; looks and
 * looks that found any since the start. */
void              ofdm_dsp_set_carrier_marks(ofdm_frontend_t *fe, int on);
int               ofdm_dsp_bad_carriers(const ofdm_frontend_t *fe, uint32_t *looks, uint32_t *found);
void              ofdm_dsp_status(const ofdm_frontend_t *fe, ofdm_status_t *out);
const ofdm_osd_t *ofdm_dsp_osd(const ofdm_frontend_t *fe);

/* Since the start: what went wrong with the number of symbols in a picture, and what was done about it */
typedef struct {
    uint64_t short_pics, lost_pics;     /* pictures that ended with cells missing; with more than a row of them */
    uint64_t saved_pics, kept;          /* pictures with symbols that were kept although they look like none; these symbols */
    uint64_t gap_pics, filled;          /* pictures with skipped symbols, their place kept; these symbols */
    uint64_t twice;                     /* symbols that came again, left out */
    uint64_t ph_odd, ph_turns;          /* symbols whose pilot phase was not the one due; times the count was changed */
    uint64_t doubt_syms;                /* symbols with the slicer's doubts (ofdm_dsp_push_doubts) */
} ofdm_dsp_count_t;
void ofdm_dsp_count(const ofdm_frontend_t *fe, ofdm_dsp_count_t *out);
/* Of the symbol pushed last: 1 bad (so the radio says, or worse than -13 dB in a picture), 0 good, -1 none of a picture's;
 * err: its error by its power, 0 outside of one */
int ofdm_dsp_last(const ofdm_frontend_t *fe, double *err);

extern const ofdm_rx_t OFDM_RX_DSP;

#endif
