/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM video modes (ported from fpvDROID native/dsp/hdz/mode.h and band.h). */
#ifndef OFDM_MODE_H
#define OFDM_MODE_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    OFDM_BAND_WIDE   = 0,  /* 27 MS/s OFDM (720p60, 540p90, 1080p30, 960x720p60) */
    OFDM_BAND_NARROW = 1   /* 17 MS/s OFDM (540p60 narrowband - fits Sparrow2 20 MHz!) */
} ofdm_band_t;

static inline int ofdm_band_msps(ofdm_band_t b) { return b == OFDM_BAND_NARROW ? 17 : 27; }
static inline const char *ofdm_band_name(ofdm_band_t b) { return b == OFDM_BAND_NARROW ? "narrow" : "wide"; }

typedef enum {
    OFDM_ASPECT_CAMERA   = 0,
    OFDM_ASPECT_STANDARD = 1,
    OFDM_ASPECT_WIDE     = 2
} ofdm_aspect_t;

typedef struct {
    int luma;
    int chroma;
} ofdm_unit_t;

static inline int ofdm_unit_cells(ofdm_unit_t u) { return 2 * (u.luma + u.chroma); }

typedef struct {
    const char  *name;
    int          frame;        /* symbols per normal frame */
    int          long_every;   /* every N-th frame has +1 symbol */
    int          picture_from; /* first picture symbol index */
    int          measured;     /* 1 if picture_from measured on real VTX */
    int          w, h;         /* picture dimensions in pixels */
    int          rows, units;  /* rows of 8 lines, units of 16 pixels per row */
    ofdm_unit_t   unit;
    ofdm_band_t   band;
    ofdm_aspect_t shown;
} ofdm_mode_t;

/* A picture cell's byte: its four stream bits, and above them whether its less sure sign / level bit is in doubt */
#define OFDM_DOUBT_SIGN  0x10
#define OFDM_DOUBT_LEVEL 0x20
#define OFDM_DOUBT_ALL   0x30
/* or, graded (ofdm_frontend_set_doubt 3, receiver v4): of the sign bit 0x01 in bits 4-5, of 0x02 in bits 6-7, how much it
 * is doubted: 0 not (a log-likelihood ratio of 4 or more), 1, 2 (under 2), 3 (under 0.8). Nothing about the level bits. */
#define OFDM_GRADE_I     4
#define OFDM_GRADE_Q     6
/* or, of the DSP engine (ofdm_dsp_set_doubt 4): the same three bits for all cells of a symbol, 0 received well to 7 as good as
 * noise (OFDM_SYMBOL_DB), with OFDM_DOUBT_SIGN below them as without. */
#define OFDM_SYMBOL_SHIFT 5
/* or, of the DSP engine with the slicer's doubts (ofdm_dsp_set_doubt 5): OFDM_SYMBOL_* as 4, and in bit 4 whether one of the
 * cell's points lay near a line between two decisions (its level bits mostly: ap_ofdm.c S2_AP_DOUBT) */
#define OFDM_DOUBT_CELL   0x10
#define OFDM_SYMBOL_DB    { -20.0f, -18.5f, -17.0f, -15.5f, -14.0f, -12.0f, -9.0f }   /* the error from which on it is 1 .. 7 */

#define OFDM_TAIL_END    2
#define OFDM_HEADER_SPAN 55
#define OFDM_MAX_W       1440
#define OFDM_MAX_H       1080
#define OFDM_MAX_ROWS    135
#define OFDM_MAX_STREAM  (135u * 90u * 54u) /* 656100 cells (1080p30) */
#define OFDM_NUM_MODES   6

static inline size_t ofdm_mode_row_cells(const ofdm_mode_t *m) {
    return (size_t)m->units * (size_t)ofdm_unit_cells(m->unit);
}
static inline size_t ofdm_mode_stream(const ofdm_mode_t *m) {
    return (size_t)m->rows * ofdm_mode_row_cells(m);
}
static inline int ofdm_mode_cycle(const ofdm_mode_t *m) {
    return m->long_every * m->frame + 1;
}

static const ofdm_mode_t OFDM_MODE_720P60     = { "720p60",      426,  7, 17, 1,  960,  720,  90, 60, {22,  9}, OFDM_BAND_WIDE,   OFDM_ASPECT_CAMERA   };
static const ofdm_mode_t OFDM_MODE_540P90CROP = { "540p90 crop", 284, 11, 55, 1,  720,  536,  67, 45, {22,  9}, OFDM_BAND_WIDE,   OFDM_ASPECT_STANDARD };
static const ofdm_mode_t OFDM_MODE_1080P30    = { "1080p30",     852,  4, 34, 1, 1440, 1080, 135, 90, {19,  8}, OFDM_BAND_WIDE,   OFDM_ASPECT_WIDE     };
#ifdef RX_NAME     /* the flown receiver and v3 as they were (ofdm_rx.h) */
static const ofdm_mode_t OFDM_MODE_960X720P60 = { "960x720p60",  426,  8, 55, 1,  960,  720,  90, 60, {20,  8}, OFDM_BAND_WIDE,   OFDM_ASPECT_CAMERA   };
#else              /* where its pictures begin was never measured: taken from the first place they can, and learned */
static const ofdm_mode_t OFDM_MODE_960X720P60 = { "960x720p60",  426,  8, 19, 0,  960,  720,  90, 60, {20,  8}, OFDM_BAND_WIDE,   OFDM_ASPECT_CAMERA   };
#endif
static const ofdm_mode_t OFDM_MODE_540P90     = { "540p90",      284, 11, 38, 1,  720,  536,  67, 45, {23, 10}, OFDM_BAND_WIDE,   OFDM_ASPECT_STANDARD };
static const ofdm_mode_t OFDM_MODE_540P60     = { "540p60",      268,  3, 38, 1,  720,  536,  67, 45, {22,  9}, OFDM_BAND_NARROW, OFDM_ASPECT_STANDARD };

static const ofdm_mode_t *const OFDM_MODES[OFDM_NUM_MODES] = {
    &OFDM_MODE_720P60, &OFDM_MODE_540P90CROP, &OFDM_MODE_1080P30,
    &OFDM_MODE_960X720P60, &OFDM_MODE_540P90, &OFDM_MODE_540P60
};

/* The shape a picture is meant to be seen in: 1 16:9, 0 4:3, -1 not known yet. ratio: the status packet's byte for the
 * camera (ofdm_osd_t.status[11]), 0 without a packet. The 540 modes are always 4:3 and 1080p30 always 16:9. */
static inline int ofdm_mode_wide(const ofdm_mode_t *m, uint8_t ratio) {
    if (m->shown != OFDM_ASPECT_CAMERA) return m->shown == OFDM_ASPECT_WIDE;
    return ratio == 0x55 ? 1 : ratio == 0xAA ? 0 : -1;
}

typedef struct {
    uint8_t code;
    const char *name;
} ofdm_status_mode_t;

static const ofdm_status_mode_t OFDM_STATUS_MODES[] = {
    { 0xAA, "720p60" },
    { 0x99, "720p60" },
    { 0x66, "720p50" },
    { 0xCC, "720p30" },
    { 0xEE, "540p90" },
    { 0x55, "960x720p60" },
    { 0x44, "540p90 crop" },
    { 0x33, "540p60" },
    { 0x77, "1080p30" },
    { 0xBB, "1080p24" },
};

#endif /* OFDM_MODE_H */
