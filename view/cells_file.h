/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lossless recording (.cells): every received picture as its 16-QAM cells, two in a byte, exactly as they came off
 * the air. Nothing is decoded or encoded again; tools/cells.c makes a video of it on a computer.
 *
 * A file is a row of records, each a multiple of CELLS_ALIGN long and complete in itself (no index, no end mark): one that
 * was cut off by a pulled battery plays up to there. Little-endian, as both ends are. A picture with an OSD of 50x18:
 * 720p60 172032 bytes (620 MB a minute), 540p90 102400 (553 MB a minute), 540p90 crop 98304, 1080p30 331776, 540p60 98304.
 * The rate is the mode's (cells_period_ns); since 0.2.3 a record also says it (period_ns, 0 in older files). */
#ifndef OFDM_CELLS_FILE_H
#define OFDM_CELLS_FILE_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif
#include "ofdm_mode.h"

#define CELLS_MAGIC   0x4c43464fu        /* "OFCL"; the last word of a record is this ^ seq */
#define CELLS_VERSION 2                  /* 2: with the grades (OFDM_SYMBOL_*) of "Hide (cells)"; without, a record stays
                                          * version 1 (marks, engine and image lie in what version 1 had as zeros) */
#define CELLS_ALIGN   4096u
#define CELLS_GRADE_MAX 2048u            /* grade runs a picture at most (a symbol's cells have one grade: ~500 a picture) */
enum { CELLS_PICTURE = 1, CELLS_SKIP };  /* CELLS_SKIP: only in the buffer, never in a file */

typedef struct {
    uint32_t magic;
    uint16_t version, kind;
    uint32_t size;                       /* of the record */
    uint32_t seq;                        /* counts received pictures; a step over one: the card was too slow for it */
    uint64_t t_us;                       /* monotonic: the picture was complete */
    uint64_t unix_us;
    uint32_t n_cells;                    /* received; fewer than rows * units * cells a unit: the rest never came */
    uint16_t w, h, rows, units;
    uint8_t  luma, chroma, band, long_every;
    uint16_t frame;                      /* symbols of a short picture, for its rate */
    uint16_t osd_cols, osd_rows;
    uint8_t  doubt_rows[18];             /* bit r: row r has doubted cells (OFDM_DOUBT_SIGN); only with "Soften broken blocks" */
    uint32_t osd_at, cells_at, doubt_at; /* osd: cols * rows uint16_t; doubts: a bit a cell, the marked rows only */
    /* 0 in records of before (the 40 B were zero) */
    uint8_t  marks;                      /* 1 + OFDM_CONCEAL_* the doubts are of (bit 4 of a cell: OFDM_DOUBT_SIGN, with
                                          * OFDM_CONCEAL_CELLS the slicer's OFDM_DOUBT_CELL); 0: not told */
    uint8_t  engine;                     /* 1 + OFDM_ENGINE_* (settings.h); 0: not told */
    uint16_t grade_n;                    /* version 2: runs at grade_at, uint32_t cells << 3 | OFDM_SYMBOL_* grade, in stream order */
    uint32_t grade_at;
    char     image[28];                  /* the radio's AP image, as assets/ names it ("" when not told) */
    uint32_t period_ns;                  /* the camera's: 16666667 at 60 pictures a second, 11111111 at 90; 0: not said */
} cells_rec_t;
_Static_assert(sizeof(cells_rec_t) == 128, "cells_rec_t");

/* ns from one picture to the next at the camera's rate: the mode's symbols a cycle of long_every pictures */
static inline uint32_t cells_period_ns(const ofdm_mode_t *m) {
    return (uint32_t)((uint64_t)ofdm_mode_cycle(m) * 1056u * 1000u / (uint64_t)ofdm_band_msps(m->band) / (uint64_t)m->long_every);
}

static inline uint32_t cells_round(size_t n) { return (uint32_t)((n + CELLS_ALIGN - 1u) & ~(size_t)(CELLS_ALIGN - 1u)); }
static inline size_t cells_bits(size_t n) { return (n + 7u) / 8u; }
/* the most a picture can take, all rows doubted */
static inline uint32_t cells_room(const ofdm_mode_t *m, int osd_n) {
    return cells_round(sizeof(cells_rec_t) + (size_t)osd_n * 2u + (ofdm_mode_stream(m) + 1u) / 2u
                       + (size_t)m->rows * cells_bits(ofdm_mode_row_cells(m)) + 4u * CELLS_GRADE_MAX + 4u);
}

/* What a record tells of where its doubts came from (cells_put; NULL: nothing, as version 1) */
typedef struct {
    int  marks;                          /* OFDM_CONCEAL_*, -1: not told */
    int  engine;                         /* OFDM_ENGINE_*, -1: not told */
    char image[32];
} cells_meta_t;

/* The grades (bits 5..7 of a cell, OFDM_SYMBOL_*) of n cells as runs at `to`; returns how many, 0 when there are none or
 * more than CELLS_GRADE_MAX (then they are not kept) */
static inline uint32_t cells_grades(uint32_t *to, const uint8_t *c, size_t n) {
    uint32_t runs = 0, any = 0;
    size_t i = 0, from = 0;
    uint8_t g = n ? (uint8_t)(c[0] >> 5) : 0u;
    while (i < n) {
#if defined(__aarch64__)
        const uint8x16_t want = vdupq_n_u8((uint8_t)(g << 5));
        while (i + 16 <= n && vminvq_u8(vceqq_u8(vandq_u8(vld1q_u8(c + i), vdupq_n_u8(0xe0)), want)) == 0xff) i += 16;
#endif
        while (i < n && (uint8_t)(c[i] >> 5) == g) i++;
        if (runs == CELLS_GRADE_MAX) return 0;
        to[runs++] = (uint32_t)(i - from) << 3 | g;
        any |= g;
        if (i < n) { g = (uint8_t)(c[i] >> 5); from = i; }
    }
    return any ? runs : 0u;
}
static inline void cells_grades_back(uint8_t *c, const uint32_t *from, uint32_t runs, size_t n) {
    size_t at = 0;
    for (uint32_t r = 0; r < runs && at < n; r++) {
        const size_t k = from[r] >> 3;
        const uint8_t g = (uint8_t)((from[r] & 7u) << 5);
        for (size_t i = 0; i < k && at < n; i++) c[at++] |= g;
    }
}

/* n cells to (n + 1) / 2 bytes; returns whether any has a doubted sign */
static inline int cells_pack(uint8_t *to, const uint8_t *c, size_t n) {
    size_t i = 0;
    uint8_t any = 0;
#if defined(__aarch64__)
    uint8x16_t or0 = vdupq_n_u8(0);
    for (; i + 64 <= n; i += 64) {
        const uint8x16x2_t a = vld2q_u8(c + i), b = vld2q_u8(c + i + 32);
        or0 = vorrq_u8(or0, vorrq_u8(vorrq_u8(a.val[0], a.val[1]), vorrq_u8(b.val[0], b.val[1])));
        vst1q_u8(to + i / 2, vsliq_n_u8(a.val[0], a.val[1], 4));
        vst1q_u8(to + i / 2 + 16, vsliq_n_u8(b.val[0], b.val[1], 4));
    }
    any = vmaxvq_u8(vandq_u8(or0, vdupq_n_u8(OFDM_DOUBT_SIGN)));
#endif
    for (; i < n; i += 2) {
        const uint8_t hi = i + 1 < n ? c[i + 1] : 0;
        any |= c[i] | hi;
        to[i / 2] = (uint8_t)((c[i] & 15u) | (hi << 4));
    }
    return (any & OFDM_DOUBT_SIGN) != 0;
}

static inline void cells_unpack(uint8_t *c, const uint8_t *from, size_t n) {
    for (size_t i = 0; i < n; i++) c[i] = (from[i / 2] >> (4 * (i & 1))) & 15u;
}

static inline void cells_doubts(uint8_t *to, const uint8_t *c, size_t n) {
    for (size_t i = 0; i < n; i += 8) {
        uint8_t b = 0;
        for (size_t k = 0; k < 8 && i + k < n; k++) b |= (uint8_t)(((c[i + k] & OFDM_DOUBT_SIGN) != 0) << k);
        to[i / 8] = b;
    }
}
static inline void cells_doubts_back(uint8_t *c, const uint8_t *from, size_t n) {
    for (size_t i = 0; i < n; i++) if (from[i / 8] >> (i & 7) & 1) c[i] |= OFDM_DOUBT_SIGN;
}

/* One picture as a record at `to` (cells_room() bytes); returns its size. osd: cols * rows cells, or NULL */
static inline uint32_t cells_put(uint8_t *to, const ofdm_mode_t *m, const uint8_t *cells, size_t n, const uint16_t *osd,
                                 int stride, int cols, int rows, uint32_t seq, uint64_t t_us, uint64_t unix_us,
                                 const cells_meta_t *meta) {
    cells_rec_t h;
    memset(&h, 0, sizeof h);
    const size_t rc = ofdm_mode_row_cells(m), max = ofdm_mode_stream(m);
    if (n > max) n = max;
    size_t at = sizeof h;
    if (osd && cols > 0 && rows > 0) {
        h.osd_cols = (uint16_t)cols; h.osd_rows = (uint16_t)rows; h.osd_at = (uint32_t)at;
        for (int r = 0; r < rows; r++, at += 2u * (size_t)cols) memcpy(to + at, osd + r * stride, 2u * (size_t)cols);
    }
    h.cells_at = (uint32_t)at;
    int any = 0;
    for (size_t r = 0; r * rc < n; r++) {                      /* (a row's cells are an even number in every mode) */
        const size_t left = n - r * rc, k = left < rc ? left : rc;
        if (cells_pack(to + at + r * rc / 2u, cells + r * rc, k)) { h.doubt_rows[r / 8] |= (uint8_t)(1u << (r & 7)); any = 1; }
    }
    at += (n + 1u) / 2u;
    if (any) {
        h.doubt_at = (uint32_t)at;
        for (size_t r = 0; r * rc < n; r++) {
            if (!(h.doubt_rows[r / 8] >> (r & 7) & 1)) continue;
            const size_t left = n - r * rc, k = left < rc ? left : rc;
            cells_doubts(to + at, cells + r * rc, k);
            at += cells_bits(rc);
        }
    }
    if (meta) {
        h.marks = (uint8_t)(meta->marks + 1); h.engine = (uint8_t)(meta->engine + 1);
        memcpy(h.image, meta->image, sizeof h.image);
        h.image[sizeof h.image - 1] = 0;
    }
    if (meta && meta->marks == 3) {                    /* OFDM_CONCEAL_CELLS ("Hide (cells)"): a grade a symbol */
        at = (at + 3u) & ~(size_t)3u;
        const uint32_t runs = cells_grades((uint32_t *)(void *)(to + at), cells, n);
        if (runs) { h.grade_at = (uint32_t)at; h.grade_n = (uint16_t)runs; at += 4u * runs; }
    }
    h.magic = CELLS_MAGIC; h.version = h.grade_n ? CELLS_VERSION : 1u; h.kind = CELLS_PICTURE;
    h.size = cells_round(at + 4u); h.seq = seq; h.t_us = t_us; h.unix_us = unix_us; h.n_cells = (uint32_t)n;
    h.w = (uint16_t)m->w; h.h = (uint16_t)m->h; h.rows = (uint16_t)m->rows; h.units = (uint16_t)m->units;
    h.luma = (uint8_t)m->unit.luma; h.chroma = (uint8_t)m->unit.chroma; h.band = (uint8_t)m->band;
    h.long_every = (uint8_t)m->long_every; h.frame = (uint16_t)m->frame; h.period_ns = cells_period_ns(m);
    memset(to + at, 0, h.size - 4u - at);
    const uint32_t end = CELLS_MAGIC ^ seq;
    memcpy(to + h.size - 4u, &end, 4);
    memcpy(to, &h, sizeof h);
    return h.size;
}
#endif /* OFDM_CELLS_FILE_H */
