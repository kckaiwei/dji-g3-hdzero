/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Hides single broken blocks (setting "Hide broken blocks"): white, black or coloured blocks that stand out of the picture.
 *
 * Works on a row of the picture just after it was decoded, so nothing waits for it. A block is replaced only if all of this
 * holds: the receiver was unsure of it (its symbol was received badly, its own bits are in doubt), or it is coded as no
 * encoder does and came a little uncertain; its edges do not fit the blocks above, left and right of it, by more than this
 * place of the picture is used to; and what replaces it fits clearly better. That is the same place of the picture before,
 * if it fits, or else a smooth area between the neighbours. Colour is only ever taken from the neighbours.
 * A block is never shown from the picture before more than twice in a row, and never once pictures were missed.
 * With whole_rows ("Hide rows") a row with many cells in doubt, or cut short, is shown whole as in the picture before, at
 * most 6 times in a row. */
#ifndef OFDM_CONCEAL_H
#define OFDM_CONCEAL_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_mode.h"

/* what the upper four bits of a cell say */
enum {
    OFDM_CONCEAL_SIGNS,         /* OFDM_DOUBT_SIGN of single cells (ofdm_frontend_set_doubt 2) */
    OFDM_CONCEAL_GRADED,        /* OFDM_GRADE_* (3) */
    OFDM_CONCEAL_SYMBOLS,       /* OFDM_SYMBOL_*: how badly the whole symbol was received (ofdm_dsp_set_doubt 4) */
    OFDM_CONCEAL_CELLS          /* OFDM_SYMBOL_* and the slicer's OFDM_DOUBT_CELL of single cells (ofdm_dsp_set_doubt 5) */
};

typedef struct {
    uint8_t  *mem;
    uint8_t  *was;              /* the luma of the picture before as shown, 128 bytes a unit (8 lines of 16) */
    uint8_t  *age;              /* 2 a unit: how many pictures older than shown a block is; 255: a smooth one */
    uint8_t  *low;              /* of each row as shown: the lowest line of its luma, of its colour; then of its luma as it came */
    uint8_t  *edges;            /* of this picture's rows and of the one's before, by turns: the pixels beside the blocks' edges */
    uint32_t *drawn;            /* atomic, of each row: the picture that `was` and `low` are of */
    const ofdm_mode_t *mode;
    uint64_t  t_us;
    uint32_t  pic;
    int       kind;
    int       spare;            /* atomic: blocks that may still be looked at: bounds the time for a picture */
    uint32_t  hidden, coloured; /* atomic: blocks replaced since the start: luma; colour */
    uint8_t  *was_uv;           /* of each row: its 4 lines of colour as shown */
    uint8_t  *row_age;          /* of each row: pictures in a row it was shown whole from the one before */
    uint32_t  rows;             /* atomic: rows shown whole from the picture before since the start */
    int       whole_rows;       /* 1: rows with many doubts whole from the picture before; set before ofdm_conceal_begin */
    int       odd_rows;         /* 1: a row's impossibly coded blocks raise the doubt of all its blocks (OC_ODD_AT) */
} ofdm_conceal_t;

int  ofdm_conceal_init(ofdm_conceal_t *c);                      /* < 0: no memory */
void ofdm_conceal_free(ofdm_conceal_t *c);
/* Before each picture, by one thread. t_us: when it began to come; the picture before counts only if that was just before. */
void ofdm_conceal_begin(ofdm_conceal_t *c, const ofdm_mode_t *mode, int kind, uint64_t t_us);
/* The row `row`, decoded from row_cells: 8 lines of luma at y, 4 of Cb, Cr at uv, changed in place (y, uv in cached
 * memory). Different rows may be done at the same time; the row above should be done before. */
void ofdm_conceal_row(ofdm_conceal_t *c, const uint8_t *row_cells, size_t n_cells, int row, uint8_t *y, uint8_t *uv, int stride);

#endif
