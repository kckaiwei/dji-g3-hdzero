/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Carriers that come wrong in every symbol, and the cells they carry marked as doubted.
 *
 * A carrier that is spoiled in every symbol (a tone of the goggles' own on it, its mirror image, the edge of the DC hole)
 * spoils one cell of each symbol. A symbol holds 823.25 cells on average and a row of 720p60 3720, so these cells lie
 * 823.25 cells apart in the picture: one broken block every 13.3 blocks along a row, and 4.5 blocks further on in the row
 * below. That is a set of parallel diagonal lines of broken blocks across the whole picture, from lower left to upper
 * right, 133 pixels apart on the 1280 wide panel, falling 1.45 pixels for each one across. The symbol is received well as
 * a whole, so nothing marked those cells and "Hide broken blocks" left the blocks as they came.
 *
 * Which place in the symbol it is, is found from the picture itself: blocks coded as no encoder does (ofdm_luma_odd) pile
 * up at the places of the cells they hold. Every BC_EVERY pictures the places where they pile up far above the rest are
 * taken as bad, and from then on the cells at those places carry the grade BC_GRADE, so the concealment looks at their
 * blocks, and replaces those that do not fit. A block that fits stays as it came, so a place taken wrongly costs little.
 * Places count by the cell's place in its symbol, not by carrier: the pilots move the carriers by one place at most from
 * symbol to symbol, which the margin BC_WIDEN covers. Pure C, one thread. */
#ifndef OFDM_BAD_CARRIERS_H
#define OFDM_BAD_CARRIERS_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define BC_POS     832         /* places in a symbol (824 at most in the wide band) */
#define BC_SYMS    512         /* symbols of a picture that are kept count of (720p60: 409) */
#define BC_EVERY   32          /* pictures between two looks (half a second at 60 fps); the counts are halved then */
#define BC_SPAN    2           /* the counts of a place are taken together with those this far on either side */
#define BC_ON      2.0f        /* a place is bad from this many times the median share of odd blocks on, */
#define BC_OFF     1.3f        /* and stays so down to this many */
#define BC_MIN     200u        /* odd blocks at a place, summed over its span (some 40 blocks), before it can count as bad */
#define BC_WIDEN   3           /* places marked on either side of a bad one */
#define BC_MAX     160         /* more bad places than this: the whole signal is bad, nothing is marked */
#define BC_GRADE   5           /* the grade (OFDM_SYMBOL_*) the cells of a bad place get at least */

typedef struct {
    uint32_t odd[BC_POS], all[BC_POS];   /* luma blocks that cover the place: coded impossibly; all looked at */
    uint32_t at[BC_SYMS + 1];            /* this picture: the cell each symbol began at */
    int      n_at, walk;                 /* symbols of this picture; the one bc_block looked in last */
    uint8_t  bad[BC_POS];                /* found bad at the last look */
    uint16_t list[BC_POS];               /* the places that are marked (bad and BC_WIDEN around them) */
    int      n_list;
    uint32_t pics, looks, found;         /* pictures and looks since the reset; looks that found any */
} bad_carriers_t;

static inline void bc_reset(bad_carriers_t *b) { memset(b, 0, sizeof *b); }

/* a picture begins */
static inline void bc_begin(bad_carriers_t *b) { b->n_at = 0; b->walk = 0; }

/* a symbol's cells begin at cell `at` of the picture (in the order they came) */
static inline void bc_symbol(bad_carriers_t *b, size_t at) {
    if (b->n_at < BC_SYMS && (b->n_at == 0 || at >= b->at[b->n_at - 1])) b->at[b->n_at++] = (uint32_t)at;
}

/* the block of n cells from cell `from` of the picture, odd: coded as no encoder does. Blocks come in the order of the
 * picture (bc_block walks on from the last symbol it was in). */
static inline void bc_block(bad_carriers_t *b, size_t from, int n, int odd) {
    if (b->n_at == 0 || from < b->at[0]) return;
    int s = b->walk < b->n_at ? b->walk : b->n_at - 1;
    while (s > 0 && from < b->at[s]) s--;
    for (int i = 0; i < n; i++) {
        const size_t c = from + (size_t)i;
        while (s + 1 < b->n_at && c >= b->at[s + 1]) s++;
        const size_t p = c - b->at[s];
        if (p >= BC_POS) return;                          /* the picture's last symbol, without the one after it */
        b->all[p]++;
        b->odd[p] += odd != 0;
    }
    b->walk = s;
}

static int bc_cmp(const void *x, const void *y) {
    const float a = *(const float *)x, c = *(const float *)y;
    return (a > c) - (a < c);
}

/* the counts so far: which places are bad */
static inline void bc_look(bad_carriers_t *b) {
    uint32_t so[BC_POS], sa[BC_POS];
    float r[BC_POS], sorted[BC_POS];
    int n = 0, top = 0;
    for (int p = 0; p < BC_POS; p++) {
        so[p] = sa[p] = 0;
        for (int d = -BC_SPAN; d <= BC_SPAN; d++) {
            const int q = p + d;
            if (q < 0 || q >= BC_POS) continue;
            so[p] += b->odd[q];
            sa[p] += b->all[q];
        }
        r[p] = sa[p] ? (float)so[p] / (float)sa[p] : 0.0f;
        if (sa[p]) { sorted[n++] = r[p]; top = p; }
    }
    int bad = 0;
    if (n > 64) {
        qsort(sorted, (size_t)n, sizeof sorted[0], bc_cmp);
        const float med = sorted[n / 2] > 1e-4f ? sorted[n / 2] : 1e-4f;
        for (int p = 0; p <= top; p++) {
            const float line = (b->bad[p] ? BC_OFF : BC_ON) * med;
            b->bad[p] = so[p] >= BC_MIN && r[p] >= line;
            bad += b->bad[p];
        }
    } else {
        memset(b->bad, 0, sizeof b->bad);
    }
    b->n_list = 0;
    if (bad && bad <= BC_MAX) {
        for (int p = 0; p < BC_POS; p++) {
            int near = 0;
            for (int d = -BC_WIDEN; d <= BC_WIDEN && !near; d++) near = p + d >= 0 && p + d < BC_POS && b->bad[p + d];
            if (near) b->list[b->n_list++] = (uint16_t)p;
        }
    }
    b->looks++;
    b->found += b->n_list > 0;
    for (int p = 0; p < BC_POS; p++) { b->odd[p] >>= 1; b->all[p] >>= 1; }
}

/* a picture is over */
static inline void bc_end(bad_carriers_t *b) {
    if (++b->pics % BC_EVERY == 0) bc_look(b);
}

/* the n cells of one symbol (in the order they came), marked as ofdm_dsp_set_doubt `mode` marks: 4, the grade of the
 * symbol (OFDM_SYMBOL_*), those at the bad places get BC_GRADE at least; 5, also the slicer's doubt of single cells
 * (OFDM_DOUBT_CELL), they get that one. (Not the grade there: a recording of "Hide (cells)" keeps the grades as runs, and
 * would have too many.) Other modes: nothing. */
static inline void bc_mark(const bad_carriers_t *b, uint8_t *cells, size_t n, int mode) {
    if (mode != 4 && mode != 5) return;
    for (int i = 0; i < b->n_list; i++) {
        const size_t p = b->list[i];
        if (p >= n) break;
        const uint8_t c = cells[p], g = (uint8_t)(c >> 5) > BC_GRADE ? (uint8_t)(c >> 5) : (uint8_t)BC_GRADE;
        cells[p] = mode == 5 ? (uint8_t)(c | 0x10u) : (uint8_t)((c & 0x1fu) | (uint8_t)(g << 5));
    }
}

#endif /* OFDM_BAD_CARRIERS_H */
