/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The diagonal stripes of broken blocks (view/bad_carriers.h): a place in the symbol that comes wrong in every symbol is
 * found from the pictures, its cells are marked, and "Hide broken blocks" looks at their blocks.
 * cc -O2 -Wall -Wextra -Iview -o t test/bad_carriers_test.c view/ofdm_blocks.c view/ofdm_tables.c view/ofdm_conceal.c -lm && ./t
 * With a lossless recording of 720p60 (DSP engine), pictures from..to of it, the last one as two PPM pictures (as it came
 * and hidden as the goggles would with the marks) and what was found:  ./t OFDM_0041.cells 5000 6421 /tmp/out */
#include "bad_carriers.h"
#include "cells_file.h"
#include "ofdm_blocks.h"
#include "ofdm_conceal.h"
#include "ofdm_tables.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(x) do { if (!(x)) { printf("%d: %s\n", __LINE__, #x); fails++; } } while (0)

static uint32_t rnd = 7;
static uint32_t rn(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return rnd; }

static const ofdm_mode_t *M = &OFDM_MODE_720P60;
static int n_of(int ph) { return ph == 3 ? 824 : 823; }      /* the cells of a symbol by pilot phase (ofdm_tables.c) */

/* A picture's symbols as the DSP engine's frontend tells them (fe_take_cells), its luma blocks as fe_bc_row looks at them,
 * and the marks of each symbol as mode 4 puts them (cells: the picture, marked in place) */
static void picture(bad_carriers_t *b, uint8_t *cells, size_t n, int ph0, unsigned turn, int mode) {
    bc_begin(b);
    for (size_t at = 0, s = 0; at < n; s++) {
        size_t k = (size_t)n_of((ph0 - (int)s) & 3);
        if (k > n - at) k = n - at;
        bc_symbol(b, at);
        bc_mark(b, cells + at, k, mode);
        at += k;
    }
    const size_t rc = ofdm_mode_row_cells(M), uc = (size_t)ofdm_unit_cells(M->unit);
    for (int r = 0; r < M->rows; r++) {
        if (((unsigned)r & 3u) != (turn & 3u)) continue;
        for (int u = 0; u < M->units; u++)
            for (int j = 0; j < 2; j++) {
                const size_t at = (size_t)r * rc + (size_t)u * uc + 22u * (size_t)j;
                bc_block(b, at, 22, ofdm_luma_odd(M, cells + at));
            }
    }
    bc_end(b);
}

/* the place in its symbol of every cell of a picture */
static void places(uint16_t *pos, size_t n, int ph0) {
    for (size_t at = 0, s = 0; at < n; s++) {
        const size_t k = (size_t)n_of((ph0 - (int)s) & 3);
        for (size_t i = 0; i < k && at + i < n; i++) pos[at + i] = (uint16_t)i;
        at += k;
    }
}

static uint8_t base[334800], pic[334800];
static uint16_t pos[334800];

static void synthetic(void) {
    const size_t n = ofdm_mode_stream(M);
    /* a picture of blocks as an encoder makes them: zeros are a flat grey (not odd) */
    memset(base, 0, n);
    for (size_t i = 0; i < n; i += 22) CHECK(i + 22 > n || !ofdm_luma_odd(M, base + i));

    /* 1. no stripes, a few broken cells anywhere: nothing is found */
    bad_carriers_t b;
    bc_reset(&b);
    for (int p = 0; p < 4 * BC_EVERY; p++) {
        memcpy(pic, base, n);
        for (int e = 0; e < 300; e++) pic[rn() % n] = (uint8_t)(rn() & 15);
        picture(&b, pic, n, p & 3, (unsigned)p, 4);
    }
    printf("case 1: looks %u found %u list %d:", b.looks, b.found, b.n_list);
    for (int p = 0; p < BC_POS; p++) if (b.bad[p]) printf(" %d (%u/%u)", p, b.odd[p], b.all[p]);
    printf("\n");
    CHECK(b.looks == 4 && b.found == 0 && b.n_list == 0);

    /* 2. the stripes: place 400 (the carrier k=+19 of phase 0) wrong in every symbol, and the same broken cells as before */
    const int bad = 400;
    long hit = 0, marked = 0, other = 0, odd_units = 0, odd_marked = 0;
    for (int p = 0; p < 8 * BC_EVERY; p++) {
        const int ph0 = (int)(rn() & 3);
        memcpy(pic, base, n);
        places(pos, n, ph0);
        for (size_t i = 0; i < n; i++) if (pos[i] == bad) pic[i] = (uint8_t)(rn() & 15);
        for (int e = 0; e < 300; e++) pic[rn() % n] = (uint8_t)(rn() & 15);
        picture(&b, pic, n, ph0, (unsigned)p, 4);
        if (p < 2 * BC_EVERY) continue;                 /* (the marks of a picture are those of the looks before it) */
        for (size_t i = 0; i < n; i++) {
            const int m = (pic[i] >> OFDM_SYMBOL_SHIFT) >= BC_GRADE;
            if (pos[i] == bad) { hit++; marked += m; } else other += m;
        }
        /* the blocks coded impossibly: in a unit that carries a mark, so "Hide" looks at them */
        const size_t uc = (size_t)ofdm_unit_cells(M->unit);
        for (size_t u = 0; u + uc <= n; u += uc) {
            int odd = ofdm_luma_odd(M, pic + u) || ofdm_luma_odd(M, pic + u + 22), mk = 0, of_bad = 0;
            for (size_t i = 0; i < uc; i++) { mk |= (pic[u + i] >> OFDM_SYMBOL_SHIFT) >= BC_GRADE; of_bad |= pos[u + i] == bad; }
            odd = odd && of_bad;                        /* (the others are of the broken cells anywhere) */
            odd_units += odd;
            odd_marked += odd && mk;
        }
    }
    /* odd blocks pile up within a block's length (22 cells) on both sides of it: those places count too */
    int at = -1, lo = BC_POS, hi = -1;
    for (int p = 0; p < BC_POS; p++) if (b.bad[p]) { CHECK(abs(p - bad) <= 24); lo = p < lo ? p : lo; hi = p; }
    if (b.bad[bad]) at = bad;
    CHECK(at == bad);
    CHECK(b.n_list <= 2 * (21 + BC_WIDEN) + 1);
    CHECK(marked == hit);                               /* every cell of the bad place is marked */
    CHECK(other < 50 * hit);                            /* and the places around it: some 6 % of all cells */
    printf("stripes: places %d..%d bad, %ld of %ld of its cells marked, %ld others (%.2f %% of all); odd units of the bad place %ld, "
           "of them marked %ld\n", lo, hi, marked, hit, other, 100.0 * other / (6.0 * BC_EVERY * (double)n), odd_units, odd_marked);
    CHECK(odd_units > 0 && odd_marked == odd_units);    /* all the stripes' blocks are looked at by "Hide" */

    /* 3. mode 5 marks the slicer's doubt of the cell, not its grade; other modes nothing */
    uint8_t s[824];
    memset(s, 0x20, sizeof s);
    bc_mark(&b, s, sizeof s, 5);
    CHECK(s[at] == 0x30 && s[0] == 0x20);
    memset(s, 0, sizeof s);
    bc_mark(&b, s, sizeof s, 2);
    CHECK(s[at] == 0);
    bc_mark(&b, s, sizeof s, 4);
    CHECK(s[at] == BC_GRADE << OFDM_SYMBOL_SHIFT);

    /* 4. the stripes go away: after a while nothing is marked any more */
    for (int p = 0; p < 6 * BC_EVERY; p++) {
        memcpy(pic, base, n);
        picture(&b, pic, n, p & 3, (unsigned)p, 4);
    }
    CHECK(b.n_list == 0);
}

/* ---- a recording ---- */
static uint8_t rec[1u << 20], Y[960 * 720], UV[960 * 720 / 2];

static void ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return; }
    fprintf(f, "P6\n960 720\n255\n");
    for (int y = 0; y < 720; y++)
        for (int x = 0; x < 960; x++) {
            const float l = Y[y * 960 + x], cb = UV[(y / 2) * 960 + (x & ~1)] - 128.0f, cr = UV[(y / 2) * 960 + (x | 1)] - 128.0f;
            const float v[3] = { l + 1.402f * cr, l - 0.344f * cb - 0.714f * cr, l + 1.772f * cb };
            for (int k = 0; k < 3; k++) fputc(v[k] < 0 ? 0 : v[k] > 255 ? 255 : (int)v[k], f);
        }
    fclose(f);
}

static int recording(const char *path, long from, long to, const char *out) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 1; }
    static bad_carriers_t b;
    bc_reset(&b);
    ofdm_conceal_t cc[2];                   /* "Hide broken blocks" without the marks, with them */
    if (ofdm_conceal_init(&cc[0]) < 0 || ofdm_conceal_init(&cc[1]) < 0) return 1;
    static uint8_t y3[3][960 * 720], uv3[3][960 * 720 / 2];
    static uint8_t cells[334800 + 64], plain[334800 + 64];
    long idx = -1, pics = 0, odd_all = 0, odd_marked = 0, units_marked = 0;
    const size_t rc = ofdm_mode_row_cells(M), uc = (size_t)ofdm_unit_cells(M->unit);
    for (;;) {
        cells_rec_t h;
        const long at = ftell(f);
        if (fread(&h, sizeof h, 1, f) != 1) break;
        if (h.magic != CELLS_MAGIC || !h.size || h.size % CELLS_ALIGN || h.size > sizeof rec) { fseek(f, at + CELLS_ALIGN, SEEK_SET); continue; }
        fseek(f, at, SEEK_SET);
        if (fread(rec, 1, h.size, f) != h.size) break;
        if (++idx < from) continue;
        if (idx >= to) break;
        if (h.rows != M->rows || h.units != M->units || h.luma != 22) continue;
        const size_t n = h.n_cells;
        memset(cells, 0, sizeof cells);
        cells_unpack(cells, rec + h.cells_at, n);
        memcpy(plain, cells, n);
        /* where the symbols began is not in the recording: the pilot phase of its first one taken as 0 (the places move by
         * one at most with another one, which BC_WIDEN covers) */
        picture(&b, cells, n, 0, (unsigned)pics, 4);
        pics++;
        for (size_t u = 0; u + uc <= n; u += uc) {
            const int odd = ofdm_luma_odd(M, cells + u) || ofdm_luma_odd(M, cells + u + 22);
            int mk = 0;
            for (size_t i = 0; i < uc; i++) mk |= cells[u + i] >= (BC_GRADE << OFDM_SYMBOL_SHIFT);
            odd_all += odd; odd_marked += odd && mk; units_marked += mk;
        }
        if (idx >= to - 30 && out) {             /* the last 30 shown, as the goggles do, one after the other */
            for (int v = 0; v < 3; v++) {         /* as it came; hidden without the marks; hidden with them */
                const uint8_t *c = v == 2 ? cells : plain;
                if (v) ofdm_conceal_begin(&cc[v - 1], M, OFDM_CONCEAL_SYMBOLS, h.t_us);
                for (int r = 0; r < M->rows; r++) {
                    ofdm_decode_row_nv12(M, c + (size_t)r * rc, rc, r, y3[v], uv3[v], 960);
                    if (v) ofdm_conceal_row(&cc[v - 1], c + (size_t)r * rc, rc, r, y3[v] + (size_t)(8 * r) * 960, uv3[v] + (size_t)(4 * r) * 960, 960);
                }
            }
        }
        if (idx == to - 1 && out) {
            char p[512];
            for (int v = 0; v < 3; v++) {
                memcpy(Y, y3[v], sizeof Y); memcpy(UV, uv3[v], sizeof UV);
                snprintf(p, sizeof p, "%s/pic%ld_%s.ppm", out, idx, v == 0 ? "came" : v == 1 ? "hidden_before" : "hidden_marks");
                ppm(p);
                if (v) printf("%s (blocks replaced in the last 30 pictures: luma %u, colour %u)\n", p, cc[v - 1].hidden, cc[v - 1].coloured);
                else printf("%s\n", p);
            }
        }
    }
    fclose(f);
    int list = 0;
    for (int p = 0; p < BC_POS; p++) list += b.bad[p];
    printf("%ld pictures, looks %u, with bad places %u; bad places now %d:", pics, b.looks, b.found, list);
    for (int p = 0; p < BC_POS; p++) if (b.bad[p]) printf(" %d", p);
    printf("\nunits with a coded-impossibly luma block: %ld, of them marked %ld (%.1f %%); marked units %.2f %% of all\n",
           odd_all, odd_marked, odd_all ? 100.0 * odd_marked / odd_all : 0.0, pics ? 100.0 * units_marked / (pics * 5400.0) : 0.0);
    ofdm_conceal_free(&cc[0]);
    ofdm_conceal_free(&cc[1]);
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 4) return recording(argv[1], atol(argv[2]), atol(argv[3]), argc > 4 ? argv[4] : NULL);
    synthetic();
    printf("bad_carriers: %s\n", fails ? "FAILED" : "ok");
    return fails != 0;
}
