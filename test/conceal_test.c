/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Hiding of single broken blocks (view/ofdm_conceal.c):
 * cc -Wall -Wextra -O2 -ffast-math -Iview -o t test/conceal_test.c view/ofdm_conceal.c view/ofdm_blocks.c view/ofdm_tables.c -lm && ./t */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../view/ofdm_conceal.h"
#include "../view/ofdm_blocks.h"
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define W 960
#define H 720
#define ROW (60 * 62)
#define CELLS (90 * ROW)
#define BAD(LEVEL) ((LEVEL) << OFDM_SYMBOL_SHIFT)
typedef struct { uint8_t y[W * H], uv[W * H / 2]; } pic_t;
static uint8_t cells[CELLS + 96];
static uint64_t t_us = 1000000;
static unsigned long long r = 88172645463325252ull;
static unsigned rnd(void) { r ^= r << 13; r ^= r >> 7; r ^= r << 17; return (unsigned)(r >> 20); }

/* a scene of soft slopes and a few hard edges, moved on by `at` pixels */
static void scene(pic_t *p, int at) {
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        const int u = x + at;
        p->y[y * W + x] = (uint8_t)(40 + u / 12 % 60 + y / 10 + (u % 240 < 5 ? 90 : 0) + ((u + y) % 7) * 2);
    }
    for (int i = 0; i < W * H / 2; i++) p->uv[i] = (uint8_t)(i & 1 ? 120 : 132);
}
static void paint(pic_t *p, int b, int v) {
    for (int i = 0; i < 64; i++) p->y[(b / 120 * 8 + i / 8) * W + b % 120 * 8 + i % 8] = (uint8_t)v;
}
static void marks(int level) { memset(cells, BAD(level), CELLS); }
static void mark(int b, int level) { memset(cells + b / 2 * 62 + (b & 1) * 22, BAD(level), 22); }
static void hide(ofdm_conceal_t *c, pic_t *p, int kind) {
    ofdm_conceal_begin(c, OFDM_MODES[0], kind, t_us += 16667);
    for (int q = 0; q < 90; q++) ofdm_conceal_row(c, cells + q * ROW, ROW, q, p->y + q * 8 * W, p->uv + q * 4 * W, W);
}
/* blocks with a mean error of more than `by` */
static int off(const pic_t *a, const pic_t *b, int by) {
    int n = 0;
    for (int q = 0; q < 10800; q++) {
        int s = 0;
        for (int i = 0; i < 64; i++) { const int at = (q / 120 * 8 + i / 8) * W + q % 120 * 8 + i % 8; s += abs(a->y[at] - b->y[at]); }
        n += s > 64 * by;
    }
    return n;
}

int main(void) {
    static pic_t a, b, want, got;
    ofdm_conceal_t c;
    ofdm_blocks_init();
    CHECK(ofdm_conceal_init(&c) == 0);

    /* received well: nothing is touched, whatever it shows */
    scene(&a, 0); marks(0);
    hide(&c, &a, OFDM_CONCEAL_SYMBOLS);
    for (int i = 0; i < W * H; i++) b.y[i] = (uint8_t)rnd();
    memcpy(b.uv, b.y, sizeof b.uv);
    got = b;
    hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
    CHECK(!memcmp(&got, &b, sizeof b) && !c.hidden && !c.coloured);

    /* received badly, but as it should be, moving: next to nothing is touched */
    for (int k = 0; k < 4; k++) {
        marks(4); scene(&want, 4 * k); got = want;
        hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
        CHECK(off(&want, &got, 4) < 20);
    }
    /* white, black and grey blocks in it: gone; with the symbol received well they stay */
    static int at[200];
    for (int good = 0; good < 2; good++) {
        for (int k = 0; k < 2; k++) { marks(0); scene(&got, 0); hide(&c, &got, OFDM_CONCEAL_SYMBOLS); }
        scene(&want, 3); got = want;
        marks(1);
        for (int k = 0; k < 200; k++) { at[k] = 121 + k * 53; paint(&got, at[k], k % 3 ? k % 3 * 255 / 2 : 0); mark(at[k], good ? 0 : 5); }
        const int broken = off(&want, &got, 30);
        hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
        CHECK(broken > 120);
        if (good) CHECK(off(&want, &got, 30) > broken / 2);
        else CHECK(off(&want, &got, 30) * 10 < broken);
    }
    /* a lamp that was there before stays, and so does one new that the receiver is sure of */
    for (int k = 0; k < 2; k++) { marks(0); scene(&got, 0); paint(&got, 5000, 255); hide(&c, &got, OFDM_CONCEAL_SYMBOLS); }
    marks(5); mark(7000, 0);
    scene(&want, 0); paint(&want, 5000, 255); paint(&want, 7000, 200); got = want;
    hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
    CHECK(got.y[41 * 8 * W + 80 * 8 + 4] == 255 && got.y[58 * 8 * W + 40 * 8 + 4] == 200);

    /* a wrong colour goes, the luma stays */
    marks(5); scene(&want, 0); got = want;
    for (int e = 0; e < 4; e++) for (int x = 0; x < 8; x++) got.uv[(50 * 4 + e) * W + 16 * 20 + 2 * x] = 250;
    hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
    CHECK(!memcmp(got.uv, want.uv, sizeof got.uv) && c.coloured);

    /* nothing more than two pictures old: a part that is noise for long does not stand still */
    marks(0); scene(&a, 0); hide(&c, &a, OFDM_CONCEAL_SYMBOLS);
    for (int k = 1; k <= 6; k++) {
        scene(&got, 0);
        marks(0);
        for (int b1 = 4800; b1 < 5400; b1++) { paint(&got, b1, (int)(rnd() & 255)); mark(b1, 7); }
        hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
        int other = 0;                          /* blocks of a row in the middle that are not those of the first picture */
        for (int x = 0; x < 120; x++) {
            int e = 0;
            for (int l = 0; l < 8; l++) e |= memcmp(got.y + (42 * 8 + l) * W + x * 8, a.y + (42 * 8 + l) * W + x * 8, 8);
            other += e != 0;
        }
        CHECK(k <= 2 ? other < 40 : other == 120);
    }
    /* nor anything from before a gap, from a row that did not come, or from another mode */
    for (int how = 0; how < 3; how++) {
        marks(0); scene(&a, 0); paint(&a, 5000, 255); hide(&c, &a, OFDM_CONCEAL_SYMBOLS);
        if (how == 0) t_us += 100000;
        if (how == 1) ofdm_conceal_begin(&c, OFDM_MODES[0], OFDM_CONCEAL_SYMBOLS, t_us += 16667);
        if (how == 2) ofdm_conceal_begin(&c, OFDM_MODES[2], OFDM_CONCEAL_SYMBOLS, t_us += 16667);
        scene(&got, 0); paint(&got, 5000, 0); marks(7);
        hide(&c, &got, OFDM_CONCEAL_SYMBOLS);
        CHECK(got.y[41 * 8 * W + 80 * 8 + 4] < 200);
    }

    /* a picture of noise only, after a clean one: no more blocks are replaced than there is time for */
    for (int kind = OFDM_CONCEAL_GRADED; kind <= OFDM_CONCEAL_SYMBOLS; kind++) {
        marks(0); scene(&a, 0); hide(&c, &a, kind);
        marks(7);
        for (int i = 0; i < W * H; i++) got.y[i] = (uint8_t)rnd();
        for (int i = 0; i < W * H / 2; i++) got.uv[i] = (uint8_t)rnd();
        const unsigned h = c.hidden, k = c.coloured, rw = c.rows;
        hide(&c, &got, kind);
        CHECK(c.hidden - h > 500 && c.rows == rw);
        CHECK(c.hidden - h + c.coloured - k <= 1150 + 89 * 6 + 90 * 12);
    }

    /* "Hide rows": graded marks of 7 put every sign bit in most doubt, so all rows are the picture before, whole */
    c.whole_rows = 1;
    {
        marks(0); scene(&a, 0); hide(&c, &a, OFDM_CONCEAL_GRADED);
        marks(7);
        for (int i = 0; i < W * H; i++) got.y[i] = (uint8_t)rnd();
        const unsigned rw = c.rows;
        hide(&c, &got, OFDM_CONCEAL_GRADED);
        CHECK(c.rows - rw == 90 && !memcmp(got.y, a.y, sizeof got.y));
    }
    /* and a row with an eighth of its cells in doubt is the picture before, whole, colour too, at most 6 pictures in a
     * row; one with fewer is left to the blocks. Without whole_rows ("Hide") never. */
    for (int pass = 0; pass < 3; pass++) {
        const int kind = pass == 1 ? OFDM_CONCEAL_SYMBOLS : OFDM_CONCEAL_SIGNS;
        c.whole_rows = pass < 2;
        marks(0); scene(&a, 0); hide(&c, &a, kind);
        for (int k = 1; k <= 7; k++) {
            scene(&got, 2 * k);
            marks(kind == OFDM_CONCEAL_SYMBOLS ? 6 : 0);
            for (int i = 0; i < ROW / 8; i++) cells[30 * ROW + 2 * i] |= OFDM_DOUBT_SIGN;            /* row 30: 1/8 */
            for (int i = 0; i < ROW / 8 - 2; i++) cells[60 * ROW + 2 * i] |= OFDM_DOUBT_SIGN;        /* row 60: a bit less */
            for (int x = 0; x < W; x++) for (int l = 0; l < 8; l++) got.y[(30 * 8 + l) * W + x] = (uint8_t)rnd();
            for (int x = 0; x < W; x++) for (int l = 0; l < 4; l++) got.uv[(30 * 4 + l) * W + x] = (uint8_t)rnd();
            const unsigned rw = c.rows;
            hide(&c, &got, kind);
            int same = 1;
            for (int l = 0; l < 8; l++) same &= !memcmp(got.y + (30 * 8 + l) * W, a.y + (30 * 8 + l) * W, W);
            for (int l = 0; l < 4; l++) same &= !memcmp(got.uv + (30 * 4 + l) * W, a.uv + (30 * 4 + l) * W, W);
            if (!c.whole_rows) { CHECK(!same && c.rows == rw); continue; }
            CHECK(k <= 6 ? same && c.rows - rw == 1 : !same && c.rows == rw);
            int row60 = 1;                      /* the row with fewer doubts is not the picture before, whole */
            for (int l = 0; l < 8; l++) row60 &= !memcmp(got.y + (60 * 8 + l) * W, a.y + (60 * 8 + l) * W, W);
            CHECK(!row60);
        }
    }

    /* odd_rows: without any marks (a recording without them, "Hide" while every symbol is doubted alike) a row with blocks
     * coded as no encoder does has its other broken blocks hidden too; a row without such blocks is left as it came, and
     * so is everything with odd_rows off */
    {
        static uint8_t odd[22];
        int found = 0;
        for (int t = 0; t < 100000 && !found; t++) {
            for (int i = 0; i < 22; i++) odd[i] = (uint8_t)(rnd() & 15u);
            found = ofdm_luma_odd(OFDM_MODES[0], odd);
        }
        memset(cells, 0, CELLS);
        CHECK(found && !ofdm_luma_odd(OFDM_MODES[0], cells));
        c.whole_rows = 0;
        for (int on = 0; on < 2; on++) {
            c.odd_rows = on;
            for (int k = 0; k < 2; k++) { memset(cells, 0, CELLS); scene(&got, 0); hide(&c, &got, OFDM_CONCEAL_SIGNS); }
            memset(cells, 0, CELLS);
            for (int u = 50; u < 58; u++) memcpy(cells + 40 * ROW + u * 62, odd, 22);              /* row 40: 8 odd blocks */
            scene(&want, 0); got = want;
            for (int k = 0; k < 10; k++) { paint(&got, 40 * 120 + 4 + 9 * k, 255); paint(&got, 70 * 120 + 4 + 9 * k, 255); }
            hide(&c, &got, OFDM_CONCEAL_SIGNS);
            int left40 = 0, left70 = 0;
            for (int k = 0; k < 10; k++) {
                left40 += got.y[(40 * 8 + 4) * W + (4 + 9 * k) * 8 + 4] == 255;
                left70 += got.y[(70 * 8 + 4) * W + (4 + 9 * k) * 8 + 4] == 255;
            }
            CHECK(left70 == 10);
            CHECK(on ? left40 == 0 : left40 == 10);
        }
        c.odd_rows = 0;
    }

    c.whole_rows = 1;                           /* (with whole rows too) */
    c.odd_rows = 1;
    /* every mode, marks of every kind, rows cut short or out of order: stays inside its memory (build with -fsanitize=address) */
    for (int m = 0; m < OFDM_NUM_MODES; m++) for (int kind = 0; kind < 3; kind++) {
        const ofdm_mode_t *const mo = OFDM_MODES[m];
        const size_t rc = ofdm_mode_row_cells(mo);
        uint8_t *const in = malloc(rc), *const y = malloc((size_t)mo->w * 8u), *const uv = malloc((size_t)mo->w * 4u);
        for (int k = 0; k < 3; k++) {
            ofdm_conceal_begin(&c, mo, kind, t_us += 11111);
            for (int q = 0; q < mo->rows; q++) {
                for (size_t i = 0; i < rc; i++) in[i] = (uint8_t)rnd();
                for (int i = 0; i < mo->w * 8; i++) y[i] = (uint8_t)rnd();
                for (int i = 0; i < mo->w * 4; i++) uv[i] = (uint8_t)rnd();
                ofdm_conceal_row(&c, in, q % 5 ? rc : rnd() % rc, q % 7 ? q : mo->rows - 1 - q, y, uv, mo->w);
            }
        }
        free(in); free(y); free(uv);
    }
    ofdm_conceal_free(&c);
    printf(fails ? "%d failed\n" : "ok\n", fails);
    return fails != 0;
}
