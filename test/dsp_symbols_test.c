/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The DSP engine's pictures keep their place when symbols in the middle of one are spoiled, skipped or come twice.
 * cc -Wall -Wextra -Iview -Igen -o t test/dsp_symbols_test.c view/ofdm_datalink.c view/ofdm_tables.c view/ofdm_blocks.c -lm && ./t */
#include "../view/ofdm_rx_dsp.c"
#include <stdio.h>

#define PICS  24
#define LAST  (PICS - 2)        /* the last one sent whole */
#define AT    12                /* the picture something happens to */
static int fails;
#define CHECK(x) do { if (!(x)) { printf("%d: %s\n", __LINE__, #x); fails++; } } while (0)

static uint8_t sent[PICS][334800];
static int came[PICS], wrong[PICS], rows_wrong[PICS], cells[PICS], extra;
static long doubted;
static int marked;                              /* the upper bits of all that are doubted */
static uint32_t rnd = 1;
static uint32_t rn(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return rnd; }

static void on_frame(void *ctx, const uint8_t *c, size_t n, const ofdm_mode_t *m) {
    (void)ctx; (void)m;
    int best = 0, least = 1 << 30;
    for (int p = 0; p < PICS; p++) {                        /* by its first row: that one is never touched */
        int e = 0;
        for (int i = 0; i < 2000; i++) e += (c[i] & 15) != sent[p][i];
        if (e < least) { least = e; best = p; }
    }
    if (least > 200 || came[best]) { extra++; return; }
    came[best] = 1;
    for (size_t i = 0; i < n; i++) { doubted += c[i] > 15; marked |= c[i] & 0xf0; }
    cells[best] = (int)n;
    for (int r = 0; r < 90; r++) {
        int e = 0;
        for (int i = r * 3720; i < (r + 1) * 3720; i++) e += (size_t)i >= n || (c[i] & 15) != sent[best][i];
        wrong[best] += e;
        rows_wrong[best] += e > 1000;
    }
}

typedef struct {
    int loud, skip, twice, hidden, ph_bad;  /* symbols from the 150th of picture AT on */
    int other;                                  /* a transmitter with sequences of its own */
    int old;                                    /* the rule as it was */
    int doubt;                                  /* ofdm_dsp_set_doubt */
    int nohdr;                                  /* picture AT's header unreadable: placed by the flywheel */
    int mid;                                    /* picture AT's symbols at -10 dB (between BAD_SYM and BAD_KEEP) */
    int keep;                                   /* ofdm_dsp_set_fly_keep */
} what_t;

static ofdm_dsp_count_t run(what_t w) {
    static uint8_t nib[448], code[896];
    const int16_t dl[6] = { 0 };
    memset(came, 0, sizeof came); memset(wrong, 0, sizeof wrong); memset(rows_wrong, 0, sizeof rows_wrong); memset(cells, 0, sizeof cells);
    extra = 0; rnd = 7;
    setenv("OFDM_SEQ", w.old ? "0" : "1", 1);
    ofdm_frontend_t *fe = ofdm_dsp_create(OFDM_BAND_WIDE);
    ofdm_dsp_set_doubt(fe, w.doubt);
    ofdm_dsp_set_fly_keep(fe, w.keep);
    doubted = marked = 0;
    uint32_t idx = 0;
    int ph = 0, at = 0, tail = -1;              /* at: cells sent of this picture; tail: of the one before, sent as symbol 2 */
    for (int p = 0; p < PICS; p++) {
        const int len = 426 + (p % 7 == 6), holes[4] = { 30 + (int)(rn() % 90), 180 + (int)(rn() % 60), 300 + (int)(rn() % 100), 424 };
        int before = at;
        at = 0;
        for (int k = 0; k < len; k++, idx++, ph = (ph + 3) & 3) {
            const int hole = k == holes[0] || k == holes[1] || k == holes[2] || (len == 427 && k == holes[3]);
            const int pic = k >= 17 && !hole, last = k == 2 && tail >= 0;
            for (int i = 0; i < OFDM_EQ_NB; i++) code[i] = rn() & 15;
            if (pic || last) {
                const uint8_t *from = sent[last ? tail : p];
                int *n = last ? &before : &at;
                for (int i = 0; i < g_lay.n_cell[ph] && *n < 334800; i++, (*n)++)
                    code[g_lay.cell[ph][i] - B0] = from[*n] ^ g_lay.gx_cell[ph][i];
            } else if (k != 2 && w.nohdr && p == AT) {
                /* noise where the sequences were */
            } else if (k != 2) {
                for (int i = 0; i < OFDM_EQ_NB; i++) {
                    const int bit = w.other ? (i * 7 + i / 5 + (k == 3)) & 1 : g_seq[k == 3 ? SEQ_SYNC : SEQ_FILL][i];
                    code[i] = (uint8_t)(4 | (code[i] & 2) | bit);
                }
            }
            const int in = p == AT && k >= 150, n = k - 150;
            const int loud = in && n < w.loud;
            if (loud) for (int i = 0; i < OFDM_EQ_NB; i++) code[i] = 12 | (rn() & 3);       /* all on the outer ring */
            for (int i = 0; i < 448; i++) nib[i] = (uint8_t)(code[2 * i] | code[2 * i + 1] << 4);
            if (in && n < w.skip) continue;
            if (in && n < w.hidden) { idx--; continue; }
            int told = ph;
            if (in && n < w.ph_bad) told = (ph + 1) & 3;
            const uint8_t flags = loud || (in && n < w.ph_bad) ? 0x12 : 0x13;
            for (int twice = 0; twice <= (in && n < w.twice); twice++)
                ofdm_dsp_push(fe, idx, (uint8_t)told, flags, 8192, loud ? 60000 : (w.mid && p == AT && pic) ? 3277 : 300, 1.0f, dl, nib, on_frame, NULL);
        }
        tail = p;
    }
    ofdm_dsp_count_t c;
    ofdm_dsp_count(fe, &c);
    ofdm_dsp_destroy(fe);
    return c;
}

static int others(void) {                       /* pictures beside AT that did not come, or not as sent */
    int n = 0;
    for (int p = 3; p <= LAST; p++) n += p != AT && (!came[p] || wrong[p]);
    return n + extra;
}

int main(void) {
    for (int p = 0; p < PICS; p++) for (int i = 0; i < 334800; i++) sent[p][i] = rn() & 15;
    layout_init();
    ofdm_dsp_count_t c;

    for (int old = 0; old < 2; old++) {         /* nothing wrong: nothing changes */
        c = run((what_t){ .old = old });
        CHECK(!others() && came[AT] && !wrong[AT]);
        CHECK(!c.kept && !c.filled && !c.twice && !c.ph_odd && !c.lost_pics);
    }
    /* 24 symbols too loud: as it was, a mosaic from there on and at least 5 rows short (the flight's 48 grey lines) */
    c = run((what_t){ .loud = 24, .old = 1 });
    CHECK(came[AT] && rows_wrong[AT] > 55 && 334800 - cells[AT] > 5 * 3720 && 334800 - cells[AT] <= 6 * 3720 && c.lost_pics == 1);
    c = run((what_t){ .loud = 24 });            /* now: these symbols' rows, no others */
    CHECK(!others() && came[AT] && cells[AT] == 334800 && rows_wrong[AT] <= 7 && c.lost_pics == 0);
    CHECK(c.saved_pics == 1 && c.kept == 24 && !doubted);
    run((what_t){ .loud = 24, .doubt = 1 });    /* marked are just these */
    CHECK(doubted >= 22 * 823 && doubted <= 24 * 824 && rows_wrong[AT] <= 7);
    run((what_t){ .loud = 24, .doubt = 4 });    /* with how badly: as noise, and doubted as before */
    CHECK(doubted >= 22 * 823 && doubted <= 24 * 824 && rows_wrong[AT] <= 7 && marked == (7 << OFDM_SYMBOL_SHIFT | OFDM_DOUBT_SIGN));
    run((what_t){ .skip = 4, .doubt = 4 });     /* cells that never came are noise too, but nothing to draw soft */
    CHECK(doubted >= 3 * 823 && marked == 7 << OFDM_SYMBOL_SHIFT);
    c = run((what_t){ .loud = 80 });
    CHECK(!others() && came[AT] && cells[AT] == 334800);    /* (one without cells was among these 80: not told, the rest is one off) */

    c = run((what_t){ .skip = 4, .old = 1 });   /* the radio skipped a bank and says so in its count */
    CHECK(rows_wrong[AT] > 55);
    c = run((what_t){ .skip = 4 });
    CHECK(!others() && came[AT] && cells[AT] == 334800 && rows_wrong[AT] <= 2 && c.gap_pics == 1 && c.filled == 4);

    c = run((what_t){ .twice = 4 });
    CHECK(!others() && came[AT] && !wrong[AT] && c.twice == 4);

    c = run((what_t){ .ph_bad = 6 });           /* bad symbols with a wrong pilot phase */
    CHECK(!others() && came[AT] && !wrong[AT] && c.ph_odd == 6 && !c.ph_turns);

    c = run((what_t){ .hidden = 1 });           /* one lost that the count does not show: seen by its phase, and over with the next */
    CHECK(!others() && c.ph_turns == 1);

    c = run((what_t){ .other = 1 });            /* other sequences: as it was */
    CHECK(!others() && came[AT] && !wrong[AT] && !c.kept);
    c = run((what_t){ .other = 1, .loud = 24 });
    CHECK(rows_wrong[AT] > 55 && !c.kept);

    /* fly_keep: a picture placed by the flywheel (its header unreadable) whose symbols are all at -10 dB */
    /* fly_keep: a picture placed by the flywheel (its header unreadable). (This harness's pictures do not keep the
     * camera's rhythm, so the flywheel places it off by some symbols: only whether it is shown is checked.) */
    run((what_t){ .nohdr = 1 });
    CHECK(came[AT]);                            /* the flywheel places it */
    run((what_t){ .nohdr = 1, .mid = 1 });
    CHECK(!came[AT]);                           /* as it was: its symbols at -10 dB drop it, the last picture stands */
    run((what_t){ .nohdr = 1, .mid = 1, .keep = 1 });
    CHECK(came[AT]);                            /* fly_keep: shown */
    run((what_t){ .nohdr = 1, .loud = 300, .keep = 1 });
    CHECK(!came[AT]);                           /* fly_keep: symbols worse than -5 dB still drop it */
    run((what_t){ .mid = 1, .keep = 1 });
    CHECK(!others() && came[AT] && !wrong[AT]); /* with its header read nothing changes */
    run((what_t){ .mid = 1 });
    CHECK(!others() && came[AT] && !wrong[AT]);
    printf(fails ? "%d FAILED\n" : "dsp_symbols: ok\n", fails);
    return fails != 0;
}
