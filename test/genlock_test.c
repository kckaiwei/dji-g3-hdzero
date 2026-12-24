/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The way from the air to the panel, simulated with the real beam.h and genlock.h:
 *   cc -O2 -Iview test/genlock_test.c -lm -o /tmp/genlock_test && /tmp/genlock_test
 * Rows come as measured in a recording (first row 256 us after the beginning, 177.85 us each), in USB blocks of 783 us;
 * decoding 122 us a row (11 ms a picture in the goggles' log), now and then held up. Wait: from a row complete on the air
 * to the panel's first pass over it. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "genlock.h"

#define MAX_ROWS 135
/* what differs between the modes: rows, panel lines a row, refreshes a picture, where the picture begins and how many
 * symbols a row takes, a symbol, the time to decode a row, a picture */
typedef struct { int rows, lines, every; double from, row, sym, dec, pic; } mode_t_;
static const mode_t_ P720 = { 90, 12, 1, 17, 4.544, 39.11, 122, 2983.0 * 1056 / 27 / 7 };
static const mode_t_ P1080_30 = { 135, 8, 2, 34, 6.06, 39.11, 150, 3409.0 * 1056 / 27 / 4 };
static const mode_t_ P540_60 = { 67, 16, 1, 38, 3.43, 61.87, 150, 808.1 * 1056 / 17.06667 / 3 };
static const mode_t_ P540_90 = { 67, 16, 1, 38, 3.43, 39.11, 150, 3125.0 * 1056 / 27 / 11 };
static const mode_t_ *M = &P720;
#define ROWS     (M->rows)
#define PIC_US   (M->pic)
#define ROW_US   (M->row * M->sym)
static unsigned long long rs = 1;
static double rnd(void) { rs = rs * 6364136223846793005ULL + 1442695040888963407ULL; return (double)(rs >> 33) / 2147483648.0; }
static double ex(double m) { return -m * log(1.0 - rnd() * 0.999999); }
static int fails;
static int direct;                /* rows go into the picture on the panel */
static double away = 10;          /* seconds without pictures at `cut` */
static double jump = 8000;        /* where the camera's pictures begin after it was off; 0: it was only out of reach */
static double ppm2 = 1e9;         /* the camera that comes back is another one, of this rate */
static int ground = 1;            /* its OSD: gl_panel; 0: from second 60 on */
static double lands = 1e9;        /* second from which on it says disarmed again */
static double stored = 1e9;       /* ppm, the rate from an earlier run; 1e9: none */
static double often = 0.0003;     /* hold-ups a row */
static double jam = 0, jam_s = 0; /* us of samples that wait at the start, and the seconds that they take to be worked off */
static double arms = 60;          /* with ground 0: from this second on */
static int rows_timing;           /* gl_timing_rows */
static double eq_us = 0;          /* a symbol in the equalizer: a block's rows do not come all at once */
/* With `stages`, E3T's threads one by one instead of `pipe` and `eq_us`: a block is unpacked, then each of its symbols is
 * tracked, turned and equalized on three cores, 15 (`look`) behind; a sleeping thread is woken after `batch` symbols or at the
 * block's end, the picture's thread after every `row_wake` rows. The times are estimates for the goggles' cores. */
static int stages, batch = 16, row_wake = 4, look = 15;
static double hook_us = 1000;
static int naps = 1;              /* the hook sleeps until the radio's next tick after 16 blocks without a pause (hook.c, busy) */
/* With `part`, the DSP engine: a USB transfer brings that many symbols (S2_DEMOD_PART_SHIFT; 32 is what all images can do).
 * Counted from ap_ofdm.c, not measured: the DSP takes 119 us for a bank of 4 symbols once it is complete; a bank is sliced by
 * the DSP's work on the second one after it, or with `soon` right after its work on the next one, for 34 us more,
 * or with 2 (radio_soon) after its own, in the same time without the bank between. */
static int part, soon;
static double ahead;              /* genlock_t.ahead */
static int trim;                  /* genlock_t.trim */
/* How late a block leaves the radio: it packs 7 % faster than the samples come (log: 18.7 + 2.6 of 23 cycles a sample), so
 * what a nap of up to 1 ms leaves behind takes as long as the next 16 blocks to work off */
static double nap_late(double block, double grid) {
    static double last, late; static int n;
    if (!naps) return 0;
    if (block < last) { late = 0; n = 0; last = block; }
    while (last < block - 0.5 * grid) {
        last += grid;
        late -= 0.07 * grid; if (late < 0) late = 0;
        if (++n % 17 == 0) late += rnd() * 1000;
    }
    return late;
}
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int cmp(const void *a, const void *b) { const double x = *(double *)a, y = *(double *)b; return x < y ? -1 : x > y; }
typedef struct { double mean, p99, top, mid, bot, sync, tail, late, rep, set_s, slack, ppm, last_set, after, req, counted; int sets, off, hz100, held, set; } res_t;

/* lock: 0 the panel's 100 Hz, 1 genlock; margin: for 100 Hz; ppm, warm: the camera's clock, and how much it slows down with
 * a time constant of 60 s; cut: no pictures for `away` from this second on; hold: mean of the hold-ups, us */
static res_t run(int lock, int margin, double ppm, double warm, double cut, double hold, int secs, unsigned seed) {
    rs = seed * 7919ULL + 1; for (int i = 0; i < 8; i++) rnd();
    res_t R = { 0 };
    genlock_t g; memset(&g, 0, sizeof g); g.ahead = ahead; g.trim = trim;
    double back = 1e18, as = 0; long an = 0;                    /* after: the mean from 10 s after the cut on */
    beam_t bm; memset(&bm, 0, sizeof bm);
    double vs = rnd() * 10000, per = 9991.92, row = 8.986, shown_from = 0;
    const double grid = 21152 / 27.0, gridp = rnd() * grid;
    double busy = 0, air = 20000 + rnd() * 16667; const double t0 = air; double  last_sync = 0, watch = 0;
    long n = 0, tears = 0, reps = 0, np = 0; double sum = 0, st = 0, sm = 0, sb = 0, ssync = 0, stail = 0;
    static double *all; static long cap; if (!all) all = malloc((cap = 8000000) * sizeof *all);
    for (long pic = 0; air < secs * 1e6; pic++) {
        const double t = air * 1e-6;
        const double Tc = PIC_US * (1 + (ppm + warm * (1 - exp(-t / 60))) * 1e-6);
        air += Tc;
        if (cut > 0 && t > cut) { air += floor(away * 1e6 / Tc) * Tc + jump; cut = 0; back = air; if (ppm2 < 1e8) ppm = ppm2; }
        /* up to the worker: end of the radio's block, hook and USB 1000, unpack and tracking 300, equalizer 590 behind */
        double av[MAX_ROWS], done[MAX_ROWS], late_by = 0;
        const double since = (air - t0) * 1e-6, pipe = 1000 + 300 + 590 + (since < jam_s ? jam * (1 - since / jam_s) : 0);
#define ON_AIR(r)  (air + (M->from + M->row * ((r) + 1)) * M->sym)
#define BLOCK(t)   (ceil(((t) - gridp) / grid) * grid + gridp)
        const double b = BLOCK(ON_AIR(0) - 256 + pipe) + ex(40);
        for (int r = 0; r < ROWS; r++) {
            const double at = ON_AIR(r) + pipe, block = BLOCK(at);
            av[r] = block + 60 + (20 - (block - at) / M->sym) * eq_us;
        }
        double b_at = b;
        if (stages) {
            const double UNPACK = 90, TRACK = 12, TURN = 3, EQ = 25, WAKE = 30;
            for (int r = -1; r < ROWS; r++) {
                /* the symbol that completes the row (-1: shows that a picture begins) is let go of `look` symbols later */
                const double at = air + (M->from + (r < 0 ? M->row - 6.5 : M->row * (r + 1))) * M->sym + look * M->sym + hook_us;
                const double block = ceil((at - gridp) / grid) * grid + gridp;
                const int n = (int)(grid / M->sym), i = n - 1 - (int)((block - at) / M->sym);     /* its place in the block */
                const double first = (batch < n ? batch : n) * (TRACK + TURN);
                const double out = block + nap_late(block, grid) + UNPACK + first + 2 * WAKE + (i + 1) * EQ;
                if (r < 0) b_at = out + ex(40); else av[r] = out;
            }
        }
        if (part) {
            const double BANK = 4 * 39.11, CHUNK = 8 * BANK, phase = gridp / grid * CHUNK, USB = 60, SYM = 6, WAKE = 30;
            const double ready = soon ? (soon > 1 ? 0 : BANK) + 119 + 34 : 2 * BANK + 119;       /* the last bank's symbols, after its end */
            for (int r = -1; r < ROWS; r++) {
                const double at = air + (M->from + (r < 0 ? M->row - 6.5 : M->row * (r + 1))) * M->sym;
                const double len = part * 39.11, end = ceil((at - phase) / len) * len + phase;     /* of its part, on the air */
                const double out = end + ready + USB * part / 32 + 2 * WAKE + (part - floor((end - at) / 39.11)) * SYM;
                if (r < 0) b_at = out + ex(40); else av[r] = out;
            }
        }
        for (int r = 0; r < ROWS; r++) {
            const int last = r | (row_wake - 1), w = lock && r == 0 ? 0 : last < ROWS ? last : ROWS - 1;         /* woken by the first and every fourth row */
            double s = av[r] > busy ? av[w] : busy;
            if (rnd() < often) late_by = ex(hold); else late_by = 0;
            done[r] = busy = s + M->dec + ex(6) + late_by;
        }
        /* the panel until then */
        while (vs + per < b) { vs += per; }
        double sync = 0; int early = 0;
        const int is_lock = lock && bm.own > 0;       /* the panel does, whether or not it is meant to */
        const double row1 = lock ? g.T0 > 0 && g.h ? gl_next(&g) : 14.58 : row;
        if (lock) { const double T0 = PIC_US / M->every; const int other = g.T0 != T0; g.every = M->every; g.in = M == &P720 ? 177.85 / 12 : ROW_US / M->lines; g.direct = direct; gl_begin(&g, T0, b_at); if (other && stored < 1e8) gl_rate(&g, stored); if (!g.set || g.due) { int h, v; (rows_timing ? gl_timing_rows : gl_timing)((gl_period(&g) > 0 ? gl_period(&g) : T0) * gl_slower(&g), M == &P720 ? 177.85 / 12 : ROW_US / M->lines, &h, &v); g.h = h; g.v = v; } }
        double need = -1e18, t_push = 0;
        for (int r = 0; r < ROWS; r++) {
            const double w = direct ? gl_row_direct(r, M->lines, row1, done[r]) : gl_row(r, M->lines, row1, done[r]);
            if (w > need) need = w;
            if (!early) {
                const uint64_t now = (uint64_t)done[r], end = now + (uint64_t)((ROWS - 1 - r) * (M == &P720 ? 182 : ROW_US));
                const uint64_t v = beam_sync(&bm, now, 0);
                const int in_time = M->every > 1 && bm.own > 0 ? (double)beam_sync(&bm, now, 0) >= gl_not_before(&g, b) : bm.own > 0;
                if (in_time || (bm.own <= 0 && v && end + margin <= v + BEAM_LAST)) { early = 1; t_push = done[r]; }
            }
        }
        if (!early) t_push = done[ROWS - 1];
        if (lock) gl_need(&g, need);
        sync = vs; while (sync < t_push + 1200) sync += per;
        if (direct) { sync = vs; while (sync + GL_BLANK * row < done[0]) sync += per; }       /* a row is seen when the panel comes by next */
        if (pic > 30 && last_sync > 0) {
            const double want = sync - last_sync;
            if (lock && g.set && want > (M->every + 0.5) * per) reps++;
        }
        /* a picture that the next one overtakes is not seen; its rows do not count */
        if (pic > 60 && (!lock || is_lock) && sync > last_sync) {
            int tore = 0;
            for (int r = 0; r < ROWS; r++) {
                double at = sync + (GL_BLANK + r * M->lines) * row;
                while (done[r] > at) { tore = 1; at += per; }
                const double w = at - ON_AIR(r);
                if (n < cap) all[n] = w;
                n++; sum += w;
                if (air > back + 10e6) { an++; as += w; }
                if (r == 0) st += w; if (r == ROWS / 2 - 1) sm += w; if (r == ROWS - 1) sb += w;
            }
            R.counted += done[ROWS - 1] > sync + beam_last(gl_runs(&g, &bm));        /* as the log's late */
            tears += tore; np++; ssync += sync - av[ROWS - 1]; stail += done[ROWS - 1] - av[ROWS - 1];
        }
        last_sync = sync;
        /* the display lets go of the one before at that sync */
        beam_seen(&bm, (uint64_t)(sync + 30 + ex(40)));
        (void)shown_from;
        if (!lock) continue;
        if (b - watch > 1e6) { watch = b; gl_watch(&g, &bm); }
        const int act = gl_panel(&g, &bm, bm.own > 0, t > lands || (!ground && t < arms) ? 1 : ground, b);
        R.held += act == GL_HELD;
        if (act == GL_OWN) { per = 9991.92; row = 8.986; memset(&bm, 0, sizeof bm); R.hz100++; }
        if (act == GL_SET) {                                          /* view.c: panel_set */
            R.sets++; R.last_set = b * 1e-6;
            gl_take(&g);
            per = (double)g.h * g.v / BEAM_PIXELS; row = g.h / BEAM_PIXELS;
            double at = gl_sync(&g) + (-400 + rnd() * 1300);           /* what pace_again lets through */
            while (at < b + 600000) at += per;
            vs = at - 60 * per; while (vs + per < b) vs += per;
            memset(&bm, 0, sizeof bm); bm.own = per;
            if (!R.set_s) R.set_s = b * 1e-6;
            last_sync = 0;
            gl_done(&g, 1);
        }
    }
    R.after = an ? as / an / 1e3 : 0;
    if (!np) return R;
    const long m = n < cap ? n : cap;
    qsort(all, (size_t)m, sizeof *all, cmp);
    R.mean = sum / n / 1e3; R.p99 = all[(long)(m * 0.999)] / 1e3;
    R.top = st / np / 1e3; R.mid = sm / np / 1e3; R.bot = sb / np / 1e3; R.sync = ssync / np / 1e3; R.tail = stail / np / 1e3;
    R.late = 100.0 * tears / np; R.rep = 100.0 * reps / np; R.off = g.off; R.slack = g.slack / 1e3; R.ppm = gl_ppm(&g);
    R.req = g.req / 1e3; R.counted *= 100.0 / np; R.set = g.set;
    return R;
}
static void show(const char *s, res_t r) {
    printf("%-34s mean %5.2f top %5.2f mid %5.2f bottom %5.2f p99.9 %5.2f  sync %5.2f tail %4.2f late %.2f%% repeated %.2f%% sets %d (%.1f s) off %d slack %.1f ppm %.1f\n",
           s, r.mean, r.top, r.mid, r.bot, r.p99, r.sync, r.tail, r.late, r.rep, r.sets, r.last_set, r.off, r.slack, r.ppm);
}

int main(int ac, char **av) {
    const double hold = ac > 1 ? atof(av[1]) : 900;
    if (ac > 2) often = atof(av[2]);
    res_t a = run(0, 2500, 5, 0, 0, hold, 300, 1), b = run(0, 1500, 5, 0, 0, hold, 300, 1), c = run(0, 800, 5, 0, 0, hold, 300, 1);
    show("100 Hz, margin 2500 (as flown)", a); show("100 Hz, margin 1500", b); show("100 Hz, margin 800", c);
    res_t d = run(1, 0, 5, 0, 0, hold, 300, 1);
    show("genlock", d);
    CHECK(d.sets == 1 && !d.off, "a steady camera: set once"); CHECK(d.mean < a.mean - 5.0, "genlock gains");
    CHECK(fabs(d.ppm - 5) < 1.5, "rate"); CHECK(d.rep < 0.5 && d.late < 1.0, "stutter or tears");
    for (int s = 0; s < 8; s++) {
        ground = s < 4 ? 0 : 1;
        res_t e = run(1, 0, s & 1 ? -30 : 30, s & 2 ? 15 : 8, 0, hold, 300, 10u + (s & 3)); show(ground ? "genlock, camera warms up, ground" : "genlock, camera warms up", e);
        CHECK(e.sets <= (ground ? 3 : 1) && !e.off && !e.hz100, "the panel goes black, %d times", e.sets); CHECK(e.mean < a.mean - 3.5, "warm gains");
    }
    /* out of reach, the camera went on: never black, however long. Only on the ground a drift is put right */
    static const double AWAY[] = { 0.2, 0.9, 2, 4, 9, 30, 90 };
    for (ground = -1; ground <= 1; ground++)
        for (int i = 0; i < 7; i++) for (int s = 0; s < 4; s++) {
            away = AWAY[i]; jump = 0;
            res_t e = run(1, 0, s & 1 ? -20 : 20, s & 2 ? 10 : 0, 100, hold, 300, 40u + s);
            CHECK(e.sets <= (ground > 0 ? 3 : 1) && e.sets && !e.hz100 && !e.off && e.after < 8.5, "out of reach for %.1f s, ground %d: sets %d, 100 Hz %d, then %.2f ms", away, ground, e.sets, e.hz100, e.after);
        }
    /* a new battery: the pictures begin anywhere. Set again soon, and only once */
    for (ground = -1; ground <= 1; ground += 2) for (away = 10; away < 100; away += 37)
        for (jump = 700; jump < 16000; jump += 1700) {
            res_t e = run(1, 0, 5, 0, 100, hold, 300, 4);
            CHECK(!e.off && e.sets <= 2 && e.last_set < 100 + away + 6.5 && fabs(e.ppm - 5) < 1.5 && e.after < 8.5, "battery, %.0f s, %.0f us: sets %d, the last at %.1f s, %.1f ppm, then %.2f ms",
                  away, jump, e.sets, e.last_set, e.ppm, e.after);
        }
    away = 10; jump = 8000; ground = 1;
    { res_t e = run(1, 0, 5, 0, 100, hold, 300, 4); show("genlock, new battery", e); }
    /* the same in flight: not now, but once it has landed */
    ground = 0; lands = 200;
    { res_t e = run(1, 0, 5, 0, 100, hold, 300, 4); show("genlock, armed until 200 s", e); CHECK(e.sets == 2 && e.last_set >= 200 && e.last_set < 201, "armed: sets %d at %.1f s", e.sets, e.last_set); }
    lands = 1e9; ground = -1; away = 4;
    { res_t e = run(1, 0, 5, 0, 100, hold, 300, 4); show("genlock, VTX restarts in 4 s", e); CHECK(e.sets == 1 && !e.hz100, "restart in flight: sets %d", e.sets); }
    ground = 0; lands = 200;
    { res_t e = run(1, 0, 5, 0, 100, hold, 300, 4); show("genlock, the same, lands at 200 s", e); CHECK(e.sets == 2 && e.last_set > 200 && e.last_set < 204, "landed: sets %d at %.1f s", e.sets, e.last_set); }
    lands = 1e9; ground = -1;
    /* another craft: its rate is wrong at first, and put right on the ground only */
    away = 15; ppm2 = -25;
    for (ground = -1; ground <= 1; ground += 2) {
        res_t e = run(1, 0, 15, 0, 100, hold, 300, 4); show("genlock, another craft", e);
        CHECK(e.sets == (ground > 0 ? 3 : 2) && !e.hz100 && e.last_set < 160, "another craft, ground %d: sets %d at %.1f s", ground, e.sets, e.last_set);
    }
    ppm2 = 1e9; away = 10;
    /* the rate is known from an earlier run, right or wrong: set within 3 s; in flight never again, and no picture much later or torn */
    for (ground = -1; ground <= 1; ground++) {
        static const double OFF[] = { 0, 8, -8, 20, -20, 60, -60 };
        for (int i = 0; i < 7; i++) {
            char s[60]; snprintf(s, sizeof s, "stored rate %+.0f ppm off, ground %d", OFF[i], ground);
            stored = 5 + OFF[i];
            res_t e = run(1, 0, 5, 0, 0, hold, 300, 4); show(s, e);
            CHECK(e.set_s < 3 && !e.hz100 && !e.off, "%s: set at %.1f s", s, e.set_s);
            CHECK(e.sets <= (ground >= 0 ? 2 : 1) && e.last_set < 60, "%s: %d sets, the last at %.1f s", s, e.sets, e.last_set);       /* armed from second 60 on */
            if (fabs(OFF[i]) < 10 || ground > 0) CHECK(e.mean < a.mean - 3.5 && e.late < 2.0, "%s: %.2f ms, %.2f %% late", s, e.mean, e.late);
        }
    }
    /* The receiver's queue at the start (E3T, 2026-12-20: 12 ms of it for 0.3 s; the sync came 8 ms late ever after) */
    ground = 1; stored = 5;
    const res_t clean = run(1, 0, 5, 0, 0, hold, 120, 4);
    static const double JAM_S[] = { 0.15, 0.3, 0.7, 1.2, 1.9 };
    for (ground = -1; ground <= 1; ground += 2) for (int i = 0; i < 5; i++) for (jam = 5000; jam < 14000; jam += 3750) for (unsigned s = 4; s < 8; s++) {
        jam_s = JAM_S[i];
        const res_t e = run(1, 0, 5, 0, 0, hold, 120, s);
        CHECK(e.req < clean.req + 1.5 && e.mean < clean.mean + 1.5, "a queue of %.1f ms for %.2f s, ground %d: wants %.2f ms (else %.2f), mean %.2f (%.2f)", jam / 1e3, jam_s, ground, e.req, clean.req, e.mean, clean.mean);
        CHECK(e.set_s < 4.5 && e.sets <= (ground > 0 ? 2 : 1) && e.late < 2.0, "a queue at the start: set at %.1f s, %d times, %.2f %% late", e.set_s, e.sets, e.late);
    }
    /* if it lasts longer than that is looked for: put right on the ground, once, and never in flight */
    jam = 9000; jam_s = 5; ground = 1;
    { const res_t e = run(1, 0, 5, 0, 0, hold, 120, 4); show("genlock, a queue for 5 s", e); CHECK(e.sets <= 2 && e.last_set < 12 && e.req < clean.req + 1.5, "a long queue: %d sets, wants %.2f ms", e.sets, e.req); }
    jam = 2000; jam_s = 4;                                      /* too little to be told by, and the watch lets 5 ms pass: GL_LOOK */
    { const res_t e = run(1, 0, 5, 0, 0, hold, 120, 4); show("genlock, 2 ms for 4 s", e); CHECK(e.sets == 2 && e.last_set < 35 && e.slack < 1.5, "2 ms for 4 s: %d sets, the last at %.1f s, %.1f ms off", e.sets, e.last_set, e.slack); }
    jam = 9000; jam_s = 5;
    ground = 0; arms = 5;
    { const res_t e = run(1, 0, 5, 0, 0, hold, 120, 4); show("the same, armed at 5 s", e); CHECK(e.sets == 1 && !e.hz100, "a long queue, armed: %d sets", e.sets); }
    lands = 80;
    { const res_t e = run(1, 0, 5, 0, 0, hold, 120, 4); show("the same, lands at 80 s", e); CHECK(e.sets == 2 && e.last_set >= 80 && e.last_set < 81, "a long queue, landed: %d sets, the last at %.1f s", e.sets, e.last_set); }
    jam = jam_s = 0; lands = 1e9;
    /* The stored rate turns out wrong in flight (2026-12-20: -20.3 stored, -5): the panel goes on with our timing, and that is
     * what the pictures are measured against; it is not given up either, however far it drifts */
    arms = 15; stored = -20.3;
    { const res_t e = run(1, 0, -5, 0, 0, hold, 100, 4); show("a wrong rate in flight", e);
      CHECK(e.set && e.sets == 1 && !e.hz100 && !e.off && e.counted < 2.0, "a wrong rate in flight: set %d (%d), %.1f %% counted late", e.set, e.sets, e.counted); }
    lands = 280;
    { const res_t e = run(1, 0, -5, 0, 0, hold, 300, 4); show("the same, lands at 280 s", e);
      CHECK(e.set && e.sets == 2 && !e.hz100 && !e.off && e.last_set >= 280 && e.last_set < 281, "a wrong rate, landed: set %d (%d, the last at %.1f s), 100 Hz %d", e.set, e.sets, e.last_set, e.hz100); }
    arms = 60; lands = 1e9;
    stored = 1e9; ground = 1;
    /* The other choice of the panel's timing (setting panel_rows), with E3T's blocks as they come out of the equalizer */
    eq_us = 25;
    double gain = 0, gain_bot = 0, gain_top = 0;
    for (int c = 0; c < 20; c++) {
        const double ppm = -29 + 3 * c, T = PIC_US * (1 + ppm * 1e-6);
        int h1, v1; gl_timing_rows(T, 182 / 12.0, &h1, &v1);
        const double long_by = (h1 * (double)v1 / BEAM_PIXELS / T - 1) * 1e6;
        CHECK(v1 >= GL_V_MIN && v1 <= GL_V_TOP && long_by > 0 && long_by < 9, "%+.0f ppm: %dx%d, %.1f ppm long", ppm, h1, v1, long_by);
        rows_timing = 0; const res_t x0 = run(1, 0, ppm, 0, 0, hold, 60, 200u + c);
        rows_timing = 1; const res_t x1 = run(1, 0, ppm, 0, 0, hold, 60, 200u + c);
        CHECK(x1.mean < x0.mean + 0.4 && x1.late < 2.0 && x1.rep < 0.5 && x1.sets == 1, "%+.0f ppm, timing by rows: %.2f ms (%.2f), late %.2f %%", ppm, x1.mean, x0.mean, x1.late);
        gain += (x0.mean - x1.mean) / 20; gain_bot += (x0.bot - x1.bot) / 20; gain_top += (x0.top - x1.top) / 20;
    }
    rows_timing = 0; eq_us = 0;
    printf("timing by rows: %.2f ms sooner, top %.2f, bottom %.2f\n", gain, gain_top, gain_bot);
    CHECK(gain > 0.15 && gain_bot > 0.3, "the timing by rows gains");
    /* Threads woken sooner: the same work, less waiting. `want` is what the log says */
    stages = 1;
    double was = 0, is = 0, was_w = 0, is_w = 0;
    for (int c = 0; c < 12; c++) {
        batch = 16; row_wake = 4; const res_t x0 = run(1, 0, -29 + 5 * c, 0, 0, hold, 60, 300u + c);
        batch = 4;  row_wake = 1; const res_t x1 = run(1, 0, -29 + 5 * c, 0, 0, hold, 60, 300u + c);
        CHECK(x1.late < 2.0 && x1.rep < 0.5 && x1.sets == 1, "sooner woken: late %.2f %%, %d sets", x1.late, x1.sets);
        was += x0.mean / 12; is += x1.mean / 12; was_w += x0.req / 12; is_w += x1.req / 12;
    }
    printf("threads woken sooner: mean %.2f -> %.2f ms, want %.2f -> %.2f ms\n", was, is, was_w, is_w);
    CHECK(is < was - 0.1, "waking sooner gains");
    stages = 0; batch = 16; row_wake = 4;
    direct = 1;
    res_t x = run(0, 0, 5, 0, 0, hold, 300, 1); show("100 Hz, direct", x);
    CHECK(x.mean < b.mean - 3.5, "direct gains at 100 Hz");
    res_t y = run(1, 0, 5, 0, 0, hold, 300, 1); show("genlock, direct", y);
    CHECK(y.mean < d.mean - 0.8 && y.late < 2.0 && y.sets == 1, "direct gains with genlock");
    for (int s = 0; s < 4; s++) { res_t e = run(1, 0, s & 1 ? -30 : 30, s & 2 ? 15 : 8, 0, hold, 300, 10u + s); show("genlock, direct, camera warms up", e); CHECK(e.sets <= 3 && !e.hz100 && !e.off, "direct, warm"); }
    direct = 0;
    static const struct { const mode_t_ *m; const char *a, *b; } OTHER[2] = { { &P1080_30, "1080p30, 100 Hz", "1080p30, genlock" }, { &P540_60, "540p60, 100 Hz", "540p60, genlock" } };
    for (int i = 0; i < 2; i++) {
        M = OTHER[i].m;
        res_t o = run(0, BEAM_MARGIN, 5, 0, 0, hold, 300, 1); show(OTHER[i].a, o);
        res_t e = run(1, 0, 5, 0, 0, hold, 300, 1); show(OTHER[i].b, e);
        CHECK(e.sets == 1 && !e.off && e.rep < 0.5 && e.late < 1.0 && e.mean < o.mean, "%s", OTHER[i].b);
        stored = 13;                                            /* its rate from an earlier run */
        e = run(1, 0, 5, 0, 0, hold, 300, 1); show("the same, stored rate 8 ppm off", e);
        CHECK(e.set_s < 4 && e.sets <= 2 && !e.off && !e.hz100 && e.late < 2.0 && e.mean < o.mean, "%s, stored rate", OTHER[i].b);
        stored = 1e9;
    }
    M = &P720;
    /* The DSP engine and the ways to less latency of dev.conf (radio_part, direct, ahead, panel90) */
    row_wake = 1; stored = 5;
    static const struct { const char *s; int part, soon, direct; double ahead; } LEAD[] = {
        { "as it is", 32, 0, 0, 0 }, { "radio_part 16", 16, 1, 0, 0 }, { "radio_part 8", 8, 1, 0, 0 }, { "radio_part 4", 4, 1, 0, 0 },
        { "direct", 32, 0, 1, 0 }, { "radio_part 8, direct", 8, 1, 1, 0 }, { "the same, ahead 400", 8, 1, 1, 400 },
        { "radio_part 4, direct, ahead 400", 4, 1, 1, 400 }, { "the same, radio_soon", 4, 2, 1, 400 }, { "radio_part 8, ahead 400", 8, 1, 0, 400 } };
    for (int m = 0; m < 2; m++) {
        double first = 0;
        for (unsigned i = 0; i < sizeof LEAD / sizeof *LEAD; i++) {
            M = m ? &P540_90 : &P720; part = LEAD[i].part; soon = LEAD[i].soon; direct = LEAD[i].direct; ahead = LEAD[i].ahead;
            res_t z = { 0 };
            for (unsigned k = 0; k < 24; k++) {                 /* where the chunks and the panel's sync fall is chance */
                const res_t e = run(1, 0, 5, 0, 0, hold, 60, 500 + k);
                z.mean += e.mean / 24; z.top += e.top / 24; z.mid += e.mid / 24; z.bot += e.bot / 24; z.late += e.late / 24; z.rep += e.rep / 24;
                CHECK(e.sets >= 1 && e.sets <= 2 && !e.off && !e.hz100, "%s: %d sets", LEAD[i].s, e.sets);
            }
            if (!i) first = z.mean;
            printf("DSP %s, %-32s mean %5.2f (%+.2f) top %5.2f mid %5.2f bottom %5.2f late %.2f%% repeated %.2f%%\n", m ? "540p90" : "720p60", LEAD[i].s,
                   z.mean, z.mean - first, z.top, z.mid, z.bot, z.late, z.rep);
            CHECK(!i || z.mean < first - 0.2, "%s gains", LEAD[i].s);
            CHECK(z.rep < 0.5, "%s: %.2f %% repeated", LEAD[i].s, z.rep);
        }
        if (m) {
            part = 32; soon = direct = 0; ahead = 0;
            const res_t o = run(0, BEAM_MARGIN, 5, 0, 0, hold, 120, 1); show("DSP 540p90, 100 Hz as it is", o);
            CHECK(first < o.mean, "the panel at 90 Hz gains");
        }
    }
    /* Five minutes with a camera that warms up, its rate as it was at the end of the last run: the panel set again on the
     * ground (trim), armed after two minutes. And with a rate that was another camera's */
    M = &P720; part = 8; soon = direct = 1; ahead = 400; ground = 0; arms = 120;
    static const double WARM[] = { 0, 8, -8, 15, -15 };
    double was_t = 0, is_t = 0;
    for (int i = 0; i < 5; i++) for (int s = 0; s < 6; s++) {
        stored = 5 + WARM[i] + (s % 3 - 1) * 2;
        trim = 0; const res_t x0 = run(1, 0, 5, WARM[i], 0, hold, 300, 700u + s);
        trim = 1; const res_t x1 = run(1, 0, 5, WARM[i], 0, hold, 300, 700u + s);
        was_t += x0.mean / 30; is_t += x1.mean / 30;
        CHECK(x1.late < 2.0 && x1.rep < 0.5 && x1.sets <= 5 && !x1.off && !x1.hz100 && x1.last_set < 121, "trim, %+.0f ppm warm, %u: late %.2f %%, %d sets, the last at %.1f s", WARM[i], 700u + s, x1.late, x1.sets, x1.last_set);
        if (!s) printf("trim, camera %+3.0f ppm warm: mean %.2f -> %.2f ms, late %.2f -> %.2f %%, sets %d -> %d\n", WARM[i], x0.mean, x1.mean, x0.late, x1.late, x0.sets, x1.sets);
    }
    printf("set again on the ground: mean %.2f -> %.2f ms\n", was_t, is_t);
    CHECK(is_t < was_t - 0.3, "trim gains");
    ground = -1; stored = 5; trim = 0;                          /* an OSD that never says so: nothing is done */
    { const res_t x0 = run(1, 0, 5, 8, 0, hold, 300, 4); trim = 1; const res_t x1 = run(1, 0, 5, 8, 0, hold, 300, 4);
      CHECK(x0.sets == 1 && x1.sets == 1, "trim without the OSD: %d, %d sets", x0.sets, x1.sets); }
    ground = 1; arms = 60; trim = 0;
    part = soon = direct = 0; ahead = 0; row_wake = 4; stored = 1e9;
    int worst = 0; double mx = 0; for (unsigned s = 0; s < 40; s++) { res_t e = run(1, 0, rnd() * 80 - 40, rnd() * 10, 0, hold, 120, 100u + s); if (e.sets > worst) worst = e.sets; if (e.mean > mx) mx = e.mean; CHECK(!e.off, "seed %u", s); }
    printf("40 cameras: at most %d sets, worst mean %.2f ms\n", worst, mx);
    int h, v; gl_timing(PIC_US, 14.82, &h, &v); printf("nominal timing %dx%d: %.2f ppm long\n", h, v, (h * (double)v / BEAM_PIXELS / PIC_US - 1) * 1e6);
    printf(fails ? "FAIL %d\n" : "ok\n", fails);
    return fails != 0;
}
