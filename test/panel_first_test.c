/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The panel before the pictures and the recorder: cc -O2 -Iview test/panel_first_test.c -lm -o t && ./t
 * 1. beam.h: which refresh the panel really has. The log of the flight of 2026-12-20 is what case "kept 100 Hz" gives:
 *    beam=0, 1.2/6.2/11.1 ms from a push to the display letting go of the picture before it.
 * 2. panel_first.h: viewer and UI against each other, with a recording asked for at any moment. */
#include <stdio.h>
#include <stdlib.h>
#include "genlock.h"
#include "panel_first.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static double u(void) { return drand48(); }
static double cam_us = 16666.79;        /* the camera's pictures: 60 a second, or 90 (540p90) */

typedef struct { int swaps; double at, lo, sum, hi; int n, steady; double own; } seen_t;
/* own: what we gave the panel (0: its 100 Hz); is: what it does, from second `change` on `then`; lossy: part of the pictures
 * missing; status: from second 10 to 20 only the status page, every 250 ms; tick: beam_vote instead */
static seen_t run(double own, double given, double is, double change, double then, double lossy, int status, int tick) {
    beam_t b = { .own = own }; beam_other_t o = { .b = { .own = own > 0 ? 0 : given } };
    seen_t r = { .lo = 1e9, .at = -1 };
    double vs = 1e6 + u() * 1e4, per = is, cam = 1e6, last = 0;
    while (cam < 31e6) {
        const double t = (cam - 1e6) * 1e-6;
        const int page = status && t > 10 && t < 20;
        cam += page ? 250000 : cam_us;
        if (tick) cam += cam_us > 12000 ? 35000 : 3 * cam_us;
        const double push = cam + (u() + u() - 1) * 1300;
        if (u() < lossy) continue;
        while (vs < push + 1200) { if (vs > 1e6 + change * 1e6) per = then; vs += per; }
        if (vs == last) continue;
        last = vs;
        const double pop = vs + 30 + u() * 80 + (u() < 0.003 ? u() * 4000 : 0);
        int s;
        if (tick) { beam_seen(&b, (uint64_t)pop); vs += per; s = beam_vote(&b, &o, (uint64_t)(vs + 30 + u() * 80), vs - last); }
        else s = beam_both(&b, &o, (uint64_t)pop);
        if (s) { r.swaps++; r.at = t; }
        const double f = pop - push; r.n++; r.sum += f; if (f < r.lo) r.lo = f; if (f > r.hi) r.hi = f;
    }
    r.steady = b.steady; r.own = b.own;
    return r;
}

static void beams(void) {
    const double T = 16666.83, N = 9991.92;
    for (int i = 0; i < 300; i++) {
        seen_t r = run(T, 0, T, 99, 0, i % 3 * 0.03, i & 1, 0);
        CHECK(!r.swaps && r.own > 0, "60 Hz as set: %d changes", r.swaps);
        r = run(0, T, N, 99, 0, i % 3 * 0.03, i & 1, 0);
        CHECK(!r.swaps && r.own == 0, "100 Hz after ours: %d changes", r.swaps);
        r = run(T, 0, N, 99, 0, i % 3 * 0.03, 0, 0);
        CHECK(r.swaps == 1 && r.own == 0 && r.at < 4 && r.steady > 500, "kept 100 Hz: %d changes, %.1f s, steady %d", r.swaps, r.at, r.steady);
        r = run(T, 0, T, 12, N, 0.01, 0, 0);
        CHECK(r.swaps == 1 && r.own == 0 && r.at > 12 && r.at < 16, "back to 100 Hz by itself: %d changes, %.1f s", r.swaps, r.at);
        r = run(0, T, T, 99, 0, 0.01, 0, 0);
        CHECK(r.swaps == 1 && r.own > 0 && r.at < 4, "kept 60 Hz: %d changes, %.1f s", r.swaps, r.at);
        r = run(T, 0, N, 99, 0, 0, 0, 1); CHECK(r.swaps == 1 && r.own == 0, "ticks, kept 100 Hz: %d", r.swaps);
        r = run(T, 0, T, 99, 0, 0, 0, 1); CHECK(!r.swaps, "ticks, 60 Hz: %d", r.swaps);
    }
    seen_t r = run(T, 0, N, 99, 0, 0, 0, 0);
    printf("kept 100 Hz: known after %.1f s, flip %.1f/%.1f/%.1f ms (in flight 1.2/6.2/11.1), steady %d\n", r.at, r.lo / 1e3, r.sum / r.n / 1e3, r.hi / 1e3, r.steady);
    for (int i = 0; i < 2000; i++) {
        double a[7], b[7], x = u() * 1e4;
        for (int k = 0; k < 7; k++) { a[k] = x + k * N + u() * 1500; b[k] = x + k * T + u() * 1500; }
        CHECK(!beam_took(a, 7, T, N), "did not take it"); CHECK(beam_took(b, 7, T, N), "took it"); CHECK(beam_took(b, 7, T, T), "cannot be told");
    }
}

/* The same with 540p90 and the panel at 90 Hz (dev.conf panel_90): only 1.1 ms a refresh from its 100 Hz */
static void beams90(void) {
    const double T = 11111.16, N = 9991.92;
    cam_us = 11111.12;
    int slow = 0;
    for (int i = 0; i < 300; i++) {
        seen_t r = run(T, 0, T, 99, 0, i % 3 * 0.03, i & 1, 0);
        CHECK(!r.swaps && r.own > 0, "90 Hz as set: %d changes", r.swaps);
        r = run(0, T, N, 99, 0, i % 3 * 0.03, i & 1, 0);
        CHECK(!r.swaps && r.own == 0, "100 Hz after 90: %d changes", r.swaps);
        r = run(T, 0, N, 99, 0, i % 3 * 0.03, 0, 0);
        CHECK(r.swaps == 1 && r.own == 0 && r.at < 6, "kept 100 Hz, not 90: %d changes, %.1f s", r.swaps, r.at);
        slow += r.at >= 4;
        r = run(T, 0, T, 12, N, 0.01, 0, 0);
        CHECK(r.swaps == 1 && r.own == 0 && r.at > 12 && r.at < 18, "90, back to 100 Hz by itself: %d changes, %.1f s", r.swaps, r.at);
        r = run(0, T, T, 99, 0, 0.01, 0, 0);
        CHECK(r.swaps == 1 && r.own > 0 && r.at < 6, "kept 90 Hz: %d changes, %.1f s", r.swaps, r.at);
        r = run(T, 0, N, 99, 0, 0, 0, 1); CHECK(r.swaps == 1 && r.own == 0, "ticks, kept 100 Hz, not 90: %d", r.swaps);
        r = run(T, 0, T, 99, 0, 0, 0, 1); CHECK(!r.swaps, "ticks, 90 Hz: %d", r.swaps);
    }
    seen_t r = run(T, 0, N, 99, 0, 0, 0, 0);
    printf("90 Hz given, kept 100 Hz: known after %.1f s (after 4 s or more: %d of 300)\n", r.at, slow);
    /* syncs in a row, as panel_set() takes them: a few hundred us off each */
    for (int i = 0; i < 2000; i++) {
        double a[7], b[7], x = u() * 1e4;
        for (int k = 0; k < 7; k++) { a[k] = x + k * N + u() * 400; b[k] = x + k * T + u() * 400; }
        CHECK(!beam_took(a, 7, T, N), "90: did not take it"); CHECK(beam_took(b, 7, T, N), "90: took it");
    }
    cam_us = 16666.79;
}

/* ---- viewer and UI ---- */
typedef struct { double want, off, arms, pic, known; int osd, on, fail; } plan_t;       /* s; want: recording asked for */
typedef struct { double started, set, hid, gap; int stops, in_flight, vain, files, rec_end, refused; } out_t;
static out_t play(plan_t p, unsigned seed) {
    srand48(seed);
    out_t r = { .started = -1, .set = -1 };
    panel_first_t pf = { 0 }; rec_gate_t g = { 0 };
    int file_panel = PANEL_FREE, file_rec = REC_OFF;
    int st = 1; double st_at = 0, stopped = 0; int asked = 0, unasked = 0, ours = 0, set = 0, runs_at_set;
    const double ph = u() * 250; double next_ui = ph;
    for (double ms = 0; ms < 60000; ms += 10) {
        const double t = ms / 1e3;
        if (st == 2 && ms - st_at > 300) st = 3;
        if (st == 4 && ms - st_at > 700) st = 1;
        const int runs = st == 2 || st == 3;
        /* the pilot */
        if (!asked && t >= p.want) {                            /* record.c ask(): at the moment of a press */
            asked = 1; file_rec = REC_RUNS;
            if (file_panel == PANEL_FREE) { st = 2; st_at = ms; ours = 1; r.files++; r.started = t; }
            else { g = (rec_gate_t){ .pending = 1 }; file_rec = REC_WAITS; }
        }
        if (asked && !unasked && t >= p.off) { if (g.pending) { unasked = 1; g.pending = 0; } else if (st == 3) { unasked = 1; st = 4; st_at = ms; } }
        if (ms >= next_ui) {
            next_ui += 250;
            const int now = rec_gate_step(&g, file_panel, runs, st == 1, ours);
            if (now == 0) { if (st == 3) { st = 4; st_at = ms; r.stops++; stopped = t; if (t >= p.arms) r.in_flight++; } else g = (rec_gate_t){ 0 }; }
            if (now == 1) { if (p.fail > 0) p.fail--; else { st = 2; st_at = ms; ours = 1; g.pending = 0; r.files++; if (r.started < 0) r.started = t; if (stopped > 0) { r.gap = t - stopped; stopped = 0; } } }
            file_rec = st != 1 ? REC_RUNS : g.pending ? REC_WAITS : REC_OFF;
        }
        if ((long)ms % 50 == 0 && t >= p.pic) {                 /* view.c panel_fn */
            const int ground = !p.osd ? -1 : t - p.pic < 0.15 ? -1 : t < p.arms;
            const int may = ground < 0 ? t - p.pic < (p.known > 0 ? 6 : 26) : ground;
            const int due = !set && t - p.pic >= (p.known > 0 ? p.known : 20.2) && may;
            const int soon = p.on && p.known > 0 && !set && t - p.pic < 5 && ground != 0;
            if (pf_hide(&pf, soon, ground, (uint64_t)(p.pic * 1e6) + 1, (uint64_t)(t * 1e6) + 1)) r.hid = t - p.pic;
            int say;
            const int go = pf_step(&pf, p.on, due, soon, file_rec, ground, (uint64_t)(t * 1e6) + 1, &say);
            file_panel = say;
            if (go && file_rec != REC_RUNS) {
                runs_at_set = st != 1;
                if (runs_at_set) { r.vain++; pf_refused(&pf, (uint64_t)(t * 1e6)); } else { set = 1; r.set = t; }
                if (t >= p.arms && p.osd) r.in_flight++;
            }
        }
    }
    r.rec_end = st == 3; r.refused = pf.refused;
    return r;
}

static void games(void) {
    double worst = 0, gap = 0, hid = 0; int n = 0, kept = 0;
    for (int known = 0; known < 2; known++) for (int osd = 0; osd < 2; osd++) for (int on = 0; on < 2; on++)
        for (double arms = 0; arms < 40; arms += 3.3) for (double want = 0; want < 40; want += 0.07) {
            plan_t p = { .want = want, .off = 1e9, .arms = arms, .pic = 4, .known = known ? 2.2 : 0, .osd = osd, .on = on };
            const out_t r = play(p, (unsigned)++n);
            const double wait = r.started - want;
            CHECK(r.started >= 0 && wait < 6.6 && r.rec_end, "asked at %.2f (known %d osd %d on %d arms %.1f): begins at %.2f, records at the end %d", want, known, osd, on, arms, r.started, r.rec_end);
            CHECK(!r.in_flight, "in flight, asked at %.2f", want);
            CHECK(!r.vain, "set while the recorder runs, asked at %.2f (known %d osd %d on %d arms %.1f)", want, known, osd, on, arms);
            CHECK(r.stops <= 1 && r.files <= 2 && (on || !r.stops), "interrupted %d times", r.stops);
            if (osd && on && arms > 35 && want < 30) CHECK(r.set >= 0, "asked at %.2f: the panel is never set", want);
            if (wait > worst) worst = wait;
            if (r.gap > gap) gap = r.gap;
            if (r.hid > hid) hid = r.hid;
            CHECK(r.hid <= 3.5 && (!r.hid || (on && known)) && !(osd && r.hid > 0.3 && arms < 4), "pictures kept back %.2f s, armed at %.1f", r.hid, arms);
            kept += r.set < 0;
        }
    printf("%d cases: a recording waits at most %.2f s, is interrupted for at most %.2f s; pictures kept back at most %.2f s; %d keep 100 Hz\n", n, worst, gap, hid, kept);
    /* the recorder does not start at once, and the switch goes back meanwhile */
    for (double want = 0; want < 30; want += 0.11) {
        plan_t p = { .want = want, .off = 1e9, .arms = 50, .pic = 4, .known = 2.2, .osd = 1, .on = 1, .fail = 10 };
        out_t r = play(p, 7); CHECK(r.rec_end, "10 failed starts, asked at %.2f", want);
        p.fail = 0; p.off = want + 0.5; r = play(p, 8); CHECK(!r.rec_end, "taken back, asked at %.2f: still records", want);
    }
}

static void memory(void) {
    const char *f = "/tmp/panel_first_rates.txt";
    rates_t r = { .n = 0 }, q; double p = 0; char s[400];
    for (int i = 0; i < 12; i++) rate_put(&r, 16600 + i, i - 6.5);
    rate_put(&r, 16611, 3.3); rate_put(&r, 16612, 900);
    rates_text(&r, s, sizeof s);
    FILE *o = fopen(f, "w"); fputs(s, o); fputs("garbage\n16666921 nan\n16666921 inf\n16666921 400\n5 5\n16650000 -7.5", o); fclose(o);
    rates_read(&q, f); remove(f);
    CHECK(r.n == RATES && rate_get(&q, 16611, &p) && p == 3.3 && !rate_get(&q, 16612, &p) && !rate_get(&q, 16666.921, &p) && rate_get(&q, 16650, &p) && p == -7.5, "rates");
    rates_read(&q, "/nonexistent"); CHECK(!q.n && !rate_get(&q, 16611, &p), "no file");
    word_write("/tmp/panel_first_word", 2); CHECK(word_read("/tmp/panel_first_word") == 2 && word_read("/nonexistent") == 0, "words"); remove("/tmp/panel_first_word");
}

int main(void) {
    beams(); beams90(); games(); memory();
    printf(fails ? "FAIL %d\n" : "ok\n", fails);
    return fails != 0;
}
