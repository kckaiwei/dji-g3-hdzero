/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The panel at the camera's rate. At its own 100 Hz the panel reads a picture in 9.6 ms that took 16 ms to arrive, and its
 * refreshes fall anywhere within the 16.7 ms of a picture: a row waits 3 to 17 ms, and pictures stay for 10 or 20 ms in turn. At
 * the camera's 60 Hz the panel goes down its rows about as fast as they come in, so every row waits the same 3 ms.
 *
 * As the Analog mod's pace.h (where all this was measured on the goggles), but for whole buffers: a picture is handed over
 * when its first row is written, not written into the one on the panel. The panel's timing cannot be changed without
 * stopping it, which can be seen. So the camera is watched for some seconds, then the panel is set once, to its rate
 * within a few millionths and the sync just after a picture's first rows. All times in us of the goggles' clock; the
 * panel's clock is the same (pace.h: to a millionth). Plain arithmetic, tested on a computer: test/genlock_test.c. */
#ifndef OFDM_GENLOCK_H
#define OFDM_GENLOCK_H
#include <math.h>
#include <string.h>
#include "beam.h"

#define GL_BLANK    16          /* rows from the sync to the first one shown */
#define GL_V_MIN    1112
#define GL_V_MAX    1320
#define GL_SECONDS  32          /* the line through the pictures' beginnings goes over so many */
#define GL_FIRST    20          /* so many before the panel is set: the rate is good to about 1 ppm then */
#define GL_MIN      30          /* pictures a second, else that second does not count */
#define GL_MOST     128         /* pictures a second that are noted: 90 at 540p90 (80 cut off its last tenth) */
#define GL_AHEAD    800.0       /* added to what nine in ten pictures need */
#define GL_HAND     1800.0      /* from the first row written to the sync: BEAM_LATCH and a little */
#define GL_SLOWER   2e-6        /* rather a little slow: the sync then comes later, not too early */
#define GL_STRAY    1000.0      /* a beginning this much before the line is not one of this camera's; after it: twice that */
#define GL_JUMP     300.0       /* nor are GL_BAD seconds this far off it */
#define GL_STRAYS   90          /* so many in a row: another camera, or this one switched off and on */
#define GL_EARLY    (-600.0)    /* the sync against the wanted one: set it again beyond these */
#define GL_FAR      5000.0
#define GL_BAD      3           /* seconds in a row */
#define GL_SETS     3           /* then the panel gets its 100 Hz back: one that blinks is worse */
#define GL_LONG     300         /* good seconds: what comes after is a new matter */
/* Setting the panel makes it black for a moment, so a camera that comes back is told from one that was only out of
 * reach: the latter's pictures begin on the same line as before, however long it was away. One that was switched off
 * (a new battery) begins anywhere; its rate is about the old one, so its line is known after a few seconds. */
#define GL_AGAIN    2           /* seconds for the line, with a rate from before */
#define GL_PAUSE    1e6         /* us without a picture: it may have been switched off */
#define GL_BACK     20          /* so many strays in a row are enough after that */
#define GL_LOST     8e6         /* us: nobody's camera comes back in flight after so long and on another line */
#define GL_SOON     6e6         /* us since it came back: still on the ground, if its OSD does not say */
#define GL_LATEST   26e6        /* the same for the first time that the panel is set */
#define GL_GUESS    3e-6        /* a rate from before: rather this much too slow. A sync that comes ever later costs a little, one too early whole pictures */
#define GL_OTHER    12e-6       /* a rate this far from the one the panel was set to: another camera */
/* A tune begins with a queue that the receiver still works off (E3T: up to 12 ms of it, for 0.3 s), so the first pictures are
 * late and need a later sync than any after them. Such a second must not decide where the sync goes. */
#define GL_JAM      1800.0      /* nine in ten begin within this of the earliest, else it is one of those */
#define GL_STARTS   3           /* only the first seconds are judged so: later ones are what reception is like */
#define GL_LOOK     8           /* after so many seconds the sync of a panel that was set sooner is looked at again */
#define GL_WORSE    1500.0      /* and moved, once and on the ground only, if it is this far from what it should be */
#define GL_NEAR     2000.0      /* instead of GL_FAR while it costs nothing to set the panel again */

typedef struct {
    double T0;                              /* a picture's nominal length; 0: no camera */
    double t0, last; double k;              /* the first beginning; the last one and its number */
    double late[GL_MOST], need[GL_MOST]; int n, nn; double from;   /* this second's */
    double lk[GL_SECONDS], ly[GL_SECONDS], lr[GL_SECONDS]; int m;  /* per second: number, lateness, need after the line */
    unsigned char lj[GL_SECONDS]; int jams; /* its needs do not count (GL_JAM); seconds left out altogether */
    double a, b, req;                       /* the line: t0 + k T0 + a + b k; a sync is wanted `req` after it */
    double would;                           /* what `req` would be now: with `set` that one stays as the panel was set */
    int strays, jumps, set, due, bad, sets, good, off;             /* off: 2 if the panel could not be set */
    int every;                              /* refreshes a picture stays: 2 at 30 pictures a second (T0 is then half of one) */
    double rate, was;                       /* b of the camera before, and the one the panel was set to */
    double away, lost, came;                /* us: this pause; the one before this camera; when it came */
    int again;                              /* pictures on the line after a pause */
    int seeded;                             /* the rate is from an earlier run */
    int known, fresh, wrong, quick;         /* rate is; the camera was switched on since the panel was set; the panel has
                                             * another one's rate; it was set with `rate`, not yet checked */
    int looked, better, moved;              /* GL_LOOK was; `would` is to be taken; it was, with one set more */
    double ran;                             /* us a row with the timing that the panel was given, 0: none. h, v: the next one's */
    double slack;                           /* of the last second, with `set` */
    int h, v;
} genlock_t;

/* Whether the panel is given a camera's rate (us a refresh, panel_every() applied). 60 Hz is what it is known to do;
 * 90 Hz (540p90) only with `at90` (dev.conf panel_90): its timing lies between the 100 and the 60 Hz ones the panel
 * runs, but it was never seen on the goggles. Else the panel keeps its 100 Hz. */
#define GL_60_FROM  16000.0
#define GL_60_TO    17400.0
#define GL_90_FROM  10900.0
#define GL_90_TO    11400.0
static inline int gl_can(double T0, int at90) {
    return (T0 >= GL_60_FROM && T0 <= GL_60_TO) || (at90 && T0 >= GL_90_FROM && T0 <= GL_90_TO);
}

static inline void gl_camera(genlock_t *g, double T0) {     /* from the beginning, but not how often it was set */
    const genlock_t o = *g;
    memset(g, 0, sizeof *g);
    g->T0 = T0; g->sets = o.sets; g->off = o.off; g->h = o.h; g->v = o.v; g->every = o.every;
    g->rate = o.rate; g->was = o.was; g->lost = o.lost; g->came = o.came;
    g->seeded = o.seeded; g->known = o.known; g->fresh = o.fresh; g->wrong = o.wrong; g->quick = o.quick;
    g->looked = o.looked; g->moved = o.moved; g->ran = o.ran;
    if (g->known) g->b = g->rate;
}

static inline double gl_at(const genlock_t *g, double k) { return g->t0 + k * g->T0 + g->a + g->b * k; }
static inline double gl_period(const genlock_t *g) { return g->T0 + g->b; }
static inline double gl_ppm(const genlock_t *g) { return g->T0 > 0.0 ? g->b / g->T0 * 1e6 : 0.0; }

static inline void gl_sort(double *x, int n) {
    for (int i = 1; i < n; i++) {
        const double t = x[i]; int k = i;
        for (; k > 0 && x[k - 1] > t; k--) x[k] = x[k - 1];
        x[k] = t;
    }
}

/* The panel's timing for that rate: a refresh at most a few ppm longer than a picture, rows about as fast as they come
 * in (`in` us a row). One ppm too many adds up to as much as 150 us of mean wait in five minutes. */
static inline void gl_timing(double T, double in, int *h, int *v) {
    const double want = T * BEAM_PIXELS * (1.0 + GL_SLOWER);
    double best = 1e18;
    *h = 0; *v = 0;
    for (int i = GL_V_MIN; i <= GL_V_MAX; i++) {
        const double k = ceil(want / i);
        const double cost = (k * i / want - 1.0) * 150e6 + fabs(k / BEAM_PIXELS - in) * 1080.0 / 2.0;
        if (cost < best) { best = cost; *h = (int)k; *v = i; }
    }
}

/* Another choice of the same, for pictures of 60 Hz (view.c's setting panel_rows). The rows need not be read as slowly as they
 * come: the sync has to wait GL_HAND for the first row's hand-over anyway, and that is a lead which a panel that reads
 * faster uses up towards the last row, so all below the first is seen sooner. How fast is best follows from both ends;
 * more lines than GL_V_TOP this panel was never given. */
#define GL_V_TOP    1241        /* taken by the panel in flight logs: 1113 to 1241 lines */
#define GL_UNEVEN   500.0       /* us that the last row may be late against the first */
static inline void gl_timing_rows(double T, double in, int *h, int *v) {
    const double want = T * BEAM_PIXELS * (1.0 + GL_SLOWER);
    double best = 1e18;
    *h = 0; *v = 0;
    for (int i = GL_V_MIN; i <= GL_V_TOP; i++) {
        const double k = ceil(want / i), row = k / BEAM_PIXELS;
        const double last = 1080.0 * in + GL_UNEVEN - (1080.0 + GL_BLANK) * row;
        const double cost = (k * i / want - 1.0) * 150e6 + (last > GL_HAND ? last : GL_HAND) + (GL_BLANK + 540.0) * row;
        if (cost < best) { best = cost; *h = (int)k; *v = i; }
    }
}

static inline void gl_second(genlock_t *g) {
    const int n = g->n, nn = g->nn;
    g->n = g->nn = 0;
    const int min = g->every > 1 ? GL_MIN / g->every : GL_MIN;
    if (n < min || nn < min) return;
    gl_sort(g->late, n); gl_sort(g->need, nn);
    int jam = g->m < GL_STARTS && g->late[n * 9 / 10] - g->late[2] > GL_JAM;
    if (jam && g->late[n / 2] - g->late[2] > GL_JAM / 2 && g->jams < GL_STARTS) { g->jams++; return; }     /* all of it: no line either */
    const double off = g->late[2] - g->a - g->b * g->k;
    g->jumps = g->m > 4 && fabs(off) > GL_JUMP ? g->jumps + 1 : 0;
    if (g->jumps) {
        if (g->jumps >= GL_BAD) { if (g->quick) g->known = 0; gl_camera(g, g->T0); }
        return;
    }
    if (g->m == GL_SECONDS) {
        memmove(g->lk, g->lk + 1, (GL_SECONDS - 1) * sizeof *g->lk);
        memmove(g->ly, g->ly + 1, (GL_SECONDS - 1) * sizeof *g->ly);
        memmove(g->lr, g->lr + 1, (GL_SECONDS - 1) * sizeof *g->lr);
        memmove(g->lj, g->lj + 1, (GL_SECONDS - 1) * sizeof *g->lj);
        g->m--;
    }
    /* messages come late, never early: the earliest count (the third, for a false one). Needs: what is enough for nine in ten */
    g->lk[g->m] = g->k; g->ly[g->m] = g->late[2]; g->lr[g->m] = g->need[nn * 9 / 10]; g->lj[g->m] = (unsigned char)jam; g->m++;
    double x = 0, y = 0, xx = 0, xy = 0;
    for (int i = 0; i < g->m; i++) { x += g->lk[i]; y += g->ly[i]; }
    x /= g->m; y /= g->m;
    for (int i = 0; i < g->m; i++) { const double d = g->lk[i] - x; xx += d * d; xy += d * (g->ly[i] - y); }
    int clear = 0;
    for (int i = 0; i < g->m; i++) clear += !g->lj[i];
    const int enough = g->m >= GL_FIRST || (g->known && g->m >= GL_AGAIN && clear);
    g->b = g->known && g->m < GL_FIRST ? g->rate : g->m > 2 && xx > 0.0 ? xy / xx : 0.0;
    if (g->m >= GL_FIRST) { g->rate = g->b; g->known = 1; }
    g->a = y - g->b * x;
    /* needs were noted as lateness too: against t0 + k T0 */
    double r[GL_SECONDS];
    int nr = 0;
    for (int i = 0; i < g->m; i++) if (!g->lj[i] || !clear) r[nr++] = g->lr[i] - g->a - g->b * g->lk[i];
    gl_sort(r, nr);
    g->would = r[((nr - 1) * 3) / 4] + GL_AHEAD;                /* of two or three seconds never the worst */
    if (!g->set) g->req = g->would;
    if (g->quick && g->m >= GL_FIRST) {
        g->quick = 0;
        /* (`set` stays: until it is set again the panel does run with our timing) */
        if (fabs(g->b - g->was) > GL_OTHER * g->T0) { g->wrong = g->fresh = 1; if (!g->off) g->due = 1; }
    }
    if (!g->set && !g->off && enough) g->due = 1;
}

/* A picture begins */
static inline void gl_begin(genlock_t *g, double T0, double t) {
    if (T0 != g->T0) {
        g->wrong = g->T0 > 0.0; g->known = g->quick = g->sets = g->looked = g->moved = 0; g->fresh = 1; g->lost = GL_LOST; g->came = t;
        gl_camera(g, T0);
    }
    if (g->t0 == 0.0) { g->t0 = g->last = g->from = t; g->k = 0; }
    if (t - g->last > GL_PAUSE && g->away == 0.0) { g->away = t - g->last; g->n = g->nn = 0; g->from = t; }
    const double k = g->k + floor((t - g->last) / (T0 + g->b) + 0.5), late = t - g->t0 - k * T0;
    const double off = late - g->a - g->b * k;
    if (g->m >= 2 && (off < -GL_STRAY || off > 2 * GL_STRAY)) {
        if (++g->strays > (g->away > 0.0 ? GL_BACK : GL_STRAYS)) {
            if (g->away > 0.0) { g->fresh = 1; g->lost = g->away; g->came = t; g->sets = g->looked = g->moved = 0; }
            gl_camera(g, T0);
        }
        return;
    }
    g->strays = 0;
    if (g->away > 0.0 && ++g->again > GL_BACK) { g->away = 0.0; g->again = 0; }        /* it is the same one */
    g->k = k; g->last = t;
    if (g->n < GL_MOST) g->late[g->n++] = late;
    if (t - g->from >= 1e6) {
        gl_second(g);
        if (g->t0 == 0.0) { g->t0 = g->last = t; g->k = 0; }       /* another camera */
        g->from = t;
    }
}

/* The earliest sync that the picture which began last could have been shown at: gl_row over its rows */
static inline double gl_row(int row, int lines, double row_us, double t) {
    const double w = t - (GL_BLANK + row * lines) * row_us;
    return row == 0 && t + GL_HAND > w ? t + GL_HAND : w;
}
/* The same when the rows go into the picture that is on the panel: nothing is handed over, so nothing waits for that */
static inline double gl_row_direct(int row, int lines, double row_us, double t) { return t - (GL_BLANK + row * lines) * row_us; }
static inline void gl_need(genlock_t *g, double sync) {
    if (g->t0 > 0.0 && g->nn < GL_MOST && !g->strays) g->need[g->nn++] = sync - g->t0 - g->k * g->T0;
}

/* With `every` > 1 the rows come slower than the panel reads them: a picture that began at `t` must not be handed over for
 * a refresh earlier than this, half a refresh before its own; nor just before that one, which may still take it */
static inline double gl_not_before(const genlock_t *g, double t) { return t + g->req - 0.5 * gl_period(g); }

/* A wanted sync, any one */
static inline double gl_sync(const genlock_t *g) { return gl_at(g, g->k) + g->req; }

/* The panel's sync against the wanted one */
static inline double gl_slack(const genlock_t *g, const beam_t *b) {
    const double T = beam_nominal(b);
    double x = fmod(b->at - gl_sync(g), T);
    if (x < -0.3 * T) x += T;
    if (x > 0.7 * T) x -= T;
    return x;
}

/* The same against where it would be put now */
static inline double gl_worse(const genlock_t *g, const beam_t *b) { return gl_slack(g, b) + g->req - g->would; }

/* The rate that this mode's camera had the last time */
static inline void gl_rate(genlock_t *g, double ppm) { g->rate = g->b = ppm * 1e-6 * g->T0; g->known = g->seeded = 1; }
static inline double gl_slower(const genlock_t *g) { return g->m < GL_FIRST && g->known ? 1.0 + GL_GUESS : 1.0; }

/* The panel did not take it: it has its 100 Hz */
static inline void gl_refused(genlock_t *g) { g->set = g->due = g->bad = g->good = g->quick = g->better = 0; g->ran = 0.0; }

/* The panel is about to be set: where its sync goes is taken from what is known by now */
static inline void gl_take(genlock_t *g) { g->req = g->would; }

/* What a row lasts on the panel as it runs now, 0: its 100 Hz. Not by `set`: that says whether the timing is the one
 * wanted, and the panel keeps ours also while it is not (another camera, a wrong rate, in flight) */
static inline double gl_runs(const genlock_t *g, const beam_t *b) {
    return b->own <= 0.0 ? 0.0 : g->ran > 0.0 ? g->ran : g->h / BEAM_PIXELS;
}
/* And with the timing that it has or, while one is due, will get */
static inline double gl_next(const genlock_t *g) { return g->set && !g->due && g->ran > 0.0 ? g->ran : g->h / BEAM_PIXELS; }

/* The panel was set to the line as it is; ok 0: it could not be */
static inline void gl_done(genlock_t *g, int ok) {
    g->set = ok; g->sets++; g->moved += g->better;
    g->due = g->bad = g->good = g->fresh = g->wrong = g->better = 0;
    g->ran = ok ? g->h / BEAM_PIXELS : 0.0;
    g->quick = g->m < GL_FIRST; g->was = g->b;
    if (!ok) g->off = 2;
}

/* What to do with the panel. A panel that goes black in flight is worse than one that is late or tears: it is set only
 * on the ground, for a camera that was switched on since or has drifted too far. ours: it has our timing; ground: 1 the
 * craft's OSD says that it is disarmed, 0 it does not, but did before, -1 it never said so: then the first moments are
 * taken for the ground, and a drift is left alone. */
enum { GL_LEAVE, GL_HELD, GL_SET, GL_OWN };                     /* GL_HELD: go on with the timing it has; GL_OWN: 100 Hz */
static inline int gl_panel(genlock_t *g, const beam_t *b, int ours, int ground, double now) {
    if (g->off == 2) return ours ? GL_OWN : GL_LEAVE;
    if (!g->due && !g->off) return GL_LEAVE;
    const int may = ground >= 0 ? ground : now - g->came < (ours || g->seeded ? GL_SOON : GL_LATEST) && g->lost >= GL_LOST;
    if (!ours) return g->due && may ? GL_SET : GL_LEAVE;
    if (b->steady < BEAM_STEADY || g->m < 1) return GL_LEAVE;  /* where they stand is not known yet */
    const double x = gl_slack(g, b);
    if (g->better && !g->wrong && fabs(gl_worse(g, b)) > GL_WORSE) {
        if (ground == 1 && !g->off) return GL_SET;
        if (ground == 0) return GL_LEAVE;                       /* once it has landed */
    }
    if ((g->fresh || (ground == 1 && !g->off)) && (g->wrong || x < GL_EARLY || x > (may && g->fresh ? GL_NEAR : GL_FAR))) {
        if (may) return g->off ? GL_OWN : GL_SET;
        if (ground == 0) return GL_LEAVE;                       /* once it has landed */
    }
    g->slack = x;
    g->due = g->off = g->bad = g->fresh = g->wrong = g->better = 0;
    g->set = 1;
    return GL_HELD;
}

/* Once a second, with the panel's rhythm. 1: out of bounds for too long, it is due again or given up */
static inline int gl_watch(genlock_t *g, const beam_t *b) {
    if (!g->set || b->steady < BEAM_STEADY || g->m < 1) return 0;
    const double x = gl_slack(g, b);
    g->slack = x;
    if (g->wrong) return 0;                                     /* known, and due: it drifts until it can be set */
    if (!g->looked && g->m >= GL_LOOK) {
        g->looked = 1;
        if (fabs(gl_worse(g, b)) > GL_WORSE) g->better = g->due = 1;
    }
    if (x >= GL_EARLY && x <= GL_FAR) { g->bad = 0; if (++g->good > GL_LONG) { g->sets = 1; g->moved = 0; } return 0; }
    g->good = 0;
    if (++g->bad < GL_BAD) return 0;
    g->bad = g->set = 0;
    if (g->sets >= GL_SETS + g->moved) { g->off = 1; g->due = 0; } else g->due = (g->m >= GL_FIRST || g->known);
    return 1;
}
#endif /* OFDM_GENLOCK_H */
