/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DJI's camera view (Real View) beside OpenOFDM.
 *
 * A double tap on the goggles opens DJI's camera view, a second one closes it. With the aircraft's video in a corner
 * (vst type 1, the usual one) DJI's media service shows that video on VIDEO0, the plane the viewer holds. Opened over
 * the viewer, the corner never gets its plane, and closing the view aborts dji_media_server ("Can't get mb_channel, the
 * rmlsync channel attr is not enabled", VirtualBackVST::stop); every restart of it aborts again in DisplaySink::deinit
 * while the plane is ours, about every 5 s (2026-12-22, and the Analog mod's 2026-12-09).
 *
 * So the plane goes back first. The UI's side (see_through.c) holds a tap that would open the view and asks the viewer by
 * a number in CAMVIEW_FILE: n > 0, the view wants the screen (n new for each time); 0, it is closed. The viewer (view.c)
 * gives the screen up: the panel back at its own rate, VIDEO0 released, the HUD gone; it goes on
 * receiving, decoding and recording. It answers in CAMVIEW_ACK: n once it is away, -n if it cannot be (DJI's recorder
 * runs with the panel at the camera's rate, which the panel would keep), 0 while it shows. With n, the UI's side lets the
 * held tap through. When the view is closed, and the UI has had SETTLE_MS for its planes, the number goes to 0 and the
 * viewer takes plane and screen back.
 *
 * While away the viewer keeps the GUI lease (screen_away): the UI's background (the home picture) stays suppressed, so DJI's
 * home screen does not show over the cameras, nor in the moment between the view's end and the viewer's return.
 *
 * The view can also be closed by a request: CAMVIEW_CLOSE, written by the viewer (BACK while away) or by the channel
 * list (OpenOFDM picked in the menu while the view is open). The UI's side closes it as a closing tap would (cv_close)
 * and removes the file. Others learn that it is closed, and settled, from CAMVIEW_FILE going to 0 (cv_settled).
 *
 * The UI's side runs this machine: taps (cv_tap), what VstManager tells (cv_state) and its worker's rounds (cv_step).
 * Header-only so a host test can drive it. */
#ifndef OFDM_CAMERA_VIEW_H
#define OFDM_CAMERA_VIEW_H
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define CAMVIEW_FILE "camera_view"      /* the UI's */
#define CAMVIEW_ACK  "camera_away"      /* the viewer's */
#define CAMVIEW_CLOSE "camera_close"    /* anybody's: close the view, please (its content does not matter) */

static inline int cv_read(const char *path) {
    char b[16];
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    const ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    if (n <= 0) return 0;
    b[n] = 0;
    return atoi(b);
}

/* In place, as word_write(): the other side reads a whole number or the one before */
static inline int cv_write(const char *path, int v) {
    char b[16];
    const int n = snprintf(b, sizeof b, "%d\n", v);
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    const int ok = write(fd, b, (size_t)n) == n;
    close(fd);
    return ok ? 0 : -1;
}

/* ---- the UI's side ---- */
#define CV_ASK_MS    3000               /* for the viewer to give the screen up (it takes some 100 ms) */
#define CV_OPEN_MS   8000               /* for the view to open after the tap (1.5 s seen) */
#define CV_SETTLE_MS 1500               /* after it closed: DJI's liveview lets VIDEO0 go (the Analog mod's) */
#define CV_SHUT_MS   2000               /* VstManager says closed while nothing was pushed: a push missed */

enum { CV_IDLE, CV_ASKED, CV_OPENING, CV_OPEN, CV_CLOSING };
enum { CV_PASS, CV_HOLD, CV_DROP };                     /* what becomes of a tap */
enum { CV_NOTHING, CV_TOGGLE, CV_GIVE_UP };             /* cv_step: the held tap now; or never */

typedef struct {
    int st, id;
    int64_t until;                      /* ms: ASKED, OPENING, CLOSING end then */
    int64_t shut;                       /* ms: since VstManager says closed while OPEN, 0: it does not */
} cv_t;

/* What CAMVIEW_FILE says */
static inline int cv_want(const cv_t *c) { return c->st == CV_IDLE ? 0 : c->id; }

static inline void cv_new(cv_t *c, int st, int64_t until) {
    c->id = c->id > 0 && c->id < 999999 ? c->id + 1 : 1;
    c->st = st;
    c->until = until;
    c->shut = 0;
}

/* A double tap. viewer: OpenOFDM's viewer runs. HOLD: not to DJI yet, cv_step says when */
static inline int cv_tap(cv_t *c, int viewer, int64_t now) {
    switch (c->st) {
    case CV_IDLE:
        if (!viewer) { cv_new(c, CV_OPENING, now + CV_OPEN_MS); return CV_PASS; }      /* a viewer that starts now keeps off */
        cv_new(c, CV_ASKED, now + CV_ASK_MS);
        return CV_HOLD;
    case CV_OPEN:
        return CV_PASS;                 /* closes it */
    default:
        return CV_DROP;                 /* on its way: a second tap would undo it */
    }
}

/* VstManager's state as pushed to the UI: on (not 0) or off. An off while it opens is one of its failed attempts on
 * the way (seen before every opening): the time decides. */
static inline void cv_state(cv_t *c, int on, int64_t now) {
    if (on) {
        if (c->st == CV_IDLE) cv_new(c, CV_OPEN, 0);    /* not by a tap that came here */
        else c->st = CV_OPEN;
        c->shut = 0;
        return;
    }
    if (c->st == CV_OPEN) { c->st = CV_CLOSING; c->until = now + CV_SETTLE_MS; }
}

/* The worker's round. ack: CAMVIEW_ACK; viewer: one runs; open: VstManager says open (-1: not known) */
static inline int cv_step(cv_t *c, int ack, int viewer, int open, int64_t now) {
    switch (c->st) {
    case CV_IDLE:
        if (open == 1) cv_new(c, CV_OPEN, 0);
        return CV_NOTHING;
    case CV_ASKED:
        if (ack == c->id || !viewer) { c->st = CV_OPENING; c->until = now + CV_OPEN_MS; return CV_TOGGLE; }
        if (ack == -c->id || now >= c->until) { c->st = CV_IDLE; return CV_GIVE_UP; }
        return CV_NOTHING;
    case CV_OPENING:
        if (open == 1) { c->st = CV_OPEN; c->shut = 0; }
        else if (now >= c->until) c->st = CV_IDLE;
        return CV_NOTHING;
    case CV_OPEN:
        if (open != 0) { c->shut = 0; return CV_NOTHING; }
        if (!c->shut) c->shut = now;
        else if (now - c->shut >= CV_SHUT_MS) { c->st = CV_CLOSING; c->until = now; }   /* settled long since */
        return CV_NOTHING;
    case CV_CLOSING:
        if (open == 1) c->st = CV_OPEN;
        else if (now >= c->until) c->st = CV_IDLE;
        return CV_NOTHING;
    }
    return CV_NOTHING;
}

/* A close request (CAMVIEW_CLOSE) at the worker's round. open: VstManager says open (-1: not known); age_ms: since the
 * request was written. CV_CLOSE_NOW: toggle the view now, as a closing tap (and remove the request); CV_CLOSE_LATER: it is
 * on its way open, keep the request; CV_CLOSE_DONE: nothing (any more) to close, remove the request */
enum { CV_CLOSE_DONE, CV_CLOSE_NOW, CV_CLOSE_LATER };
#define CV_CLOSE_MAX_MS 15000           /* a request older than this is forgotten: the view did not open in that time */
static inline int cv_close(const cv_t *c, int open, int64_t age_ms) {
    if (age_ms > CV_CLOSE_MAX_MS) return CV_CLOSE_DONE;
    switch (c->st) {
    case CV_OPEN:
        return open == 0 ? CV_CLOSE_LATER : CV_CLOSE_NOW;     /* (state says closed, no push yet: cv_step settles it) */
    case CV_ASKED:
    case CV_OPENING:
        return CV_CLOSE_LATER;                                /* a toggle now would open it, not close it */
    case CV_CLOSING:
        return CV_CLOSE_DONE;                                 /* on its way closed: a toggle could open it again */
    default:
        return open == 1 ? CV_CLOSE_LATER : CV_CLOSE_DONE;    /* IDLE, but open: cv_step makes it OPEN at this round */
    }
}

/* For the others (the channel list): the view is closed and settled, and a viewer that was away is back.
 * want: CAMVIEW_FILE; away: CAMVIEW_ACK; viewer: one runs */
static inline int cv_settled(int want, int away, int viewer) { return want == 0 && (!viewer || away <= 0); }

#endif
