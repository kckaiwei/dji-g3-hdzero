/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DJI's camera view beside the viewer (view/camera_view.h): cc -O2 -Iview test/camera_view_test.c -o t && ./t
 * The UI's side against a viewer that gives the screen up after a while, or cannot; against VstManager as the goggles
 * logged it on 2026-12-22 (an OFF with result 2 before every ON); and the files between them. */
#include <stdio.h>
#include <string.h>
#include "camera_view.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* The viewer's side as cam_round() goes about it: away `delay` ms after it was asked, or refuses */
typedef struct { int acked, away, asked_at, delay, refuse; } viewer_t;
static void viewer_round(viewer_t *v, int want, int now) {
    if (want > 0) {
        if (v->acked == want || v->acked == -want) return;
        if (!v->asked_at) v->asked_at = now;
        if (now - v->asked_at < v->delay) return;
        v->asked_at = 0;
        if (v->refuse) { v->acked = -want; return; }
        v->away = 1; v->acked = want;
        return;
    }
    v->away = 0; v->acked = 0; v->asked_at = 0;
}

/* VstManager: the view opens `opens` ms after a toggle, closes `closes` ms after one */
typedef struct { int open, toggled_at, toggles, pushes_lost; } vst_t;

static void run_open_close(int delay, int refuse, int lost) {
    cv_t c = { 0 };
    viewer_t v = { .delay = delay, .refuse = refuse };
    vst_t d = { 0 };
    int held = 0, passed = 0, gave_up = 0, toggled = 0, toggled_while_shown = 0, opened_at = -1, back_at = -1;
    for (int now = 1; now < 30000; now += 50) {
        if (now == 1001) {                                    /* the tap that opens */
            const int r = cv_tap(&c, 1, now);
            CHECK(r == CV_HOLD, "first tap held (%d)", r);
            held = r == CV_HOLD;
        }
        if (now == 1101) CHECK(cv_tap(&c, 1, now) == CV_DROP || refuse, "second tap while it opens dropped");
        viewer_round(&v, cv_want(&c), now);
        if (now % 250 == 1) {                                 /* the entry worker */
            const int act = cv_step(&c, v.acked, 1, d.open, now);
            if (act == CV_TOGGLE) {
                toggled++;
                toggled_while_shown += !v.away;
                d.toggled_at = now;
            }
            gave_up += act == CV_GIVE_UP;
        }
        if (d.toggled_at && now == d.toggled_at + 300) cv_state(&c, 0, now);          /* result 2, seen before the ON */
        if (d.toggled_at && now == d.toggled_at + 1500) {
            d.open = 1; d.toggled_at = 0; opened_at = now;
            if (!lost) cv_state(&c, 1, now);
        }
        if (opened_at > 0 && now == opened_at + 8000) {       /* the tap that closes */
            const int r = cv_tap(&c, 1, now);
            CHECK(r == CV_PASS, "closing tap passes (%d)", r);
            passed = 1;
            d.open = 0;
            if (!lost) cv_state(&c, 0, now + 400);
        }
        if (passed && back_at < 0 && !v.away) back_at = now;
    }
    if (refuse) {
        CHECK(gave_up == 1 && toggled == 0 && cv_want(&c) == 0 && !v.away, "refused: tap given up (%d %d %d)", gave_up, toggled, v.away);
        return;
    }
    CHECK(held && toggled == 1, "the held tap went to DJI once (%d)", toggled);
    CHECK(!toggled_while_shown, "never toggled while the viewer had the screen");
    CHECK(opened_at > 0 && passed, "opened and closed");
    CHECK(c.st == CV_IDLE && cv_want(&c) == 0, "idle in the end (%d)", c.st);
    CHECK(back_at > 0 && back_at >= opened_at + 8000 + (lost ? CV_SHUT_MS : CV_SETTLE_MS),
          "the viewer comes back only after the view closed and settled (%d)", back_at - opened_at - 8000);
    CHECK(back_at > 0 && back_at < opened_at + 8000 + CV_SHUT_MS + CV_SETTLE_MS + 1000, "and not much later (%d)", back_at - opened_at - 8000);
}

int main(void) {
    run_open_close(100, 0, 0);
    run_open_close(600, 0, 0);
    run_open_close(100, 0, 1);                                /* pushes not seen: getVstState alone */
    run_open_close(100, 1, 0);

    /* a viewer that does not answer: given up after CV_ASK_MS, the screen not asked for any more */
    {
        cv_t c = { 0 };
        CHECK(cv_tap(&c, 1, 0) == CV_HOLD, "held");
        int act = CV_NOTHING, t;
        for (t = 0; t < 10000 && act == CV_NOTHING; t += 250) act = cv_step(&c, 0, 1, 0, t);
        CHECK(act == CV_GIVE_UP && t >= CV_ASK_MS && cv_want(&c) == 0, "no answer: given up at %d", t);
    }
    /* a stale answer of an earlier time is not taken for this one */
    {
        cv_t c = { 0 };
        cv_tap(&c, 1, 0);
        const int id = c.id;
        CHECK(cv_step(&c, id - 1, 1, 0, 100) == CV_NOTHING, "stale ack ignored");
        CHECK(cv_step(&c, id, 1, 0, 200) == CV_TOGGLE, "own ack taken");
    }
    /* the viewer ends while it is asked: the tap goes to DJI */
    {
        cv_t c = { 0 };
        cv_tap(&c, 1, 0);
        CHECK(cv_step(&c, 0, 0, 0, 250) == CV_TOGGLE, "no viewer: toggled");
    }
    /* no viewer: the tap passes, and a viewer started meanwhile is told to keep off until it is closed */
    {
        cv_t c = { 0 };
        CHECK(cv_tap(&c, 0, 0) == CV_PASS && cv_want(&c) > 0, "no viewer: passed, file says open");
        cv_state(&c, 1, 1500);
        CHECK(c.st == CV_OPEN && cv_want(&c) > 0, "open");
        cv_state(&c, 0, 9000);
        cv_step(&c, 0, 0, 0, 9250);
        CHECK(cv_want(&c) > 0, "settling");
        cv_step(&c, 0, 0, 0, 9000 + CV_SETTLE_MS);
        CHECK(cv_want(&c) == 0, "closed");
    }
    /* opened by other means (not a tap that came here) */
    {
        cv_t c = { 0 };
        cv_step(&c, 0, 1, 1, 0);
        CHECK(c.st == CV_OPEN && cv_want(&c) > 0, "seen open by its state");
    }
    /* a view that does not open: the viewer gets the screen back */
    {
        cv_t c = { 0 };
        cv_tap(&c, 1, 0);
        cv_step(&c, c.id, 1, 0, 250);
        int t;
        for (t = 500; t < 20000 && cv_want(&c); t += 250) cv_step(&c, c.id, 1, 0, t);
        CHECK(!cv_want(&c) && t >= CV_OPEN_MS, "did not open: back at %d", t);
    }
    /* a close request (BACK while away, or the channel list): closes an open view as a closing tap, waits while it opens,
     * and does nothing while it closes or is closed */
    {
        cv_t c = { 0 };
        CHECK(cv_close(&c, 0, 0) == CV_CLOSE_DONE, "closed: nothing to close");
        CHECK(cv_close(&c, 1, 0) == CV_CLOSE_LATER, "idle but open: first cv_step");
        cv_tap(&c, 1, 0);
        CHECK(cv_close(&c, -1, 0) == CV_CLOSE_LATER, "asked: later (a toggle would open it)");
        cv_step(&c, c.id, 1, 0, 250);
        CHECK(c.st == CV_OPENING && cv_close(&c, 0, 300) == CV_CLOSE_LATER, "opening: later");
        cv_state(&c, 1, 1500);
        CHECK(cv_close(&c, 1, 1500) == CV_CLOSE_NOW && cv_close(&c, -1, 1500) == CV_CLOSE_NOW, "open: now");
        CHECK(cv_close(&c, 0, 1500) == CV_CLOSE_LATER, "open, but its state says closed: cv_step settles it first");
        CHECK(cv_close(&c, 1, CV_CLOSE_MAX_MS + 1) == CV_CLOSE_DONE, "an old request is forgotten");
        cv_state(&c, 0, 2000);
        CHECK(c.st == CV_CLOSING && cv_close(&c, 1, 2000) == CV_CLOSE_DONE, "closing: never toggled again");
    }
    /* the channel list's wait: the view closed by request, settled, and the viewer that was away back on the screen */
    {
        cv_t c = { 0 };
        viewer_t v = { .delay = 100 };
        int open = 0, toggled_at = -1, req_at = -1, settled_at = -1, toggles = 0;
        cv_tap(&c, 1, 0);
        for (int now = 50; now < 20000; now += 50) {
            viewer_round(&v, cv_want(&c), now);
            if (now % 250 == 0) {
                if (cv_step(&c, v.acked, 1, open, now) == CV_TOGGLE) { toggled_at = now; toggles++; }
                if (req_at >= 0 && cv_close(&c, open, now - req_at) == CV_CLOSE_NOW) { toggled_at = now; toggles++; req_at = -2; }
            }
            if (toggled_at >= 0 && now == toggled_at + 500) { open = !open; cv_state(&c, open, now); toggled_at = -1; }
            if (now == 3000) { CHECK(c.st == CV_OPEN && v.away, "open, the viewer away"); req_at = now; }
            if (req_at == -2 && settled_at < 0 && cv_settled(cv_want(&c), v.acked, 1)) settled_at = now;
        }
        CHECK(toggles == 2 && !open, "opened by the tap, closed by the request (%d)", toggles);
        CHECK(settled_at >= 3000 + 500 + CV_SETTLE_MS && settled_at < 3000 + 500 + CV_SETTLE_MS + 1000 && !v.away,
              "the list's wait ends once settled and the viewer is back (%d)", settled_at);
        CHECK(!cv_settled(1, 0, 0) && !cv_settled(0, 5, 1) && cv_settled(0, 5, 0) && cv_settled(0, 0, 1), "cv_settled");
    }
    /* the files */
    {
        char path[512];
        const char *dir = getenv("TMPDIR");
        snprintf(path, sizeof path, "%s/cv_test_XXXXXX", dir && *dir ? dir : "/tmp");
        const int fd = mkstemp(path);
        CHECK(fd >= 0, "temp file");
        close(fd);
        CHECK(cv_write(path, 12345) == 0 && cv_read(path) == 12345, "write, read");
        CHECK(cv_write(path, -7) == 0 && cv_read(path) == -7, "negative");
        CHECK(cv_write(path, 0) == 0 && cv_read(path) == 0, "zero");
        unlink(path);
        CHECK(cv_read(path) == 0, "missing: 0");
    }
    /* ids wrap but are never 0 */
    {
        cv_t c = { .id = 999999 };
        cv_tap(&c, 1, 0);
        CHECK(c.id == 1, "wrapped to 1 (%d)", c.id);
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
