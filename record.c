/*
 * record — the goggles' recorder while OpenOFDM runs (Goggles 3, fw 01.00.1600).
 *
 * DJI's media service encodes what the display shows and writes the usual DJI_nnnn.MOV; only the ways to it ask for an
 * aircraft: the shortcut bar's Record (stock_ui.c) and the handler of the buttons. While OpenOFDM runs, both lead here,
 * and so does the pilot's switch: Betaflight's OSD element "AUX value" brings it over the video link (view/rec_switch.h).
 * The way to the recorder is the Analog mod's (record.c, MacieGx and others). The times in its files are put right
 * afterwards (rec_times.c).
 *
 * DJI's recorder takes every second refresh of the panel: 50 a second at its 100 Hz, but 30 with the panel at the camera's
 * rate. With the setting "rec_all" a recording of ours gets every refresh while the panel runs at 60 Hz (wbdiv.h), as DJI
 * has it with an aircraft of 60 fps, and starts with the recorder's rate set to 60. Both go back once it is over. The rate
 * can not be changed on the way, so a recording begun at 100 Hz stays at every second refresh when the panel changes. At
 * 100 Hz nothing is changed: DJI never records 100 a second.
 *
 * The setting "recording" (view/rec_mode.h; "cells" before it) says what the button and the switch start: DJI's recorder,
 * the viewer recording what it receives (next to DJI's or instead of it: a file in the run folder tells it to,
 * view/cells_rec.h; the viewer takes the file away if it cannot record), or nothing at all. With "rec_start" set to
 * "Automatic", a recording also starts once by itself each time a channel is opened, when the
 * viewer first shows a picture (ofdm_record_live), and goes on until the button or the switch stops it or the viewer ends.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "rec_times.h"
#include "record.h"
#include "tg_sym.h"
#include "stock_ui.h"
#include "view/cells_rec.h"
#include "view/rec_mode.h"
#include "view/panel_first.h"
#include "wbdiv.h"

enum { BY_MOTOR_UP = 4, BY_MOTOR_OFF = 5, BY_SWITCH = 100, BY_PICTURE = 101 };
enum { IDLE = 1, STARTING, RECORDING, STOPPING };       /* media_rec_record_status_e */
#define STARTS_ROUNDS 8         /* 2 s: a start was accepted, but the state may not say so yet */
#define SETTLE_ROUNDS 8         /* 2 s: the status file is still the last run's when a viewer starts */
#define TRIES         20        /* rounds (5 s) a start or stop is tried again (it is still stopping, no card yet) */

static const tg_host *H;
static struct { void *(*get)(void); int (*start)(void *), (*stop)(void *), (*state)(void *); } R;
static volatile int g_ours;     /* started while OpenOFDM runs */
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;        /* a press and the worker */

/* media_rec_param as libMediaRecorderClient sends it (600 bytes); the server takes the fields `mask` names
 * (MediaRecorderObj::setParameter, fw 01.00.1600) */
typedef struct {
    uint32_t mask, id;
    uint8_t pad0[0x28];
    uint32_t fps_num, fps_den;          /* 0x30 */
    uint8_t pad1[600 - 0x38];
} rec_param_t;
_Static_assert(sizeof(rec_param_t) == 600, "media_rec_param");
#define PARAM_FPS (1u << 6)
enum { RM_HANDLE = 0x18, RM_ID = 0x2c };        /* RecordManager: its media_recorder handle and record id */
#define OUR_NUM   60000u                /* written so, the rate is known as ours: DJI writes 60 and 50 in 16.16 */
#define OUR_DEN   1000u
#define DJI_NUM   (50u << 16)
#define DJI_DEN   (1u << 16)
#define PANEL_60  14000                 /* us: a longer refresh is the panel at the camera's rate */
#define PANEL_60HZ  16667               /* until the status file has the true one */
#define PANEL_100HZ 10000
#define GO_ROUNDS 20                    /* 5 s: a start that never came to recording */
#define FAILS     5                     /* then it is left until the next recording */
#define FAIL_WAIT 4                     /* rounds (1 s) to the next try: each may read all of the service's heap */
#define LOOKS     20

static struct {                         /* under g_mu, all of it */
    int (*get)(void *, rec_param_t *), (*set)(void *, rec_param_t *);
    wbdiv_t div;
    uint32_t num, den;                  /* DJI's rate, to be given back */
    int refresh, looked;                /* the panel's, us; for what a UI that died has left */
    int rate, every, rounds, fails, wait;       /* ours is set; every refresh is; rounds idle since, calls failed, rounds to wait */
    int was;                            /* DJI's type, to be given back */
} E = { .num = DJI_NUM, .den = DJI_DEN, .was = WB_SECOND };

static int rate(int set, uint32_t *num, uint32_t *den)
{
    uint8_t *rm = R.get();
    void *handle = rm ? *(void **)(rm + RM_HANDLE) : NULL;
    if (!handle || !E.get || !E.set) return -1;
    rec_param_t p;
    memset(&p, 0, sizeof p);
    p.mask = PARAM_FPS; p.id = *(uint32_t *)(rm + RM_ID);
    if (set) { p.fps_num = *num; p.fps_den = *den; }
    const int r = set ? E.set(handle, &p) : E.get(handle, &p);
    if (!set && !r) { *num = p.fps_num; *den = p.fps_den; }
    return r;
}

static int all_is_on(void)
{
    char v[4] = "";
    H->cfg_get(NULL, "rec_all", v, sizeof v);
    return v[0] == '1';
}
static int wants_all(void) { return E.refresh > PANEL_60 && all_is_on(); }

/* Under g_mu, the recorder idle */
static void rate_back(void)
{
    const int r = rate(1, &E.num, &E.den);
    E.rate = r != 0; E.rounds = 0;      /* failed: again in 5 s */
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: rate %u/%u again: %d", E.num, E.den, r);
}

/* Under g_mu, before a start from idle: later DJI would end the file and begin another, so the worker keeps off as well */
static void rate_start(void)
{
    uint32_t n, d;
    E.rounds = 0;
    if (!wants_all()) { if (E.rate) rate_back(); return; }
    if (E.rate || rate(0, &n, &d) || !d) return;
    if (n != OUR_NUM || d != OUR_DEN) { E.num = n; E.den = d; }
    n = OUR_NUM; d = OUR_DEN;
    const int r = rate(1, &n, &d);
    E.rate = !r;
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: rate 60, was %u/%u: %d", E.num, E.den, r);
}

/* Under g_mu. DJI may set its own type meanwhile or make a new object, so what it has is read each time */
static void every_refresh(int want)
{
    if (E.fails >= FAILS) { E.every = 0; return; }
    if (E.wait > 0 && E.wait--) return;
    int is = wbdiv_get(&E.div, "/proc");
    if (is < 0 && !want && E.div.pid) { E.every = 0; return; }  /* the object is gone, and our value with it */
    if (is < 0 && !wbdiv_find(&E.div, "/proc")) is = wbdiv_get(&E.div, "/proc");
    if (want && !E.every && is >= 0) E.was = is;
    const int type = want ? WB_EVERY : E.was;
    if (is == type && E.every == want) return;
    const int r = is < 0 ? -1 : is == type ? 0 : wbdiv_set(&E.div, "/proc", (uint32_t)type);
    if (!r) E.every = want;
    E.fails = r ? E.fails + 1 : 0;
    E.wait = r ? FAIL_WAIT : 0;
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: write-back type %d, was %d, panel %d us: %d", type, is, E.refresh, r);
}

static void all_step(int on, int refresh, int s)
{
    E.refresh = on ? refresh : 0;
    uint32_t n, d;
    if (E.looked < LOOKS && s == IDLE && ++E.looked && all_is_on() && !rate(0, &n, &d)) {
        E.looked = LOOKS;
        if (!E.rate && n == OUR_NUM && d == OUR_DEN) { E.rate = E.every = 1; E.rounds = GO_ROUNDS; }
    }
    /* Not without our rate: in DJI's grid of 20 ms, 60 frames a second would make a file that runs a fifth too slow */
    const int want = s == RECORDING && g_ours && E.rate && wants_all();
    if (want || E.every) every_refresh(want);
    if (s != IDLE) E.rounds = GO_ROUNDS;
    else {
        if (!E.every) E.fails = E.wait = 0;
        if (E.rate && ++E.rounds > GO_ROUNDS) rate_back();
    }
    if (s == RECORDING && refresh > 0) ofdm_times_slot(refresh * (E.every ? 1e-6 : 2e-6));
}

static int state(void) { return R.get ? R.state(R.get()) : IDLE; }
static int runs(void) { const int s = state(); return s == STARTING || s == RECORDING; }

enum { CELLS_OFF, CELLS_BOTH, CELLS_ONLY };
static char g_wish[256];
static volatile int g_wished;   /* CELLS_*: for the recording that runs */
static int cells_runs(void) { return g_wished && access(g_wish, F_OK) == 0; }
static char g_conf[256];         /* the menu's file: cfg_get cannot tell a "recording" never set from one set to Both */
static volatile int g_live;     /* the viewer shows a picture (entry.c, from its status) */
/* OFDM_REC_* (view/rec_mode.h) */
static int rec_mode(void)
{
    char text[4096];
    const int fd = g_conf[0] ? open(g_conf, O_RDONLY | O_CLOEXEC) : -1;
    if (fd >= 0) {
        const ssize_t n = read(fd, text, sizeof text - 1);
        close(fd);
        text[n > 0 ? n : 0] = 0;
        return ofdm_rec_mode(text);
    }
    if (g_conf[0]) return ofdm_rec_mode(NULL);              /* no file yet: as released */
    char r[40] = "", c[40] = "";
    H->cfg_get(NULL, "recording", r, sizeof r);
    const int had = H->cfg_get(NULL, "cells", c, sizeof c) > 0;
    const int m = ofdm_rec_mode_of(r, had ? c : NULL);
    return m < 0 ? OFDM_REC_LOSSLESS : m;
}
static int rec_start_mode(void)
{
    char v[48] = "";
    H->cfg_get(NULL, "rec_start", v, sizeof v);
    return ofdm_rec_start_of(v);
}
static int cells_mode(void)
{
    return !g_wish[0] ? CELLS_OFF : ofdm_rec_cells(rec_mode());
}
static int cells_wish(int how)
{
    if (!how) { if (g_wished) unlink(g_wish); g_wished = 0; return 0; }
    const int fd = open(g_wish, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd >= 0) { close(fd); g_wished = how; }
    TG_LOG(H, fd < 0 ? TG_WARN : TG_INFO, "lossless recording: %s", fd < 0 ? "cannot ask for it" : "asked for");
    return fd < 0 ? -1 : 0;
}

/* A start waits while the viewer sets the panel: what the recorder runs through then has no effect (view/panel_first.h) */
static rec_gate_t g_gate;
static int g_by, g_starts;
static char g_panel[256], g_recorder[256];

int ofdm_record_runs(void) { return runs() || cells_runs() || __atomic_load_n(&g_gate.pending, __ATOMIC_RELAXED); }

void ofdm_record_files(const char *run)
{
    snprintf(g_panel, sizeof g_panel, "%.200s/%s", run, PANEL_FILE);
    snprintf(g_recorder, sizeof g_recorder, "%.200s/%s", run, RECORDER_FILE);
}

/* How long the lossless recording runs, for DJI's REC counter while it is the only one (stock_ui.c): DJI's recorder is
 * idle then and its counter would stay at 0:00. Counted from the round it was first seen, also when DJI's ran beside it. */
static int64_t g_cells_t0;              /* ms, monotonic; 0: none runs */
static volatile int g_cells_secs = -1;  /* -1: not REC_CELLS */
static int64_t mono_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000; }
static void cells_clock(int runs, int only)
{
    const int64_t now = mono_ms();
    if (!runs) g_cells_t0 = 0;
    else if (!g_cells_t0) g_cells_t0 = now > 0 ? now : 1;
    __atomic_store_n(&g_cells_secs, runs && only ? (int)((now - g_cells_t0) / 1000) : -1, __ATOMIC_RELAXED);
}

/* To the viewer; now and then again, the file may be gone */
static void tell(int v)
{
    static int told = -1, n;
    if ((v != told || ++n >= 8) && g_recorder[0] && word_write(g_recorder, v) == 0) { told = v; n = 0; }
}

/* What the viewer says about the panel. Its status file tells the refresh every 2 s only: a recording that waited for the
 * panel begins before that, and would be made for the old one. */
static int panel_now(int refresh)
{
    if (refresh >= 0) E.refresh = refresh;
    if (!g_panel[0]) return PANEL_FREE;
    const int w = word_read(g_panel);
    if (w == PANEL_SLOW && E.refresh <= PANEL_60) E.refresh = PANEL_60HZ;
    if (w == PANEL_FREE && E.refresh > PANEL_60) E.refresh = PANEL_100HZ;
    return w == PANEL_SLOW ? PANEL_FREE : w;
}

static int go(int want, int by)
{
    const int s = state(), cells = want ? cells_mode() : CELLS_OFF;
    if (cells == CELLS_ONLY) { const int r = cells_wish(cells); if (!r) g_ours = 1; return r; }
    if (!want && g_wished) {
        cells_wish(CELLS_OFF);
        if (s == IDLE) { g_ours = 0; return 0; }
    }
    if (s == STOPPING) return -1;
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    if (want && s == IDLE) rate_start();
    const int r = want ? R.start(R.get()) : R.stop(R.get());
    if (r == 0) { g_ours = want; g_starts = want ? STARTS_ROUNDS : 0; }
    if (r == 0 && cells) cells_wish(cells);
    if (r == 0 && want) ofdm_times_began((int64_t)t.tv_sec * 1000000000 + t.tv_nsec);
    else if (r == 0) ofdm_times_stopped();
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: %s (by %d, was %d): %d", want ? "start" : "stop", by, s, r);
    return r;
}

/* The same for the pilot: a start may have to wait, and a stop ends that. Caller holds g_mu */
static int ask(int want, int by)
{
    if (!want && g_gate.pending) {
        g_gate.pending = 0;
        TG_LOG(H, TG_INFO, "recording: not begun after all (by %d)", by);
        return 0;
    }
    if (!want) return go(0, by);
    if (rec_mode() == OFDM_REC_OFF) {
        TG_LOG(H, TG_INFO, "recording: not started, Recording is Off (by %d)", by);
        return 0;
    }
    if (cells_mode() == CELLS_ONLY) return go(1, by);       /* that one does not mind what the panel does */
    tell(REC_RUNS);                     /* said first, then looked: the viewer does it the other way round */
    if (panel_now(-1) == PANEL_FREE) return go(1, by);
    g_gate = (rec_gate_t){ .pending = 1 };
    g_by = by;
    tell(REC_WAITS);
    TG_LOG(H, TG_INFO, "recording: waits for the panel (by %d)", by);
    return 0;
}

int ofdm_record_press(int trigger, int long_press)
{
    TG_LOG(H, TG_INFO, "record key: trigger %d%s, recorder %s, ours %d", trigger, long_press ? " (long)" : "",
           R.get ? "found" : "missing", ofdm_stock_ui_active());
    if (!R.get || !ofdm_stock_ui_active()) return 0;
    if (!long_press && trigger != BY_MOTOR_UP && trigger != BY_MOTOR_OFF) {
        pthread_mutex_lock(&g_mu);
        ask(!ofdm_record_runs(), trigger);
        pthread_mutex_unlock(&g_mu);
    }
    return 1;
}

/* GlassCoolie::handleRecordCaptureKeyEvent(bool, unsigned char) */
__attribute__((visibility("default")))
void _ZN11GlassCoolie27handleRecordCaptureKeyEventEbh(void *self, _Bool long_press, unsigned char trigger)
{
    static void (*real)(void *, _Bool, unsigned char);
    if (!real) real = (void (*)(void *, _Bool, unsigned char))tg_sym_next("_ZN11GlassCoolie27handleRecordCaptureKeyEventEbh", NULL);
    if (!ofdm_record_press(trigger, long_press) && real) real(self, long_press, trigger);
}

void ofdm_record_live(int live) { g_live = live; }

static void step(int on, int sw, int refresh)
{
    static int last = -1, rounds, tries, by_picture;
    const int s = state();
    panel_now(refresh);
    all_step(on, E.refresh, s);
    ofdm_times_step(H, s == IDLE, s == RECORDING);
    static int recorded;
    if (g_wished != CELLS_BOTH) recorded = 0;
    else if (s == RECORDING) recorded = 1;
    else if (s == IDLE && recorded) { cells_wish(CELLS_OFF); recorded = 0; }    /* DJI's stopped by itself: a full card */
    if (!on) {
        if (rounds) { last = -1; rounds = 0; tries = 0; }       /* it has just ended */
        by_picture = 0;
        g_gate = (rec_gate_t){ 0 };
        /* a stop that is refused is tried again: nobody would end this recording otherwise */
        if (g_ours && (runs() || cells_runs()) && go(0, BY_SWITCH) != 0 && ++tries < TRIES) return;
        tries = 0;
        g_ours = 0;
        cells_wish(CELLS_OFF);
        return;
    }
    if (rounds < SETTLE_ROUNDS) { rounds++; return; }
    const int want = ofdm_record_wanted(sw, last, ofdm_record_runs());
    if (want >= 0 && ask(want, BY_SWITCH) != 0 && ++tries < TRIES) return;      /* again next round */
    tries = 0;
    if (sw >= 0) last = sw;
    /* "Automatic": once each opening, at the first picture; not again after a stop */
    if (!by_picture && g_live) {
        by_picture = 1;
        if (rec_start_mode() == OFDM_REC_START_PICTURE && !ofdm_record_runs()) ask(1, BY_PICTURE);
    }

    const int now = rec_gate_step(&g_gate, panel_now(-1), runs(), state() == IDLE, g_ours);
    if (now == 0) {
        g_by = BY_SWITCH;
        if (go(0, g_by) != 0) g_gate = (rec_gate_t){ 0 };       /* again next round */
        else { ofdm_times_dropped(); TG_LOG(H, TG_INFO, "recording: goes on once the panel is set"); }
    } else if (now == 1) {
        tell(REC_RUNS);
        if (go(1, g_by) == 0) g_gate.pending = 0;
        else if (g_gate.rounds >= REC_HOLD + REC_AGAIN) {
            g_gate.pending = 0;
            TG_LOG(H, TG_WARN, "recording: does not start");
        }
    }
}

void ofdm_record_step(int on, int sw, int refresh)
{
    if (!R.get) return;
    pthread_mutex_lock(&g_mu);
    step(on, sw, refresh);
    if (state() != IDLE) g_starts = 0;
    else if (g_starts > 0) g_starts--;
    const int cells = cells_runs(), word = state() != IDLE || g_starts > 0 ? REC_RUNS : g_gate.pending ? REC_WAITS :
                                               cells ? REC_CELLS : REC_OFF;
    tell(word);
    cells_clock(cells, word == REC_CELLS);
    pthread_mutex_unlock(&g_mu);
}

int ofdm_record_cells_secs(void) { return __atomic_load_n(&g_cells_secs, __ATOMIC_RELAXED); }

void ofdm_record_start(const tg_host *host)
{
    H = host;
    char run[200] = "";
    if (host->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0) snprintf(g_wish, sizeof g_wish, "%s/" CELLS_WISH, run);
    if (host->path(TG_PATH_KIND_CONFIG, NULL, g_conf, sizeof g_conf) <= 0) g_conf[0] = 0;
    void *get = tg_sym("_ZN13RecordManager11getInstanceEv");
    *(void **)&R.start = tg_sym("_ZN13RecordManager11startRecordEv");
    *(void **)&R.stop = tg_sym("_ZN13RecordManager10stopRecordEv");
    *(void **)&R.state = tg_sym("_ZN13RecordManager11getRecStateEv");
    *(void **)&E.get = tg_sym("media_recorder_get_param");
    *(void **)&E.set = tg_sym("media_recorder_set_param");
    if (get && R.start && R.stop && R.state) *(void **)&R.get = get;
    else TG_LOG(H, TG_WARN, "no recording while OpenOFDM runs: missing symbols");
}
