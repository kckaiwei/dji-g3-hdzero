/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * open_ofdm_view — OpenOFDM 5.8 GHz digital FPV receiver & band scanner for DJI Goggles 3 (tinkerglass).
 *
 * Modes:
 *   open_ofdm_view -f <mhz> [--band narrow|wide] [--gain <db>] [--osd 0|1]
 *       Opens a full-screen VIDEO0 display immediately, loads the Sparrow2 receive hook,
 *       tunes to <mhz>, streams 20.48 MS/s IQ44, decodes OpenOFDM OFDM to NV12, and listens
 *       to BACK (exit) and UP/DOWN (step OpenOFDM channels live).
 *   open_ofdm_view scan [--gain <db>] [--out <scan-results.txt>]
 *       Sweeps every OpenOFDM channel the Sparrow2 can tune (ofdm_channels.h), measures RF power & OpenOFDM
 *       OFDM cyclic-prefix correlation, and writes scan-results.txt.
 *   open_ofdm_view --replay <file.cs16 | OFDM_DUMP file> [--rate <hz>] [--band narrow|wide] [--offset <hz>] [--ppm <out.ppm>]
 *       A file of the radio's frames (OFDM_DUMP=<file> on a live run, or test_ofdm_e2e's) goes the live path.
 *   open_ofdm_view load <hook.bin> | stock
 *
 * Two engines, chosen in the settings (Reception engine) or with --engine: E3T (hook) demodulates raw samples here, DSP
 * (s2: 2 antennas, s2-4ant: 4) loads firmware into the radio chip that demodulates there. They share everything from the
 * picture's cells on.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"
#include "tg_status.h"

#include "agc.h"
#include "agc_flown.h"
#include "band_memo.h"
#include "ch_memo.h"
#include "block_late.h"
#include "doubt_guard.h"
#include "cells_rec.h"
#include "ofdm_blocks.h"
#include "ofdm_channels.h"
#include "rec_switch.h"
#include "rxlog.h"
#include "ofdm_pair.h"
#include "osd_log.h"
#include "one_view.h"
#include "ofdm_frontend.h"
#include "ofdm_rx.h"
#include "ofdm_rx_dsp.h"
#include "ofdm_hud.h"
#include "ofdm_iq.h"
#include "ofdm_nv12_qa.h"
#include "panel_first.h"
#include "hud.h"
#include "later.h"
#include "osd_text.h"
#include "osd_font.h"
#include "load.h"
#include "radio.h"
#include "revive.h"
#include "s2_radio.h"
#include "screen.h"
#include "upscale.h"
#include "c2d.h"
#include "picstream.h"
#include "genlock.h"
#include "ofdm_tables.h"
#include "settings.h"
#include "scan_pick.h"
#include "dsp_watch.h"
#include "../hook/dsp_offload.h"

static volatile int g_stop = 0;
static volatile int g_ch_delta = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int screen_wait_cb(void) {
    return g_stop ? 0 : 1;
}

/* ---- Input thread: BACK exits, UP/DOWN steps OpenOFDM channels ---- */
static pthread_t g_key_th;
static int g_key_started = 0;
static volatile int g_keys_quit = 0;   /* ends the key thread without stopping the receiver (fallback path) */

/* Ignore key presses while DJI menus, system panels, or a tinkerglass popup hold focus. */
static int buttons_taken(void) {
    const char *root = getenv("TG_RUN_ROOT");
    char p[256];
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) return 1;
    snprintf(p, sizeof p, "%s/%s", root, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static void *key_thread(void *arg) {
    (void)arg;
    char dev_b[64], dev_u[64];
    snprintf(dev_b, sizeof dev_b, "/dev/input/%s", TG_KEY_BACK_DEV);
    snprintf(dev_u, sizeof dev_u, "/dev/input/%s", TG_KEY_UP_DEV);
    int fd_b = open(dev_b, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    int fd_u = (strcmp(dev_b, dev_u) == 0) ? fd_b : open(dev_u, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    struct pollfd pfds[2];
    int nfds = 0;
    if (fd_b >= 0) { pfds[nfds].fd = fd_b; pfds[nfds].events = POLLIN; nfds++; }
    if (fd_u >= 0 && fd_u != fd_b) { pfds[nfds].fd = fd_u; pfds[nfds].events = POLLIN; nfds++; }

    while (!g_stop && !g_keys_quit && nfds > 0) {
        if (poll(pfds, (nfds_t)nfds, 150) <= 0) continue;
        for (int k = 0; k < nfds; k++) {
            if (!(pfds[k].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[k].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value != 1) continue;
                if (buttons_taken()) continue;
                if (ev[i].code == TG_KEY_BACK_CODE) { g_stop = 1; break; }
                if (ev[i].code == TG_KEY_UP_CODE)   __atomic_fetch_add(&g_ch_delta, -1, __ATOMIC_RELAXED);
                if (ev[i].code == TG_KEY_DOWN_CODE) __atomic_fetch_add(&g_ch_delta, +1, __ATOMIC_RELAXED);
            }
        }
    }
    if (fd_u >= 0 && fd_u != fd_b) close(fd_u);
    if (fd_b >= 0) close(fd_b);
    return NULL;
}

static void keys_start(void) {
    if (!g_key_started) g_key_started = (pthread_create(&g_key_th, NULL, key_thread, NULL) == 0);
}

static void keys_stop(void) {
    if (g_key_started) { g_keys_quit = 1; pthread_join(g_key_th, NULL); g_key_started = 0; g_keys_quit = 0; }
}

/* ---- Status file for tinkerglass console Home ---- */
static int g_rec_by_osd;                                  /* the setting: anybody's picture could carry the sign */
static rec_switch_t g_rec_switch = { -1, -1, 0 };          /* main thread: the pilot's record switch (entry.c reads it) */

/* Where the flight controller writes, for the log, and not what (osd_log.h): 5 s into the picture, then every 10 s, a few times each session */
static void osd_to_log(const ofdm_osd_t *o, uint64_t now) {
    static uint64_t next;
    static int left = 8;
    if (!next) { next = now + 5000000u; return; }
    if (now < next || !left) return;
    next = now + 10000000u; left--;
    static char t[1600];
    osd_layout(o, t, sizeof t);
    fprintf(stderr, "open_ofdm: %s\n", t);
}

static void write_home_status(const char *tone, const char *value, const char *detail,
                              const char *short_word, int level) {
    const char *run_dir = getenv("TG_RUN_DIR");
    if (!run_dir || !run_dir[0]) return;
    char path[256], body[512], self[64];
    snprintf(path, sizeof path, "%s/status", run_dir);
    tg_status_self(self, sizeof self);
    snprintf(body, sizeof body,
             "%stone=%s\nvalue=%s\ndetail=%s\nshort=%s\nlevel=%d\npill=signal %s - %d\nhud_battery=%d\nrecord=%d\nrefresh=%d\n",
             self, tone, value, detail, short_word, level, tone, level, hud_battery_known(), g_rec_switch.is, screen_refresh());
    if (g_later.running) later(LATER_STATUS, path, body);
    else tg_status_store(path, body);
}

/* ---- Live screen helper ---- */
typedef struct {
    int      screen_w, screen_h;
    int      screen_ok;
    pthread_mutex_t screen_mu;
    int      freq_mhz;
    ofdm_band_t band;
    ofdm_frontend_t *fe;             /* of the current tune; on_live_frame runs on its worker */
    uint64_t shown_frames;
    uint64_t last_frame_us;
    uint64_t tuned_us;
} live_ctx_t;

/* What the status screen shows besides its headline; NULL before the stream runs */
typedef struct {
    int      gain_db;
    uint32_t peak;
    int      sync, locked, video; /* acquisition steps reached */
    double   evm_db, cp;
} live_info_t;

static int link_bars(double evm_db) {
    return evm_db < -16.5 ? 4 : evm_db < -13.5 ? 3 : evm_db < -10.5 ? 2 : 1;
}

/* Rough input level: same scale as the scan's estimate */
static int est_dbm(uint32_t peak, int gain_db) {
    return (int)(-95.0 + 20.0 * log10(peak > 1u ? (double)peak : 1.0) - (double)gain_db);
}

/* Lock-free snapshot read every 200 ms by the HUD overlay thread (single writer: run_live loop). */
static uint64_t g_hud_word;   /* peak (0..15) | (gain+128)<<16 | ant<<24 | locked<<26 | mode_id<<28 */
static int      g_hud_evm10;
static int      g_hud_ch_idx = -1;
static uint32_t g_hud_ant_pwr[4];
static unsigned g_hud_ants;        /* several antennas at once, a bit each (DSP engine); 0: the one in g_hud_word */
static int      g_show_osd = 1;
static int      g_osd_font = 0;    /* OSD_FONT_*: Betaflight's characters in the OSD (osd_font.h) */
static int      g_armed = -1;      /* for the warnings (hud_warn.h): armed_step(), and the record switch */
static int      g_hud_rec_sw = -1;

/* ---- The channel to come back to (ch_memo.h): read at the start, written by the HUD thread, never on the receive path ---- */
static char         g_ch_conf[256];         /* TG_DATA_DIR/open_ofdm.conf; empty: nothing is written */
static int          g_saved_ch = -1, g_saved_band;    /* what the file has: OFDM_CH index, 1 narrow / 2 wide / 0 */
static live_ctx_t  *g_live;                 /* the running tune's band and pictures; NULL: none */
static int          g_notice_ch = -1;       /* the last UP/DOWN retune, shown until g_notice_until */
static uint64_t     g_notice_until;

static void ch_conf_load(void) {
    const char *d = getenv("TG_DATA_DIR");
    if (!d || !*d) return;
    snprintf(g_ch_conf, sizeof g_ch_conf, "%s/%s", d, TG_OPEN_OFDM_CONF_FILE);
    char t[1024] = "";
    const int fd = open(g_ch_conf, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        const ssize_t n = read(fd, t, sizeof t - 1);
        t[n > 0 ? n : 0] = 0;
        close(fd);
    }
    int freq, band;
    ch_conf_get(t, &freq, &band);
    g_saved_ch = ofdm_ch_index(freq);
    g_saved_band = band;
}

/* HUD thread, every 200 ms: after CH_SAVE_US of lock with pictures on a channel other than the stored one */
static void ch_remember(int ch, int locked) {
    live_ctx_t *l = __atomic_load_n(&g_live, __ATOMIC_ACQUIRE);
    static ch_save_t s = CH_SAVE_INIT;
    if (!g_ch_conf[0] || !l) return;
    const int band = __atomic_load_n(&l->band, __ATOMIC_RELAXED) == OFDM_BAND_NARROW ? 1 : 2;
    const uint64_t pics = __atomic_load_n(&l->shown_frames, __ATOMIC_RELAXED);
    if (!ch_save_step(&s, now_us(), ch, band, locked, pics, g_saved_ch, g_saved_band)) return;
    char old[1024] = "", text[1200], tmp[300];
    int fd = open(g_ch_conf, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        const ssize_t n = read(fd, old, sizeof old - 1);
        old[n > 0 ? n : 0] = 0;
        close(fd);
    }
    const int len = ch_conf_merge(text, sizeof text, old, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, band);
    snprintf(tmp, sizeof tmp, "%s.tmp", g_ch_conf);
    fd = len < 0 ? -1 : open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    const int ok = fd >= 0 && write(fd, text, (size_t)len) == len && fsync(fd) == 0;
    if (fd >= 0) close(fd);
    if (ok && rename(tmp, g_ch_conf) == 0) {
        g_saved_ch = ch;
        g_saved_band = band;
        fprintf(stderr, "open_ofdm: %s %d MHz (%s) is the channel to come back to\n", OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, ch_band_word(band));
    } else {
        if (fd >= 0) unlink(tmp);
        fprintf(stderr, "open_ofdm: the channel to come back to was not stored (%s)\n", strerror(errno));
    }
}

/* receive loop, at an UP/DOWN retune */
static void ch_notice_set(int ch) {
    __atomic_store_n(&g_notice_ch, ch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_notice_until, now_us() + CH_NOTICE_US, __ATOMIC_RELEASE);
    if (ch >= 0 && ch < OFDM_NUM_CH) {         /* shown 2 s by the HUD (no lower-case z in its font) */
        char t[32];
        ch_notice_text(t, sizeof t, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, " · ");
        for (char *c = t; *c; c++) if (*c == 'z') *c = 'Z';
        hud_toast(t);
    }
}

int ofdm_ch_notice(char *out, size_t n, const char *sep) {
    const uint64_t until = __atomic_load_n(&g_notice_until, __ATOMIC_ACQUIRE);
    const int ch = __atomic_load_n(&g_notice_ch, __ATOMIC_RELAXED);
    if (ch < 0 || ch >= OFDM_NUM_CH || now_us() >= until) return 0;
    ch_notice_text(out, n, OFDM_CH[ch].label, OFDM_CH[ch].freq_mhz, sep);
    return 1;
}
static int      g_diversity = 1;
static int      g_aspect = 0;      /* 0 = 16:9 fullscreen (1920x1080), 1 = native 1:1, 2 = as high, in the camera's shape */
static int      g_match = 0;       /* the panel at the camera's rate (genlock.h) */
static int      g_rows = 0;        /* which of the panel's timings at that rate: gl_timing_rows */
static int      g_match_first = 0; /* the panel before the pictures and the recorder (panel_first.h) */
static int      g_direct = 0;      /* rows go into the picture that is on the panel; 2: only at the camera's rate */
static int      g_ahead = 0;       /* us, genlock_t.ahead */
static int      g_trim = 0;        /* genlock_t.trim */
static int      g_panel90 = 0;     /* the panel at 90 Hz for 540p90 */
static int      g_early = 1;       /* hand pictures to the display before their last rows are written */
static int      g_lost = 0;        /* after a lost signal only a whole picture is shown (SIGNAL LOST itself: hud_warn.h) */
static int      g_ground = -1;     /* the craft's OSD: 1 disarmed, 0 not (any more), -1 it never said (genlock.h) */
static int      g_cells = 0;       /* the lossless recording may run (cells_rec.h) */
static int      g_c2d = 0;         /* strips for the 2D unit (c2d.h), 0: upscale.c */
static int      g_hide = 0;        /* draw blocks received badly softer (ofdm_blocks.h soft) */
static int      g_conceal = 0;     /* replace single broken blocks (ofdm_conceal.h) */
static int      g_div_changed = 0;
/* The receiver (ofdm_rx.h): OFDM_RX_* | RX_DC | RX_ANT_FAST | RX_LOOK_SHORT. Wanted by the settings; run_live changes over to it with a new tune */
#define RX_DC 4
#define RX_PAIR 8                  /* with v4: two sums from the radio, one per carrier; needs the other hook */
#define RX_ANT_FAST 16
#define RX_DSP 32                   /* shown, never wanted: the DSP engine runs, which has no choice of receivers */
#define RX_LOOK_SHORT 64             /* with v4: fewer symbols looked ahead */
#define LOOK_SHORT 11
#define RX_SHOW_US 12000000u
static int      g_rx_want = OFDM_RX_FLOWN;
static const ofdm_rx_t *g_rx = &OFDM_RX[OFDM_RX_V4];    /* the one whose frontend runs: changed only while none does */
static int rx_grades(void) { return g_rx == &OFDM_RX[OFDM_RX_V4]; }     /* its doubts are graded: blocks are mended */
/* what the receiver is to tell about each cell (ofdm_frontend_set_doubt) */
static int g_doubt_low = 0;   /* doubt_guard.h: v4's graded doubts are down to the sign while its equalizer cannot keep up */
static int graded_now(void) { return rx_grades() && !__atomic_load_n(&g_doubt_low, __ATOMIC_RELAXED); }
static int doubt_mode(void) {
    const int conceal = __atomic_load_n(&g_conceal, __ATOMIC_RELAXED);
    if (!conceal && !__atomic_load_n(&g_hide, __ATOMIC_RELAXED)) return 0;
    return graded_now() ? 3 : conceal && g_rx == &OFDM_RX_DSP ? 4 : 2;
}
/* (a picture begun before a change has the marks of before in its first rows: so one picture is hidden a little off) */
static int conceal_marks(void) { return graded_now() ? OFDM_CONCEAL_GRADED : g_rx == &OFDM_RX_DSP ? OFDM_CONCEAL_SYMBOLS : OFDM_CONCEAL_SIGNS; }
static int      g_rx_shown = -1;   /* what run_live runs; -1: nothing to show */
static uint64_t g_rx_until;        /* us: the HUD has it in place of the mode until then */

static int rx_wanted(const ofdm_settings_t *set) {
    return set->rx | (set->rx != OFDM_RX_FLOWN && set->dc_frame ? RX_DC : 0)
                   | (set->rx == OFDM_RX_V4 && set->pair && set->diversity ? RX_PAIR : 0)
                   | (set->rx == OFDM_RX_V4 && set->ant_fast ? RX_ANT_FAST : 0)
                   | (set->rx == OFDM_RX_V4 && set->look_short ? RX_LOOK_SHORT : 0);
}
static const char *rx_label(int rx) {
    if (rx == RX_DSP) return "DSP";
    static const char *const T[8] = { "FLOWN", "V3", "V4", "?", "?", "V3 + DC", "V4 + DC", "?" };
    return rx & RX_PAIR ? "V4 PER CARRIER" : T[rx & 7];
}
/* (short: the strip has room for four letters) The engine, as the menu names it: the receivers are E3T's details */
static const char *rx_hud_tag(int rx) { return rx == RX_DSP ? "DSP" : "E3T"; }
static const char *rx_engine(void) { return __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED) == RX_DSP ? "DSP" : "E3T"; }

static int hud_mode_id(const ofdm_mode_t *mode) {
    if (!mode || !mode->name) return 0;
    if (!strncmp(mode->name, "720", 3)) return 2;
    if (!strncmp(mode->name, "540", 3)) return 1;
    if (!strncmp(mode->name, "1080", 4)) return 3;
    return 0;
}

/* The panel at the camera's rate, see genlock.h. The picture's thread measures (always, for the log), this one sets. */
static struct {
    pthread_mutex_t mu;
    genlock_t g;
    uint64_t seen;                                             /* the last picture that could be shown so */
    int plain;                                                 /* pictures come, but as a whole (setting, mode) */
    int quit;
    int keep;                                                  /* this tune ends, but the next one is of the same channel */
    unsigned held;                                             /* so often the panel was not set again (GL_HELD) */
    uint64_t first;                                            /* this tune's first picture */
    int has_rate;                                              /* its mode's rate is known from before */
    panel_first_t pf;
    int rec;                                                   /* REC_* */
    rates_t rates;
} G = { .mu = PTHREAD_MUTEX_INITIALIZER };

static const char *hud_mode_tag(int id) {
    static const char *const T[4] = { "OFDM", "540P", "720P", "1080" };
    return T[id & 3];
}

static void hud_update_state(uint32_t peak, int gain_db, int ant, int locked, const ofdm_mode_t *mode,
                             double evm_db, int ch_idx) {
    const uint32_t pk = peak > 0xffffu ? 0xffffu : peak;
    int g = gain_db + 128;
    if (g < 0) g = 0;
    if (g > 255) g = 255;
    const uint64_t w = (uint64_t)pk
                     | ((uint64_t)(uint32_t)g << 16)
                     | ((uint64_t)((unsigned)ant & 3u) << 24)
                     | ((uint64_t)(locked ? 1u : 0u) << 26)
                     | ((uint64_t)(unsigned)hud_mode_id(mode) << 28);
    __atomic_store_n(&g_hud_evm10, (int)lrint(evm_db * 10.0), __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_ch_idx, ch_idx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hud_word, w, __ATOMIC_RELEASE);
}

#define HUD_MODE_US 4000000u
static int g_sig_lost;              /* no new picture for WARN_US: SIGNAL LOST, in the HUD with the warnings (panel_fn) */
static void hud_sample(hud_in_t *in) {
    const uint64_t w = __atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE);
    const uint32_t peak = (uint32_t)(w & 0xffffu);
    const int gain = (int)((w >> 16) & 0xffu) - 128;
    const unsigned ant = (unsigned)((w >> 24) & 3u);
    const int locked = (int)((w >> 26) & 1u);
    const int mode_id = (int)((w >> 28) & 3u);
    const int ch = __atomic_load_n(&g_hud_ch_idx, __ATOMIC_RELAXED);
    ch_remember(ch, locked);
    memset(in, 0, sizeof *in);
    const unsigned ants = __atomic_load_n(&g_hud_ants, __ATOMIC_RELAXED);
    in->ants = ants ? ants : 1u << ant;
    for (int a = 0; a < 4; a++) in->ant_pwr[a] = __atomic_load_n(&g_hud_ant_pwr[a], __ATOMIC_RELAXED);
    in->locked = locked;
    in->video = locked;
    in->signal_db = est_dbm(peak, gain);
    in->evm_db_x10 = __atomic_load_n(&g_hud_evm10, __ATOMIC_RELAXED);
    snprintf(in->channel, sizeof in->channel, "%s", ch >= 0 && ch < OFDM_NUM_CH ? OFDM_CH[ch].label : "--");
    snprintf(in->mode_tag, sizeof in->mode_tag, "%s", locked ? hud_mode_tag(mode_id) : "OFDM");
    in->armed = __atomic_load_n(&g_armed, __ATOMIC_RELAXED);
    in->rec_switch = __atomic_load_n(&g_hud_rec_sw, __ATOMIC_RELAXED);
    /* the engine, always; the picture's mode for a moment after each lock, when it is new to see (only this thread samples) */
    static uint64_t locked_at;
    const uint64_t now = now_us();
    if (!locked) locked_at = 0;
    else if (!locked_at) locked_at = now;
    const int rx = __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED);
    if (rx >= 0 && !(locked && mode_id && now - locked_at < HUD_MODE_US)) snprintf(in->mode_tag, sizeof in->mode_tag, "%s", rx_hud_tag(rx));
    in->lost = __atomic_load_n(&g_sig_lost, __ATOMIC_RELAXED);
    if (__atomic_load_n(&G.rec, __ATOMIC_RELAXED) == REC_WAITS) snprintf(in->mode_tag, sizeof in->mode_tag, "WAIT");     /* not recording yet */
}

static void on_hud_settings(const ofdm_settings_t *set) {
    __atomic_store_n(&g_show_osd, set->osd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_osd_font, set->osd_font, __ATOMIC_RELAXED);
    const int old = __atomic_exchange_n(&g_diversity, set->diversity, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, set->aspect, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, set->early, __ATOMIC_RELAXED);
    __atomic_store_n(&g_match, set->match, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rows, set->panel_rows, __ATOMIC_RELAXED);
    __atomic_store_n(&g_match_first, set->match_first, __ATOMIC_RELAXED);
    __atomic_store_n(&g_direct, set->direct, __ATOMIC_RELAXED);
    __atomic_store_n(&g_ahead, set->ahead, __ATOMIC_RELAXED);
    __atomic_store_n(&g_trim, set->trim, __ATOMIC_RELAXED);
    __atomic_store_n(&g_panel90, set->panel90, __ATOMIC_RELAXED);
    __atomic_store_n(&g_lost, set->lost, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide, set->hide, __ATOMIC_RELAXED);
    __atomic_store_n(&g_conceal, set->conceal, __ATOMIC_RELAXED);
    __atomic_store_n(&g_c2d, set->c2d, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set->rec_switch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cells, set->cells, __ATOMIC_RELAXED);
    if (old != set->diversity) __atomic_store_n(&g_div_changed, 1, __ATOMIC_RELAXED);
    if (set->read) __atomic_store_n(&g_rx_want, rx_wanted(set), __ATOMIC_RELAXED);  /* (a file not read is no wish to change) */
}

/* Caller must hold ctx->screen_mu. */
static void ensure_screen(live_ctx_t *ctx, int w, int h) {
    if (ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h) return;
    if (ctx->screen_ok) {
        if (screen_resize(w, h) == 0) {
            ctx->screen_w = w;
            ctx->screen_h = h;
        }
        return;
    }
    if (screen_open(w, h, screen_wait_cb) == 0) {
        ctx->screen_ok = 1;
        ctx->screen_w = w;
        ctx->screen_h = h;
    } else {
        ctx->screen_ok = 0;
    }
}

/* What the status page says while it waits for the picture */
#define HINT_PANEL   "Matching the screen to the camera..."
#define HINT_WHOLE   "Locked - waiting for the first whole picture..."
#define HINT_LOOKING "Looking for the VTX..."
static const char *hint_no_picture(char *out, size_t n, int freq_mhz) {
    snprintf(out, n, "No picture yet - check the VTX channel (%s), its power and that it is on", ofdm_ch_label(freq_mhz));
    return out;
}

/* The picture's mode for the status page: the one received, else the band's usual one */
static const char *status_mode(const live_ctx_t *ctx) {
    const uint64_t w = __atomic_load_n(&g_hud_word, __ATOMIC_ACQUIRE);
    static const char *const M[4] = { NULL, "540p60", "720p60", "1080p30" };
    const char *m = (w >> 26) & 1u ? M[(w >> 28) & 3u] : NULL;
    return m ? m : ctx->band == OFDM_BAND_NARROW ? "540p60" : "720p60";
}

/* Laid out like the OpenOFDM goggles' own menu: a dark status bar, a grey panel with cyan rules left and right, and its
 * scan page's white progress bar with a green fill (here: how far the receiver got, RADIO -> SIGNAL -> LOCK -> PICTURE).
 * Plain words for the pilot; the receiver's numbers only with the setting ui_mode = Advanced (hud_ui_advanced). */
static void draw_status_screen(live_ctx_t *ctx, const char *headline, hud_color_t tone,
                               const char *subline, const live_info_t *in) {
    pthread_mutex_lock(&ctx->screen_mu);
    if (!ctx->screen_ok) {
        const int dw = (ctx->band == OFDM_BAND_NARROW) ? 720 : 1280;
        const int dh = (ctx->band == OFDM_BAND_NARROW) ? 536 : 720;
        ensure_screen(ctx, dw, dh);
    }
    if (!ctx->screen_ok) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    screen_buf_t *b = screen_get();
    if (!b) { pthread_mutex_unlock(&ctx->screen_mu); return; }
    const int W = ctx->screen_w, H = ctx->screen_h, S = b->stride;
    uint8_t *Y = b->y, *UV = b->uv;
    const int ch = ofdm_ch_index(ctx->freq_mhz);
    const char *label = ch < 0 ? "CH" : OFDM_CH[ch].label;
    const int px = 24, pw = W - 2 * px, ix = px + 30, iw = pw - 60;
    char t[160];

    hud_fill(Y, UV, W, H, S, 0, 0, W, H, HUD_BG);

    /* status bar: what runs, in the menu's words */
    hud_fill(Y, UV, W, H, S, 0, 0, W, 40, HUD_BAR);
    hud_text(Y, W, H, S, 14, 10, 3, "OPENOFDM", 235);
    snprintf(t, sizeof t, "%s | %s | %s", rx_engine(), status_mode(ctx), ctx->band == OFDM_BAND_NARROW ? "narrow" : "wide");
    hud_text(Y, W, H, S, 184, 13, 2, t, 235);
    const int adv = hud_ui_advanced(), rx = __atomic_load_n(&g_rx_shown, __ATOMIC_RELAXED);
    if (adv && rx >= 0 && rx != RX_DSP) {
        snprintf(t, sizeof t, "RX %s", rx_label(rx));
        hud_text(Y, W, H, S, W - 14 - hud_text_w(t, 2), 13, 2, t, 150);
    }

    /* panel and its cyan accent rules */
    hud_fill(Y, UV, W, H, S, px, 40, pw, H - 40, HUD_PANEL);
    hud_fill(Y, UV, W, H, S, px, 40, 2, H - 40, HUD_CYAN);
    hud_fill(Y, UV, W, H, S, px + pw - 2, 40, 2, H - 40, HUD_CYAN);

    /* the channel and its frequency */
    hud_text(Y, W, H, S, ix, 66, 8, label, 235);
    snprintf(t, sizeof t, "%d MHz", ctx->freq_mhz);
    hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 74, 3, t, 235);
    if (ch >= 0) hud_text(Y, W, H, S, ix + hud_text_w(label, 8) + 28, 108, 2, OFDM_CH[ch].band, 150);

    /* the progress bar, then the headline and what to do */
    int steps = 0;
    const int dbm = in ? est_dbm(in->peak, in->gain_db) : -200;
    if (in) steps = in->video ? 4 : in->locked ? 3 : in->sync ? 2 : hud_signal_bars(dbm) ? 1 : 0;
    hud_fill(Y, UV, W, H, S, ix, 150, iw, 20, HUD_WHITE);
    if (steps) hud_fill(Y, UV, W, H, S, ix, 150, iw * steps / 4, 20, steps == 4 ? HUD_GREEN : HUD_DGREEN);
    static const char *const names[4] = { "RADIO", "SIGNAL", "LOCK", "PICTURE" };
    for (int i = 0; i < 4; i++) {
        const int sx = ix + iw * (i + 1) / 4;
        hud_text(Y, W, H, S, sx - hud_text_w(names[i], 2) - 6, 180, 2, names[i], i < steps ? 235 : 90);
    }
    hud_text_c(Y, UV, W, H, S, ix, 222, 3, headline, tone);
    if (subline) {
        /* one line of the panel's width, then the rest on a second one, broken at a space */
        const int cols = iw / 12;
        int n = (int)strlen(subline);
        if (n > cols) {
            int cut = cols;
            while (cut > cols / 2 && subline[cut] != ' ') cut--;
            if (subline[cut] != ' ') cut = cols;
            snprintf(t, sizeof t, "%.*s", cut, subline);
            hud_text(Y, W, H, S, ix, 260, 2, t, 235);
            subline += cut + (subline[cut] == ' ');
        }
        hud_text(Y, W, H, S, ix, n > cols ? 282 : 260, 2, subline, 235);
    }

    if (in) {
        /* signal: the goggles' bars, and a word for them */
        const int lvl = hud_signal_bars(dbm);
        hud_text(Y, W, H, S, ix, 318, 2, "SIGNAL", 150);
        for (int i = 0; i < 5; i++) {
            const int bh = 10 + i * 7;
            hud_fill(Y, UV, W, H, S, ix + 100 + i * 14, 340 - bh, 9, bh, i < lvl ? HUD_GREEN : HUD_LINE);
        }
        hud_text(Y, W, H, S, ix + 190, 318, 2, hud_signal_word(dbm), 235);

        if (adv) {
            if (in->locked) snprintf(t, sizeof t, "%d dBm   GAIN %d dB   EVM %.1f dB   CP %.2f", dbm, in->gain_db, in->evm_db, in->cp);
            else snprintf(t, sizeof t, "%d dBm   GAIN %d dB   CP %.2f", dbm, in->gain_db, in->cp);
            hud_text(Y, W, H, S, ix, 364, 2, t, 150);
        }
    }

    /* the key line, at the panel's foot */
    hud_fill(Y, UV, W, H, S, ix, H - 58, iw, 2, HUD_LINE);
    hud_text(Y, W, H, S, ix, H - 40, 2, "UP/DOWN channel   BACK exit", 150);
    screen_push(b);
    pthread_mutex_unlock(&ctx->screen_mu);
}

/* The flight controller's OSD (MSP DisplayPort) in the 5x7 font: letters, digits and the few signs it has;
 * Betaflight's own symbols (arrows, battery, ...) are left out, unless its own font is asked for (osd_font.h). */
static int osd_shows(uint16_t v) {
    return (v >= '0' && v <= '9') || (v >= 'A' && v <= 'Z') || (v && v < 128 && strchr(".:-/%()+=", (int)v));
}

/* Only rows top..top+n of a w x h picture, y = the first of them; y NULL: is there anything to draw?
 * cached: y is ordinary memory. osd_text_rim() reads what it draws on, which the screen's own memory is too slow for. */
static int draw_osd_rows(uint8_t *y, int stride, int w, int h, const ofdm_osd_t *o, int top, int n, int cached) {
    static __thread osd_text_t table;
    static osd_font_t font;
    static pthread_mutex_t font_mu = PTHREAD_MUTEX_INITIALIZER;
    if (o->cols <= 0 || o->rows <= 0) return 0;
    const int cw = w / o->cols, chh = h / o->rows, bf = __atomic_load_n(&g_osd_font, __ATOMIC_RELAXED);
    int scale = cw / 6 < chh / 8 ? cw / 6 : chh / 8;
    if (scale < 1) scale = 1;
    for (int r = 0; r < o->rows && r < OFDM_OSD_ROWS; r++) {
        const int y0 = r * chh + (chh - 7 * scale) / 2 - top, cell = r * chh - top;
        if (bf ? cell + chh <= 0 || cell >= n : y0 + 7 * scale + 1 <= 0 || y0 - 1 >= n) continue;
        for (int c = 0; c < o->cols && c < OFDM_OSD_COLS; c++) {
            const uint16_t v = o->cell[r][c];
            const int own = bf == OSD_FONT_ALL || (bf && !osd_shows(v));
            if (!v || !(own ? osd_font_shows(v) : osd_shows(v)) || (c && __atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED) && rec_switch_at(o, r, c - 1))) continue;
            if (!y) return 1;
            if (own) { osd_font_draw(&font, &font_mu, y, w, n, stride, c * cw, cell, cw, chh, v); continue; }
            const char s[2] = { (char)v, 0 };
            const int x0 = c * cw + (cw - 5 * scale) / 2;
            if (cached) osd_text_rim(&table, y, w, n, stride, x0, y0, scale, s[0], 235);
            else hud_text_rim(y, w, n, stride, x0, y0, scale, s, 235);
        }
    }
    return 0;
}

/* Picture decoding on its own threads, see picstream.h */
typedef struct {
    pic_stream_t  ps;
    live_ctx_t   *lctx;
    pthread_mutex_t mu;                                        /* the counters below, since the last log line */
    uint32_t      n_pic, us_tail, us_tail_max, us_push, us_cpu, n_early, n_late, n_sync;
    int64_t       us_sync;                                     /* whole picture received -> the sync that shows it */
    uint32_t      n_row, us_row, us_row_max;                   /* a row of cells here -> drawn */
    uint32_t      n_came, us_came, us_shown, us_shown_max;     /* the USB block that a picture begins with came in -> the picture's
                                                                * beginning was found, -> that sync: with both engines the same */
    uint32_t      hidden, coloured, hid_was, col_was;          /* ofdm_conceal_t's, and as last logged */
    uint32_t      turn, looked, odd;                           /* on_live_row: pictures; luma blocks looked at, coded impossibly */
} pic_worker_t;

static void first_in_line(int prio);

/* Debugging: while shot.req exists, the next picture is written as it goes to the panel (NV12, w x h in the name). */
#define SHOT_DIR "/data/tinkerglass/run/open_ofdm/"
static int g_shot = 0;

static void shot_write(const screen_buf_t *b, int w, int h) {
    char path[96];
    snprintf(path, sizeof path, SHOT_DIR "shot_%dx%d.nv12", w, h);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    for (int y = 0; y < h; y++) fwrite(b->y + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    for (int y = 0; y < h / 2; y++) fwrite(b->uv + (size_t)y * (size_t)b->stride, 1, (size_t)w, f);
    fclose(f);
}

static void finish_picture(live_ctx_t *ctx, screen_buf_t *b, const ofdm_mode_t *mode,
                           const ofdm_osd_t *osd) {
    if (osd && __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED))     /* NULL: it is in the picture already */
        draw_osd_rows(b->y, b->stride, mode->w, mode->h, osd, 0, mode->h, 0);
    if (mode && __atomic_exchange_n(&g_shot, 0, __ATOMIC_RELAXED)) shot_write(b, mode->w, mode->h);
    pthread_mutex_lock(&ctx->screen_mu);
    screen_push(b);
    __atomic_fetch_add(&ctx->shown_frames, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&ctx->last_frame_us, now_us(), __ATOMIC_RELEASE);
    pthread_mutex_unlock(&ctx->screen_mu);
}

static void pin_core(int core) {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 4) return;
    cpu_set_t cs;
    CPU_ZERO(&cs);
    if (core >= 0 && core < n) {
        CPU_SET(core, &cs);
    } else {
        for (long c = 0; c < n && c < CPU_SETSIZE; c++) CPU_SET((int)c, &cs);
    }
    sched_setaffinity(0, sizeof cs, &cs);
}

/* The picture on the panel, if it has this size; NULL: none yet, one has to be handed over first */
static screen_buf_t *pic_front(live_ctx_t *ctx, int w, int h) {
    pthread_mutex_lock(&ctx->screen_mu);
    screen_buf_t *b = ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h ? screen_front() : NULL;
    pthread_mutex_unlock(&ctx->screen_mu);
    return b;
}

static screen_buf_t *pic_screen(live_ctx_t *ctx, int w, int h) {
    screen_buf_t *b = NULL;
    for (int i = 0; i < 8 && !b; i++) {                        /* all in use: one comes back with the next refresh */
        if (i) usleep(500);
        pthread_mutex_lock(&ctx->screen_mu);
        ensure_screen(ctx, w, h);
        const int ok = ctx->screen_ok && ctx->screen_w == w && ctx->screen_h == h;
        if (ok) b = screen_get();
        pthread_mutex_unlock(&ctx->screen_mu);
        if (!ok) break;
    }
    return b;
}

#define WARN_US 300000u             /* us without anything new on the panel: the signal is lost (warn_lost) */

/* The OSD as of the last picture: this one's is complete only at its end */
typedef struct { ofdm_osd_t osd; int w, h, on, cached; } pic_osd_t;

static int pic_osd_rows(void *ctx, uint8_t *y, int stride, int top, int n) {
    const pic_osd_t *o = (const pic_osd_t *)ctx;
    return o->on ? draw_osd_rows(y, stride, o->w, o->h, &o->osd, top, n, o->cached) : 0;
}

static const char *run_path(char *out, size_t n, const char *name) {
    const char *d = getenv("TG_RUN_DIR");
    snprintf(out, n, "%s/%s", d && *d ? d : "/tmp", name);
    return out;
}

static const char *rates_path(char *out, size_t n) {
    const char *d = getenv("TG_DATA_DIR");
    if (d && *d) snprintf(out, n, "%s/camera-rates.txt", d); else *out = 0;
    return out;
}

/* Caller holds G.mu. The rate is known from before, so the panel can be set soon after the first pictures */
static int panel_soon(uint64_t now) {
    return __atomic_load_n(&g_match, __ATOMIC_RELAXED) && __atomic_load_n(&g_match_first, __ATOMIC_RELAXED) && (G.g.known || G.has_rate) &&
           !G.g.set && !G.g.off && !G.plain && G.first && now - G.first < PF_SOON && __atomic_load_n(&g_ground, __ATOMIC_RELAXED) != 0;
}

static int panel_hides(void) {
    const uint64_t now = now_us();
    pthread_mutex_lock(&G.mu);
    const int r = pf_hide(&G.pf, panel_soon(now), __atomic_load_n(&g_ground, __ATOMIC_RELAXED), G.first, now);
    pthread_mutex_unlock(&G.mu);
    return r;
}

/* As the Analog mod's pace_now(), from where the times come (screen.h) */
#define PANEL_STARTS 6
#define PANEL_SYNCS  7
static void panel_set(void) {
    double t[PANEL_SYNCS], missed = 0.0, first = 0.0;
    int ok = 0, tries = 0, fast = 0, took = 1;
    char all[80] = "";
    pthread_mutex_lock(&G.mu);
    gl_take(&G.g);
    const int h = G.g.h, v = G.g.v;
    const double at = gl_sync(&G.g), ppm = gl_ppm(&G.g), T = h * (double)v / BEAM_PIXELS;
    pthread_mutex_unlock(&G.mu);
    do {
        int h0, v0;
        if (screen_timing(&h0, &v0) < 0) { h0 = SCREEN_H100; v0 = SCREEN_V100; }
        const double was = h0 * (double)v0 / BEAM_PIXELS;
        const double after = fast ? SCREEN_START_FAST : h == h0 && v == v0 ? SCREEN_START : screen_is_ours() ? SCREEN_START_NEW : SCREEN_START_100;
        const double takes = was + after;
        ok = screen_stop(h, v) == 0;
        const double soon = (double)now_us() + 300.0 + takes, start = at + ceil((soon - at) / T) * T - takes;
        for (double d; (d = start - (double)now_us()) > 0.0;) if (d > 200.0) usleep((useconds_t)(d - 100.0));
        ok = screen_start() == 0 && ok;
        int n = 0;
        screen_vsync();                                        /* the first one is not always one */
        for (int i = 0; ok && i < 2 * PANEL_SYNCS && n < PANEL_SYNCS; i++) if (screen_vsync() == 0) t[n++] = (double)now_us();
        ok = ok && n == PANEL_SYNCS;
        if (ok && !tries) took = beam_took(t, n, T, was);
        for (int i = 0; ok && i < n; i++) { const double e = fmod(t[i] - at, T); t[i] = e < -T / 2 ? e + T : e > T / 2 ? e - T : e; }
        if (ok) { gl_sort(t, n); missed = t[n / 2]; }
        if (!tries) first = missed;
        snprintf(all + strlen(all), sizeof all - strlen(all), " %.1f", missed / 1e3);
        const double e = fmod(after + missed - SCREEN_START_FAST, T);       /* the next start is rather of the same kind */
        fast = fabs(e) < 300.0 || T - fabs(e) < 300.0;
    } while (++tries < PANEL_STARTS && ok && took && !__atomic_load_n(&G.quit, __ATOMIC_RELAXED) && (missed < -400.0 || (missed > 900.0 && (tries < 2 || missed > 2500.0))));
    screen_rhythm(ok ? T : 0.0);
    if (!ok || !took) screen_own_rate();
    pthread_mutex_lock(&G.mu);
    if (took) gl_done(&G.g, ok);
    else { gl_refused(&G.g); pf_refused(&G.pf, now_us()); }
    pthread_mutex_unlock(&G.mu);
    if (!took) { fprintf(stderr, "open_ofdm: panel keeps its 100 Hz, it did not take %dx%d (recorder %d)\n", h, v, G.rec); return; }
    fprintf(stderr, "open_ofdm: panel %dx%d, %.3f Hz, after %d tries, off by %.1f ms (at first %.1f), camera %.1f ppm%s, tries%s\n", h, v, 1e6 / T,
            tries, missed / 1e3, first / 1e3, ppm, ok ? "" : ", failed", all);
}

/* The camera's rate, for the next time */
static void rate_save(int last) {
    static uint64_t at;
    static double was = 1e9;
    char path[300], text[400] = "";
    const uint64_t now = now_us();
    pthread_mutex_lock(&G.mu);
    const double ppm = gl_ppm(&G.g);
    if (G.g.m >= GL_FIRST && (last || !at || now - at > 60000000u) && fabs(ppm - was) > 1.0) {
        at = now; was = ppm;
        rate_put(&G.rates, G.g.T0, ppm);
        rates_text(&G.rates, text, sizeof text);
    }
    pthread_mutex_unlock(&G.mu);
    if (!text[0] || !rates_path(path, sizeof path)[0]) return;
    if (!later(LATER_RATES, path, text)) later_write(path, text, 0);
}

static void *panel_fn(void *arg) {
    live_ctx_t *ctx = (live_ctx_t *)arg;
    pin_core(-1);
    first_in_line(7);                                          /* nearly always asleep */
    uint64_t watched = 0;
    char panel_file[300], rec_file[300];
    run_path(panel_file, sizeof panel_file, PANEL_FILE); run_path(rec_file, sizeof rec_file, RECORDER_FILE);
    int told = screen_refresh() > 14000 ? PANEL_SLOW : PANEL_FREE;
    word_write(panel_file, told);
    int was_direct = __atomic_load_n(&g_direct, __ATOMIC_RELAXED);
    for (;;) {
        usleep(50000);
        const uint64_t last = __atomic_load_n(&ctx->last_frame_us, __ATOMIC_ACQUIRE), now = now_us();
        /* told by the HUD's warnings, over the picture: nothing is drawn into it here */
        __atomic_store_n(&g_sig_lost, last && now > last + WARN_US, __ATOMIC_RELAXED);
        const int ours = screen_is_ours(), want = __atomic_load_n(&g_match, __ATOMIC_RELAXED);
        const int direct = __atomic_load_n(&g_direct, __ATOMIC_RELAXED);
        beam_t bm;
        screen_beam(&bm);
        if (direct == 1 || (direct && ours && bm.own > 0.0)) { /* nothing is handed over that would tell the rhythm */
            screen_tick();
            screen_beam(&bm);
        }
        int say;
        const int rec = want || ours ? word_read(rec_file) : REC_OFF;
        pthread_mutex_lock(&G.mu);
        const int quit = G.quit, shows = now - G.seen < 1000000u;
        G.g.trim = __atomic_load_n(&g_trim, __ATOMIC_RELAXED) && rec != REC_RUNS;      /* no recording is stopped for that */
        if (now - watched >= 1000000u && shows) { watched = now; gl_watch(&G.g, &bm); }
        const int other = direct != was_direct;                /* wants another moment of the sync: learn it anew, from 100 Hz */
        was_direct = direct;
        if (other) gl_camera(&G.g, G.g.T0);
        if (other || !want) { G.g.set = G.g.sets = G.g.off = 0; G.g.came = (double)now; G.g.lost = GL_LOST; }      /* from the start */
        if (G.g.set && ours && bm.own <= 0.0 && bm.steady >= BEAM_STEADY) {     /* it went back to its 100 Hz by itself */
            gl_refused(&G.g); pf_refused(&G.pf, now);
            fprintf(stderr, "open_ofdm: panel runs at 100 Hz, not as it was set (recorder %d)\n", rec);
        }
        if (other || !want) memset(&G.pf, 0, sizeof G.pf);
        G.rec = rec;
        const int ground = __atomic_load_n(&g_ground, __ATOMIC_RELAXED), runs_so = ours && bm.own > 0.0;
        const int act = want && !other && !G.plain ? gl_panel(&G.g, &bm, runs_so, ground, (double)now) : GL_LEAVE;
        G.held += act == GL_HELD;
        if (G.plain) G.g.set = 0;
        const int due = pf_step(&G.pf, __atomic_load_n(&g_match_first, __ATOMIC_RELAXED), act == GL_SET && shows && !quit, shows && !quit && panel_soon(now), rec, ground, now, &say);
        /* while the recorder runs the panel would not take that either */
        const int back = ours && (rec != REC_RUNS || quit) && ((ground == 1 && !runs_so && bm.steady >= BEAM_STEADY) || (quit && !G.keep) || !want || other || G.plain || act == GL_OWN);
        pthread_mutex_unlock(&G.mu);
        if (say == PANEL_FREE && screen_refresh() > 14000) say = PANEL_SLOW;   /* a recording then gets all 60 (record.c) */
        if (say != told) { told = say; word_write(panel_file, say); }
        rate_save(quit);
        /* said first, then looked: a recording that began in between is not missed */
        if (due && word_read(rec_file) != REC_RUNS) panel_set();
        else if (back) {
            /* The recorder would keep the panel as it is: it stops first, and the UI does not start it again without a viewer */
            if (quit && g_stop && rec == REC_RUNS && __atomic_load_n(&g_match_first, __ATOMIC_RELAXED)) {
                word_write(panel_file, PANEL_PAUSE);
                for (int i = 0; i < 30 && word_read(rec_file) == REC_RUNS; i++) usleep(50000);
            }
            if (screen_own_rate() == 0) fprintf(stderr, "open_ofdm: panel back to 100 Hz\n");
        }
        if (quit) return NULL;
    }
}

/* What a refresh of the panel has to last for this mode: at 30 pictures a second (1080p30) each stays for two */
static double mode_cycle_us(const ofdm_mode_t *m) { return ofdm_mode_cycle(m) * (OFDM_T * 1.0) / ofdm_band_msps(m->band) / m->long_every; }
static int panel_every(const ofdm_mode_t *m) { return mode_cycle_us(m) > 30000.0 ? 2 : 1; }
static double panel_cycle_us(const ofdm_mode_t *m) { return mode_cycle_us(m) / panel_every(m); }

/* A whole picture was decoded; need: the earliest sync it could have been shown at */
static void panel_measure(const ofdm_mode_t *m, uint64_t t_begin, double need, int direct, double in) {
    const double T0 = panel_cycle_us(m);
    pthread_mutex_lock(&G.mu);
    G.plain = T0 < 16000.0 || T0 > 17400.0;                    /* 60 Hz is what the panel is known to do */
    if (T0 > 11000.0 && T0 < 11300.0 && __atomic_load_n(&g_panel90, __ATOMIC_RELAXED)) G.plain = 0;    /* between that and its own 100 */
    if (G.plain) { pthread_mutex_unlock(&G.mu); return; }
    const int other = T0 != G.g.T0;
    G.g.ahead = __atomic_load_n(&g_ahead, __ATOMIC_RELAXED);
    G.g.in = in; G.g.direct = direct;
    double ppm;
    G.g.every = panel_every(m);
    gl_begin(&G.g, T0, (double)t_begin);
    if (other && rate_get(&G.rates, T0, &ppm)) gl_rate(&G.g, ppm);
    gl_need(&G.g, need);
    /* the other choice is for pictures that are handed over (not `direct`), one a refresh */
    const int rows = __atomic_load_n(&g_rows, __ATOMIC_RELAXED) && G.g.every == 1 && !__atomic_load_n(&g_direct, __ATOMIC_RELAXED);
    if (!G.g.set || G.g.due) (rows ? gl_timing_rows : gl_timing)(gl_period(&G.g) * gl_slower(&G.g), in, &G.g.h, &G.g.v);
    G.seen = now_us();
    pthread_mutex_unlock(&G.mu);
}

/* Hands the picture over as soon as the panel cannot catch up with the rows still to be written */
typedef struct {
    live_ctx_t   *ctx;
    screen_buf_t *b;
    int           on, rows, lh, row_us, pushed;
    int           strip_us;                                    /* the rows come in strips: the last one's first row is there so much later than it would be */
    uint64_t      sync;                                        /* with pushed: when the panel starts to read it */
    double        row, need;                                   /* genlock.h: a row of the panel at the camera's rate, us */
    double        panel;                                       /* the same of the panel as it runs, 0: its 100 Hz (gl_runs) */
    int           own;                                         /* it runs at that rate */
    int           slow;                                        /* the rows come slower than the panel reads them */
    double        from;                                        /* with both: no refresh before this one (gl_not_before) */
    int           direct;                                      /* b is the picture on the panel */
    int           whole;                                       /* only once it is complete */
    int           hidden;                                      /* not at all: the panel is set first (panel_first.h) */
    const pic_slot_t *s;
    uint32_t      n_row, us_row, us_row_max;                   /* this picture's, see pic_worker_t */
    int           into;                                        /* this one does not, but the next ones will go into the shown one */
} pic_early_t;

static void pic_row_done(void *vctx, int row) {
    pic_early_t *e = (pic_early_t *)vctx;
    if (!e->on) return;
    if (e->pushed) screen_rows(e->b, row * e->lh, (row + 1) * e->lh);
    const uint64_t now = now_us();
    if (e->s && (size_t)row < sizeof e->s->t_row / sizeof e->s->t_row[0] && (int)(__atomic_load_n(&e->s->word, __ATOMIC_RELAXED) & 0xffffu) > row) {
        const uint32_t us = (uint32_t)now - e->s->t_row[row];
        e->n_row++; e->us_row += us;
        if (us > e->us_row_max) e->us_row_max = us;
    }
    if (e->direct) __atomic_store_n(&e->ctx->last_frame_us, now, __ATOMIC_RELEASE);        /* seen, whatever becomes of the rest */
    const double need = e->direct || e->into ? gl_row_direct(row, e->lh, e->row, (double)now) : gl_row(row, e->lh, e->row, (double)now);
    if (need > e->need) e->need = need;
    if (e->direct && !row) {                                   /* the refresh that comes by next (usb2sync in the log) */
        beam_t b;
        screen_beam(&b);
        e->sync = beam_sync(&b, now, -(int)(GL_BLANK * (e->panel > 0.0 ? e->panel : 8.986)));
    }
    if (e->pushed || e->whole || e->hidden) return;
    beam_t bm;
    screen_beam(&bm);
    /* at the camera's rate the panel never catches up with the rows, wherever its sync is */
    if (bm.own > 0.0 && e->slow && e->own) { if ((double)beam_sync(&bm, now, 0) < e->from) return; }
    else if ((bm.own <= 0.0 || e->slow) && !beam_go(&bm, now, now + (uint64_t)((e->rows - 1 - row) * e->row_us + e->strip_us))) return;
    e->sync = beam_next(&bm, now);
    e->pushed = 1;
    finish_picture(e->ctx, e->b, NULL, NULL);
}

/* The 2D unit for pic_job_strips(). What it writes into is always the display's own buffer */
typedef struct { screen_buf_t *b; } pic_c2d_t;
static int pic_c2d_run(void *vctx, int w, int from, int to, int dw, int d0, int d1) {
    return c2d_strip(screen_frame(((pic_c2d_t *)vctx)->b), w, from, to, dw, d0, d1, C2D_WAIT_US);
}

static void *pic_worker_fn(void *arg) {
    pic_worker_t *w = (pic_worker_t *)arg;
    pin_core(-1);                                           /* any core, whatever the caller was pinned to */
    /* As the analog mod's scaler: ahead of the goggles' ordinary programs, below the radio and decoder threads (5..10).
     * It takes ~10 ms of one core per 16.7 ms picture and sleeps between rows, so it needs no second thread then. */
    first_in_line(4);
    struct sched_param sp;
    int pol = SCHED_OTHER;
    pthread_getschedparam(pthread_self(), &pol, &sp);
    if (pol != SCHED_FIFO) fprintf(stderr, "open_ofdm: picture thread is not real-time, using two\n");
    const int sc_stride = (OFDM_MAX_W + 255) & ~255;        /* sizes that do not stretch in bands go through here */
    uint8_t *sc_y = NULL, *sc_uv = NULL;
    screen_buf_t hid = { 0 };                               /* for pictures that are not shown (panel_first.h) */
    pic_job_t job;
    pic_job_start(&job, pol != SCHED_FIFO);
    static pic_osd_t po;
    memset(&po, 0, sizeof po);
    job.over = pic_osd_rows;
    job.over_ctx = &po;
    pic_early_t early = { .ctx = w->lctx };
    job.row_done = pic_row_done;
    job.row_ctx = &early;
    ofdm_hide_t hide;
    const int can_hide = ofdm_hide_init(&hide) == 0;
    hide.soft = 1;
    ofdm_conceal_t conceal;
    const int can_conceal = ofdm_conceal_init(&conceal) == 0;
    pic_c2d_t hw_ctx = { NULL };
    pic_hw_t hw = { .strips = __atomic_load_n(&g_c2d, __ATOMIC_RELAXED), .run = pic_c2d_run, .ctx = &hw_ctx };
    if (hw.strips) {                                        /* (the screen is open by now, so its memory device is) */
        pthread_mutex_lock(&w->lctx->screen_mu);
        if (!w->lctx->screen_ok || c2d_open(screen_ion(), OFDM_MAX_W, OFDM_MAX_H) < 0) hw.strips = 0;
        else hw.y = c2d_source(&hw.uv, &hw.stride);
        pthread_mutex_unlock(&w->lctx->screen_mu);
    }

    pthread_t panel_th;
    pthread_mutex_lock(&G.mu);
    if (!G.keep) {                                             /* else the camera is expected where it was */
        char path[300];
        memset(&G.g, 0, sizeof G.g); memset(&G.pf, 0, sizeof G.pf);
        G.held = 0; G.first = 0; G.has_rate = 0;
        rates_read(&G.rates, rates_path(path, sizeof path));
    }
    G.quit = G.plain = G.keep = 0; G.seen = 0;
    pthread_mutex_unlock(&G.mu);
    const int panel_on = pthread_create(&panel_th, NULL, panel_fn, w->lctx) == 0;
    int wide = 1;                                           /* the camera's shape as last known */

    pic_slot_t *s;
    while ((s = ps_claim(&w->ps)) != NULL) {
        const ofdm_mode_t *mode = s->mode;
        const int aspect = __atomic_load_n(&g_aspect, __ATOMIC_RELAXED);
        const int shape = ofdm_mode_wide(mode, po.osd.have_status ? po.osd.status[11] : 0);
        if (shape >= 0) wide = shape;
        int fill = aspect != 1 ? 1 : 0;
        const int bands = !fill || bands_ok(mode);
        if (!bands && !sc_y) {
            sc_y  = (uint8_t *)malloc((size_t)sc_stride * (size_t)OFDM_MAX_H);
            sc_uv = (uint8_t *)malloc((size_t)sc_stride * (size_t)(OFDM_MAX_H / 2));
            if (!sc_y || !sc_uv) { free(sc_y); free(sc_uv); sc_y = sc_uv = NULL; }
        }
        if (!bands && !sc_y) fill = 0;
        ofdm_mode_t shown_mode = *mode;                     /* what is on the panel: mode, or mode stretched to 16:9 */
        if (fill) {
            shown_mode.w = fill = aspect == 2 && !wide ? 1440 : 1920;
            shown_mode.h = bands ? band_lines(mode) * mode->rows : 1080;
        }

        int ok = 0;
        uint32_t cpu = 0;
        screen_buf_t *cur = NULL;
        if (ps_wait(s, 0)) {                                /* no screen for a beginning that turns out to be nothing */
            early.on = fill && __atomic_load_n(&g_early, __ATOMIC_RELAXED) && !__atomic_load_n(&g_shot, __ATOMIC_RELAXED);
            /* without a signal the noise begins pictures too, over the warning: the first one after it has to be whole */
            const uint64_t last = __atomic_load_n(&w->lctx->last_frame_us, __ATOMIC_ACQUIRE);
            double ppm;
            pthread_mutex_lock(&G.mu);
            if (!G.first) { G.first = now_us(); G.has_rate = rate_get(&G.rates, panel_cycle_us(mode), &ppm); }
            pthread_mutex_unlock(&G.mu);
            early.hidden = early.on && panel_hides();
            if (early.hidden && !hid.y) {                   /* none of the display's: the status page stays as it is */
                hid.stride = 2048;
                hid.y = (uint8_t *)malloc(2048u * 1080u * 3u / 2u);
                hid.uv = hid.y ? hid.y + 2048u * 1080u : NULL;
                early.hidden = hid.y != NULL;
            }
            const int into = bands && !job.have_helper && mode->frame <= 600 &&        /* not at 30 a second: it tears */
                             __atomic_load_n(&g_direct, __ATOMIC_RELAXED);
            early.whole = !early.hidden && __atomic_load_n(&g_lost, __ATOMIC_RELAXED) && now_us() > last + WARN_US;
            beam_t runs;
            screen_beam(&runs);
            /* 2: at the panel's own 100 Hz it would tear all the time, so the pictures are handed over until it is set */
            const int direct = !early.whole && !early.hidden && early.on && into &&
                               (__atomic_load_n(&g_direct, __ATOMIC_RELAXED) == 1 || runs.own > 0.0);
            cur = direct ? pic_front(w->lctx, shown_mode.w, shown_mode.h) : NULL;
            early.direct = cur != NULL;
            early.into = into && !early.direct;
            if (early.hidden) cur = &hid;
            if (!cur) cur = pic_screen(w->lctx, shown_mode.w, shown_mode.h);
            po.w = shown_mode.w; po.h = shown_mode.h;
            po.on = __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED);
            po.cached = fill;                               /* stretched rows with OSD are put together in pic_job_rows() first */
            early.b = cur;
            early.pushed = early.direct;
            early.sync = 0;
            early.need = -1e18;
            early.s = s; early.n_row = early.us_row = early.us_row_max = 0;
            pthread_mutex_lock(&G.mu);
            early.row = G.g.h ? gl_next(&G.g) : 14.6;
            early.panel = gl_runs(&G.g, &runs);
            early.own = runs.own > 0.0 && G.g.req > 0.0;       /* (a new camera: where its pictures begin is not known yet) */
            early.from = gl_not_before(&G.g, (double)s->t_begin);
            pthread_mutex_unlock(&G.mu);
            early.rows = mode->rows;
            early.lh = band_lines(mode);
            early.slow = mode->frame > 600;
            early.row_us = (mode->frame - mode->picture_from) * (mode->band == OFDM_BAND_WIDE ? 40 : 63) / mode->rows + 1;
            job.hide = can_hide && __atomic_load_n(&g_hide, __ATOMIC_RELAXED) ? &hide : NULL;
            hide.graded = graded_now();
            if (!job.hide) hide.units = 0;                  /* turned on again: nothing remembered from before */
            job.conceal = can_conceal && __atomic_load_n(&g_conceal, __ATOMIC_RELAXED) ? &conceal : NULL;
            job.marks = conceal_marks();
            conceal.whole_rows = __atomic_load_n(&g_conceal, __ATOMIC_RELAXED) == 2;
            hw_ctx.b = cur;
            job.hw = hw.strips && c2d_ok() && cur && cur != &hid && !early.direct && bands && fill ? &hw : NULL;
            /* the panel reads the last strip from its top, and the unit needs its time: more than a strip's is not allowed for */
            early.strip_us = job.hw ? (int)((double)(mode->rows / hw.strips + 1) * early.lh * (early.panel > 0.0 ? early.panel : 8.986)) + 1000 : 0;
            if (cur && (bands || !fill)) {
                ok = pic_job_run(&job, s, cur->y, cur->uv, cur->stride, fill);
                cpu = __atomic_load_n(&job.cpu_us, __ATOMIC_RELAXED);
            } else if (cur && (ps_wait(s, 0xffff) & PS_DONE)) {
                ofdm_decode_frame_nv12(mode, s->cells, s->n_cells, sc_y, sc_uv, sc_stride);
                nv12_upscale(sc_y, sc_uv, sc_stride, mode->w, mode->h, cur->y, cur->uv, cur->stride, shown_mode.w, 1080);
                ok = 1;
            }
        }
        if (ok) {
            const uint64_t t_end = s->t_done, t_drawn = now_us();
            const int was_early = early.pushed && bands;
            if (!early.hidden && !was_early) {
                beam_t bm;
                finish_picture(w->lctx, cur, &shown_mode, (bands || !fill) ? NULL : &s->osd);
                screen_beam(&bm);
                early.sync = beam_next(&bm, now_us());
            } else if (early.direct) {
                __atomic_fetch_add(&w->lctx->shown_frames, 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&w->lctx->last_frame_us, now_us(), __ATOMIC_RELEASE);
            }
            const uint64_t t = now_us();
            const uint32_t tail = t > t_end ? (uint32_t)(t - t_end) : 0u;
            pthread_mutex_lock(&w->mu);
            w->n_pic++;
            w->n_early += (uint32_t)was_early;
            w->n_late += was_early && early.sync && (double)t_drawn > (double)early.sync + beam_last(early.panel);
            if (early.sync) { w->n_sync++; w->us_sync += (int64_t)early.sync - (int64_t)t_end; }
            if (early.sync > s->t_came && s->t_begin >= s->t_came && s->t_came) {
                const uint32_t shown = (uint32_t)(early.sync - s->t_came);
                w->n_came++;
                w->us_came += (uint32_t)(s->t_begin - s->t_came);
                w->us_shown += shown;
                if (shown > w->us_shown_max) w->us_shown_max = shown;
            }
            w->n_row += early.n_row; w->us_row += early.us_row;
            if (early.us_row_max > w->us_row_max) w->us_row_max = early.us_row_max;
            w->us_tail += tail;
            w->us_push += (uint32_t)(t - t_drawn);
            w->us_cpu += cpu;
            w->hidden = conceal.hidden;
            w->coloured = conceal.coloured;
            if (tail > w->us_tail_max) w->us_tail_max = tail;
            pthread_mutex_unlock(&w->mu);
            po.osd = s->osd;
            if (early.on && early.need > 0.0 && !early.whole) panel_measure(mode, s->t_begin, early.need, early.direct || early.into, (double)early.row_us / early.lh);
            else if (!early.on) { pthread_mutex_lock(&G.mu); G.plain = 1; pthread_mutex_unlock(&G.mu); }
        } else if (cur && cur != &hid && !(early.on && early.pushed)) {       /* handed over already: the display gives it back */
            if (hw.strips) screen_rows(cur, 0, shown_mode.h);      /* nothing of it may come out of the cache over what the unit writes */
            pthread_mutex_lock(&w->lctx->screen_mu);
            screen_put_back(cur);
            pthread_mutex_unlock(&w->lctx->screen_mu);
        }
        ps_release(&w->ps, !ok);
    }
    if (panel_on) {
        pthread_mutex_lock(&G.mu);
        G.quit = 1;
        pthread_mutex_unlock(&G.mu);
        pthread_join(panel_th, NULL);
    }
    pic_job_stop(&job);
    ofdm_hide_free(&hide);
    ofdm_conceal_free(&conceal);
    free(sc_y);
    free(sc_uv);
    free(hid.y);
    return NULL;
}

/* tail: from the whole picture received to handed to the display, push (OSD and hand-over) included;
 * cpu: decoding and stretching; sync: from the whole picture received to the refresh that shows it (negative: it began
 * before the end); usb2pic, usb2sync: from the USB block (E3T: 0.8 ms of samples, DSP: 1.25 ms of symbols) that a picture
 * begins with to its beginning being found, and to that refresh (mean, longest); row: from a row's cells being there to the
 * row being drawn (mean, longest); early: handed over before the last row; late: of those, with a row written after the panel read it */
static void pic_times(pic_worker_t *w, char *out, size_t n) {
    pthread_mutex_lock(&w->mu);
    const double k = w->n_pic ? 1e-3 / w->n_pic : 0.0;
    snprintf(out, n, "pic/2s=%u tail=%.1f max=%.1f push=%.1f cpu=%.1fms ab=%llu", w->n_pic, w->us_tail * k,
             w->us_tail_max * 1e-3, w->us_push * k, w->us_cpu * k, (unsigned long long)w->ps.aborted);
    w->n_pic = w->us_tail = w->us_tail_max = w->us_push = w->us_cpu = 0;
    screen_stats_t ss;
    screen_stats(&ss);                       /* flip: from a push to the display letting go of the picture before it */
    size_t at = strlen(out);
    beam_t bm;
    screen_beam(&bm);
    snprintf(out + at, n - at, " sync=%.1fms early=%u late=%u beam=%d/%.0f", w->n_sync ? (double)w->us_sync * 1e-3 / w->n_sync : 0.0,
             w->n_early, w->n_late, bm.steady, bm.period);
    w->n_sync = w->n_early = w->n_late = 0;
    w->us_sync = 0;
    at = strlen(out);
    const double c = w->n_came ? 1e-3 / w->n_came : 0.0;
    snprintf(out + at, n - at, " usb2pic=%.2f usb2sync=%.2f/%.2fms", w->us_came * c, w->us_shown * c, w->us_shown_max * 1e-3);
    w->n_came = w->us_came = w->us_shown = w->us_shown_max = 0;
    at = strlen(out);
    snprintf(out + at, n - at, " row=%.2f/%.2fms", w->n_row ? w->us_row * 1e-3 / w->n_row : 0.0, w->us_row_max * 1e-3);
    w->n_row = w->us_row = w->us_row_max = 0;
    at = strlen(out);
    if (__atomic_load_n(&g_c2d, __ATOMIC_RELAXED)) {           /* ms a strip: mean/longest, strips, failed */
        c2d_stats_t cs;
        c2d_stats(&cs);
        snprintf(out + at, n - at, " c2d=%s:%.2f/%.2fms/%u/%u", c2d_ok() ? "on" : "off", cs.strips ? cs.us_sum * 1e-3 / cs.strips : 0.0,
                 cs.us_max * 1e-3, cs.strips, cs.failed);
        at = strlen(out);
    }
    snprintf(out + at, n - at, " flip=%.1f/%.1f/%.1fms", ss.flip_min * 1e-3, ss.flips ? ss.flip_sum * 1e-3 / ss.flips : 0.0,
             ss.flip_max * 1e-3);
    pthread_mutex_lock(&G.mu);
    at = strlen(out);
    snprintf(out + at, n - at, " panel=%d/%d cam=%+.1fppm/%ds slack=%.1fms held=%u gnd=%d", G.g.set, G.g.sets, gl_ppm(&G.g), G.g.m, G.g.set ? G.g.slack * 1e-3 : 0.0, G.held, __atomic_load_n(&g_ground, __ATOMIC_RELAXED));
    at = strlen(out);
    snprintf(out + at, n - at, " rec=%d ref=%d want=%.2fms", G.rec, G.pf.refused, G.g.req * 1e-3);
    if (G.g.trim && G.g.set) {                                 /* how late the sync will be in GL_TRIM_S; how often it was set for that */
        beam_t bm;
        screen_beam(&bm);
        at = strlen(out);
        if (bm.own > 0.0 && G.g.m > 0) snprintf(out + at, n - at, " soon=%.1fms trims=%d", gl_soon(&G.g, &bm) * 1e-3, G.g.trims);
    }
    pthread_mutex_unlock(&G.mu);
    pthread_mutex_unlock(&w->mu);
}

/* both on the decoder's thread: the cells are only valid during the call */
static void on_live_row(void *vctx, int row, const uint8_t *cells, size_t n, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (row < 0) { w->turn++; ps_begin(&w->ps, mode, g_rx->row_came(w->lctx->fe)); return; }
    ps_row(&w->ps, row, cells, n, mode);
    if (mode->unit.luma == 22 && (unsigned)row % 8u == w->turn % 8u) {     /* after the row is on its way; 0.1 ms a picture */
        __atomic_fetch_add(&w->odd, ofdm_row_odd(mode, cells, n), __ATOMIC_RELAXED);
        __atomic_fetch_add(&w->looked, 2u * (unsigned)mode->units, __ATOMIC_RELAXED);
    }
}

/* The end of both engines' log lines: link_stats.h's, then " odd=" the blocks coded impossibly (ofdm_row_odd) */
static void link_line(pic_worker_t *w, const link_evm_t *now, link_evm_t *was, char *out, size_t size) {
    ls_line(now, was, out, size);
    const uint32_t n = __atomic_exchange_n(&w->looked, 0, __ATOMIC_RELAXED), odd = __atomic_exchange_n(&w->odd, 0, __ATOMIC_RELAXED);
    const size_t at = strlen(out);
    if (n) snprintf(out + at, size - at, " odd=%.2f%%", 100.0 * odd / n);
    else snprintf(out + at, size - at, " odd=-");
    if (!__atomic_load_n(&g_conceal, __ATOMIC_RELAXED)) return;
    pthread_mutex_lock(&w->mu);
    const uint32_t hid = w->hidden - w->hid_was, col = w->coloured - w->col_was;
    w->hid_was = w->hidden; w->col_was = w->coloured;
    pthread_mutex_unlock(&w->mu);
    snprintf(out + strlen(out), size - strlen(out), " hid=%u/%u", hid, col);      /* blocks replaced: luma / colour */
}

static void on_live_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    pic_worker_t *w = (pic_worker_t *)vctx;
    if (!mode) return;
    ps_end(&w->ps, cells, n_cells, mode, g_rx->osd(w->lctx->fe));
    cells_rec_picture(cells, n_cells, mode, g_rx->osd(w->lctx->fe));
}

/* ---- Replay ---- */
typedef struct {
    const char *ppm_path;
    int ppm_written;
    int save_at;
    int bench_nv12;
    int do_qa;
    int do_video0;
    int screen_ok;
    int screen_w, screen_h;
    ofdm_nv12_qa_t qa;
    uint64_t frames;
    uint64_t idct_us;
    uint8_t *rgbx;
    uint8_t *nv12_y;
    uint8_t *nv12_uv;
    int nv12_stride;
} replay_ctx_t;

static void on_replay_frame(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    replay_ctx_t *ctx = (replay_ctx_t *)vctx;
    const uint64_t fidx = ctx->frames++;
    if ((ctx->bench_nv12 || ctx->do_qa || ctx->do_video0) && mode) {
        if (ctx->do_video0) {
            if (!ctx->screen_ok) {
                if (screen_open(mode->w, mode->h, screen_wait_cb) == 0) {
                    ctx->screen_ok = 1;
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            } else if (ctx->screen_w != mode->w || ctx->screen_h != mode->h) {
                if (screen_resize(mode->w, mode->h) == 0) {
                    ctx->screen_w = mode->w;
                    ctx->screen_h = mode->h;
                }
            }
        }
        screen_buf_t *sb = (ctx->do_video0 && ctx->screen_ok) ? screen_get() : NULL;
        if (sb) {
            const uint64_t t0 = now_us();
            ofdm_decode_frame_nv12(mode, cells, n_cells, sb->y, sb->uv, sb->stride);
            ctx->idct_us += now_us() - t0;
            if (ctx->do_qa) {
                ofdm_nv12_qa_push(&ctx->qa, sb->y, sb->uv, (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)sb->stride);
            }
            screen_push(sb);
        } else {
            if (!ctx->nv12_y) {
                ctx->nv12_stride = (OFDM_MAX_W + 255) & ~255;
                ctx->nv12_y = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)OFDM_MAX_H);
                ctx->nv12_uv = (uint8_t *)malloc((size_t)ctx->nv12_stride * (size_t)(OFDM_MAX_H / 2));
            }
            if (ctx->nv12_y && ctx->nv12_uv) {
                const uint64_t t0 = now_us();
                ofdm_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y, ctx->nv12_uv, ctx->nv12_stride);
                ctx->idct_us += now_us() - t0;
                if (ctx->do_qa) {
                    ofdm_nv12_qa_push(&ctx->qa, ctx->nv12_y, ctx->nv12_uv,
                                      (uint32_t)mode->w, (uint32_t)mode->h, (uint32_t)ctx->nv12_stride);
                }
            }
        }
    }
    if (ctx->ppm_path && !ctx->ppm_written && (int)fidx >= ctx->save_at && mode) {
        if (!ctx->rgbx) ctx->rgbx = (uint8_t *)malloc((size_t)OFDM_MAX_W * (size_t)OFDM_MAX_H * 4u);
        if (!ctx->rgbx) return;
        ofdm_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx);
        FILE *f = fopen(ctx->ppm_path, "wb");
        if (f) {
            uint8_t row[OFDM_MAX_W * 3u];
            fprintf(f, "P6\n%d %d\n255\n", mode->w, mode->h);
            for (int y = 0; y < mode->h; y++) {
                const uint8_t *src = ctx->rgbx + (size_t)y * (size_t)mode->w * 4u;
                for (int x = 0; x < mode->w; x++) {
                    row[3 * x]     = src[4 * x];
                    row[3 * x + 1] = src[4 * x + 1];
                    row[3 * x + 2] = src[4 * x + 2];
                }
                fwrite(row, 1, (size_t)mode->w * 3u, f);
            }
            fclose(f);
            ctx->ppm_written = 1;
        }
    }
}

/* ---- Band Scanner & Auto-Band Detector: cyclic-prefix correlation ---- */
static double cp_corr_score(const int16_t *iq, size_t pairs, double fs_mhz, int msps) {
    /* Delay = round(1024 * fs_mhz / msps): e.g. 1234 for 17 MS/s @ 20.48, 1165 for 27 MS/s @ 30.72 */
    size_t delay = (size_t)((1024.0 * fs_mhz) / (double)msps + 0.5);
    if (pairs <= delay + 2048u) return 0.0;
    double step = 3.0 * 64.0 * (double)msps / (1056.0 * fs_mhz);
    double re[64] = {0}, im[64] = {0}, pw[64] = {0}, sc[64] = {0};
    double ph = 0.0;
    for (size_t i = 0; i + delay < pairs; i += 3) {
        int b = (int)ph;
        double xr = iq[2 * i], xi = iq[2 * i + 1];
        double ur = iq[2 * (i + delay)], ui = iq[2 * (i + delay) + 1];
        re[b] += xr * ur + xi * ui;
        im[b] += xr * ui - xi * ur;
        pw[b] += xr * xr + xi * xi + ur * ur + ui * ui;
        ph += step;
        if (ph >= 64.0) ph -= 64.0;
    }
    for (int b = 0; b < 64; b++) if (pw[b] > 0.0) sc[b] = 2.0 * hypot(re[b], im[b]) / pw[b];
    for (int i = 1; i < 64; i++) {
        double v = sc[i]; int j = i - 1;
        while (j >= 0 && sc[j] > v) { sc[j + 1] = sc[j]; j--; }
        sc[j + 1] = v;
    }
    return sc[63] - sc[32];
}

static void print_qa_summary(ofdm_nv12_qa_t *qa) {
    ofdm_nv12_qa_summary_t qs;
    ofdm_nv12_qa_finish(qa, &qs);
    if (qs.best_idx >= 0) {
        fprintf(stderr, "[video-qa] best=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.best_idx, qs.best_score, qs.best_ys, qs.best_sr, qs.best_uv);
    }
    if (qs.worst_idx >= 0) {
        fprintf(stderr, "[video-qa] worst=frame#%d score=%+.3f y_std=%.1f spat_r=%.3f uv_jit=%.2f\n",
                qs.worst_idx, qs.worst_score, qs.worst_ys, qs.worst_sr, qs.worst_uv);
    }
    fprintf(stderr,
            "[video-qa] frames=%d splash=%d y_std=%.2f spat_r=%.3f uv_jit=%.2f "
            "inter_med=%.2f inter_mean=%.2f bad_vis=%d frozen=%d\n",
            qs.frames, qs.splash, qs.y_std, qs.spat_r, qs.uv_jit,
            qs.inter_med, qs.inter_mean, qs.bad_vis, qs.frozen);
}

static int run_replay(const char *path, uint32_t in_hz, int band_sel, double offset_hz,
                      const char *ppm_path, const char *best_ppm, const char *worst_ppm,
                      int save_at, int bench_nv12, int do_qa, int do_video0) {
    const int is_stdin = (strcmp(path, "-") == 0);
    FILE *f = is_stdin ? stdin : fopen(path, "rb");
    if (!f) { fprintf(stderr, "open_ofdm: cannot open %s: %s\n", path, strerror(errno)); return 1; }
    replay_ctx_t rctx;
    memset(&rctx, 0, sizeof rctx);
    rctx.ppm_path   = ppm_path;
    rctx.save_at    = save_at;
    rctx.bench_nv12 = bench_nv12;
    rctx.do_qa      = do_qa;
    rctx.do_video0  = do_video0;
    ofdm_nv12_qa_init(&rctx.qa, 0);
    ofdm_nv12_qa_set_save_paths(&rctx.qa, best_ppm, worst_ppm);

    uint32_t magic = 0;
    if (is_stdin || (fread(&magic, sizeof magic, 1, f) == 1 && (uint16_t)(magic & 0xffffu) == S2_OFDM_SYM_PKT_MAGIC)) {
        /* Phase C Sparrow2 demodulated symbol stream (.s2sym: 480 B/sym `struct s2_ofdm_sym_pkt`) */
        if (!is_stdin) rewind(f);
        ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
        const uint32_t rate = (band == OFDM_BAND_NARROW) ? 17000000u : RADIO_RATE_OFDM27;
        ofdm_frontend_t *fe = ofdm_dsp_create(band);
        if (!fe) { ofdm_nv12_qa_free(&rctx.qa); if (!is_stdin) fclose(f); return 1; }
        const char *up = getenv("OFDM_DSP_UPSTREAM");                  /* a recording of "DSP 4 antennas (upstream)" */
        ofdm_dsp_set_upstream(fe, up && up[0] == '1');
        struct s2_ofdm_sym_pkt pkts[32];
        uint64_t syms = 0u;
        const uint64_t t0 = now_us();
        for (;;) {
            size_t got = fread(pkts, sizeof pkts[0], 32u, f);
            if (got == 0u) break;
            for (size_t i = 0; i < got; i++) {
                if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
                ofdm_dsp_push(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags,
                              pkts[i].inner_q15, pkts[i].evm_q15, pkts[i].band_pwr,
                              pkts[i].dl_iq, pkts[i].nib, on_replay_frame, &rctx);
                syms++;
            }
        }
        const double secs = (double)(now_us() - t0) / 1e6;
        const double sig = (double)syms * 1056.0 / (double)rate;
        ofdm_status_t st;
        ofdm_dsp_status(fe, &st);
        const ofdm_osd_t *osd = ofdm_dsp_osd(fe);
        fprintf(stderr, "open_ofdm replay (s2sym): %llu syms (%.2f s) in %.3f s (%.1f%% RT, idct=%.2fs -> %.1f fps)\n",
                (unsigned long long)syms, sig, secs, 100.0 * secs / (sig + 1e-9),
                (double)rctx.idct_us / 1e6, (double)st.frames / (secs + 1e-9));
        fprintf(stderr, "open_ofdm replay (s2sym): frames=%llu dropped=%llu locked=%d mode=%s evm=%.2fdB osd_pkts=%llu osd_bad=%llu status=0x%02x\n",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
                st.mode ? st.mode->name : "?", st.evm_db,
                (unsigned long long)osd->packets, (unsigned long long)osd->bad,
                osd->have_status ? osd->status[0] : 0u);
        if (do_qa) print_qa_summary(&rctx.qa);
        if (rctx.screen_ok) screen_close();
        ofdm_nv12_qa_free(&rctx.qa);
        free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_dsp_destroy(fe);
        if (!is_stdin) fclose(f);
        return st.frames > 0 ? 0 : 2;
    }
    rewind(f);
    if (fread(&magic, sizeof magic, 1, f) == 1 && magic == IQP_MAGIC) {
        /* the radio's frames as OFDM_DUMP wrote them: the live path, frame by frame (resampler with each frame's
         * shift, the equalizer on its own thread), timed against the samples' own time */
        struct iqp_frame_hdr first_h;
        rewind(f);
        uint32_t rate = RADIO_RATE_OFDM20;
        if (fread(&first_h, sizeof first_h, 1, f) == 1) {
            const uint8_t ff = first_h.fmt & IQP_FMT_MASK;
            const int pair = ff == IQP_FMT_PAIR55;
            if (pair && band_sel < 0) band_sel = OFDM_BAND_WIDE;
            if (pair) rate = RADIO_RATE_OFDM27;
            else if (ff == IQP_FMT_IQ44_30M) rate = RADIO_RATE_OFDM30;
            else if (ff == IQP_FMT_IQ44_27M || ff == IQP_FMT_IQ66_27M || ff == IQP_FMT_IQ88_27M) rate = RADIO_RATE_OFDM27;
        }
        rewind(f);
        ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
        if (band_sel < 0) {
            const size_t cap = 65536u;
            int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof *iq);
            uint8_t *tmp = (uint8_t *)malloc(RADIO_FRAME_MAX);
            struct iqp_frame_hdr h;
            size_t got = 0, plen;
            while (iq && tmp && got < cap && fread(&h, sizeof h, 1, f) == 1 && h.magic == IQP_MAGIC &&
                   (plen = iqp_payload_bytes(h.fmt, h.n)) <= RADIO_FRAME_MAX - sizeof h &&
                   fread(tmp, 1, plen, f) == plen) {
                const uint8_t fmt = h.fmt & IQP_FMT_MASK;
                size_t take = (got + h.n <= cap) ? h.n : (cap - got);
                if (fmt == IQP_FMT_IQ66_27M && take < h.n) take &= ~1u;
                if (take > 0) {
                    if (fmt == IQP_FMT_IQ88_27M)      ofdm_unpack_iq88(tmp, take, h.shift, iq + 2u * got);
                    else if (fmt == IQP_FMT_IQ66_27M) ofdm_unpack_iq66(tmp, take, h.shift, iq + 2u * got);
                    else                              ofdm_unpack_iq44(tmp, take, h.shift, iq + 2u * got);
                    got += take;
                }
            }
            if (iq && got > 4096u) {
                double cp17 = cp_corr_score(iq, got, (double)rate / 1e6, 17);
                double cp27 = cp_corr_score(iq, got, (double)rate / 1e6, 27);
                band = (cp27 >= cp17) ? OFDM_BAND_WIDE : OFDM_BAND_NARROW;
                fprintf(stderr, "open_ofdm replay: auto-band -> %s (cp17=%.2f cp27=%.2f)\n",
                        ofdm_band_name(band), cp17, cp27);
            }
            free(iq); free(tmp);
            rewind(f);
        }
        ofdm_frontend_t *fe = ofdm_frontend_create(in_hz, offset_hz, 8, band);
        ofdm_resampler_t rs;
        if (!fe || ofdm_resampler_init(&rs, rate, offset_hz, band) < 0 || ofdm_frontend_start_thread(fe) < 0) {
            if (fe) ofdm_frontend_destroy(fe);
            fclose(f);
            return 1;
        }
        pin_core(1);
        radio_frame_t *fr = (radio_frame_t *)malloc(sizeof *fr);
        ofdm_cf_t *y = (ofdm_cf_t *)malloc(ofdm_resampler_capacity(&rs, RADIO_FRAME_MAX) * sizeof *y);
#if defined(__aarch64__)
        static ofdm_pair_rs_t prs[1];
        static ofdm_cf16_t prs_a[RADIO_FRAME_MAX / 2u], prs_b[RADIO_FRAME_MAX / 2u];
        ofdm_pair_rs_init(prs);
#endif
        uint64_t pairs = 0, frames = 0, lock_at = 0, rs_us = 0, fe_us = 0;
        const uint64_t t0 = now_us();
        size_t plen;
        while (fr && y && fread(&fr->u.h, sizeof fr->u.h, 1, f) == 1 && fr->u.h.magic == IQP_MAGIC &&
               (plen = iqp_payload_bytes(fr->u.h.fmt, fr->u.h.n)) <= RADIO_FRAME_MAX - sizeof fr->u.h &&
               fread(fr->u.bytes + sizeof fr->u.h, 1, plen, f) == plen) {
            const uint8_t fmt = fr->u.h.fmt & IQP_FMT_MASK;
            uint64_t ta = now_us(), tb;
#if defined(__aarch64__)
            if (fmt == IQP_FMT_PAIR55) {
                struct iqp_pair_prelude w;
                memcpy(&w, fr->u.bytes + sizeof fr->u.h, sizeof w);
                const size_t n = ofdm_pair_resample(prs, fr->u.bytes + sizeof fr->u.h + sizeof w, fr->u.h.n, prs_a, prs_b);
                tb = now_us();
                if (ofdm_frontend_push_pair(fe, &w, prs_a, prs_b, n, on_replay_frame, &rctx) != 0) break;
            } else
#endif
            if (rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0) {
                if (fmt == IQP_FMT_IQ88_27M)
                    ofdm_frontend_push_iq88_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                else if (fmt == IQP_FMT_IQ66_27M)
                    ofdm_frontend_push_iq66_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                else
                    ofdm_frontend_push_iq44_direct(fe, &rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, on_replay_frame, &rctx);
                tb = ta;
            } else {
                size_t n = (fmt == IQP_FMT_IQ88_27M)
                         ? ofdm_resampler_process_iq88(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y)
                         : (fmt == IQP_FMT_IQ66_27M)
                         ? ofdm_resampler_process_iq66(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y)
                         : ofdm_resampler_process_iq44(&rs, fr->u.bytes + sizeof fr->u.h, fr->u.h.n, fr->u.h.shift, y);
                tb = now_us();
                ofdm_frontend_push_resampled(fe, y, n, on_replay_frame, &rctx);
            }
            uint64_t tc = now_us();
            rs_us += tb - ta;
            fe_us += tc - tb;
            pairs += fmt == IQP_FMT_PAIR55 ? fr->u.h.n * 225u / 256u : fr->u.h.n;
            if (!lock_at && (++frames & 63) == 0) {
                ofdm_status_t s1;
                ofdm_frontend_status(fe, &s1);
                if (s1.locked) lock_at = pairs;
            }
        }
        uint64_t td0 = now_us();
        ofdm_frontend_drain(fe);
        fe_us += now_us() - td0;
        const double secs = (double)(now_us() - t0) / 1e6, sig = (double)pairs / (double)rate;
        free(fr); free(y);
        ofdm_resampler_free(&rs);
        ofdm_status_t st;
        ofdm_frontend_status(fe, &st);
        fprintf(stderr, "open_ofdm replay: %.2f s of radio frames in %.2f s (%.0f %% of real time; rs=%.2fs fe=%.2fs track=%.2fs rot=%.2fs eq=%.2fs wait=%.2fs idct=%.2fs -> %.1f fps), locked after %.0f ms\n",
                sig, secs, 100.0 * secs / (sig + 1e-9), (double)rs_us / 1e6, (double)fe_us / 1e6,
                (double)st.track_us / 1e6, (double)st.rot_us / 1e6, (double)st.eq_us / 1e6, (double)st.wait_us / 1e6,
                (double)rctx.idct_us / 1e6, (double)st.frames / (secs + 1e-9),
                lock_at ? 1e3 * (double)lock_at / (double)rate : -1.0);
        const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
        fprintf(stderr, "open_ofdm replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB cp=%.2f hr=%.2f pil=%.2f osd_pkts=%llu status=0x%02x\n",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
                st.mode ? st.mode->name : "?", st.evm_db, st.acq_cp, st.acq_hole, st.acq_pil,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0u);
        if (do_qa) print_qa_summary(&rctx.qa);
        if (rctx.screen_ok) screen_close();
        ofdm_nv12_qa_free(&rctx.qa);
        free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_frontend_destroy(fe); fclose(f);
        return st.frames > 0 ? 0 : 2;
    }
    rewind(f);
    ofdm_band_t band = (band_sel >= 0) ? (ofdm_band_t)band_sel : OFDM_BAND_WIDE;
    ofdm_frontend_t *fe = ofdm_frontend_create(in_hz, offset_hz, 8, band);
    if (!fe) { ofdm_nv12_qa_free(&rctx.qa); fclose(f); return 1; }
    int16_t *buf = (int16_t *)malloc(65536u * 2u * sizeof(int16_t));
    if (!buf) { ofdm_frontend_destroy(fe); ofdm_nv12_qa_free(&rctx.qa); fclose(f); return 1; }
    for (;;) {
        size_t got = fread(buf, 2u * sizeof(int16_t), 65536u, f);
        if (got == 0) break;
        ofdm_frontend_push(fe, buf, got, on_replay_frame, &rctx);
    }
    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    fprintf(stderr, "open_ofdm replay: frames=%llu dropped=%llu locked=%d mode=%s evm=%.1fdB\n",
            (unsigned long long)st.frames, (unsigned long long)st.dropped, st.locked,
            st.mode ? st.mode->name : "?", st.evm_db);
    if (do_qa) print_qa_summary(&rctx.qa);
    if (rctx.screen_ok) screen_close();
    ofdm_nv12_qa_free(&rctx.qa);
    free(buf); free(rctx.rgbx); free(rctx.nv12_y); free(rctx.nv12_uv); ofdm_frontend_destroy(fe); fclose(f);
    return st.frames > 0 ? 0 : 2;
}

static int run_scan(int gain_db, const char *hook_path, const char *out_path) {
    int loaded_here = 0;
    if (!radio_hooked()) {
        if (radio_load(hook_path, &g_stop) < 0) { radio_stock(1); return 1; }
        loaded_here = 1;
        if (radio_park(8000, &g_stop) < 0) { radio_stock(1); return 1; }
    }
    if (radio_open() < 0) { if (loaded_here) radio_stock(1); return 1; }
    radio_gain(gain_db);

    const size_t cap = 65536u;
    int16_t *iq = (int16_t *)malloc(cap * 2u * sizeof(int16_t));
    if (!iq) { radio_close(); if (loaded_here) radio_stock(1); return 1; }

    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", out_path);
    FILE *f = fopen(tmp, "w");

    for (int i = 0; i < OFDM_NUM_CH && !g_stop; i++) {
        if (radio_tune(OFDM_CH[i].freq_mhz) < 0) continue;
        if (radio_start(RADIO_ALL, RADIO_FLAGS_OFDM20) < 0) continue;

        size_t got = 0;
        uint32_t peak_sum = 0, peak_n = 0;
        uint64_t t_start = now_us(), t_first = 0;
        while (!g_stop && got < cap) {
            uint64_t now = now_us();
            if (t_first == 0 && now - t_start > 1500000u) break;
            if (t_first != 0 && now - t_first > 250000u) break;
            radio_frame_t *fr = radio_next(200);
            if (!fr) continue;
            if (t_first == 0) t_first = now_us();
            uint16_t n = fr->u.h.n;
            uint8_t sh = fr->u.h.shift;
            peak_sum += fr->u.h.peak;
            peak_n++;
            size_t take = (got + n <= cap) ? n : (cap - got);
            if (take > 0) {
                ofdm_unpack_iq44(fr->u.bytes + sizeof(struct iqp_frame_hdr), take, sh, iq + 2 * got);
                got += take;
            }
            radio_done();
        }
        radio_stop();

        double avg_pk = peak_n ? (double)peak_sum / (double)peak_n : 1.0;
        int est_dbm = (int)(-95.0 + 20.0 * log10(avg_pk > 1.0 ? avg_pk : 1.0) - (double)gain_db);
        double cp17 = cp_corr_score(iq, got, 20.48, 17);
        double cp27 = cp_corr_score(iq, got, 20.48, 27);
        int hit = band_of_cp(cp17, cp27);
        const double side = scan_side(iq, got, 20.48);
        fprintf(stderr, "scan: %s %dMHz pk=%.0f est=%ddBm cp17=%.2f cp27=%.2f side=%.1fdB hit=%d\n",
                OFDM_CH[i].label, OFDM_CH[i].freq_mhz, avg_pk, est_dbm, cp17, cp27, side, hit);
        if (f) { fprintf(f, "%s %d %d %.2f %.2f %d %.1f\n", OFDM_CH[i].label, OFDM_CH[i].freq_mhz, est_dbm, cp17, cp27, hit, side); fflush(f); }  /* the picker shows it as it goes */
    }

    if (f) { fclose(f); rename(tmp, out_path); }
    free(iq);
    radio_close();
    if (loaded_here) radio_stock(1);
    return 0;
}

/* The antenna the radio picks as the strongest, over its first frames on this channel (the header's antenna, IQP_FMT
 * high nibble), or 2 (the hook's default). The stream then stays on it: with every antenna (RADIO_ALL) the hook
 * changes over as often as every millisecond, and each change is a step in the channel and in the receiver's DC that
 * the equalizer and the resampler's running mean are wrong about for milliseconds (fpvDROID dsp/hdz/select.h): the
 * prefix was found but the pilots never agreed and the empty centre carriers were full. */
/* Probe strongest antenna and optionally auto-detect Wide (27M) vs Narrow (17M) from cyclic prefix. */
static void probe_channel(int mhz, int auto_band, ofdm_band_t fallback_band, int *out_ant, ofdm_band_t *out_band) {
    int votes[4] = { 0 }, best = 2;
    const size_t cap = BAND_PARTS * BAND_PAIRS;
    int16_t *iq = auto_band ? (int16_t *)malloc(cap * 2u * sizeof *iq) : NULL;
    size_t got = 0;
    if (radio_start(RADIO_ALL, RADIO_FLAGS_OFDM20) >= 0) {
        for (int i = 0; i < 120 && !g_stop; i++) {
            radio_frame_t *f = radio_next(200);
            if (!f) break;
            if (i >= 20) votes[(f->u.h.fmt >> 4) & 3]++; /* the first frames: its pick is still settling */
            if (iq && i >= 10 && got < cap) {
                size_t take = (got + f->u.h.n <= cap) ? f->u.h.n : (cap - got);
                if (take > 0) {
                    ofdm_unpack_iq44(f->u.bytes + sizeof(struct iqp_frame_hdr), take, f->u.h.shift, iq + 2u * got);
                    got += take;
                }
            }
            radio_done();
        }
        radio_stop();
    }
    for (int a = 0; a < 4; a++) if (votes[a] > votes[best]) best = a;
    *out_ant = best;
    ofdm_band_t det = fallback_band;
    if (auto_band && iq && got > 4096u) {
        double p17[BAND_PARTS], p27[BAND_PARTS];
        int n = 0;
        do {
            const size_t at = n * (size_t)BAND_PAIRS, len = got - at < BAND_PAIRS ? got - at : BAND_PAIRS;
            p17[n] = cp_corr_score(iq + 2u * at, len, 20.48, 17);
            p27[n++] = cp_corr_score(iq + 2u * at, len, 20.48, 27);
        } while (n < BAND_PARTS && got >= (n + 1) * (size_t)BAND_PAIRS);
        const double cp17 = band_median(p17, n), cp27 = band_median(p27, n);
        const int hit = band_of_many(cp17, cp27);
        if (hit) det = hit == 2 ? OFDM_BAND_WIDE : OFDM_BAND_NARROW;
        fprintf(stderr, "open_ofdm: probe %d MHz ant=%d cp17=%.2f cp27=%.2f of %d -> %s\n",
                mhz, best, cp17, cp27, n, ofdm_band_name(det));
    }
    *out_band = det;
    free(iq);
    radio_tune(mhz);
}

/* ---- Multi-threaded resampler -> OFDM frontend queue ---- */
#define FE_Q_SLOTS 16
typedef struct {
    ofdm_cf_t       *buf[FE_Q_SLOTS];
#if defined(__aarch64__)
    ofdm_cf16_t     *buf_f16[FE_Q_SLOTS];
    int             use_f16;
    struct iqp_pair_prelude pair_w[FE_Q_SLOTS];    /* IQP_FMT_PAIR55: the second sum is in the buffer's other half */
    ofdm_pair_rs_t  pair_rs;
#endif
    uint8_t        *iq_buf[FE_Q_SLOTS];
    uint8_t         iq_shift[FE_Q_SLOTS];
    uint8_t         ant_changed[FE_Q_SLOTS];
    uint64_t        came_us[FE_Q_SLOTS];
    size_t          len[FE_Q_SLOTS];
    size_t          cap;
    int             direct_iq44;
    uint8_t         iq_fmt;
    ofdm_resampler_t *rs;
    _Alignas(64) uint32_t wr;
    _Alignas(64) uint32_t rd;
    _Alignas(64) int      fe_waits;
    int             stop;
    uint32_t        drops;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    ofdm_frontend_t *fe;
    pic_worker_t   *pic;
} fe_worker_t;

/* Ahead of the goggles' other programs, as in the analog mod, below the radio's reader (10, radio.c): resampler 7,
 * tracker 6, equalizer 5, together about two cores at 540p60 (2026-12-12). The picture thread stays at normal
 * priority: when the cores are short it shows fewer frames instead of the decoder losing samples. */
static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static void *fe_worker_fn(void *arg) {
    fe_worker_t *w = (fe_worker_t *)arg;
    first_in_line(5);
    if (g_rx->start_thread(w->fe) < 0) fprintf(stderr, "open_ofdm: no equalizer thread, decoding on one\n");
    pin_core(1);
    first_in_line(6);           /* the equalizer thread keeps the 6 it pinned with */
    for (;;) {
        uint32_t wr = __atomic_load_n(&w->wr, __ATOMIC_ACQUIRE);
        if (w->rd == wr) {
            pthread_mutex_lock(&w->mu);
            __atomic_store_n(&w->fe_waits, 1, __ATOMIC_SEQ_CST);
            while (w->rd == (wr = __atomic_load_n(&w->wr, __ATOMIC_SEQ_CST)) && !w->stop)
                pthread_cond_wait(&w->cv, &w->mu);
            __atomic_store_n(&w->fe_waits, 0, __ATOMIC_RELEASE);
            const int stop = w->stop && w->rd == wr;
            pthread_mutex_unlock(&w->mu);
            if (stop) break;
            continue;
        }
        while (w->rd != wr) {
            unsigned idx = w->rd % FE_Q_SLOTS;
            ofdm_cf_t *data = w->buf[idx];
            uint8_t *iq_data = w->iq_buf[idx];
            unsigned iq_sh = w->iq_shift[idx];
            uint8_t ant_sw = w->ant_changed[idx];
            size_t n = w->len[idx];

            g_rx->came(w->fe, w->came_us[idx]);
            if (ant_sw) g_rx->antenna_changed(w->fe);
            if (w->direct_iq44) {
                if (w->iq_fmt == IQP_FMT_IQ88_27M)      g_rx->push_iq88_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
                else if (w->iq_fmt == IQP_FMT_IQ66_27M) g_rx->push_iq66_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
                else                                    g_rx->push_iq44_direct(w->fe, w->rs, iq_data, n, iq_sh, on_live_frame, w->pic);
#if defined(__aarch64__)
            } else if (w->iq_fmt == IQP_FMT_PAIR55) {
                if (ofdm_frontend_push_pair(w->fe, &w->pair_w[idx], w->buf_f16[idx], w->buf_f16[idx] + w->cap / 2u, n, on_live_frame, w->pic) != 0)
                    fprintf(stderr, "open_ofdm: no memory for the second sum\n");
            } else if (w->use_f16) {
                g_rx->push_resampled_f16(w->fe, w->buf_f16[idx], n, on_live_frame, w->pic);
#endif
            } else {
                g_rx->push_resampled(w->fe, data, n, on_live_frame, w->pic);
            }

            __atomic_store_n(&w->rd, w->rd + 1u, __ATOMIC_RELEASE);
        }
    }
    return NULL;
}

/* ---- Live receiver ---- */
/* The hook for a receiver: next to radio_hook.bin there is radio_hook_pair.bin for RX_PAIR (load.c takes its cp_hook along) */
static const char *hook_for(const char *hook_path, int rx) {
    static char pair[320];
    const char *const ext = strstr(hook_path, ".bin");
    if (!(rx & RX_PAIR) || !ext) return hook_path;
    snprintf(pair, sizeof pair, "%.*s_pair.bin", (int)(ext - hook_path), hook_path);
    return access(pair, R_OK) == 0 ? pair : hook_path;
}

/* A radio that failed with the two-sum hook comes back with the usual one, and that stays until the setting is changed */
static const char *hook_usual(const char *hook_path, const char *hook_now, int *swapped) {
    if (hook_now != hook_path) {
        fprintf(stderr, "open_ofdm: back to the usual hook, one sum of the antennas\n");
        *swapped = RX_PAIR;
    }
    return hook_path;
}

/* A message's time on the panel, over at once with BACK: whoever asked for the end waits 3 s and kills, and the radio has
 * to be DJI's again by then */
static void message_for(int ms) {
    for (; ms > 0 && !g_stop; ms -= 20) usleep(20000);
}

/* The radio is silent for good: 0 when it runs again (revive.h) */
static int live_revive(live_ctx_t *ctx, revive_t *rv, const char *hook_path, const char *detail, int *loaded_here) {
    fprintf(stderr, "open_ofdm: the radio stopped, starting it again (%u)\n", rv->all + 1u);
    write_home_status("amber", "Radio restart", detail, "Wait", 0);
    draw_status_screen(ctx, "RADIO RESTARTS", HUD_RED, "Starting the radio again - the picture comes back by itself in about 8 s", NULL);
    *loaded_here = 1;                       /* whatever comes of it, the stock firmware has to be put back at the end */
    const uint64_t t0 = now_us();
    const int r = radio_revive(rv, hook_path, &g_stop);
    fprintf(stderr, "open_ofdm: the radio %s after %.1f s\n", r == 0 ? "runs again" : "stays silent", (double)(now_us() - t0) * 1e-6);
    if (r < 0 && !g_stop) {
        draw_status_screen(ctx, "RADIO LOST", HUD_RED, "The radio did not come back - press BACK and open the channel again", NULL);
        message_for(2000);
    }
    return r;
}

static int run_live(int freq_mhz, int band_sel, int rf_bw, int use_nco, int gain_db, int show_osd, const char *hook_path) {
    const int auto_band = (band_sel < 0);
    ofdm_band_t band = auto_band ? OFDM_BAND_WIDE : (ofdm_band_t)band_sel;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }

    char lockp[256], cells_wish[256];
    snprintf(cells_wish, sizeof cells_wish, "%s/%s", (run_dir && run_dir[0]) ? run_dir : "/tmp", CELLS_WISH);
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && one_view(lock_fd) < 0) {
        fprintf(stderr, "open_ofdm: another instance is already running\n");
        close(lock_fd);
        return 1;
    }
    unlink(cells_wish);                                        /* left by a viewer that was killed */
    unlink(run_path(lockp, sizeof lockp, PANEL_FILE));         /* the last one's "stop for a moment" (panel_fn) is not for this one's recording */

    ofdm_settings_t set;
    const char *cfg_path = TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE;
    ofdm_settings_read(cfg_path, &set);
    hud_ui_read(cfg_path);                                     /* (the status page before the HUD runs) */
    __atomic_store_n(&g_show_osd, access(cfg_path, F_OK) == 0 ? set.osd : show_osd, __ATOMIC_RELAXED);
    __atomic_store_n(&g_diversity, access(cfg_path, F_OK) == 0 ? set.diversity : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_aspect, access(cfg_path, F_OK) == 0 ? set.aspect : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_early, access(cfg_path, F_OK) == 0 ? set.early : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_hide, set.hide, __ATOMIC_RELAXED);
    __atomic_store_n(&g_conceal, set.conceal, __ATOMIC_RELAXED);
    __atomic_store_n(&g_c2d, set.c2d, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rec_by_osd, set.rec_switch, __ATOMIC_RELAXED);
    __atomic_store_n(&g_cells, set.cells, __ATOMIC_RELAXED);
    __atomic_store_n(&g_rx_want, rx_wanted(&set), __ATOMIC_RELAXED);
    __atomic_store_n(&g_rx_shown, rx_wanted(&set), __ATOMIC_RELAXED);

    live_ctx_t lctx = { .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    later_start();
    first_in_line(7);
    draw_status_screen(&lctx, "STARTING", HUD_WHITE, "Starting the radio...", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "open_ofdm: failed to open display\n");
        goto out_screen;
    }
    ch_conf_load();
    __atomic_store_n(&g_live, &lctx, __ATOMIC_RELEASE);
    hud_start(hud_sample, cfg_path, on_hud_settings);
    pin_core(3);

    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
    write_home_status("amber", "Starting", detail, "Start", 0);

    int loaded_here = 0, swapped = -1;
    const char *hook_now = hook_for(hook_path, band_sel == OFDM_BAND_NARROW ? 0 : rx_wanted(&set));
    if (s2_radio_present()) radio_stock(1);     /* the DSP engine's firmware, left from a run that was killed */
    if (!radio_hooked()) {
        fprintf(stderr, "open_ofdm: loading Sparrow2 receive hook from %s\n", hook_now);
        /* one start in 58 ended here at power-on (2026-12-20: "its boot loader did not come up"), and the radio was left
         * with neither firmware: every try begins with a reset, and the last one gives it back */
        int hooked = -1;
        for (int t = 1; t <= 3 && !g_stop && (hooked = radio_load(hook_now, &g_stop)) < 0; t++) {
            fprintf(stderr, "open_ofdm: failed to load radio hook, try %d of 3\n", t);
            if (t == 2) hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (t < 3 && !g_stop) draw_status_screen(&lctx, "STARTING", HUD_WHITE, "Starting the radio again...", NULL);
        }
        if (hooked < 0) {
            if (!g_stop) {
                draw_status_screen(&lctx, "RADIO DID NOT START", HUD_RED, "Radio did not start - press BACK and open the channel again", NULL);
                message_for(2000);
            }
            radio_stock(1);
            goto out_screen;
        }
        loaded_here = 1;
        draw_status_screen(&lctx, "STARTING", HUD_WHITE, "Getting the radio ready...", NULL);
        if (radio_park(8000, &g_stop) < 0) {
            fprintf(stderr, "open_ofdm: radio park timed out\n");
            draw_status_screen(&lctx, "RADIO DID NOT START", HUD_RED, "Radio did not start - press BACK and open the channel again", NULL);
            message_for(2000);
            radio_stock(1);
            goto out_screen;
        }
    } else if (run_dir && run_dir[0]) {
        /* left by a viewer that crashed or was killed: started by hand it stays, for the next try; started from the menu
         * nobody else would ever give it back */
        fprintf(stderr, "open_ofdm: the radio still has the hook of an earlier run, it is given back at the end\n");
        loaded_here = 1;
    }

    if (radio_open() < 0) {
        fprintf(stderr, "open_ofdm: radio_open failed\n");
        draw_status_screen(&lctx, "NO RADIO", HUD_RED, "The radio did not answer - press BACK, and restart the goggles if this repeats", NULL);
        message_for(2000);
        if (loaded_here) radio_stock(1);
        goto out_screen;
    }

    int ch_idx = ofdm_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;
    int again = 0, retried_ring = 0;
    revive_t rv = { 0, 0, 0 };
    band_memo_t memo = { 0 };
    if (auto_band && g_saved_band && g_saved_ch >= 0 && g_saved_ch == ofdm_ch_index(freq_mhz)) {
        band_memo_seen(&memo, freq_mhz, g_saved_band == 1 ? OFDM_BAND_NARROW : OFDM_BAND_WIDE);    /* this channel's band last time */
        fprintf(stderr, "open_ofdm: RF band auto, %s as last time on %s\n", ch_band_word(g_saved_band), OFDM_CH[g_saved_ch].label);
    }
    armed_t armed = { 0 };
    int cur_gain = gain_db; /* kept over a new antenna: the AGC took seconds to come back up */

    while (!g_stop) {
        lctx.freq_mhz = freq_mhz;
        lctx.tuned_us = now_us();
        /* no frontend runs here: the receiver may change */
        const int rx = __atomic_load_n(&g_rx_want, __ATOMIC_RELAXED), rx_id = rx & 3;
        g_rx = &OFDM_RX[rx_id];
        if (rx != __atomic_exchange_n(&g_rx_shown, rx, __ATOMIC_RELAXED) || !again) __atomic_store_n(&g_rx_until, lctx.tuned_us + RX_SHOW_US, __ATOMIC_RELAXED);
        hud_update_state(0u, cur_gain, 2, 0, NULL, 0.0, ch_idx);
        if (armed.freq != freq_mhz) __atomic_store_n(&g_armed, -1, __ATOMIC_RELAXED);      /* another quad */
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
        if (!again) {
            draw_status_screen(&lctx, "TUNING", HUD_WHITE, "Tuning to the channel...", NULL);
            cur_gain = gain_db;
        }
        again = 0;
        radio_gain(cur_gain);
        if (radio_tune(freq_mhz) < 0) {
            fprintf(stderr, "open_ofdm: radio_tune(%d) failed\n", freq_mhz);
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        const int cur_div = __atomic_load_n(&g_diversity, __ATOMIC_RELAXED);
        __atomic_store_n(&g_div_changed, 0, __ATOMIC_RELAXED);
        int ant = 2;
        const int test_band = auto_band && !band_memo_take(&memo, freq_mhz, &band);
        if (test_band || !cur_div)
            probe_channel(freq_mhz, test_band, auto_band ? band_memo_fallback(&memo, freq_mhz) : band, &ant, &band);
        lctx.band = band;
        snprintf(detail, sizeof detail, "%s %d MHz (%s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band));
        const int eff_bw = (rf_bw == 20 || rf_bw == 27 || rf_bw == 270 || rf_bw == 30) ? rf_bw : (band == OFDM_BAND_WIDE ? 27 : 20);
        uint32_t r_flags = (eff_bw == 20) ? RADIO_FLAGS_OFDM20 :
                           (eff_bw == 30) ? RADIO_FLAGS_OFDM30 :
                           (eff_bw == 270) ? RADIO_FLAGS_OFDM27_CP : RADIO_FLAGS_OFDM27_HW;
        if (!use_nco) r_flags &= ~IQP_F_NCO_500K;
        /* Wideband quad diversity uses MRC4 (IQP_F_FOUR) when CP is active, with IQP_F_ANT_SLOW as
         * graceful fallback if CP is absent and HW 27M runs on a single-antenna ring. */
        const uint32_t div_flag = (eff_bw == 20 || eff_bw == 30) ? IQP_F_ANT_SLOW : (IQP_F_FOUR | IQP_F_ANT_SLOW | (rx & RX_ANT_FAST ? IQP_F_MRC_FAST : 0u));
        if (radio_start(cur_div ? RADIO_ALL : (1 << ant), cur_div ? (r_flags | div_flag) : r_flags) < 0) {
            fprintf(stderr, "open_ofdm: radio_start failed\n");
            draw_status_screen(&lctx, "STREAM FAILED", HUD_RED, "The radio sends nothing - press BACK and open the channel again", NULL);
            message_for(2000);
            break;
        }

        radio_frame_t *first_f = NULL;
        for (int w = 0; w < 8 && !g_stop && !first_f; w++) {
            first_f = radio_next(250);
            if (!first_f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) break;
            }
        }
        if (!first_f) {
            radio_stop();
            if (g_stop) break;
            fprintf(stderr, "open_ofdm: radio stream failed before first frame\n");
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        const uint8_t first_fmt = first_f->u.h.fmt & IQP_FMT_MASK;
        /* One sum or two is the hook's choice (what it sends tells which one runs, also one left by a viewer that was
         * killed): the other one takes the radio to be loaded anew. Once a setting, so that a file that is missing does
         * not go round and round. */
        const int want_pair = band == OFDM_BAND_WIDE ? rx & RX_PAIR : 0;        /* two sums are for the wide band only */
        if (cur_div && eff_bw == 27 && (first_fmt == IQP_FMT_PAIR55) != (want_pair != 0) && swapped != want_pair) {
            swapped = want_pair;
            hook_now = hook_for(hook_path, want_pair);
            if ((first_fmt == IQP_FMT_PAIR55) != (hook_now != hook_path)) {
                radio_done();
                radio_stop();
                fprintf(stderr, "open_ofdm: loading the other hook, %s\n", hook_now);
                rv.n = 0;       /* asked for, no failure: revive.h's tries are for those */
                if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) {
                    if (g_stop || hook_now == hook_path) break;
                    hook_now = hook_usual(hook_path, hook_now, &swapped);
                    rv.n = 0;
                    if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
                }
                again = 1;
                continue;
            }
        }
        if (first_fmt == IQP_FMT_PAIR55) g_rx = &OFDM_RX[OFDM_RX_V4];      /* only v4 takes it */
        /* the display says what runs, not what was asked for */
        __atomic_store_n(&g_rx_shown, first_fmt == IQP_FMT_PAIR55 ? rx | RX_PAIR : rx & ~RX_PAIR, __ATOMIC_RELAXED);
        radio_stats_t first_st;
        radio_stats(&first_st);
        const uint32_t r_rate = (first_fmt == IQP_FMT_PAIR55 || first_fmt == IQP_FMT_IQ88_27M || first_fmt == IQP_FMT_IQ66_27M || first_fmt == IQP_FMT_IQ44_27M) ? RADIO_RATE_OFDM27 :
                                (first_fmt == IQP_FMT_IQ44_30M) ? RADIO_RATE_OFDM30 : RADIO_RATE_OFDM20;
        const int is_hw27 = (first_st.hw27 != 0u);
        const char *bw_tag = (first_fmt == IQP_FMT_PAIR55) ? "bw5-30M-pair" : (first_fmt == IQP_FMT_IQ88_27M) ? "bw5-27M-cp88" :
                             (first_fmt == IQP_FMT_IQ66_27M && is_hw27) ? "bw5-27M-hw66" :
                             (first_fmt == IQP_FMT_IQ66_27M && cur_div) ? "bw5-27M-mrc4" :
                             (first_fmt == IQP_FMT_IQ66_27M) ? "bw5-27M-cp66" :
                             (first_fmt == IQP_FMT_IQ44_27M) ? (is_hw27 ? "bw5-27M-hw" : "bw5-27M-cp") :
                             (first_fmt == IQP_FMT_IQ44_30M) ? "bw5-30M" : "bw5-20M";
        const char *fmt_tag = (first_fmt == IQP_FMT_PAIR55) ? "PAIR55" : (first_fmt == IQP_FMT_IQ88_27M) ? "IQ88" :
                              (first_fmt == IQP_FMT_IQ66_27M) ? "IQ66" : "IQ44";

        ofdm_frontend_t *fe = g_rx->create(r_rate, 0.0, 8, band);
        ofdm_resampler_t rs;
        if (!fe || ofdm_resampler_init(&rs, r_rate, 0.0, band) < 0) {
            if (fe) g_rx->destroy(fe);
            radio_done();
            radio_stop();
            break;
        }
        rs.frame_mean = (rx & RX_DC) != 0;
        if (g_rx == &OFDM_RX[OFDM_RX_V4] && (rx & RX_LOOK_SHORT)) ofdm_frontend_set_look(fe, LOOK_SHORT);
        lctx.fe = fe;
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);

        fe_worker_t wk;
        memset(&wk, 0, sizeof wk);
        pthread_mutex_init(&wk.mu, NULL);
        pthread_cond_init(&wk.cv, NULL);
        wk.cap = ofdm_resampler_capacity(&rs, RADIO_FRAME_MAX);
        pic_worker_t pic;
        memset(&pic, 0, sizeof pic);
        pthread_mutex_init(&pic.mu, NULL);
        pic.lctx = &lctx;
        ps_init(&pic.ps);
        pthread_t pic_th;
        pthread_create(&pic_th, NULL, pic_worker_fn, &pic);
        g_rx->set_row_cb(fe, on_live_row, &pic);
        g_rx->set_doubt(fe, doubt_mode());

        /* Run unpack/DC on run_live main thread (prio 7) so fe_worker_fn (prio 6) only runs fe_track. */
        const int direct_iq44 = 0;
        wk.direct_iq44 = direct_iq44;
        wk.iq_fmt = first_fmt;
        wk.rs = &rs;
        wk.fe = fe;
        wk.pic = &pic;
#if defined(__aarch64__)
        ofdm_pair_rs_init(&wk.pair_rs);
        wk.use_f16 = (!direct_iq44 && rs.up == 1 && rs.down == 1 && rs.cycles_per_sample == 0.0);
#endif
        for (int s = 0; s < FE_Q_SLOTS; s++) {
            if (direct_iq44) wk.iq_buf[s] = (uint8_t *)malloc(RADIO_FRAME_MAX);
#if defined(__aarch64__)
            else if (wk.use_f16) wk.buf_f16[s] = (ofdm_cf16_t *)malloc(wk.cap * sizeof(ofdm_cf16_t));
#endif
            else wk.buf[s] = (ofdm_cf_t *)malloc(wk.cap * sizeof(ofdm_cf_t));
        }
        pthread_t fe_th;
        pthread_create(&fe_th, NULL, fe_worker_fn, &wk);

        uint64_t last_ui = 0, last_log = now_us(), last_hud = last_log, last_agc = last_log;     /* last_agc: agc_flown.h's */
        static agc_t agc;
        uint32_t gains = 0, low = 0, clipped = 0;   /* changes; frames since the last log line under 160 and clipping */
        agc_reset(&agc, last_log);
        uint32_t last_peak = 0, usb_frames = 0, prev_usb = 0;
        link_evm_t evm_was = { { 0 } };
        uint32_t lag_max = 0;       /* us, since the last log line */
        unsigned feq_max = 0;
        block_late_t late; memset(&late, 0, sizeof late);
        uint64_t us_unpack = 0, n_unpack = 0;
        double n_syms = 0.0, syms_all = 0.0;
        doubt_guard_t dguard;
        dg_init(&dguard);
        __atomic_store_n(&g_doubt_low, 0, __ATOMIC_RELAXED);
        ofdm_status_t cost_was; memset(&cost_was, 0, sizeof cost_was);
        int checked_start = 0;
        write_home_status("amber", "Searching", detail, "Search", 0);
        uint64_t locked_us = now_us();
        static FILE *dump;
        static int dumped;
        static uint64_t dump_bytes, dump_limit;
        if (!dumped && getenv("OFDM_DUMP")) {
            dump = fopen(getenv("OFDM_DUMP"), "wb");
            dumped = 1;
            long mb = getenv("OFDM_DUMP_MB") ? atol(getenv("OFDM_DUMP_MB")) : 16L;
            if (mb < 1L) mb = 1L;
            if (mb > 512L) mb = 512L;
            dump_limit = (uint64_t)mb << 20;
        }
        int cur_ant = cur_div ? (int)((first_f->u.h.fmt >> 4) & 3u) : ant;
        ant = cur_ant;
        int pending_ant_sw = 0, div_restart = 0, radio_dead = 0;
        unsigned strange = 0;       /* frames in a row in a format that this tune is not for */
        fprintf(stderr, "open_ofdm: receiver %s%s%s%s\n", g_rx->name, rx & RX_DC ? ", DC per frame" : "", rx & RX_LOOK_SHORT ? ", looks ahead less" : "",
                rx & RX_ANT_FAST && cur_div && first_fmt == IQP_FMT_IQ66_27M && !is_hw27 ? ", antenna weights every frame" : "");
        fprintf(stderr, "open_ofdm: tuned %d MHz (%s, %.2f MS/s %s, %s, nco=%d, gain %d dB, %s antenna %d)\n",
                freq_mhz, ofdm_band_name(band), (double)r_rate / 1e6, fmt_tag, bw_tag,
                (r_flags & IQP_F_NCO_500K) ? 1 : 0, cur_gain,
                cur_div ? (is_hw27 || eff_bw == 20 || eff_bw == 30 ? "div" : "quad") : "single", ant);

        while (!g_stop) {
            int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
            if (delta != 0) {
                ch_idx = ofdm_ch_step(ch_idx, delta);
                freq_mhz = OFDM_CH[ch_idx].freq_mhz;
                ch_notice_set(ch_idx);
                break; /* retune */
            }
            if (__atomic_exchange_n(&g_div_changed, 0, __ATOMIC_RELAXED)) { div_restart = 1; break; }
            if (__atomic_load_n(&g_rx_want, __ATOMIC_RELAXED) != rx) { div_restart = 1; break; }
            radio_frame_t *f = first_f ? first_f : radio_next(250);
            first_f = NULL;
            if (f) {
                const uint64_t lag = now_us() - f->t_us;     /* how far behind the USB reader this thread is */
                if (lag > lag_max) lag_max = (uint32_t)lag;
                const unsigned q = wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE);
                if (q > feq_max) feq_max = q;
                bl_block(&late, f->t_us, f->u.h.n, f->u.h.lost, (double)r_rate * 1e-6);
                n_syms += f->u.h.n * (ofdm_band_msps(band) * 1e6 / r_rate) / OFDM_T;
                syms_all += f->u.h.n * (ofdm_band_msps(band) * 1e6 / r_rate) / OFDM_T;
            }
            if (!f) {
                radio_stats_t rst;
                radio_stats(&rst);
                if (rst.failed) {
                    fprintf(stderr, "open_ofdm: radio stream failed (frames=%u restarts=%u)\n", rst.frames, rst.restarts);
                    radio_dead = 1;
                    break;
                }
                /* not one sample: the last picture stands still and must not pass for a live one */
                const uint64_t t = now_us(), shown_at = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                if (t > shown_at && t - shown_at >= 700000u && t - last_ui >= 250000u) {
                    last_ui = t;
                    draw_status_screen(&lctx, "PICTURE LOST", HUD_RED, "The radio went silent - waiting for it...", NULL);
                }
                continue;
            }
            uint16_t n = f->u.h.n;
            last_peak = f->u.h.peak;
            const uint32_t epoch = f->gain_epoch;
            low += last_peak < 160u; clipped += last_peak >= AGC_CLIP;
            usb_frames++;
            if (!checked_start && usb_frames == 256u) {
                checked_start = 1;
                radio_stats_t rst;
                radio_stats(&rst);
                if (!retried_ring && rst.packed && rst.ring_lost * 4u > rst.packed) {
                    fprintf(stderr, "open_ofdm: high initial ring loss (%.0f%%), restarting stream\n",
                            rst.ring_lost * 100.0 / (double)(rst.packed + rst.ring_lost));
                    again = 1;
                    retried_ring = 1;
                    radio_done();
                    break;
                }
            }
            const size_t plen = iqp_payload_bytes(f->u.h.fmt, n);
#if defined(__aarch64__)
            const int takes = first_fmt == IQP_FMT_PAIR55 ? wk.use_f16 && ofdm_pair_takes(f->u.h.fmt, n, wk.cap / 2u)
                                                          : (f->u.h.fmt & IQP_FMT_MASK) != IQP_FMT_PAIR55;
#else
            const int takes = (f->u.h.fmt & IQP_FMT_MASK) != IQP_FMT_PAIR55;
#endif
            if (!takes) {                       /* left out; if it stays so the channel is tuned anew, for what comes now */
                const unsigned is = f->u.h.fmt & IQP_FMT_MASK;
                radio_done();
                wk.drops++;
                if (++strange < 256u) continue;
                fprintf(stderr, "open_ofdm: the radio sends format %u, tuned for %u: tuning anew\n", is, first_fmt);
                again = 1;
                break;
            }
            strange = 0;
            if (cur_div) {
                const int new_ant = (int)((f->u.h.fmt >> 4) & 3u);
                if (new_ant != cur_ant) {
                    const int old_ant = cur_ant;
                    cur_ant = ant = new_ant;
                    if ((first_fmt != IQP_FMT_IQ66_27M && first_fmt != IQP_FMT_PAIR55) || is_hw27) {
                        fprintf(stderr, "open_ofdm: antenna switch %d -> %d\n", old_ant, new_ant);
                        ofdm_resampler_reset_dc(&rs);
                        pending_ant_sw = 1;
                    }
                    ofdm_status_t ast_sw;
                    g_rx->status(fe, &ast_sw);
                    hud_update_state(last_peak, cur_gain, ant, ast_sw.locked, ast_sw.mode, ast_sw.evm_db, ch_idx);
                }
            }
            uint64_t now = now_us();
            if (dump && (dump_bytes > 0u ||
                         (now - lctx.tuned_us >= 800000u && f->u.h.peak >= 200u && f->u.h.peak <= 1350u) ||
                         (now - lctx.tuned_us >= 1500000u && f->u.h.peak >= 150u))) {
                const size_t wlen = sizeof(struct iqp_frame_hdr) + plen;
                if (fwrite(f->u.bytes, 1, wlen, dump) == wlen) dump_bytes += wlen;
                if (dump_bytes >= dump_limit) {
                    fclose(dump);
                    dump = NULL;
                    fprintf(stderr, "open_ofdm: dump done (%llu MiB)\n", (unsigned long long)(dump_bytes >> 20));
                }
            }

            int full = (wk.wr - __atomic_load_n(&wk.rd, __ATOMIC_ACQUIRE)) >= FE_Q_SLOTS;
            unsigned slot = wk.wr % FE_Q_SLOTS;
            if (!full) {
                const uint64_t unpack0 = now_us();
                wk.ant_changed[slot] = (uint8_t)pending_ant_sw;
                wk.came_us[slot] = f->t_us;
                pending_ant_sw = 0;
                if (direct_iq44) {
                    memcpy(wk.iq_buf[slot], f->u.bytes + sizeof(struct iqp_frame_hdr), plen);
                    wk.len[slot] = n;
                    wk.iq_shift[slot] = f->u.h.shift;
#if defined(__aarch64__)
                } else if (first_fmt == IQP_FMT_PAIR55) {
                    memcpy(&wk.pair_w[slot], f->u.bytes + sizeof(struct iqp_frame_hdr), sizeof wk.pair_w[slot]);
                    wk.len[slot] = ofdm_pair_resample(&wk.pair_rs, f->u.bytes + sizeof(struct iqp_frame_hdr) + sizeof wk.pair_w[slot], n,
                                                      wk.buf_f16[slot], wk.buf_f16[slot] + wk.cap / 2u);
                } else if (wk.use_f16) {
                    const uint8_t sfmt = f->u.h.fmt & IQP_FMT_MASK;
                    wk.len[slot] = (sfmt == IQP_FMT_IQ88_27M)
                                 ? ofdm_resampler_process_iq88_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot])
                                 : (sfmt == IQP_FMT_IQ66_27M)
                                 ? ofdm_resampler_process_iq66_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot])
                                 : ofdm_resampler_process_iq44_f16(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf_f16[slot]);
#endif
                } else {
                    const uint8_t sfmt = f->u.h.fmt & IQP_FMT_MASK;
                    wk.len[slot] = (sfmt == IQP_FMT_IQ88_27M)
                                 ? ofdm_resampler_process_iq88(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot])
                                 : (sfmt == IQP_FMT_IQ66_27M)
                                 ? ofdm_resampler_process_iq66(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot])
                                 : ofdm_resampler_process_iq44(&rs, f->u.bytes + sizeof(struct iqp_frame_hdr), n, f->u.h.shift, wk.buf[slot]);
                }
                radio_done();
                us_unpack += now_us() - unpack0; n_unpack++;
                __atomic_store_n(&wk.wr, wk.wr + 1u, __ATOMIC_SEQ_CST);
                /* (both in one order for all: an acquiring load may pass the store before it, and the worker slept on) */
                if (__atomic_load_n(&wk.fe_waits, __ATOMIC_SEQ_CST)) {
                    pthread_mutex_lock(&wk.mu);
                    pthread_cond_signal(&wk.cv);
                    pthread_mutex_unlock(&wk.mu);
                }
            } else {
                radio_done();
                wk.drops++;
            }

            /* Periodic HUD snapshot (150 ms); the gain follows every frame (agc.h). */
            ofdm_status_t ast;
            int have_ast = 0;
            if (now - last_hud >= 150000u) {
                last_hud = now;
                cells_rec_poll(cells_wish, __atomic_load_n(&g_cells, __ATOMIC_RELAXED));
                g_rx->set_doubt(fe, doubt_mode());
                g_rx->status(fe, &ast);
                have_ast = 1;
                if (rx_grades() && (__atomic_load_n(&g_conceal, __ATOMIC_RELAXED) || __atomic_load_n(&g_hide, __ATOMIC_RELAXED))) {
                    const int turn = dg_step(&dguard, now, wk.drops, ast.eq_us, (uint64_t)syms_all);
                    if (turn) {
                        __atomic_store_n(&g_doubt_low, dguard.low, __ATOMIC_RELAXED);
                        g_rx->set_doubt(fe, doubt_mode());
                        fprintf(stderr, "open_ofdm: doubts %s (equalizer %s, fall %u, next calm %.1f s)\n", turn > 0 ? "graded -> sign" : "sign -> graded",
                                turn > 0 ? "behind" : "has time", dguard.falls, dguard.need * DG_WINDOW_US * 1e-6);
                    }
                } else if (dguard.started) {
                    dg_init(&dguard);
                    __atomic_store_n(&g_doubt_low, 0, __ATOMIC_RELAXED);
                }
                radio_stats_t hrst;
                radio_stats(&hrst);
                for (int a = 0; a < 4; a++) __atomic_store_n(&g_hud_ant_pwr[a], hrst.ant_pwr[a], __ATOMIC_RELAXED);
                hud_update_state(last_peak, cur_gain, ant, ast.locked, ast.mode, ast.evm_db, ch_idx);
                if (ast.locked && ast.frames >= BAND_FRAMES) band_memo_seen(&memo, freq_mhz, band);
                if (ast.locked && ast.frames) {
                    osd_to_log(g_rx->osd(fe), now);
                    const int down = osd_disarmed(g_rx->osd(fe));
                    if (down || __atomic_load_n(&g_ground, __ATOMIC_RELAXED) >= 0) __atomic_store_n(&g_ground, down, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_armed, armed_step(&armed, g_rx->osd(fe), freq_mhz, now), __ATOMIC_RELAXED);
                }
                if (!__atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED)) g_rec_switch = (rec_switch_t){ -1, -1, 0 };
                else if (ast.locked && rec_switch_step(&g_rec_switch, rec_switch_read(g_rx->osd(fe)), 3)) {
                    fprintf(stderr, "open_ofdm: record switch %s\n", g_rec_switch.is ? "on" : "off");
                    last_log = 0;       /* the status file now, not in 2 s */
                }
                __atomic_store_n(&g_hud_rec_sw, g_rec_switch.is, __ATOMIC_RELAXED);
            }
            if (rx_id == OFDM_RX_FLOWN) {           /* as it was, the wait for a lock with it */
                if (!have_ast && agc_flown_asks(last_peak, now - last_agc)) {
                    g_rx->status(fe, &ast);
                    have_ast = 1;
                }
                if (have_ast && agc_flown_due(last_peak, now - last_agc, ast.locked)) {
                    last_agc = now;
                    const int ng = agc_flown_gain(last_peak, ast.locked, cur_gain, RADIO_GAIN_MIN, 35);
                    if (ast.locked) locked_us = now;
                    else if (now - locked_us > 3000000u) { again = 1; break; }
                    if (ng != cur_gain) { cur_gain = ng; radio_gain(cur_gain); gains++; }
                }
            } else {
                const int ng = agc_step(&agc, last_peak, epoch, now, cur_gain, RADIO_GAIN_MIN, 35);
                if (ng != cur_gain) { cur_gain = ng; radio_gain(cur_gain); gains++; }
                if (have_ast) {
                    if (ast.locked) locked_us = now;
                    else if (now - locked_us > 3000000u) { again = 1; break; }
                }
            }
            const uint64_t now_ui = now_us();
            const uint64_t last_f = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
            const uint64_t shown_f = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
            const uint64_t grace_us = shown_f ? 1500000u : 500000u;
            if (now_ui - last_ui >= 250000u && (last_f == 0u || (now_ui > last_f && now_ui - last_f >= grace_us))) {
                last_ui = now_ui;
                ofdm_status_t st;
                g_rx->status(fe, &st);
                live_info_t in = { .gain_db = cur_gain, .peak = last_peak, .sync = st.acq_cp >= 0.5f,
                                   .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                const int waited = now_ui - lctx.tuned_us > 4000000u;
                char nopic[96];
                const char *hint = panel_hides() ? HINT_PANEL : st.locked ? HINT_WHOLE
                                 : !waited ? HINT_LOOKING
                                 : in.sync ? "Signal seen, no lock yet - come closer, or check the VTX is set to OpenOFDM"
                                 : est_dbm(last_peak, cur_gain) > -85 ? (band == OFDM_BAND_WIDE ? "Signal too weak, or a mode this engine does not receive - check the VTX mode" : "Set the VTX to 540p60, narrow band")
                                 : hint_no_picture(nopic, sizeof nopic, freq_mhz);
                draw_status_screen(&lctx, shown_f ? "PICTURE LOST" : st.locked ? "LOCKED" : "SEARCHING",
                                   shown_f ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
            }
            if (now - last_log >= 2000000u) {
                last_log = now;
                ofdm_status_t st;
                g_rx->status(fe, &st);
                radio_stats_t rst;
                radio_stats(&rst);
                uint32_t df = usb_frames - prev_usb; prev_usb = usb_frames;
                const uint64_t log_shown = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
                /* cyc: the hook's packer, core cycles a sample; its budget at 620 MHz and 20.48 MS/s is about 30 */
                char logline[1590], pt[520], lk[128], cost[112];
                /* blk: how late the radio's blocks come (block_late.h), mean and longest; cost: the unpacking of a block and the
                 * tracking, turning and equalizing of a symbol, us, with what interrupted them. A symbol lasts 39 us */
                double late_mean, late_most;
                bl_take(&late, &late_mean, &late_most);
                const double per = n_syms > 0.0 ? 1.0 / n_syms : 0.0;
                snprintf(cost, sizeof cost, " blk=%.2f/%.2fms cost=%.0f/%.1f/%.1f/%.1fus", late_mean * 1e-3, late_most * 1e-3,
                         n_unpack ? (double)us_unpack / (double)n_unpack : 0.0, (double)(st.track_us - cost_was.track_us) * per,
                         (double)(st.rot_us - cost_was.rot_us) * per, (double)(st.eq_us - cost_was.eq_us) * per);
                cost_was = st;
                n_syms = 0.0; us_unpack = n_unpack = 0;
                pic_times(&pic, pt, sizeof pt);
                link_line(&pic, &st.evm, &evm_was, lk, sizeof lk);
                snprintf(logline, sizeof logline,
                         "open_ofdm: %dMHz ant=%d usb/2s=%u ovr=%u rlost=%llu qdrop=%u cyc=%.1f ucyc=%.1f cpcyc=%.1f g=%ddB pk=%u locked=%d conj=%d cp=%.2f hr=%.2f pil=%.2f d=%d mode=%s frames=%llu shown=%llu rep=%llu evm=%.1fdB pauses=%u paused=%llu drop=%llu apwr=%u,%u,%u,%u %s lag=%.1fms feq=%u osd=%d/%llu/%llu st=%02x/%u gains=%u low=%u clip=%u stall=%u/%u rx=%s dc=%d%s%s\n",
                         freq_mhz, ant, df, rst.overruns, (unsigned long long)rst.ring_lost, wk.drops,
                         rst.packed ? (double)rst.pack_cycles / (double)rst.packed : 0.0,
                         rst.packed ? (double)rst.usb_cycles / (double)rst.packed : 0.0,
                         rst.packed ? (double)rst.cp_cycles / (double)rst.packed : 0.0,
                         cur_gain, last_peak, st.locked, st.conj, st.acq_cp, st.acq_hole, st.acq_pil, st.acq_d,
                         st.mode ? st.mode->name : "?",
                         (unsigned long long)st.frames, (unsigned long long)log_shown,
                         (unsigned long long)__atomic_load_n(&pic.ps.replaced, __ATOMIC_RELAXED), st.evm_db,
                         rst.pauses, (unsigned long long)rst.paused, (unsigned long long)st.dropped,
                         rst.ant_pwr[0], rst.ant_pwr[1], rst.ant_pwr[2], rst.ant_pwr[3],
                         pt, lag_max * 1e-3, feq_max,
                         __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED), (unsigned long long)g_rx->osd(fe)->packets,
                         (unsigned long long)g_rx->osd(fe)->bad, g_rx->osd(fe)->have_status ? g_rx->osd(fe)->status[0] : 0,
                         g_rx->osd(fe)->status_repeats, gains, low, clipped, rst.restarts, rv.all, g_rx->name, rs.frame_mean, cost, lk);
                low = clipped = 0;
                if (remove(SHOT_DIR "shot.req") == 0) __atomic_store_n(&g_shot, 1, __ATOMIC_RELAXED);
                lag_max = 0; feq_max = 0;
                if (g_later.running) later_to(LATER_LOG, "", logline, 0);
                else fputs(logline, stderr);
                if (st.locked) {
                    char val[64];
                    snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "OFDM", -st.evm_db);
                    write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                } else {
                    write_home_status("amber", "Searching", detail, "Wait", 0);
                }
            }
        }
        hud_update_state(0u, cur_gain, ant, 0, NULL, 0.0, ch_idx);
        /* the same camera is looked for again: the panel stays as it is, changing it would make it black twice */
        pthread_mutex_lock(&G.mu);
        G.keep = !g_stop && lctx.freq_mhz == freq_mhz && (again || div_restart || radio_dead);
        if (!G.keep) __atomic_store_n(&g_ground, -1, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&G.mu);
        pthread_mutex_lock(&wk.mu);
        wk.stop = 1;
        pthread_cond_signal(&wk.cv);
        pthread_mutex_unlock(&wk.mu);
        pthread_join(fe_th, NULL);
        g_rx->destroy(fe);
        lctx.fe = NULL;
        ps_stop(&pic.ps);
        pthread_join(pic_th, NULL);
        ps_free(&pic.ps);
        pthread_mutex_destroy(&pic.mu);
        __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        for (int s = 0; s < FE_Q_SLOTS; s++) {
            free(wk.buf[s]);
#if defined(__aarch64__)
            free(wk.buf_f16[s]);
#endif
            free(wk.iq_buf[s]);
        }
        pthread_mutex_destroy(&wk.mu);
        pthread_cond_destroy(&wk.cv);
        ofdm_resampler_free(&rs);
        radio_stop();
        if (radio_dead && !g_stop) {
            hook_now = hook_usual(hook_path, hook_now, &swapped);
            if (live_revive(&lctx, &rv, hook_now, detail, &loaded_here) < 0) break;
            again = 1;
            continue;
        }
        if (lctx.freq_mhz == freq_mhz && !again && !div_restart) break; /* exited due to stop or failure, not retune */
    }

    cells_rec_end();                                           /* the file is closed while the radio is restored */
    radio_close();
    if (loaded_here) {
        draw_status_screen(&lctx, "STOPPING", HUD_WHITE, "Giving the radio back to the goggles...", NULL);
        fprintf(stderr, "open_ofdm: restoring stock O4 radio firmware\n");
        radio_stock(1);
    }

out_screen:
    cells_rec_stop();
    hud_stop();
    __atomic_store_n(&g_live, NULL, __ATOMIC_RELEASE);
    if (lctx.screen_ok) screen_close();
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    later_stop();
    write_home_status("grey", "Off", "Stock O4 restored", "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

#define ASSET(name) (TG_PATH_CURRENT "/mods/open_ofdm/assets/" name)

/* ---- Live receiver, DSP engine (ap_ofdm + cp_ofdm + CEVA-XC DSP demodulate on Sparrow2; from upstream's run_live_s2) ---- */
typedef struct {
    const char *ap, *cp, *l1c, *boot, *rpc;     /* l1c: the standalone L1C firmware instead of DJI's */
    int ants;                                   /* 2, or 4: needs l1c, all four antennas at any setting, 27 MS/s only */
    int upstream;                               /* "DSP 4 antennas (upstream)": ofdm_dsp_set_upstream */
} dsp_files_t;

static int dsp_load_files(const dsp_files_t *f) {
    if (f->ants == 4) return radio_load_s2_lite_cp(f->ap, f->l1c, f->cp, &g_stop);
    return f->l1c ? radio_load_s2_lite(f->ap, f->l1c, &g_stop) : radio_load_s2(f->ap, f->cp, &g_stop);
}

/* The firmware's switches, to compare them on the bench; its defaults are s2_radio.c's */
static int dsp_option(s2_stream_opts_t *o, const char *name, const char *v) {
    const struct { const char *name; int *to; } T[] = {
        { "--iqmc", &o->iqmc_mode }, { "--track", &o->track }, { "--slip", &o->slip }, { "--level", &o->level },
        { "--catchup", &o->catchup }, { "--keep-shift", &o->keep_shift }, { "--skip-ahead", &o->skip_ahead },
        { "--agc-peaks", &o->agc_peaks }, { "--gain-hold", &o->gain_hold_db },
    };
    for (size_t i = 0; i < sizeof T / sizeof *T; i++) if (!strcmp(name, T[i].name)) { *T[i].to = atoi(v); return 1; }
    if (!strcmp(name, "--lo-offset-khz")) { (void)radio_set_s2_lo_khz(atoi(v)); return 1; }
    return 0;
}

/* dev.conf cpu_awake: no core falls into a sleep that it takes long to wake from, for as long as this program runs */
static void stay_awake(void) {
    static int fd = -1;                         /* the wish holds while the file is open */
    const int32_t us = 0;
    if (fd < 0) fd = open("/dev/cpu_dma_latency", O_WRONLY | O_CLOEXEC);
    const int ok = fd >= 0 && write(fd, &us, sizeof us) == (ssize_t)sizeof us;
    fprintf(stderr, "open_ofdm: processor kept awake: %s\n", ok ? "yes" : strerror(errno));
}

static void read_for(int ms) {                  /* a message's time on the panel; BACK ends it */
    for (; ms > 0 && !g_stop; ms -= 50) usleep(50000);
}

/* The radio with the DSP engine's firmware, open. Always loaded afresh: what an earlier run left is in no known state.
 * -1: given up or g_stop; the radio is closed and in pieces, radio_stock() has to follow */
static int dsp_load(live_ctx_t *ctx, const dsp_files_t *f) {
    for (int t = 1; t <= 3 && !g_stop; t++) {
        fprintf(stderr, "open_ofdm (s2): loading %s, %s, try %d of 3\n", f->ap, f->l1c ? f->l1c : f->cp, t);
        if (dsp_load_files(f) == 0) {
            draw_status_screen(ctx, "STARTING", HUD_WHITE, "Starting the DSP engine...", NULL);
            if (s2_radio_open(f->boot, f->rpc) == 0) return 0;
        }
        if (t < 3 && !g_stop) draw_status_screen(ctx, "STARTING", HUD_WHITE, "Starting the radio again...", NULL);
    }
    return -1;
}

static void dsp_failed(live_ctx_t *ctx, const char *what) {
    if (g_stop) return;
    fprintf(stderr, "open_ofdm (s2): %s, giving up; the other engine is not tried (setting Reception engine)\n", what);
    write_home_status("red", "DSP failed", what, "Failed", 0);
    draw_status_screen(ctx, "DSP DID NOT START", HUD_RED, "DSP did not start - press BACK and try again; switch Engine to E3T if this repeats", NULL);
    read_for(6000);
}

/* What the packets tell about the firmware keeping up, since the last log line. Its own count of overruns comes only
 * when it stops: a lapped ring restarts its demodulator, which is a reset here. */
typedef struct { uint32_t next, got, lost, skips, resets; int have; } dsp_flow_t;

static void dsp_flow(dsp_flow_t *d, const struct s2_ofdm_sym_pkt *p) {
    const uint32_t gap = p->sym_idx - d->next;
    if (p->flags & S2_OFDM_SYM_FLAG_LOCK_RESET) d->resets++;
    else if (d->have && gap < 1u << 20) d->lost += gap;
    if (p->flags & S2_OFDM_SYM_FLAG_SKIP) d->skips++;
    d->next = p->sym_idx + 1u;
    d->have = 1;
    d->got++;
}

#define DSP_REVIVES 4           /* in a row, as REVIVE_MAX */

static int run_live_dsp(int freq_mhz, int band_sel, int use_nco, int gain_db, int show_osd, const dsp_files_t *files) {
    ofdm_band_t band = (band_sel == OFDM_BAND_NARROW) ? OFDM_BAND_NARROW : OFDM_BAND_WIDE;
    const char *run_dir = getenv("TG_RUN_DIR");
    if (run_dir && run_dir[0] && !isatty(STDERR_FILENO)) {
        char logp[256];
        snprintf(logp, sizeof logp, "%s/%s", run_dir, TG_OPEN_OFDM_LOG_FILE);
        if (freopen(logp, "a", stderr)) setvbuf(stderr, NULL, _IOLBF, 0);
    }

    char lockp[256], cells_wish[256];
    snprintf(cells_wish, sizeof cells_wish, "%s/%s", (run_dir && run_dir[0]) ? run_dir : "/tmp", CELLS_WISH);
    snprintf(lockp, sizeof lockp, "%s/view.lock", (run_dir && run_dir[0]) ? run_dir : "/tmp");
    int lock_fd = open(lockp, O_CREAT | O_RDWR | O_CLOEXEC, 0666);
    if (lock_fd >= 0 && one_view(lock_fd) < 0) {
        fprintf(stderr, "open_ofdm: another instance is already running\n");
        close(lock_fd);
        return 1;
    }
    unlink(cells_wish);                                        /* left by a viewer that was killed */
    unlink(run_path(lockp, sizeof lockp, PANEL_FILE));         /* as in run_live */

    ofdm_settings_t set;
    const char *cfg_path = TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE;
    ofdm_settings_read(cfg_path, &set);
    hud_ui_read(cfg_path);                                     /* (the status page before the HUD runs) */
    if (!set.read) set.osd = show_osd;
    int back = 0;               /* the stock radio at the end: 0, or -1 */
    on_hud_settings(&set);
    __atomic_store_n(&g_rx_shown, RX_DSP, __ATOMIC_RELAXED);
    g_rx = &OFDM_RX_DSP;
    fprintf(stderr, "open_ofdm (s2): engine DSP%s\n", files->ants == 4 ? ", 4 antennas" : "");
    s2_radio_set_stop(&g_stop);

    live_ctx_t lctx = { .freq_mhz = freq_mhz, .band = band };
    pthread_mutex_init(&lctx.screen_mu, NULL);
    keys_start();
    later_start();
    first_in_line(6);
    draw_status_screen(&lctx, "STARTING", HUD_WHITE, "Starting the radio...", NULL);
    if (!lctx.screen_ok) {
        fprintf(stderr, "open_ofdm: failed to open display\n");
        goto out_screen;
    }
    ch_conf_load();
    __atomic_store_n(&g_live, &lctx, __ATOMIC_RELEASE);
    hud_start(hud_sample, cfg_path, on_hud_settings);

    const char *eng = files->ants == 4 ? "DSP 4 ant." : "DSP";
    char detail[96];
    snprintf(detail, sizeof detail, "%s %d MHz (%s %s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band), eng);
    if (files->ants == 4 && band == OFDM_BAND_NARROW) {         /* the radio is still DJI's */
        fprintf(stderr, "open_ofdm (s2): not started: 4 antennas receive the wide band only\n");
        write_home_status("red", "DSP failed", "4 antennas: wide band only", "Failed", 0);
        draw_status_screen(&lctx, "NO NARROW BAND", HUD_RED, "DSP receives the wide band only - set Band to wide, or Engine to E3T for 540p60", NULL);
        read_for(6000);
        goto out_screen;
    }
    write_home_status("amber", "Starting", detail, "Start", 0);

    if (dsp_load(&lctx, files) < 0) {
        dsp_failed(&lctx, "the radio did not start");
        goto out_radio;
    }

    int ch_idx = ofdm_ch_index(freq_mhz);
    if (ch_idx < 0) ch_idx = 0;
    unsigned revived = 0, in_a_row = 0;
    uint64_t loaded_us = now_us();

    armed_t armed = { 0 };
    while (!g_stop) {
        lctx.freq_mhz = freq_mhz;
        lctx.band = band;
        lctx.tuned_us = now_us();
        /* 0, 1: one or two antennas, 4: four, s2_radio.c's meaning */
        const int ant_mode = files->ants == 4 ? 4 : __atomic_load_n(&g_diversity, __ATOMIC_RELAXED) ? 1 : 0;
        const int n_ants = ant_mode == 4 ? 4 : ant_mode ? 2 : 1;
        __atomic_store_n(&g_div_changed, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_hud_ants, ant_mode == 4 ? 0x0fu : ant_mode ? 0x0cu : 0x04u, __ATOMIC_RELAXED);
        if (armed.freq != freq_mhz) __atomic_store_n(&g_armed, -1, __ATOMIC_RELAXED);      /* another quad */
        hud_update_state(0u, gain_db, 2, 0, NULL, 0.0, ch_idx);
        snprintf(detail, sizeof detail, "%s %d MHz (%s %s)", ofdm_ch_label(freq_mhz), freq_mhz, ofdm_band_name(band), eng);
        draw_status_screen(&lctx, "TUNING", HUD_WHITE, "Tuning to the channel...", NULL);

        int dead = s2_radio_tune(freq_mhz, band == OFDM_BAND_NARROW, ant_mode, gain_db, use_nco, 1) < 0 ||
                   s2_radio_start(ant_mode, 1) < 0;
        if (dead) fprintf(stderr, "open_ofdm (s2): tune/start failed at %d MHz\n", freq_mhz);

        ofdm_frontend_t *fe = dead ? NULL : ofdm_dsp_create(band);
        if (!dead && !fe) break;
        ofdm_dsp_set_upstream(fe, files->upstream);
        int div_restart = 0;
        if (!dead) {
            lctx.fe = fe;
            __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);

            pic_worker_t pic;
            memset(&pic, 0, sizeof pic);
            pthread_mutex_init(&pic.mu, NULL);
            pic.lctx = &lctx;
            ps_init(&pic.ps);
            pthread_t pic_th;
            pthread_create(&pic_th, NULL, pic_worker_fn, &pic);
            ofdm_dsp_set_row_cb(fe, on_live_row, &pic);

            static FILE *dump;
            static int dumped;
            static uint64_t dump_bytes, dump_limit;
            if (!dumped && getenv("OFDM_DUMP")) {
                dump = fopen(getenv("OFDM_DUMP"), "wb");
                dumped = 1;
                long mb = getenv("OFDM_DUMP_MB") ? atol(getenv("OFDM_DUMP_MB")) : 16L;
                if (mb < 1L) mb = 1L;
                if (mb > 512L) mb = 512L;
                dump_limit = (uint64_t)mb << 20;
            }

            write_home_status("amber", "Searching", detail, "Search", 0);
            uint64_t last_ui = 0u, last_hud = now_us(), last_log = last_hud, logged = last_hud, log_drop = 0u;
            dsp_flow_t flow = { 0 };
            float last_bpwr = 0.0f;
            double bpwr_sum = 0.0;
            uint32_t not_good = 0;
            link_evm_t evm_was = { { 0 } };
            ofdm_dsp_count_t cw = { 0 };
            static rl_t rl;                 /* stays empty with an image that says nothing (rxlog.h) */
            memset(&rl, 0, sizeof rl);
            int rl_odd = 0;
            /* dsp_watch.h: 4-antenna images, upstream's too (it sticks the same way); OFDM_WATCHDOG=0 turns it off */
            const char *wd_env = getenv("OFDM_WATCHDOG");
            const int wd_on = ant_mode == 4 && !(wd_env && wd_env[0] == '0');
            dsp_watch_t wd;
            dw_start(&wd, now_us());

            while (!g_stop) {
                int delta = __atomic_exchange_n(&g_ch_delta, 0, __ATOMIC_RELAXED);
                if (delta != 0) {
                    ch_idx = ofdm_ch_step(ch_idx, delta);
                    freq_mhz = OFDM_CH[ch_idx].freq_mhz;
                    ch_notice_set(ch_idx);
                    break;
                }
                if (__atomic_exchange_n(&g_div_changed, 0, __ATOMIC_RELAXED) && ant_mode != 4) { div_restart = 1; break; }

                size_t cnt = 0u;
                const struct s2_ofdm_sym_pkt *pkts = s2_radio_next(200, &cnt);
                if (!pkts) {
                    s2_radio_stats_t rst;
                    s2_radio_stats(&rst);
                    if (rst.failed) { dead = 1; break; }
                    /* not one symbol: the last picture stands still and must not pass for a live one */
                    const uint64_t t = now_us(), shown_at = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                    if (t > shown_at && t - shown_at >= 700000u && t - last_ui >= 250000u) {
                        last_ui = t;
                        draw_status_screen(&lctx, "PICTURE LOST", HUD_RED, "The radio went silent - waiting for it...", NULL);
                    }
                    continue;
                }

                if (dump) {
                    const size_t bytes = cnt * sizeof pkts[0];
                    if (fwrite(pkts, 1, bytes, dump) == bytes) dump_bytes += bytes;
                    if (dump_bytes >= dump_limit) {
                        fclose(dump);
                        dump = NULL;
                        fprintf(stderr, "open_ofdm (s2): dump done (%llu MiB)\n", (unsigned long long)(dump_bytes >> 20));
                    }
                }

                ofdm_dsp_came(fe, s2_radio_came());
                if (rl_chunk(&rl, pkts, cnt) < 0 && !rl_odd++)
                    fprintf(stderr, "open_ofdm (s2): rxlog of version %d, this viewer reads %u\n", rl.other, S2_RXLOG_VERSION);
                for (size_t i = 0; i < cnt; i++) {
                    if (pkts[i].magic != S2_OFDM_SYM_PKT_MAGIC) continue;
                    last_bpwr = pkts[i].band_pwr;
                    bpwr_sum += last_bpwr;
                    not_good += !(pkts[i].flags & S2_OFDM_SYM_FLAG_GOOD);
                    dsp_flow(&flow, &pkts[i]);
                    ofdm_dsp_push(fe, pkts[i].sym_idx, pkts[i].ph, pkts[i].flags, pkts[i].inner_q15, pkts[i].evm_q15,
                                  pkts[i].band_pwr, pkts[i].dl_iq, pkts[i].nib, on_live_frame, &pic);
                    double err;
                    const int bad = ofdm_dsp_last(fe, &err);
                    rl_symbol(&rl, pkts[i].sym_idx, pkts[i].flags & S2_OFDM_SYM_FLAG_LOCK_RESET, bad, err);
                    dw_sym(&wd, pkts[i].band_pwr, pkts[i].flags & S2_OFDM_SYM_FLAG_GOOD, err);
                }
                s2_radio_done();

                const uint64_t now = now_us();
                if (wd_on && dw_tick(&wd, now)) {
                    fprintf(stderr, "open_ofdm: watchdog reacquire: strong band (%.1f dB) but %.0f %% of the symbols worse than -6.5 dB "
                            "for %.2f s, starting the stream anew\n", wd.last_pwr_db, wd.last_bad, DW_SLICES * DW_SLICE_US * 1e-6);
                    div_restart = 1;
                    break;
                }
                uint32_t level = (last_bpwr > 1.0f) ? (uint32_t)sqrtf(last_bpwr) : 0u;    /* not the E3T engine's scale */
                if (level > 2048u) level = 2048u;
                ofdm_status_t st;
                if (now - last_hud >= 150000u) {
                    last_hud = now;
                    ofdm_dsp_set_doubt(fe, doubt_mode());
                    cells_rec_poll(cells_wish, __atomic_load_n(&g_cells, __ATOMIC_RELAXED));
                    ofdm_dsp_status(fe, &st);
                    hud_update_state(level, gain_db, 2, st.locked, st.mode, st.evm_db, ch_idx);
                    if (st.locked && st.frames) {
                        osd_to_log(ofdm_dsp_osd(fe), now);
                        const int down = osd_disarmed(ofdm_dsp_osd(fe));
                        if (down || __atomic_load_n(&g_ground, __ATOMIC_RELAXED) >= 0) __atomic_store_n(&g_ground, down, __ATOMIC_RELAXED);
                        __atomic_store_n(&g_armed, armed_step(&armed, ofdm_dsp_osd(fe), freq_mhz, now), __ATOMIC_RELAXED);
                    }
                    if (!__atomic_load_n(&g_rec_by_osd, __ATOMIC_RELAXED)) g_rec_switch = (rec_switch_t){ -1, -1, 0 };
                    else if (st.locked && rec_switch_step(&g_rec_switch, rec_switch_read(ofdm_dsp_osd(fe)), 3)) {
                        fprintf(stderr, "open_ofdm: record switch %s\n", g_rec_switch.is ? "on" : "off");
                        last_log = 0;       /* the status file now, not in 2 s */
                    }
                    __atomic_store_n(&g_hud_rec_sw, g_rec_switch.is, __ATOMIC_RELAXED);
                }

                const uint64_t last_f = __atomic_load_n(&lctx.last_frame_us, __ATOMIC_ACQUIRE);
                const uint64_t shown_f = __atomic_load_n(&lctx.shown_frames, __ATOMIC_RELAXED);
                const uint64_t grace_us = shown_f ? 1500000u : 500000u;
                if (now - last_ui >= 250000u && (last_f == 0u || (now > last_f && now - last_f >= grace_us))) {
                    last_ui = now;
                    ofdm_dsp_status(fe, &st);
                    live_info_t in = { .gain_db = gain_db, .peak = level, .sync = st.locked,
                                       .locked = st.locked, .video = 0, .evm_db = st.evm_db, .cp = st.acq_cp };
                    char nopic[96];
                    const char *hint = panel_hides() ? HINT_PANEL
                                     : st.locked ? HINT_WHOLE
                                     : (now - lctx.tuned_us > 4000000u) ? hint_no_picture(nopic, sizeof nopic, lctx.freq_mhz)
                                     : HINT_LOOKING;
                    draw_status_screen(&lctx, shown_f ? "PICTURE LOST" : st.locked ? "LOCKED" : "SEARCHING",
                                       shown_f ? HUD_RED : st.locked ? HUD_GREEN : HUD_AMBER, hint, &in);
                }

                if (now - last_log >= 2000000u) {
                    ofdm_dsp_status(fe, &st);
                    s2_radio_stats_t rst;
                    s2_radio_stats(&rst);
                    const ofdm_osd_t *osd = ofdm_dsp_osd(fe);
                    /* rt: of the symbols sent in this time how many arrived demodulated; 100 % is keeping up */
                    const double sent = (double)(now - logged) * ofdm_band_msps(band) / OFDM_T;
                    char logline[1500], pt[520], lk[128];
                    pic_times(&pic, pt, sizeof pt);
                    link_line(&pic, &st.evm, &evm_was, lk, sizeof lk);
                    /* pwr: the mean power in the band; ng: symbols the radio calls bad. pics: short of cells/of more than a
                     * row, with symbols kept that look like none (how many), with skipped ones (how many); symbols that came
                     * twice. ph: symbols with another pilot phase than the one due / times the count was changed */
                    ofdm_dsp_count_t c;
                    ofdm_dsp_count(fe, &c);
                    snprintf(logline, sizeof logline,
                             "open_ofdm (s2): %dMHz engine=dsp ants=%d rt=%.1f%% chunks/2s=%u rdrop=%u lost=%u skips=%u resets=%u revived=%u locked=%d mode=%s frames=%llu shown=%llu rep=%llu evm=%.1fdB drop=%llu(+%llu) level=%u %s osd=%d/%llu/%llu pwr=%.1fdB ng=%.1f%% pics=%llu/%llu kept=%llu(%llu) gaps=%llu(%llu) twice=%llu ph=%llu/%llu%s\n",
                             freq_mhz, n_ants, sent > 0.0 ? 100.0 * flow.got / sent : 0.0, flow.got / S2_DEMOD_CHUNK_SYMS,
                             rst.ring_drops, flow.lost, flow.skips, flow.resets, revived, st.locked, st.mode ? st.mode->name : "?",
                             (unsigned long long)st.frames, (unsigned long long)shown_f,
                             (unsigned long long)__atomic_load_n(&pic.ps.replaced, __ATOMIC_RELAXED), st.evm_db,
                             (unsigned long long)st.dropped, (unsigned long long)(st.dropped - log_drop), level, pt,
                             __atomic_load_n(&g_show_osd, __ATOMIC_RELAXED), (unsigned long long)osd->packets, (unsigned long long)osd->bad,
                             flow.got && bpwr_sum > 0.0 ? 10.0 * log10(bpwr_sum / flow.got) : 0.0, flow.got ? 100.0 * not_good / flow.got : 0.0,
                             (unsigned long long)(c.short_pics - cw.short_pics), (unsigned long long)(c.lost_pics - cw.lost_pics),
                             (unsigned long long)(c.saved_pics - cw.saved_pics), (unsigned long long)(c.kept - cw.kept),
                             (unsigned long long)(c.gap_pics - cw.gap_pics), (unsigned long long)(c.filled - cw.filled),
                             (unsigned long long)(c.twice - cw.twice), (unsigned long long)(c.ph_odd - cw.ph_odd),
                             (unsigned long long)(c.ph_turns - cw.ph_turns), lk);
                    cw = c;
                    bpwr_sum = 0.0;
                    not_good = 0;
                    last_log = logged = now;
                    log_drop = st.dropped;
                    flow.got = flow.lost = flow.skips = flow.resets = 0;
                    if (remove(SHOT_DIR "shot.req") == 0) __atomic_store_n(&g_shot, 1, __ATOMIC_RELAXED);
                    if (g_later.running) later_to(LATER_LOG, "", logline, 0);
                    else fputs(logline, stderr);
                    if (rl_line(&rl, logline, sizeof logline)) rl_say(&rl, logline);
                    if (st.locked) {
                        char val[64];
                        snprintf(val, sizeof val, "%s %.0fdB", st.mode ? st.mode->name : "OFDM", -st.evm_db);
                        write_home_status("green", val, detail, "Live", link_bars(st.evm_db));
                    } else {
                        write_home_status("amber", "Searching", detail, "Wait", 0);
                    }
                }
                if (rl.out[0]) {            /* bursts and the line of the two seconds; what the writer is too busy for waits */
                    if (!g_later.running) fputs(rl.out, stderr);
                    if (!g_later.running || later_to(LATER_LOG2, "", rl.out, 0)) rl.out[0] = 0;
                }
            }

            hud_update_state(0u, gain_db, 2, 0, NULL, 0.0, ch_idx);
            pthread_mutex_lock(&G.mu);                      /* as in run_live: the same camera again, the panel stays as it is */
            G.keep = !g_stop && lctx.freq_mhz == freq_mhz && (div_restart || dead);
            if (!G.keep) __atomic_store_n(&g_ground, -1, __ATOMIC_RELAXED);
            pthread_mutex_unlock(&G.mu);
            ps_stop(&pic.ps);
            pthread_join(pic_th, NULL);
            ps_free(&pic.ps);
            pthread_mutex_destroy(&pic.mu);
            ofdm_dsp_destroy(fe);
            lctx.fe = NULL;
            __atomic_store_n(&lctx.shown_frames, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&lctx.last_frame_us, 0u, __ATOMIC_RELEASE);
        }

        if (dead) {
            s2_radio_drop();
            if (g_stop) break;
            if (now_us() - loaded_us > REVIVE_FORGET) in_a_row = 0;
            if (in_a_row >= DSP_REVIVES) { dsp_failed(&lctx, "the radio stops again and again"); break; }
            in_a_row++;
            revived++;
            fprintf(stderr, "open_ofdm (s2): the radio stopped after %.1f s, starting it again (%u)\n",
                    (double)(now_us() - loaded_us) * 1e-6, revived);
            write_home_status("amber", "Radio restart", detail, "Wait", 0);
            draw_status_screen(&lctx, "RADIO RESTARTS", HUD_RED, "Starting the radio again - the picture comes back by itself in about 10 s", NULL);
            if (dsp_load(&lctx, files) < 0) { dsp_failed(&lctx, "the radio does not start again"); break; }
            loaded_us = now_us();
            continue;
        }

        s2_radio_stop();
        s2_radio_stats_t fst;
        s2_radio_stats(&fst);
        fprintf(stderr, "open_ofdm (s2): stopped (chunks=%llu ap_ovr=%u ap_avg=%u us [dsp=%u ap=%u] max=%u us, a chunk lasts %.0f us)\n",
                (unsigned long long)fst.chunks, fst.ap_overruns, fst.ap_avg_proc_us, fst.ap_avg_dsp_us, fst.ap_avg_ap_us,
                fst.ap_max_proc_us, (double)S2_DEMOD_CHUNK_SYMS * OFDM_T / ofdm_band_msps(band));
        if (fst.soon) fprintf(stderr, "open_ofdm (s2): sliced right after their own work: %.1f %% of the banks\n",
                              fst.syms ? fst.soon_banks * 400.0 / (double)fst.syms : 0.0);
        struct s2_ofdm_telem tm;
        const int have_tm = s2_radio_telem(&tm) == 0;
        if (have_tm && tm.ant_mask == 0x0fu)        /* cp: the time its processor takes for a set of weights (how many) */
            fprintf(stderr, "open_ofdm (s2): telem state=%u A0=%+d(rms=%u pk=%u) A1=%+d(rms=%u pk=%u) A2=%+d(rms=%u pk=%u) "
                    "A3=%+d(rms=%u pk=%u) clip=0x%x share=%u/%u/%u/%u cp=%uus(%u) nco=%+dHz cfo=%+dHz coh=%u/1024 "
                    "slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state, tm.gain_a0, tm.rms_a0, tm.peak_a0, tm.gain_a1, tm.rms_a1, tm.peak_a1, tm.gain_a2, tm.rms_a2,
                    tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3, tm.clip_mask, tm.share_q8 & 0xffu,
                    (tm.share_q8 >> 8) & 0xffu, (tm.share_q8 >> 16) & 0xffu, tm.share_q8 >> 24, tm.cp_build_us, tm.cp_builds,
                    tm.nco_hz, tm.cfo_resid_hz, tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev, tm.agc_updates,
                    tm.overruns);
        else if (have_tm)
            fprintf(stderr, "open_ofdm (s2): telem state=%u gA2=%+d(rms=%u pk=%u) gA3=%+d(rms=%u pk=%u) nco=%+dHz cfo=%+dHz "
                    "coh=%u/1024 slip=%+d(cnt=%u rev=%u) agc=%u ovr=%u\n",
                    tm.state, tm.gain_a2, tm.rms_a2, tm.peak_a2, tm.gain_a3, tm.rms_a3, tm.peak_a3, tm.nco_hz, tm.cfo_resid_hz,
                    tm.cp_coh_q10, tm.slip_total, tm.slip_count, tm.slip_rev, tm.agc_updates, tm.overruns);
        if (lctx.freq_mhz == freq_mhz && !div_restart) break;
    }
    cells_rec_end();
    s2_radio_close();               /* nothing to do after s2_radio_drop() */

out_radio:
    draw_status_screen(&lctx, "STOPPING", HUD_WHITE, "Giving the radio back to the goggles...", NULL);
    fprintf(stderr, "open_ofdm: restoring stock O4 radio firmware\n");
    back = radio_stock(1);
    if (back < 0) back = radio_stock(1);
    fprintf(stderr, "open_ofdm: stock O4 radio firmware %s\n", back == 0 ? "is back" : "did NOT come back: switch the goggles off and on");

out_screen:
    cells_rec_stop();
    hud_stop();
    __atomic_store_n(&g_live, NULL, __ATOMIC_RELEASE);
    if (lctx.screen_ok) screen_close();
    pthread_mutex_destroy(&lctx.screen_mu);
    keys_stop();
    later_stop();
    if (back < 0) write_home_status("red", "Radio off", "Switch the goggles off and on", "Off", 0);
    else write_home_status("grey", "Off", "Stock O4 restored", "Off", 0);
    if (lock_fd >= 0) close(lock_fd);
    return 0;
}

static int run_dsp_test(const char *hook_path, const char *boot_path, const char *rpc_path) {
    int loaded_here = 0, rc = 1;
    if (!radio_hooked()) {
        if (radio_load(hook_path, &g_stop) < 0) { radio_stock(1); return 1; }
        loaded_here = 1;
    }
    if (radio_open() < 0) { if (loaded_here) radio_stock(1); return 1; }

    uint32_t boot_cyc = 0u, noop_cyc = 0u, fft_cyc = 0u;
    if (radio_dsp_load(boot_path, rpc_path, &boot_cyc) < 0) goto out;
    if (radio_dsp_rpc(DSP_OP_NOOP, 0u, 0u, 0u, 0u, 0u, &noop_cyc, NULL) < 0) {
        fprintf(stderr, "dsp-test: OP_NOOP failed\n");
        goto out;
    }

    int16_t in_iq[1024 * 2], out_iq[1024 * 2];
    const int k0 = 37;
    for (int n = 0; n < 1024; n++) {
        const double ang = 2.0 * M_PI * (double)(k0 * n) / 1024.0;
        in_iq[2 * n]     = (int16_t)lrint(1536.0 * cos(ang));
        in_iq[2 * n + 1] = (int16_t)lrint(1536.0 * sin(ang));
    }
    if (radio_dsp_write(0x20000u, in_iq, sizeof in_iq) < 0 ||
        radio_dsp_rpc(DSP_OP_FFT1024, 0x20000u, 0x22000u, 0x24000u, 0u, 0u, &fft_cyc, NULL) < 0 ||
        radio_dsp_read(0x22000u, out_iq, sizeof out_iq) < 0) {
        fprintf(stderr, "dsp-test: OP_FFT1024 transfer/RPC failed\n");
        goto out;
    }
    int best_k = 0;
    double best_p = -1.0, max_spur = 0.0;
    for (int k = 0; k < 1024; k++) {
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > best_p) { best_p = p; best_k = k; }
    }
    for (int k = 0; k < 1024; k++) {
        if (k == best_k) continue;
        const double re = (double)out_iq[2 * k], im = (double)out_iq[2 * k + 1];
        const double p = re * re + im * im;
        if (p > max_spur) max_spur = p;
    }
    const double sfdr_db = 10.0 * log10(best_p / (max_spur > 1e-12 ? max_spur : 1e-12));
    const int pass = (best_k == k0 && sfdr_db >= 65.0);
    fprintf(stderr, "dsp-test: boot=%.1fus noop=%.2fus fft1024=%.2fus peak_bin=%d/%d sfdr=%.1fdB %s\n",
            (double)boot_cyc / 624.0, (double)noop_cyc / 624.0, (double)fft_cyc / 624.0,
            best_k, k0, sfdr_db, pass ? "PASS" : "FAIL");
    rc = pass ? 0 : 1;
out:
    (void)radio_dsp_halt();
    radio_close();
    if (loaded_here) radio_stock(1);
    return rc;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    ofdm_blocks_init();

    const char *hook_path = TG_PATH_CURRENT "/mods/open_ofdm/assets/radio_hook.bin";
    const char *const ap_std = ASSET("ap_ofdm.bin"), *const cp_std = ASSET("cp_ofdm.bin");
    const char *const l1c_std = ASSET("l1c_ofdm.bin"), *const rpc_std = ASSET("dsp_rpc.bin");
    const char *ap_path = ap_std, *cp_path = cp_std, *l1c_path = l1c_std, *rpc_path = rpc_std;
    const char *boot_path = TG_PATH_CURRENT "/mods/open_ofdm/assets/dsp_boot.bin";
    if (argc >= 2 && strcmp(argv[1], "c2d-test") == 0) return screen_c2d_test();
    if (argc >= 2 && strcmp(argv[1], "stock") == 0) return radio_stock(1) == 0 ? 0 : 1;
    if (argc >= 3 && strcmp(argv[1], "load") == 0) return radio_load(argv[2], &g_stop) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2") == 0) return radio_load_s2(argv[2], argv[3], &g_stop) == 0 ? 0 : 1;
    if (argc >= 4 && strcmp(argv[1], "load-s2-lite") == 0) return radio_load_s2_lite(argv[2], argv[3], &g_stop) == 0 ? 0 : 1;
    if (argc >= 2 && strcmp(argv[1], "demod-batch") == 0) {
        s2_demod_batch_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.ants      = 2;
        cfg.offset_hz = -487000.0;
        cfg.boot_path = boot_path;
        cfg.rpc_path  = rpc_path;
        int batch_l1c_lite = 0;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--ant1") == 0) cfg.ants = 1;
            else if (strcmp(argv[i], "--ant2") == 0) cfg.ants = 2;
            else if (strcmp(argv[i], "--ant4") == 0) cfg.ants = 4;
            else if (strcmp(argv[i], "--wrap") == 0) cfg.wrap_test = 1;
            else if (strcmp(argv[i], "--live-fe") == 0) cfg.live_fe = 1;
            else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) cfg.offset_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--max-syms") == 0 && i + 1 < argc) cfg.max_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--loop-syms") == 0 && i + 1 < argc) cfg.loop_syms = (uint32_t)strtoul(argv[++i], NULL, 0);
            else if (strcmp(argv[i], "--sec") == 0 && i + 1 < argc) cfg.dur_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--loop-sec") == 0 && i + 1 < argc) cfg.loop_sec = atof(argv[++i]);
            else if (strcmp(argv[i], "--cfo-hz") == 0 && i + 1 < argc) cfg.inj_cfo_hz = atof(argv[++i]);
            else if (strcmp(argv[i], "--drift-hz-s") == 0 && i + 1 < argc) cfg.drift_hz_s = atof(argv[++i]);
            else if (strcmp(argv[i], "--cp-off") == 0 && i + 1 < argc) cfg.cp_off = atoi(argv[++i]);
            else if ((strcmp(argv[i], "-o") == 0 || strcmp(argv[i], "--out") == 0) && i + 1 < argc) cfg.out_path = argv[++i];
            else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
            else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
            else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; batch_l1c_lite = 1; }
            else if (strcmp(argv[i], "--l1c-lite") == 0) batch_l1c_lite = 1;
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) cfg.boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) cfg.rpc_path = argv[++i];
            else if (argv[i][0] != '-') cfg.iq_path = argv[i];
            else { fprintf(stderr, "[demod-batch] unknown arg: %s\n", argv[i]); return 1; }
        }
        if (!cfg.iq_path || !cfg.out_path) {
            fprintf(stderr, "Usage: open_ofdm_view demod-batch <file.iq> [--ant1|--ant2|--ant4] [--offset HZ] [--live-fe] "
                            "[--loop-syms N] [--sec S|--max-syms N] [--cfo-hz HZ] [--drift-hz-s HZ/S] "
                            "[--cp-off SAMPS] [--l1c-lite] -o <out.s2sym|->\n");
            return 1;
        }
        if (cfg.ants == 4) {
            if (ap_path == ap_std) ap_path = ASSET("ap_ofdm4.bin");
            if (cp_path == cp_std) cp_path = ASSET("cp_ofdm4.bin");
            if (l1c_path == l1c_std) l1c_path = ASSET("l1c_ofdm4.bin");
            if (cfg.rpc_path == rpc_std) cfg.rpc_path = ASSET("dsp_rpc4.bin");
        }
        int loaded_here = 0;
        if (!s2_radio_present()) {
            int lrc = cfg.ants == 4 ? radio_load_s2_lite_cp(ap_path, l1c_path, cp_path, &g_stop)
                    : batch_l1c_lite ? radio_load_s2_lite(ap_path, l1c_path, &g_stop)
                                     : radio_load_s2(ap_path, cp_path, &g_stop);
            if (lrc < 0) return 1;
            loaded_here = 1;
        }
        int rc = s2_radio_demod_batch(&cfg);
        if (loaded_here) radio_stock(1);
        return rc == 0 ? 0 : 1;
    }
    if (argc >= 2 && strcmp(argv[1], "dsp-test") == 0) {
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
            else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
            else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        }
        return run_dsp_test(hook_path, boot_path, rpc_path);
    }

    if (argc >= 2 && strcmp(argv[1], "scan") == 0) {
        int gain_db = 12;
        const char *out_path = NULL;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
            else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
            else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        }
        char def_out[256];
        if (!out_path) {
            const char *dd = getenv("TG_DATA_DIR");
            snprintf(def_out, sizeof def_out, "%s/scan-results.txt", dd && *dd ? dd : "/tmp");
            out_path = def_out;
        }
        return run_scan(gain_db, hook_path, out_path);
    }

    int freq_mhz = TG_OPEN_OFDM_DEFAULT_FREQ;
    int gain_db = 12, show_osd = 1, rf_bw = 0, use_nco = 1;
    int band_sel = -1;
    int engine = -1;    /* OFDM_ENGINE_*; -1: not given, the settings decide */
    s2_stream_opts_t s2_opts;
    s2_radio_get_opts(&s2_opts);
    int use_l1c_lite = 0; /* WIP opt-in: standalone l1c_ofdm.bin instead of stock l1c.img + cp_ofdm.bin */
    const char *replay_path = NULL, *ppm_path = NULL, *best_ppm = NULL, *worst_ppm = NULL;
    int bench_nv12 = 0, do_qa = 0, do_video0 = 0, save_at = 0;
    uint32_t replay_rate = 40000000u;
    double offset_hz = 0.0;

    for (int i = 1; i < argc; i++) {
        if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--freq") == 0) && i + 1 < argc) freq_mhz = atoi(argv[++i]);
        else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
            const char *b = argv[++i];
            band_sel = (strcmp(b, "wide") == 0) ? OFDM_BAND_WIDE : (strcmp(b, "narrow") == 0) ? OFDM_BAND_NARROW : -1;
        }
        else if (strcmp(argv[i], "--engine") == 0 && i + 1 < argc) {
            const char *e = argv[++i];
            engine = (strcmp(e, "s2") == 0) ? OFDM_ENGINE_DSP : (strcmp(e, "s2-4ant") == 0) ? OFDM_ENGINE_DSP4
                   : (strcmp(e, "s2-4ant-up") == 0) ? OFDM_ENGINE_DSP4U : (strcmp(e, "hook") == 0) ? OFDM_ENGINE_E3T : -1;
        }
        else if (strcmp(argv[i], "--bw") == 0 && i + 1 < argc) {
            const char *v = argv[++i];
            rf_bw = (strcmp(v, "27cp") == 0) ? 270 : atoi(v);
        }
        else if (strcmp(argv[i], "--nco") == 0 && i + 1 < argc) use_nco = atoi(argv[++i]) ? 1 : 0;
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--osd") == 0 && i + 1 < argc) show_osd = atoi(argv[++i]);
        else if (strcmp(argv[i], "--hook") == 0 && i + 1 < argc) hook_path = argv[++i];
        else if (strcmp(argv[i], "--ap") == 0 && i + 1 < argc) ap_path = argv[++i];
        else if (strcmp(argv[i], "--cp") == 0 && i + 1 < argc) cp_path = argv[++i];
        else if (strcmp(argv[i], "--l1c") == 0 && i + 1 < argc) { l1c_path = argv[++i]; use_l1c_lite = 1; }
        else if (strcmp(argv[i], "--l1c-lite") == 0) use_l1c_lite = 1;
        else if (strcmp(argv[i], "--boot") == 0 && i + 1 < argc) boot_path = argv[++i];
        else if (strcmp(argv[i], "--rpc") == 0 && i + 1 < argc) rpc_path = argv[++i];
        else if (i + 1 < argc && dsp_option(&s2_opts, argv[i], argv[i + 1])) i++;
        else if (strcmp(argv[i], "--replay") == 0 && i + 1 < argc) replay_path = argv[++i];
        else if (strcmp(argv[i], "--rate") == 0 && i + 1 < argc) replay_rate = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) offset_hz = atof(argv[++i]);
        else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) ppm_path = argv[++i];
        else if (strcmp(argv[i], "--save-best") == 0 && i + 1 < argc) { best_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-worst") == 0 && i + 1 < argc) { worst_ppm = argv[++i]; do_qa = 1; }
        else if (strcmp(argv[i], "--save-at") == 0 && i + 1 < argc) save_at = atoi(argv[++i]);
        else if (strcmp(argv[i], "--bench-nv12") == 0) bench_nv12 = 1;
        else if (strcmp(argv[i], "--qa") == 0) do_qa = 1;
        else if (strcmp(argv[i], "--video0") == 0) do_video0 = 1;
    }

    if (replay_path) return run_replay(replay_path, replay_rate, band_sel, offset_hz,
                                       ppm_path, best_ppm, worst_ppm, save_at, bench_nv12, do_qa, do_video0);
    if (rf_bw != 0 && rf_bw != 20 && rf_bw != 27 && rf_bw != 270 && rf_bw != 30) {
        fprintf(stderr, "open_ofdm: invalid --bw %d (expected 20, 27, 27cp, or 30)\n", rf_bw);
        return 1;
    }
    if (freq_mhz < TG_OPEN_OFDM_MIN_FREQ || freq_mhz > TG_OPEN_OFDM_MAX_FREQ) return 1;

    ofdm_settings_t set;
    ofdm_settings_read(TG_PATH_CONFIG "/" OFDM_SETTINGS_FILE, &set);
    if (set.cpu_awake) stay_awake();
    const int picked = ofdm_engine_pick(engine, rf_bw != 0, &set);
    if (picked != OFDM_ENGINE_E3T) {
        dsp_files_t files = { ap_path, cp_path, use_l1c_lite ? l1c_path : NULL, boot_path, rpc_path, 2, 0 };
        if (picked == OFDM_ENGINE_DSP4) {       /* its own firmware, unless one was given */
            static char ap_buf[160], cp_buf[160];
            const char *ap_name, *cp_name;
            const int ours = ap_path == ap_std && cp_path == cp_std;       /* they belong together */
            const int fol = ours && ofdm_dsp4_images(&set, &ap_name, &cp_name);
            if (fol) {
                snprintf(ap_buf, sizeof ap_buf, "%s%s", ASSET(""), ap_name);
                snprintf(cp_buf, sizeof cp_buf, "%s%s", ASSET(""), cp_name);
            }
            if (ap_path == ap_std) files.ap = fol ? ap_buf : ASSET("ap_ofdm4.bin");
            if (cp_path == cp_std) files.cp = fol ? cp_buf : ASSET("cp_ofdm4.bin");
            fprintf(stderr, "open_ofdm (s2): 4 antennas, weights %s%s%s%s (%s, %s)\n", !fol ? "as upstream" : set.steady ? "follow, symbols wait 0.47 ms for them"
                    : set.follow_fast ? "follow, faster" : "follow", fol && set.follow_fix ? ", corrected after combining" : "",
                    fol && set.rx_log ? ", extra log" : "", fol ? " (our firmware)" : "", files.ap, files.cp);
            files.l1c = l1c_path == l1c_std ? ASSET("l1c_ofdm4.bin") : l1c_path;
            if (rpc_path == rpc_std) files.rpc = ASSET("dsp_rpc4.bin");
            files.ants = 4;
        } else if (picked == OFDM_ENGINE_DSP4U) {      /* earlynerd's of 67d9f44, pilot fit fixed: ant4u/README.md */
            if (ap_path == ap_std) files.ap = ASSET("ap_ofdm4u3.bin");
            if (cp_path == cp_std) files.cp = ASSET("cp_ofdm4u2.bin");
            files.l1c = l1c_path == l1c_std ? ASSET("l1c_ofdm4u.bin") : l1c_path;
            if (rpc_path == rpc_std) files.rpc = ASSET("dsp_rpc4.bin");    /* his dsp/ is unchanged since 8d7c166 */
            files.ants = 4;
            files.upstream = 1;
            s2_radio_set_upstream_cal(1);
            fprintf(stderr, "open_ofdm (s2): 4 antennas, upstream's firmware of 67d9f44 unchanged, with its calibration (%s, %s)\n",
                    files.ap, files.cp);
        }
        if (picked == OFDM_ENGINE_DSP4 && strstr(files.ap, "ap_ofdm4p2.bin")) {
            s2_opts.part_syms = set.radio_part;
            s2_opts.part_soon = set.radio_soon;
        }
        s2_radio_set_opts(&s2_opts);
        return run_live_dsp(freq_mhz, band_sel, use_nco, gain_db, show_osd, &files);
    }
    if (engine < 0 && rf_bw == 0) rf_bw = 27;
    return run_live(freq_mhz, band_sel, rf_bw, use_nco, gain_db, show_osd, hook_path);
}
