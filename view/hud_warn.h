/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * hud_warn — warnings beside the reception HUD (setting "Warnings"), for the two things a pilot cannot see in time:
 *   WEAK SIGNAL          the picture is breaking up. (No signal at all: the HUD says so.)
 *   SIGNAL LOST          no new picture for 0.3 s (WARN_LOST_US).
 *   SIGNAL LOST · 4 S    the same while the last picture is held (hold.h, setting "On signal loss"), with the seconds since
 *                        it; also with the warnings Off, as a picture that stands still must never pass for a live one.
 *   NO REC, SD FULL ...  the recorder does not run though it should: the switch says so, or the quad is armed.
 *   DJI REC STOPPED      DJI's recorder ran for this recording and went back to idle by itself.
 *   NO SD CARD           also: a lossless recording was asked for and no card came within 5 s (cells_rec_no_card), for
 *                        10 s, whatever the setting: the pilot's own press or switch gets an answer.
 * and for the goggles' battery. Beside them, in the same row: what is recorded and how long the card lasts (REC), and a
 * short note of the viewer's (hud_toast, 2 s). Decided every 200 ms by the HUD's thread; drawn only when it changes. Decided every 200 ms by the HUD's thread; drawn only when it changes.
 */
#ifndef OFDM_HUD_WARN_H
#define OFDM_HUD_WARN_H

#include <stdio.h>
#include <string.h>
#include <sys/statvfs.h>
#include "g3_analog_hud.h"
#include "ofdm_datalink.h"
#include "panel_first.h"

enum { WARN_SIGNAL = 1, WARN_NO_REC = 2, WARN_NO_CARD = 4, WARN_FULL = 8, WARN_NEARLY_FULL = 16, WARN_BATTERY = 32,
       WARN_LOST = 64, WARN_DJI_STOPPED = 128, WARN_HELD = 256 };
/* From the REC_* that record.c tells (panel_first.h), -1: no word. A recording that only waits for the panel is no reason to warn. */
static inline int warn_rec(int word) { return word == REC_RUNS || word == REC_CELLS ? 1 : word == REC_OFF ? 0 : -1; }
enum { WARNINGS_OFF, WARNINGS_SIGNAL, WARNINGS_ALL };       /* the setting */
#define WARN_LOST_US 300000u        /* no new picture for so long: the signal is lost */

/* What is recorded, REC_KIND_* bits: from the recorder's word and the lossless wish (cells_rec.h) */
enum { REC_KIND_DJI = 1, REC_KIND_LL = 2 };
static inline unsigned rec_kind(int word, int ll_wished) {
    return (word == REC_RUNS ? REC_KIND_DJI : 0u) | ((word == REC_RUNS || word == REC_CELLS) && ll_wished ? REC_KIND_LL : 0u);
}
/* Does the recording setting ("cells": Off = DJI only, Both, Lossless only) use DJI's recorder? */
static inline int rec_mode_dji(int cells) { return cells != 2; }
/* The signal in a word, for the status page: by the estimated level in dBm, as its bars */
static inline int hud_signal_bars(int dbm) { return dbm > -45 ? 5 : dbm > -55 ? 4 : dbm > -65 ? 3 : dbm > -75 ? 2 : dbm > -85 ? 1 : 0; }
static inline const char *hud_signal_word(int dbm) {
    static const char *const W[6] = { "none", "weak", "weak", "ok", "strong", "strong" };
    return W[hud_signal_bars(dbm)];
}

/* The viewer's note: shown for HUD_TOAST_US after it was given (at: its time, 0 none) */
#define HUD_TOAST_US 2000000u
static inline int hud_toast_on(uint64_t at, uint64_t now) { return at && now >= at && now - at < HUD_TOAST_US; }

/* Is `key` set to `value` in the mod's config file (key=value lines)? 0 when the file or the key is not there */
static inline int conf_is(const char *path, const char *key, const char *value) {
    FILE *f = path && *path ? fopen(path, "re") : NULL;
    if (!f) return 0;
    char line[128];
    const size_t kn = strlen(key);
    int is = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, key, kn) && line[kn] == '=') is = !strcmp(line + kn + 1, value);
    }
    fclose(f);
    return is;
}

/* EVM is measured against the nearest point of 16QAM, so it stays near -10 dB however bad the signal is. Part of a 720p60
 * picture's cells that were wrong, a real recording with noise added, receiver v4:
 *     -17.9 dB 2 %,  -16.0 7 %,  -15.0 12 %,  -13.9 19 %,  -12.9 28 %,  -10.9 47 % */
#define WARN_EVM10      (-150)
#define WARN_EVM10_OK   (-160)
static inline int hud_link_bars(int evm10) { return evm10 < -180 ? 4 : evm10 < -160 ? 3 : evm10 < -140 ? 2 : 1; }

#define WARN_MB_FULL    200         /* the recorder stops by itself before the last of it */
#define WARN_MB_LOW     2000
#define WARN_BATTERY_AT 15

typedef struct {
    int level;                      /* WARNINGS_* */
    int locked, evm10;              /* 0: no picture measured yet */
    int armed;                      /* 1 armed, 0 not, -1 the OSD does not say */
    int rec_switch;                 /* 1 on, 0 off, -1 there is none */
    int rec;                        /* 1 the recorder runs, 0 not, -1 not known */
    long card_mb;                   /* free; -1 no card, -2 not known */
    int batt_pct, batt_charging;
    int lost;                       /* 1: no new picture for WARN_LOST_US */
    int held;                       /* 1: and the last picture is held (hold.h): SIGNAL LOST with its seconds */
    int dji;                        /* 1 DJI's recorder runs, 0 not, -1 not known */
    int dji_wanted;                 /* the recording setting uses DJI's recorder (rec_mode_dji) */
    int ll_no_card;                 /* 1: the lossless recording asked for ended at once, no SD card (cells_rec_no_card) */
} warn_in_t;
typedef struct { int weak, n_weak, n_rec, dji_ran; } warn_t;    /* all zero: nothing seen yet */

#define WARN_ROUNDS_WEAK 3          /* 0.6 s of it, and 1 s without */
#define WARN_ROUNDS_OK   5
#define WARN_ROUNDS_REC  20         /* 4 s: the recorder needs 1 to 2 s to start, the switch as long to arrive */

static inline unsigned warn_step(warn_t *s, const warn_in_t *in) {
    unsigned out = 0;
    const unsigned ll = in->ll_no_card ? WARN_NO_CARD : 0u;
    if (in->level == WARNINGS_OFF) { memset(s, 0, sizeof *s); return (in->held ? WARN_HELD : 0u) | ll; }
    if (!in->locked || in->evm10 == 0) s->weak = s->n_weak = 0;
    else if (s->weak ? in->evm10 < WARN_EVM10_OK : in->evm10 > WARN_EVM10) {
        if (++s->n_weak >= (s->weak ? WARN_ROUNDS_OK : WARN_ROUNDS_WEAK)) { s->weak = !s->weak; s->n_weak = 0; }
    } else s->n_weak = 0;
    if (in->held) out |= WARN_HELD;
    else if (in->lost) out |= WARN_LOST;
    else if (s->weak) out |= WARN_SIGNAL;
    if (in->batt_pct >= 0 && in->batt_pct <= WARN_BATTERY_AT && !in->batt_charging) out |= WARN_BATTERY;
    out |= ll;
    if (in->level != WARNINGS_ALL) { s->n_rec = s->dji_ran = 0; return out; }

    const unsigned card = in->card_mb == -1 ? WARN_NO_CARD : in->card_mb >= 0 && in->card_mb < WARN_MB_FULL ? WARN_FULL :
                          in->card_mb >= 0 && in->card_mb < WARN_MB_LOW ? WARN_NEARLY_FULL : 0;
    /* a switch that is off is an answer; without one, whoever is in the air with this setting wants to record */
    const int wanted = in->rec_switch == 1 || (in->rec_switch < 0 && in->armed == 1);
    s->n_rec = in->rec == 0 && wanted ? s->n_rec + (s->n_rec < WARN_ROUNDS_REC) : 0;
    /* DJI's recorder ran for this recording and stopped by itself (a full card, a fault): told at once, also when the
     * lossless one goes on. A recording no longer wanted is no longer this one */
    if (!wanted || !in->dji_wanted) s->dji_ran = 0;
    else if (in->dji == 1) s->dji_ran = 1;
    else if (in->dji == 0 && s->dji_ran) out |= WARN_DJI_STOPPED;
    if (in->rec == 1) out |= card & (WARN_NEARLY_FULL | WARN_FULL) ? WARN_NEARLY_FULL : 0;
    else if (s->n_rec >= WARN_ROUNDS_REC) out |= card & (WARN_NO_CARD | WARN_FULL) ? card : WARN_NO_REC;
    else if (in->armed == 0) out |= card;                   /* on the ground there is still time to change the card */
    return out;
}

/* Is `t` anywhere on the flight controller's screen? */
static inline int osd_has(const ofdm_osd_t *o, const char *t) {
    const int n = (int)strlen(t);
    for (int r = 0; r < o->rows && r < OFDM_OSD_ROWS; r++)
        for (int c = 0; c + n <= o->cols && c + n <= OFDM_OSD_COLS; c++) {
            int k = 0;
            while (k < n && o->cell[r][c + k] == (uint16_t)t[k]) k++;
            if (k == n) return 1;
        }
    return 0;
}

/* Armed: the OSD said DISARMED (or the statistics after a flight) on this channel and has not for 2 s, while its packets
 * come. -1 until it did: an OSD without that element says nothing. */
typedef struct { int freq, is; uint64_t since, packets; } armed_t;      /* all zero: nothing known */
static inline int armed_step(armed_t *a, const ofdm_osd_t *o, int freq, uint64_t now_us) {
    if (a->freq != freq) *a = (armed_t){ freq, -1, 0, 0 };
    if (o->packets == a->packets) { if (a->is == 0) a->since = now_us; return a->is; }      /* nothing new, nothing known */
    a->packets = o->packets;
    if (osd_has(o, "DISARMED") || osd_has(o, "STATS")) { a->is = 0; a->since = now_us; }
    else if (a->is == 0 && now_us - a->since >= 2000000u) a->is = 1;
    return a->is;
}

/* Free space of the recorder's card in MB, -1 no card, -2 not known. /mnt/media_rw/emulated is not a card. */
static inline long warn_card(const char *mounts) {
    FILE *f = fopen(mounts, "re");
    if (!f) return -2;
    char line[512], at[256] = "", mp[256];
    while (fgets(line, sizeof line, f))
        if (sscanf(line, "%*s %255s", mp) == 1 && !strncmp(mp, "/mnt/media_rw/", 14) && strncmp(mp + 14, "emulated", 8)) memcpy(at, mp, sizeof at);
    fclose(f);
    struct statvfs v;
    if (!at[0]) return -1;
    return statvfs(at, &v) == 0 ? (long)((unsigned long long)v.f_bavail * v.f_frsize / 1000000u) : -2;
}

/* ---- the card: the HUD's strip and the warnings under it (over it when it is at the bottom) ---- */
#define WARN_TOP    126         /* below the OSD's second row, where DISARMED often is */
#define WARN_CARD_W 1904        /* the whole row fits: a toast, REC and several warnings */
#define WARN_CARD_H 200
typedef struct { const uint32_t *px; int x, y, w, h, valid, quiet; } hud_card_t;    /* quiet: may stay if it cannot be replaced */

/* "SIGNAL LOST · 4 S": WARN_HELD's text, held_s seconds (hold.h) */
static inline void warn_held_text(char *out, size_t n, int held_s) {
    snprintf(out, n, "SIGNAL LOST \xc2\xb7 %d S", held_s < 0 ? 0 : held_s > 999 ? 999 : held_s);
}

/* toast, rec: texts of their own in front of the warnings, NULL or "" none. held_s: WARN_HELD's seconds. The same as last time
 * is not drawn again */
static inline hud_card_t warn_card_draw_held(const g3h_cache_t *c, unsigned warn, const char *toast, const char *rec, int held_s) {
    static const struct { unsigned bit; const char *text; uint32_t rgb, ink; } T[] = {
        { WARN_HELD,        "SIGNAL LOST",         0xffb000u, 0x101010u },     /* (text: warn_held_text) amber: it searches */
        { WARN_LOST,        "SIGNAL LOST",         0xd81e1eu, 0xffffffu },
        { WARN_SIGNAL,      "WEAK SIGNAL",         0xd81e1eu, 0xffffffu }, { WARN_NO_REC,  "NO REC",     0xd81e1eu, 0xffffffu },
        { WARN_DJI_STOPPED, "DJI REC STOPPED",     0xd81e1eu, 0xffffffu },
        { WARN_NO_CARD,     "NO SD CARD",          0xd81e1eu, 0xffffffu }, { WARN_FULL,    "SD FULL",    0xd81e1eu, 0xffffffu },
        { WARN_NEARLY_FULL, "SD NEARLY FULL",      0xffb000u, 0x101010u }, { WARN_BATTERY, "GOGGLES BATTERY", 0xffb000u, 0x101010u },
    };
    static uint32_t px[WARN_CARD_W * WARN_CARD_H];
    static struct { int valid; unsigned warn; int held_s; char toast[48], rec[48]; g3h_params_t main; int mv, mx, my, mw, mh; hud_card_t card; } last;
    char ht[32];
    warn_held_text(ht, sizeof ht, held_s);
    if (!(warn & WARN_HELD)) held_s = -1;
    const int strip = c->main_valid;
    if (!toast) toast = "";
    if (!rec) rec = "";
    if (!warn && !*toast && !*rec) {
        last.valid = 0;
        return (hud_card_t){ c->main_px, c->main_x, c->main_y, c->main_w, c->main_h, strip, strip && c->last_main.cvbs_ok };
    }
    if (last.valid && last.warn == warn && last.held_s == held_s && !strncmp(last.toast, toast, sizeof last.toast) && !strncmp(last.rec, rec, sizeof last.rec) &&
        last.mv == strip && (!strip || (last.mx == c->main_x && last.my == c->main_y && last.mw == c->main_w && last.mh == c->main_h &&
                                        !memcmp(&last.main, &c->last_main, sizeof last.main))))
        return last.card;
    const int ph = 48, gap = 12, pad = 22, dot = 26;
    const float th = 21.0f;
    char tt[48], rt[48];
    snprintf(tt, sizeof tt, "%s", toast);
    snprintf(rt, sizeof rt, "%s", rec);
    for (char *q = tt; *q; q++) if (*q >= 'a' && *q <= 'z') *q = (char)(*q - 'a' + 'A');    /* (the font has capitals) */
    int pw = -gap;
    if (*tt) pw += (int)(g3h_measure_text(tt, th) + 0.5f) + 2 * pad + gap;
    if (*rt) pw += (int)(g3h_measure_text(rt, th) + 0.5f) + 2 * pad + dot + gap;
    for (size_t i = 0; i < sizeof T / sizeof T[0]; i++)
        if (warn & T[i].bit) pw += (int)(g3h_measure_text(T[i].bit == WARN_HELD ? ht : T[i].text, th) + 0.5f) + 2 * pad + gap;
    const int under = !strip || c->main_y + c->main_h / 2 < 540;
    const int mid = strip ? c->main_x + c->main_w / 2 : 960;
    int x = mid - pw / 2, y = !strip ? WARN_TOP : under ? c->main_y + c->main_h : c->main_y - ph;
    if (under && y < WARN_TOP) y = WARN_TOP;
    x = x < 8 ? 8 : x + pw > 1912 ? 1912 - pw : x;
    const int x0 = strip && c->main_x < x ? c->main_x : x, x1 = strip && c->main_x + c->main_w > x + pw ? c->main_x + c->main_w : x + pw;
    const int y0 = strip && c->main_y < y ? c->main_y : y, y1 = strip && c->main_y + c->main_h > y + ph ? c->main_y + c->main_h : y + ph;
    const int W = x1 - x0, H = y1 - y0;
    if (W > WARN_CARD_W || H > WARN_CARD_H) return warn_card_draw_held(c, 0, NULL, NULL, -1);
    memset(px, 0, (size_t)W * (size_t)H * 4u);
    for (int r = 0; strip && r < c->main_h; r++)
        memcpy(px + (size_t)(c->main_y - y0 + r) * (size_t)W + (c->main_x - x0), c->main_px + (size_t)r * (size_t)c->main_w, (size_t)c->main_w * 4u);
    float at = (float)(x - x0);
    const float top = (float)(y - y0);
    if (*tt) {
        const float w = (float)((int)(g3h_measure_text(tt, th) + 0.5f) + 2 * pad);
        g3h_draw_rot_rrect(px, W, H, at + w * 0.5f, top + (float)ph * 0.5f, w * 0.5f - 2.0f, (float)ph * 0.5f - 3.0f, 10.0f, 1.0f, 0.0f, 0x050a10u, 0.78f);
        g3h_draw_text(px, W, H, at + (float)pad - 1.0f, top + ((float)ph - th) * 0.5f, tt, th, 2.0f, 0xffffffu, 1.0f);
        at += w + (float)gap;
    }
    if (*rt) {
        const float w = (float)((int)(g3h_measure_text(rt, th) + 0.5f) + 2 * pad + dot);
        g3h_draw_rot_rrect(px, W, H, at + w * 0.5f, top + (float)ph * 0.5f, w * 0.5f - 2.0f, (float)ph * 0.5f - 3.0f, 10.0f, 1.0f, 0.0f, 0x050a10u, 0.78f);
        g3h_draw_capsule(px, W, H, at + (float)pad + 7.0f, top + (float)ph * 0.5f, at + (float)pad + 7.0f, top + (float)ph * 0.5f, 8.0f, 0xff2020u, 1.0f);
        g3h_draw_text(px, W, H, at + (float)(pad + dot) - 1.0f, top + ((float)ph - th) * 0.5f, rt, th, 2.0f, 0xffffffu, 1.0f);
        at += w + (float)gap;
    }
    for (size_t i = 0; i < sizeof T / sizeof T[0]; i++) {
        if (!(warn & T[i].bit)) continue;
        const char *text = T[i].bit == WARN_HELD ? ht : T[i].text;
        const float w = (float)((int)(g3h_measure_text(text, th) + 0.5f) + 2 * pad);
        g3h_draw_rot_rrect(px, W, H, at + w * 0.5f, top + (float)ph * 0.5f, w * 0.5f - 2.0f, (float)ph * 0.5f - 3.0f, 10.0f, 1.0f, 0.0f, T[i].rgb, 0.90f);
        g3h_draw_text(px, W, H, at + (float)pad - 1.0f, top + ((float)ph - th) * 0.5f, text, th, 2.0f, T[i].ink, 1.0f);
        at += w + (float)gap;
    }
    last.valid = 1; last.warn = warn; last.held_s = held_s; last.mv = strip;
    snprintf(last.toast, sizeof last.toast, "%s", toast);
    snprintf(last.rec, sizeof last.rec, "%s", rec);
    last.mx = c->main_x; last.my = c->main_y; last.mw = c->main_w; last.mh = c->main_h;
    memcpy(&last.main, &c->last_main, sizeof last.main);
    last.card = (hud_card_t){ px, x0, y0, W, H, 1, 0 };
    return last.card;
}
static inline hud_card_t warn_card_draw_all(const g3h_cache_t *c, unsigned warn, const char *toast, const char *rec) {
    return warn_card_draw_held(c, warn, toast, rec, -1);
}
static inline hud_card_t warn_card_draw(const g3h_cache_t *c, unsigned warn) { return warn_card_draw_all(c, warn, NULL, NULL); }
#endif /* OFDM_HUD_WARN_H */
