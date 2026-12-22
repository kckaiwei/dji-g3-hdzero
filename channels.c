/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * channels.c — OpenOFDM channel picker for the tinkerglass console: a dark status bar, a dark panel with cyan
 * accent rules, a sidebar (Scan Now, Raceband, Lowband) and the band's channel grid (R1-R4 | R5-R8 | E1 F1 F2 F4, or
 * L1-L4 | L5-L8) with each channel's status mark and signal bars. Drawn entirely with our own code and primitives.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_open_ofdm_contract.h"
#include "tg_status.h"
#include "tg_ui.h"
#include "tgc.h"
#include "paths.h"
#include "analog.h"
#include "view/ch_memo.h"
#include "view/ofdm_channels.h"
#include "view/scan_pick.h"
#include "testplan.h"
#include "view/dev_conf.h"
#include "view/camera_view.h"

#define NUM_CH OFDM_NUM_CH

/* UI colour palette */
#define C_BAR    0xff131313u
#define C_PANEL  0xff202020u
#define C_RULE   0xff7de3ffu
#define C_WHITE  0xffffffffu
#define C_GREY   0xff9a9a9au
#define C_DIM    0xff4a4a4au
#define C_SEL    0xff3c3c3cu
#define C_GREEN  0xff00ff00u
#define C_DGREEN 0xff008000u
#define C_AMBER  0xffffb000u

typedef struct {
    int dbm;
    int hit;        /* 0 = none, 1 = OFDM narrow (17M), 2 = OFDM wide (27M) */
    int scanned;
    double side;    /* scan_pick.h */
} ch_row_t;

/* the two band pages, column by column as the goggles show them; a label not in OFDM_CH is below the radio's range */
static const char *const PAGE[2][3][4] = {
    { { "R1", "R2", "R3", "R4" }, { "R5", "R6", "R7", "R8" }, { "E1", "F1", "F2", "F4" } },
    { { "L1", "L2", "L3", "L4" }, { "L5", "L6", "L7", "L8" }, { NULL, NULL, NULL, NULL } },
};
static const int PAGE_COLS[2] = { 3, 2 };
static const char *const SIDE[3] = { "Scan Now", "Raceband", "Lowband" };

static int ch_of_label(const char *l) {
    if (!l) return -1;
    for (int i = 0; i < NUM_CH; i++) if (strcmp(OFDM_CH[i].label, l) == 0) return i;
    return -1;
}

static int read_saved_freq(const char *conf_path) {
    char buf[1024];
    int freq = 0, band;
    if (tgc_read(conf_path, buf, sizeof buf) >= 0) ch_conf_get(buf, &freq, &band);
    return freq ? freq : TG_OPEN_OFDM_DEFAULT_FREQ;
}

/* the file's other keys stay, and its band while the channel does (ch_memo.h) */
static void save_freq(const char *conf_path, const char *label, int freq_mhz) {
    char old[1024] = "", out[1200];
    if (tgc_read(conf_path, old, sizeof old) < 0) old[0] = 0;
    const int n = ch_conf_merge(out, sizeof out, old, label, freq_mhz, 0);
    if (n > 0) tgc_write_atomic(conf_path, out, (size_t)n, 0644);
}

static void read_mod_cfg(const char *cfg_path, char *band, size_t blen, int *gain, int *osd, int *open_found) {
    snprintf(band, blen, "auto");
    *gain = 12;
    *osd = 1;
    *open_found = 0;
    char buf[1024];
    if (!cfg_path || tgc_read(cfg_path, buf, sizeof buf) < 0) return;
    if (strstr(buf, "band=Wide")) snprintf(band, blen, "wide");
    else if (strstr(buf, "band=Narrow")) snprintf(band, blen, "narrow");
    else if (strstr(buf, "band=Auto")) snprintf(band, blen, "auto");
    const char *gp = strstr(buf, "gain=");
    if (gp) *gain = atoi(gp + 5);
    const char *op = strstr(buf, "osd=");
    if (op) *osd = atoi(op + 4);
    *open_found = strstr(buf, "scan_open=1") != NULL;
}

/* rows[] in OFDM_CH order; returns how many channels the file had */
static int load_rows(ch_row_t rows[NUM_CH], const char *scan_path) {
    for (int i = 0; i < NUM_CH; i++) rows[i] = (ch_row_t){ .dbm = -120 };
    char buf[4096];
    if (!scan_path || tgc_read(scan_path, buf, sizeof buf) <= 0) return 0;
    int got = 0;
    for (char *p = buf; *p;) {
        char *eol = strchr(p, '\n');
        if (eol) *eol = 0;
        char lbl[16]; int fq = 0, dbm = -120, hit = 0; double c17 = 0, c27 = 0, side = SCAN_NO_SIDE;
        if (sscanf(p, "%15s %d %d %lf %lf %d %lf", lbl, &fq, &dbm, &c17, &c27, &hit, &side) >= 3) {
            int i = ofdm_ch_index(fq);
            if (i >= 0) { rows[i] = (ch_row_t){ .dbm = dbm, .hit = hit, .scanned = 1, .side = side }; got++; }
        }
        if (!eol) break;
        p = eol + 1;
    }
    /* A VTX close by overloads the receiver and shows on channels 40-80 MHz away too (on the goggles, 2026-12-12: R1
     * at -40 dBm, R2/E1/L8 at -45..-53 with as much cyclic prefix): only hits near the strongest count */
    int best = -200;
    for (int i = 0; i < NUM_CH; i++) if (rows[i].hit && rows[i].dbm > best) best = rows[i].dbm;
    for (int i = 0; i < NUM_CH; i++) if (rows[i].hit && rows[i].dbm < best - 12) rows[i].hit = 0;
    return got;
}

static int level_of(const ch_row_t *r) {
    if (!r->scanned) return 0;
    return r->dbm > -45 ? 5 : r->dbm > -55 ? 4 : r->dbm > -65 ? 3 : r->dbm > -75 ? 2 : r->dbm > -85 ? 1 : 0;
}

/* ---- the screen ---- */
typedef struct {
    int page;               /* 0 Raceband, 1 Lowband */
    int focus;              /* 0 sidebar, 1 grid */
    int side;               /* sidebar row */
    int col, row;           /* grid cell */
    int saved_freq, gain;
    const char *band;       /* "narrow" / "wide" */
    int open_found;         /* setting: a single transmitter found is opened */
    int scanning, done, total;
    char status[80];
} view_t;

/* Where the page goes. Goggles 3: the whole screen, on the video plane. Goggles N3: its stock live view keeps the video plane
 * ("video plane busy"), so the page is a card over DJI's menu that core.display shows (tg_ui_open_popup, as the Analog mod's
 * channel page, tinkerglass-mod-analog#33). The card is the canvas' rectangle OX, OY, OW x OH; the rest is not shown. */
#define CH_POPUP (TG_TUNE_LAYOUT == 2)
#if CH_POPUP
#define OX      340             /* the library's card (ui_internal.h POP_*) */
#define OY      70
#define OW      1240
#define OH      940
#define BAR_H   84
#define PAN_X   OX
#define PAN_W   OW
#define SIDE_W  270
#define SIDE_PAD 36
#define PAGE_X  (PAN_X + SIDE_W + 30)
#define PAGE_W  (PAN_X + PAN_W - PAGE_X - 30)
#define CELL_W  ((PAGE_W - 40) / 3)
#define CELL_H  120
#define GRID_Y  (OY + 300)
#else
#define OX      0
#define OY      0
#define OW      TG_UI_W
#define OH      TG_UI_H
#define BAR_H   84
#define PAN_X   120
#define PAN_W   (TG_UI_W - 2 * PAN_X)
#define SIDE_W  440
#define SIDE_PAD 50
#define PAGE_X  (PAN_X + SIDE_W + 40)
#define PAGE_W  (PAN_X + PAN_W - PAGE_X - 40)
#define CELL_W  360
#define CELL_H  140
#define GRID_Y  360
#endif

static void draw_bars(tg_ui *ui, int x, int y, int level) {
    for (int i = 0; i < 5; i++) {
        int h = 12 + i * 9;
        tg_ui_rect(ui, x + i * 14, y + 48 - h, 9, h, 0, i < level ? C_GREEN : C_DIM);
    }
}

static void draw_cell(tg_ui *ui, const view_t *v, const ch_row_t rows[NUM_CH], int c, int r) {
    const char *lbl = PAGE[v->page][c][r];
    if (!lbl) return;
    const int x = PAGE_X + c * (CELL_W + 20), y = GRID_Y + r * (CELL_H + 10);
    const int i = ch_of_label(lbl);
    const int sel = v->focus == 1 && v->col == c && v->row == r;
    if (sel) {
        tg_ui_rect(ui, x, y, CELL_W, CELL_H, 0, C_SEL);
        tg_ui_outline(ui, x, y, CELL_W, CELL_H, 0, 3, C_WHITE);
    }
    const ch_row_t *row = i >= 0 ? &rows[i] : NULL;
    /* only shown: 5.8 GHz SRD band (ofdm_channels.h), a channel outside it greyed */
    const int srd = row ? ofdm_ch_srd(OFDM_CH[i].freq_mhz) : 0;
    const char *note = srd == 2 ? "outside 5.8 GHz SRD" : srd == 1 ? "edge of band" : NULL;
    /* status mark: green OpenOFDM narrow, amber OpenOFDM wide, grey nothing (yet) */
    uint32_t mark = !row ? C_DIM : row->hit == 1 ? C_GREEN : row->hit == 2 ? C_AMBER : row->scanned ? C_GREY : C_DIM;
    tg_ui_rect(ui, x + 22, y + 30, 30, 30, 0, mark);
    const int lw = tg_ui_text(ui, TG_FONT_TITLE, x + 72, y + 18, lbl, !row ? C_DIM : srd == 2 ? C_GREY : C_WHITE);
    char s[48];
    if (!row) snprintf(s, sizeof s, "below range");
    else if (row->scanned) snprintf(s, sizeof s, "%d MHz  %d dBm", OFDM_CH[i].freq_mhz, row->dbm);
    else snprintf(s, sizeof s, "%d MHz", OFDM_CH[i].freq_mhz);
    if (row && row->scanned && tg_ui_text_width(ui, TG_FONT_SMALL, s) > CELL_W - 72 - 8)     /* a narrow cell (the N3's card) */
        snprintf(s, sizeof s, "%d  %d dBm", OFDM_CH[i].freq_mhz, row->dbm);
    const int lh = tg_ui_line_height(ui, TG_FONT_SMALL);
    int fy = note ? y + CELL_H - 8 - 2 * lh : y + 84;
    if (fy < y + 72) fy = y + 72;                            /* under the bars */
    if (note && srd == 2 && tg_ui_text_width(ui, TG_FONT_SMALL, note) > CELL_W - 84) note = "outside SRD";
    tg_ui_text(ui, TG_FONT_SMALL, x + 72, fy, s, row ? C_GREY : C_DIM);
    if (note) tg_ui_text(ui, TG_FONT_SMALL, x + 72, fy + lh, note, srd == 2 ? C_GREY : C_AMBER);
    if (row) draw_bars(ui, x + CELL_W - 92, y + 24, level_of(row));
    if (row && OFDM_CH[i].freq_mhz == v->saved_freq) {      /* left of the bars; "last" where "last used" is too long */
        const char *lu = x + 72 + lw + 14 + tg_ui_text_width(ui, TG_FONT_SMALL, "last used") <= x + CELL_W - 104 ? "last used" : "last";
        tg_ui_text(ui, TG_FONT_SMALL, x + 72 + lw + 14, y + 36, lu, C_RULE);
    }
}

static void draw(tg_ui *ui, const view_t *v, const ch_row_t rows[NUM_CH]) {
    char s[96];
#if CH_POPUP
    /* the card: its corners stay clear (never drawn), the header over a rule, the sidebar beside a line */
    tg_ui_rect(ui, OX, OY, OW, OH, 40, C_PANEL);
    tg_ui_rect(ui, OX + 30, OY + BAR_H, OW - 60, 2, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + SIDE_W, OY + BAR_H + 30, 2, OH - BAR_H - 60, 0, C_DIM);
    {
        const int ty = OY + (BAR_H - tg_ui_line_height(ui, TG_FONT_BODY)) / 2;
        int x = OX + 40;
        x += tg_ui_text(ui, TG_FONT_TITLE, x, OY + (BAR_H - tg_ui_line_height(ui, TG_FONT_TITLE)) / 2, "OPENOFDM", C_WHITE) + 40;
        snprintf(s, sizeof s, "%s", ofdm_ch_label(v->saved_freq));
        x += tg_ui_text(ui, TG_FONT_BODY, x, ty, s, C_WHITE) + 40;
        x += tg_ui_text(ui, TG_FONT_BODY, x, ty, strcmp(v->band, "wide") == 0 ? "Wide" : strcmp(v->band, "narrow") == 0 ? "540p60 Narrow" : "Auto", C_WHITE) + 40;
        snprintf(s, sizeof s, "Gain %d dB", v->gain);
        tg_ui_text(ui, TG_FONT_BODY, x, ty, s, C_WHITE);
    }
#else
    tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, 0xff000000u);

    /* status bar */
    tg_ui_rect(ui, 0, 0, TG_UI_W, BAR_H, 0, C_BAR);
    tg_ui_text(ui, TG_FONT_TITLE, 40, (BAR_H - tg_ui_line_height(ui, TG_FONT_TITLE)) / 2, "OPENOFDM", C_WHITE);
    const int ty = (BAR_H - tg_ui_line_height(ui, TG_FONT_BODY)) / 2;
    snprintf(s, sizeof s, "RF: OpenOFDM %s", ofdm_ch_label(v->saved_freq));
    tg_ui_text(ui, TG_FONT_BODY, 420, ty, s, C_WHITE);
    snprintf(s, sizeof s, "Mode: %s",
             strcmp(v->band, "wide") == 0 ? "Wide 27M" :
             strcmp(v->band, "narrow") == 0 ? "540p60 Narrow" : "Auto");
    tg_ui_text(ui, TG_FONT_BODY, 860, ty, s, C_WHITE);
    snprintf(s, sizeof s, "Gain: %d dB", v->gain);
    tg_ui_text(ui, TG_FONT_BODY, 1340, ty, s, C_WHITE);

    /* the menu: dark panel with cyan accent rules left and right */
    tg_ui_rect(ui, PAN_X, BAR_H, PAN_W, TG_UI_H - BAR_H, 0, C_PANEL);
    tg_ui_rect(ui, PAN_X, BAR_H, 2, TG_UI_H - BAR_H, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + PAN_W - 2, BAR_H, 2, TG_UI_H - BAR_H, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + SIDE_W, BAR_H + 30, 2, TG_UI_H - BAR_H - 60, 0, C_DIM);
#endif

    /* sidebar: the page in view is marked, the focused row filled */
    for (int k = 0; k < 3; k++) {
        const int y = OY + BAR_H + 40 + k * 96;
        const int shown = (k == 0 && v->scanning) || (k > 0 && v->page == k - 1);
        if (v->focus == 0 && v->side == k) tg_ui_rect(ui, PAN_X + 2, y, SIDE_W - 2, 84, 0, C_SEL);
        if (shown) tg_ui_rect(ui, PAN_X + 2, y, 8, 84, 0, C_WHITE);
        tg_ui_text(ui, TG_FONT_STRONG, PAN_X + SIDE_PAD, y + (84 - tg_ui_line_height(ui, TG_FONT_STRONG)) / 2, SIDE[k],
                   v->focus == 0 && v->side == k ? C_WHITE : C_GREY);
        if (k > 0) tg_ui_text(ui, TG_FONT_STRONG, PAN_X + SIDE_W - SIDE_PAD, y + (84 - tg_ui_line_height(ui, TG_FONT_STRONG)) / 2,
                              ">", C_GREY);
    }

    /* the page: progress bar and its line, then the grid */
    const int pb_y = OY + BAR_H + (CH_POPUP ? 50 : 70), pb_w = PAGE_W;
    tg_ui_rect(ui, PAGE_X, pb_y, pb_w, 28, 0, C_WHITE);
    const int fill = v->total ? pb_w * v->done / v->total : 0;
    if (fill > 0) tg_ui_rect(ui, PAGE_X, pb_y, fill, 28, 0, v->scanning ? C_DGREEN : C_GREEN);
    tg_ui_text(ui, TG_FONT_BODY, PAGE_X, pb_y + 48, v->status, C_WHITE);
    tg_ui_text(ui, TG_FONT_STRONG, PAGE_X, GRID_Y - 60, v->page ? "Lowband" : "Raceband", C_GREY);

    for (int c = 0; c < PAGE_COLS[v->page]; c++)
        for (int r = 0; r < 4; r++) draw_cell(ui, v, rows, c, r);

    tg_ui_text(ui, TG_FONT_SMALL, PAGE_X, OY + OH - 70,
               v->scanning ? "Scanning...   BACK  stop" : v->focus ? "OK  watch     BACK  menu" : "OK  select     BACK  close",
               C_GREY);
    tg_ui_present(ui);
}

/* a usable cell from (col,row) on, stepping dc/dr; 0 if none */
static int grid_step(view_t *v, int dc, int dr) {
    int c = v->col, r = v->row;
    for (;;) {
        c += dc; r += dr;
        if (c < 0 || c >= PAGE_COLS[v->page] || r < 0 || r > 3) return 0;
        if (ch_of_label(PAGE[v->page][c][r]) >= 0) { v->col = c; v->row = r; return 1; }
    }
}

static void grid_enter(view_t *v) {
    v->focus = 1;
    v->col = v->row = 0;
    if (ch_of_label(PAGE[v->page][0][0]) < 0) grid_step(v, 0, 1);
    /* on the last channel when it is on this page */
    for (int c = 0; c < PAGE_COLS[v->page]; c++)
        for (int r = 0; r < 4; r++) {
            int i = ch_of_label(PAGE[v->page][c][r]);
            if (i >= 0 && OFDM_CH[i].freq_mhz == v->saved_freq) { v->col = c; v->row = r; }
        }
}

static void grid_to_channel(view_t *v, int ch) {
    for (int p = 0; p < 2; p++)
        for (int c = 0; c < PAGE_COLS[p]; c++)
            for (int r = 0; r < 4; r++)
                if (ch_of_label(PAGE[p][c][r]) == ch) { v->page = p; v->focus = 1; v->col = c; v->row = r; return; }
}

/* Analog still has the video plane. Use a popup before opening the full-screen picker. */
static int switch_from_analog(const char *dir, int interactive) {
    int state = ofdm_analog_state(dir);
    if (!state) return 1;
    if (!interactive) {
        tgc_log('W', "open_ofdm", "Direct launch skipped: radio unavailable");
        return 0;
    }
    tg_ui *ui = tg_ui_open_popup("open_ofdm_switch");
    if (!ui) return 0;
    const char *error = "Cannot check Analog radio ownership";
    if (state < 0) goto failed;
    tg_ui_message(ui, "Switch from Analog to OpenOFDM?", "OK  stop Analog video and switch     BACK  keep Analog");
    if (tg_ui_present(ui) < 0) goto cancel;
    for (;;) {
        int k = tg_ui_key(ui, -1);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) goto cancel;
        if (k == TG_UI_OK) break;
    }

    state = ofdm_analog_state(dir);
    if (state < 0) goto failed;
    if (!state) { tg_ui_close(ui); return 1; }

    /* Same request as Analog's Select Aircraft hook. Its worker owns the
     * mode change, child shutdown and return to stock radio firmware. */
    char leave[TGC_PATH_MAX];
    tgc_join(leave, sizeof leave, dir, TG_OPEN_OFDM_ANALOG_LEAVE);
    if (tgc_write_str(leave, "1\n") < 0) {
        error = "Could not ask Analog to stop";
        goto failed;
    }
    tgc_log('I', "open_ofdm", "Asked Analog to release the radio");
    tg_ui_message(ui, "Switching to OpenOFDM...", "Waiting for Analog to stop. BACK closes OpenOFDM.");
    tg_ui_present(ui);
    const int64_t end = tgc_mono_ms() + TG_OPEN_OFDM_ANALOG_WAIT_MS;
    while ((state = ofdm_analog_state(dir)) > 0) {
        if (tgc_mono_ms() >= end) {
            error = "Analog did not release the radio in time";
            goto failed;
        }
        int k = tg_ui_key(ui, TG_OPEN_OFDM_ANALOG_POLL_MS);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) goto cancel;
    }
    if (state < 0) goto failed;
    tg_ui_close(ui);
    return 1;

failed:
    tgc_log('W', "open_ofdm", "%s", error);
    tg_ui_message(ui, error, "Select a DJI aircraft, wait for O4, then try OpenOFDM again.");
    tg_ui_present(ui);
    tg_ui_key(ui, TG_OPEN_OFDM_ANALOG_NOTICE_MS);
cancel:
    tg_ui_close(ui);
    return 0;
}

/* Analog may have started while the picker was open. */
static int radio_free(const char *dir, tg_ui *ui) {
    if (!ofdm_analog_state(dir)) return 1;
    tgc_log('W', "open_ofdm", "Radio unavailable");
    if (ui) {
        tg_ui_message(ui, "Radio busy", "Reopen OpenOFDM to switch from Analog.");
        tg_ui_present(ui);
        tg_ui_key(ui, TG_OPEN_OFDM_ANALOG_NOTICE_MS);
    }
    return 0;
}

/* The scan in a child; its results file grows a line a channel (open_ofdm_view scan writes <out>.tmp as it goes).
 * Returns the channel to open right away, -1: none. */
static int do_scan(tg_ui *ui, view_t *v, ch_row_t rows[NUM_CH], const char *scan_path) {
    char tmp[300], gain_s[16];
    snprintf(tmp, sizeof tmp, "%s.tmp", scan_path);
    snprintf(gain_s, sizeof gain_s, "%d", v->gain);
    unlink(tmp);
    pid_t pid = fork();
    if (pid == 0) {
        char bin[256];
        execl(ofdm_view_bin(bin, sizeof bin), "open_ofdm_view", "scan", "--gain", gain_s, "--out", scan_path, (char *)NULL);
        _exit(127);
    }
    if (pid < 0) { snprintf(v->status, sizeof v->status, "Scan failed to start"); return -1; }
    v->scanning = 1; v->done = 0; v->total = NUM_CH;
    for (int i = 0; i < NUM_CH; i++) rows[i] = (ch_row_t){ .dbm = -120 };
    int st = 0, whole = 0;      /* whole: it ran to its end; if not, the file may be an earlier scan's */
    for (;;) {
        pid_t w = waitpid(pid, &st, WNOHANG);
        v->done = load_rows(rows, tmp);
        snprintf(v->status, sizeof v->status, "Scanning %d / %d", v->done, NUM_CH);
        draw(ui, v, rows);
        if (w == pid || w < 0) { whole = w == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0; break; }
        int k = tg_ui_key(ui, 150);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) { kill(pid, SIGTERM); waitpid(pid, &st, 0); break; }
    }
    v->scanning = 0;
    const int got = load_rows(rows, scan_path);
    v->done = got;
    int found = 0, sole = 0;
    scan_hit_t h[NUM_CH];
    for (int i = 0; i < NUM_CH; i++) {
        h[i] = (scan_hit_t){ OFDM_CH[i].freq_mhz, rows[i].dbm, rows[i].hit, rows[i].side };
        found += rows[i].hit != 0;
    }
    const int best = scan_pick(h, NUM_CH, &sole);
    if (!got) snprintf(v->status, sizeof v->status, "Scan stopped");
    else if (!found) snprintf(v->status, sizeof v->status, "Scanning done: no OpenOFDM signal found");
    else if (sole) snprintf(v->status, sizeof v->status, "Scanning done: one transmitter, on %s", OFDM_CH[best].label);
    else snprintf(v->status, sizeof v->status, "Scanning done: %d OpenOFDM found", found);
    if (best >= 0) grid_to_channel(v, best);
    if (!whole || !sole || got < NUM_CH || !v->open_found) return -1;
    for (int left = 30; left > 0; left--) {                 /* 3 s: OK now, any other key not at all */
        snprintf(v->status, sizeof v->status, "Found %s, opens in %d s. BACK: stay here", OFDM_CH[best].label, (left + 9) / 10);
        if (left % 10 == 0) draw(ui, v, rows);
        const int k = tg_ui_key(ui, 100);
        if (k == TG_UI_OK) break;
        if (k != TG_UI_NONE) { snprintf(v->status, sizeof v->status, "Scanning done: one transmitter, on %s", OFDM_CH[best].label); return -1; }
    }
    return best;
}


/* ---- DJI's camera view (Real View, view/camera_view.h) ---- */
#define CAM_CLOSE_MS 12000              /* closed (0.5 s), settled (1.5 s) and the viewer back (some 0.2 s), with room */
#define OPEN_TRIES   6                  /* the list's screen: DJI's liveview keeps the video plane for a while after the view */

static const char *run_file(char *out, size_t n, const char *name) {
    const char *d = getenv("TG_RUN_DIR");
    snprintf(out, n, "%s/%s", d && *d ? d : "/tmp", name);
    return out;
}

/* A viewer holds its run lock. Looked at shared, as entry.c does, so that a look of entry.c's is not taken for one */
static int viewer_runs(void) {
    char lock[300];
    const int fd = open(run_file(lock, sizeof lock, "view.lock"), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    const int free_ = flock(fd, LOCK_SH | LOCK_NB) == 0;
    close(fd);
    return !free_;
}

/* A message for some seconds, where a screen can be had: a popup, else nothing but the log */
static void tell_user(const char *title, const char *text) {
    tgc_log('W', "open_ofdm_channels", "%s: %s", title, text);
    tg_ui *ui = tg_ui_open_popup("open_ofdm_notice");
    if (!ui) return;
    tg_ui_message(ui, title, text);
    tg_ui_present(ui);
    tg_ui_key(ui, TG_OPEN_OFDM_ANALOG_NOTICE_MS);
    tg_ui_close(ui);
}

/* OpenOFDM picked in the menu while DJI's camera view is open: the view has the video plane. It is closed first (the
 * UI's side does it, see_through.c), and the list waits until it is closed and settled. A viewer that gave the screen
 * up for the view comes back by itself then: that is OpenOFDM opened, the list is not needed. Returns 1: go on to the
 * list; 0: done (OpenOFDM's picture is in front, or it could not be done and the pilot was told) */
static int camera_view_first(void) {
    char want_p[300], away_p[300], close_p[300];
    run_file(want_p, sizeof want_p, CAMVIEW_FILE);
    run_file(away_p, sizeof away_p, CAMVIEW_ACK);
    run_file(close_p, sizeof close_p, CAMVIEW_CLOSE);
    int viewer = viewer_runs(), want = cv_read(want_p), away = cv_read(away_p);
    if (cv_settled(want, away, viewer)) {
        if (!viewer) return 1;
        /* (as before this, the list cannot show over a viewer: its plane) */
        tgc_log('I', "open_ofdm_channels", "OpenOFDM runs already: its picture stays in front");
        return 0;
    }
    if (want > 0) {
        if (cv_write(close_p, 1) < 0) {
            tell_user("DJI's camera view is open", "Double tap to close it, then open OpenOFDM again.");
            return 0;
        }
        tgc_log('I', "open_ofdm_channels", "DJI's camera view is open: asked to close it first");
    }
    const int64_t t0 = tgc_mono_ms();
    for (;;) {
        usleep(100 * 1000);
        viewer = viewer_runs(); want = cv_read(want_p); away = cv_read(away_p);
        if (cv_settled(want, away, viewer)) break;
        if (tgc_mono_ms() - t0 > CAM_CLOSE_MS) {
            unlink(close_p);
            tell_user(want ? "DJI's camera view did not close" : "OpenOFDM did not come back",
                      "Double tap to close the camera view, then open OpenOFDM again.");
            return 0;
        }
    }
    tgc_log('I', "open_ofdm_channels", "DJI's camera view is closed after %.1f s%s", (tgc_mono_ms() - t0) / 1000.0,
            viewer ? ": OpenOFDM's picture is back" : ", the list opens");
    return !viewer;
}

/* The list's screen. The video plane may still be DJI's for a moment after its camera view or liveview: tried again,
 * and if it stays taken the pilot is told, never left without a word */
static tg_ui *open_list(void) {
    for (int i = 0; i < OPEN_TRIES; i++) {
        tg_ui *ui = CH_POPUP ? tg_ui_open_popup("open_ofdm_channels") : tg_ui_open("open_ofdm_channels");
        if (ui) return ui;
        if (i + 1 < OPEN_TRIES) usleep(1000 * 1000);
    }
    tell_user("OpenOFDM cannot open", "The video plane is taken (DJI's camera view or live view). Try again in a moment.");
    return NULL;
}

/* ---- the test plan (testplan.h): "Next test" and "Restart tests" on the mod's page ---- */
#define TP_FILE      "testplan.txt"
#define TP_POS_FILE  "testplan.pos"
#define TP_CLOSE_MS  25000              /* a viewer ends within this (DSP: the stock radio is loaded back) */

static const char *tp_mod(void) {
    const char *m = getenv("TG_MOD_ID");
    return m && *m ? m : "open_ofdm";
}

/* A setting of dev.conf (view/dev_conf.h), not of the menu: the development switches, and the engine, whose other
 * values only dev.conf has (so a test's engine goes there always: dev.conf's would win over the menu's) */
static int tp_dev(const char *key) {
    return ofdm_dev_key(key) || !strcmp(key, "engine");
}

static int tp_check(const char *key, const char *val, void *ctx) {
    (void)ctx;
    if (tp_dev(key)) return TP_OK;
    tgc_cfg_field f;
    char out[TGC_CFG_VALUE];
    if (!tgc_cfg_field_get(tp_mod(), key, &f)) return TP_UNKNOWN;
    return tgc_cfg_normalize(&f, val, out, sizeof out) ? TP_BAD_VALUE : TP_OK;
}

static void tp_log(const char *run_dir, const char *line) {
    char p[300];
    snprintf(p, sizeof p, "%s/%s", run_dir && *run_dir ? run_dir : "/tmp", TG_OPEN_OFDM_LOG_FILE);
    FILE *f = fopen(p, "a");
    if (!f) return;
    fprintf(f, "%s\n", line);
    fclose(f);
}

/* The viewer, if one runs, ends as at BACK; 0 when none runs (any more), -1 if it did not end */
static int tp_close_view(const char *run_dir) {
    char lock[300], st[300], text[TG_HOME_STATUS_MAX + 1];
    snprintf(lock, sizeof lock, "%s/view.lock", run_dir && *run_dir ? run_dir : "/tmp");
    snprintf(st, sizeof st, "%s/status", run_dir && *run_dir ? run_dir : "/tmp");
    int fd = open(lock, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    int sent = 0;
    for (int ms = 0; ms <= TP_CLOSE_MS; ms += 100) {
        if (flock(fd, LOCK_EX | LOCK_NB) == 0) { close(fd); return 0; }      /* entry.c looks only for a moment */
        if (!sent && tg_status_read(st, text, sizeof text) == 0) {
            tg_status s;
            tg_status_parse(text, &s);
            char cmd[300] = "", cp[48];
            snprintf(cp, sizeof cp, "/proc/%ld/cmdline", s.pid);
            if (s.pid > 1 && tg_status_writer_alive(&s) && tgc_read(cp, cmd, sizeof cmd) > 0 && strstr(cmd, "open_ofdm_view")) {
                kill((pid_t)s.pid, SIGTERM);
                sent = 1;
            }
        }
        usleep(100 * 1000);
    }
    close(fd);
    return -1;
}

/* A screen for a moment: title, its lines; OK or BACK end it early */
static void tp_show(const char *title, uint32_t tone, const char *const *lines, const uint32_t *colours, int n, int ms) {
    tg_ui *ui = tg_ui_open("open_ofdm_tests");
    if (!ui) return;
    tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, 0xff000000u);
    tg_ui_rect(ui, PAN_X, 160, PAN_W, TG_UI_H - 320, 0, C_PANEL);
    tg_ui_rect(ui, PAN_X, 160, 2, TG_UI_H - 320, 0, C_RULE);
    tg_ui_rect(ui, PAN_X + PAN_W - 2, 160, 2, TG_UI_H - 320, 0, C_RULE);
    tg_ui_text(ui, TG_FONT_TITLE, PAN_X + 60, 210, title, tone);
    const int lh = tg_ui_line_height(ui, TG_FONT_BODY) + 12;
    for (int i = 0; i < n && 320 + i * lh < TG_UI_H - 200; i++)
        tg_ui_text(ui, TG_FONT_BODY, PAN_X + 60, 320 + i * lh, lines[i], colours ? colours[i] : C_WHITE);
    tg_ui_present(ui);
    for (int left = ms; left > 0; left -= 100) {
        const int k = tg_ui_key(ui, 100);
        if (k == TG_UI_OK || k == TG_UI_BACK || k == TG_UI_EXIT) break;
    }
    tg_ui_close(ui);
}

/* One press. 1: open the last channel now; 0: nothing more to do. */
static int tp_step(const char *data_dir, const char *run_dir, int restart) {
    char plan_p[300], pos_p[300], msg[160];
    snprintf(plan_p, sizeof plan_p, "%s/%s", data_dir, TP_FILE);
    snprintf(pos_p, sizeof pos_p, "%s/%s", data_dir, TP_POS_FILE);
    static char text[TP_MAX_BLOCKS * 2048];
    static tp_plan plan;
    char err[96];
    if (tgc_read(plan_p, text, sizeof text) < 0) {
        const char *l[] = { "There is no test plan on the goggles:", plan_p };
        tp_show("NO TEST PLAN", C_AMBER, l, NULL, 2, 4000);
        return 0;
    }
    if (tp_parse(text, &plan, err, sizeof err) < 0) {
        snprintf(msg, sizeof msg, "open_ofdm: TEST PLAN BROKEN: %s", err);
        tp_log(run_dir, msg);
        const char *l[] = { TP_FILE, err, "Nothing was changed." };
        tp_show("TEST PLAN BROKEN", C_AMBER, l, NULL, 3, 6000);
        return 0;
    }
    char pos_t[64] = "";
    tgc_read(pos_p, pos_t, sizeof pos_t);
    const int done = tp_pos_read(pos_t, plan.sig, plan.n);
    const int idx = tp_next(&plan, done, restart);
    if (idx < 0) {
        snprintf(msg, sizeof msg, "open_ofdm: TESTS DONE (%d)", plan.n);
        tp_log(run_dir, msg);
        const char *l[] = { "All tests of the plan are done.", "Restart tests begins at the first one again." };
        tp_show("TESTS DONE", C_GREEN, l, NULL, 2, 4000);
        return 0;
    }

    if (tp_close_view(run_dir) < 0) {               /* first closed: a live setting written now would tune anew */
        snprintf(msg, sizeof msg, "open_ofdm: TEST %d/%d not applied: the channel did not close", idx + 1, plan.n);
        tp_log(run_dir, msg);
        const char *l[] = { "The open channel did not close.", "Nothing was changed: leave it with BACK and press again." };
        tp_show("TEST NOT APPLIED", C_AMBER, l, NULL, 2, 6000);
        return 0;
    }

    const tp_block *b = &plan.b[idx];
    const char *keys[TP_MAX_KV], *vals[TP_MAX_KV];
    char skipped[512];
    const int nk = tp_split(b, tp_check, NULL, keys, vals, skipped, sizeof skipped);
    /* dev.conf's first: the menu's engine too, if it has the value */
    const char *ck[TP_MAX_KV], *cv[TP_MAX_KV];
    int nc = 0, ndev = 0;
    static char dev_t[8192], dev_o[8192];
    char dev_p[300];
    snprintf(dev_p, sizeof dev_p, "%s/%s", data_dir, OFDM_DEV_FILE);
    if (tgc_read(dev_p, dev_t, sizeof dev_t) < 0) dev_t[0] = 0;
    for (int i = 0; i < nk; i++) {
        if (!tp_dev(keys[i])) { ck[nc] = keys[i]; cv[nc++] = vals[i]; continue; }
        if (ofdm_conf_set(dev_t, keys[i], vals[i], dev_o, sizeof dev_o) == 0) { memcpy(dev_t, dev_o, sizeof dev_t); ndev++; }
        tgc_cfg_field f;
        char out[TGC_CFG_VALUE];
        if (!ofdm_dev_key(keys[i]) && tgc_cfg_field_get(tp_mod(), keys[i], &f) && !tgc_cfg_normalize(&f, vals[i], out, sizeof out)) {
            ck[nc] = keys[i]; cv[nc++] = vals[i];
        }
    }
    if (ndev && tgc_write_atomic(dev_p, dev_t, strlen(dev_t), 0644) < 0) {
        snprintf(msg, sizeof msg, "open_ofdm: TEST %d/%d not applied: %s not written (%s)", idx + 1, plan.n, OFDM_DEV_FILE, strerror(errno));
        tp_log(run_dir, msg);
        const char *l[] = { "The settings could not be stored.", msg + 11 };
        tp_show("TEST NOT APPLIED", C_AMBER, l, NULL, 2, 6000);
        return 0;
    }
    char bad[TGC_CFG_KEY] = "";
    int reload = 0;
    if (nc && tgc_cfg_set(tp_mod(), nc, ck, cv, &reload, bad, sizeof bad) < 0) {
        snprintf(msg, sizeof msg, "open_ofdm: TEST %d/%d not applied: settings not stored (%s%s%s)", idx + 1, plan.n,
                 strerror(errno), bad[0] ? ", " : "", bad);
        tp_log(run_dir, msg);
        const char *l[] = { "The settings could not be stored.", msg + 11 };
        tp_show("TEST NOT APPLIED", C_AMBER, l, NULL, 2, 6000);
        return 0;
    }
    char pos_new[64];
    tp_pos_format(pos_new, sizeof pos_new, idx + 1, plan.sig);
    tgc_write_atomic(pos_p, pos_new, strlen(pos_new), 0644);

    char line[1024];
    tp_log_line(line, sizeof line, idx, &plan, keys, vals, nk, skipped);
    tp_log(run_dir, line);
    char title[TP_NAME + 32];
    snprintf(title, sizeof title, "TEST %d/%d: %s", idx + 1, plan.n, b->name);

    /* the screen: what was set, what was skipped */
    static char rows[TP_MAX_KV + 2][TP_KEY + TP_VAL + 8];
    const char *l[TP_MAX_KV + 2];
    uint32_t c[TP_MAX_KV + 2];
    int n = 0;
    for (int i = 0; i < nk; i++) {
        snprintf(rows[n], sizeof rows[n], "%s = %s", keys[i], vals[i]);
        l[n] = rows[n]; c[n++] = C_WHITE;
    }
    if (!nk) { l[n] = "No settings: the channel opens as it is."; c[n++] = C_GREY; }
    if (skipped[0]) {
        snprintf(rows[n], sizeof rows[n], "SKIPPED: %.*s", (int)sizeof rows[n] - 12, skipped);
        l[n] = rows[n]; c[n++] = C_AMBER;
    }
    tp_show(title, C_WHITE, l, c, n, skipped[0] ? 5000 : 2500);
    return 1;
}

int main(int argc, char **argv) {
    int straight = argc > 1 && !strcmp(argv[1], "--last");     /* the last channel, without the list */
    const int next_test = argc > 1 && !strcmp(argv[1], "--next-test"), restart_tests = argc > 1 && !strcmp(argv[1], "--restart-tests");
    char analog_dir[TGC_PATH_MAX];
    tgc_path(analog_dir, sizeof analog_dir, TG_PATH_ANALOG_DIR);
    if (!switch_from_analog(analog_dir, !straight && !next_test && !restart_tests)) return 0;
    const char *data_dir = getenv("TG_DATA_DIR");
    const char *cfg_file = getenv("TG_CONFIG_FILE");
    char conf_path[256] = "", scan_path[256] = "";
    if (data_dir && data_dir[0]) {
        snprintf(conf_path, sizeof conf_path, "%s/%s", data_dir, TG_OPEN_OFDM_CONF_FILE);
        snprintf(scan_path, sizeof scan_path, "%s/scan-results.txt", data_dir);
    } else {
        snprintf(scan_path, sizeof scan_path, "/tmp/open_ofdm-scan.txt");
    }
    if (next_test || restart_tests) {           /* the settings first: the viewer and what follows here read them */
        if (!data_dir || !data_dir[0] || !tp_step(data_dir, getenv("TG_RUN_DIR"), restart_tests)) return 0;
        straight = 1;
    }

    char band[16]; int gain = 12, osd = 1, open_found = 0;
    read_mod_cfg(cfg_file, band, sizeof band, &gain, &osd, &open_found);
    {                                                       /* "RF gain at the start" is dev.conf's now */
        gain = 12;                                          /* not what an older version left in the menu's file */
        char dev_p[300], dev_t[2048], g[16];
        snprintf(dev_p, sizeof dev_p, "%s/%s", data_dir && data_dir[0] ? data_dir : "/tmp", OFDM_DEV_FILE);
        if (tgc_read(dev_p, dev_t, sizeof dev_t) >= 0 && ofdm_conf_value(dev_t, "gain", g, sizeof g)) gain = atoi(g);
    }
    view_t v = { .saved_freq = conf_path[0] ? read_saved_freq(conf_path) : TG_OPEN_OFDM_DEFAULT_FREQ,
                 .gain = gain, .band = band, .total = NUM_CH, .open_found = open_found };
    ch_row_t rows[NUM_CH];
    v.done = load_rows(rows, scan_path);
    snprintf(v.status, sizeof v.status, v.done ? "Last scan" : "Scan Ready");

    /* start on the last channel's page, in the grid */
    const int last = ofdm_ch_index(v.saved_freq);
    if (last >= 0) grid_to_channel(&v, last);
    else grid_enter(&v);
    v.side = v.page + 1;

    int launch = straight ? last : -1;
    if (launch < 0 && !camera_view_first()) return 0;
    tg_ui *ui = launch >= 0 ? NULL : open_list();
    if (launch < 0) {
        if (!ui) return 1;
        tg_ui_key_sounds(ui);
    }
    while (launch < 0) {
        draw(ui, &v, rows);
        const int k = tg_ui_key(ui, 500);
        if (k == TG_UI_EXIT) break;
        if (v.focus == 0) {
            if (k == TG_UI_UP && v.side > 0) v.side--;
            else if (k == TG_UI_DOWN && v.side < 2) v.side++;
            else if (k == TG_UI_BACK) break;
            else if (k == TG_UI_OK || k == TG_UI_RIGHT) {
                if (v.side == 0) {
                    if (k == TG_UI_OK && radio_free(analog_dir, ui)) launch = do_scan(ui, &v, rows, scan_path);
                } else { v.page = v.side - 1; grid_enter(&v); }
            }
            if (v.side > 0) v.page = v.side - 1;      /* the band under the cursor is shown */
        } else {
            if (k == TG_UI_UP) grid_step(&v, 0, -1);
            else if (k == TG_UI_DOWN) grid_step(&v, 0, 1);
            else if (k == TG_UI_RIGHT) grid_step(&v, 1, 0);
            else if (k == TG_UI_LEFT) { if (!grid_step(&v, -1, 0)) { v.focus = 0; v.side = v.page + 1; } }
            else if (k == TG_UI_BACK) { v.focus = 0; v.side = v.page + 1; }
            else if (k == TG_UI_OK) { launch = ch_of_label(PAGE[v.page][v.col][v.row]); if (launch >= 0) break; }
        }
    }
    if (launch >= 0 && !radio_free(analog_dir, ui)) launch = -1;
    if (ui) tg_ui_close(ui);

    if (launch < 0) return 0;
    /* Of the scan's guess only "wide" is handed on, and not over the setting: the viewer tests for narrow itself, more
     * carefully than one short look, and a wrong one here would hold for the whole flight */
    if (rows[launch].hit == 2 && !strcmp(band, "auto")) snprintf(band, sizeof band, "wide");
    if (conf_path[0]) save_freq(conf_path, OFDM_CH[launch].label, OFDM_CH[launch].freq_mhz);

    char freq_s[16], gain_s[16], osd_s[8];
    snprintf(freq_s, sizeof freq_s, "%d", OFDM_CH[launch].freq_mhz);
    snprintf(gain_s, sizeof gain_s, "%d", gain);
    snprintf(osd_s, sizeof osd_s, "%d", osd);

    char bin[256];
    execl(ofdm_view_bin(bin, sizeof bin), "open_ofdm_view", "-f", freq_s, "--band", band, "--gain", gain_s, "--osd", osd_s, (char *)NULL);
    return 1;
}
