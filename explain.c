/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * explain.c — "What do these do?" on the mod's page: the main settings in a few words, as tinkerglass does not bring a
 * mod's help texts to the goggles. Drawn as channels.c draws its screens. UP/DOWN scroll, OK or BACK close.
 *
 * With testmode=1 in data/open_ofdm/dev.conf (view/dev_conf.h) the page also runs the test plan: OK is Next test, RIGHT
 * Restart tests (channels --next-test / --restart-tests, which were entries on the mod's page before).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_ui.h"
#include "tgc.h"
#include "view/dev_conf.h"

#define C_BG     0xff000000u
#define C_PANEL  0xff202020u
#define C_RULE   0xff7de3ffu
#define C_WHITE  0xffffffffu
#define C_GREY   0xff9a9a9au
#define C_GREEN  0xff00ff00u
#define C_AMBER  0xffffb000u

#define PAN_X   160
#define PAN_W   (TG_UI_W - 2 * PAN_X)
#define TOP     110
#define TEXT_X  (PAN_X + 60)
#define TEXT_W  (PAN_W - 120)

typedef struct { const char *name, *tag, *text; } topic_t;

static const topic_t TOPICS[] = {
    { "DSP", "recommended", "Decodes on the radio chip with all 4 antennas. Lowest latency (about 3 ms behind HDZero goggles) and the cleanest "
      "picture in our flights." },
    { "E3T", NULL, "Decodes on the goggles' processor. About 10 ms more latency and more glitches. Needed for 540p60 "
      "(narrow band)." },
    { "Recording", NULL, "DJI: small files, 30 fps. Lossless: every picture at the camera's rate (60 fps, 540p90: 90), about 620 MB a "
      "minute, plays on a computer (tools/cells). Both: the two at once." },
    { "Resume last channel", NULL, "Opens the channel you flew last when the goggles start." },
    { "On signal loss", NULL, "The last picture stays with SIGNAL LOST and the seconds since it while the goggles search; the "
      "picture goes on when it comes back. The search page only after the time set (8 s)." },
    { "Settings", NULL, "Simple shows these; Advanced shows all." },
};
#define NTOPICS (int)(sizeof TOPICS / sizeof TOPICS[0])

#define MAX_LINES 64
typedef struct { char text[200]; int font; uint32_t colour; int gap; } line_t;

/* text wrapped to TEXT_W into lines[], from *n on */
static void wrap(tg_ui *ui, const char *text, int font, uint32_t colour, line_t *lines, int *n) {
    const char *p = text;
    while (*p && *n < MAX_LINES) {
        size_t fit = 0, best = 0;
        char buf[200];
        for (;;) {
            size_t next = fit;
            while (p[next] == ' ') next++;
            while (p[next] && p[next] != ' ') next++;
            if (next >= sizeof buf) break;
            memcpy(buf, p, next);
            buf[next] = 0;
            if (best && tg_ui_text_width(ui, font, buf) > TEXT_W) break;
            best = next;
            if (!p[next]) break;
            fit = next;
        }
        if (!best) best = strlen(p) < sizeof buf - 1 ? strlen(p) : sizeof buf - 1;     /* one word wider than the page */
        line_t *l = &lines[(*n)++];
        snprintf(l->text, sizeof l->text, "%.*s", (int)best, p);
        l->font = font;
        l->colour = colour;
        l->gap = 0;
        p += best;
        while (*p == ' ') p++;
    }
}

static int build(tg_ui *ui, line_t *lines) {
    int n = 0;
    for (int i = 0; i < NTOPICS && n < MAX_LINES; i++) {
        char head[96];
        snprintf(head, sizeof head, "%s%s%s%s", TOPICS[i].name, TOPICS[i].tag ? " (" : "",
                 TOPICS[i].tag ? TOPICS[i].tag : "", TOPICS[i].tag ? ")" : "");
        const int first = n;
        wrap(ui, head, TG_FONT_STRONG, TOPICS[i].tag ? C_GREEN : C_RULE, lines, &n);
        if (i && first < n) lines[first].gap = 1;
        wrap(ui, TOPICS[i].text, TG_FONT_BODY, C_WHITE, lines, &n);
    }
    return n;
}

static void draw(tg_ui *ui, const line_t *lines, int n, int first, int *shown, int testmode) {
    tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, C_BG);
    tg_ui_rect(ui, PAN_X, TOP - 40, PAN_W, TG_UI_H - 2 * (TOP - 40), 0, C_PANEL);
    tg_ui_rect(ui, PAN_X, TOP - 40, 2, TG_UI_H - 2 * (TOP - 40), 0, C_RULE);
    tg_ui_rect(ui, PAN_X + PAN_W - 2, TOP - 40, 2, TG_UI_H - 2 * (TOP - 40), 0, C_RULE);
    tg_ui_text(ui, TG_FONT_TITLE, TEXT_X, TOP, "What do these do?", C_WHITE);
    const int bottom = TG_UI_H - TOP - 60;
    int y = TOP + tg_ui_line_height(ui, TG_FONT_TITLE) + 30, i = first;
    for (; i < n; i++) {
        const int lh = tg_ui_line_height(ui, lines[i].font) + 8, gap = lines[i].gap ? 26 : 0;
        if (y + gap + lh > bottom) break;
        y += gap;
        tg_ui_text(ui, lines[i].font, TEXT_X, y, lines[i].text, lines[i].colour);
        y += lh;
    }
    *shown = i - first;
    char hint[160];
    snprintf(hint, sizeof hint, "%s%s", first + *shown < n || first ? "UP/DOWN scroll  \xc2\xb7  " : "",
             testmode ? "OK next test  \xc2\xb7  RIGHT restart tests  \xc2\xb7  BACK close" : "OK or BACK close");
    tg_ui_text(ui, TG_FONT_SMALL, TEXT_X, bottom + 10, hint, testmode ? C_AMBER : C_GREY);
    tg_ui_present(ui);
}

static int testmode_on(void) {
#ifndef OFDM_TESTMODE                       /* the test plan is a development tool: only in builds for it (dev branch) */
    return 0;
#endif
    char p[300], text[4096], v[8];
    const char *data = getenv("TG_DATA_DIR");
    if (data && *data) snprintf(p, sizeof p, "%s/%s", data, OFDM_DEV_FILE);
    else snprintf(p, sizeof p, "%s", OFDM_DEV_PATH);
    if (tgc_read(p, text, sizeof text) < 0) return 0;
    return ofdm_conf_value(text, "testmode", v, sizeof v) && v[0] == '1';
}

int main(void) {
    const int testmode = testmode_on();
    tg_ui *ui = tg_ui_open("open_ofdm_explain");
    if (!ui) return 1;
    tg_ui_key_sounds(ui);
    static line_t lines[MAX_LINES];
    const int n = build(ui, lines);
    int first = 0, shown = 0;
    const char *run = NULL;
    for (;;) {
        draw(ui, lines, n, first, &shown, testmode);
        const int k = tg_ui_key(ui, 1000);
        if (k == TG_UI_EXIT || k == TG_UI_BACK || k == TG_UI_LEFT) break;
        if (k == TG_UI_UP && first > 0) first--;
        else if (k == TG_UI_DOWN && first + shown < n) first++;
        else if (k == TG_UI_OK) { if (testmode) run = "--next-test"; break; }
        else if (k == TG_UI_RIGHT && testmode &&
                 tg_ui_dialog(ui, "Restart tests", "testplan.txt from its first test again?", "Restart", "Cancel", 0) == 1) {
            run = "--restart-tests";
            break;
        }
    }
    tg_ui_close(ui);
    if (!run) return 0;
    const char *bin = TG_PATH_CURRENT "/mods/open_ofdm/bin/channels";
    execl(bin, "channels", run, (char *)NULL);
    return 1;
}
