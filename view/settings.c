// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dev_conf.h"
#include "rec_mode.h"

const char *ofdm_settings_dev_path = OFDM_DEV_PATH;

static int on_flag(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
}

static int choice(const char *v, const char *const *labels, int dflt) {
    for (int i = 0; labels[i]; i++) {
        if (!strcmp(v, labels[i])) return i;
    }
    return dflt;
}

static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };
/* dev.conf's engines, by OFDM_ENGINE_*; the menu has "DSP (recommended)" and "E3T" */
static const char *const ENGINE[] = { "E3T", "DSP", "DSP 4 antennas", "DSP 4 antennas (upstream)", NULL };
#define ENGINE_MENU_DSP "DSP (recommended)"
static const char *const RX[] = { "Flown", "v3", "v4", NULL };
static const char *const OSD_FONT[] = { "Letters only", "With symbols", "Betaflight font", NULL };
static const char *const WARNINGS[] = { "Off", "Signal and battery", "Recording too", NULL };
static const char *const C2D[] = { "Off", "4 strips", "9 strips", "15 strips", NULL };
static const int C2D_STRIPS[] = { 0, 4, 9, 15 };
static const char *const ASPECT[] = { "16:9 Fullscreen", "Native (1:1)", "Camera shape", NULL };
static const char *const WEIGHTS[] = { "Off", "On", "Faster", "On + corrected", "Faster + corrected", "Steadier", "Steadier + corrected", NULL };
static const char *const BROKEN[] = { "Show", "Soften", "Hide", "Soften + hide", "Hide rows", NULL };

#define CONF_MAX 8192
static int read_text(const char *path, char *buf, size_t n) {
    buf[0] = 0;
    if (!path || !*path) return 0;
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    const size_t got = fread(buf, 1, n - 1, f);
    buf[got] = 0;
    fclose(f);
    return 1;
}

/* dev.conf first, then the menu's file for a key it may have */
typedef struct { const char *cfg, *dev; } conf_t;
static int get(const conf_t *c, const char *key, char *out, size_t n) {
    if (c->dev && ofdm_conf_value(c->dev, key, out, n)) return 1;
    return !ofdm_dev_key(key) && c->cfg && ofdm_conf_value(c->cfg, key, out, n);
}

void ofdm_settings_read(const char *path, ofdm_settings_t *s) {
    s->engine = OFDM_ENGINE_DSP4;
    s->osd = 1;
    s->osd_font = 0;
    s->warnings = 1;    /* Signal and battery */
    s->hud_side = 3;    /* Center */
    s->hud_vpos = 2;    /* Top */
    s->hud_size = 1;    /* Medium */
    s->diversity = 1;   /* Quad (4 antennas) */
    s->aspect = 0;      /* 16:9 Fullscreen */
    s->early = 1;
    s->match = 1;
    s->direct = 0;
    s->radio_part = 32;
    s->ahead = 0;
    s->radio_soon = 0;
    s->trim = 0;
    s->panel90 = 0;
    s->cpu_awake = 0;
    s->panel_rows = 0;
    s->match_first = 0;
    s->lost = 1;        /* with Warnings */
    s->hide = 0;
    s->conceal = 1;     /* Glitch cleanup: Hide */
    s->c2d = 0;
    s->rec_switch = 1;
    s->recording = OFDM_REC_LOSSLESS;
    s->rec_start = OFDM_REC_START_SWITCH;
    s->cells = 0;
    s->rx = 0;          /* Flown (as mod.json: a setting never changed is not in the file) */
    s->dc_frame = 1;
    s->pair = 0;
    s->ant_fast = 0;
    s->look_short = 0;
    s->follow = 0;
    s->follow_fast = 0;
    s->rx_log = 0;
    s->steady = 0;
    s->follow_fix = 0;
    s->testmode = 0;
    char cfg_text[CONF_MAX], dev_text[CONF_MAX];      /* not static: the HUD thread reads them too (hud.c) */
    s->read = read_text(path, cfg_text, sizeof cfg_text);
    s->dev = read_text(ofdm_settings_dev_path, dev_text, sizeof dev_text);
    const conf_t c = { s->read ? cfg_text : NULL, s->dev ? dev_text : NULL };
    char v[96];
#define FLAG(key, field) do { if (get(&c, key, v, sizeof v)) s->field = on_flag(v, s->field); } while (0)
#define PICK(key, field, labels) do { if (get(&c, key, v, sizeof v)) s->field = choice(v, labels, s->field); } while (0)
    FLAG("osd", osd);
    PICK("osd_font", osd_font, OSD_FONT);
    PICK("warnings", warnings, WARNINGS);
    s->lost = s->warnings != 0;
    PICK("hud_side", hud_side, HUD_SIDE);
    PICK("hud_vpos", hud_vpos, HUD_VPOS);
    PICK("hud_size", hud_size, HUD_SIZE);
    if (get(&c, "diversity", v, sizeof v)) s->diversity = !strncmp(v, "Single", 6) ? 0 : 1;
    FLAG("early", early);
    FLAG("match", match);
    if (get(&c, "direct", v, sizeof v)) s->direct = v[0] == '2' ? 2 : on_flag(v, s->direct);
    if (get(&c, "radio_part", v, sizeof v)) { const int n = atoi(v); if (n == 4 || n == 8 || n == 16) s->radio_part = n; }
    if (get(&c, "ahead", v, sizeof v)) { const int us = atoi(v); if (us >= 100 && us <= 3000) s->ahead = us; }
    FLAG("radio_soon", radio_soon);
    FLAG("trim", trim);
    FLAG("panel90", panel90);
    FLAG("cpu_awake", cpu_awake);
    FLAG("panel_rows", panel_rows);
    FLAG("match_first", match_first);
    FLAG("lost", lost);
    if (get(&c, "c2d", v, sizeof v)) s->c2d = C2D_STRIPS[choice(v, C2D, 0)];
    FLAG("rec_switch", rec_switch);
    PICK("rx", rx, RX);
    FLAG("dc_frame", dc_frame);
    FLAG("pair", pair);
    FLAG("ant_fast", ant_fast);
    FLAG("look_short", look_short);
    FLAG("rx_log", rx_log);
    FLAG("testmode", testmode);
    PICK("aspect", aspect, ASPECT);

    /* the engine: the menu's two, or one of dev.conf's */
    if (c.dev && ofdm_conf_value(c.dev, "engine", v, sizeof v))
        s->engine = !strcmp(v, ENGINE_MENU_DSP) ? OFDM_ENGINE_DSP4 : choice(v, ENGINE, s->engine);
    else if (c.cfg && ofdm_conf_value(c.cfg, "engine", v, sizeof v))
        s->engine = !strcmp(v, "E3T") ? OFDM_ENGINE_E3T : OFDM_ENGINE_DSP4;

    /* DSP 4 antennas: weights that follow, faster, unless dev.conf says otherwise */
    int weights = -1;
    if (c.dev && ofdm_conf_value(c.dev, "weights", v, sizeof v)) weights = choice(v, WEIGHTS, 0);
    const int raw = c.dev && (ofdm_conf_value(c.dev, "follow", v, sizeof v) || ofdm_conf_value(c.dev, "steady", v, sizeof v));
    if (weights < 0 && !raw && s->engine == OFDM_ENGINE_DSP4) weights = 2;      /* Faster */
    FLAG("follow", follow);
    FLAG("follow_fast", follow_fast);
    FLAG("steady", steady);
    FLAG("follow_fix", follow_fix);
    if (weights >= 0) {
        s->follow = weights >= 1 && weights <= 4;
        s->follow_fast = weights == 2 || weights == 4;
        s->follow_fix = weights == 3 || weights == 4 || weights == 6;
        s->steady = weights >= 5;
    }

    /* Glitch cleanup; dev.conf's hide= and conceal= over it */
    if (get(&c, "broken", v, sizeof v)) {
        const int broken = choice(v, BROKEN, 2);
        s->hide = broken == 1 || broken == 3;
        s->conceal = broken == 4 ? 2 : broken >= 2;
    }
    FLAG("hide", hide);
    if (get(&c, "conceal", v, sizeof v)) s->conceal = v[0] == '2' ? 2 : on_flag(v, s->conceal);
    if (s->engine == OFDM_ENGINE_E3T && s->conceal) { s->hide = 1; s->conceal = 0; }     /* E3T: Soften */

    s->recording = ofdm_rec_mode(c.cfg);
    s->rec_start = ofdm_rec_start(c.cfg);
    s->cells = ofdm_rec_cells(s->recording);
#undef FLAG
#undef PICK
}

int ofdm_engine_pick(int cli, int raw_bw, const ofdm_settings_t *s) {
    return cli >= 0 ? cli : raw_bw ? OFDM_ENGINE_E3T : s->engine;
}

int ofdm_dsp4_images(const ofdm_settings_t *s, const char **ap, const char **cp) {
    /* by steady, follow_fix, rx_log */
    static const char *const k_ap[8] = { "ap_ofdm4f2.bin", "ap_ofdm4fl2.bin", "ap_ofdm4h2.bin", "ap_ofdm4hl2.bin",
                                         "ap_ofdm4s2.bin", "ap_ofdm4sl2.bin", "ap_ofdm4sh2.bin", "ap_ofdm4shl2.bin" };
    *ap = *cp = 0;
    if (!s->follow && !s->steady) return 0;
    *ap = k_ap[(s->steady ? 4 : 0) | (s->follow_fix ? 2 : 0) | (s->rx_log ? 1 : 0)];
    if (s->radio_part < 32 && !s->steady && !s->follow_fix && !s->rx_log) *ap = "ap_ofdm4p2.bin";
    *cp = s->steady ? "cp_ofdm4s2.bin" : s->follow_fast ? "cp_ofdm4g2.bin" : "cp_ofdm4f2.bin";
    return 1;
}
