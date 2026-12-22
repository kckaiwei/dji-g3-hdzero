/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test for record.c: which recorder a press and the switch start and stop, with each setting of "Recording" (and of
 * "Lossless recording" before it), and "Start recording: Automatic".
 * cc -D_GNU_SOURCE -I../../../device/sdk -o t record_cells_test.c */
#include <stdarg.h>
#include <stdlib.h>
#include "../record.c"

static int fails, g_dji = IDLE, g_refuse;
static char g_set[24] = "Off", g_rec[40] = "", g_start[48] = "", g_run[] = "/tmp/ofdm-record-XXXXXX";
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void *get(void) { return &g_dji; }
static int start(void *m) { (void)m; if (g_refuse) return -1; g_dji = RECORDING; return 0; }
static int stop(void *m) { (void)m; g_dji = IDLE; return 0; }
static int st(void *m) { (void)m; return g_dji; }
int ofdm_stock_ui_active(void) { return 1; }
void ofdm_times_began(int64_t t) { (void)t; }
void ofdm_times_stopped(void) {}
void ofdm_times_dropped(void) {}
void ofdm_times_slot(double s) { (void)s; }
void ofdm_times_step(const tg_host *h, int idle, int rec) { (void)h; (void)idle; (void)rec; }
static void h_log(char level, const char *who, const char *fmt, ...) { (void)level; (void)who; (void)fmt; }
static int h_cfg(const char *m, const char *k, char *o, int n)
{
    (void)m;
    return snprintf(o, (size_t)n, "%s", !strcmp(k, "cells") ? g_set : !strcmp(k, "recording") ? g_rec : !strcmp(k, "rec_start") ? g_start : "");
}
static const tg_host HOST = { .sdk = "1", .mod_id = "open_ofdm", .log = h_log, .cfg_get = h_cfg };
static int wished(void) { return access(g_wish, F_OK) == 0; }
static void press(void) { CHECK(ofdm_record_press(OFDM_RECORD_BY_QUICK_BAR, 0)); }

int main(void)
{
    if (!mkdtemp(g_run)) return 1;
    H = &HOST;
    R.get = get; R.start = start; R.stop = stop; R.state = st;
    snprintf(g_wish, sizeof g_wish, "%s/" CELLS_WISH, g_run);

    press(); CHECK(g_dji == RECORDING && !wished());            /* Off: as it always was */
    press(); CHECK(g_dji == IDLE && !wished());

    strcpy(g_set, "Both");
    press(); CHECK(g_dji == RECORDING && wished());
    ofdm_record_step(1, -1, 0);
    press(); CHECK(g_dji == IDLE && !wished() && !ofdm_record_runs());
    g_refuse = 1; press(); CHECK(!wished()); g_refuse = 0;      /* no card for DJI's: none for ours */
    press(); ofdm_record_step(1, -1, 0);
    unlink(g_wish); CHECK(ofdm_record_runs());                  /* ours failed: DJI's goes on */
    press(); CHECK(g_dji == IDLE && !ofdm_record_runs());
    press(); ofdm_record_step(1, -1, 0);
    g_dji = IDLE; ofdm_record_step(1, -1, 0); CHECK(!wished());    /* DJI's ended by itself: so does ours */

    strcpy(g_set, "Lossless only");
    press(); CHECK(g_dji == IDLE && wished() && ofdm_record_runs());
    strcpy(g_set, "Off");                                       /* changed meanwhile: a press still ends it */
    press(); CHECK(!wished() && !ofdm_record_runs() && g_dji == IDLE);
    strcpy(g_set, "Lossless only");
    press(); unlink(g_wish); CHECK(!ofdm_record_runs());        /* it could not: no sign that it records */
    press(); CHECK(wished());
    ofdm_record_step(0, -1, 0); CHECK(!wished() && !ofdm_record_runs());   /* the viewer ended */

    for (int i = 0; i < SETTLE_ROUNDS; i++) ofdm_record_step(1, 0, 0);
    ofdm_record_step(1, 1, 0); CHECK(wished() && g_dji == IDLE);   /* the pilot's switch */
    ofdm_record_step(1, -1, 0); CHECK(wished());
    ofdm_record_step(1, 0, 0); CHECK(!wished());

    /* the panel is about to be set (view/panel_first.h): DJI's recorder waits for it, the lossless one does not */
    char panel[80];
    ofdm_record_files(g_run);
    snprintf(panel, sizeof panel, "%s/" PANEL_FILE, g_run);
    word_write(panel, PANEL_SOON);
    press(); ofdm_record_step(1, -1, 0); CHECK(wished() && g_dji == IDLE && word_read(g_recorder) == REC_CELLS);
    CHECK(ofdm_record_cells_secs() == 0);                           /* DJI's REC counter gets its time (stock_ui.c) */
    g_cells_t0 -= 65500; ofdm_record_step(1, -1, 0); CHECK(ofdm_record_cells_secs() == 65);
    press(); CHECK(!wished());
    ofdm_record_step(1, -1, 0); CHECK(ofdm_record_cells_secs() == -1 && g_cells_t0 == 0);
    strcpy(g_set, "Both");
    press(); ofdm_record_step(1, -1, 0); CHECK(!wished() && g_dji == IDLE && word_read(g_recorder) == REC_WAITS);
    word_write(panel, PANEL_SLOW); ofdm_record_step(1, -1, 0); CHECK(wished() && g_dji == RECORDING && word_read(g_recorder) == REC_RUNS);
    CHECK(ofdm_record_cells_secs() == -1);                          /* both: DJI's recorder counts */
    word_write(panel, PANEL_PAUSE); ofdm_record_step(1, -1, 0); CHECK(!wished() && g_dji == IDLE && ofdm_record_runs());
    word_write(panel, PANEL_FREE); ofdm_record_step(1, -1, 0); CHECK(wished() && g_dji == RECORDING);
    press(); ofdm_record_step(1, -1, 0); CHECK(!wished() && g_dji == IDLE && word_read(g_recorder) == REC_OFF);
    /* Recording, the setting after Lossless recording: it wins */
    ofdm_record_step(0, -1, 0);
    strcpy(g_set, "Both"); strcpy(g_rec, "DJI (30 fps)");
    press(); CHECK(g_dji == RECORDING && !wished());
    press(); CHECK(g_dji == IDLE && !wished());
    strcpy(g_rec, "Lossless (60 fps)");
    press(); CHECK(g_dji == IDLE && wished());
    press(); CHECK(!wished());
    strcpy(g_rec, "Both");
    press(); CHECK(g_dji == RECORDING && wished());
    press(); CHECK(g_dji == IDLE && !wished());
    strcpy(g_rec, "Off");                                       /* nothing starts, by the button nor the switch */
    press(); ofdm_record_step(1, -1, 0); CHECK(g_dji == IDLE && !wished() && !ofdm_record_runs());
    ofdm_record_step(0, -1, 0);
    for (int i = 0; i < SETTLE_ROUNDS; i++) ofdm_record_step(1, 0, 0);
    ofdm_record_step(1, 1, 0); CHECK(g_dji == IDLE && !wished());
    ofdm_record_step(0, -1, 0);

    /* Start recording: Automatic */
    strcpy(g_rec, "Both"); strcpy(g_start, "Automatic");
    ofdm_record_live(1);
    for (int i = 0; i < SETTLE_ROUNDS; i++) ofdm_record_step(1, -1, 0);
    CHECK(g_dji == IDLE);                                       /* not before the status is this viewer's */
    ofdm_record_step(1, -1, 0); CHECK(g_dji == RECORDING && wished());
    press(); ofdm_record_step(1, -1, 0); CHECK(g_dji == IDLE);  /* stopped by the button: */
    for (int i = 0; i < 20; i++) ofdm_record_step(1, -1, 0);
    CHECK(g_dji == IDLE);                                       /* not again while it stays open */
    ofdm_record_step(0, -1, 0); ofdm_record_live(0);
    for (int i = 0; i < 20; i++) ofdm_record_step(1, -1, 0);
    CHECK(g_dji == IDLE);                                       /* no picture, no start */
    ofdm_record_live(1); ofdm_record_step(1, -1, 0); CHECK(g_dji == RECORDING);   /* the picture of the next opening */
    ofdm_record_step(0, -1, 0); ofdm_record_live(0); CHECK(g_dji == IDLE);       /* the viewer ended: so does it */
    strcpy(g_start, "Switch or button"); ofdm_record_live(1);
    for (int i = 0; i < 20; i++) ofdm_record_step(1, -1, 0);
    CHECK(g_dji == IDLE);
    ofdm_record_step(1, 1, 0); CHECK(g_dji == RECORDING);       /* a switch already on at the opening starts it */
    ofdm_record_step(0, -1, 0); ofdm_record_live(0);
    strcpy(g_start, "Automatic"); strcpy(g_rec, "Off"); ofdm_record_live(1);
    for (int i = 0; i < 20; i++) ofdm_record_step(1, -1, 0);
    CHECK(g_dji == IDLE && !wished());                          /* Recording Off wins */
    ofdm_record_step(0, -1, 0); ofdm_record_live(0);

    unlink(panel); unlink(g_recorder);
    rmdir(g_run);
    printf(fails ? "%d FAILED\n" : "ok\n", fails);
    return fails != 0;
}
