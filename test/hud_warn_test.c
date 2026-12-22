/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cc -O1 -Wall -Wextra -Iview -o t test/hud_warn_test.c -lm && ./t : when the pilot is warned of what */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "../view/hud_warn.h"
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static const warn_in_t FINE = { .level = WARNINGS_ALL, .locked = 1, .evm10 = -205, .armed = -1, .rec_switch = -1, .rec = -1, .card_mb = -2, .batt_pct = 80 };
static unsigned run(warn_t *s, const warn_in_t *in, int rounds) { unsigned w = 0; while (rounds-- > 0) w = warn_step(s, in); return w; }
static void put(ofdm_osd_t *o, int r, int c, const char *s) { for (; *s; s++) o->cell[r][c++] = (uint16_t)*s; o->packets++; }

int main(void) {
    warn_t s = { 0 };
    warn_in_t in = FINE;
    CHECK(run(&s, &in, 100) == 0);
    /* weak: after 0.6 s, not for a short dip; gone 1 s after it is good again, not in between; a lost signal is not weak */
    in.evm10 = -140;
    CHECK(run(&s, &in, 2) == 0);
    in.evm10 = -205; CHECK(run(&s, &in, 1) == 0);
    in.evm10 = -140; CHECK(run(&s, &in, 2) == 0 && run(&s, &in, 1) == WARN_SIGNAL);
    in.evm10 = -155; CHECK(run(&s, &in, 50) == WARN_SIGNAL);
    in.evm10 = -165; CHECK(run(&s, &in, 4) == WARN_SIGNAL && run(&s, &in, 1) == 0);
    in.evm10 = -140; CHECK(run(&s, &in, 3) == WARN_SIGNAL);
    in.locked = 0; CHECK(run(&s, &in, 1) == 0);
    in.locked = 1; in.evm10 = 0; CHECK(run(&s, &in, 100) == 0);         /* locked, no picture yet */
    /* off is off */
    in = FINE; in.level = WARNINGS_OFF; in.evm10 = -100; in.batt_pct = 3; in.rec = 0; in.armed = 1; in.card_mb = -1;
    CHECK(run(&s, &in, 100) == 0);
    in.level = WARNINGS_SIGNAL; CHECK(run(&s, &in, 100) == (WARN_SIGNAL | WARN_BATTERY));
    in.batt_charging = 1; CHECK(run(&s, &in, 1) == WARN_SIGNAL);

    /* NO REC: armed without a recording; 4 s of it; a switch that is off is meant; nothing known, nothing said */
    in = FINE; in.rec = 0; in.card_mb = 60000;
    CHECK(run(&s, &in, 100) == 0);
    in.armed = 0; CHECK(run(&s, &in, 100) == 0);
    in.armed = 1; CHECK(run(&s, &in, WARN_ROUNDS_REC - 1) == 0 && run(&s, &in, 1) == WARN_NO_REC);
    in.rec = 1; CHECK(run(&s, &in, 1) == 0);
    in.rec = 0; in.rec_switch = 0; CHECK(run(&s, &in, 100) == 0);
    in.rec_switch = 1; in.armed = 0; CHECK(run(&s, &in, 100) == WARN_NO_REC);
    in.rec = -1; CHECK(run(&s, &in, 100) == 0);
    /* the card: why nothing is recorded, or before take-off; not in somebody else's picture (armed not known) */
    in.rec = 0; in.card_mb = -1; CHECK(run(&s, &in, 100) == WARN_NO_CARD);
    in.card_mb = 50; CHECK(run(&s, &in, 100) == WARN_FULL);
    in.rec_switch = -1; CHECK(run(&s, &in, 1) == WARN_FULL);
    in.card_mb = 1500; CHECK(run(&s, &in, 1) == WARN_NEARLY_FULL);
    in.rec = 1; CHECK(run(&s, &in, 1) == WARN_NEARLY_FULL);
    in.card_mb = -2; CHECK(run(&s, &in, 1) == 0);
    in.rec = 0; in.armed = -1; in.card_mb = -1; CHECK(run(&s, &in, 100) == 0);
    /* a lossless recording asked for that found no card: NO SD CARD at once, with every setting, beside the others */
    in = FINE; in.ll_no_card = 1; CHECK(run(&s, &in, 1) == WARN_NO_CARD);
    in.level = WARNINGS_SIGNAL; CHECK(run(&s, &in, 1) == WARN_NO_CARD);
    in.level = WARNINGS_OFF; CHECK(run(&s, &in, 1) == WARN_NO_CARD);
    in.held = 1; CHECK(run(&s, &in, 1) == (WARN_NO_CARD | WARN_HELD));
    in = FINE; in.ll_no_card = 1; in.rec = 0; in.card_mb = -1; in.armed = 1; in.rec_switch = 1;
    CHECK(run(&s, &in, 100) == WARN_NO_CARD);                         /* once, not twice */
    in.ll_no_card = 0; in.card_mb = 60000; in.rec = -1; CHECK(run(&s, &in, 1) == 0);

    /* armed, out of the OSD */
    static ofdm_osd_t o;
    armed_t a = { 0 };
    o.cols = 50; o.rows = 18;
    uint64_t t = 1000000;
    put(&o, 16, 2, "25MW");
    for (int i = 0; i < 100; i++, o.packets++) CHECK(armed_step(&a, &o, 5658, t += 150000) == -1);
    put(&o, 1, 14, "DISARMED"); CHECK(armed_step(&a, &o, 5658, t += 150000) == 0);
    for (int i = 0; i < 100; i++) CHECK(armed_step(&a, &o, 5658, t += 150000) == 0);
    memset(o.cell[1], 0, sizeof o.cell[1]);
    for (int i = 0; i < 100; i++) CHECK(armed_step(&a, &o, 5658, t += 150000) == 0);            /* no packets: nothing known */
    int n = 0;
    do { o.packets++; n++; } while (armed_step(&a, &o, 5658, t += 150000) != 1 && n < 100);
    CHECK(n == 14);
    put(&o, 5, 18, "--- STATS ---"); CHECK(armed_step(&a, &o, 5658, t += 150000) == 0);
    memset(o.cell, 0, sizeof o.cell); o.packets = 0;                                            /* another channel: a new receiver, another quad */
    CHECK(armed_step(&a, &o, 5806, t) == -1); o.packets++; CHECK(armed_step(&a, &o, 5806, t += 9000000) == -1);
    put(&o, 17, 42, "DISARMED"); CHECK(osd_has(&o, "DISARMED"));
    memset(o.cell, 0, sizeof o.cell); put(&o, 17, 43, "DISARME"); CHECK(!osd_has(&o, "DISARMED"));

    /* the mounts as the goggles have them without a card */
    char path[] = "/tmp/hud_warn_XXXXXX";
    const int fd = mkstemp(path);
    FILE *f = fdopen(fd, "w");
    fprintf(f, "/dev/block/mmcblk0p22 /data ext4 rw 0 0\n/dev/block/mmcblk0p24 /mnt/media_rw/emulated exfat rw 0 0\n");
    fflush(f);
    CHECK(warn_card(path) == -1);
    fprintf(f, "/dev/block/mmcblk1p1 /mnt/media_rw/sdcard0 exfat rw 0 0\n");
    fclose(f);
    CHECK(warn_card(path) == -2);               /* it is named, but not here */
    remove(path);
    CHECK(warn_card(path) == -2);

    /* the card on the screen: the strip as it was without a warning; with all of them, at every place, inside it */
    static g3h_cache_t c;
    g3h_params_t p = { .shown = 15, .used = 1, .quality = 3, .cvbs_ok = 1, .channel = "R1", .tag = "720P", .sig_db = -60, .batt_pct = 80 };
    for (p.side = 0; p.side < 4; p.side++) for (p.vpos = 0; p.vpos < 3; p.vpos++) for (p.size = 0; p.size < 4; p.size++) {
        g3h_update_cache(&c, &p);
        hud_card_t k = warn_card_draw(&c, 0);
        CHECK(k.valid == (p.side != 0) && (!k.valid || (k.px == c.main_px && k.w == c.main_w && k.h == c.main_h && k.x == c.main_x && k.y == c.main_y)));
        for (unsigned w = 1; w < 64; w++) {
            const unsigned rec = w & (WARN_NO_REC | WARN_NO_CARD | WARN_FULL | WARN_NEARLY_FULL);
            if (rec & (rec - 1)) continue;      /* one of these at a time */
            k = warn_card_draw(&c, w);
            CHECK(k.valid && k.px != c.main_px && k.x >= 0 && k.y >= 0 && k.x + k.w <= 1920 && k.y + k.h <= 1080);
        }
        k = warn_card_draw(&c, WARN_SIGNAL);
        int same = 1;
        for (int y = 0; p.side && y < c.main_h; y++)
            same &= !memcmp(k.px + (c.main_y - k.y + y) * k.w + c.main_x - k.x, c.main_px + y * c.main_w, (size_t)c.main_w * 4);
        CHECK(same);
    }
    /* the toast and the REC pill: in front, the strip stays as it was; the same twice is the same card, not drawn again */
    p.side = 3; p.vpos = 2; p.size = 1;
    g3h_update_cache(&c, &p);
    hud_card_t k1 = warn_card_draw_all(&c, 0, "R5 \xc2\xb7 5806 MHz", NULL);
    CHECK(k1.valid && k1.px != c.main_px && k1.h > c.main_h);
    hud_card_t k2 = warn_card_draw_all(&c, 0, "R5 \xc2\xb7 5806 MHz", NULL);
    CHECK(k2.px == k1.px && k2.w == k1.w && k2.x == k1.x);
    k1 = warn_card_draw_all(&c, WARN_NO_REC | WARN_DJI_STOPPED | WARN_BATTERY, "R5 \xc2\xb7 5806 MHz", "REC DJI+LL 1H 52M LEFT");
    CHECK(k1.valid && k1.px != c.main_px && k1.x >= 0 && k1.x + k1.w <= 1920);
    k1 = warn_card_draw_all(&c, WARN_LOST, NULL, "REC LL 9M LEFT");
    CHECK(k1.valid && k1.px != c.main_px);
    CHECK(warn_card_draw_all(&c, 0, "", "").px == c.main_px);
    p.side = 0; g3h_update_cache(&c, &p);
    k1 = warn_card_draw_all(&c, 0, NULL, "REC DJI");
    CHECK(k1.valid && k1.y == WARN_TOP);

    /* SIGNAL LOST: at once, in place of WEAK SIGNAL, with the signal warnings; not with them off */
    memset(&s, 0, sizeof s);
    in = FINE; in.level = WARNINGS_SIGNAL; in.lost = 1;
    CHECK(run(&s, &in, 1) == WARN_LOST);
    in.evm10 = -140; CHECK(run(&s, &in, 10) == WARN_LOST);
    in.lost = 0; CHECK(run(&s, &in, 1) == WARN_SIGNAL);
    in.level = WARNINGS_OFF; in.lost = 1; CHECK(run(&s, &in, 1) == 0);
    /* the last picture held (hold.h): SIGNAL LOST with its seconds, also with the warnings off; the rest as before */
    in.held = 1; CHECK(run(&s, &in, 1) == WARN_HELD);
    in.level = WARNINGS_SIGNAL; in.batt_pct = 5; CHECK(run(&s, &in, 1) == (WARN_HELD | WARN_BATTERY));
    in.held = 0; CHECK(run(&s, &in, 1) == (WARN_LOST | WARN_BATTERY));
    in.lost = 0; in.batt_pct = 80; in.evm10 = -205; CHECK(run(&s, &in, 10) == 0);
    {
        char t[32];
        warn_held_text(t, sizeof t, 4); CHECK(!strcmp(t, "SIGNAL LOST \xc2\xb7 4 S"));
        warn_held_text(t, sizeof t, 12345); CHECK(!strcmp(t, "SIGNAL LOST \xc2\xb7 999 S"));
        /* its pill, a new card when the seconds change, the same while they do not */
        p.side = 3; g3h_update_cache(&c, &p);
        k1 = warn_card_draw_held(&c, WARN_HELD, NULL, "REC LL 9M LEFT", 3);
        const int w3 = k1.w;
        CHECK(k1.valid && k1.px != c.main_px && k1.x >= 0 && k1.x + k1.w <= 1920);
        k2 = warn_card_draw_held(&c, WARN_HELD, NULL, "REC LL 9M LEFT", 3);
        CHECK(k2.px == k1.px && k2.w == w3);
        k2 = warn_card_draw_held(&c, WARN_HELD, NULL, "REC LL 9M LEFT", 12);
        CHECK(k2.valid && k2.w >= w3);
        k2 = warn_card_draw_held(&c, WARN_LOST, NULL, "REC LL 9M LEFT", 12);       /* not held: the seconds say nothing */
        k1 = warn_card_draw_held(&c, WARN_LOST, NULL, "REC LL 9M LEFT", 13);
        CHECK(k1.px == k2.px && k1.w == k2.w);
    }

    /* DJI REC STOPPED: DJI's ran for this recording and went idle by itself; not before it ran, not once it is not wanted */
    memset(&s, 0, sizeof s);
    in = FINE; in.rec_switch = 1; in.dji_wanted = 1; in.card_mb = 60000;
    in.dji = 0; in.rec = 0; CHECK(!(run(&s, &in, 3) & WARN_DJI_STOPPED));
    in.dji = 1; in.rec = 1; CHECK(run(&s, &in, 10) == 0);
    in.dji = 0; in.rec = 0; CHECK(run(&s, &in, 1) == WARN_DJI_STOPPED);
    CHECK(run(&s, &in, WARN_ROUNDS_REC) == (WARN_DJI_STOPPED | WARN_NO_REC));      /* Both: lossless goes on, still NO REC */
    in.dji = -1; CHECK(!(run(&s, &in, 1) & WARN_DJI_STOPPED));                      /* waits for the panel: not known */
    in.dji = 0; CHECK(run(&s, &in, 1) & WARN_DJI_STOPPED);
    in.rec_switch = 0; CHECK(run(&s, &in, 1) == 0);
    in.rec_switch = 1; CHECK(!(run(&s, &in, 1) & WARN_DJI_STOPPED));                 /* a new recording, it never ran */
    in.dji_wanted = 0; in.dji = 1; run(&s, &in, 2); in.dji = 0; CHECK(!(run(&s, &in, 1) & WARN_DJI_STOPPED));     /* lossless only */
    in.level = WARNINGS_SIGNAL; in.dji_wanted = 1; in.dji = 1; run(&s, &in, 2); in.dji = 0; CHECK(run(&s, &in, 1) == 0);

    /* what is recorded and for how long the card lasts */
    CHECK(rec_kind(REC_RUNS, 0) == REC_KIND_DJI && rec_kind(REC_RUNS, 1) == (REC_KIND_DJI | REC_KIND_LL));
    CHECK(rec_kind(REC_CELLS, 1) == REC_KIND_LL && rec_kind(REC_OFF, 1) == 0 && rec_kind(REC_WAITS, 1) == 0 && rec_kind(REC_CELLS, 0) == 0);
    CHECK(rec_mode_dji(0) && rec_mode_dji(1) && !rec_mode_dji(2));

    /* the signal in a word, as the status page's bars */
    CHECK(!strcmp(hud_signal_word(-40), "strong") && !strcmp(hud_signal_word(-50), "strong") && !strcmp(hud_signal_word(-60), "ok"));
    CHECK(!strcmp(hud_signal_word(-70), "weak") && !strcmp(hud_signal_word(-84), "weak") && !strcmp(hud_signal_word(-85), "none"));
    CHECK(!strcmp(hud_signal_word(-200), "none") && hud_signal_bars(-46) == 4 && hud_signal_bars(-90) == 0);

    /* the toast: 2 s from when it was given */
    CHECK(!hud_toast_on(0, 5000000) && hud_toast_on(1000000, 1000000) && hud_toast_on(1000000, 2999999));
    CHECK(!hud_toast_on(1000000, 3000000) && !hud_toast_on(1000000, 999999));

    /* ui_mode out of the config: Advanced only when it says so */
    char cp[] = "/tmp/hud_conf_XXXXXX";
    const int cfd = mkstemp(cp);
    FILE *cf = fdopen(cfd, "w");
    fprintf(cf, "osd=1\nui_mode_x=Advanced\nui_mode=Advanced\r\nwarnings=Signal and battery\n");
    fclose(cf);
    CHECK(conf_is(cp, "ui_mode", "Advanced") && !conf_is(cp, "ui_mode", "Simple") && conf_is(cp, "warnings", "Signal and battery"));
    cf = fopen(cp, "w"); fprintf(cf, "ui_mode=Simple\n"); fclose(cf);
    CHECK(!conf_is(cp, "ui_mode", "Advanced"));
    remove(cp);
    CHECK(!conf_is(cp, "ui_mode", "Advanced") && !conf_is(NULL, "ui_mode", "Advanced"));

    printf("hud_warn: %s\n", fails ? "FAIL" : "ok");
    return fails != 0;
}
