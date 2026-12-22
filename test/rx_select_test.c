/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The receiver chosen in the settings, and the gain control as flown against the lines it was taken from.
 * cc -Wall -Wextra -Iview -o t test/rx_select_test.c view/settings.c && ./t */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../view/agc_flown.h"
#include "../view/agc.h"
#include "../view/settings.h"
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define RADIO_GAIN_MIN -18

static ofdm_settings_t with(const char *text) {
    const char *p = "rx_select_test.conf";
    ofdm_settings_t s;
    FILE *f = fopen(p, "w");
    fputs(text, f); fclose(f);
    ofdm_settings_dev_path = p;         /* the development switches are dev.conf's: the same text for both here */
    ofdm_settings_read(p, &s);
    ofdm_settings_dev_path = NULL;
    remove(p);
    return s;
}

/* the loop of view.c as flown; 1: the gain was judged */
static int flown(uint32_t last_peak, uint64_t now, uint64_t *last_agc, int locked, int *gain) {
    int cur_gain = *gain;
    const uint64_t agc_period = locked ? 1500000u : 150000u;
    if ((last_peak >= 1850u && now - *last_agc >= 100000u) || now - *last_agc >= agc_period) {
        *last_agc = now;
        int ng = cur_gain;
        if (last_peak >= 1850u && cur_gain > RADIO_GAIN_MIN)
            ng = cur_gain - 9;
        else if (last_peak > (locked ? 1550u : 1200u) && cur_gain > RADIO_GAIN_MIN)
            ng = cur_gain - 6;
        else if (last_peak < (locked ? 250u : 200u) && cur_gain < 35)
            ng = cur_gain + 6;
        if (ng < RADIO_GAIN_MIN) ng = RADIO_GAIN_MIN;
        if (ng > 35) ng = 35;
        *gain = ng;
        return 1;
    }
    return 0;
}

int main(void) {
    ofdm_settings_t s;
    ofdm_settings_dev_path = NULL;
    ofdm_settings_read("there/is/no/such.conf", &s);
    CHECK(s.rx == 0 && s.dc_frame == 1 && !s.read);
    s = with("osd=1\n");                        CHECK(s.rx == 0 && s.dc_frame == 1 && s.read);
    s = with("rx=Flown\ndc_frame=0\n");         CHECK(s.rx == 0 && s.dc_frame == 0);
    s = with("osd=0\nrx=v3\n");                 CHECK(s.rx == 1 && s.dc_frame == 1 && s.osd == 0);
    s = with("rx=v4\r\ndc_frame=0\r\nhide=1\nconceal=0\n"); CHECK(s.rx == 2 && s.dc_frame == 0 && s.hide == 1 && s.conceal == 0);
    s = with("conceal=1\n");                    CHECK(s.conceal == 1 && s.hide == 0);
    CHECK(s.ant_fast == 0);
    s = with("rx=v4\nant_fast=1\n");             CHECK(s.rx == 2 && s.ant_fast == 1);
    CHECK(s.look_short == 0);
    s = with("rx=v4\nlook_short=1\n");           CHECK(s.rx == 2 && s.look_short == 1);

    s = with("rx=something\n");                 CHECK(s.rx == 0);

    /* as flown on the Goggles 3 (the N3 does not take this path) */
    CHECK(!agc_flown_asks(0u, 149999u));
    CHECK(agc_flown_asks(0u, 150000u));
    CHECK(!agc_flown_due(0u, 149999u, 0));
    CHECK(agc_flown_due(0u, 150000u, 0));
    CHECK(agc_flown_gain(0u, 0, 0, RADIO_GAIN_MIN, 35) == 6);
    CHECK(agc_flown_gain(0u, 1, 0, RADIO_GAIN_MIN, 35) == 6);
    CHECK(agc_flown_due(1850u, 100000u, 0));
    CHECK(agc_flown_gain(1850u, 0, 0, RADIO_GAIN_MIN, 35) == -9);
    CHECK(!agc_flown_path(1, 0));  /* N3 Flown selection uses shared AGC */
    CHECK(agc_flown_path(1, 1));
    CHECK(!agc_flown_path(0, 1));
    CHECK(agc_limit_gain_step(12, 30) == 15);
    CHECK(agc_limit_gain_step(12, 6) == 6);

    uint64_t now = 0, la = 0, lb = 0;
    int ga = 12, gb = 12, judged = 0;
    for (int i = 0; i < 5000000; i++) {
        now += 780;
        const uint32_t pk = (uint32_t)(rand() % 2200);
        const int locked = (i >> 14) & 1, a = flown(pk, now, &la, locked, &ga);
        int b = 0;
        if (agc_flown_due(pk, now - lb, locked)) { CHECK(agc_flown_asks(pk, now - lb)); lb = now; gb = agc_flown_gain(pk, locked, gb, RADIO_GAIN_MIN, 35); b = 1; }
        judged += a;
        if (a != b || ga != gb || la != lb) { CHECK(!"as flown"); break; }
    }
    CHECK(judged > 1000);
    printf("rx_select: %s (%d judged)\n", fails ? "FAIL" : "ok", judged);
    return fails != 0;
}
