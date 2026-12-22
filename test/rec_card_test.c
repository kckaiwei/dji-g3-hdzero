/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test for the lossless recorder's wait for the SD card (view/cells_rec.c): a card mounted a moment late is waited
 * for, one that never comes ends the recording with "no SD card" and the HUD's NO SD CARD (cells_rec_no_card) for a while,
 * and a recording given up while it waits ends quietly.
 *   cc -O1 -Wall -Wextra -D_GNU_SOURCE -Iview test/rec_card_test.c -lpthread -o t && ./t */
#define CARD_WAIT_MS 1000u
#include "../view/cells_rec.c"
#include <stdlib.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static uint64_t g_card_at;              /* monotonic us when the card is "mounted", 0: never */
static int fake_card(const char *card) { (void)card; return g_card_at && clock_us(CLOCK_MONOTONIC) >= g_card_at; }
static uint64_t now(void) { return clock_us(CLOCK_MONOTONIC); }

/* until the writer is on or done; ms it took */
static unsigned settle(int *on) {
    const uint64_t t0 = now();
    cells_rec_stats_t s = { 0 };
    for (int i = 0; i < 4000; i++) {
        cells_rec_stats(&s);
        if (s.on || !__atomic_load_n(&C.busy, __ATOMIC_ACQUIRE)) break;
        usleep(1000);
    }
    *on = s.on;
    return (unsigned)((now() - t0) / 1000u);
}
static int files(const char *dir) {
    int n = 0;
    DIR *d = opendir(dir);
    struct dirent *e;
    while (d && (e = readdir(d))) n += !strncmp(e->d_name, "OFDM_", 5);
    if (d) closedir(d);
    return n;
}

int main(void) {
    char dir[256], wish[300];
    const char *tmp = getenv("TMPDIR");
    snprintf(dir, sizeof dir, "%s/rec_card_XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (!mkdtemp(dir)) { perror("mkdtemp"); return 1; }
    snprintf(wish, sizeof wish, "%s/" CELLS_WISH, dir);
    g_card_there = fake_card;
    g_usb_lun = "/nonexistent/lun";
    int on;

    /* the card is there: at once */
    g_card_at = 1;
    CHECK(cells_rec_begin(dir, 0) == 0);
    CHECK(settle(&on) < 200 && on);
    cells_rec_stop();
    CHECK(files(dir) == 1 && !cells_rec_no_card(now()));

    /* mounted 400 ms late: waited for, and it records */
    g_card_at = now() + 400000u;
    CHECK(cells_rec_begin(dir, 0) == 0);
    unsigned ms = settle(&on);
    CHECK(on && ms >= 380 && ms < CARD_WAIT_MS);
    cells_rec_stop();
    CHECK(files(dir) == 2 && !cells_rec_no_card(now()));

    /* never: ends after CARD_WAIT_MS, the wish taken away, NO SD CARD for CELLS_NO_CARD_US */
    g_card_at = 0;
    FILE *f = fopen(wish, "w"); if (f) fclose(f);
    snprintf(C.wish, sizeof C.wish, "%s", wish);
    CHECK(cells_rec_begin(dir, 0) == 0);
    ms = settle(&on);
    CHECK(!on && ms >= CARD_WAIT_MS - 50 && ms < CARD_WAIT_MS + 500);
    CHECK(access(wish, F_OK) != 0);
    const uint64_t t = now();
    CHECK(cells_rec_no_card(t) && cells_rec_no_card(t + CELLS_NO_CARD_US - 2000000u) && !cells_rec_no_card(t + CELLS_NO_CARD_US));
    CHECK(files(dir) == 2);

    /* the next start clears it; given up while it waits: quiet, no NO SD CARD, ended within a look */
    CHECK(cells_rec_begin(dir, 0) == 0);
    CHECK(!cells_rec_no_card(now()));
    usleep(300000);
    const uint64_t t1 = now();
    cells_rec_stop();
    CHECK(!__atomic_load_n(&C.busy, __ATOMIC_ACQUIRE) && now() - t1 < (CARD_LOOK_MS + 100u) * 1000u);
    CHECK(!cells_rec_no_card(now()) && files(dir) == 2);

    /* the card lent to a computer: said so in the reason */
    snprintf(wish, sizeof wish, "%s/lun", dir);
    f = fopen(wish, "w"); if (f) { fputs("/dev/block/mmcblk1\n", f); fclose(f); }
    g_usb_lun = wish;
    CHECK(card_on_usb());
    f = fopen(wish, "w"); if (f) { fputs("\n", f); fclose(f); }
    CHECK(!card_on_usb());

    printf(fails ? "rec_card: %d FAILED\n" : "rec_card: ok\n", fails);
    return fails != 0;
}
