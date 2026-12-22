/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* When the last picture is held on a lost signal and when the status page may come (view/hold.h), second by second.
 * cc -O1 -Wall -Wextra -Iview -o t test/hold_test.c && ./t */
#include <stdio.h>
#include "../view/hold.h"
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

#define S 1000000ull
#define LOST 300000ull          /* WARN_LOST_US */

int main(void) {
    const uint64_t pic = 100 * S;                       /* the last picture */
    const uint64_t ten = hold_us_of(10), never = hold_us_of(-1), off = hold_us_of(0);
    CHECK(ten == 10 * S && never == HOLD_NEVER && off == 0 && hold_us_of(HOLD_DEFAULT_S) == 8 * S);

    /* nothing shown yet on this channel: nothing to hold, the status page as before */
    CHECK(!hold_keeps(0, 5 * S, ten, 1) && hold_seconds(0, 5 * S, ten, 1, LOST) == -1);
    /* "Search page at once": never held */
    CHECK(!hold_keeps(pic, pic + 1, off, 1) && hold_seconds(pic, pic + 2 * S, off, 1, LOST) == -1);
    /* a picture that is not on the panel any more (DJI's camera view, a status page) is not held */
    CHECK(!hold_keeps(pic, pic + S, ten, 0) && hold_seconds(pic, pic + S, ten, 0, LOST) == -1);

    /* 10 s: held from the first moment; the HUD says nothing for 0.3 s, then SIGNAL LOST with the whole seconds */
    CHECK(hold_keeps(pic, pic, ten, 1) && hold_keeps(pic, pic - 5, ten, 1));    /* (a clock read before the picture) */
    CHECK(hold_seconds(pic, pic + 200000, ten, 1, LOST) == -1);
    CHECK(hold_seconds(pic, pic + LOST, ten, 1, LOST) == 0);
    CHECK(hold_seconds(pic, pic + 1500000, ten, 1, LOST) == 1);                 /* where the status page came before */
    for (int s = 1; s < 10; s++) {
        CHECK(hold_keeps(pic, pic + s * S, ten, 1));
        CHECK(hold_seconds(pic, pic + s * S + 500000, ten, 1, LOST) == s);
    }
    CHECK(hold_keeps(pic, pic + 10 * S - 1, ten, 1));
    /* at 10 s the status page: not held, the HUD's seconds end with it */
    CHECK(!hold_keeps(pic, pic + 10 * S, ten, 1) && hold_seconds(pic, pic + 10 * S, ten, 1, LOST) == -1);
    CHECK(!hold_keeps(pic, pic + 60 * S, ten, 1));
    /* a new picture: counted from it again */
    CHECK(hold_keeps(pic + 11 * S, pic + 12 * S, ten, 1) && hold_seconds(pic + 11 * S, pic + 11 * S + 100000, ten, 1, LOST) == -1);

    /* always: held for as long as it takes; the seconds stop at 999 */
    CHECK(hold_keeps(pic, pic + 3600 * S, never, 1) && hold_seconds(pic, pic + 42 * S, never, 1, LOST) == 42);
    CHECK(hold_seconds(pic, pic + 3600 * S, never, 1, LOST) == 999);
    CHECK(!hold_keeps(pic, pic + 3600 * S, never, 0));

    /* the default 8 s: held over the outages of 3.1 to 5.1 s of the flights; 5, 15 and 30 s */
    CHECK(hold_keeps(pic, pic + 5100000, hold_us_of(HOLD_DEFAULT_S), 1) && !hold_keeps(pic, pic + 8 * S, hold_us_of(HOLD_DEFAULT_S), 1));
    CHECK(hold_keeps(pic, pic + 14 * S, hold_us_of(15), 1) && !hold_keeps(pic, pic + 15 * S, hold_us_of(15), 1));
    CHECK(hold_keeps(pic, pic + 4 * S, hold_us_of(5), 1) && !hold_keeps(pic, pic + 5 * S, hold_us_of(5), 1));
    CHECK(hold_keeps(pic, pic + 29 * S, hold_us_of(30), 1) && !hold_keeps(pic, pic + 30 * S, hold_us_of(30), 1));

    printf(fails ? "hold: %d failed\n" : "hold: ok\n", fails);
    return fails != 0;
}
