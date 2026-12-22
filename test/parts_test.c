/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A chunk of 32 symbols sent in parts (ant4/hook/s2/s2_parts.h, dev.conf radio_part): every bank of 4 symbols goes out once
 * and in order, only when it is sliced and before its buffer comes round again, whatever is late.
 * cc -std=gnu11 -Iant4/hook/s2 -o /tmp/parts_test test/parts_test.c && /tmp/parts_test */
#include <stdio.h>
#include <stdlib.h>
#include "s2_parts.h"

#define BANKS 80000u
static int fails;
#define CHECK(c, ...) do { if (!(c) && fails++ < 20) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* busy_p: how often of 100 the transfer before is still under way; late_p: how often a bank is sliced one later */
static void run(uint32_t part, int busy_p, int late_p) {
    static uint32_t buf[3][8];                      /* which bank's symbols lie there */
    uint32_t out = 0, sliced = 0, most = 0, waits = 0;
    int behind = 0;
    for (uint32_t n = 0; n < BANKS; n++) {          /* the AP has just worked on bank n - 1, as in the loop of ap_ofdm.c */
        uint32_t done = n;
        behind = n > 0u && rand() % 100 < late_p;
        if (behind) done--;
        for (; sliced < done; sliced++) buf[(sliced >> 3) % 3u][sliced & 7u] = sliced;
        const uint32_t k = s2_parts_next(out, done, part);
        if (!k) continue;
        if (rand() % 100 < busy_p && s2_parts_may_wait(out, done)) { waits++; continue; }
        CHECK(k % part == 0u && (out >> 3) == ((out + k - 1u) >> 3), "part %u: %u banks from %u", part, k, out);
        for (uint32_t i = out; i < out + k; i++) CHECK(i < sliced && buf[(i >> 3) % 3u][i & 7u] == i, "bank %u is not there", i);
        /* what goes out now lies in its buffer until the next transfer starts: by then at most 8 banks and a chunk more */
        out += k;
        if (sliced - out > most) most = sliced - out;
    }
    while (out < sliced) { const uint32_t k = s2_parts_next(out, sliced, 1u); CHECK(k, "the rest stays"); if (!k) break; out += k; }
    CHECK(out == sliced, "sent %u of %u", out, sliced);
    CHECK(most < 16u, "%u banks behind", most);     /* 3 buffers are 24 */
    printf("part %u, busy %2d %%, late %2d %%: waited %u times, at most %u banks behind\n", part, busy_p, late_p, waits, most);
}

int main(void) {
    for (uint32_t part = 1; part <= 4u; part *= 2u) for (int busy = 0; busy < 100; busy += 33) for (int late = 0; late < 60; late += 25) run(part, busy, late);
    printf(fails ? "FAIL %d\n" : "ok\n", fails);
    return fails != 0;
}
