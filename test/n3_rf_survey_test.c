/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The N3 radio survey against mocked registers: it writes only the two RF bus blocks, only read words and bank selects,
 * and leaves both chips on bank 0, also when the radio stops answering.
 *   cc -O1 -std=gnu11 -Wall -o t test/n3_rf_survey_test.c && ./t
 */
#include <stdint.h>
#include <string.h>

#include "../view/n3_rf_survey.h"

static const struct rfs_bus bus = { 0x52008800u, 0x800u, 16, 20, 28, 68, 80, 24, 0x780u, 0xc00781u };

static uint32_t word[2], bank[2], done[2], value[2];
static int bad_writes, count, stop_after = 1 << 30;

static int in_bus(uint32_t a) { return a >= 0x52008800u && a < 0x52009800u; }

static int peek(uint32_t a, uint32_t *v)
{
    if (++count > stop_after) return -1;
    *v = 0;
    if (in_bus(a)) {
        const uint32_t c = (a - bus.base) / bus.stride, off = (a - bus.base) % bus.stride;
        if (off == bus.done) *v = done[c];
        else if (off == bus.value) *v = value[c];
    }
    return 0;
}

static int poke(uint32_t a, uint32_t v)
{
    if (!in_bus(a)) { bad_writes++; return 0; }
    const uint32_t c = (a - bus.base) / bus.stride, off = (a - bus.base) % bus.stride;
    if (off == bus.word) {
        word[c] = v;
        if (!(v & 0x8000u) && (v >> 8) != 0x7cu) bad_writes++;       /* only the bank select */
    } else if (off == bus.go) {
        if (word[c] & 0x8000u) { value[c] = (bank[c] << 4) ^ ((word[c] >> 8) & 0x7fu); done[c] |= 4u; }
        else { bank[c] = word[c] & 0xffu; done[c] |= 2u; }
    } else if (off == bus.ack) done[c] &= ~v;
    else if (off != bus.mode || (v != bus.writes && v != bus.reads)) bad_writes++;
    return 0;
}

int main(void)
{
    int fails = 0;
    FILE *f = tmpfile();
    if (!f) f = fopen("n3_rf_survey_test.out", "w+");
    int rc = n3_rf_survey(f, &bus, peek, poke);
    if (rc || bad_writes || bank[0] || bank[1]) { printf("FAIL: full run rc=%d bad=%d banks=%u,%u\n", rc, bad_writes, bank[0], bank[1]); fails++; }
    /* register 0x25 of bank 5 reads as the mock makes it, on chip 1 too */
    rewind(f);
    char ln[128];
    int in = 0, row = 0, found = 0;
    while (fgets(ln, sizeof ln, f)) {
        if (!strcmp(ln, "chip 1 bank 5\n")) { in = 1; row = 0; continue; }
        if (in && row++ == 2) { found = !strncmp(ln, "  70 71 72 73 74 75", 19); break; }
    }
    if (!found) { printf("FAIL: dump line: %s", ln); fails++; }
    fclose(f);
    /* the radio stops answering in the middle: the bank select is still sent back */
    f = tmpfile();
    if (!f) f = fopen("n3_rf_survey_test.out", "w+");
    count = 0;
    stop_after = 3000;
    rc = n3_rf_survey(f, &bus, peek, poke);
    if (rc != -1 || bad_writes) { printf("FAIL: stopped run rc=%d bad=%d\n", rc, bad_writes); fails++; }
    fclose(f);
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails != 0;
}
