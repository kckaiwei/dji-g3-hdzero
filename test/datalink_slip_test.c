/* SPDX-License-Identifier: GPL-2.0-or-later */
/* The OSD's data link keeps its place in the eight blocks after a block went missing (dl_block): without that the
 * receiver stayed in step by its marks but read every block with the wrong idle pattern, and the OSD stood still.
 * cc -Wall -Wextra -Iview -o /tmp/datalink_slip_test test/datalink_slip_test.c view/ofdm_tables.c -lm && /tmp/datalink_slip_test */
#include "../view/ofdm_datalink.c"
#include <stdio.h>

static int fails;
#define CHECK(x) do { if (!(x)) { printf("%d: %s\n", __LINE__, #x); fails++; } } while (0)

static uint8_t bytes[1 << 16];
static int nbytes;

static void packet(uint8_t type, const uint8_t *d, int n) {
    uint8_t *p = bytes + nbytes, c0 = 0, c1 = 0;
    p[0] = 0x56; p[1] = 0x80; p[2] = type; p[3] = (uint8_t)n;
    memcpy(p + 4, d, (size_t)n);
    for (int i = 0; i < n + 4; i++) { c0 ^= p[i]; c1 = g_crc8[c1 ^ p[i]]; }
    p[n + 4] = c0; p[n + 5] = c1;
    nbytes += n + 6;
}

/* block b (place b % 8) of the byte stream, 15 bytes a block */
static void block(int b, uint8_t blk[128]) {
    const int place = b % 8;
    uint8_t pay[120];
    for (int d = 0; d < 15; d++) {
        const uint8_t v = bytes[(15 * b + d) % nbytes];
        for (int i = 0; i < 8; i++) pay[OFDM_DL_PERM[8 * d + i]] = (v >> (7 - i)) & 1;
    }
    blk[0] = blk[1] = 1;
    for (int i = 0; i < 6; i++) blk[2 + i] = DL_SYNC[i] ^ (uint8_t)(place == 0);
    for (int i = 0; i < 120; i++) blk[8 + i] = pay[i] ^ ((OFDM_DL_IDLE[place][1 + i / 8] >> (7 - i % 8)) & 1);
}

static uint64_t run(int drop_at, int blocks) {
    static ofdm_datalink_t dl;
    ofdm_datalink_init(&dl);
    uint8_t blk[128];
    for (int b = 0; b < blocks; b++) {
        if (b == drop_at) continue;               /* one block never came */
        block(b, blk);
        for (int i = 0; i < 128; i++) dl_bit(&dl, blk[i]);
        if (b == drop_at + 200) dl.osd.packets = dl.osd.packets | (1ull << 40);   /* mark: from here on count */
    }
    return dl.osd.packets & ((1ull << 40) - 1);
}

static uint64_t after(int drop_at, int blocks) {
    static ofdm_datalink_t dl;
    ofdm_datalink_init(&dl);
    uint8_t blk[128];
    uint64_t at = 0;
    for (int b = 0; b < blocks; b++) {
        if (b == drop_at) continue;
        block(b, blk);
        for (int i = 0; i < 128; i++) dl_bit(&dl, blk[i]);
        if (b == drop_at + 100) at = dl.osd.packets;
    }
    return dl.osd.packets - at;               /* good packets in the last blocks */
}

int main(void) {
    code_init();
    uint8_t d[60];
    for (int k = 0; k < 40; k++) {            /* OSD writes of several lengths */
        for (int i = 0; i < 60; i++) d[i] = (uint8_t)(k * 7 + i);
        packet((uint8_t)(k % 3 == 0 ? 3 : 4), d, 10 + k % 40);
    }
    const uint64_t whole = after(-1, 1000);
    CHECK(whole > 50);                        /* in step: packets all the way */
    for (int drop = 300; drop < 308; drop++) {     /* a block lost at each of the eight places */
        const uint64_t got = after(drop, 1000);
        printf("block %d lost: %llu good packets after it (whole stream %llu)\n", drop, (unsigned long long)got, (unsigned long long)whole);
        CHECK(got > whole / 2);
    }
    (void)run;
    printf(fails ? "%d FAILED\n" : "datalink_slip: ok\n", fails);
    return fails != 0;
}
