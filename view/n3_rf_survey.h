/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Goggles N3: a reading of the tuned radio while DJI's radio firmware runs (test.txt: rf_survey = 1), to compare with
 * what our own L1C would write (docs/N3-L1C-MAP.md). Reads pins, clock and receive registers and every bank of both RF
 * chips. The only writes are on the two RF serial buses: the bank select (register 0x7c, left at 0 at the end) and the
 * words that ask for a register. No stream may run. Each part is named in the file before it is read, so a radio that
 * stops answering shows where. */
#ifndef N3_RF_SURVEY_H
#define N3_RF_SURVEY_H

#include <stdint.h>
#include <stdio.h>

typedef int (*rfs_peek_t)(uint32_t addr, uint32_t *v);
typedef int (*rfs_poke_t)(uint32_t addr, uint32_t v);

struct rfs_bus {
    uint32_t base, stride;                        /* bus of chip n: base + n * stride */
    uint32_t mode, word, go, done, ack, value;    /* register offsets */
    uint32_t writes, reads;                       /* the mode words */
};

#define RFS_BANKS 16u
#define RFS_REGS  128u

static uint32_t rfs_go(uint32_t chip)
{
    return (((0x52100000u + 0x1000u * chip) >> 8) << 1) | 1u;
}

/* One transfer on a chip's bus: the word out, then the done bit (2 write, 4 read) */
static int rfs_xfer(const struct rfs_bus *b, rfs_peek_t peek, rfs_poke_t poke, uint32_t chip, uint32_t word, uint32_t bit)
{
    const uint32_t at = b->base + b->stride * chip;
    uint32_t v = 0;
    if (poke(at + b->word, word) || poke(at + b->go, rfs_go(chip))) return -1;
    for (int k = 0; k < 8; k++) {
        if (peek(at + b->done, &v)) return -1;
        if (v & bit) return 0;
    }
    return -1;
}

static int rfs_bank(const struct rfs_bus *b, rfs_peek_t peek, rfs_poke_t poke, uint32_t chip, uint32_t bank)
{
    const uint32_t at = b->base + b->stride * chip;
    if (poke(at + b->mode, b->writes) || poke(at + b->ack, 2u)) return -1;
    if (rfs_xfer(b, peek, poke, chip, 0x7c00u | (bank & 0xffu), 2u)) return -1;
    return poke(at + b->ack, 2u);
}

/* The 128 registers of the selected bank */
static int rfs_read_bank(const struct rfs_bus *b, rfs_peek_t peek, rfs_poke_t poke, uint32_t chip, uint8_t out[RFS_REGS])
{
    const uint32_t at = b->base + b->stride * chip;
    if (poke(at + b->mode, b->reads) || poke(at + b->ack, 4u)) return -1;
    for (uint32_t r = 0; r < RFS_REGS; r++) {
        uint32_t v = 0;
        if (rfs_xfer(b, peek, poke, chip, 0x8000u | (r << 8), 4u) || peek(at + b->value, &v) || poke(at + b->ack, 4u))
            return -1;
        out[r] = (uint8_t)v;
    }
    return 0;
}

/* Every bank of one chip, each read twice: a register that differs is listed (the L1 core shares the bus) */
static int rfs_chip(FILE *f, const struct rfs_bus *b, rfs_peek_t peek, rfs_poke_t poke, uint32_t chip)
{
    int rc = 0;
    for (uint32_t bank = 0; bank < RFS_BANKS && !rc; bank++) {
        uint8_t a[RFS_REGS], c[RFS_REGS];
        fprintf(f, "chip %u bank %u\n", chip, bank);
        fflush(f);
        if (rfs_bank(b, peek, poke, chip, bank) || rfs_read_bank(b, peek, poke, chip, a) ||
            rfs_read_bank(b, peek, poke, chip, c)) { rc = -1; break; }
        for (uint32_t r = 0; r < RFS_REGS; r++)
            fprintf(f, "%s%02x%s", r % 16u ? " " : "  ", a[r], r % 16u == 15u ? "\n" : "");
        for (uint32_t r = 0; r < RFS_REGS; r++)
            if (a[r] != c[r]) fprintf(f, "  differs: reg %02x %02x then %02x\n", r, a[r], c[r]);
    }
    /* as it was found, also after a failure */
    if (rfs_bank(b, peek, poke, chip, 0u)) { fprintf(f, "chip %u: bank 0 not restored\n", chip); rc = -1; }
    return rc;
}

static int rfs_word(FILE *f, rfs_peek_t peek, uint32_t a)
{
    uint32_t v = 0;
    fprintf(f, "  %08x ", a);
    fflush(f);                                    /* the address is in the file before the read */
    if (peek(a, &v)) { fprintf(f, "unread\n"); return -1; }
    fprintf(f, "%08x\n", v);
    return 0;
}

static int rfs_words(FILE *f, rfs_peek_t peek, const char *what, uint32_t from, uint32_t to)
{
    fprintf(f, "%s %08x..%08x\n", what, from, to);
    fflush(f);
    for (uint32_t a = from; a <= to; a += 4u)
        if (rfs_word(f, peek, a)) return -1;
    return 0;
}

/* The whole reading into f: 0, or -1 at the first thing not answered */
static inline int n3_rf_survey(FILE *f, const struct rfs_bus *b, rfs_peek_t peek, rfs_poke_t poke)
{
    if (rfs_words(f, peek, "pins", 0x5200c810u, 0x5200c870u)) return -1;
    for (uint32_t chip = 0; chip < 2u; chip++)
        if (rfs_chip(f, b, peek, poke, chip)) return -1;
    /* only registers our L1C itself writes or polls (l1c/rfic.c, rxdfe.c) */
    static const uint32_t clock[] = {
        0x40004008u, 0x40004020u, 0x40004028u, 0x400040fcu, 0x40004114u, 0x40004118u,
        0x48058080u, 0x48058084u, 0x48058088u, 0x4805808cu,
        0x48058104u, 0x48058108u, 0x4805810cu, 0x48058110u, 0x48058114u, 0x48058120u, 0x48058124u, 0x48058128u,
        0x48058130u, 0x48058134u, 0x48058160u, 0x48058164u, 0x48058100u, 0x48058180u, 0x48058200u, 0x48058204u,
    };
    static const uint8_t adc[] = { 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30,
                                   0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c, 0x60, 0x80, 0x84 };
    fprintf(f, "clock\n");
    for (unsigned i = 0; i < sizeof(clock) / sizeof(clock[0]); i++)
        if (rfs_word(f, peek, clock[i])) return -1;
    for (uint32_t lane = 0; lane < 4u; lane++) {
        fprintf(f, "adc %u\n", lane);
        for (unsigned i = 0; i < sizeof(adc); i++)
            if (rfs_word(f, peek, 0x48059000u + lane * 0x100u + adc[i])) return -1;
    }
    /* each receive lane's ring registers, and the first descriptor they point at */
    for (uint32_t lane = 0; lane < 4u; lane++) {
        const uint32_t at = 0x52041000u + lane * 0x1000u;
        if (rfs_words(f, peek, "rxdfe lane", at + 0xa0u, at + 0xc4u)) return -1;
    }
    uint32_t desc = 0;
    if (peek(0x520410a4u, &desc)) return -1;
    if (desc >= 0x70000000u && desc < 0x74000000u && !(desc & 3u)) {
        if (rfs_words(f, peek, "descriptor", desc, desc + 39u * 4u)) return -1;
    } else fprintf(f, "no descriptor at %08x\n", desc);
    fprintf(f, "end\n");
    return 0;
}

#endif
