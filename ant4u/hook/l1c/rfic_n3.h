/* SPDX-License-Identifier: MIT */
/* Goggles N3 (zv300) values for the RF driver, used when built with S2_BOARD_N3.
 * The facts behind them are in docs/N3-L1C-MAP.md.
 *
 * The frequency table and the bank 1 reg 0x46 steps are from earlynerd's
 * tinkerglass-mod-open-ofdm, commit 7d250a6. They match the N3's own tables.
 * The N3 differs in one place: bank 6 reg 0x41 starts at 0x02, not 0x04. */
#ifndef S2_AMT_LITE_RFIC_N3_H
#define S2_AMT_LITE_RFIC_N3_H

#include <stddef.h>
#include <stdint.h>

/* Antennas 0/1 sit on the RF chip at SPI port 1, antennas 2/3 at port 0. */
#define RF_N3_SPI_PORT(logical_port) ((logical_port) ^ 1u)

struct rf_n3_cal {
    uint16_t nf;       /* the entry applies above this channel number */
    uint8_t  b1_40;    /* bank 1 reg 0x40 */
    uint8_t  t0;       /* banks 7/4 reg 0x41 = 0x03 | t0 << 3 */
    uint8_t  t21;      /* high nibble: banks 5/6 reg 0x47; low nibble: banks 5/6 reg 0x41 */
    uint8_t  lna;      /* banks 9/2 reg 0x45 = 0x60 | lna, 0x20 | lna */
};

/* Ready register words, (register << 8) | value. */
struct rf_n3_words {
    uint16_t b1_46, b1_40, b74_41, b5_41, b6_41, b56_47, b9_45, b2_45;
};

static const struct rf_n3_cal k_rf_n3[] = {
    { 0x08e4u, 0x0eu, 8u, 0x73u, 0x10u },
    { 0x08ecu, 0x0eu, 8u, 0x62u, 0x10u },
    { 0x08ecu, 0x0du, 7u, 0x62u, 0x0fu },
    { 0x08ecu, 0x0du, 7u, 0x61u, 0x0fu },
    { 0x08ecu, 0x0du, 6u, 0x51u, 0x0eu },
    { 0x08ecu, 0x0cu, 6u, 0x50u, 0x0eu },
    { 0x08fdu, 0x0cu, 5u, 0x40u, 0x0du },
    { 0x0915u, 0x0bu, 5u, 0x40u, 0x0du },
    { 0x092du, 0x0bu, 4u, 0x40u, 0x0cu },
    { 0x0946u, 0x0au, 4u, 0x30u, 0x0cu },
    { 0x095eu, 0x0au, 3u, 0x30u, 0x0bu },
    { 0x0976u, 0x0au, 3u, 0x30u, 0x0bu },
    { 0x098eu, 0x09u, 2u, 0x20u, 0x0au },
    { 0x09a6u, 0x09u, 2u, 0x20u, 0x09u },
    { 0x09beu, 0x08u, 1u, 0x10u, 0x09u },
    { 0x09d7u, 0x08u, 1u, 0x10u, 0x08u },
    { 0x09efu, 0x08u, 0u, 0x10u, 0x08u },
    { 0x0a07u, 0x07u, 0u, 0x00u, 0x07u },
    { 0x0a18u, 0x07u, 0u, 0x00u, 0x07u },
    { 0x0a3au, 0x06u, 0u, 0x00u, 0x06u },
    { 0x0a50u, 0x06u, 0u, 0x00u, 0x06u },
    { 0x0a68u, 0x06u, 0u, 0x00u, 0x05u },
    { 0x0a80u, 0x05u, 0u, 0x00u, 0x05u },
    { 0x0a98u, 0x05u, 0u, 0x00u, 0x04u }, /* DJI's table has 0x1650 here, out of order */
    { 0x0ab1u, 0x04u, 0u, 0x00u, 0x04u },
    { 0x0ac9u, 0x04u, 0u, 0x00u, 0x03u },
};

static inline const struct rf_n3_cal *rf_n3_lookup(uint32_t nf)
{
    const size_t n = sizeof(k_rf_n3) / sizeof(k_rf_n3[0]);
    size_t i = 0u;
    while (i < n && (uint32_t)k_rf_n3[i].nf < nf) i++;
    if (i > 0u) i--;
    return &k_rf_n3[i];
}

static inline uint32_t rf_n3_b1_46(uint32_t nf)
{
    static const struct { uint16_t below; uint8_t v; } step[] = {
        { 0x07c0u, 0x13u }, { 0x07f2u, 0x12u }, { 0x0856u, 0x11u }, { 0x0888u, 0x10u },
        { 0x08bau, 0x0fu }, { 0x08ecu, 0x0eu }, { 0x091eu, 0x0bu }, { 0x0950u, 0x0au },
        { 0x0982u, 0x09u }, { 0x09b4u, 0x08u }, { 0x09e6u, 0x06u }, { 0x0a4au, 0x05u },
        { 0x0a7cu, 0x04u }, { 0x0ab3u, 0x02u },
    };
    for (size_t i = 0u; i < sizeof(step) / sizeof(step[0]); i++) {
        if (nf < step[i].below) return 0x80u | step[i].v;
    }
    return 0x80u;
}

static inline struct rf_n3_words rf_n3_words(uint32_t nf)
{
    const struct rf_n3_cal *c = rf_n3_lookup(nf);
    const uint32_t t1 = (uint32_t)c->t21 & 0x0fu;
    const uint32_t t2 = (uint32_t)c->t21 >> 4;
    const struct rf_n3_words w = {
        .b1_46  = (uint16_t)(0x4600u | rf_n3_b1_46(nf)),
        .b1_40  = (uint16_t)(0x4000u | c->b1_40),
        .b74_41 = (uint16_t)(0x4100u | 0x03u | ((uint32_t)c->t0 << 3)),
        .b5_41  = (uint16_t)(0x4100u | 0x04u | (t1 << 3)),
        .b6_41  = (uint16_t)(0x4100u | 0x02u | (t1 << 3)),
        .b56_47 = (uint16_t)(0x4700u | 0x04u | (t2 << 4)),
        .b9_45  = (uint16_t)(0x4500u | 0x60u | c->lna),
        .b2_45  = (uint16_t)(0x4500u | 0x20u | c->lna),
    };
    return w;
}

#endif
