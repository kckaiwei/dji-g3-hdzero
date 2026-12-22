/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM data link (Viterbi + CRC8 + MSP DisplayPort OSD, ported from fpvDROID native/dsp/hdz/datalink.*). */
#ifndef OFDM_DATALINK_H
#define OFDM_DATALINK_H

#include <stdint.h>
#include "ofdm_resample.h"

#define OFDM_OSD_COLS 53
#define OFDM_OSD_ROWS 20
#define OFDM_DL_HIST  256
#define OFDM_DL_LAG   64

typedef struct {
    int      cols, rows;
    uint16_t cell[OFDM_OSD_ROWS][OFDM_OSD_COLS];
    uint8_t  status[15];
    int      have_status;
    uint32_t status_repeats;
    uint64_t packets, bad, serial;
} ofdm_osd_t;

typedef struct {
    float     pm[64];
    uint64_t  hist[OFDM_DL_HIST];
    uint64_t  n;
    int       synced;
    int       pol;
    int       place;
    uint8_t   ring[1024];
    uint64_t  nb;
    uint8_t   blk[128];
    int       fill;
    int       bad_sync;
    int       dry;              /* blocks with data since the last good packet: out of step when it grows (dl_block) */
    uint64_t  dry_packets;
    uint8_t   buf[256];
    int       nbuf;
    ofdm_osd_t osd;
} ofdm_datalink_t;

void ofdm_datalink_init(ofdm_datalink_t *dl);
void ofdm_datalink_reset(ofdm_datalink_t *dl);
void ofdm_datalink_push(ofdm_datalink_t *dl, const ofdm_cf_t c[3]);

#endif /* OFDM_DATALINK_H */
