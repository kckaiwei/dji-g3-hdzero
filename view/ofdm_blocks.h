/* SPDX-License-Identifier: GPL-2.0-or-later */
/* OpenOFDM macroblock bitstream parser & IDCT (ported from fpvDROID native/dsp/hdz/blocks.cpp).
 * Outputs either NV12 directly for DJI Goggles 3 VIDEO0 or RGBX for host testing. */
#ifndef OFDM_BLOCKS_H
#define OFDM_BLOCKS_H

#include <stddef.h>
#include <stdint.h>
#include "ofdm_mode.h"

void ofdm_blocks_init(void);

/* How many luma blocks of a row were coded as no encoder does: sizes are as small as their values allow, so a group in
 * which every value's top bit is 0 has a wrong bit somewhere. About one in five blocks that are visibly broken gives itself
 * away like that, whatever the receiver; of a clean picture up to 0.3 % do, by what it shows. */
unsigned ofdm_row_odd(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells);
int ofdm_luma_odd(const ofdm_mode_t *mode, const uint8_t *block);      /* one luma block's cells: 1 if it is such a one */
/* The harm in levels to be expected from the doubted sign bits of a luma or a chroma block: graded 0: OFDM_DOUBT_SIGN,
 * 1: OFDM_GRADE_* (ofdm_mode.h). Header and mean are in the sign bits. Only on arm64; elsewhere 0. Reads 8 cells at least. */
float ofdm_luma_harm(const uint8_t *block, int graded);
float ofdm_chroma_harm(const uint8_t *block, int graded);
/* The harm of a block's cells marked OFDM_DOUBT_CELL (ofdm_dsp_set_doubt 5), as Hide reckons that of doubted bits from the
 * block's values: taken as doubted level bits, sign 1: all four. lc / cc of the mode; only on arm64, elsewhere 0. */
float ofdm_luma_damage(const uint8_t *block, int lc, int sign);
float ofdm_chroma_damage(const uint8_t *block, int cc, int sign);

/* Decode a single macroblock row (8 lines) into an NV12 buffer (row_cells starts at row * row_cells_stride). */
void ofdm_decode_row_nv12(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells,
                         int row, uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Hiding what was received badly (fpvDROID native/dsp/hdz/blocks.h Hide, GPL-2.0). The picture has no error
 * correction and every 8 x 8 block is coded alone, so a wrong bit spoils one block of one picture: it flashes. A block
 * whose doubted bits (ofdm_mode.h OFDM_DOUBT_*) are expected to move it by more than a limit is shown as it was last
 * shown, from the cells it was shown from then: luma for at most 2 pictures in a row (6 where nothing of it
 * would be left, 0.1 s), colour 4. */
typedef struct {
    uint8_t *mem;
    uint8_t *age;                /* 4 a unit: pictures in a row its two luma blocks, Cb, Cr were kept; 255: nothing yet */
    uint8_t *shown, *came;       /* a unit's cells each: as last shown; a kept colour block as it last came */
    float    limit, colour;      /* levels of damage expected: of a luma block with its unit's colour; of a colour block */
    int      units, ucells;      /* of the pictures it remembers */
    int      soft;               /* 1: ofdm_decode_row_nv12_hide softens badly received blocks and shows nothing old */
    int32_t *mean;               /* soft: 4 a unit: the means its two luma blocks, Cb, Cr were last shown with */
    int      graded;             /* with soft: the cells carry grades (ofdm_mode.h OFDM_GRADE_*): blocks are mended where they can be */
    int      hurry;              /* graded, atomic: the picture is behind, so no time is spent on mending */
    uint8_t *line;               /* graded: 16 a unit: the lowest line of its luma as shown */
    uint32_t *drawn;             /* graded, atomic: of each row, the picture << 8 | the units of it that are in mean and line */
    uint32_t pic;
} ofdm_hide_t;
/* soft: a block whose doubted sign bits put its header or its mean in question is drawn from what is least likely wrong:
 * the median of its own mean and those of the blocks above and left of it, and half of its first three ripples; its
 * colour likewise, flat. All of it from the picture being received: nothing on the screen is ever older than that.
 * Doubted level bits are not looked at (ofdm_frontend_set_doubt 2).
 * graded (ofdm_frontend_set_doubt 3): first read again with its least sure sign bits turned, and drawn from the reading that
 * fits the blocks above and left of it best, or from that and the softened one mixed. Still only from the picture being
 * received: the same cells come out the same whatever was shown before. */
int  ofdm_hide_init(ofdm_hide_t *h);                            /* < 0: no memory (then pass NULL below) */
void ofdm_hide_free(ofdm_hide_t *h);
void ofdm_hide_mode(ofdm_hide_t *h, const ofdm_mode_t *mode);   /* before each picture, by one thread */
/* ofdm_decode_row_nv12 for the picture's row `row`, written as row `to` of y_dst. row_cells NULL: it never came, all of
 * it is shown as before. hide NULL: as ofdm_decode_row_nv12. Different rows may be decoded at the same time. */
void ofdm_decode_row_nv12_hide(const ofdm_mode_t *mode, const uint8_t *row_cells, size_t n_cells, int row, int to,
                              uint8_t *y_dst, uint8_t *uv_dst, int stride, const ofdm_hide_t *hide);

/* Decode a frame's cell stream directly into an NV12 buffer (y: stride*h, uv: stride*(h/2), interleaved Cb,Cr). */
void ofdm_decode_frame_nv12(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *y_dst, uint8_t *uv_dst, int stride);

/* Decode a frame's cell stream into an RGBX buffer (mode->w * mode->h * 4 bytes). */
void ofdm_decode_frame_rgbx(const ofdm_mode_t *mode, const uint8_t *cells, size_t n_cells,
                           uint8_t *rgbx);

#endif /* OFDM_BLOCKS_H */
