/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The DSP front end in the stream (N3): OP 27 of assets/dsp_rpc_fe.bin, tables as dsp/fe27_kernels.py LIVE (which
 * dsp/build_dsp.py checks against this file). DMEM addresses as the DSP sees them; the ARM core adds
 * DSP_DMEM_GLOBAL. Per block of 1536 ring records (30.72 MS/s, 4 antennas, int8) the DSP writes 90 groups of 16
 * words at 27 MS/s, each I and Q saturated to 6 bits: I6 | Q6 << 6 (bits 0..11; a copy of Q6 at 21:16) (lane 15 of each a spare) and the block's 32 int32 sums (16 re lanes, 16 im)
 * into slot k % FE27_SLOTS, copies the slot to FE27_EXT (SHARERAM: this core reads DMEM at about 100 cycles a word)
 * and sets its flag; the ARM core reads the copy and clears the flag. */
#ifndef TG_OPEN_OFDM_FE27_LIVE_H
#define TG_OPEN_OFDM_FE27_LIVE_H

#define FE27_OP_RUN        27u
#define FE27_LIVE_MAGIC    0x4C374546u    /* "FE7L": assets/fe27_live.bin */
#define FE27_SLOTS         2u
#define FE27_MAX_BLK       48u
#define FE27_BLK_IN        1536u          /* ring records a block */
#define FE27_BLK_OUT       1350u          /* samples out */
#define FE27_GROUPS        90u
#define FE27_OUT_BYTES     5760u
#define FE27_SLOT_BYTES    5888u

#define FE27_RB            0x2C000u       /* +0 next copy descriptor, +4 next slot descriptor, +8 blocks left */
#define FE27_PB_COMB       0x2C040u
#define FE27_PB_DCMIX      0x2C080u
#define FE27_PB_FIR        0x2C100u
#define FE27_FLAGS         0x2C200u       /* slot k: FE27_FLAGS + 16 k */
#define FE27_CLAMP         0x2C240u       /* 256 B: the FIR's 6-bit clamp constants (fe27_live.bin) */
#define FE27_CDESC         0x2C400u       /* 32 B each: ext1, int1, n1, ext2, int2, n2 (0: none), next, 0 */
#define FE27_SDESC         0x2CA00u       /* FE27_SDESC_BYTES each: pb_dcmix, pb_fir, flag, next, slot, ext, bytes, 0 */
#define FE27_SDESC_BYTES   32u
#define FE27_SRC           0x2CC00u
#define FE27_MIX           0x2FC00u
#define FE27_XBUF          0x31440u
#define FE27_TAPS          0x33000u
#define FE27_CVEC          0x34A40u       /* 6 x 16 words: WR01 WI01 WR23 WI23, then 2 constant masks */
#define FE27_NCO           0x34C00u
#define FE27_DCV           0x36400u       /* 16 words [dc_im:dc_re] */
#define FE27_RND           0x36440u
#define FE27_SLOT          0x36500u
#define FE27_EXT           0x733BC000u    /* SHARERAM (an ARM address, not DMEM): FE27_SLOTS x FE27_SLOT_BYTES, cached */

/* What the hook measures while the DSP is the front end, in the hook's own RAM (its address in the a4 of the
 * DSP_CTL_FE27 status), read by the view's dsp-live look. rin, rout: the lag-1 autocorrelation sum x[n+1] conj(x[n])
 * of one block, of the ring (the four antennas, 30.72 MS/s) and of the DSP's output (27 MS/s) of the same block: its
 * angle is where the signal's power lies. c: cycles / 16 since on, per part of the frame's work: 0 start, weights and
 * level, 1 USB, 2 waits for the DSP, 3 the first read of each copy (cache lines from SHARERAM), 4 pack and DC */
#define FE27_STATS_MAGIC   0x53374546u    /* "FE7S" */
typedef struct {
    uint32_t magic, frames;               /* frames, since on */
    uint32_t c[5];                        /* cycles / 16: frame start, USB, waits for the DSP, cache, pack and DC */
    uint32_t s[5];                        /* cycles / 16 of c[0]: DSP writes, cache invalidate, level, weights, the rest */
    uint32_t wskip;                       /* frames whose weights were as the frame before's (no writes) */
    uint32_t spare[2];
    uint32_t samples;                     /* out, since on */
} fe27_stats_t;

#endif
