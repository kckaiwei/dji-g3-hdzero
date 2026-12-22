// SPDX-License-Identifier: MIT
// Shared lock-free ABI between Sparrow2 AP (bank 0x00) and CP (bank 0x20, 624 MHz Cortex-M7).
// Memory map verified on Goggles 3 e3t_zv902 fw 01.00.1600 (tinkerglass-mod-analog cp_offload.h):
//   CP ITCM hook  : 0x0006e500..0x0006ffff (global LK 0x7006e500, 6,912 B free)
//   CP Idle patch : 0x00004118 (global LK 0x70004118: wfi; b.n .-2 -> b.w 0x6e500)
//   Output buffer : 0x611f0000..0x611fdfff (56 KiB LK SRAM: CP WB via R12, AP NC via R4)
//   CP private BSS: 0x611fe000..0x611fefff (4 KiB LK SRAM: CP WB via R12)
//   Control block : 0x611ff000..0x611fffff (4 KiB LK SRAM: NC on both AP R4 and CP R13)
#ifndef TG_OPEN_OFDM_CP_OFFLOAD_H
#define TG_OPEN_OFDM_CP_OFFLOAD_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif

#define CP_HOOK_MAX          0x1b00u       /* 6,912 B */
#define CP_IDLE_PATCH_LOCAL  0x00004118u
#define CP_IDLE_PATCH_GLOB   0x70004118u
#define CP_IDLE_ORIG_WORD    ((0xe7fdu << 16) | 0xbf30u) /* Thumb: wfi (0xbf30); b.n .-2 (0xe7fd) */
#define CP_IDLE_BRANCH_WORD  0xb9f2f06au   /* b.w 0x6e500 */

#if TG_CP_LAYOUT == 2
/* Goggles N3: only the 56 KiB below the CP's .bss, as analog PR #33 (which runs on it): 0x611c0000..0x611effff is not
 * known to be free there, and the CP froze within ~10 s with the slots in it (2026-12-20 runs) */
#define CP_OUT_ADDR          0x611f0000u   /* 48 KiB: 2 x 24 KiB double-buffer slots */
#define CP_OUT_SLOT0         0x611f0000u
#define CP_OUT_SLOT1         0x611f6000u
#define CP_OUT_SLOT_MAX      0x6000u
#define CP_OUT_MAX           0xc000u
#else
#define CP_OUT_ADDR          0x611d0000u   /* 128 KiB shared output buffer (2 x 64 KiB double-buffer slots) */
#define CP_OUT_SLOT0         0x611d0000u
#define CP_OUT_SLOT1         0x611e0000u
#define CP_OUT_SLOT_MAX      0x10000u
#define CP_OUT_MAX           0x20000u
#endif
#define CP_CTRL_ADDR         0x611ff000u   /* 4 KiB Non-Cacheable control page */
#define CP_CTRL_MAGIC        0x31485043u   /* "CPH1" */
#define CP_READY_MAGIC       0x59445243u   /* "CRDY" */

/* CP opcodes */
#define CP_OP_NOP            0u
#define CP_OP_RESET          1u            /* reset 27 MS/s resampler history/phase */
#define CP_OP_OFDM27_IQ44     2u            /* 30.72 MS/s ring -> 27.00 MS/s IQ44 */
#define CP_OP_OFDM27_IQ88     3u            /* 30.72 MS/s ring -> 27.00 MS/s IQ88 (2 bytes/sample) */
#define CP_OP_OFDM27_IQ66     4u            /* 30.72 MS/s ring -> 27.00 MS/s IQ66 (3 bytes / 2 samples) */
#define CP_OP_OFDM27_MRC4_IQ66 5u           /* 30.72 MS/s 4-ant SHARERAM -> tiled MRC4 -> 27.00 MS/s IQ66 */
#define CP_OP_PAIR55         6u            /* 30.72 MS/s 4-ant SHARERAM -> two sums, 5 bits a part (cp_hook_pair.c only) */
#define CP_OP_OFDM27_IQ66_S4  CP_OP_OFDM27_MRC4_IQ66
#define CP_OP_MRC4_IQ44       6u            /* 30.72 MS/s 4-ant ring -> MRC4 -> 30.72 MS/s IQ44 (1 byte/sample), N3 */

typedef struct {
    /* CP-owned status (0x00..0x3f) */
    volatile uint32_t cp_ready;            /* +0x00: CP_READY_MAGIC once CP hook is up */
    volatile uint32_t cp_heartbeat;        /* +0x04 */
    volatile uint32_t done_seq;            /* +0x08: echoes req_seq after dsb */
    volatile uint32_t last_cycles;         /* +0x0c: DWT->CYCCNT for last job */
    volatile uint32_t out_peak;            /* +0x10: max(|I|, |Q|) scanned during run */
    volatile uint32_t out_rd;              /* +0x14: updated ring byte offset after run */
    volatile uint32_t rsv_cp[10];          /* +0x18..0x3f */

    /* AP-owned request (0x40..0x87) */
    volatile uint32_t magic;               /* +0x40: CP_CTRL_MAGIC */
    volatile uint32_t req_seq;             /* +0x44: bump != done_seq to start job */
    volatile uint32_t op;                  /* +0x48: CP_OP_* */
    volatile uint32_t flags;               /* +0x4c: reserved (0) */
    volatile uint32_t ring_base;           /* +0x50: SHARERAM ring base address */
    volatile uint32_t ring_len;            /* +0x54: SHARERAM ring length in bytes */
    volatile uint32_t in_rd;               /* +0x58: starting byte offset inside ring */
    volatile uint32_t dst_addr;            /* +0x5c: LK-SRAM output buffer pointer */
    volatile uint32_t n_out;               /* +0x60: output IQ44/IQ66 samples to produce */
    volatile uint32_t shift;               /* +0x64: packer bit shift (0..12) */
    volatile uint32_t active_hint;         /* +0x68: 1 while AP is streaming */
    volatile uint32_t mrc_ph;              /* +0x6c: initial polyphase phase (0..224) for CP slice */
    volatile uint32_t mrc_w[6];            /* +0x70..0x87: packed {wr01,wr23,wi01,wi23,nwi01,nwi23} */
} cp_ctrl_t;

#endif /* TG_OPEN_OFDM_CP_OFFLOAD_H */
