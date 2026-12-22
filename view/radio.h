// SPDX-License-Identifier: AGPL-3.0-or-later
/* radio.c: samples from the Sparrow2 radio (its receive hook on USB bulk interface 10). A thread
 * of its own keeps reading, so a late decoder never holds up the radio, which can only buffer
 * a few milliseconds. */
#ifndef ANALOG_RADIO_H
#define ANALOG_RADIO_H
#include <stdint.h>
#include "iq_pack.h"
#include "../gen/tg_open_ofdm_contract.h"

#define RADIO_RATE      15360000u
#define RADIO_PRIO      (OFDM_N3 ? 40 : 10)             /* its thread, real-time: above those its frames go to (view.c, first_in_line) */
#define RADIO_FRAME_2   16384u          /* two antennas (IQP_FMT_PH8X2), 8182 samples, or four combined on the radio (IQP_FMT_IQ8_MRC4), 8176, 0.53 ms like a phase frame */
#define RADIO_FRAME_MAX 32768u          /* four antennas (IQP_FMT_IQ8X4): 3966 samples (31 KiB: a frame of the radio pool's whole 32 KiB lost 78 %); half that took 7500 frames a second,
                                           and their overhead left the radio's core 22 % short at 20 MHz */
#define RADIO_FRAME_24K 24576u          /* legacy OpenOFDM 27 MS/s IQ66 frame size */
#define RADIO_FRAME_31K 31744u          /* OpenOFDM 27 MS/s IQ66 CP offload frame: 21152 samples, 0.783 ms (< 32 KiB pool node) */
#define RADIO_FRAME     8192u           /* header + samples, 0.53 ms; with half of it the goggles' cores are too busy to be on time */
#define RADIO_FLAGS     (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(4))
/* 20 MHz: the ring has twice the words, every fourth is a sample's (iq_pack.h, hook.c) */
#define RADIO_FLAGS_20  (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_STRIDE(4))
/* OpenOFDM narrowband (540p60, 17 MS/s): bw=5 (30.72 MS/s) 3:2 decimated -> 20.48 MS/s IQ44 + HW +500 kHz NCO */
#define RADIO_RATE_OFDM20  20480000u
#define RADIO_FLAGS_OFDM20 (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM20 | IQP_F_NCO_500K)
/* OpenOFDM wideband (27 MS/s): RX-only wideband RF (33 MHz LPF + ChFIR bypass) + HW +500 kHz NCO.
 * OFDM27_HW uses Sparrow2's native RXDFE 27.000 MS/s fractional resampler (0% CP load, IQ66) on single-antenna
 * streams, falling back to CP polyphase (OFDM27_CP) or 30.72 MS/s direct (OFDM30) automatically; with IQP_F_FOUR
 * (quad MRC4) the hook keeps the 30.72 MS/s ring for ap_mrc4 + CP offload. */
#define RADIO_RATE_OFDM30     30720000u
#define RADIO_FLAGS_OFDM30    (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM30 | IQP_F_WIDE_RF | IQP_F_NCO_500K)
#define RADIO_RATE_OFDM27     27000000u
#define RADIO_FLAGS_OFDM27_CP (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_OFDM30 | IQP_F_OFDM27_CP | IQP_F_WIDE_RF | IQP_F_NCO_500K)
#define RADIO_FLAGS_OFDM27_HW (RADIO_FLAGS_OFDM27_CP | IQP_F_OFDM27_HW)

typedef struct {
    uint64_t t_us;                      /* when it had arrived */
    uint32_t gain_epoch;                /* changes of gain that have reached the samples: from the first frame with the next
                                           number on, the samples are at the new gain */
    int gain;                           /* theirs, in dB */
    uint32_t pos, run;                  /* the first sample's place in the stream, lost ones counted; a stream begun again is another run */
    int led;                            /* 1: the radio follows the level itself (IQP_F_FAST_GAIN) and `gain` is what it chose */
    const uint8_t *body;                /* payload following the header in `u.bytes` */
    union { struct iqp_frame_hdr h; uint8_t bytes[RADIO_FRAME_MAX]; } u;
} radio_frame_t;

typedef struct {
    uint32_t frames, overruns, restarts; int failed;
    /* from the radio's reports: samples lost to its ring and to its pauses, pauses, gain changes, the packer's
     * cycles, and how long the stream had been silent when it last broke */
    uint64_t ring_lost, paused, pack_cycles, packed, usb_cycles, cp_cycles;
    uint32_t pauses, gains, silent_ms, hw27, mrc;   /* mrc: the four antennas combined (N3, IQP_STATUS_MRC) */
    uint32_t ant_pwr[4];
    double lat_us; uint32_t lat_n; float lat_least;    /* the radio's own delay, ring to USB (iqp_stats.lat): sum, frames, least */
    uint32_t cp_most, align, gain_again, mrc_w; /* the Goggles N3's hook (struct iqp_stats) */
    uint32_t cycles_per_tick;                   /* the radio core's cycles in a 1 ms tick: its clock in kHz */
    double iqs[21];                             /* iqp_stats.iqs added up since the start: each antenna's I/Q balance, DC */
} radio_stats_t;

int  radio_open(void);                  /* 0, or -1: no radio, or no hook in it */
int  radio_hooked(void);                /* only looks */
int  radio_park(int wait_ms, const volatile int *stop);     /* just after its start: its search away from O4's channels */
int  radio_ready(void);                 /* the hook, and the firmware's tables are filled in */
int  radio_tune(int mhz);               /* only while not streaming */
int  radio_n3_hw27(int mode);          /* Experimental N3 L1C rate/NCO patch; combined mode unverified; 0 or -1 */
int  radio_n3_filter(int wide);         /* Goggles N3: 1 changed, 0 already so, -1 not found or failed; not while streaming */
int  radio_poke(uint32_t addr, uint32_t v);    /* a word written by the hook, only while not streaming */
int  radio_peek(uint32_t addr, uint32_t *v);   /* a word of the radio's memory, only while not streaming */
#define RADIO_ALL       TG_ANTS_MASK    /* the platform's receivers; with meter support the hook sends the best one / pair */
int  radio_start(int antennas, uint32_t flags);     /* RADIO_ALL, or 1, 2, 4 or 8 for one of them */
/* Receive gain in dB on the radio's own scale. While streaming a change costs no samples (a few lines); at 20 MHz about
 * one in 500-1000 stalls the radio, which then restarts (radio.c) */
#define RADIO_GAIN_MIN  (-40)
#define RADIO_GAIN_MAX  40
#define RADIO_GAIN_NONE 1000
void radio_gain(int db);
#if TG_TUNE_LAYOUT == 2
void radio_gain4(int base_db, const int ant_db[4]); /* N3 test path: independent RF gain per antenna */
#endif
void radio_doubt(int ant);              /* N3 one antenna: this one counts 12 dB less in the hook's choice (-1 none), from the next request */
void radio_gain_again(int db);          /* with a new window even if it is the gain last asked for: the radio has changed it since */
/* The oldest frame not taken yet (NULL after timeout_ms); valid until radio_done(). */
radio_frame_t *radio_next(int timeout_ms);
void radio_done(void);
/* For small pieces, call `take` in the radio thread as soon as the frame is ready. The frame is valid until
 * `take` returns. NULL when the stream has ended. One thread less to wake, 7600 times a second with small pieces */
void radio_direct(void (*take)(radio_frame_t *));
int  radio_small(void);                 /* the stream comes in small pieces (IQP_F_CP_OFFLOAD); it can stop doing so, then whole frames go to
                                         * radio_next */
/* Where the picture's fields are, so that the radio can look at the headband's antennas in the blanking (headband.h):
 * line 0 of one at `at` in the stream `run`, one every `len16` * 16 samples, or HB_NONE, HB_FREE */
void radio_fields(uint32_t run, uint32_t at, uint32_t len16);
void radio_stats(radio_stats_t *s);
void radio_stop(void);                  /* stream off, the O4 search runs again */
void radio_close(void);                 /* stop, and the stock channels back */
void radio_drop(void);                  /* stop, without a word to a radio that no longer answers */
/* Clean-room CEVA-XC DSP offload (available while radio is open & not streaming) */
int  radio_dsp_load(const char *boot_path, const char *rpc_path, uint32_t *boot_cyc);
int  radio_dsp_write(uint32_t dmem_off, const void *buf, uint32_t len);
int  radio_dsp_read(uint32_t dmem_off, void *buf, uint32_t len);
int  radio_dsp_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4,
                   uint32_t *exec_cyc, uint32_t *out_a4);
int  radio_dsp_halt(void);
#if TG_TUNE_LAYOUT == 2
int  radio_dsp_fe27(uint32_t on, uint32_t *w0, uint32_t *frames, uint32_t *wait_max);  /* DSP_CTL_FE27: 0 off, 1 on, 2 ask */
void radio_dsp_live(int on);            /* N3, test.txt dsp_live: look at our running DSP between stream requests */
#endif
uint64_t now_us(void);
#endif
