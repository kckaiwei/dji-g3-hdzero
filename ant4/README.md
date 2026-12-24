<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
# 4-antenna firmware of the DSP engine

`assets/` and `dsp/` are unchanged copies, `hook/` is a changed one, from
[earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), branch
`phase-d/4ant-mrc-preflight`, commit `8d7c166` (AGPL-3.0-or-later; files marked so are MIT). That branch is not finished.
Only the files that the 4-antenna firmware is built from are here. To see what was changed, compare `hook/` with that commit.

## Changed here

**Weights that follow.** In motion the reflections change all the time, and differently for every carrier. With this change
the CP corrects the channel of every antenna with each bank of 4 symbols, instead of building the weights anew from time to
time, and publishes new weights about every third bank.

| File | Change |
|---|---|
| `hook/s2/s2_cp_follow.h` | new: the channel at the 112 comb places, its forecast, and weights from it |
| `hook/cp_ofdm.c` | copies a bank at once, works on it afterwards, publishes into the buffer nobody reads |
| `hook/ap_ofdm.c` | hands every bank to the CP instead of asking for builds; keeps the pilot reference over a gain step; overruns switch back to the full build |
| `hook/s2/s2_ofdm_demod.h` | while following: slicing level from the pilots of the symbol itself |
| `hook/s2/s2_track_guard.h`, `s2_usb_proto.h` | which bits are given up on overruns; the name of the bit |
| `follow/ap_ofdm.bin`, `follow/cp_ofdm.bin` | built from these sources with the NDK compiler (`--toolchain ndk`) |

The setting **Weights that follow** (off by default) picks `follow/`; otherwise upstream's own two images in `assets/` run, byte for byte. With the images of `follow/`, `--track 15` (the default) follows and `--track 11` is upstream's way. No new registers, nothing in `dsp/` is changed.
Experimental: simulated, and flown once. Test: `../test/cp_follow_test.c`.

**Faster weights that follow.** The same with another estimate, meant for fast flying: every comb place keeps a quick, a
middle and a slow average, and how they are mixed into the forecast is measured all the time, by what would have told the
last banks best. In noise that is a long average, in motion a line through the last few banks.

| File | Change |
|---|---|
| `hook/s2/s2_cp_follow2.h` | new: the averages, the measured mix, weights from it |
| `hook/cp_ofdm.c` | `S2_CP_FOLLOW_FAST` picks it; without it the image is the same byte for byte |
| `hook/build_ap_ofdm.py` | target `cp-fast` |
| `follow/cp_ofdm_fast.bin` | built with `--toolchain ndk --target cp-fast`; runs with `follow/ap_ofdm.bin` |

The setting of that name (off by default) works only together with **Weights that follow**. The processor on the radio chip
needs about a tenth less time than with the other image (instructions counted in QEMU, not measured on the radio); what
the other processors do is unchanged, and so is the way back to the full build on overruns. Only simulated, never run on
the radio. Test: `../test/cp_follow_test.c` with `-DS2_CP_FOLLOW_FAST=1`.

**Window steps with weights that follow.** Every now and then (up to 55 times in one flight of 4 minutes) the AP moves the FFT
window by 2 samples to the middle of the prefix, and the pilot reference along with it. Weights that the CP had under way at
that moment came from before the step and were used as if they came from after it: the phase was wrong by 5 rad at the edges
of the band until the next weights, 7 banks later, because the CP first spent about 0.3 ms (from the instructions counted) turning a history that only the
full build reads. Such a picture lost 28 symbols in a row. Now `hook/ap_ofdm.c` sends the place of the reference along with
every request and gets it back with the weights, so late ones are turned by the rest like after a slip, and
`hook/cp_ofdm.c` leaves that history alone while following. No setting, it is a fault put right.

The three images with this are `../assets/ap_ofdm4f2.bin`, `cp_ofdm4f2.bin` and `cp_ofdm4g2.bin`, built from these sources
and to be used together; `follow/` and the images named without the 2 are those before it and remain as they were. Without
*Weights that follow*, upstream's two images run, which this does not touch. Simulated with the radio chip's own sources,
not yet flown.

**Extra reception log.** The same as *Weights that follow*, but the AP also tells its state (gain, levels, shares, age of the
weights, timing, time used) in the packets' spare word, 32 of them a chunk. The receiver works as without it.

| File | Change |
|---|---|
| `hook/s2/s2_rxlog.h` | new: the block's layout, for both sides, and the AP's part of it |
| `hook/ap_ofdm.c` | `S2_RXLOG_*`; without `S2_RXLOG` the image is the same byte for byte |
| `hook/build_ap_ofdm.py` | target `ap-log` |
| `follow/ap_ofdm_log.bin` | built with `--toolchain ndk --target ap-log`; runs with either CP image of `follow/` |

Never run on the radio. The viewer's part is `../view/rxlog.h`. Test: `../test/rxlog_test.c`.

**Symbols that wait for their weights.** The CP needs about three banks (0.47 ms) from the pilots to the weights, so both
ways above have to tell the channel ahead, and telling ahead is what goes wrong in fast motion. Here the spectra of the four
antennas stay in DSP memory for three banks before they are combined. The weights then meet the symbols that they were made
from, or ones up to two banks younger. Pilots, timing, NCO and gain still run on the newest bank, so the loops are as quick as before.

| File | Change |
|---|---|
| `hook/ap_ofdm.c` | `S2_DEM_DELAY=3`: combines the oldest bank first and puts the new one into its place; slices and numbers the packets of that bank; the window steps above are taken into account for the bank that waits |
| `hook/s2/s2_cp_follow2.h` | `S2_FOLLOW2_LEAD=1`, `S2_FOLLOW2_SPAN=0`: the mix is measured for one bank ahead |
| `hook/build_ap_ofdm.py` | targets `ap-steady`, `ap-steady-log`, `cp-steady` |
| `../assets/ap_ofdm4s2.bin`, `cp_ofdm4s2.bin`, `ap_ofdm4sl2.bin` | built with `--toolchain ndk --target ap-steady`, `cp-steady`, `ap-steady-log`; the CP image belongs to both AP ones |

It takes 128 KiB of DSP memory that nothing else here uses (`0x5c000` to `0x7bfff`; the stack is above), no shared memory and no
additional work for the DSP. After a start or a restart the first 12 packets are empty (no magic), which the host skips.
The setting is **Steadier picture in motion** (off by default). Without the defines all images are the same byte for byte.
Only simulated, never run on the radio; whether that part of the DSP memory is as quick as the rest is not known.

### A chunk in parts

The radio sent 32 symbols (1.25 ms) at a time, so the first of them lay there for over 1 ms, and a bank of 4 symbols was sliced by the
DSP's work on the second bank after it. With `S2_DEM_PARTS` and bits 8 to 11 of DEMOD_STREAM's `a1`, a chunk goes out in 2, 4 or 8
transfers, and a bank is sliced right after the DSP's work on the next one, if there is time left before the bank after that.
Otherwise it is sliced as before, one bank later. With bit 12 (`S2_DEMOD_PART_SOON`, `radio_soon` in `dev.conf`) the AP does its part for a
bank right after the bank's own DSP work, and it is sliced then, if DSP, AP and slicing fit into a bank with 20 us to spare. All three
are measured all the time; without the time the AP works beside the DSP as before. Nothing is assumed about how long they take. The answer's `v1` tells the host the size; an image that does not know the bits
says 15,360 bytes, and the host goes on with that.

| File | Change |
|---|---|
| `hook/s2/s2_parts.h` | new: which banks the next transfer takes, and when a bank is sliced |
| `hook/ap_ofdm.c` | `S2_DEM_PARTS`; without it the image is the same byte for byte |
| `hook/s2/s2_usb_proto.h` | the bits |
| `hook/build_ap_ofdm.py` | target `ap-parts` |
| `../assets/ap_ofdm4p2.bin` | built with `--toolchain ndk --target ap-parts` and NDK r28c, which also builds `../assets/ap_ofdm4f2.bin` to the same bytes as committed |

It goes with the CP images `cp_ofdm4f2.bin` and `cp_ofdm4g2.bin`. Off without `radio_part` in `dev.conf`. Never run on the radio: whether the
DSP has the time for the additional call is not known. Tests: `../test/parts_test.c`, `../test/s2_stop_test.c`.

### Correct after combining

`../assets/ap_ofdm4h2.bin` is the AP image with `-DS2_AP_REFINE=1` (target `ap-refine`, writes to `follow/ap_ofdm_refine.bin`), built with the window step fix; `follow/ap_ofdm_refine.bin` and `../assets/ap_ofdm4h.bin` as committed are from before it. The weights
are three to five banks old when they are used. After combining, each bank of four symbols is measured by its own 24 continual and
28 scattered pilots a symbol, a size and phase for every 32 carriers (`hook/s2/s2_ofdm_refine.h`), and the DSP turns it back before
it slices. What noise alone would give is not used, so standing still nothing is lost. DSP and CP images are unchanged; the added
work is commands the DSP already knows (GATHER, CMUL_CONJ). It is on only while the weights follow, so running out of time turns
both off. Only simulated, never run on the radio. Cost, counted and not measured on the radio: 52 us of DSP time a chunk and some
4000 instructions of the AP a bank. Tests: `../test/refine_test.c`, `../test/refine_dsp_test.py`.

### Together

Each of these may be combined with the others, and the viewer loads the pair that belongs to them (`ofdm_dsp4_images` in
`../view/settings.c`). The AP images are all built from `hook/ap_ofdm.c`; `ap_ofdm4` + `f` (follow), `h` (corrected after
combining) or `s` (waiting, with `sh` both), `l` for the extra log, and `2` for the window step fix. Targets: `ap`, `ap-log`,
`ap-refine`, `ap-refine-log`, `ap-steady`, `ap-steady-log`, `ap-steady-refine`, `ap-steady-refine-log`. With waiting the CP
image is always `cp_ofdm4s2.bin` (`cp-steady`); otherwise `cp_ofdm4f2.bin` or, faster, `cp_ofdm4g2.bin`.

## Keeping it apart

The files are kept apart from `../hook`, `../dsp` and `../assets`, which the 2-antenna firmware is built from, so that each can be
replaced by itself. `../view` uses `hook/s2/s2_usb_proto.h`, `s2_cp_mrc.h` and
`s2_l1c_amt_lite.h` from here for both.

`python3 ant4/dsp/build_dsp.py` rebuilds `assets/dsp_*.bin`. `python3 ant4/hook/build_ap_ofdm.py --toolchain ndk` builds the images that belong
into `follow/`, but writes them to `assets/`: move them and restore upstream's.

The package knows file names only, no directories, so it takes the copies `../assets/ap_ofdm4.bin`, `cp_ofdm4.bin` and
`dsp_rpc4.bin` (the same as `assets/` here), `ap_ofdm4f.bin`, `cp_ofdm4f.bin`, `cp_ofdm4g.bin` and `ap_ofdm4fl.bin` (the same as
`ap_ofdm.bin`, `cp_ofdm.bin`, `cp_ofdm_fast.bin` and `ap_ofdm_log.bin` in `follow/`). `dsp_boot.bin` is the same file for both.
