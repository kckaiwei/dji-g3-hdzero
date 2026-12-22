<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
# 4-antenna firmware of the DSP engine

`dsp/` is an unchanged copy, `hook/` a changed one, from
[earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), branch
`phase-d/4ant-mrc-preflight` (AGPL-3.0-or-later; files marked so are MIT). That branch is not finished.
Only the files that the 4-antenna firmware is built from are here. `hook/` was taken at `8d7c166` and is now based on
upstream `bb55fd9`, with `7d250a6` in `hook/l1c/rfic.c` (full hashes in `COMMIT`): his `1d34efe`, `67d9f44`, `e607670` and
`7d250a6` are ported into it. To see what was changed here, compare `hook/` with `bb55fd9` (`rfic.c` with `7d250a6`).
`assets/` are upstream's images of `8d7c166`, byte for byte, kept for comparison; no setting loads them any more.

On top of that, from the same branch: `bd6bf91` (no stall while the CP is polled, a faster 8-tap Wiener build) and
`87dfa7f` (with no signal the AP searched for the cyclic prefix for 6 ms, longer than the radio's ring holds, and
overran some 45 times in 2 s; now in two stages, under 0.7 ms and every 80 ms, with more AGC headroom and a quick way
out when a VTX close by saturates the input). And `bb55fd9` (after a drop the relock restart waited on the CP for up to
2.3 ms, the ring wrapped and the symbol start was lost again, for 6 to 28 s even with a strong signal; now the CP gives
a stale weight build up at once, the relock keeps the symbol start, and with no signal the NCO is held still instead of
drifting up to 79 kHz away). Here, the overrun guard gives the following weights back after 2.6 s without overruns while
the pilots hold.

### From upstream since 8d7c166

Taken: what `1d34efe`, `67d9f44` and `e607670` changed in the AP and CP (demodulator, CP combining, acquisition, AGC,
re-lock), and `7d250a6` (the RFIC's VCO, RX tank and LNA resonator set by channel instead of fixed for R8, 5917 MHz).
Not taken: `2ddbbad` (per-antenna telemetry in the packets' spare word, which `S2_RXLOG` uses; per-port RC calibration,
gain trims and DC offset calibration in the L1C), the 17 MS/s resampler of `1d34efe` in the L1C, and his view changes
except the thresholds below. The L1C needs nothing new for the ported AP: per-antenna gain uses `S2_AMT_LITE_SET_GAIN`
with a pair mask, which it already takes.

Kept from here where both changed the same lines: the continual pilots on comb places are not scaled by 4/3 (also in his
new linear comb path); an AGC or LNA step does not reseed the pilot reference while the weights follow (otherwise only an
LNA step does, his way, and the CP ring is flushed); while following, the slicing level comes from the symbol's own pilots,
otherwise from his averaged pilot level; the symbols that wait (`S2_DEM_DELAY`) read their spectra from their own place for
his 4-antenna shift detection.

`S2_AP_NO_FOLLOW` (target `ap-plain`) builds the image for *DSP 4 antennas* without a setting, `../assets/ap_ofdm4.bin`: the
view asks every 4-antenna image for track 15, whose bit 2 means "follow" here, so this image clears it. With it runs
`../assets/cp_ofdm4.bin` (target `cp`, the same as `cp_ofdm4f2.bin`).

The images are larger now: AP up to 168 KiB, CP up to 70 KiB. The view takes up to 192 KiB and 96 KiB (`../view/load.c`);
the AP has ITCM up to 0x57000 and the CP up to 0x6e000 (`hook/*.ld`). The builder's limits are the same.

The view (`../view/ofdm_rx_dsp.c`): packets with `S2_OFDM_SYM_FLAG_AXES` (this AP and his of `67d9f44`) give the share
of points on the axes, which the symbol kinds use. For this AP, whose error is now measured against the pilots' level,
`BAD_SYM` is 0.065 and 0.115 while the sequences are known, and a picture begun on the sequences is not dropped for noise
alone, as his `view/ofdm_frontend.c` of `e607670`; *Keep pictures* (`fly_keep`, `BAD_KEEP`) still comes first.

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

### Waiting less

`../assets/ap_ofdm4s8.bin`, `ap_ofdm4s8l.bin`, `ap_ofdm4s8h.bin` and `ap_ofdm4s8hl.bin` are the AP images of *Steadier picture in
motion* with `-DS2_DEM_DELAY=2` (targets `ap-steady8`, `ap-steady8-log`, `ap-steady8-refine`, `ap-steady8-refine-log`): the
symbols wait two banks (8 symbols, 0.31 ms) instead of three. `../assets/cp_ofdm4s8.bin` (`cp-steady8`) is `cp-steady` with
`-DS2_CP_FOLLOW_EVERY2=1`: weights from every 2nd bank, worked out while the buffer is still read and written once it is
free, so they keep meeting the symbols they were made from or the next ones. The radio chip's log of earlier flights shows
that the CP mostly publishes every 2nd bank anyway (147 us a build, a bank is 156 us), but every 3rd when a build takes
longer; with this image it stays every 2nd. It uses the first 64 KiB of the DSP memory above (`0x5c000` to `0x6bfff`).
In the radio chip's own sources simulated on real.bin (14 to 22 dB, 0 to 300 Hz, three channels): at 200 Hz 48 to 52 % of
the cells wrong that *Faster* gets wrong, with the correction; standing still the same. The setting is **Steadier (short)**,
with or without *corrected* (off by default). In QEMU the CP needed some 53,000 instructions a bank (before the port of e607670).
Only simulated, never run on the radio.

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
`ap-refine`, `ap-refine-log`, `ap-steady`, `ap-steady-log`, `ap-steady-refine`, `ap-steady-refine-log` (and `ap-steady8*`, waiting less). With waiting the CP
image is `cp_ofdm4s2.bin` (`cp-steady`), `cp_ofdm4s8.bin` (`cp-steady8`) when waiting less; otherwise `cp_ofdm4f2.bin` or, faster, `cp_ofdm4g2.bin`.

**The receiver's DC moved into the middle of the hole.** `hook/l1c_ofdm.c` takes the LO's offset from the channel as a
signed number (-500..500 kHz, `s2_amt_lite_cfg_lo_off` in `hook/s2/s2_l1c_amt_lite.h`), upstream's 0..500 only. The view
asks for -105 kHz (`OFDM_LO_OFFSET_4ANT`, `dev.conf lo_offset`): the receiver's DC, and the spur around it that spoils
the carriers next to the hole at +45 dB, lands on carrier -5 instead of -1. The AP and CP already place the DC where the
NCO puts it (`s2_dc_q8` from the L1C's NCO step, `dc_bin` from `fe.nco_hz`), so their images are unchanged; their comb
fill at -4 is a pilot that is not sent anyway. Test: `../test/lo_offset_test.c`. Not flown yet.

## Keeping it apart

The files are kept apart from `../hook`, `../dsp` and `../assets`, which the 2-antenna firmware is built from, so that each can be
replaced by itself. `../view` uses `hook/s2/s2_usb_proto.h`, `s2_cp_mrc.h` and
`s2_l1c_amt_lite.h` from here for both.

`python3 ant4/dsp/build_dsp.py` rebuilds `assets/dsp_*.bin`. `python3 ant4/hook/build_ap_ofdm.py --toolchain ndk` builds the images that belong
into `follow/`, but writes them to `assets/`: move them and restore upstream's.

The package knows file names only, no directories, so it takes `../assets/ap_ofdm4.bin` (target `ap-plain`), `cp_ofdm4.bin`
(`cp`) and `dsp_rpc4.bin` (the same as `assets/dsp_rpc.bin` here) for *DSP 4 antennas* without a setting; the images of the
settings are listed under "Together". `ap_ofdm4f.bin`, `cp_ofdm4f.bin`, `cp_ofdm4g.bin` and `ap_ofdm4fl.bin` are the same
as `ap_ofdm.bin`, `cp_ofdm.bin`, `cp_ofdm_fast.bin` and `ap_ofdm_log.bin` in `follow/`, from before the window step fix, and
no setting loads them. `dsp_boot.bin` is the same file for both.
