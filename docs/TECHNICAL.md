# Technical notes

For developers. The short version is in the [README](../README.md).

OpenOFDM 5.8 GHz digital FPV receiver for **DJI Goggles 3** (`fw 01.00.1600`), built on the **tinkerglass** mod platform (v0.4.0) using the goggles' onboard **Sparrow2 O4 radio** (no external receiver module).

This page describes the Goggles 3. The **Goggles N3** (`fw 01.00.0900`) differs in the radio path and the engines: see the [README](../README.md#goggles-n3), [N3-L1C-MAP.md](N3-L1C-MAP.md) and [N3-DSP-MIGRATION.md](N3-DSP-MIGRATION.md).

```text
OpenOFDM VTX ))) Sparrow2 O4 radio (wideband 33 MHz RX LPF + ChFIR bypass + HW DCOC + HW +500 kHz NCO + HW IQMC)
                 ├─ [Reception engine DSP, --engine s2] ap_ofdm.bin + cp_ofdm.bin (or WIP --l1c-lite l1c_ofdm.bin)
                 │    + clean-room CEVA-XC DSP (dsp_boot.bin, dsp_rpc.bin)
                 │    └─ 2-ant MRC FFT1024 + tracking + EQ + 16-QAM slicing on Sparrow2
                 │         └─ USB 3.0 (1209:5332, 12.27 MB/s, 480 B/sym) ─► open_ofdm_view (framing + OSD + NV12 IDCT) ─► VIDEO0
                 └─ [Reception engine E3T (default), --engine hook] radio_hook.bin + cp_hook.bin (IQ66/IQ44 raw stream ─► host OFDM)
```

Status: **alpha / WIP**. Live `720p60` from real transmitters works on physical Goggles 3 with all three engines: `E3T` (`--engine hook`, the default), `DSP` (`--engine s2`) and `DSP 4 antennas` (`--engine s2-4ant`, from an unfinished upstream branch). Both DSP engines have flown only a few times. The other video modes were only tested against `fpvDROID`'s synthetic transmitter.

## Architecture & How Reception Works

### 1. 1024-Point OFDM Physical Layer

Based on `Auburn/fpvDROID` and `gilankpam/kepyur`:

- **OFDM framing:** 1024-point OFDM (`N = 1024`, cyclic prefix `CP = 32`, symbol length `T = 1056`) over 889 active subcarriers (`K = -444..+444`, DC hole `-8..+3`), 24 continual pilots for timing/carrier PI tracking, 112 comb/scattered pilots for channel equalization, and 16-QAM data cells XOR-scrambled per 4-symbol pilot cycle.
- **Wideband (`720p60`, `960x720p60`, `540p90`, `540p90 crop`, `1080p30`):** **27 MS/s** OFDM sample rate (**23.41 MHz** occupied bandwidth).
- **`540p90` (90 pictures a second):** never flown, only tested against synthetic signals. It is told from 720p60 and 540p90 crop only by the VTX status byte of the data link: without that byte no 540p90 picture is shown (on purpose). Display, lossless recording (90 fps, about 550 MB a minute) and the tools handle its rate.
- **Narrowband (`540p60`):** **17 MS/s** OFDM sample rate (**14.74 MHz** occupied bandwidth).
- **Data link & OSD:** 3 subcarriers (`K = -9..-11`) carry a rate-1/2 Viterbi-coded stream with CRC8 packets for VTX status (`0xFF`) and Betaflight MSP DisplayPort OSD (`50×18` / `53×20` grid).
- **Video coding:** Variable-length DCT macroblocks (`16×8` pixels: two `8×8` luma + two `8×8` chroma halves), decoded directly to **NV12** for the Goggles 3 `VIDEO0` display plane.

### 2. Sparrow2 Radio Front-End & Demodulation Engines

#### Phase C On-Chip Standalone Receiver (`--engine s2`)

Chosen with the setting **Reception engine: DSP** or `--engine s2`. From upstream commit `3edb1b3`; tracking and restart rules there were ported from lukdmine's Sparrow2 DSP work. Everything from the picture's cells on (display, OSD, recording switch) is shared with the other engine. **Scan Now** always uses the raw-IQ hook. The signal level it shows is not on the scale of the other engine.

When `ap_ofdm.bin`, `cp_ofdm.bin` (or `l1c_ofdm.bin` with `--l1c-lite`), `dsp_boot.bin`, and `dsp_rpc.bin` are present, `open_ofdm_view` moves the entire OFDM front-end, pilot tracking, and 2-antenna MRC demodulation onto Sparrow2 — leaving the Goggles 3 Cortex-A55 host doing only lightweight frame assembly, Viterbi OSD, and NV12 IDCT:

- **Standalone bare-metal AP + CP firmware** (`hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `hook/s2/*.h`): replaces stock `ap.img`, `cp.img`, and `dsp.img` in volatile RAM (strictly receive-only, zero flash writes, stock O4 cleanly restored on exit). Configures the wideband 33 MHz RX analog LPF, RXDFE Channel FIR bypass, hardware DCOC/IQMC, lock-free atomic `+500 kHz` RXDFE NCO, native 27.000 MS/s RXDFE rate, and Band 4 expansion (`5470.5–5969.5 MHz`).
- **2-bank overlapped AP + CEVA-XC DSP demodulator** (`hook/s2/s2_ofdm_demod.h`): runs fused 2-antenna `OP_OFDM_FFT1024_2ANT`, subcarrier gather, 16-wide Q15 MRC combining (`OP_OFDM_MRC_COMBINE`), and linear phase-slope derotation + 16-QAM slicing (`OP_OFDM_ROT_SLICE`) directly on Sparrow2's CEVA-XC DSP while AP concurrently executes pilot tracking, autonomous AGC/CP/NCO (`hook/s2/s2_auto_fe.h`), and incremental MRC weight updates.
- **Zero-copy USB 3.0 SuperSpeed streaming** (`hook/s2/s2_dwc3.h`, `view/s2_radio.c`, `1209:5332`): streams compact `480 B/symbol` `struct s2_ofdm_sym_pkt` chunks (`15,360 B` = 32 symbols = `12.27 MB/s @ 27 MS/s`) directly into `ofdm_dsp_push()` (`view/ofdm_rx_dsp.c`) → `ofdm_decode_frame_nv12()` → `VIDEO0`.
- **WIP standalone L1C AMT Lite (`--l1c-lite`, `hook/l1c_ofdm.c`, `hook/l1c/*`):** opt-in clean-room Band 4 receive-only AFE/PLL/RFIC/RXDFE driver replacing stock `l1c.img` + `cp.img` entirely (5.8 GHz FEM RX LNA sequencer, Bank 2/9 shared RX bias with TX strictly disabled, 33 MHz analog LPF `cap=0x74`, 44-step Band 4 gain table, exact 27.000 MS/s RXDFE ring). Stock `l1c.img` + `cp_ofdm.bin` remains the default while live OpenOFDM VTX testing is completed.

#### The same with 4 antennas (`--engine s2-4ant`)

Chosen with the setting **Reception engine: DSP 4 antennas**. Its firmware is in [`ant4/`](../ant4/README.md), apart from the 2-antenna one: upstream's branch with one change, weights that follow a moving aircraft. It is off unless the setting **Weights that follow** is on (experimental, flown once so far); otherwise upstream's own images run. Nothing of DJI's firmware runs on the radio chip then: the L1C processor runs upstream's own `l1c_ofdm.c` (4 antennas, 8 bits), the DSP combines all 4 for each carrier, and the CP works out the weights. Wide band only. All of it is loaded into RAM; a reset brings the O4 radio back.

Changed for both DSP engines in this version, on the host's side:

- **Fresher weights:** `S2_DEMOD_TRACK_REFRESH` level 1 (`track=13`) with 2 antennas, so a weight is made from 8 symbols instead of 32 and twice as often. `--track 12` is upstream's default. With 4 antennas 15 is the default, as upstream since 8d7c166. The firmware goes back to level 0 by itself if it does not keep up.
- **Weak pictures are shown:** a picture was thrown away when more than half of its symbols were worse than -18 dB; now -13 dB. Noise is still told apart.

#### Raw-IQ Hook (engine `E3T`, `--engine hook`, the default)

The setting **Reception engine: E3T**, `--engine hook` or, without `--engine`, any explicit `--bw 20|27|27cp|30` takes the original `radio_hook.bin` + `cp_hook.bin` raw-IQ streaming path with OFDM demodulation on the Cortex-A55 host:

- **Wideband (`720p60`, `540p90`, `1080p30`):** `hook/hook.c` dynamically unlocks the strictly RX-only wideband path in L1C ITCM (`fw 01.00.1600`, signature-verified with `rc_cal` bounds checks and restored to stock on exit):
  - **Door 1 (RFIC analog baseband LPF):** widens RX-only `bw=5` multiplier (`0x0002127f` → `0x00014000`, `fc ≈ ±16.5 MHz`, ~33 MHz passband, `-0.87 dB` at `±11.72 MHz`).
  - **Door 2 (RXDFE Channel FIR bypass):** sets `desc[+0x18]` bit 3 (`+38.8 dB` at `±11.72 MHz`) while keeping the `/8` Half-Band Decimators.
  - **Hardware `+500 kHz` NCO** (`--nco 1`, default): shifts the `X.5 MHz` Band 4 LO onto integer-MHz OpenOFDM channels.
  - **Native `27.000 MS/s` RXDFE resampler** (`--bw 27`): packs `IQP_FMT_IQ66_27M` (`40.5 MB/s`, 0% CP load); quad diversity uses 4-antenna `MRC4` + CP polyphase offload (`--bw 27cp` forces CP offload on single-antenna; `--bw 30` selects 30.72 MS/s direct `IQ44`).
- **Narrowband (`540p60`):** keeps stock analog LPF + ChFIR selectivity and streams 3:2 decimated `IQ44` (`20.48 MS/s = 20.48 MB/s`).

### 3. Clean-Room CEVA-XC DSP Toolchain (`dsp/`)

`dsp/` contains a 100% clean-room Python CEVA-XC macro-assembler (`ceva_asm.py`), strict-timing scalar+vector simulator (`ceva_sim.py`), and kernel builder (`build_dsp.py`) that reproducibly generates `assets/dsp_boot.bin` (`576 B`) and `assets/dsp_rpc.bin` (`50,976 B`) with zero proprietary firmware inputs:

- **25 persistent DMEM-mailbox RPC opcodes** (`hook/dsp_offload.h`): 16-wide SIMD Radix-4 FFT `64..2048` (`fft1024`: `8.34 µs`, `78.8 dB` tone SFDR, `61.2 dB` OFDM SQNR on Goggles 3 silicon), `IFFT1024`, 128-bit hardware `DDMA_IN`/`DDMA_OUT`, `CMUL_CONJ`, `CP_PROD`, `POWER`, `VAVG`, `CONJ`, `VSHL3_16`, `VADD16`, `DEINT_W0`/`2ANT`, plus Phase C OpenOFDM kernels (`OFDM_GATHER`, `OFDM_MRC_COMBINE`, `OFDM_ROT_SLICE`, `EXEC_BATCH`, `OFDM_FFT1024_2ANT`, and phase-continuous 2-antenna Q15 complex NCO `OFDM_NCO_MIX_2ANT` at `~1.37 µs/sym` with 0° ANT2–ANT3 skew).
- **L1C-safe quiet SHARERAM staging:** stages bootstrap at `0x73340000` and container at `0x73350000` (inside the quiet window `0x732f0000..0x733bffff`, disjoint from L1C's `0x73200000..0x732effff` RXDMA). Once booted (`~400 µs`), the DSP runs entirely from internal PMEM/DMEM (`0x72000000`) and never reads SHARERAM staging again.

## Using It

1. **Choose your band mode:** In mod settings, **RF Band** defaults to **Auto** (detects Wide `720p60`/`540p90`/`1080p30` at 27 MS/s vs Narrow `540p60` at 17 MS/s), or can be locked to **Wide** or **Narrow**.
2. **Open the channel picker:** Go to **Apps → OpenOFDM** (or the experimental **OPENOFDM** row in **Select Aircraft**). The picker shows a sidebar with **Scan Now**, **Raceband**, and **Lowband**, and the channel grid (`R1–R4 | R5–R8 | E1 F1 F2 F4`, or `L1–L4 | L5–L8`) with signal bars and detected narrow/wide status marks. `L1–L3` are below Sparrow2's 5470 MHz lower bound and appear dimmed.
3. **Controls & HUD:**
   - **UP / DOWN** steps channels live; **BACK** exits and restores the stock O4 radio.
   - Before video locks, the status screen displays acquisition progress (**RF → SYNC → LOCK → VIDEO**), signal level, and diagnostic hints.
   - Over video: flight controller **MSP DisplayPort OSD** (alphanumeric characters and basic punctuation; custom Betaflight glyph icons are not yet drawn) plus a configurable reception HUD strip (active antenna, channel, signal level, mode, link bars, and goggles battery).

## Troubleshooting & Logs

`open_ofdm.log` (Home → OpenOFDM log, or `./tg logs --mod=open_ofdm`) writes a status line every 2 seconds.

### Phase C Standalone Engine (`open_ofdm (s2): ...`)

| Field | Meaning | Look for |
|---|---|---|
| `rt` | Symbols that arrived of those sent in that time | ~100 %; lower = the radio chip does not keep up |
| `chunks/2s` | 32-symbol demodulated chunks received in 2 s | ~1600 at 27 MS/s (~1000 at 17 MS/s); `0` = USB stream stalled |
| `lost`, `skips`, `resets` | Symbols missing between packets, symbols skipped to catch up, restarts of the demodulator | `0` with a steady signal; each retune and loss of signal resets it |
| `revived` | Restarts of the radio after its stream stopped | `0` |
| `pic/2s`, `late` | Pictures shown in 2 s; of those, with a row drawn after the panel read it | ~120 at 60 fps, ~180 at 540p90; `0` |
| `usb2pic`, `usb2sync` (both engines) | From the USB block that a picture begins with to its beginning being found, and to the panel's refresh that shows it (mean/longest). What the radio chip takes before is not in it; a block is 0.8 ms of samples with `E3T`, 1.25 ms of symbols with `DSP` | `usb2sync` steady over a flight |
| `row` (both engines) | From a row's data being there to the row being drawn, mean/longest | under 0.3 ms in the mean |
| `rdrop` | Host USB ring drops | Should stay `0` |
| `locked`, `mode` | Demod lock state and detected OpenOFDM mode | `locked=1`, e.g. `720p60`, `540p90`, `540p60` |
| `frames`, `shown` | Frames decoded vs displayed on `VIDEO0` | `shown` close to `frames`; `rep` counts skipped slots if picture decode lags |
| `drop`, `evm` | Dropped frames and error vector magnitude | `evm` below `-14 dB` is clean; `-10 dB` is blocky |
| `ap_ovr`, `ap_avg` (on stop) | Sparrow2 AP/DSP timing summary | `ap_ovr=0`; `ap_avg` under the time a chunk lasts (`1252 µs` @ 27 MS/s) |

### Raw-IQ Hook (default)

| Field | Meaning | Look for |
|---|---|---|
| `usb/2s` | Raw IQ USB frames in 2 s | ~2500; `0` = hook not streaming |
| `ovr`, `rlost`, `qdrop` | USB overruns, hook ring loss, decoder queue drops | Growing rapidly = hook or host CPU is falling behind |
| `cyc` | Hook packer core cycles/sample | Must stay within M7 core cycle budget |
| `pk`, `g` | Input peak (of 2047) and gain (dB) | AGC targets `pk` in `180..1650` |
| `cp` | Cyclic-prefix correlation (`0..1`) | `≥ 0.5` indicates an OpenOFDM-shaped OFDM signal |
| `hr`, `pil`, `d`, `conj` | DC-gap ratio, pilot coherence, bin offset, mirrored spectrum | Lock expects `hr < 0.25` (or `pil ≥ 0.45` and `hr < 0.45`) |
| `blk` | How much later than the earliest of these 2 s the radio's blocks came, mean/longest. Whatever the radio holds up here, the panel has to wait for | mean under 0.5 ms |
| `cost` | Unpacking of a block / tracking / turning / equalizing of a symbol, in µs, with interruptions | the last three each well under 39 |
| `locked`, `frames`, `evm`, `shown` | Lock, decoded frames, EVM, displayed frames | `evm` below `-14 dB` is clean |

> [!NOTE]
> **Host CPU load:** Under the `--engine hook` path, running OFDM tracking, equalization, and picture decode on the goggles' four 1.2 GHz Cortex-A55 cores is tight. `720p60` fits: in the log `feq` (blocks waiting, 16 = full) should stay at 2-5 and `qdrop` should not grow. **Phase C (`--engine s2`)** is meant to take this load off the host.

## Build, CLI & Testing

### Build and RAM-install with Tinkerglass

The steps from nothing to the goggles are in [INSTALL.md](../INSTALL.md), with how to make the file of a release.

```sh
# Build the tinkerglass bundle with open_ofdm (aarch64 binaries + Cortex-M7 firmware images)
./tg dev build --only=open_ofdm

# RAM-install on connected Goggles 3 (reboot undoes it; alpha mods require --experimental)
./tg dev push open_ofdm --experimental
```

### Direct `open_ofdm_view` CLI Examples

```sh
# Default receiver (raw-IQ hook, native 27 MS/s)
open_ofdm_view -f 5740 --band wide --gain 12

# Opt-in WIP standalone L1C AMT Lite (no stock l1c.img or cp.img)
open_ofdm_view -f 5740 --engine s2 --l1c-lite

# Raw-IQ hook, chosen by hand (native 27 MS/s IQ66, CP offload, or 20.48 MS/s narrowband)
open_ofdm_view -f 5740 --engine hook --bw 27 --nco 1

# Channel scan / manual stock O4 restore
open_ofdm_view scan --gain 12
open_ofdm_view stock
```

### Clean-Room DSP Verification

```sh
# Rebuild & verify all 25 DSP kernels in CevaSim (strict-timing) and confirm reproducible assets
python3 dsp/ceva_asm.py selftest
python3 dsp/ceva_sim.py selftest
python3 dsp/dsp_ofdm_kernels.py
python3 dsp/build_dsp.py --check

# Live Goggles 3 silicon check (stages assets/dsp_boot.bin + dsp_rpc.bin, runs OP_NOOP + OP_FFT1024)
open_ofdm_view dsp-test
```

### Zero-VTX Silicon Replay & Pixel-QA Regression Gate

Feed a saved 2-antenna 27 MS/s IQ capture through real Sparrow2 AP + CEVA-XC DSP silicon (`demod-batch --live-fe`) and pipe directly into the host decoder + NV12 pixel-QA analyzer (`--replay - --qa`, catching solid color, snow, chroma blowout, and frozen frames without needing a live VTX):

```sh
# Run the 4-scenario regression gate over ADB (baseline_static, thermal_ramp_clean, cp_offset_anchor, endurance_loop_ramp)
python3 test/ofdm_replay_eval.py --local-iq path/to/capture.iq
python3 test/ofdm_replay_eval.py --quick --video0      # also display decoded NV12 frames on VIDEO0 OLED
python3 test/ofdm_replay_eval.py --l1c-lite            # exercise opt-in standalone l1c_ofdm.bin

# Direct on-device pipe example
open_ofdm_view demod-batch /data/local/tmp/open_ofdm_replay.iq --ant2 --live-fe --sec 0.35 --cfo-hz 4500 --drift-hz-s 3000 -o - \
  | open_ofdm_view --replay - --qa
```

### Host End-to-End Test

Requires a checkout of [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) (for its synthetic OpenOFDM transmitter and reference channel table):

```sh
FP=path/to/fpvDROID/native; mkdir -p /tmp/ofdm
for f in view/ofdm_*.c; do cc -std=c11 -O2 -ffast-math -c -Iview -Igen "$f" -o /tmp/ofdm/$(basename "$f" .c).o; done
for f in tables fft; do c++ -std=c++20 -O2 -w -c -I"$FP/dsp/hdz" "$FP/dsp/hdz/$f.cpp" -o /tmp/ofdm/fp_$f.o; done
c++ -std=c++20 -O2 -w -Iview -I"$FP/tools" -I"$FP/dsp" -I"$FP" -I"$FP/dsp/hdz" test/test_ofdm_e2e.cpp /tmp/ofdm/*.o -o /tmp/ofdm/e2e && /tmp/ofdm/e2e
```

This runs the receiver `v4`. For `Flown` or `v3`, add `"-DRX_NAME(x)=ofdm_flown_##x" -include view/ofdm_rx_names.h` (or `ofdm_v3_##x`) to the last `c++`. All three end with `RESULT: ALL PASS`.

The rules that need no radio have small tests of their own in `test/` (`agc`, `band_memo`, `engine_select`, `cp_follow`, `genlock`, `panel_first`, `rx_select`, `pair`, `mrc4`, `mend`, `conceal`, `record`, `record_stop`, `record_cells`, `cells`, `rec_times`, `movtime`, `hud_warn`, `osd_font`, `osd_text`, `scan_pick`, `block_late`, `one_view`, `revive`, `s2_stop`); the first lines of most say how to build them. `genlock_test.c` simulates the way from the air to the panel; `genlock` and `panel_first` cover the 90 Hz panel of 540p90 too, `cells` the 90 fps of 540p90 from the record to the video, `rec_times` the 22.2 ms slot of a 90 Hz panel.

### Offline Capture & Replay

```sh
# Capture Phase C s2_ofdm_sym_pkt stream and replay through host framing/OSD/IDCT
OFDM_DUMP=/tmp/cap.s2sym open_ofdm_view --engine s2 -f 5740
open_ofdm_view --replay /tmp/cap.s2sym

# Capture legacy raw-IQ dump (16 MiB to RAM) or replay a .cs16 recording
OFDM_DUMP=/tmp/r.bin open_ofdm_view --engine hook -f 5658 --band narrow --gain 0 --osd 0
open_ofdm_view --replay /tmp/r.bin --band narrow
open_ofdm_view --replay recording.cs16 --rate 40000000 --band narrow --ppm frame0.ppm
```

### Tools for recordings

[`tools/`](../tools/README.md) has four programs for the computer: `dvrfix.py` brings a recording back to a steady 60 fps, `sidebyside.py` puts two recordings of the same flight next to each other, and `latency.py` and `latency_spill.py` measure the latency from a phone's slow-motion clip.

## OPENOFDM in Select Aircraft

`aircraft.c` adds **OPENOFDM** to the stock Select Aircraft menu (firmware `01.00.1600` only). It launches the same picker as **Apps → OpenOFDM** and passes all other selections to the existing menu handlers.

If Analog has the radio, **BACK** keeps Analog running. **OK** stops Analog video and switches to OpenOFDM. Once confirmed, **BACK** closes the picker without undoing the stop. If the switch fails, select a DJI aircraft, wait for O4 to return and try OpenOFDM again.

The picker writes `analog-leave`, the same request Analog uses when selecting a DJI aircraft. Analog's worker changes its saved mode and its service restores the stock radio. The picker waits up to 30 seconds for the service to release `service.lock` and clear its current boot ID from `radio`. A service crash can release the lock while Analog still needs to restore the radio. Power-on resume never requests a switch.

The Analog-to-OpenOFDM switch was confirmed on DJI Goggles 3 with a temporary RAM install. Host tests also covered cancellation, a failed leave request and a timeout with the radio still locked.

## The 2D unit (`view/c2d.c`, setting `c2d`)

`/dev/dji_c2d` is reached through `duss_hal_2d_*` in DJI's `libduml_hal.so`. The call's 0xd8-byte structure is read off the
disassembly of that library and of `libOmxC2dCompositor.so` (firmware 01.00.1600), whose `C2dCompositor::blending()` scales NV12
the same way. Not known: speed, filter, and whether the kernel keeps the caches in step (so `c2d.c` cleans the source itself).

A strip is there only when all its rows are, but the panel reads it from its top. With the panel at the camera's rate that
moves the sync, for 720p60 and by calculation, 1.5 ms (15 strips) to 5 ms (4 strips) later, the unit's own time not counted.
The stretch on the processor holds a row up by hundredths of a millisecond, so no more than that can be won.

`open_ofdm_view c2d-test` tries the unit on memory of its own, without panel and radio: time per strip, whether the strips'
seams differ from a picture stretched in one go, and what becomes of one bright line and one bright column (the filter).
It must not run at the same time as a reception.
