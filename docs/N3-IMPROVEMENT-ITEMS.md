# Goggles N3 performance improvement items

> **Update (2026-12-22):** the handoff described below has changed. The DSP now clamps and packs the samples to 6+6 bits, and the radio core only copies words: 17 cycles a sample, no ring loss (`docs/N3-DSP-MIGRATION.md` 7.9). The IQ44 notes below are from the earlier 4+4-bit runs.

This is a performance review of the current N3 worktree, including the in-progress FE27 DSP front end. It follows the path from radio samples to the displayed picture and recording paths. Findings combine source review with historical N3 bench runs recorded in `docs/N3-TODO.md`; they are not a diagnosis of a new, unprovided live log.

## Summary

There are two distinct CPU problems to separate:

1. **Receive-side overload:** raw-IQ capture, resampling, OFDM tracking/equalization, queueing, and cell/video decode can fall behind. `docs/N3-TODO.md` already describes CPU saturation, decoder queue drops, resampler lag, and radio-ring loss.
2. **Presentation-side overload:** cell-to-NV12 decode, OSD composition, optional scaling, display synchronization, and recording can consume CPU or delay a picture after the receiver has decoded it.

The current FE27 path moves combining, DC removal, frequency shifting, and resampling to the Sparrow2 DSP. It does **not** make the CPU handoff free: the DSP writes an intermediate I/Q slot, and the CPU invalidates, reads, gathers, and repacks it before USB. The next offload should reduce total host work including that handoff, rather than only reduce DSP execution time.

The N3 FE27 DSP front end is the default, but only after the N3 DSP self-test and FE27 check pass; `test.txt` can explicitly opt out with `dsp_live=0`. Verify that the log reports the FE27 IQ66 stream (`bw5-27M-dsp6`) before attributing results to it. This is not the Goggles 3 standalone `s2` demodulator: that path remains separate and gated, and G3 still forces `dsp_live=0`.

Public references sharpen that distinction:

- [OpenN3Display](https://github.com/nitinbngowda/OpenN3Display) has an N3 Sparrow2 analog receiver, including AP/CP hooks and radio-side processing. Its README describes 10 MHz/15.36 MS/s analog reception with demodulation on the radio's 624 MHz CP (ARM Cortex-M7), not on the CEVA DSP. It is not an HDZero/OFDM implementation, and targets firmware `01.00.0900`; use its source and measurements as platform research, not as a binary or firmware recipe for this project.
- [E420Z's CEVA-X toolkit](https://github.com/E420Z/Dji-N3-ceva-x-dsp-sdk-asm-dsm) documents the DSP ISA, vectors, DMA, assembly and simulation, but explicitly does not provide a code-loading path. [OpenDJI's DSP notes](https://github.com/LAP87/OpenDJI/blob/main/findings/dsp/README.md) make the same limitation clear for their reference setup. This worktree has a separate N3 L1C boot/RPC path (`hook/n3_dsp_boot.h`, `hook/s2/s2_dsp_rpc.h`) and FE27 operation; verify that path on the intended firmware rather than assuming the toolkit supplies it.
- A separate loader example exists in [TamairNV/analog-n3](https://github.com/TamairNV/analog-n3/tree/n3-port): [`stage0_loader.s`](https://github.com/TamairNV/analog-n3/blob/n3-port/sdr/dsp/stage0_loader.s), [`stage1_hello.s`](https://github.com/TamairNV/analog-n3/blob/n3-port/sdr/dsp/stage1_hello.s), [`build_dsp.py`](https://github.com/TamairNV/analog-n3/blob/n3-port/sdr/dsp/build_dsp.py), and [`s2_dsp_offload.h`](https://github.com/TamairNV/analog-n3/blob/n3-port/sdr/s2_dsp_offload.h). These show a staged CEVA program-DMA loader, a live hello/vector/DMA proof, and its control interface. They are useful for understanding boot and DMA, not as an OFDM kernel or a drop-in for this worktree; the project documents N3 `01.00.0900` and G3 `01.00.1400`, and the code is GPL-3.0-or-later.
- The G3 `s2` demodulator and DWC3 path in this repository remain the closest OFDM algorithm and compact-transport references. Port algorithms and packet boundaries selectively; do not assume G3 radio startup, DMA addresses, or firmware integration are portable.

### How the analog-n3 DSP work helps this project

1. **Separate boot problems from kernel problems.** The Stage-1 hello example has observable ready/heartbeat state and exercises vector instructions plus DMA transfers. It is a useful model for a small bring-up test before debugging a large OFDM kernel. This worktree already has an N3 L1C trampoline in `hook/n3_dsp_boot.h` and a DSP test/RPC path; compare the source and expected handshake rather than adding a second loader blindly.
2. **Reuse implementation patterns, not the analog algorithm.** `build_dsp.py` shows generating a size-matched Stage-0 loader and a vectorized FM/MRC kernel; `s2_dsp_offload.h` documents its AP/DSP control block and buffer contract. The vector/DMA scheduling and explicit status reporting can inform future kernels, but its FM discriminator/CORDIC is not the G3 OFDM FFT, pilot tracking, equalization, or QAM slicing.
3. **Keep the algorithm and hardware boundary separate.** Use this repository's G3 OFDM code (`hook/s2/` and `ant4/hook/ap_ofdm.c`) for demodulation behavior, and use the N3 references for CEVA boot, memory, DMA, and radio-core coordination. First prove a small operation on the target firmware, then port and measure one OFDM stage at a time.
4. **Do not treat the example as a ready-made N3 build.** TamairNV documents N3 firmware `01.00.0900` and G3 `01.00.1400`; this does not prove compatibility with another target firmware. Its source is GPL-3.0-or-later, and the analog receiver/kernel is not a drop-in. Use the RAM-only path and validate the memory layout and behavior for the supported firmware.

## Signal quality and frame loss: what the recorded runs show

The strongest recorded evidence is that **picture loss has more than one cause**. A falling decoded-picture count is not enough to distinguish RF/decoder failure from a host queue or radio-ring overrun. Use the counters together.

- **Weak EVM can lose pictures while the receiver still reports lock.** Analysis of 487 two-second log lines found lock held to about `-10 dB` EVM, while pictures fell from about 101 per 2 s at `-16..-14 dB`, to 70 at `-14..-12 dB`, and 29 at `-10..-8 dB`. This is a frame-decode-quality failure, not a reason to lower the lock threshold. At 2 m, one run measured about `-39 dBm` and 3 dB gain while EVM remained `-14..-18 dB`; RSSI alone did not explain the impairment.
- **The stock filter was a real but partial cause.** With the 23.41 MHz test signal, the stock filter attenuated the edge spectrum pieces by about 14 dB; the wide setting brought them to about 3 dB down. Recorded frame drops improved from roughly 8/s to 3.6/s, but EVM did not improve correspondingly. The 500 kHz software correction was tested and did not fix the remaining diagonal blocks. Keep the wide filter for this wideband test, but do not expect it to cure the residual EVM.
- **Four-bit IQ quantization is a documented quality ceiling.** The current IQ44 packer targets a small 4-bit range; `view/iq_pack.h` estimates an EVM floor around `-14..-17 dB`, matching the runs. Logged `q44 rms` was about 2.7–2.9 steps with 1.4–2% clipping. A wider sample format may improve EVM, but prior higher-throughput paths also lost samples when AP/USB work exceeded budget; test quality and loss together.
- **Antenna power can mis-rank antenna quality.** A3 sometimes had the strongest power meter but about `-10..-12 dB` EVM; its measured image rejection was roughly `-22..-27 dB`. R0/R1 and A2 had better EVM in the same experiments. Some fades affected one antenna, while others reduced all four, indicating both per-antenna impairment and common RF fades. Weight/select by decoded quality and measured noise, not raw power or antenna name.
- **CPU/ring loss is a separate, previously observed cause of picture noise.** Earlier runs showed `qdrop` increasing by about 700 per 2 s (around 19%), with resampler lag and radio-ring loss. Moving resampling and using FP16 reduced queue drops. Later, some pictures were still lost with `qdrop` flat and `rlost=0`, which points back to signal/decoder quality for those intervals rather than CPU starvation.
- **The experimental CP path has a separate stall failure.** Runs recorded the second core stopping and the radio resetting after roughly 10–90 s, including runs where the signal was strong. Treat this as a CP scheduling/firmware issue when CP counters freeze or the USB device disappears—not as proof that RF quality caused the reset.

### How this diagnosis is useful

| Log signature | Most likely path | Why it matters |
|---|---|---|
| `locked=1`, EVM becomes less negative than about `-14 dB`, pictures fall, but `qdrop`/`rlost` stay flat | RF quality, filter, antenna impairment, or IQ quantization | Avoids wasting effort lowering the lock threshold or enlarging queues |
| One antenna's EVM is much worse despite higher `apwr` | That antenna's calibration/noise/image rejection | Guides per-antenna EVM/correlation tests instead of power-only selection |
| All antenna power falls together | Common fade, interference, or transmitter/environment change | Diversity cannot fully recover a common-mode fade |
| `qdrop`/`feq` rise and `lag` grows | Host resampler/decoder cannot keep up | Focuses work on CPU scheduling and measured hot stages |
| `rlost` or `ovr` rises | Radio ring/USB/producer-consumer throughput | Focuses work on sample rate, packing, USB and AP/CP cycle budgets |
| CP job counters stop, then USB times out or the radio revives | CP/firmware stall | Separates an experimental second-core failure from RF or OFDM lock |

These are historical signatures, not guarantees for every build. Capture a fresh steady-state bench log before changing settings; compare EVM, per-antenna `apwr`, `qdrop`, `lag`, `rlost`, `ovr`, and picture counts over the same interval. Change one variable at a time and keep any test receive-only and RAM-only.

## Pipeline and where time can go

```text
Sparrow2 radio ring (4 antennas, 30.72 MS/s)
  -> FE27 DSP combine / DC / +500 kHz mix / 30.72-to-27 MS/s resample
  -> DSP DMEM slots -> SHARERAM copies -> CPU invalidation and IQ44/IQ66 packing
  -> USB -> host resampler / OFDM tracking / rotation / equalization / frame cells
       -> data-link and MSP OSD parsing
       -> picture-row queue -> cell-to-NV12 decode / IDCT
       -> OSD overlay -> optional scale -> VIDEO0 screen buffers -> panel
       -> optional lossless cell recording (branches from decoded cells)

DJI screen recording is a separate media-service path that records the displayed plane.
```

## Ranked improvement items

### 1. Reduce FE27 DSP-to-CPU traffic and remove CPU-side sample packing

**Potential: high. Effort: medium/high.** `hook/fe27_run.h::fe27_block()` consumes each 5,760-byte DSP output block (1,350 complex samples represented as 16-bit I/Q), skips the spare lanes, saturates, and packs every pair into IQ44 or IQ66. A block is produced every 50 microseconds: the intermediate payload is about **115 MB/s**; the reserved slot is 5,888 bytes, or about **118 MB/s** if the full slot is copied. The USB payload is **27 MB/s for IQ44** or **40.5 MB/s for IQ66**. This per-sample CPU work is exactly the kind of handoff cost that can erase an offload's benefit.

- First investigate having the DSP emit the final packed format into its output slot before the existing SHARERAM copy. That reduces copied bytes and removes the CPU's per-sample gather/pack loop.
- Then investigate whether the USB controller can transmit from a SHARERAM slot directly. Treat this as a separate, conditional optimization: DMA addressability, cache ownership, packet header placement, and slot lifetime must all be proven before attempting zero-copy.
- Keep the output compact and contiguous; do not return expanded samples or extra per-sample metadata to the CPU.
- Compare `dsp-live`'s total cycles/output sample and its `cache of the copies` plus `read, pack and DC` buckets before and after. The reported 23.1 CPU cycles/output-sample budget is the aggregate hook-side budget, not a goal for any one stage.
- **References:** [FE27 handoff](../hook/fe27_run.h), [G3 symbol demod](../hook/s2/s2_ofdm_demod.h), [G3 DWC3 transport](../hook/s2/s2_dwc3.h), [CEVA-X toolkit](https://github.com/E420Z/Dji-N3-ceva-x-dsp-sdk-asm-dsm).

### 2. Replace per-frame whole-cache maintenance with range invalidation

**Code change implemented; N3 runtime validation remains.** The FE27 branch now invalidates only the DMA-owned input ring span needed for the frame, splitting at ring wrap, before starting the DSP. `pk_dcache_invalidate()` includes the required DSB/ISB. The ring is not written by this core, so invalidating without a clean does not discard CPU-owned data. The DSP's SHARERAM output slots retain their separate targeted invalidation in `fe27_block()`.

- On the N3, confirm fresh samples across ring wrap and compare the cache/CPU timing counters; the build alone does not quantify the runtime saving.
- **References:** [FE27 cache and SHARERAM handling](../hook/fe27_run.h), [CEVA-X DMA and memory notes](https://github.com/E420Z/Dji-N3-ceva-x-dsp-sdk-asm-dsm), [OpenDJI DSP memory/DMA findings](https://github.com/LAP87/OpenDJI/tree/main/findings/dsp).

### 3. Stop rescanning raw antenna samples on the CPU

**Potential: medium. Effort: medium.** After starting the DSP, `hook.c` still runs `fe27_level()` and `ap_mrc4_frame()` against the raw four-antenna ring. These compute level and covariance/weights from samples the DSP is already reading for combining.

- Accumulate the required antenna powers, cross-correlations, clipping/peak information, and level in the same DSP pass as FE27.
- Return only a small statistics block or the next compact weight vector, not raw samples. Reuse the existing weight vector area and update cadence where possible.
- Preserve the host implementation as a reference and compare weights, EVM, clipping, level, lock, and decoded-frame quality over recordings/replay before enabling the DSP result.
- This is a more direct data-flow improvement than moving MRC math while still making the CPU fetch the samples used by that math.
- **References:** [FE27 raw-ring scan and weights](../hook/fe27_run.h), [G3 four-antenna tracking/MRC](../ant4/hook/ap_ofdm.c), [OpenN3Display N3 AP/CP hooks](https://github.com/nitinbngowda/OpenN3Display/tree/main/device/analog-sdr). OpenN3Display is analog-receiver prior art for N3 radio integration, not an OFDM MRC implementation.

### 4. If host OFDM equalization dominates, offload a fused receiver stage

**Potential: very high. Effort: very high.** The N3 hook engine still runs host-side OFDM tracking, carrier rotation, equalization, and frame assembly. `view.c` reports `track`, `rot`, and `eq` load separately. If one of these is near a full core, FE27 alone cannot remove that load.

- Use the existing stage percentages to choose a target; do not port the entire receiver based only on the general CPU symptom.
- The useful DSP boundary is a fused stage that consumes samples already on the DSP and returns compact cells/soft decisions (plus OSD/status), not an FFT or other large intermediate that the CPU must copy back and forth.
- Use the G3 implementation as the algorithm reference for pilot/channel tracking, MRC/rotation/slicing and compact symbol output. Reuse the N3 branch's boot/RPC and FE27 machinery for the hardware boundary; confirm firmware-specific startup, memory ownership and timing independently. The public N3 analog projects help with the Sparrow2/AP/CP side, but do not provide this digital demodulator.
- Prove bit/packet equivalence on host replay and then check lock, EVM, loss, and timing on N3. Keep the current host path as fallback until radio timing and buffer ownership are stable.
- **References:** [G3 two-antenna demod](../hook/s2/s2_ofdm_demod.h), [G3 four-antenna path](../ant4/hook/ap_ofdm.c), [G3 symbol/USB protocol](../hook/s2/s2_usb_proto.h), [N3 DSP boot/RPC](../hook/n3_dsp_boot.h), [CEVA-X toolkit and its loader limitation](https://github.com/E420Z/Dji-N3-ceva-x-dsp-sdk-asm-dsm).

### 5. Optimize cell-to-NV12 decode only if picture-worker CPU is high

**Potential: medium/high. Effort: medium/high.** `pic_worker_fn()` calls `pic_job_run()`; its `cpu` timing includes the worker and any helper. The code comments estimate roughly 10 ms of one core per 16.7 ms picture in the 60 fps path, which is significant if receive processing is already CPU-bound. `ofdm_decode_frame_nv12()` is also timed in replay.

- Measure `pic/2s ... cpu=...ms`, `tail`, and replay `idct` time. Separate decode time from panel push/sync time before optimizing IDCT or macroblock parsing.
- If decode dominates, profile the block/IDCT inner loops and memory writes; optimize/vectorize the measured hot path or fuse transforms with NV12 output. Avoid copying a full decoded frame to another buffer.
- `picstream.h` already decodes rows while they arrive, uses a helper when the scheduling policy allows it, and selects the newest picture rather than building an unbounded latency queue. Increasing the queue is not a fix for sustained decode overload.
- **References:** [picture worker and timings](../view/view.c), [picture row queue](../view/picstream.h), [scaler](../view/upscale.c). OpenN3Display's [N3 analog renderer](https://github.com/nitinbngowda/OpenN3Display/blob/main/device/analog-sdr/n3_analog_disp.c) is useful display-platform context, not evidence about this OFDM decoder's CPU cost.

### 6. Treat recording as a separate load source

**Potential: medium when enabled.**

- **Lossless cell recording:** `on_live_frame()` calls `cells_rec_picture()` on the receiver/decoder thread. Its `pack()` work is synchronous there; only disk writes are on the writer thread. The 12 MiB ring absorbs about 1.1 seconds of card stalls, but cannot eliminate packing CPU. The end-of-recording line reports pictures lost, longest write, packing time per picture, and writer CPU time per picture. Compare with cell recording off and inspect those metrics before blaming the radio path.
- **DJI screen recording:** `record.c` coordinates the stock media service and may change the display refresh policy for `rec_all`. Its encoder runs outside the viewer's own worker threads; use the system CPU-account output to see whether recorder threads or interrupts compete with OpenOFDM. Existing `docs/RESULTS.md` reports a possible latency difference between DVR modes, but it is not N3 CPU attribution.
- **Debug screenshots:** `shot_write()` writes a whole NV12 picture synchronously in the picture worker. Avoid screenshot requests during performance runs; a one-frame storage stall can look like a decode/display hitch.
- **References:** [cell recording](../view/cells_rec.c), [screen-record coordination](../record.c), [device screen path](../view/screen.c), [OpenN3Display N3 recording/rendering overview](https://github.com/nitinbngowda/OpenN3Display). The latter is a different analog app and should not be used to attribute OpenOFDM recording cost.

### 7. Optimize OSD composition only if OSD-on/off changes picture CPU

**Potential: low/medium. Effort: low/medium.** MSP OSD parsing is a small data-link stream; drawing is separate. `draw_osd_rows()` scans the OSD grid and draws text/glyphs, and filled/aspect-corrected output may scale OSD-bearing rows through a scratch buffer. This is less likely to dominate than OFDM or IDCT, but can be isolated with the existing picture CPU metric.

- Compare otherwise identical runs with OSD shown and hidden.
- If the difference is material, cache rendered glyph masks or a rasterized overlay and update changed cells/rows, rather than repeating text/rim composition for unchanged content every picture.
- Keep the OSD off the radio/decoder critical path; status logging is already rate-limited and should stay out of per-symbol/per-sample loops.
- **References:** [viewer OSD/picture path](../view/view.c), [picture-row scheduling](../view/picstream.h), [OpenN3Display N3 HUD/renderer](https://github.com/nitinbngowda/OpenN3Display/blob/main/device/analog-sdr/n3_analog_disp.c) for platform context only.

### 8. Separate software scaling, C2D, and screen timing costs

**Potential: conditional.**

- `upscale.c` has an AArch64 NEON path. Do not replace it without measuring.
- C2D can move scaling work to the display hardware, but `c2d_strip()` cleans source cache lines and waits for each strip's compositor result. The code already logs average/max strip time and failures; use it only if those timings beat software scaling without adding unacceptable panel latency.
- Early/direct row display calls `screen_rows()` as rows are written, which cleans the row's cache lines so the panel can see it. This trades more per-row cache work for earlier presentation. Compare direct/early rendering on and off using row time, `sync`, `push`, `flip`, and screen dropped-frame counts.
- `screen_push()` synchronizes and queues a buffer rather than explicitly copying the whole image in the viewer. The five-buffer pool tracks shown, dropped, and flipped buffers. The display drop count is maintained internally by `screen.c`, but is not currently included in the periodic viewer line; expose it when investigating panel-side loss. If decoded frames are healthy but panel flips/repeats are not, investigate presentation timing rather than adding receiver work to the DSP.
- **References:** [screen buffer and drop accounting](../view/screen.c), [C2D path](../view/c2d.c), [software scaler](../view/upscale.c), [OpenN3Display renderer measurements and N3 display path](https://github.com/nitinbngowda/OpenN3Display). Its numbers describe a separate analog renderer, so measure this pipeline directly.

## Measurement and acceptance criteria

Use the existing instrumentation before changing algorithms. A useful steady-state run should include the same N3 channel/mode and recording/display settings, with one variable changed at a time.

| Pipeline point | Existing evidence |
|---|---|
| Radio/hook | `usb/2s`, `ovr`, `rlost`, `qdrop`, `cyc`, `ucyc`, `cpcyc`, `lag`, `feq`, antenna/gain/clip fields |
| FE27 data handoff | `dsp-live` total cycles/sample and buckets for USB, DSP waits, cache copies, read/pack/DC; sub-buckets for DSP writes, whole-cache invalidate, level, antenna weights, and remaining setup |
| Host signal processing | `decoder load: track/rot/eq/fit/track waits`; frontend block/unpack costs; queue drops and lag |
| Picture decode / display | `pic/2s` CPU/tail/push/row/sync/flip; C2D average/max/failure; shown/repeated picture counts; `screen.c` also tracks dropped buffers internally, but the count is not in the periodic viewer line |
| Whole-device contention | `cpu_account.h` reports per-core user/kernel/IRQ/softirq, OpenOFDM threads, busiest other threads and IRQs every four seconds |
| Cell recording | On stop: lost pictures, longest write, pack time per picture, and writer CPU time per picture |

An offload is a win only when **total host CPU time falls after including cache maintenance, copies/packing, polling/waits, and USB work**. Keep the change only if the corresponding CPU/load counters improve and it does not increase ring loss, decoder queue drops, DSP slot waits/timeouts, or displayed repeats. A lower DSP cycle count alone is not sufficient.

## Suggested order

1. Capture the existing counters and confirm which receive engine/FE27 mode is actually active.
2. Measure FE27 cache invalidation and CPU slot packing; try compact DSP output before pursuing more elaborate DSP ports.
3. If FE27 handoff is already cheap, move MRC statistics into the existing DSP input pass.
4. Use per-stage CPU accounting to decide whether the next major effort belongs in host OFDM equalization, NV12 decode, recording, or presentation.
5. Validate any change with host replay/pixel QA and focused tests, then a RAM-only N3 bench run with the relevant counters. Do not use a flight test to tune performance.

## References

- [N3 TODO and current bottleneck notes](N3-TODO.md)
- [N3 DSP migration notes](N3-DSP-MIGRATION.md)
- [Technical architecture and diagnostics](TECHNICAL.md)
- [Testing guidance](TESTING.md)
- [OpenN3Display](https://github.com/nitinbngowda/OpenN3Display) — N3 analog receiver, AP/CP hooks, display and recording research; firmware `01.00.0900`, not a drop-in for this target.
- [E420Z CEVA-X assembler/disassembler/toolkit](https://github.com/E420Z/Dji-N3-ceva-x-dsp-sdk-asm-dsm) — DSP ISA, vector, DMA and simulator references; does not provide a loader.
- [OpenDJI DSP findings](https://github.com/LAP87/OpenDJI/tree/main/findings/dsp) — CEVA-X memory, DMA and tooling notes, including the reference setup's loader limitation.
- [TamairNV/analog-n3](https://github.com/TamairNV/analog-n3/tree/n3-port) — N3 analog receiver/CP-loop and weak-signal research; algorithmically distinct from OFDM.
- [TamairNV/analog-n3 CEVA loader and hello example](https://github.com/TamairNV/analog-n3/tree/n3-port/sdr/dsp) — Stage-0/Stage-1 boot example, CEVA vector/DMA proof, and host/DSP interface. Useful to shorten loader research; not proof of OFDM support or compatibility with this project's target firmware.
