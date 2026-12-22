# N3: moving the receiver onto the radio chip (DSP engine migration plan)

Written 2026-12-21. Companion to [N3-TODO.md](N3-TODO.md) (items 2, 4, 10, 11, 12, 13). This is the history of the work, oldest first. State on 2026-12-22: the 4-antenna engine with our own L1C gives a picture as a test (`test.txt s2_live=1`); see N3-TODO items 13 to 22.

## 1. Goal and non-goals

**Goal.** Free the goggles' main CPU by running the OFDM front end (FFT, pilot tracking, combining, slicing) on the radio chip's AP and CEVA-XC DSP, as upstream's *DSP* and *DSP 4 antennas* engines do on the Goggles 3. The main CPU would then do only framing, the OSD and the picture. E3T stays the default and the fallback.

**Why.** On the N3 all four cores sit at 98-99 %: `oo_eq` 91-98 %, tracker 57-68 %, rot about 22 %, picture about 57 % (N3-TODO item 12). The result is queue drops, lag, noise at 2 m and recording stutter.

**Non-goals.** Flashing anything (everything loads into RAM; a restart undoes it), narrowband, transmit.

**Both goggles keep working.** Every change is chosen by the contract macros (`TG_TUNE_LAYOUT`, `TG_CAPS_S2`), never by hand. After each change the Goggles 3 images must be byte for byte what they were.

## 2. What the engine is, and what it needs from the radio

- It replaces DJI's `ap.img`, `cp.img` and `dsp.img` in RAM with our `ap_ofdm`, `cp_ofdm`, `dsp_boot` and `dsp_rpc` (`dsp_rpc4` for four antennas). DJI's L1C stays and is driven over IPC channel 19 (AMT messages 0x01 and 0x12). Cells go to the host over the engine's own USB 3 device, 1209:5332 (`view/s2_radio.c`, `view/ofdm_rx_dsp.c`).
- State in the tree: the merge `5f238d3` brought in upstream's `hook/s2/*`, `hook/ap_ofdm.c`, `hook/cp_ofdm.c`, `ant4/`, `dsp/`, the `ap_ofdm4*` and `cp_ofdm4*` images and `dsp_rpc4.bin`. The older-code blocker of N3-TODO item 13 is gone. `contract.json` still says `s2: 0` for zv300, so `view.c` picks E3T there.
- **What it needs from the N3's L1C (01.00.0900).** Fixed addresses, taken from the Goggles 3's firmware. Counts of hex constants: `s2_l1c_amt.h` 106, `ap_ofdm.c` 136, `s2_hw.h` 63, `cp_ofdm.c` 45, `view/load.c` 37, `s2_dsp.h` 35, `s2_ipc.h` 18. The SoC ones (`s2_hw.h`, `s2_dsp.h`, `s2_ipc.h`: DWC3, mailbox, DSP power and clock) are probably the same, the chip being the same. The L1C ones (`s2_l1c_amt.h`, parts of `ap_ofdm.c` and `load.c`) are firmware-specific and must be found again.
- **The sample rate.** The G3 S2 engine expects 27.000 MS/s at its demodulator input. The N3's combined L1C rate-word + NCO trial produced an off-channel stream refusal and a later tune mismatch; it did not isolate whether the rate patch alone is unsupported. The current N3 FE27 path converts 30.72 MS/s to 27 MS/s on the DSP, but that is not yet integrated with the standalone S2 engine.

## 3. Phases

Every phase is RAM only, answers one question, and has a gate: if the gate fails, stop and report. The user approves each build.

**P0. Decide whether to start.** Read the `cpu` lines of the CPU-account build on the N3 (item 12). If the host can be freed by cheaper means (moving interrupts or DJI's real-time threads, a lighter equalizer step, a cheaper stretch), the engine is not started. The engine would remove eq, tracker and rot (about three cores' worth); the picture (about 57 %) stays.

**P1. Survey, read-only.** Extend the dump code of `radio_n3_filter` (`view/radio.c`; `OPENOFDM/l1c_itcm_71000000.bin` is already on the SD card) to also save L1C DTCM from 0x71200000, the ITCM above 0x7104ffff, the IPC table at 0x61000000 and the shared-RAM header areas. No writes; each step is logged before it is tried (one ITCM read lost the hook once, 2026-12-20 15:18). *Gate:* the dumps are on the SD card.

**P2. Address table.** A tool, `tools/n3_s2_survey.py`, finds each L1C-specific constant's counterpart in the N3 dump by structure, not by number: the literal-pool words around it, the IPC channel table rows, the role of the variable (gain override bit, per-antenna AMT gain base, link state, role index), as the filter search does with the 61440000 / 30720000 / 15360000 triple. Output `hook/s2/s2_l1c_addr_n3.h`: addresses and a hit count per entry (found once, ambiguous, not found). No DJI bytes go into the repository. *Gate:* every L1C-specific address found exactly once, or a named list of what is missing. Without a Goggles 3 L1C to compare with, the search relies on the code around each constant; say so in the result.

**P3. Gate the headers.** Choose the L1C addresses per model with `TG_TUNE_LAYOUT == 2`. An N3 entry not yet found is `S2_UNKNOWN` and stops the build or the start. *Gate:* the Goggles 3 images (`ap_ofdm*.bin`, `cp_ofdm*.bin`, `l1c_ofdm*.bin`, `dsp_*.bin`) compare equal (`cmp`) to the ones before the change, and `tg dev check --target=g3` shows 0 errors.

**P4. Boot chain, no contact with L1C.** On the N3 load only `ap_ofdm` and `cp_ofdm` through the same LK path that loads our hook (`view/load.c`, the `TG_TUNE_LAYOUT == 2` branch near line 389), and do not tune. *Gate:* the USB device 1209:5332 enumerates, log lines come back, a restart brings the goggles back to stock.

**P5. DSP boot.** `dsp_boot.bin` and `dsp_rpc.bin`: boot the CEVA-XC, one RPC ping, kernel timing (`ap_avg`). *Gate:* the mailbox magic answers and the timings match the Goggles 3's.

**P6. Tune over IPC.** AMT messages 0x01 and 0x12 at 5880 MHz (R7, wideband). *Gate:* L1C answers, the RXDFE ring fills, the spectrum matches the one E3T shows.

**P7. The 27 MS/s question (the main risk).** Cheapest first, each on its own:
1. After a normal tune at 30.72 MS/s, test changing the RXDFE rate from the AP (`hook/s2/s2_rxdfe.h`) separately from the NCO patch. The earlier test changed both before tuning and only established an off-channel failure.
2. The L1C-lite path (`hook/l1c_ofdm.c`, `hook/l1c/*`): our own AFE, PLL and RXDFE bring-up targeting a 27.000 MS/s ring. Larger: its RFIC sequences are the Goggles 3's and must be checked against the N3's.
3. Keep 30.72 and resample 225/256 on the chip: a polyphase kernel in `dsp/dsp_ofdm_kernels.py` (assembler, simulator and tests exist in `dsp/`). It costs DSP and AP time, and the AP is the tight part already.

*Gate:* a 1024-point grid at 26.37 kHz with pilots found, or, on route 3, the kernel's measured time per 32-symbol chunk below the chunk's own duration.

**P8. One antenna, then two.** The `s2` demodulator: lock, EVM, and a picture next to E3T from the same transmitter. *Gate:* a picture with no freeze for 10 minutes, and EVM within about 1 dB of E3T on one antenna.

**P9. Four antennas.** The `ant4` firmware (upstream's branch, unfinished, README in `ant4/`). It needs N3 per-antenna calibration and weights. No antenna is named, biased or excluded (N3-TODO items 2 and 11): the combination judges each by what it measures. *Gate:* combined EVM at least as good as E3T's four-antenna runs (-14 to -22 dB), no queue drops, `ap_ovr=0`.

**P10. Integration.** `s2: 1` for zv300 in `contract.json` (and its comment), `view.c` no longer forces E3T on the N3, the engine list shows what each model has (limits in AGENTS.md: at most 12 options in an enum, 32 settings, `mod.json` at most 12288 bytes; run `python3 tools/test/test_manifest_size.py`), then `SETTINGS.md` and `TECHNICAL.md`. E3T stays the default.

## 4. Rules for every phase

- RAM only. Never flash the goggles or the radio's flash. Every phase can be left by a restart.
- Bench tests only, VTX at a power and channel legal where the user is. Never fly with the mod.
- One test, one question. No blind builds; the user approves each build.
- After every header change: Goggles 3 images compared byte for byte, `tg dev check` for both `--target=n3` and `--target=g3`.

## 5. Risks

- P7 can fail on all three routes. Then the work stops at P6 and the engine is not worth doing on the N3.
- The address search can leave entries ambiguous. Those need a probe through the hook (read the candidate, see if it behaves like the variable), which is slow.
- Upstream's four-antenna engine is unfinished, and its two-antenna engine loses the picture earlier on a weak signal (simulated), which goes against the range goal. P9 decides whether it beats the current E3T combine.
- Estimate: P1 to P4 days; P5 and P6 days to a week; P7 open-ended; P8 to P10 weeks. Many RAM tests, no flashes.

## 6. Smallest useful next step

P0 and P1, both read-only: read the `cpu` lines, and add the dumps.

## 7. Progress log (newest last)

**2026-12-21, P1 done (dumps), P2 begun.**

- Dumps taken by `n3_dump_region` (`view/radio.c`, once, after the filter search; a `.try` marker file protects against a hang, a partial copy stays as `.part`). On the SD card in `OPENOFDM/`: `l1c_itcm_71000000.bin` (320 KiB, code), `l1c_dtcm_71200000.bin` (576 KiB, data memory, 14 % non-zero, taken before any tune), `l1c_shram_73000000.bin` (432 KiB, shared-RAM L1C segment). All three read without a fault. They are DJI firmware: never commit them or post them.
- **Code is the same family.** The four ITCM patch sites are found once each by byte signature, shifted by -0x3c0 to -0x424 (lpf `0x7101259c`, three more at about `0x7101528c`/`0x710153f8`/`0x710155f4`, band4 word at `0x71047e3c`). `arm-none-eabi-objdump -D -b binary -marm -Mforce-thumb --adjust-vma=0x71000000` disassembles the ITCM cleanly.
- **Data addresses cannot be found by value.** None of the 16 Goggles 3 data variables occurs as an address literal in the ITCM or the shared RAM. The code reaches its data through struct base pointers (`ldrh r2,[r1,#600]`). 52 aligned pointer literals into `0x2000xxxx` exist; none matches a Goggles 3 variable by a common shift.
- **Hints that the data addresses are unchanged** (N3 dump, before the tune): `0x71202780` (DUMP_BASE_PTR) holds a table of buffer pointers (`5201b000 5201c000 5201d800 …`); `0x71286028` (ROLE_BASE) holds small structured values; `0x712035d4` (RX_GAIN_CTL) a `00 01 00 00` pattern every 16 bytes. The others read zero, which proves nothing (not tuned yet). The code shift does not carry over to data (the band4 word moved by +0xdb8).
- **No Goggles 3 dump is available** (and none is allowed in the repository), so a code-reference comparison is not possible.
- **Next test (built, not yet run): the live probe.** `radio_n3_probe` (`view/radio.c`), called in `view.c` right after the tune and before the stream starts, on the N3 only, logs `radio: probe 0.0s: <name> <addr>: <words>` for 15 spots, and again after 1.5 s (`probe 1.5s`). Read only, not while streaming. **How to read it:** the engine's addresses are the same on the N3 if `amt_gain` follows the gain set (int16 per antenna), `link0` shows a link mode (+0x0e), `rf_ticks` changes between 0.0 s and 1.5 s, `role` holds antenna roles and `rx_gain_ctl`/`rx_gain_val` look sane. All zeros or noise everywhere: the data layout differs, and the survey needs real reverse engineering of the N3 code (P2 by hand) or a Goggles 3 dump.
- If the probe says yes: P3 (gate the headers per model), then the staged P4 to P6 build (boot, DSP ping, tune over IPC) as one build that stops at the first failed gate. If it says no: stop, or reverse the N3 code by hand.

**2026-12-21 (later), live probe and post-tune dump: result.**

- The probe (`radio_n3_probe`, after the tune, read only) ran without any harm: tune and stream came up as before. A second copy of the data memory, taken tuned and idle, is `OPENOFDM/l1c_dtcm_tuned_71200000.bin` (576 KiB; DJI firmware, never commit or post it). `l1c_dtcm_71200000.bin` is the one from before the tune.
- **At the Goggles 3's address, same content, unchanged by the tune** (static tables): `dump_base_ptr 0x71202780` (buffer pointers `5201b000 5201c000 5200d800 5200e800`), `coef_b 0x71200824` (the 72-byte AGC table, values like `05a8 0e70 0b8e 0764 0a58`), `role 0x71286028` (small structured values).
- **Empty before and after the tune** at the Goggles 3's address (the 4 KiB pages `0x48`, `0x79`, `0xe` are wholly zero): `rf_cur_nf`, `rf_ticks`, `rf_mode_blk`, `link0`, `amt_gain`, `amt_gain_en`, `coef_a`, `rx_gain_val`. The AMT-only ones (`link0`, `amt_gain`) may be idle simply because the AMT engine does not run on the N3; `rf_cur_nf` and `rf_ticks` should be alive after a tune, so those two very probably live elsewhere on the N3.
- **Changed by the tune: 13,288 words.** One structure identified by meaning: a table of 44-byte entries from `0x71218280`; the halfword at +0x16 of the first entry was `0x098f` (5633.5 MHz) before and is `0x0a86` (5880 MHz, nf = f - 3186.5) after the tune. This is the N3's own tuned-frequency state, not the Goggles 3's `rf_cur_nf` address. Other changed clusters (`0x712000f0..0x71200150`, `0x71201bd8..0x71201f38`, `0x71202c28`, `0x712077a0..`) look like per-band gain/threshold tables and counters, not yet identified.
- **Conclusion.** The Goggles 3's data table cannot be copied to the N3: the static tables match, the live RF and link state does not. Each of about 6 to 8 variables must be found by meaning (before/after diffs, known values such as the frequency number, the gain we set, the antenna count), then confirmed by a live read. Method works, needs no Goggles 3. Cost is high, and P6 (tune over IPC with AMT messages) and P7 (27 MS/s) are still ahead and untested.
- **Status: parked here.** Nothing of the engine is ported. Reopen with: (1) a gain sweep (set gain, tuned dump, diff) to find `rx_gain_val` / the live gain; (2) a dump with the stream running (needs care: reads share the bulk endpoint with the stream), to find `rf_ticks`; (3) the sources of the changed clusters above. Before any of it, the distance test of the agc build (about 1 m, 5 m, 10 m) decides whether the main CPU is the limit that the engine would remove.
- Code added for this work, all N3 only and read only: `n3_dump_region`, `radio_n3_probe` (`view/radio.c`, `view/radio.h`), the call after the tune in `view/view.c`. Remove the probe and the extra dumps before a release; they cost about 3 s at every channel open.

### 7.1 Outside findings (read 2026-12-21, not copied into the repo)

Source: `zoladkow/tinkerglass-mod-analog-n3-bz`, `findings/sdr/rxdfe-and-iq-streaming.md`, `sparrow2-firmware-map.md`, `radio-control-and-telemetry.md` (read in a clone, not vendored; the notes are their authors' work and the repo is GPL-3.0, so cite it and do not paste their text into ours). Their live N3 (fw 0900) and Goggles 3 (fw 1400) work was done with a USB probe, not with our mod.

- **Corrected 2026-12-22:** an earlier line here gave `L1C_DUMP_BASE_PTR 0x71202780`, `L1C_RXDFE_DUMP_CTL 0x71203634` and `L1C_RF_CUR_NF 0x71248f7c` as confirmed for the N3. Those are the Goggles 3's. The N3's are `0x71201ddc`, `0x71202e64` and `0x71238dac` (`contract.json`, zv300). The word at `0x71202780` on the N3 is the end of a sequencer-RAM pointer table, so the matching content noted above proves nothing. The port in [N3-L1C-MAP.md](N3-L1C-MAP.md) replaces DJI's L1C and needs none of the three.
- **N3 live RX rings:** RXDFE2 and RXDFE3 descriptor rings at `0x71213680` and `0x71214a80` (32 x 160 B). Our post-tune dump holds an identical record at both, so their N3 addresses agree with our dump.
- **Link context `g_link_ctx` at `0x71252a18`, stride `0x4a80`:**
  - `+0x904` (`0x7125331c`) `bw_cfg`: `0x00040402` (10 MHz) or `0x00050402` (20 MHz). Our tuned dump still reads `0x00040402` while we stream 30.72 MS/s, so this is the scan configuration, not the stream rate.
  - `+0x90c` (`0x71253324`) `scan_freq_0`: **the tuned frequency.** Before the tune `0x098f`, after `0x0a86` (5880 MHz). `scan_freq_1` (`0x71253328`) shows the same pair. This is the same value we found by meaning at `0x71218280`, now named.
  - Per-antenna gain bytes at `+0x11..+0x18` (candidate for manual AGC): zero in our dump.
- **The nominal bandwidth table** (`l1c_bllk @ 0x47670`) lists 3.84, 7.68, 15.36, 30.72, 61.44 and 122.88 MSPS, but not 27. This alone does not rule out an RXDFE fractional-rate setting: the N3 rate-word patch was intended to make L1C compute a 27 MS/s step, but the only device trial also changed the NCO and failed off-channel. Rate-only support remains unverified. The G3 engine gets 27 MS/s through its CP polyphase from a 30.72 MS/s ring; the N3 FE27 path separately performs 30.72-to-27 resampling on the DSP.
- **Radio firmware versions:** the L1C image (BLLK) is byte-identical across N3 releases 0100, 0200 and 0900; it changed from 1000 on. So the N3 L1C we dumped (0900) is an old build. The Goggles 3 1600 that our engine targets is newer. Any address reused from the 1600 image is an assumption about a later build. This is a reason to expect differences.
- **Not in the notes:** no N3 27 MS/s rate, no N3 link-state (`link0`) values, no N3 AMT gain values, no CEVA boot on the N3. The N3 analog repo's DSP work (`sdr/dsp/`) boots its own small image (`s2_dsp_fm.bin`) and runs an FM demodulator on the DSP, which is a different job from our OFDM engine.

**Net for the plan:** the data addresses we need are partly confirmed (frequency, RXDFE rings); the N3 L1C 27 MS/s rate/NCO path is unresolved, not proven unsupported. The N3's L1C build is older than the one our engine targets. P7 stays a main risk; the existing FE27 DSP path proves 30.72-to-27 processing on N3, but not the standalone S2 input/control path.

### 7.2 The DSP side, explored offline (2026-12-21)

**Correction to the earlier wall.** The outside notes say the DSP cannot be loaded with our own code (no toolchain, signed images, LK cannot read the DSP's image). That is not our situation. The G3 engine does not use DJI's `dsp.img`; it boots our own clean-room image:
- `assets/dsp_boot.bin` (576 B) and `assets/dsp_rpc.bin` (50,976 B) are built only from `dsp/build_dsp.py`, `dsp/ceva_asm.py` (assembler and disassembler for the CEVA-XC ISA), `dsp/ceva_sim.py` (simulator), `dsp/dsp_kernels.py` and `dsp/dsp_ofdm_kernels.py`. No DJI bytes. `python dsp/build_dsp.py --check` reports "Verified reproducible clean-room DSP images" on this machine (2026-12-21).
- Kernel self-tests (simulated) pass, e.g. the 1024-point FFT for two antennas at SQNR 46.4 dB and the NCO mix at 57.5 dB.
- The RPC: the image is staged at `0x73340000` (bootstrap) and `0x73200000` (container). AP sets `DSP_BOOT_VEC` (`0x500d0004`) = `0x73340000`, releases the resets (`0x50013090/94` = 3), clears the stall (`0x500d0008` = 0) and kicks (`0x500d000c` = `0x20`). The DSP runs from PMEM `0x2d0`, writes `S2RP` at DMEM `0x100` (AP `0x72000100`) when ready, then serves ops: FFT 64 to 2048, conj, ifft1024, power, vavg, cmul_conj, DDMA in/out, deint, cp_prod, vadd16 and the two-antenna de-interleave.
- The SoC addresses in that sequence (`0x500d...`, `0x5001...`, `0x73340000`, `0x72000100`) are in `hook/s2/s2_dsp.h`, `s2_dsp_rpc.h`, `s2_hw.h`. The chip is the same family, so they are probably the same on the N3 (N3-TODO item 13 says "carries over"). Not tested on the N3.

**What this means.** The DSP needs no L1C addresses at all. Its only dependencies on the radio are the sample input (the ring from L1C and the 27 MS/s rate, P7) and the IPC from L1C. So the 160 fixed addresses in the N3-TODO are mostly the AP and CP side, and the DSP side is cheaper than the plan assumed. The remaining unknowns are:
1. Whether the SoC boot sequence works on the N3 (P4/P5). This can be tested with no tune and no L1C writes: stage the bootstrap, kick it, look for `S2RP` at `0x72000100`. A failure would show the N3 boot differs from the G3 one.
2. The 27 MS/s input (P7), which is still the real blocker.

**Outside evidence on the same question.** The analog N3 repo (`zoladkow/tinkerglass-mod-analog-n3-bz`) has `sdr/dsp/stage0_loader.s`, `stage1_hello.s` (a "live CEVA-X hello-world") and `s2_dsp_fm.s` (an FM kernel), so someone wrote a DSP boot for the N3. Its notes do not record a live run of those files, so treat the N3 DSP boot as written but not shown to work.

**Proposed next test (not built yet).** P4/P5 on the N3 with no tune: stage the clean-room bootstrap and RPC, kick the DSP, read `0x72000100` for `S2RP` and log the result. It uses the SoC addresses, touches no L1C, and is RAM only. It needs a build and your run. The radio may need a restart if the DSP hangs.

### 7.3 N3 DSP status (2026-12-21)

- The user reports that the N3 DSP is tested and working.
- **Not yet verified from the logs.** `I:\OPENOFDM\open_ofdm.log` (the latest session), `open_ofdm - Copy.log` and `open_ofdm - Copy (2).log` contain no DSP or `S2RP` lines. So the test was either run on a build without the log lines, or its log is somewhere else. Before this status is relied on, the log of that run should be read: the `S2RP` ready word at `0x72000100`, the `dsp_boot`/`dsp_rpc` load lines, and the RPC ping timings.
- What "working" needs to mean for the plan (P4 to P5): the ready word answers, one RPC ping returns, and the timings match the Goggles 3's. It does not yet mean the 27 MS/s input (P7) or the picture (P8).
- **The test already exists, so no new build was made.** `open_ofdm_view dsp-test` (`view/view.c`, `run_dsp_test`; documented in `docs/TECHNICAL.md`, "Live Goggles 3 silicon check") loads the clean-room `dsp_boot.bin` and `dsp_rpc.bin`, runs OP_NOOP and OP_FFT1024 on a tone at bin 37, and prints one line: `dsp-test: boot=…us noop=…us fft1024=…us peak_bin=37/37 sfdr=…dB PASS|FAIL`. It needs no tune and writes no L1C memory. The pass rule is peak bin = 37 and SFDR of at least 65 dB. Its output goes to the mod's stderr from that command, not to `open_ofdm.log`, so the line must be copied from the terminal or the adb session.
- To count the N3 DSP as verified, the `dsp-test` line from the N3 run is the evidence to keep in this doc.
- **Test from the zip, no shell.** `view/view.c` has a `dsp_test=1` key for `OPENOFDM/test.txt`. When the view starts, it runs the DSP test once and writes the `dsp-test:` line to `OPENOFDM/open_ofdm.log`. The zip is `tinkerglass-n3/out/tinkerglass-mod-zv300.zip`. Then the log is read from the card, as with the other tests. Run it on a goggles only with the user's go-ahead (not yet run).
- **First zip run (2026-12-21, log read):** the `dsp_test=1` key was read, but the test did not run: `radio: cannot read DSP images` for `/vendor/tinkerglass/current/mods/open_ofdm/assets/dsp_*.bin`. The paths were built from the `/vendor` root, while the mod was running from `/data/tinkerglass/current`. Fixed: the DSP image paths now come from the folder of the hook image the mod loads. Rebuilt zv300 zip (11:28). Not yet run.
- **Second zip run (log read):** the test loaded the hook, then failed with no output. `run_dsp_test` returned silently on its failure paths. `R.running` is set only by `radio_start`, which runs later, so "already running" was unlikely. Added a printed reason to the open, hook-load and DSP-load failures. Rebuilt zv300 zip (11:36). Not yet run.

### 7.4 Result: the N3 clean-room DSP boot fails (2026-12-21). Corrected in 7.5: this was not a DSP test

> **Correction (7.5).** The N3 hook had no DSP commands. `contract.json` has `caps.s2.zv300 = 0`, and `hook/hook.c` built `CMD_DSP_STAGE` and `CMD_DSP_CTL` only under `#if TG_CAPS_S2`. The hook answered the first staging chunk with `0xdead0001`, and `dsp_stage_buf` returned without a message. The DSP was never staged, reset or asked. The text below is kept as it was written.


- The `dsp-test` run from the zip (`dsp_test=1`, log read at 12:11) loaded the hook, opened the radio, found both DSP images on the mod's folder, and then failed in `radio_dsp_load` with no further message. The E3T picture ran normally afterwards; the DSP never replaced anything.
- The failing step is not known. Either the staging write of the two images to the radio's shared memory (`0x73340000`, `0x73350000`) or the boot request. Both return silently. Adding a message there was not done.
- An earlier note in this doc said "tested and working". That was user-reported and was not supported by the logs; it is withdrawn.
- **Status: parked.** The N3 DSP boot does not work with the current code. Whether that is a small fix (staging layout on the N3) or a real difference is unknown. Even if the boot works, P7 (27 MS/s input) and the L1C addresses remain open, so the engine stays off for the N3.

**Cleanup (2026-12-21).** The temporary code is removed from the source: the L1C data and shared-RAM dumps (`n3_dump_region`), the live probe (`radio_n3_probe`, its call after the tune), and the `dsp_test=` key in `test.txt`. The committed ITCM copy in `view/radio.c` stays. The `dsp-test` command stays, with the reason printed on each failure. The uncommitted changes that remain are the N3 antenna and gain-control fixes in `view/view.c`, the merge work in `hook/hook.c` and `hook/cp_hook.c`, and this doc. Nothing is committed or pushed. A copy of the patch from before the cleanup is kept outside the repo (`%TEMP%\cleanup-backup\uncommitted-before-cleanup.patch`).

### 7.5 Why 7.4 failed, and how the N3 boots a DSP image (2026-12-21)

**The cause of 7.4.** The N3 hook was built without the DSP commands (see the correction in 7.4). `caps.s2` stays 0 for the N3, because it also gates the Goggles 3's on-chip engines (`view/load.c`, `view/view.c`). Now the DSP commands are built for the N3 too: `#if TG_CAPS_S2 || PK_N3` in `hook/hook.c`.

**How the N3 resets its DSP** (from tinkerglass-mod-analog-n3-bz, `sdr/s2_sdr_daemon.c` `dsp_boot_load` and `sdr/s2_dsp_offload.h`, GPL-3.0-or-later, TamairNV):
- On the N3 the DSP's boot vector, stall and reset-release registers (`0x500d0004/08/0c`, `0x50013090/94`) are written from the L1C core. Their notes call them L1C-private. Our Goggles 3 path writes them, and the PMU clock at `0x40004000`, from the main radio core.
- A 26-word Thumb-2 trampoline goes in L1C2 RAM at `0x73068080`. The `bl` at `0x73029ebc` in L1C2's search (stock `0xfcfdf028`, `bl 0x730528ba`), which runs about every 1 ms, is changed to `bl 0x73068080` (`0xf8e0f03e`). The trampoline always tail-calls the stock target, so the search is unchanged.
- The main core writes the boot address to `0x7124fff4`. On its next call the trampoline sets the vector, stalls the DSP, releases both resets, unstalls it, kicks it with `0x20`, then clears the trigger. It counts its calls at `0x7124fff8` and its boots at `0x7124fffc`. It does not touch the clock: stock already runs the DSP.
- Their image is staged at `0x733b7000` (loader) and `0x733b7400` (up to 27 KiB), placed around their own ring. Ours is staged at `0x73340000` and `0x73350000`, inside our ring's area, which is stopped during the test. So the same `dsp_boot.bin` and `dsp_rpc.bin` as on the Goggles 3 are used, unchanged. Our image's DSP memory (DMEM below `0x2c000`, stack `0x7effc`) is clear of the live RXDFE area `0x40000..0x5c200`.
- Their README calls the DSP offload experimental and off by default. There is no documented live success.

**What is built now** (`hook/n3_dsp_boot.h`, `dsp_boot_n3` in `hook/hook.c`, `radio_dsp_load` in `view/radio.c`):
- The view stages both images, then reads the first 64 bytes of each back. A difference is printed as `radio: DSP loader|image at 0x… changed after staging`.
- **Try 1, through L1C.** The hook checks that the word at `0x73029ebc` is the stock or the patched `bl`. If it is not, it prints `not firmware 01.00.0900` and touches nothing else. Otherwise it writes the trampoline, patches the `bl`, writes the trigger, and waits up to 300 ms for the ready word `S2RP`. It always puts the stock `bl` back and clears the trigger.
- **Try 2, from the main core**, only if try 1 got no answer: the Goggles 3's sequence without the clock setup. It may hang the radio; a goggles restart undoes it.
- Each try prints one line: `radio: N3 DSP boot through L1C|from the main core: running|no answer, L1C calls N, resets N, magic …, status …, … cycles`.
- `DSP_CTL_HALT` on the N3 only clears the ready word. The main core writes no reset registers.
- The Goggles 3 hook is unchanged (`dsp_boot_clean`, three tries).

**Reading the result** (`dsp_test=1` in `OPENOFDM/test.txt`, then `OPENOFDM/open_ofdm.log`):

| Log | Meaning | Next |
|---|---|---|
| `dsp-test: … PASS` | our DSP image boots and runs an FFT on the N3 | P5: move one measured E3T stage onto the DSP |
| L1C calls 0 | the hooked L1C2 call does not run in this state | another hook site in L1C |
| calls > 0, resets 1, no answer | the DSP was reset but did not run our loader | stage at their `0x733b7000`; read the DSP's breadcrumbs |
| `changed after staging` | something writes into our staging area | move staging to `0x733b7000` |
| `DSP staging refused … st=0xdead0001` | the hook still has no DSP commands | build problem |

**Other notes from this round.**
- USB pool probe (Goggles 3 layout of the USB buffer pool): on the N3, the root `0x61021bb8` is readable, but the word after the nodes is `0x610149c4` and node 0 is `0xffffffff`. The Goggles 3's layout is not there. The probe was reverted.
- E420Z's CEVA-XC SDK (`Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm`): PDMA control registers at `cpm` `0x08/0x0c/0x10`, DDMA at `0x1c/0x20/0x24`, bit 29 = busy. Our loader already follows them. The SDK has no N3 boot sequence; the boot sequence above is from the N3 analog repo.

**Result (2026-12-21 13:24, first run, VTX off, log read):** PASS.
- `radio: N3 DSP boot through L1C: running, L1C calls 1, resets 1, magic 0x53325250, status 0x00000000, 315992 cycles`
- `dsp-test: boot=506.4us noop=0.45us fft1024=3.46us peak_bin=37/37 sfdr=67.8dB PASS`
- Try 1 (L1C) worked on its first call. Try 2 (main core) was not needed. Staging read back unchanged.
- The same images as the Goggles 3, unchanged. The FFT1024 time (3.46 us) is close to the simulator's.
- Afterwards the hook loaded again and streamed four antennas normally (`usb/2s=6042 ovr=0 rlost=0`; no lock, as the VTX was off).
- So P4 and P5 (boot and RPC) are done on the N3. Next: move one measured E3T stage onto the DSP (P6). The 27 MS/s input (P7) is still open.

### 7.6 Phase A: our DSP during an E3T stream (`dsp_live=1`, 2026-12-21, PASS)

The plan for the N3 is to use the DSP as a front end inside E3T (combine, then resample to 27 MS/s off the main CPU), not the Goggles 3's full DSP engine. Before writing a kernel, three things must be known:

1. Does E3T still stream and lock when **our** DSP image runs instead of the stock one?
2. How fast can the DSP copy from the sample ring (DDMA)? Four antennas at 30.72 MS/s, 8 bytes a sample, need 246 MB/s.
3. Does the DSP see live samples?

**How (view only; the hook is unchanged).** With `dsp_live=1` in `test.txt`, the dsp-test runs as in 7.5. On a PASS, the radio is not reset, so our DSP stays on, and the stream starts with the same hook. From 5 s into the stream, once a second, `view/radio.c` (`dsp_live_step`) puts one command between two stream requests. The gain change uses the same gap. The commands rotate: NOOP, DDMA_IN of 16 KiB and then of 24 KiB from the ring (`0x732f8000`) into DMEM `0x20000`, then a 64-byte read of what arrived. After each set of four, it logs:

`dsp-live: look N: NOOP .. us, copy 16 KiB .. us, 24 KiB .. us, so X MB/s from the ring (four antennas need 246 MB/s); K of 64 bytes copied not 0, new data`

- The rate is 8 KiB divided by the time difference of the two copies, so the command's round trip cancels.
- Each gap can add a little `rlost` about once a second; read the usual 2 s lines with that in mind.
- If the DSP fails, it logs the status once and stops looking; the stream goes on.
- When the channel is closed, the radio is reset as usual and the stock DSP comes back.

**What it cannot show:** whether a kernel is correct, or the cost of a real combine and resample. That is Phase B, in the simulator first.

**Result (2026-12-21, first run, VTX on R7, log read):** PASS.
- E3T locked and showed video with our DSP instead of the stock one: 720p60, about 100 pictures/2 s, EVM -15.5 to -18.4 dB, `usb/2s` about 6010, `ovr=0`.
- `rlost` stayed at its start-up value (0.04 %) through both looks, so the gaps for the DSP commands lost no samples.
- `dsp-live: look 1: NOOP 0.31 us, copy 16 KiB 8.6 us, 24 KiB 12.7 us, so 1994 MB/s`; look 2: 2133 MB/s. That is about 8 times the 246 MB/s that four antennas need.
- 54 and 57 of 64 bytes not 0, and different on each look: the DSP reads live samples from the ring.
- The main CPU was at 99-100 % on all four cores (`main/resample` 93-101 %), as before. This is the load the DSP front end is meant to take.
- Next: Phase B, the combine and the 30.72 to 27 MS/s resampler as a DSP kernel, in the simulator first.

### 7.7 Phase B: the DSP front end, offline (2026-12-21, simulator PASS)
The DSP does the combine, DC removal, +500 kHz mix and 30.72 to 27 MS/s resample, so the ARM core's `main/resample` thread can go.
- `dsp/fe27_model.py` is the bit-exact model of the DSP's integer path, plus a float copy of `view/ofdm_resample.c` (`python3 dsp/fe27_model.py`).
  - Block: 1536 inputs make 1350 outputs. That is one NCO period and six resampler periods, so all the tables stay fixed.
  - Weights: int16, `W = round(w * 4096)`, where w is the unit-norm MRC weight. At that gain no int8 input can wrap anywhere in the chain; 8192 can wrap.
  - Output: int16 [im:re] at 27 MS/s. In this first version the ARM core rounded it to IQ44 (`IQP_FMT_IQ44_27M`, `IQP_F_NCO_500K`); the level is set through the weights. Since 7.9 the DSP clamps and packs it to IQ66.
  - Result on 4 signals: 42-53 dB from the float copy of today's host path. The IQ44 output is within 0.8 dB of today's IQ44 at 30.72 MS/s, and no value wraps.
- `dsp/fe27_kernels.py` has the CEVA-XC kernels, each checked bit for bit against the model in the strict-timing simulator (`python3 dsp/fe27_kernels.py`):

| Kernel | What | Packets per block | Real time |
|---|---|---|---|
| `sub_fe_combine` | 16 half-vector loads + 2 `vtransdw` per 16 samples, 8 `vmpyxp` | 5731 | 18 % |
| `sub_fe_dcmix` | DC subtract, phasor table `vmpyxp`, block sums for the DC filter | 2179 | 7 % |
| `sub_fe_fir` | 7-tap time-varying FIR, one 15-group period unrolled, 6.7 KB taps; keeps 3 samples of history | 2984 | 10 % |
| whole block (4 blocks of a real 4-antenna signal, DC loop running) | | 10852 | **35 %** (17.4 us of 50 us) |

- The ARM core does the DC filter's scalar step (`M += (sum - M) >> s`, `dc = (M * 43691) >> 26`) from the 32 partial sums the DSP writes. That is 2 multiplies per block.
- FIR output is 16 words per group of 15; the ARM core skips lane 15.
- **Not yet shown on the hardware:**
  - `vlddw` from addresses that are only 4-byte aligned (the FIR's shifted loads) and 8-byte aligned (combine rows). The simulator allows them; the tested FFT may use only aligned ones.
  - Paired loads on both units in one packet.
  - These need one device check (a `dsp_test` case: combine + FIR on a fixed block, compared with the model) before Phase C.
- **Device check (2026-12-21, N3, PASS):** `dsp_test=1` with `assets/dsp_rpc_fe.bin` (= `dsp_rpc.bin` + OP 26) and `assets/fe27_test.bin`:
  `dsp-fe27: op=15.6us (block 50.0us) COMB=0/1536 MIX =0/1536 FIR =0/1440 SUMS=0/32 HIST=0/3 PASS`.
  Every stage is bit-exact with the model on the chip, so the unaligned and paired loads work. The op takes 31 % of a block.
  The stream that followed on our DSP locked as in Phase A (720p60, EVM -17.4 dB, 106 pictures/2 s).
- Next: Phase C (7.8).

### 7.8 Phase C: the DSP front end in the stream (2026-12-21, first goggles run: DMEM reads too slow, fixed offline)

- **DSP, OP 27 `OP_FE27_RUN`** (`dsp/fe27_kernels.py` `emit_rpc_fe27_run`, in `assets/dsp_rpc_fe.bin` only):
  - For each block of 1536 ring records, a DDMA copy (two when the block wraps the ring) into DMEM.
  - Then combine, DC removal, +500 kHz mix and the 30.72→27 FIR, into slot `k % 4`. The DSP sets the slot's flag.
  - It waits while the next slot is still full. It ends when the block count reaches 0.
  - Tables: `assets/fe27_live.bin`. Addresses: `hook/fe27_live.h`, which `build_dsp.py` checks against the Python layout.
- **Simulator** (`verify_fe27_run`, DDMA emulated in `ceva_sim.py`): 7 blocks into 4 slots match the model bit for bit. The run includes a ring wrap inside a block and one late reader, so the DSP has to wait. 17.8 µs of DSP time per 50 µs block.
- **Radio chip** (`hook/fe27_run.h`, N3 only):
  - When the view turns it on (`DSP_CTL_FE27`), a four-antenna stream becomes `IQP_FMT_IQ44_27M` (since 7.9 `IQP_FMT_IQ66_27M`): whole blocks in, 1350 samples per block out.
  - Per frame:
    1. Write the copy descriptors and the weights (`W = w_Q7·64`, so the output is half the AP sum, packed with shift − 1 and rounding).
    2. Start the op without waiting.
    3. While the DSP works: compute the level and the next weights on the AP as before, and send the last frame.
    4. Pack each slot as it arrives and feed its sums into the DC mean.
  - The CP is not used on this path.
  - Any timeout (2 ms per block) turns the front end off and ends the stream. The next stream uses the CP/AP path.
  - The G3 hook is byte-identical. The N3 hook is 23 276 of 24 576 B.
- **View:** after the front-end PASS with `dsp_live=1` (and `dsp_fe` not 0), it writes the tables and turns the front end on.
  - For these frames there is no software mix and no resampler (`sw_off` = 0, rate 27).
  - The dsp-live look also prints the frame count, the longest wait for a block, and failures.
- **First run on the goggles (2026-12-21):** the test PASSED and the front end turned on. The stream was `bw5-27M-dsp4`, but:
  - the AP packer took 112 cycles per sample (12 on the CP/AP path);
  - about 62 % of the ring was lost and nothing locked.
  - Cause: the AP reads DMEM at about 100 cycles a word, which works out to about 147 000 cycles per 50 µs block.
- **Fix (v2 of `fe27_live.bin`):**
  - After each block the DSP copies its slot (5888 B) out with DDMA to SHARERAM at `0x733BC000`. That RAM is quiet, inside the cached MPU region 13, and after the frame buffer.
  - It sets the flag only after the copy has finished. The AP invalidates the copy's cache lines and reads it at cache speed.
  - Two slots now: 16 KiB of that window fits two.
  - DDMA OUT had not run on this chip before. So the AP compares the first copy after each turn-on with the DSP's slot (16 words); a mismatch is failure 6.
  - Simulator: 7 blocks into 2 slots bit-exact, checked from the SHARERAM copies, 17.9 µs per block. The N3 hook is 23 448 B and the G3 hook is byte-identical.

### 7.9 6+6 bits, clamped and packed on the DSP (2026-12-22, goggles PASS)

4+4 bits held the link at about -17 dB EVM. 6+6 bits gives -19 to -22 dB, but packing it on the radio's ARM core was too slow:

| Radio core path (`cyc`, budget 20.3 to 23.1 cycles a sample) | `cyc` | Ring lost |
|---|---|---|
| 4+4 bits, packed by the ARM core | 12.3 | 0 |
| 6+6 bits, saturated by the ARM core, 3 byte stores a pair | 24.0 | about 10 % |
| 6+6 bits, ARM word writer with its carry in registers | 24.8 | 15.3 % |
| **6+6 bits, clamped and packed by the DSP, the ARM core copies words** | **17.0** | **0** |

The cost on the ARM core is about one cycle per instruction in the per-pair loop; fewer stores alone did not help.

- **Clamp** (`fe27_kernels.emit_clamp12`, after the FIR's shift): -32..31 from `vadd16`, `vsub16`, `vand`, `vxor`, `vshiftw` and `vshift` only. The DSP has no saturating 16-bit add that we know of. Each output word is `I6 | Q6 << 6`.
- **Pack** (`emit_sub_fe_pack66`, in place in the slot): scalar `ldw`/`shift`/`or`/`stw`, list-scheduled for the DSP's 5-packet latency. 1350 12-bit samples become 2025 bytes plus 3 zero bytes (507 words). 7.7 µs.
- **The whole block** on the DSP: 31.4 µs of 50 µs in the simulator, op 26.0 µs on the chip.
- **ARM core** (`hook/fe27_run.h` `fe27_words_block`): block k of a frame starts k bytes past a word, so it writes whole words shifted by `8·(k mod 4)` bits, with a carried tail. About 8 instructions a word. The N3 hook is 24 428 of 24 576 B.
- `fe27_live.bin` is v4; the view takes only v4.
- **Checks:** `python3 dsp/fe27_kernels.py` (pack against `fe27_model.pack66`, junk in the spare lanes, buffer past the pack unchanged; the realign against the plain byte stream, frames of 1 to 8 blocks). `python3 dsp/build_dsp.py` (OP 26 and OP 27 bit-exact). On the goggles the front-end test has a `PK66` check.
- **Goggles run (2026-12-22):** `dsp-fe27: op=26.0us … PK66=0/507 … PASS`. Five tunes, all 720p60 and locked. `cyc` 17.0 to 17.1, `rlost=0`, "6-bit samples kept up", EVM -19 to -22 dB with dips to -15 dB. Up to 950 pictures in a tune, all shown.
- **Open:**
  - The goggles' CPU is 91-96 % on all cores, so there is no room for recording yet.
  - `qdrop` is 21-103 per tune, all at the start.
  - This path is now the N3 default after the DSP self-test and FE27 check pass. Set `dsp_live=0` in `test.txt` to opt out; this does not enable the separate G3 S2 demodulator.
