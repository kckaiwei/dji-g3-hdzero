<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
# 4-antenna firmware of the DSP engine, upstream's newer version with one fix

For the setting **Reception engine: DSP 4 antennas (upstream)**, to compare it on the goggles with `DSP 4 antennas`
(`../ant4/`). Everything in `hook/` comes from
[earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), branch
`phase-d/4ant-mrc-preflight`, commit `67d9f44` (full hash in `COMMIT`; AGPL-3.0-or-later, files marked so are MIT):
the whole `hook/` directory of that commit. One change, in `hook/s2/s2_ofdm_demod.h`: the pre-combining pilot fit
estimates the phase slope across the continual pilots for every symbol again, as `1d34efe` did. `67d9f44` tried a zero
slope first and kept it while the pilots stayed coherent above 0.5, so the timing loop saw no error until the symbol
was already half a sample or more off; on the goggles the engine never got a clean window (evm -1 to -6 dB). The
break-out hysteresis of the good test (7.2 instead of 6.0 after two bad symbols) is kept.

| Here | From |
|---|---|
| `../assets/ap_ofdm4u3.bin`, `../assets/cp_ofdm4u2.bin` | built from `hook/ap_ofdm.c` and `hook/cp_ofdm.c` with `hook/build_ap_ofdm.py --toolchain ndk` (NDK 28.2.13676358), in a copy of `hook/` beside an empty `assets/` |
| `hook/l1c_ofdm.c`, `hook/l1c_ofdm.ld`, `hook/l1c/*` | the package builds `l1c_ofdm4u.bin` from them, as it builds `l1c_ofdm4.bin` from `../ant4/`; unchanged since `1d34efe` |
| `../assets/ap_ofdm4u.bin`, `../assets/cp_ofdm4u.bin` | the images of the earlier commit `1d34efe`, byte for byte as committed there; no longer loaded |
| `../assets/ap_ofdm4u2.bin` | built the same way from the unchanged `67d9f44` sources; no longer loaded |

His own committed images of `67d9f44` were built with another compiler and differ from ours (AP 151444 B, CP 47772 B;
ours of the unchanged sources 153616 B and 46976 B); his `--check` fails here for `1d34efe` too, so this is the compiler, not the sources. The DSP
image is the one of `8d7c166` (`../assets/dsp_rpc4.bin`), and `dsp_boot.bin` is the same for all.

What `67d9f44` changed in the packets (`hook/s2/s2_usb_proto.h`): one flag, `S2_OFDM_SYM_FLAG_AXES` (0x20). With it,
`inner_q15` is no longer the share on the inner ring but the signed Q15 share of points on the axes (-32767..32767);
size and layout of the packet are the same. The view computes the inner ring from the cells itself and never read that
field, so our engines are not affected; for this engine only (`ofdm_dsp_set_upstream`, as his `view/ofdm_frontend.c`)
the share on the axes is used to tell the symbols' kinds, and a picture begun on schedule counts a symbol as bad from
-10.7 dB on (his `BAD_SEQ`) instead of -13 dB while the header sequences are known. His header and filler correlation
(`SEQ_SYNC`, `SEQ_FILL`) and `BAD_SYM` 0.05 are what the view does for all DSP engines already. A recording of this
engine replays the same way with `OFDM_DSP_UPSTREAM=1`.

What the view does differently for this engine at each tune (`s2_radio_set_upstream_cal`, as his `view/s2_radio.c`,
unchanged since `1d34efe`): the RC code of each RFIC is measured instead of 16 for both, the goggles' factory gain trims
are read from `/cali/sdr/nvram/amt.bin` (read only) and sent, and the analog DC offset is calibrated after the start.
`OFDM_NO_RC_CAL=1`, `OFDM_NO_AMT_TRIM=1` and `OFDM_NO_DCOC=1` leave a step out. His other view changes (17 MS/s narrow
band, the HUD bars per antenna) are not taken: the engine receives the wide band only, as `DSP 4 antennas`.

**N3 build.** `l1c_ofdm4n.bin` is `hook/l1c_ofdm.c` built with `-DS2_BOARD_N3`, a second change to the upstream files:
`hook/l1c/rfic.c` swaps the two RF chips, takes the frequency-dependent values from `hook/l1c/rfic_n3.h` (table from
upstream `7d250a6`) and writes the N3's channel enable and bank 5/7 values (`../docs/N3-L1C-MAP.md`). Without the define
the image is byte for byte the same as before. `../test/n3_l1c_test.c` runs the driver for both. On the N3 it is loaded only
by the test key `s2_live=1` (and the `s2_*` load tests).

Tests: `../test/upstream_cal_test.c`, `../test/upstream_tune_test.c`, `../test/upstream_host_test.c`. Never run on the
radio here.
