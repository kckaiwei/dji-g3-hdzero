# Changelog

All notable changes to OpenOFDM. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Versions marked `-experimental` are test builds: fly them only where losing the picture is safe.

## Unreleased

- **Less latency, for the bench**: five switches in `dev.conf`, all off, so nothing changes without that file. `radio_part`
  (the radio chip sends 4, 8 or 16 symbols at a time instead of 32, and slices them sooner), `direct=2`, `ahead`, `panel90`
  (540p90 with the panel at 90 Hz) and `cpu_awake`. Together about 2.2 ms less at 720p60 and 5.4 ms less at 540p90 in the simulation
  ([SETTINGS](docs/SETTINGS.md#less-latency)). Never run on the goggles.
- **Less drift, for the bench**: `trim=1` in `dev.conf`, off. The panel falls behind the camera by a millisecond or more within some
  minutes; it is set again on the ground, before that shows. With the switches above, 5.7 ms become 2.2 ms over five minutes in the
  simulation ([SETTINGS](docs/SETTINGS.md#the-panel-drifts)). Never run on the goggles.
- **Radio chip sooner, for the bench**: `radio_soon=1` in `dev.conf`, off: with `radio_part`, 4 symbols are sliced right after the chip's
  work on them, if there is time (0.16 ms in the simulation). And `radio_part` alone goes back to slicing early after a hold-up; before, it
  could stay 0.16 ms slower until the end ([SETTINGS](docs/SETTINGS.md#less-latency)). Never run on the goggles.

## [v0.2.2] – lossless recording by default, recordings to video in one command

- **Recording: Lossless (60 fps)** is the new default. With *Both*, DJI's own recording often broke up while the
  lossless one ran beside it. Who chose *Both* or another value keeps it; *Both* is still in the menu.
- **`tools/cells2video.py`**: turns the lossless recordings on the SD card into normal MP4 videos (60 fps, 1280x720,
  OSD drawn in, broken blocks hidden as in the goggles) with `python3 tools/cells2video.py`. It finds the card,
  builds the converter once and joins split recordings. Options `--small`, `--raw`, `--no-osd`, `--list`.
  Needs ffmpeg and a C compiler; on Windows WSL.
- README: new section "Your recordings as videos"; SETTINGS and tools/README describe the new default and script.

## [v0.2.1] – in the tinkerglass mod catalog

Same mod as v0.2.0-experimental, now released the official way: the tag builds `tinkerglass-mod.zip` with
tinkerglass' release workflow, with build provenance, and announces it to the tinkerglass mod catalog.

- Listed in the catalog of tinkerglass 0.5.0 (dev.tinkerglass.org) as an untrusted mod: turn on
  **Developer → allow untrusted mods** to see it.
- tinkerglass 0.4.0 users: keep using the full download (`tinkerglass-0.4.0-…` zip).
- `mod.json`: plain version number (the catalog takes no prereleases; the mod stays `alpha`), authors fpvdangy,
  yi5, earlynerd.

## [v0.2.0-experimental] – for tinkerglass v0.4.0

First release. Needs DJI Goggles 3 on firmware 01.00.1600 and tinkerglass v0.4.0.

### New defaults

- **Engine: DSP 4 antennas** with faster antenna weights. Demodulates on the radio chip, uses all four antennas.
- **Glitch cleanup: Hide.** Single broken blocks are replaced from the previous pictures. With the E3T engine the
  default is Soften instead (see Known issues).
- **Recording: Both.** A lossless 60 fps recording (folder `OpenOFDM`) plus the normal DJI recording.
- **Resume last channel** after power-on; the last channel flown is remembered.

### Reception

- DSP 4 antennas: antenna weights follow fast motion, with a faster variant that also predicts.
- DSP 4 antennas: the gain control returns to the last clean gain after a restart and steps out of an overload
  without a restart.
- DSP 4 antennas: a watchdog restarts the stream when a strong signal carries no picture for 1.25 s.
- earlynerd's newer DSP version ("upstream") is in the build for testing, chosen in the development file only. Not flown by us yet.
- E3T: receiver v4 handles doubtful symbols better while the equalizer catches up; threads wake sooner.

### Picture

- Broken blocks can now be shown, softened, hidden, or hidden by whole rows, with every engine, not only E3T.
- A picture keeps its place when single symbols in it are lost (DSP engine).

### Recording

- Lossless recordings can be played back with the same Hide / Hide rows cleanup as in the goggles
  (`tools/cells.c --hide`, `--hide-rows`).
- REC indicator in the HUD while recording.

### Settings and UI

- Settings are split into **Simple** (the few you need) and **Advanced** (everything else).
- Shorter help texts, so the manifest fits the 12 KiB tinkerglass keeps.
- Both engines write the same reception figures to the log; `tools/flight_report.py` turns them into a table.

### Fixes

- The watchdog's error limit matches what the log counts (−6.5 dB by power).
- Continual pilots on comb positions are no longer scaled wrongly (DSP 4 antennas).
- Antenna weights stay right when the window is centred.
- Panel: the 60 Hz timing is set before the output is switched, and the radio is held in reset for 120 ms on start-up (both by Spacebug).

### Known issues

- **E3T + Hide is not flyable** and is blocked; E3T uses Soften.
- The DJI recording stopped by itself in some tests. A warning is shown; check your DJI files after a flight.
- At weak signal the range is shorter than with HDZero goggles.
- Latency is about 3 ms behind an HDZero Goggle 2 measured on the same flashes. Absolute latency numbers depend on
  the bench and camera, compare only numbers from the same setup.
- Panel at camera rate, Write into the shown picture, and settings marked "simulated" or "not flown" are for testing.

[v0.2.1]: https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/tag/v0.2.1
[v0.2.0-experimental]: https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/tag/v0.2.0-experimental
