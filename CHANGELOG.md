# Changelog

All notable changes to OpenOFDM. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Versions marked `-experimental` are test builds: fly them only where losing the picture is safe.

## [Unreleased] – v0.2.3 (draft)

- **Goggles N3** (firmware 01.00.0900), by DoTheDIY (#3, #5): the same source builds both goggles. `tg dev pack`
  writes `tinkerglass-mod.zip` for the Goggles 3 and `tinkerglass-mod-zv300.zip` for the N3; each installs only on
  its own goggles ([BUILD-N3.md](docs/BUILD-N3.md)). On the N3: the 4-antenna DSP engine by default, E3T narrowband
  (540p60) only, the LCD stays at DJI's 60 Hz, OK starts and stops recording (it has no Record button). DJI's camera
  view by double tap stays Goggles 3 only for now. Alpha: bench-tested on the N3, not flown.
- **Hide by impossibly coded blocks** for recordings without the receiver's marks: `cells video --hide --odd-rows`
  raises the doubt of every block of a row that has blocks coded as no encoder does (2 such blocks: level 3, 3 or more:
  level 4), so that Hide also replaces the row's other broken blocks. Long range 2 (OFDM_0042) against the HDZero
  Goggle 2's recording of the same flight: pictures more than 2 % broken 2069 → 630 of 12582, broken area 2.27 → 1.64 %,
  about what Hide with the DSP engine's own marks gives (1.61 %, the marks rebuilt from the log). On the goggles it is
  `dev.conf hide_odd=1`, off: on top of those marks it did not help (1.61 → 1.66 %).

- **DJI's camera view (double tap) works while OpenOFDM runs**: the tap that opens it waits until OpenOFDM has given the
  screen up (panel back at its own rate, video plane released, HUD hidden); reception and lossless recording go on
  behind it. The tap that closes it brings the picture and the HUD back. Before, the view took the plane OpenOFDM
  held, and closing it made DJI's media service abort again and again. Not while DJI's recording runs with the panel
  at the camera's rate: then the tap is ignored, as in the Analog mod. DJI's home screen no longer shows over the
  cameras, nor for the moment between the view's end and OpenOFDM's picture. BACK while the view is open closes it and
  brings OpenOFDM's picture back. OPENOFDM picked in Select Aircraft while the view is open closes it first; if OpenOFDM
  runs behind it, its picture comes back, otherwise the channel list opens. If the list cannot have the screen, it says
  so instead of closing without a word.
- **Lossless recording waits up to 5 s for the SD card**: a card that is mounted a moment late (after the goggles were
  connected to a computer, which borrows the card over USB) no longer ends the recording at once. If none comes, the
  HUD shows NO SD CARD for 10 s, whatever the Warnings setting.
- **Select Aircraft → OPENOFDM while Analog runs**: asks first, then stops Analog video and opens the channel list
  once Analog has given the radio back (up to 30 s). BACK keeps Analog. By j4sper (#2).
- **OPENOFDM has its own picture** in Select Aircraft.
- **DSP 4 antennas**: the radio's VCO, RX tank and LNA are tuned for the chosen channel instead of fixed for R8
  (earlynerd's 7d250a6).
- **Range, simulated**: [docs/RANGE.md](docs/RANGE.md) says what limits the DSP engine with a weak signal, and what the
  `weights` of `dev.conf` that correct after combining would bring in motion. No default changed. `test/range_sim.cpp`.
- **DSP 4 antennas, radio programs**: earlynerd's newer AP and CP (1d34efe, 67d9f44, e607670, bd6bf91, 87dfa7f, bb55fd9). With no
  signal they no longer overrun: before, the search for a signal took longer than the radio's buffer holds, some 45 times
  in 2 s, and the following weights were switched off. The guard gives them back after 2.6 s without overruns. After a
  drop the picture comes back instead of hanging for 6 to 28 s at full signal, and the first lock after power-on no longer
  waits for a drifted NCO.
- **DSP 4 antennas, the receiver's own DC**: the LO sits 105 kHz below the channel and the NCO brings the channel back,
  so the receiver's DC and the spur around it land on carrier -5 instead of -1, near the middle of the empty carriers
  (-11..+3): 9 carriers from the first data carrier above instead of 5, 7 from the one below instead of 11. Against
  the diagonal stripes of broken blocks at +45 dB gain, as earlynerd suggested. `dev.conf` `lo_offset=0` puts it back.
- **Radio start**: re-inits the AFE when a warm restart left the stock lock bit set (Spacebug).
- **Setup D** (Spacebug): adaptive genlock trim, NEON 2:3 upscale for the 540 modes, 5-bin LO canceller.
- **OSD**: the datalink stays in step with the picture.
- **On signal loss** (new setting, default `Last picture 8 s`): a lost picture no longer throws you onto the search
  page after 1.5 s, nor does a start of the stream anew (watchdog, radio restart). The last picture stays with
  SIGNAL LOST and the seconds since the last complete picture in the HUD while the receiver searches behind it; the
  search page comes only after the time chosen (5, 8, 15 or 30 s, never, or at once as before). Rows of pictures that
  never complete no longer keep SIGNAL LOST away. The lossless recording never contains the held picture.
- **REC counter**: with only the lossless recording running, DJI's REC sign counts up again instead of staying at 0:00.
- Recordings note the engine and radio image; `tools/cells.c` reads old and new files.
- **540p90** (not flown yet): new menu setting **Video mode** (`Auto`, `720p60`, `1080p30`, `540p90`); a fixed mode is
  decoded even before the VTX names it. With `540p90` the panel runs at 90 Hz (dev.conf `panel_90` for Auto). On the N3 the panel stays at its 60 Hz;
  there Video mode acts on the DSP engine only (E3T on the N3 is 540p60).
- **Lossless recording at 540p90**: all 90 pictures a second (about 550 MB a minute); every record now carries the
  camera's rate. `tools/cells` and `cells2video.py` make 90 fps videos of them; older files are read as before.
- Status page names the received mode (540p90, not 540p60).
- `flight_report.py` counts shown% by the mode's rate; `sidebyside.py` runs its clock at 90 fps for 540p90
  (`--source-fps`).
- Known: at mid range the picture can break up for 10-25 s where an HDZero goggle stays clean, and it comes back
  slowly. Flown on R5 only.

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
