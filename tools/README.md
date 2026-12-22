# Tools for recordings

Programs for the computer, not for the goggles: six in Python and [one in C](#cellsc-a-lossless-recording-to-video). `flight_report.py` needs only Python, the other Python ones Python 3.10 or newer, `numpy`, `opencv-python` and `ffmpeg` in the `PATH`:

```bash
python3 -m venv venv && venv/bin/pip install numpy opencv-python
```

The files you give them are only read; results go into new files.

## `cells2video.py`: lossless recordings to MP4, the easy way

```bash
python3 tools/cells2video.py                         # every card with an OpenOFDM folder -> ./OpenOFDM-videos/
python3 tools/cells2video.py /Volumes/SDCARD -o ~/Movies/fpv --small
python3 tools/cells2video.py OFDM_0007.cells         # single files work too
```

Needs only Python 3.8+, `ffmpeg` and, once, a C compiler: it builds [`cells`](#cellsc-a-lossless-recording-to-video) next to itself. Every recording becomes one MP4 at the camera's rate (60 fps; 90 fps for 540p90, 30 for 1080p30), 1280x720 (540p: 952x536), with the OSD drawn in and broken blocks hidden as the goggles show them; a recording split into parts (`OFDM_0001.cells`, `OFDM_0001_2.cells`) becomes one video. Videos that exist already are skipped (`--force`).

| Option | |
|---|---|
| `-o FOLDER` | where the videos go (default `./OpenOFDM-videos`) |
| `--small` | smaller files for sharing (crf 23 instead of 16) |
| `--no-osd` | without the flight controller's OSD |
| `--raw` | broken blocks as received, not hidden: to compare reception |
| `--native` | the picture's own 960x720 pixels |
| `--list` | only list what is on the card, with sizes and lengths |

Windows: in WSL (Ubuntu) the card is under `/mnt/<letter>`. Native Windows is not supported yet (the converter uses POSIX pipes).

## `dvrfix.py`: a Goggles 3 recording at a steady 60 fps

```bash
venv/bin/python dvrfix.py DJI_0100.MOV                    # DJI_0100_60.mp4 + DJI_0100_60.json
venv/bin/python dvrfix.py DJI_0100.MOV --no-interp        # repeat missing pictures instead of making them
venv/bin/python dvrfix.py DJI_0100.MOV --keep-real-only   # recorded pictures only, at their true times
```

The goggles' recorder takes about 50 pictures a second of a 60 fps picture and writes times that make the file too slow. The tool finds out which pictures are missing, puts the others where they belong and makes the missing ones from their neighbours. The JSON file says for every picture whether it is `real`, `made` or `repeated`: for a strict comparison use the real ones only. Break-ups are neither smoothed nor hidden. In a still or fully broken picture the place of a missing one is a guess.

## `sidebyside.py`: two recordings of the same flight, next to each other

```bash
venv/bin/python sidebyside.py a_60.mp4 b.mp4 -o compare.mp4 --label-a "Goggles 3" --label-b "Other goggles"
```

It lines the two files up by what they show, not by their times, and refuses files that do not belong together. Because of that **it does not show latency**. The common clock is the camera's: 60 fps, or 90 fps when the clock file runs at about 90 (540p90). When neither file has all of a 540p90 camera's pictures (DJI's recorder keeps about 50 a second), say so with `--source-fps 90`.

## `latency.py`: how late is the picture?

```bash
venv/bin/python latency.py phone_a.MOV phone_b.MOV -o result --label-a "Goggles 3" --label-b "Other goggles"
```

1. Take the propellers off. Point the quad's camera at something bright in a dark room with one lamp that switches at once.
2. Film one lens with a phone at 240 fps, with a piece of table or wall beside it. Shade the lens, so that no light of the lamp falls on it.
3. Lock the phone's exposure with the lamp on. The lens must not be burnt out to white.
4. Switch the lamp off and on at least 12 times, two seconds apart.
5. Do the same with the other goggles. Change nothing else.

The result is the whole way from the quad's camera to the display. Look at `regions_a.png` before you trust the number; if the wrong places were found, give them with `--room-a` and `--lens-a`. A clip exported as slow motion needs `--capture-fps 240`.

## `latency_spill.py`: the same, when the lamp lights up something beside the lens

```bash
venv/bin/python latency_spill.py setting_off.MOV setting_on.MOV
```

For clips in which the lamp is not to be seen itself, only its light on a bed, a table or a wall. It finds that place and the lens by itself, takes the mean of all flashes and compares every clip with the first. Make 50 flashes or more, at uneven times; rest the phone on something and do not move it between the clips. `--fps` is the rate at which the phone took the pictures (default 240), whatever the file says. It needs only `numpy` and `ffmpeg`.

Compare "lamp off" with "lamp off". If it warns that the lamp's light is very weak, film the clip again with more of the lit place in it.

## `flight_report.py`: E3T and DSP in figures

```bash
python3 flight_report.py open_ofdm.log              # one row for every recording in the log; --lines: every two seconds
```

Copy `open_ofdm.log` from the goggles. Both engines write the same figures at the end of their two-second lines:

| In the log | Meaning |
|---|---|
| `q=-19.0/-17.8/-12.2dB` | error of the picture's symbols: mean, what 90 % are better than, worst |
| `bad=4.1/0.8%` | symbols with an error worse than -16 dB / -13 dB |
| `n=` | symbols counted, one in four; about 12400 in two seconds is all of them |
| `odd=0.12%` | blocks coded as no encoder does, so certainly wrong. About one in five visibly broken blocks shows itself like this; up to 0.3 % in a clean picture with much detail |

Only DSP: `pwr` power in the band, `ng` symbols the radio calls bad, `pics=a/b` pictures with cells missing / with more than a row missing, `kept=a(b)` pictures with symbols that were kept although they hardly look like picture (symbols), `gaps` the same for symbols the radio skipped, `twice` symbols that came again, `ph=a/b` symbols with an unexpected pilot phase / times the count was set anew. Compare flights over the same course, and more than one.

## `cells.c`: a lossless recording to video

With the setting **Lossless recording** the goggles write the received picture data itself to the SD card (folder `OpenOFDM`, 620 MB a minute at 720p60, about 550 at 540p90): every picture that was received whole, at its true time, with the flight controller's OSD beside it and not in it. Build the converter in the mod's folder with any C compiler (on an ARM computer such as a newer Mac, `--soften` works as well), then:

```bash
cc -O3 -D_GNU_SOURCE -Iview -o cells tools/cells.c view/ofdm_blocks.c view/ofdm_tables.c view/ofdm_conceal.c -lm
./cells info OFDM_0001.cells
./cells video -o flight.mp4 OFDM_0001.cells          # --osd draws the OSD, --native keeps 960x720 (540p: 720x536), --hide / --hide-rows as the setting
```

A long recording has several files (`OFDM_0001.cells`, `OFDM_0001_2.cells`, ...): give them all, in order. `info` tells pictures the radio lost from pictures the card was too slow for. A file that was cut off by a pulled battery plays up to there. There is no sound.

## Tests

`../test/cells_test.c` and `../test/record_cells_test.c` check the lossless recorder and its buttons without goggles.

`test/test_ab.py` and `test/test_lat.py` check the last two with made-up clips whose answer is known. Both need a 60 fps flight video of your own as a source.

`test/test_manifest_size.py` fails when `../mod.json` is larger than the 12288 bytes of compact JSON that tinkerglass accepts (`limits.mod_manifest_max`), or breaks its limits on settings, labels and options. Long help belongs in `../docs/SETTINGS.md`.
