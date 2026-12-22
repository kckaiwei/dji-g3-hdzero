# Settings

![Advanced settings](../media/readme/settings-advanced.png)

![What do these do? on the goggles](../media/readme/what-do-these-do.png)

![Channel list: last used, edge of band, outside 5.8 GHz SRD](../media/readme/channels.png)

![Status page while searching, with the channel shown after UP/DOWN](../media/readme/status-page.png)

The released defaults are the ones that flew best here. "Flown" means a few flights by one pilot with one pair of Goggles 3.

**Goggles N3:** **Engine → DSP** (the default) is the 4-antenna DSP engine under this mod's own radio firmware, with known open faults ([README](../README.md#goggles-n3)), **Recording → Lossless** is not tested (the CPU is 91-96 % busy already), and tests are chosen in `OPENOFDM/test.txt` ([BUILD-N3.md](BUILD-N3.md)).
The goggles do not show a mod's help texts: **What do these do?** on the mod's page explains the main settings there.

The first setting, **Settings**, is `Simple` by default and shows only the main ones. `Advanced` shows the rest; a
setting that belongs to one engine only is shown with that engine. A hidden setting keeps its value.

## Simple

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **Settings** | `Simple` | `Simple`: the settings of this table. `Advanced`: all | – |
| **Engine** | `DSP (recommended)` | `DSP` (by earlynerd): in the radio chip, all 4 antennas, weights that follow, faster; about 3 ms behind the HDZero goggles, the cleanest picture in our flights, wide band only. `E3T` (by yi5): in the goggles' main processor, about 10 ms more and more glitches; needed for 540p60 (narrow band). Used the next time a channel is opened | Both flown |
| **Recording** | `Lossless (60 fps)` | What the Record button and the radio switch start. `Off`: nothing. `DJI (30 fps)`: the goggles' own recorder, small files. `Lossless (60 fps)`: every received picture as it is, 620 MB a minute (540p90: all 90 a second, about 550 MB), folder `OpenOFDM`; [`tools/cells2video.py`](../tools/README.md#cells2videopy-lossless-recordings-to-mp4-the-easy-way) makes videos of it. `Both`: the two side by side; DJI's recording often breaks up then | DJI flown, Lossless on the computer |
| **Start recording** | `Switch or button` | The Record button, and the sign `&0`..`&9` of the flight controller's OSD (Betaflight: AUX value, see the [README](../README.md#record-with-a-switch-on-your-radio)), always. A switch that is already on when the channel opens starts the recording too. `Automatic`: also starts once by itself at the first picture of each opening; the button or the switch stop it | Switch flown |
| **Resume last channel** | On | Opens the channel last watched once after power-on, with either engine. If the radio is not ready yet for `DSP` (`IPC not ready` in the log), it is opened again after 5 s, twice at most | Flown with `E3T` |
| **OSD** | On | The flight controller's MSP DisplayPort OSD | Flown |
| **HUD** | `Center` | Antenna, channel, signal, mode, battery | Flown |
| **On signal loss** | `Last picture 8 s` | When the picture is lost, the last one stays on the screen with SIGNAL LOST and the seconds since it in the HUD, while the receiver searches behind it; a new picture simply goes on. Only after the time chosen does the search page come (channel, RADIO -> SIGNAL -> LOCK -> PICTURE). `Search page at once`: as before, the search page after 1.5 s. `Last picture always`: it never comes by itself | Not flown yet |

## Advanced

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **E3T receiver** | `Flown` | Only `E3T`. `v3`: new gain control and a surer lock. `v4`: also a better channel estimation, and it holds its lock through a fade | `v4` a few flights; `v3` simulated |
| **DC per radio frame** | On | Only `E3T` with `v3` or `v4`. Removes the receiver's own offset in every radio frame, for weak signals | Gain simulated |
| **Antennas** | Quad | Only `E3T`. All 4 antennas or only the strongest | Flown |
| **Glitch cleanup** | `Hide` | `Soften`: draws broken blocks soft instead of as coloured flashes. `Hide`: replaces single odd blocks by the same place of the picture before, or by a smooth patch, only where the reception was uncertain; nothing is more than 2 pictures old. `Hide rows`: also a row with an eighth of its cells in doubt, whole, from the picture before (at most 6 in a row). `Hide (cells)` (test, `DSP 4 antennas` with Weights that follow, not `+ corrected`, no extra log): as `Hide`, but the DSP also sends for every carrier whether it lay near the decision threshold, and a block counts as broken by what its doubtful cells could have done to it; it takes effect at the next start of the stream (other firmware: `ap_ofdm4fd2`/`ap_ofdm4sd2` + `dsp_rpc4d`, 15.1 instead of 12.3 MB/s over USB). **With `E3T`, `Hide` and `Hide rows` soften**: E3T could not be flown with them | `Hide` flown with `DSP` |
| **RF Band** | `Auto` | `Wide` for 720p60, 540p90 (not flown yet), 1080p30; `Narrow` for 540p60 (`E3T` only). `DSP` always receives `Wide` | Wide flown |
| **Video mode** | `Auto` | `Auto`: the mode the VTX names. `720p60`, `1080p30`, `540p90`: decoded so even before the VTX names it; if it names another, that one counts. `540p90` also runs the panel at 90 Hz (Goggles 3; the N3's LCD stays at 60 Hz). 540p90 needs a 90 fps VTX and camera | 540p90 not flown, simulated |
| **Picture** | 16:9 | Full screen, 1:1, or the camera's own shape | 16:9 flown |
| **Early display** | On | Hands the picture over before its last rows are written | Flown |
| **Panel at camera rate** | On | Runs the panel at 60 Hz in step with the camera instead of 100 Hz: about 6 ms less latency. The panel goes black for a moment when it changes | Flown |
| **Set the panel first** | Off | With *Panel at camera rate*: lets a recording wait until the panel is set | Simulated |
| **Record all 60 pictures** | Off | With *Panel at camera rate*: DJI's recording gets all 60 pictures a second instead of 30 | Not tried live |
| **Recordings at true speed** | Off | Writes the true frame times into the finished file | Hardly |
| **OSD characters** | Letters only | Adds Betaflight's symbols, or uses its whole font | Not tried live |
| **Warnings** | `Signal and battery` | WEAK SIGNAL, SIGNAL LOST on a picture that stands still, the goggles' battery; `Recording too`: also NO REC. `Off`: none, SIGNAL LOST neither | Not tried live |
| **Open what the scan finds** | Off | Opens the channel when the scan finds a single transmitter | Not tried live |
| **HUD position**, **HUD size** | Top, Medium | Where and how large the HUD is | Flown |

## Development: dev.conf

The switches for development are not in the menu. They are read from `/data/tinkerglass/data/open_ofdm/dev.conf`, one
`key=value` a line with the keys and values the menu had ([`view/dev_conf.h`](../view/dev_conf.h)); without the file,
everything is as released. A key in `dev.conf` also wins over the same key of the menu.

| Key | Values (default) | What it does |
|---|---|---|
| `engine` | `E3T`, `DSP`, `DSP 4 antennas`, `DSP 4 antennas (upstream)`, `DSP (recommended)` | `DSP`: 2 antennas. `DSP 4 antennas (upstream)`: earlynerd's firmware of `67d9f44` unchanged ([`ant4u/`](../ant4u/README.md)) |
| `weights` | `Off`, `On`, `Faster` (default with DSP), `On + corrected`, `Faster + corrected`, `Steadier`, `Steadier + corrected`, `Steadier (short)`, `Steadier (short) + corrected` | DSP 4 antennas: how the weights follow, see [TECHNICAL.md](TECHNICAL.md). `Steadier (short)`: the symbols wait 0.31 ms instead of 0.47 ms (`steady=2`), never run on the radio. What they would bring with a weak signal: [RANGE.md](RANGE.md). The raw switches of before (`follow`, `follow_fast`, `steady`, `follow_fix`) work too |
| `rx_log` | `0`, `1` | With weights that follow: the radio chip's gain, levels and weights in the log. Never run on the radio |
| `pair` | `0`, `1` | E3T v4, Quad, wide: the best mix of the antennas for every carrier. Never run on the radio |
| `ant_fast` | `0`, `1` | E3T v4, 4 antennas: new weights every 0.8 ms instead of 1.6 ms. Simulated |
| `look_short` | `0`, `1` | E3T v4: 11 symbols looked ahead instead of 15. Simulated |
| `c2d` | `Off`, `4 strips`, `9 strips`, `15 strips` | The 2D unit stretches the picture. Never run on the goggles |
| `panel_rows` | `0`, `1` | With Panel at camera rate: the panel reads its rows faster. Simulated |
| `panel_90` | `0`, `1` | With Panel at camera rate: 540p90 gets the panel at 90 Hz too (2243x1177), instead of its 100 Hz. Simulated, never tried on the goggles. Ignored on the N3 (fixed 60 Hz LCD) |
| `direct` | `0`, `1` | Writes every row into the shown picture. Bench only |
| `gain` | dB (`12`) | The receiver's gain at the start and for the scan |
| `agc_max` | dB (`43`), default the firmware's top, 45 | DSP 4 antennas: the AGC goes no higher. At +45 dB the carriers around the DC hole can come wrong in every symbol: diagonal stripes of broken blocks. Never run on the radio |
| `lo_offset` | kHz, `-500`..`500` (default `0`; `-105` puts the spur 4 carriers further from the data, not flown yet) | DSP 4 antennas (our firmware): the LO this far from the channel, the NCO takes it back. The receiver's DC and its spur land on carrier `-1 + lo_offset/26.37`: `-105` puts them on carrier -5, near the middle of the empty carriers -11..+3, `0` on carrier -1 as before (5 from the first data carrier above), `-79` in the very middle. The other engines always use 0. The log says `LO -105 kHz from the channel` and `lo=<channel-105> kHz` |
| `watch_storm` | `0`, `1` | DSP 4 antennas: the watchdog ([`dsp_watch.h`](../view/dsp_watch.h)) also starts the stream anew in a storm of lock resets without a picture |
| `soft_reacq` | `0`, `1` | DSP 4 antennas: when the watchdog fires, the radio first searches anew in the samples of the running stream (no retune, no stop: frame start, CFO and timing from the ring, demodulator and weights anew). Only if no picture came when it fires again does it start the stream anew as before ([`reacq.h`](../view/reacq.h)). The log says `searching anew in the running stream` and `picture again … ms after the watchdog`. Needs the radio images of this version; older ones ignore it, then the full restart follows one watchdog round later. Never run on the radio |
| `carrier_marks` | `1`, `0` | DSP 4 antennas, "Hide": places in the symbol where impossibly coded blocks pile up are learned from the pictures, and their cells are marked so that Hide replaces their blocks. The log's `dcx=` says how many places, looks that found some / looks |
| `hide_odd` | `0`, `1` | "Hide", "Hide rows", "Hide (cells)": a row's blocks coded as no encoder does (the `odd=` of the log) raise the doubt of every block of that row (2: level 3, 3 or more: 4), so that Hide also looks at its other blocks. Measured on recordings only: it helps where the cells carry no marks (`cells video --odd-rows`), not on top of the DSP engine's marks. Never flown |
| `hide`, `conceal` | `0`, `1` (`conceal` also `2`) | Glitch cleanup's two halves, over the menu's choice |
| `lost` | `0`, `1` | SIGNAL LOST apart from Warnings |
| `rec_switch` | `1`, `0` | `0`: the OSD's `&0`..`&9` start nothing and are drawn |
| `testmode` | `0`, `1` | **What do these do?** also runs the test plan `data/open_ofdm/testplan.txt` ([`testplan.h`](../testplan.h)): OK is *Next test*, RIGHT *Restart tests*. A test's keys that the menu does not have, and its `engine`, are written into `dev.conf` |

## Known problems

- **Panel at camera rate**: when the first seconds of reception were uneven, the panel may be set once more, only while the OSD says `DISARMED`: the picture is black for another moment. If you arm before that, it can stay a few milliseconds later than it has to be until you land.
- **With a weak signal** `DSP` loses the picture earlier than `E3T` (simulated). Use `E3T` for distance.
- **A `DSP` engine that does not start** shows a message and brings the DJI radio back. `E3T` is not tried in its place.

## Full descriptions

The goggles keep a mod.json of at most 12 KiB as compact JSON (`limits.mod_manifest_max`, checked by
`tools/test/test_manifest_size.py`). The full text of each setting:

- **Settings** (`ui_mode`): Simple shows Engine, Recording, Start recording, Resume last channel, OSD, HUD, On signal loss and Video mode; Advanced all the settings. Only what is shown changes: a hidden setting keeps its value and still counts.
- **Engine** (`engine`): Where the signal is demodulated. DSP (recommended), by earlynerd: in the radio chip itself, with all 4 antennas and weights that follow a moving aircraft, faster; the lowest latency (about 3 ms behind the HDZero goggles) and the cleanest picture in our flights; wide band only. E3T, by yi5: in the goggles' main processor, from raw samples of 4 antennas; about 10 ms more latency and more glitches, but it also receives the narrow band (540p60) and holds on longer at distance. Takes effect the next time a channel is opened: leave with BACK and open it again. If DSP does not start, a message says so; nothing else is tried in its place. A file of before with DSP, DSP 4 antennas or DSP 4 antennas (upstream) is read as DSP (recommended); the others are in dev.conf.
- **Recording** (`recording`): What the Record button and the radio switch start, as long as OpenOFDM runs. Off: nothing. DJI (30 fps): the goggles' own recorder, a DJI_nnnn.MOV with the OSD in it; it records what the panel shows, so at 540p90 (panel at its 100 Hz) about 50 of the 90 pictures a second. Lossless (60 fps): every received picture written to the SD card as it came off the air, all 60 a second, at their true times, not encoded again; 620 MB a minute and a fast card. The name stays for the settings saved with it: a 540p90 camera gets all 90 pictures a second (about 550 MB a minute, less data a second than 720p60), and its videos are 90 fps; the files (folder OpenOFDM) do not play in the goggles, tools/cells2video.py turns them into MP4 videos on a computer. The default since v0.2.2 (before: Both). Both: the two at the same time, but DJI's recording often breaks up then; if DJI's recorder stops by itself (a full card), the lossless one stops too. Takes the place of Lossless recording (cells): Off there is DJI here, Both is Both, Lossless only is Lossless.
- **Start recording** (`rec_start`): Switch or button: the Record button, and Betaflight's OSD element AUX value as &0 .. &9 (the radio switch), which is always on now: a change of the switch starts or stops, and a switch that is on already when the channel opens starts too. The sign comes with the picture, so a picture of another pilot can carry it as well. Automatic: also once by itself at the first picture each time a channel is opened; the button or the switch stop it, and it does not start again until the channel is opened again. Leaving OpenOFDM ends every recording. Record by radio switch (rec_switch) is gone; dev.conf rec_switch=0 turns the switch off.
- **Resume last channel** (`at_start`): Opens the channel last watched by itself, once after the goggles are switched on, 10 seconds after the menus are up, with either engine. If the radio's own processors are not through with their start yet for DSP (IPC not ready in the log), it is opened again 5 seconds later, twice at most. BACK leads to DJI's menus as always. Not while Analog has the radio.
- **OSD** (`osd`): Decode and display the flight controller's MSP DisplayPort OSD from the OpenOFDM data link.
- **On signal loss** (`hold`): Before, 1.5 seconds without a new picture (0.7 s of a silent radio) put the search page over it, and so did every start of the stream anew (the watchdog, a radio that stopped): in flight that looks as if the goggles had given up, though the search page does nothing for reception (in 8 logged flights every outage came back within the running stream, at most after 5.1 s; many lasted 3.1 to 3.3 s, hence 8 s and no 3 s option). Now the last picture stays and the HUD shows SIGNAL LOST · 3 S in amber, counting the seconds since the last complete picture, also with Warnings off; after the loss only whole pictures are shown, so rows of pictures that never complete neither paint over it nor count as signal. The time counts from the last complete picture of this channel, over starts of the stream anew; UP/DOWN to another channel begins anew. DJI's recording records what is on the screen, so it has the held picture; the lossless recording has only what was received, never the held picture. While DJI's camera view (double tap) is open nothing is held; after it the search page shows until a picture comes.
- **HUD** (`hud_side`): Active antenna, channel, signal level, mode, and goggles battery. Center draws a slim single-row strip at the top or bottom edge (top center by default); hides under DJI menus.
- **E3T receiver** (`rx`): E3T only. Flown is the receiver with the most flights, the one of the first version. v3 has a new gain control, a surer lock and picture starts found deeper in noise. v4 also has a better channel estimation and holds its lock through a fade. v4 has flown only a few times, v3 not yet. A change tunes anew: the picture is gone for a second or two, so change it on the ground.
- **DC per radio frame** (`dc_frame`): With v3 and v4: takes the receiver's own offset off every radio frame instead of following it slowly. Meant for weak signals. Flown never does it. A change tunes anew, as with Receiver.
- **Antennas** (`diversity`): Quad monitors all four antennas and switches with OFDM-safe hysteresis when another antenna is stronger; Single locks onto the strongest antenna at tune time.
- **Glitch cleanup** (`broken`): Show: as received. Soften: a block that was received badly is drawn soft and in the colour around it instead of as a coloured flash; nothing old is shown, but thin things such as wires and branches can vanish in a soft spot. Hide: single white, black or coloured blocks that stand out are replaced by the same place of the picture before (never more than 2 pictures old) or by a smooth patch between the neighbours; only where reception was uncertain. Hide rows: also a row with an eighth of its cells in doubt is shown whole as in the picture before (at most 6 pictures in a row). Hide (cells) (a test): as Hide, but each carrier's own doubt from the DSP's slicer decides which blocks may be broken, not only how well the whole symbol came; it needs DSP 4 antennas with following weights and starts with the next stream. With E3T, Hide and Hide rows soften instead: E3T could not be flown with them. When the signal is really gone most of the picture stays broken: land or turn back as without them.
- **RF Band** (`band`): Auto detects Wide (720p60/540p90/1080p30, 27 MS/s) vs Narrow (540p60, 17 MS/s) from cyclic prefix on each tune. DSP always receives Wide.
- **Video mode** (`video_mode`): Auto takes the mode the VTX names in its status byte; 540p90 is told from 720p60 only by that byte, so without it no 540p90 picture is shown. A fixed mode (720p60, 1080p30, 540p90) is decoded from the start; if the VTX names another one, that one counts. 540p90 also gives the panel 90 Hz with Panel at camera rate (as dev.conf panel_90); not on the Goggles N3, whose LCD keeps its one 60 Hz timing (there the DSP engine decodes 540p90 and the panel shows it at 60 Hz; E3T on the N3 is 540p60 only). Applied live. 540p90 has not been flown.
- **Picture** (`aspect`): 16:9 Fullscreen stretches the picture over the whole panel, as the goggles these transmitters are made for show a 16:9 camera (720p60 arrives squeezed to 960x720). Native shows it pixel for pixel in the middle. Camera shape is as high as Fullscreen, but 4:3 with black sides for a 4:3 camera (as the transmitter reports it) and for the 540 modes.
- **Early display** (`early`): Hands a picture to the display while its last rows are still being written, timed to be ahead of the panel: up to one refresh (10 ms) less latency. Turn it off if the bottom of the picture tears.
- **Panel at camera rate** (`match`): Experimental. The panel is set to the camera's 60 Hz, in step with it: less latency and even motion. The picture goes black for a moment then: after 20 seconds of clear picture the first time, about 2 seconds after the picture once the camera's rate is known, and once more about 4 seconds after a new battery. Never in flight if Betaflight's OSD element Disarmed is on the screen: the panel is then set only while it says DISARMED. Needs Early display and a stretched Picture; for 720p60, 1080p30 and 540p60, the last two only simulated. 540p90 stays at 100 Hz (one picture in nine shows twice) unless dev.conf panel_90=1. DJI's recorder gets only 30 pictures a second meanwhile, or all 60 with Record all 60 pictures; at 540p90 it takes every second refresh (about 50 a second at 100 Hz, 45 at 90 Hz), and Record all 60 pictures does nothing there.
- **Set the panel first** (`match_first`): Not flown yet. For Panel at camera rate, which has no effect while DJI's recorder runs. A recording asked for while the panel is about to be set starts right after it, 6 seconds later at the latest (the link bar says WAIT). While the OSD says DISARMED, the first 2 or 3 seconds of a known camera are kept back, so that the picture does not go black once it is there, and a recording that runs already is interrupted once for about a second and goes on in a new file. In flight nothing of this happens: the panel stays at 100 Hz and the recording goes on.
- **Record all 60 pictures** (`rec_all`): Experimental, not tested on the goggles yet. While the panel runs at the camera's 60 Hz (Panel at camera rate), a recording gets every picture instead of every second one, as DJI does it with an aircraft of 60 fps. Only for a recording begun after the panel has changed its rate. Changes one value in DJI's media service while a recording of ours runs. Nothing changes at the panel's own 100 Hz.
- **Recordings at true speed** (`rec_times`): Once a recording is over, its file gets frame times that add up to the time it really took: DJI's own make it play too slow. Only the times are written, never the pictures. Off by default: it changes the finished file on the SD card and has hardly been tested.
- **OSD characters** (`osd_font`): With symbols adds Betaflight's own signs to the large letters: battery, link quality, arrows, horizon, cross hairs, units. Betaflight font has its smaller letters as well. Letters only leaves the signs out.
- **Warnings** (`warnings`): Signal and battery: WEAK SIGNAL when more than about a tenth of the picture is wrong, SIGNAL LOST on the last picture when nothing new came for 0.3 seconds (afterwards the first picture is shown only once it is whole), and the goggles' battery at 15 %. Recording too: also NO REC when the radio's record switch is on, or the quad is armed, and nothing is recorded, and when the SD card is missing or nearly full. Armed is known only if the OSD has Betaflight's element Disarmed. Off: none of them. Signal lost warning (lost) is part of this now.
- **Open what the scan finds** (`scan_open`): When Scan Now finds a single transmitter, its channel opens after 3 seconds. With a second one about as strong on another channel, the strongest is marked and you choose.
- **HUD position** (`hud_vpos`): Top, Middle or Bottom when on the Left or Right side; with Center, Bottom moves the strip to the bottom edge.
- **HUD size** (`hud_size`): The reception HUD's size.
