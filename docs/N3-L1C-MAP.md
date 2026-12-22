# N3 radio facts for our own L1C firmware

For porting `DSP 4 antennas` to the Goggles N3 (`zv300`, firmware 01.00.0900). The engine replaces DJI's L1C, so what
matters is the board and its two RF chips, not DJI's data addresses.

Read 2026-12-22 from memory dumps of a running N3 (`view/radio.c`, `n3_dump_region`). The dumps are DJI firmware: they
are not in this repository and must not be added or posted. This file holds addresses and register values in our words.
When written, none of it had run with our L1C. Since 2026-12-22 our L1C runs on the N3 as a test (`test.txt s2_live=1`) and gives a picture; the open faults are in [N3-TODO.md](N3-TODO.md), items 14 to 21.

## Same as the Goggles 3 driver (`ant4u/hook/l1c/`)

- ADC clock PLL (247 MHz) and the four ADC lanes' set-up.
- RF synthesizer: the formula in `ant4u/hook/l1c_ofdm.c` reproduces DJI's words for 5746 and 5812 MHz exactly.
- Register blocks: RF SPI, sequencer, RXDFE, dump DMA, RF GPIO, DSP control.
- Receive gain table (44 steps of 2 dB), RX bias table, filter calibration method.
- Four-antenna front-end pin state.
- RF chip reset: GPIO pins 37 and 38, low 5, high 5.

## Different on the N3

| What | Goggles 3 driver | N3 |
|---|---|---|
| Antenna pair on RF chip (SPI port) 0 | antennas 0 and 1 | antennas 2 and 3 (`gain.rf_chip_first = 1`) |
| Bank 6 reg `0x41` | `0x04 \| t1 << 3` | `0x02 \| t1 << 3` |

## Frequency-dependent front-end values

DJI picks them by a channel number `nf = 2284 + (LO MHz - 5470)`. The N3's tables are the same in all 26 entries as the
ones earlynerd added upstream for the Goggles 3 (commit `7d250a6`, `hook/l1c/rfic.c`, `k_band4_rf` and
`band4_b1_46`): bank 1 regs `0x40` and `0x46`, banks 4 and 7 reg `0x41`, banks 5 and 6 regs `0x41` and `0x47`, banks 9
and 2 reg `0x45`. `ant4/` and the
Goggles 3 build of `ant4u/` still write fixed values, those for 5917 MHz, at every frequency. The N3 build of `ant4u/`
(`l1c_ofdm4n.bin`, `-DS2_BOARD_N3`) has the table in `hook/l1c/rfic_n3.h`, and the other differences listed above.

Checked against events in the N3's memory: 5633, 5746, 5812 and 5880 MHz.

## Front-end pins

| Pins | Use | Value for reception on four antennas |
|---|---|---|
| 11, 12, 14, 15 (`0x5200c814`) | receive amplifier enables | all high (`0xd8`) |
| 16, 17 (`0x5200c818` bits 0, 1) | antenna switches | both high (`0x03`) |
| 18 to 20 (same register) | not used in reception | low |

The driver writes both registers whole, so it needs no change here. At power-on DJI's firmware also sets pins 32 and 36
high and 22 and 23 low, as the driver does.

## Not identified, and not used

- Front-end bank 1 bits 0 and 1 (DJI's two-antenna word differs from the Goggles 3's there). We send the four-antenna word.
- A device at DJI code `0x73019e24` that receives two long tables at power-on. The Goggles 3 driver has no counterpart.

## Open until a goggles run

- Which RF chip gives which RC code (stock memory holds 17 and 16).
- Whether the boot loader starts our L1C, CP and AP together, and whether the AP can boot the DSP without DJI's L1C.
- The antenna each ADC lane carries: cover one antenna and see which lane drops.
- Four ADC registers that differ while DJI's firmware receives (below).

## Survey of the running radio (`test.txt`: `rf_survey = 1`)

N3 only. When a channel is opened, after the tune and before the stream starts, the view writes
`OPENOFDM/rf_survey_<MHz>.txt` on the SD card (about half a minute, `view/n3_rf_survey.h`): the pins, every bank of both
RF chips (each read twice), the clock, ADC and receive-lane registers, one receive descriptor, and whether `amt.bin` is
there. It writes only the RF bank select (left at bank 0) and read requests, and reads nothing if the radio's search is
not held. Host test: `test/n3_rf_survey_test.c`.

### Result (2026-12-22, 5658, 5769 and 5880 MHz)

- Both chips, all three channels, equal to the N3 build of the driver: synthesizer words (bank 0 regs `0x04`-`0x07`, with
  reference trim 0), bank 1 regs `0x40` and `0x46`, banks 9/2 reg `0x45`, banks 5/6 regs `0x41` and `0x47`, banks 7/4
  reg `0x41`, ADC clock PLL, AFE words.
- The N3's cold init writes channel enable `0x2b` and `0x44` = `ff`/`fb` in banks 5/7, but while receiving they are
  `0x0b` and `0xfd`, as on the Goggles 3. The driver writes the running values on both.
- TX block enables (bank 0 regs `0x08`, `0x10`, `0x38`, `0x40`) are 0. The TX blocks' other settings, banks 3/8 regs
  `0x41`/`0x45` (`01` on two of the channels) differ from the driver, which leaves the TX side as it is.
- Differ because DJI calibrates or moves them while running: gain (idle, lowest), DC trims (banks 5/7 regs `0x50`,
  `0x51`), banks 2 reg `0x40`, filter capacitor (bank 4 reg `0x77`: `79`/`74`/`79` on chip 0, `74` on chip 1).
- Not explained: ADC lane regs, on all four lanes: `0x10` = 2 (driver 0), `0x20` = 3 (0), `0x50` = 1 (0), `0x5c` = 0
  (1). Bank 4 regs `0x38`-`0x3f` read 0 where the driver writes values.
- The receive descriptor is for DJI's 30.72 MS/s mode, so it differs from the driver's 27 MS/s template in many words.
- Pins `0x5200c810`-`0x5200c870` are the same on all three channels. `amt.bin` is there (428128 bytes, format not
  checked).

## Loading our firmware (`test.txt`: `s2_load = N`)

N3 only, N up to 10. When a channel is opened the view loads `l1c_ofdm4n.bin`, `cp_ofdm4.bin` and `ap_ofdm4.bin`, asks
whether they answer (`s2_radio_probe`: L1C mailbox and `QUERY`, both cores' heartbeats), and puts the stock radio firmware
back, N times, with 10 s between rounds for the stock radio to finish its start. Then the channel opens as usual. The receiver is never configured or started. At start-up our L1C sets the
ADC and RXDFE clocks and resets the RF chips through their pins; it writes nothing to the chips themselves. The DSP test
(`dsp_test`, `dsp_live`) is off while `s2_load` is set. Gate: 10 of 10.

Result (2026-12-22): 10 of 10 loads answered (L1C mailbox and both heartbeats, USB 1209:5332, QUERY idle), and the stock radio came back after each. RF stayed off.

## Starting the DSP (`test.txt`: `s2_dsp = N`)

As `s2_load`, and in each round our AP boots `dsp_boot.bin` and `dsp_rpc4.bin`, runs an empty call and a 1024-point FFT of a known tone, and halts the DSP. The first failed round ends the test. The AP writes the DSP's reset registers itself, as on the Goggles 3; under DJI's firmware those were only ever written from L1C on the N3, so this has to be shown by a run.

Result (2026-12-22): 10 of 10 passed. The AP resets the DSP itself. Boot 137.3 us, FFT-1024 about 1431 AP cycles (3.44 us at 416 MHz), tone in its bin with 67.8 dB.

## Receivers on (`test.txt`: `s2_iq = 1`)

One round: load, DSP boot, the RC calibration of both RF chips, the synthesizers on the opened channel, then 16384 samples of all four antennas at 6, 18 and 36 dB, into `OPENOFDM/s2_iq4_<MHz>_g<dB>_<time>.bin`. No factory trims, no DC calibration. Receive only. Gate: RC codes near 17 and 16, all four antennas alive, 27 MS/s and centre read from the samples.

Sample layout with four antennas: 8 bytes a sample, int8 I,Q of A0, A1, A2, A3. The AP's capture takes what the L1C's receive set-up dumps; the antenna mask in the request has no effect.

First run (2026-12-22, 5880 MHz, VTX a few metres away): PASS, but the capture read the samples as two 16-bit values, so only A0 and A1 could be recovered from the files. Those two: OFDM cyclic prefix 0.98-0.99 at lag 1024 (27 MS/s confirmed), carrier offset +1.6 kHz modulo the 26.4 kHz subcarrier spacing, A0 near full scale at 36 dB. The `mask=0x0 rc0=0 rc1=0` line is not the RC result: the ant4 AP's reply does not carry the codes. They are read from the mailbox now.

Second run (2026-12-22 19:57, same set-up, all four read correctly): PASS. RC codes 16 and 16 measured on both chips (stock cells held 17 and 16). Level in dB re 1 LSB of 8 bits:

| Gain | A0 | A1 | A2 | A3 |
|---|---|---|---|---|
| 6 dB | 12.4 | 3.7 | -4.3 | -3.1 |
| 18 dB | 24.8 | 13.0 | 7.4 | -2.3 |
| 36 dB | 39.2 | 28.8 | 26.8 | 12.6 |

At 36 dB all four carry the VTX signal (cyclic prefix 0.95-0.99, same symbol timing). The low values at 6 and 18 dB are the 8-bit floor. The stock path, later in the same session, showed a similar spread between its antenna powers (one strong, two 12-14 dB below, one 29 dB below). Open: which physical antenna is which lane (cover test), and the noise floor with the VTX off.

## Picture (`test.txt`: `s2_live = 1`)

The channel is received by the 4-antenna DSP engine under our own radio firmware instead of E3T: `ap_ofdm4.bin`, `cp_ofdm4.bin`, `l1c_ofdm4n.bin`, `dsp_boot.bin`, `dsp_rpc4.bin`. Wide band only. RC calibration on; factory trims and analog DC calibration off. Gate: 5 minutes locked, EVM no more than 1 dB worse than E3T in the same place, no symbol overruns. First run (2026-12-22 20:05, 5880 MHz, 720p60, about 115 s): picture, locked throughout, 0 lost symbols, EVM median -22.8 dB (worst -10.1); earlier E3T runs that day had medians of -15 to -19 dB, not a same-session comparison. The user saw a clearer picture with some half-screen flashes, cause not known. The HUD's -107 dBm is a reporting fault: the AP's band power is about 1 to 2 on its own scale and `run_live_dsp()` turns its square root, cut to an integer 1, into dBm. The 5 minute run was skipped at the user's word (2026-12-22) and is folded into the 10 minute stability run (P8).

Next, `s2_dcoc = 1`: the same with the analog DC calibration. The log line gives the valid mask and the residuals before and after per lane; a lane is marked valid only if it responds to the registers of the RF chip the driver maps it to. Run 2026-12-22 20:16 (about 72 s): DC calibration did nothing, valid mask 0, residuals before [11,12,17,13] and after [17,10,18,14]. No register moved any lane's DC by the driver's threshold of 32, so all were put back to mid-scale. Cause unknown: these registers may not be the DC trim on the N3, the measurement may not see raw DC, or the lane-to-chip map may be wrong. Picture as before (EVM median -22.6 dB, 0 lost symbols, locked); half-screen flashes still there.

## Factory gain trims (2026-12-22)

`amt.bin` of one N3 was read at the G3 offsets (`view/amt_trim.h`): header `SDRH`, steps 20 MHz, four tables that differ per
antenna and hold small values. So the layout appears to match (not checked against DJI's own reader). The LNA-on values are 0
except -1 on two antennas at the bottom of the band, so at 5880 MHz all four trims are really 0. The LNA-bypassed values
are -3 to -6, and the engine does not use them.
