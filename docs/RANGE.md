# Range: what limits the DSP engine, and what can be tried

OpenOFDM only receives, so range here means how weak and how unsteady a signal may get before the picture breaks up.
**Everything on this page is simulated** with [`test/range_sim.cpp`](../test/range_sim.cpp); none of it has been measured
on the goggles. The simulation runs the radio chip's own C sources (AP and CP) and the viewer's half on made-up 720p60
pictures through four independently fading antennas, next to a receiver that knows the channel exactly ("ideal"). It has
no interference, no analog front end and no processor load.

## Standing still or slow

The demodulator is within some 0.4 dB of the ideal receiver, so better software there can win next to nothing. What is new since
v0.2.2 is at the very edge: symbols the radio chip stays locked to, at 10 Hz of Doppler (0.5 m/s):

| Signal to noise per antenna | v0.2.2 | v0.2.3 |
|---|---|---|
| -2 dB | 84.8 % | 100 % |
| 0 dB | 96.7 % | 100 % |
| 2 dB | 99.7 % | 100 % |

At those levels most blocks of the picture are broken all the same (89 % at -2 dB, 75 % at 0 dB, 33 % at 4 dB): 16-QAM without
an error-correcting code cannot do better. It helps the picture come back, not to look good.

## Moving

This is where range is lost: the weights are three to five banks old when they are used. Luma blocks with a wrong bit in their
length codes, before Glitch cleanup (150 Hz of Doppler is about 8 m/s, 300 Hz about 16 m/s at 5.8 GHz):

| Doppler, signal per antenna | `Faster` (default) | `Faster + corrected` | `Steadier (short) + corrected` |
|---|---|---|---|
| 150 Hz, 4 dB | 49.6 % | 40.0 % | 33.9 % |
| 150 Hz, 6 dB | 31.3 % | 20.7 % | 15.9 % |
| 150 Hz, 8 dB | 17.0 % | 8.5 % | 5.7 % |
| 150 Hz, 10 dB | 8.1 % | 2.8 % | 1.6 % |
| 300 Hz, 6 dB | 61.7 % | 40.0 % | 18.8 % |
| 300 Hz, 10 dB | 41.3 % | 12.5 % | 2.5 % |
| **Added latency** | none | none | 0.31 ms |

At 150 Hz that is the picture `Faster` gives with about 1 to 2 dB (`Faster + corrected`) or 2 to 2.5 dB (`Steadier (short) +
corrected`) more signal. At 300 Hz more signal does not help `Faster` much, the other two it does. Both come with the
radio images of v0.2.3, off by default, and **have never run on the radio**: whether its processors keep up is not known. When they
do not, the overrun guard turns the following weights off, and the correction with them.

## Trying it on the bench

One line in `dev.conf` ([SETTINGS.md](SETTINGS.md#development-devconf)), then open the channel again:

```
weights=Faster + corrected
```

or `weights=Steadier (short) + corrected`. First look at a strong, still signal: the log's `ovr` and `rlost` must not grow and the
picture must be as clean as with the default. Then compare at a weak one, the same place, channel and transmitter
settings each time, still and while the transmitter is moved.

The radio's VCO, RX tank and LNA are now tuned for the chosen channel instead of for R8. How many dB that brings is not known; it should
show most on the channels furthest from R8, by comparing with v0.2.2 on the same channel.

The radio files behind these settings, rebuilt from this repository with Android NDK r28c (28.2.13676358), are byte for byte the ones
in `assets/`: this says that they are what the sources say, not that they work on the radio.

| `weights` | AP | CP |
|---|---|---|
| `Faster` (default) | `ap_ofdm4f2.bin` (`ap`) | `cp_ofdm4g2.bin` (`cp-fast`) |
| `Faster + corrected` | `ap_ofdm4h2.bin` (`ap-refine`) | `cp_ofdm4g2.bin` (`cp-fast`) |
| `Steadier (short) + corrected` | `ap_ofdm4s8h.bin` (`ap-steady8-refine`) | `cp_ofdm4s8.bin` (`cp-steady8`) |

In brackets the target of `ant4/hook/build_ap_ofdm.py --toolchain ndk`. All three also load `dsp_boot.bin` and `dsp_rpc4.bin`, which
`ant4/dsp/build_dsp.py` rebuilds byte for byte.

## Not done

- The narrow band (540p60, `E3T` only) lets in about 2 dB less noise than the wide one. `DSP` cannot receive it.
- The radio chip hands over hard decisions with coarse doubts. Decoding the blocks' length codes from soft values, with what an
  encoder can produce, might win something; not tried.
- earlynerd's per-antenna gain trims and calibration (2ddbbad) are not in `ant4`.
