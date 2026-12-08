# Technical notes

## Verified (2026-11-23, KC908U 2025055536; levels and frequencies over USB 2, see also USB 3 below)

References: RF Explorer Signal Generator Combo and Keysight FieldFox N9917B. Everything **over the air**, in the 433, 868 and
2400 MHz bands; the instruments have separate antennas, so the difference of the levels (KC - FF) is arbitrary, only its
constancy counts.

**Receiver**

| Check | Result |
|---|---|
| Frequency, 433.92 to 2475 MHz | KC908U reads 1.03 to 1.04 ppm higher than the FieldFox at all 5 frequencies (none is a calibrated reference) |
| Level, 433.92 MHz, -35 to -10 dBm | KC - FF constant within 0.2 dB from -30 dBm up, 0.3 dB lower at -35 dBm |
| Level, 868.3 MHz, -30 to -10 dBm | constant within 0.1 dB |
| Level, 2.4 GHz | KC - FF changes by 3 dB over the generator's range, but six gain settings of the KC908U agree within about +-1 dB at each level; attributed to the generator, not proven by cable (its notes describe leakage at 2.4 GHz) |
| Spurs of the generator (+-16 kHz) | -32.8 dBc; FieldFox -31 dBc (RBW differs) |
| Attenuator | 1 dB steps, real value up to 1.3 dB smaller than nominal (table in `calibration.py`) |
| Zero span | 100 ms steps of the generator measured as 100 ms, period 300.6 ms; WLAN beacons every 102 ms |
| Broadcast FM | same stations as the FieldFox; pilot tone in the demodulated WAV at 18999.8 Hz, 65 dB above its surroundings |
| Sample loss | see below |
| Sweep 0 to 4.3 GHz, RBW 73 kHz, fast | USB 2: 63 s, USB 3: 16.6 s |
| Flatness at 433.92 MHz, +-0.45 of the rate | 0.2 dB at 10 MS/s, 0.8 dB at 15 to 40 MS/s; image -50 to -85 dBc |

**Transmitter** (433.92 MHz, some checks at 2.45 GHz), seen by the FieldFox:
gain and attenuator linear within 0.2 dB (gain 50 to 70, attenuation 5 to 20), amplitude 6 dB steps within 0.1 dB. Attenuation 15, gain 70,
amplitude 0.5: at 433.92 MHz LO -32 dBc, image -50 dBc; at 2.45 GHz LO -11 dBc, image -19 dBc (gain 60: LO -27, image -36 dBc),
one reading each, WLAN was active in that band. AM 50 %: sidebands -12.0 dBc
(theory -12.04). FM beta 2.405: carrier gone, sidebands as in theory. Two-tone, IQ file, 5 MS/s, automatic stop, stop at
server exit, stop after the process was killed (gone within 1.4 s).

**Not verified:** absolute levels, anything by cable, below 87 MHz, 2.5 to 4.3 GHz (received noise only), USB 2 with driver
1.3.0.10, output above roughly -25 dBm, I/Q orientation of the transmitter below 400 MHz and between 450 MHz and 2.4 GHz (the
vendor's GNU Radio block swaps I and Q at and below 1 GHz on port 1; on this unit that would be wrong at 433.92 MHz),
receiver gain accuracy of LNA steps away from the three measured frequencies, SSB/AM demodulation with real signals.

## Properties

- **Sample rate = the "bandwidth" that is set**, minimum 2 MS/s (smaller values give 2 MS/s). Flat within +-0.42 of it, -2 dB at
  +-0.48. `get_spectrum` uses +-0.42.
- IQ is int16; saturation at +-10727 at every rate, defined as 0 dBFS.
- The instrument executes one command per 25 to 50 ms. Data read too early still belongs to the old setting.
- Zero IF: DC offset and LO leakage in the centre. Narrow measurements tune the LO 5 % of the rate beside the signal; wide
  sweeps cover each frequency from two LO positions (`fast`: from one, interpolating the centre).
- The strong signal at 0 Hz is the instrument's own LO.
- With synchronous reads samples get lost from 2.5 MS/s. A queue of 16 overlapped transfers in stream mode is far better.
- IQ image: typically -50 to -70 dBc, briefly only -30 to -40 dBc right after a gain change (tracking calibration).
- LNA 40 dB compresses early (input IP3 about -42 dBm, manual 1.6). Automatic gain uses it only below -62 dBm, and never in
  stitched sweeps. Strong signals outside the captured band are not seen by the automatic gain.
- Two independent estimates give K = 20 dB (level in dBm = dBFS + K - gain): noise figure 13 dB from the manual (17 to 25 dB in
  quiet bands) and the comparison with the FieldFox.
- **A dead host does not end a transmission**: the last sample is held, i.e. a carrier at the LO frequency. Connecting again
  does not end it, `0x87` does.

## USB 3 and the FTDI driver

Gaps in a received carrier (phase jumps), 30 s per rate, 15 to 24 reads:

| MS/s | 5 | 10 | 12.5 | 15 | 20 | 25 | 40 |
|---|---|---|---|---|---|---|---|
| driver 1.3.0.2 | 0 | 0 | 0 | 0 | 6 | 140 | 610 |
| driver 1.3.0.10 | - | 4 | - | 2 | 5 | 83 | 461 |

The gaps follow the boundaries of the transfers; the instrument buffers only about 0.1 ms at 40 MS/s. Other transfer sizes, queue
depths and thread priorities do not help, without stream mode it is far worse. Hence 15 MS/s for measurements (gaps do little
harm there), 40 MS/s only for `fast` sweeps. The long test is needed: 2 s tests showed no gaps up to 30 MS/s.

- Driver 1.3.0.2 with USB 3: `FT_AbortPipe` (and a killed process) can hang in the kernel until the cable is pulled; fixed by FTDI in
  1.3.0.8. The server avoids aborts anyway: it lets queued transfers finish before STOP, and bounds every wait.
- Opening and closing the device makes it **re-enumerate** now and then on USB 3 (about every 2nd to 20th time; not while idle, not while
  open). Therefore the connection is kept, checked before use, and opening is retried for 10 s.
- With 1.3.0.10: 60 + 40 receptions without error over a kept connection. Once in the transmit tests a command failed with
  FT_OTHER_ERROR (nothing was emitted, the next call worked). Measurements are repeated once after such an error, transmissions not.
- After a process was killed while receiving, the first reception times out (3 s) and the second works (8 of 8, 2 to 40 MS/s).
- The WinUSB variant of the driver (1.4.x, `FTD3XXWU.dll`) was not tried; HDSDR would not find the device with it.

## Protocol

From the [KC908 PC API reference](https://deepace.net/support/) (kcsdr developer reference, 2026-10-23); checked against the
vendor DLL capture in https://github.com/AlexandreRouma/libkcsdr. The code here is an independent implementation, because the
vendor sources have no licence.

- FT601, FT600 FIFO mode, 2 channels: OUT 0x02 commands, IN 0x82 replies, IN 0x83 / OUT 0x03 IQ. The configuration in the
  chip is already right (clock 0, mode 1, channels 1); the vendor library rewrites it if optional features differ, this server does not.
- Command: 200 bytes: 4 zero bytes, length (uint16, 12 + data), 0x8000, command (uint32), data, zeros.

| Command | RX | TX | Data |
|---|---|---|---|
| port | 01 | 81 | uint8 1, 2 |
| frequency | 02 | 82 | uint64 Hz |
| attenuation | 03 | 83 | uint8 dB |
| IF gain / TX gain | 04 | 84 | uint8 dB, 0-30 / 0-89 |
| bandwidth = sample rate | 05 | 85 | uint32 Hz |
| start, stop | 06, 07 | 86, 87 | |
| LNA | 08 | | int8 -1, 0, 1 = 0, 20, 40 dB |
| connect, disconnect | 09, 0A | | |
| serial number, name and ranges | 41, 42 | | reply after the magic `efcdab8967452310`: 8-byte header, command, text / structure |
| factory calibration | C0 | | **never sent** |

- `0x40` (name) is not answered. The reply to `0x42` carries command 0x41 and may come one block late.
- TX samples: int16 I, Q with 12 significant bits, left aligned; the vendor limits the amplitude to 1300.
- Network mode (TCP 60907) exists in the vendor sources but has no IQ stream; not used.

Sources: https://deepace.net/support/,
https://deepace.net/wp-content/uploads/2026/10/KC908_User_Manual_May2026_20260602.pdf,
https://deepace.net/wp-content/uploads/2020/10/KC908_Manual_on_Connecting_Opensource_Radio_Platf.pdf
