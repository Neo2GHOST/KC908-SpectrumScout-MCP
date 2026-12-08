# KC908 SpectrumScout MCP — AI control of Deepace / MEASALL KC908 real-time spectrum analyzers

<p align="center">
  <img src="docs/images/deepace-kc908u.jpg" alt="Deepace MEASALL KC908U spectrum analyzer (100 kHz – 4 GHz) receiving an FM broadcast station" width="480">
</p>

<p align="center"><sub>Deepace MEASALL KC908U spectrum analyzer (100 kHz – 4 GHz) receiving an FM broadcast station — the instrument this server was developed and tested on. Photo: Neo2GHOST.</sub></p>

**KC908 SpectrumScout** is a [Model Context Protocol (MCP)](https://modelcontextprotocol.io) server that uses a
**Deepace MEASALL KC908U** handheld receiver / real-time spectrum analyzer / signal source as a USB 3.0 IQ transceiver
(100 kHz – 4.3 GHz). All signal processing runs on the PC, so the AI gets laboratory-style measurements:

- **Spectrum** of any span with a peak list (`get_spectrum`), wide sweeps stitched automatically.
- **Channel power**, power density, peak power, crest factor and 99 % occupied bandwidth (`measure_channel`).
- **Modulation analysis**: AM depth, FM deviation, modulation and carrier frequency (`analyze_modulation`) and **power versus time** for bursts (`power_vs_time`).
- **Audio demodulation** (AM, FM, WFM, USB, LSB) to a WAV file (`demodulate_audio`) and **IQ recording** (`capture_iq`).
- **Transmission** of a carrier or an IQ file from the source port (`transmit`, `transmit_iq_file`, `tx_off`).
- **Level calibration** against a known signal (`calibrate`); uncalibrated absolute levels are clearly flagged.

Uses the FTDI FT601 D3XX driver (download `FTD3XX.dll` from FTDI). Verification results and protocol details:
[docs/NOTES.md](docs/NOTES.md).

## Compatible instruments

| Instrument | Status |
|---|---|
| **Deepace MEASALL KC908U** (100 kHz – 4.3 GHz, USB 3.0 Remote Mode, firmware above V1.0.5) | ✅ **Verified** |
| Deepace KC908 (other hardware versions, e.g. 10.8 GHz / 18.6 GHz) | ⚠️ Untested / needs work — same "kcsdr" Remote Mode protocol family; frequency limits and gain tables differ |
| MEASALL KC908V (100 kHz – 6 GHz "lite") | ⚠️ Untested / needs work |
| MYDEL KC908A (10.8 GHz) | ⚠️ Untested / needs work |

Untested instruments are listed because they share the same protocol or SCPI command set. Reports and pull requests from owners of these instruments are welcome.

---

## Technical documentation (KC908U MCP server)

MCP server that lets an AI assistant use a Deepace MEASALL **KC908U** over USB as an IQ transceiver: spectrum, channel and
modulation measurements, demodulation, IQ recording and transmission. All processing runs on the PC.

| Item | Value |
|---|---|
| Instrument | KC908U, 100 kHz to 4.3 GHz; port 2 (right) = receiver, port 1 (left) = source |
| Connection | left USB 3.0 port (FTDI FT601, `0403:601F`); also works with USB 2, then up to 10 MS/s. It sometimes comes up as USB 2 (see get_status): turn the USB-C plug, or try another cable or port |
| On the instrument | FUNC -> **Remote Mode** -> ENTER ("Waiting for connection"); do not press back. Firmware above V1.0.5 |
| Runtime | project virtual environment `.venv`, 64-bit Windows |

## Installation

1. FTDI D3XX driver **1.3.0.10** (administrator), "WHQL certified", from
   [ftdichip.com](https://ftdichip.com/drivers/d3xx-drivers/) (download it in a browser):
   `pnputil /add-driver <...>\x64\ftdibus3.Inf /install`
   (undo: `pnputil /delete-driver <oemNN.inf> /uninstall`; on this PC it is `oem280.inf`).
   Do not use 1.3.0.2, to which the Deepace guide links: with USB 3 it hangs until the cable is pulled
   (on this PC it is still in the driver store as `oem28.inf`).
2. `vendor\FTD3XX.dll` (x64): from `lib/ftdi_usb30/win/x64` of the
   [KC908 PC API reference](https://deepace.net/support/), or from FTDI. Not in git (proprietary).
3. ```sh
   cd "C:\path\to\KC908-SpectrumScout-MCP"
   python -m venv .venv
   .venv\Scripts\python -m pip install -e ".[dev]"
   .venv\Scripts\python -m pytest
   claude mcp add --scope user kc908u -- "C:\path\to\KC908-SpectrumScout-MCP\.venv\Scripts\python.exe" -m kc908_mcp
   ```

The connection is kept for 60 s after the last call; `disconnect` releases the instrument at once for other programs.

Other MCP clients: see [config/mcp.example.json](config/mcp.example.json). Restart the client after code changes. Close HDSDR
and other programs that use the KC908.

| Variable | Default | Meaning |
|---|---|---|
| `KC908_TX_ENABLED` | `1` | `0` = refuse to transmit |
| `KC908_TX_MAX_DRIVE_DB` | `60` | limit of gain - attenuation + amplitude; 60 is roughly -18 dBm, 89 full output (+10 dBm) |
| `KC908_CALIBRATION` | `data/calibration.json` | calibration file |
| `KC908_D3XX_DLL` | `vendor/FTD3XX.dll` | FTDI library |
| `KC908_INDEX` | `0` | which FT60x device |

## Levels

The instrument does not calibrate the IQ data it sends. Without calibration absolute levels are **estimates (about +-10 dB,
transmit +-15 dB)**; results say so in `level_note`. Relative levels are good (a few tenths of a dB to about 1 dB).
For absolute levels connect a known signal by cable to port 2 and run `calibrate` (valid +-15 % around its frequency).

## Safety

- Port 2: at most +10 dBm continuously (0 dBm below 100 kHz), +20 dBm for a short time.
- `transmit` and `transmit_iq_file` **emit RF at once**; `duration_s` is mandatory. The carrier also ends with `tx_off` and when
  the server exits. If the server process dies, the KC908 itself would go on transmitting a carrier; a helper process stops it
  within about 2 s, and every new connection sends the stop command. If the PC crashes or the cable is pulled, leave
  Remote Mode on the instrument.
- With an antenna transmit only where and as strongly as you may.
- The factory calibration command (`0xC0`) and the configuration memory of the USB chip are never written.

## Tools

| Tool | Purpose |
|---|---|
| `get_status` | connection, serial number, USB speed, transmitter, calibration |
| `get_spectrum` | spectrum 0 to 4.3 GHz with peak list, CSV export |
| `measure_channel` | channel power, peak, crest factor, occupied bandwidth, exact carrier frequency |
| `analyze_modulation` | AM depth, FM deviation, modulation frequency |
| `power_vs_time` | zero span, burst statistics |
| `demodulate_audio` | AM, FM, broadcast FM, USB, LSB to WAV |
| `capture_iq` | IQ to SigMF files |
| `transmit`, `transmit_iq_file`, `tx_off` | CW, AM, FM, two-tone, IQ file |
| `calibrate` | store level and frequency calibration points |
| `disconnect` | release the instrument |

No duplex: nothing can be received while transmitting.

## Examples

- "Show 430-440 MHz with the KC908 and list the peaks."
- "What is the exact frequency and occupied bandwidth of the signal at 868.3 MHz?"
- "Record 2 s of IQ at 98 MHz with 10 MS/s."
- "Emit 433.92 MHz FM, 1 kHz tone, 5 kHz deviation at about -30 dBm for 20 s."

Verification results and protocol details: [docs/NOTES.md](docs/NOTES.md).

## License

[MIT](LICENSE) © 2026 Neo2GHOST. Third-party trademarks and product names belong to their owners; this project is not
affiliated with or endorsed by any instrument manufacturer.
