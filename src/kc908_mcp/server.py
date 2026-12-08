"""MCP tools for the Deepace MEASALL KC908U."""

import atexit
import functools
import os
import sys
import time
from pathlib import Path
from typing import Literal

from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp_types import ToolAnnotations

from . import d3xx, dsp
from .calibration import Calibration
from .device import KC908, STOP, TX, KcError
from .radio import Radio, parse_gain

INDEX = int(os.environ.get("KC908_INDEX", "0"))
MAX_DRIVE = float(os.environ.get("KC908_TX_MAX_DRIVE_DB", "60"))
TX_ENABLED = os.environ.get("KC908_TX_ENABLED", "1").lower() in ("1", "true", "yes")

mcp = MCPServer(
    name="kc908u",
    instructions=(
        "Controls a Deepace MEASALL KC908U handheld receiver / real-time spectrum analyzer / signal source over USB as an IQ "
        "transceiver (100 kHz to 4.3 GHz): port 2 (right) = receiver, port 1 (left) = source. Start with get_status. The "
        "instrument must be in FUNC -> Remote Mode ('Waiting for connection') and connected with its left USB 3.0 port. "
        "All measurements are computed on this PC: get_spectrum (with peak list), measure_channel, analyze_modulation, "
        "power_vs_time, demodulate_audio, capture_iq. Gain is automatic unless attenuation_db, lna_db and if_db are all "
        "given. LEVELS: absolute dBm are only an estimate (about +-10 dB) until calibrate is run with a known signal near "
        "the frequency; always pass on the level_note. Relative levels are good. A report of OVERLOAD means wrong data. "
        "Wide sweeps take about 0.12 s per 5.5 MHz (USB 3; fast=true: 33 MHz) or 4 MHz (USB 2; fast=true: 8 MHz). SAFETY: port 2 takes +10 dBm continuously at most; warn the user "
        "about stronger signals. transmit and transmit_iq_file EMIT RF from port 1 immediately: before the first use ask "
        "the user what is connected; with an antenna only licence-exempt bands at low power are acceptable (the user is "
        "responsible). No duplex: while transmitting nothing can be received. Call tx_off when done. Frequencies in Hz."
    ),
)

READ = ToolAnnotations(read_only_hint=True, destructive_hint=False)
SAFE = ToolAnnotations(read_only_hint=False, destructive_hint=False)
ACTIVE = ToolAnnotations(read_only_hint=False, destructive_hint=True)

_kc = KC908(INDEX)
_radio = Radio(_kc, Calibration())


def tool(annotations: ToolAnnotations):
    """Register a tool; every exception reaches the AI client with its real message."""

    def deco(fn):
        @functools.wraps(fn)
        def wrapper(*a, **k):
            try:
                try:
                    return fn(*a, **k)
                except d3xx.D3xxError:
                    if not annotations.read_only_hint:
                        raise
                    return fn(*a, **k)  # a measurement may be repeated after a short interruption of the USB link
            except ToolError:
                raise
            except (KcError, d3xx.D3xxError, FileNotFoundError) as e:
                raise ToolError(str(e)) from e
            except Exception as e:  # noqa: BLE001
                raise ToolError(f"{type(e).__name__}: {e}") from e

        return mcp.tool(annotations=annotations)(wrapper)

    return deco


def out_path(path: str, suffix: str, overwrite: bool, *more: str) -> Path:
    p = Path(path).expanduser()
    if not p.is_absolute():
        raise KcError("Use an absolute path")
    if p.suffix.lower() != suffix:
        p = p.with_name(p.name + suffix)
    if not p.parent.is_dir():
        raise KcError(f"The directory {p.parent} does not exist")
    for q in (p, *(p.with_suffix(s) for s in more)):
        if q.exists() and not overwrite:
            raise KcError(f"{q} exists; use overwrite=true or another name")
    return p


@tool(READ)
def get_status() -> dict:
    """Connection, serial number, frequency ranges, USB speed and sample rate limit, transmitter state, calibration."""
    out: dict = {"usb_device": _kc.usb(), "tx_enabled": TX_ENABLED, "tx_max_drive_db": MAX_DRIVE}
    cal = _radio.cal.data
    out["calibration"] = {"rx_level_hz": sorted(float(f) for f in cal["rx"]), "tx_level_hz": sorted(float(f) for f in cal["tx"]),
                          "reference_ppm": cal["ppm"], "file": str(_radio.cal.path)}
    if _kc.last_tx_end:
        out["last_transmission_ended_by"] = _kc.last_tx_end
    tx = _kc.transmitting
    if tx is not None:
        return out | {"transmitting": tx}
    out["transmitting"] = False
    with _kc.session() as s:
        ident = s.identify()
        ident = {k: v for k, v in ident.items() if k in ("serial", "name", "port2_rx_hz", "port1_tx_hz")}
        out |= {"instrument": ident} | s.dev.versions() | {"usb_bridge": s.dev.chip_config()}
    out["max_sample_rate"], out["recommended_max_sample_rate"] = _kc.max_rate(), _kc.stream_rate()
    if _kc.max_rate() < 40e6:
        out["hint"] = "USB 2 connection: a USB 3 cable and port (try turning the USB-C plug) would allow more bandwidth and faster sweeps"
    return out


@tool(READ)
def get_spectrum(
    start_hz: float | None = None, stop_hz: float | None = None, center_hz: float | None = None, span_hz: float | None = None,
    rbw_hz: float | None = None, averages: int = 10, detector: Literal["average", "peak"] = "average", fast: bool = False,
    attenuation_db: int | None = None, lna_db: int | None = None, if_db: int | None = None, peaks: int = 10,
    excursion_db: float = 8, threshold_dbm: float | None = None, include_points: bool = False, max_points: int = 400,
    save_csv_path: str | None = None, overwrite: bool = False,
) -> dict:
    """Measure a spectrum on port 2 and list its peaks.

    Give start/stop or center/span. averages: FFT frames per segment (more = smoother, or a longer peak hold);
    detector=peak keeps the maximum of all frames (bursts). The RBW is rounded down to the FFT grid.
    Spans up to about 5.5 MHz (3.7 MHz with USB 2) are measured in one piece, wider ones are stitched; fast=true is 2 (USB 2)
    to 6 (USB 3) times faster but may show artefacts (LO, image lines) in the middle of segments.
    """
    if center_hz is not None and span_hz is not None:
        start_hz, stop_hz = center_hz - span_hz / 2, center_hz + span_hz / 2
    if start_hz is None or stop_hz is None:
        raise KcError("Give start_hz and stop_hz, or center_hz and span_hz")
    path = out_path(save_csv_path, ".csv", overwrite) if save_csv_path else None
    r = _radio.spectrum(start_hz, stop_hz, rbw_hz, averages, detector, parse_gain(attenuation_db, lna_db, if_db), fast)
    x, y = r.pop("x"), r.pop("y")
    out = {"start_hz": start_hz, "stop_hz": stop_hz, "unit": "dBm", "detector": detector, "averages": averages,
           "rbw_hz": round(r["rbw_hz"], 2), "points": len(x), "sample_rate": r["rate"], "segments": r["segments"],
           "seconds": r["seconds"], "gain": r["gain"], "level_note": r["level_note"],
           "noise_median_dbm": round(float(dsp.np.median(y)), 2), "max_dbm": round(float(y.max()), 2),
           "max_at_hz": round(float(x[y.argmax()]), 1),
           "peaks": [{"frequency_hz": round(p["x"], 1), "dbm": p["level"]}
                     for p in dsp.find_peaks(x, y, peaks, excursion_db, threshold_dbm, 2 * r["rbw_hz"])]}
    if r["overload_at_hz"]:
        out["OVERLOAD"] = f"saturated in {len(r['overload_at_hz'])} segment(s), first at LO {r['overload_at_hz'][0]:.0f} Hz: reduce the gain"
    if include_points:
        out["trace"] = dsp.decimate_minmax(x, y, max_points)
    if path:
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write("frequency_hz,dbm\n")
            fh.writelines(f"{a:.2f},{b:.3f}\n" for a, b in zip(x, y))
        out["csv"] = str(path)
    return out


@tool(READ)
def measure_channel(
    center_hz: float, bandwidth_hz: float = 100e3, duration_s: float = 0.1, attenuation_db: int | None = None,
    lna_db: int | None = None, if_db: int | None = None,
) -> dict:
    """Channel power, density, peak power, crest factor, 99 % occupied bandwidth and the exact frequency of the strongest line."""
    return _radio.measure_channel(center_hz, bandwidth_hz, duration_s, parse_gain(attenuation_db, lna_db, if_db))


@tool(READ)
def analyze_modulation(
    center_hz: float, bandwidth_hz: float = 25e3, duration_s: float = 0.2, attenuation_db: int | None = None,
    lna_db: int | None = None, if_db: int | None = None,
) -> dict:
    """AM depth, FM deviation, modulation frequency and carrier frequency of the signal in a channel.

    Only meaningful for one signal well above the noise; the bandwidth must contain the whole signal and nothing else.
    """
    return _radio.modulation(center_hz, bandwidth_hz, duration_s, parse_gain(attenuation_db, lna_db, if_db))


@tool(READ)
def power_vs_time(
    center_hz: float, bandwidth_hz: float = 1e6, duration_s: float = 0.05, threshold_dbm: float | None = None,
    attenuation_db: int | None = None, lna_db: int | None = None, if_db: int | None = None, max_points: int = 200,
) -> dict:
    """Zero span: power in a channel versus time, with burst statistics (width, period, duty cycle).

    Without threshold_dbm a threshold is chosen when there are clear bursts. The trace is [s, dBm].
    """
    r = _radio.power_vs_time(center_hz, bandwidth_hz, duration_s, parse_gain(attenuation_db, lna_db, if_db), threshold_dbm)
    x, y = r.pop("x"), r.pop("y")
    return r | {"trace": dsp.decimate_minmax(x, y, max_points)}


@tool(READ)
def demodulate_audio(
    center_hz: float, mode: Literal["am", "fm", "wfm", "usb", "lsb"], path: str, duration_s: float = 5.0,
    bandwidth_hz: float | None = None, overwrite: bool = False, attenuation_db: int | None = None, lna_db: int | None = None,
    if_db: int | None = None,
) -> dict:
    """Receive and demodulate for a while and write a mono 48 kHz WAV file (level normalised).

    Default bandwidths: am 8 kHz, fm 12.5 kHz, wfm 200 kHz, usb/lsb 6 kHz (audio up to half of it; center = carrier).
    At most 10 s.
    """
    bw = bandwidth_hz or {"am": 8e3, "fm": 12.5e3, "wfm": 200e3, "usb": 6e3, "lsb": 6e3}[mode]
    p = out_path(path, ".wav", overwrite)
    return _radio.demodulate(center_hz, mode, bw, duration_s, p, parse_gain(attenuation_db, lna_db, if_db))


@tool(READ)
def capture_iq(
    center_hz: float, path: str, sample_rate: float = 5e6, duration_s: float = 0.5, overwrite: bool = False,
    attenuation_db: int | None = None, lna_db: int | None = None, if_db: int | None = None,
) -> dict:
    """Record IQ to a SigMF file pair (.sigmf-data int16 I,Q and .sigmf-meta).

    sample_rate 2e6 to 40e6 (10e6 with USB 2). No gaps were found at 5e6, rare ones up to 20e6, many above; the usable bandwidth is about 84 % of it. 4 bytes per sample. A line at
    center_hz itself may be the LO/DC artefact of the receiver.
    """
    p = out_path(path, ".sigmf-data", overwrite, ".sigmf-meta")
    return _radio.capture(center_hz, sample_rate, duration_s, p, parse_gain(attenuation_db, lna_db, if_db))


@tool(SAFE)
def calibrate(
    kind: Literal["rx_level", "tx_level", "frequency"], frequency_hz: float, known_dbm: float | None = None,
    tx_gain_db: int | None = None, tx_attenuation_db: int | None = None, tx_amplitude: float = 1.0,
) -> dict:
    """Store a calibration point; ask the user first, it changes all later results.

    rx_level: an unmodulated carrier of known_dbm at port 2 at frequency_hz (by cable) is measured.
    frequency: a carrier with the accurately known frequency_hz is measured; corrects the reference for RX and TX.
    tx_level: known_dbm was measured at port 1 (other instrument) for these transmit settings; nothing is emitted.
    A level point is used within +-15 % of its frequency.
    """
    if kind == "frequency":
        return _radio.calibrate_frequency(frequency_hz)
    if known_dbm is None:
        raise KcError("known_dbm is required")
    if kind == "rx_level":
        return _radio.calibrate_level(frequency_hz, known_dbm)
    if tx_gain_db is None or tx_attenuation_db is None:
        raise KcError("tx_gain_db and tx_attenuation_db are required")
    return _radio.calibrate_tx(frequency_hz, known_dbm, tx_gain_db, tx_attenuation_db, tx_amplitude)


def _tx_allowed() -> None:
    if not TX_ENABLED:
        raise KcError("Transmitting is disabled (KC908_TX_ENABLED=0)")


@tool(ACTIVE)
def transmit(
    frequency_hz: float, gain_db: int, duration_s: float, attenuation_db: int = 31,
    waveform: Literal["cw", "am", "fm", "two_tone"] = "cw", modulation_hz: float = 1000, am_depth_pct: float = 50,
    fm_deviation_hz: float = 5000, offset_hz: float = 100e3, amplitude: float = 0.7, sample_rate: float = 2e6,
) -> dict:
    """EMIT RF from port 1 (left) NOW, for duration_s at most (then it stops by itself).

    Level = K + gain_db (0-89) - attenuation_db (0-31) + 20 log10(amplitude); K is about -78 dBm, uncalibrated +-15 dB.
    Start low (e.g. gain 50, attenuation 31) and measure. offset_hz keeps the signal away from the LO leakage: the
    LO is tuned to frequency_hz - offset_hz, the signal is at frequency_hz. Weak residual lines appear at the LO and
    at LO - offset. modulation_hz: AM/FM tone or two-tone spacing. All frequencies are rounded to sample_rate/131072.
    """
    _tx_allowed()
    return _radio.transmit(frequency_hz, waveform, gain_db, attenuation_db, amplitude, duration_s, modulation_hz, am_depth_pct,
                           fm_deviation_hz, offset_hz, sample_rate, MAX_DRIVE)


@tool(ACTIVE)
def transmit_iq_file(
    path: str, frequency_hz: float, sample_rate: float, gain_db: int, duration_s: float, attenuation_db: int = 31,
    amplitude: float = 0.7,
) -> dict:
    """EMIT an IQ file (int16 I,Q little-endian, e.g. .sigmf-data) from port 1 NOW, repeated until duration_s has elapsed.

    The file is normalised to its peak, then scaled by amplitude; its length is cut to a multiple of 16384 samples.
    frequency_hz is the centre (0 Hz in the file).
    """
    _tx_allowed()
    p = Path(path)
    if not p.is_file():
        raise KcError(f"{p} does not exist")
    return _radio.transmit_file(frequency_hz, p, sample_rate, gain_db, attenuation_db, amplitude, duration_s, MAX_DRIVE)


@tool(SAFE)
def tx_off() -> dict:
    """Stop transmitting. Also stops a transmission left over by a crashed program."""
    r = _kc.tx_off()
    if not r["was_transmitting"]:
        with _kc.session() as s:
            s.command(STOP | TX)
            time.sleep(0.05)
        r["stop_command_sent"] = True
    return r


@tool(SAFE)
def disconnect() -> dict:
    """Release the instrument for other programs. Without this the connection is kept for 60 s after the last call."""
    _kc.disconnect()
    return {"connected": False}


def _shutdown() -> None:
    try:
        _kc.tx_off("server exit")
        _kc.disconnect()
    except Exception as e:  # noqa: BLE001
        print(f"The transmitter could not be stopped: {e}", file=sys.stderr)


def main() -> None:
    atexit.register(_shutdown)
    try:
        mcp.run()
    finally:
        _shutdown()


if __name__ == "__main__":
    main()
