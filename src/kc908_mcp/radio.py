"""Measurements on top of the device driver."""

import json
import math
import time
import wave
from pathlib import Path

import numpy as np

from . import dsp
from .calibration import K_ESTIMATE_DB, Calibration, gain_db
from .device import CLIP, KC908, LADDER, MIN_RATE, SWEEP_TOP, KcError, Receiver, RxGain, Transmitter, to_complex, tx_words

MIN_HZ, MAX_HZ = 100e3, 4.3e9
USABLE, DC_GUARD = 0.42, 0.05  # usable part of the sample rate on each side; guard around DC (zero-IF receiver)
OVERLOAD = 0.97
RATES = (2e6, 2.5e6, 4e6, 5e6, 8e6, 10e6, 15e6, 25e6, 40e6)
MAX_SWEEP_S = 300.0
MAX_CAPTURE_SAMPLES = 100_000_000
TX_MIN_HZ, TX_MAX_HZ = 100e3, 4.3e9
MAX_TX_S = 3600.0


def check_freq(hz: float, name: str, lo: float = MIN_HZ, hi: float = MAX_HZ) -> float:
    if not math.isfinite(hz) or not lo <= hz <= hi:
        raise KcError(f"{name}={hz:.12g}: the range is {lo:g} to {hi:g} Hz")
    return float(hz)


def peak_level(raw: np.ndarray) -> float:
    """Largest |I| or |Q| relative to saturation."""
    return float(max(int(raw.max()), -int(raw.min()))) / CLIP


def parse_gain(attenuation_db, lna_db, if_db) -> RxGain | None:
    """None = auto."""
    given = [v is not None for v in (attenuation_db, lna_db, if_db)]
    if not any(given):
        return None
    if not all(given):
        raise KcError("Give all of attenuation_db, lna_db, if_db, or none of them (automatic gain)")
    return RxGain(int(attenuation_db), int(lna_db), int(if_db))


def wanted_step(g: RxGain, pk: float, hz: float, top: int) -> int:
    """Index of the ladder step that suits a peak level seen with gain g."""
    level = 20 * math.log10(max(pk, 1e-6)) + K_ESTIMATE_DB - gain_db(g, hz)
    best = max(i for i, (_, limit) in enumerate(LADDER) if level < limit)
    if pk >= OVERLOAD:  # the true level is unknown, but higher
        total = [x.total for x, _ in LADDER]
        lower = [i for i, t in enumerate(total) if t <= g.total - 15]
        best = min(best, max(lower, default=0))
    return min(best, top)


def autorange(rx: Receiver, hz: float, top: int = len(LADDER) - 1, seconds: float = 0.04) -> int:
    """Choose, set and return a ladder step for the signals in the captured band."""
    i, seen = min(5, top), set()
    rx.regain(LADDER[i][0])
    while i not in seen:
        seen.add(i)
        want = wanted_step(LADDER[i][0], peak_level(rx.read_raw(int(rx.rate * seconds))), hz, top)
        if want == i:
            break
        i = min(want, min(seen)) if want in seen else want  # never go back up
        rx.regain(LADDER[i][0])
    return i


def pick_rate(min_rate: float, top: float) -> float | None:
    return next((r for r in RATES if r >= min_rate and r <= top), None)


def segments(start: float, stop: float, top_rate: float, fast: bool) -> tuple[float, list[float], bool]:
    """(rate, LO frequencies, offset_tuned). Offset tuning keeps the span on one side of the LO."""
    span = stop - start
    rate = pick_rate(span / (USABLE - DC_GUARD), top_rate)
    if rate is not None:
        lo = start - DC_GUARD * rate if start - DC_GUARD * rate >= MIN_HZ else stop + DC_GUARD * rate
        return rate, [lo], True
    step = (2 * USABLE if fast else USABLE - DC_GUARD) * top_rate
    half = USABLE * top_rate
    first = start + half
    if fast:
        n = max(1, math.ceil((span - 2 * half) / step) + 1)
        return top_rate, [first + k * step for k in range(n)], False
    first = max(start - DC_GUARD * top_rate, MIN_HZ)
    n = math.ceil((stop - first - half) / step) + 1
    return top_rate, [first + k * step for k in range(max(n, 1))], False


class Radio:
    def __init__(self, kc: KC908, cal: Calibration):
        self.kc, self.cal = kc, cal
        kc.ppm = float(cal.data["ppm"])

    # -- spectrum -------------------------------------------------------------------------------
    def spectrum(self, start: float, stop: float, rbw: float | None, averages: int, detector: str, gain: RxGain | None,
                 fast: bool) -> dict:
        check_freq(start, "start_hz", 0)
        check_freq(stop, "stop_hz")
        if stop - start < 1000:
            raise KcError("The span must be at least 1 kHz")
        if not 1 <= averages <= 10_000:
            raise KcError("averages: 1 to 10000")
        rate, los, offset_tuned = segments(start, stop, self.kc.max_rate() if fast else self.kc.stream_rate(), fast)
        rbw = rbw or min(max((stop - start) / 300, 10.0), rate / 100)
        nfft = dsp.fft_size(rate, rbw)
        if nfft > 1 << 22:
            raise KcError(f"rbw_hz={rbw:g} is too small for this span; at least {dsp.RBW_BINS * rate / (1 << 22):.3g}")
        rbw = dsp.RBW_BINS * rate / nfft
        per = (nfft + (averages - 1) * nfft / 2) / rate + 0.12
        if per * len(los) > MAX_SWEEP_S:
            raise KcError(f"This sweep would take about {per * len(los):.0f} s (limit {MAX_SWEEP_S:g} s): reduce the span or "
                          "averages, increase rbw_hz, or use fast=true")
        grid = None
        t0 = time.perf_counter()
        overload, used = [], set()
        with self.kc.session() as s:
            first = gain or RxGain(0, 20, 20)
            with s.receiver(los[0], rate, first) as rx:
                top = len(LADDER) - 1 if len(los) == 1 else SWEEP_TOP
                step = -1 if gain else autorange(rx, los[0], top)
                g = gain or LADDER[step][0]
                for k, lo in enumerate(los):
                    if k:
                        rx.retune(lo)
                    while True:
                        psd, pk = self._segment(rx, nfft, averages)
                        if gain is not None:
                            break
                        want = wanted_step(g, pk, lo, top)
                        if want >= step:
                            break
                        step, g = want, LADDER[want][0]
                        rx.regain(g)
                    if pk >= OVERLOAD:
                        overload.append(lo)
                    used.add((g.attenuation_db, g.lna_db, g.if_db))
                    f = psd.freqs()
                    sel = np.abs(f) <= USABLE * rate
                    dc = np.abs(f) <= max(3 * rbw, 2000.0)
                    if not offset_tuned and not fast:
                        sel &= ~dc
                    p = psd.power(detector) * 10 ** (self.cal.rx_offset(g, lo) / 10)
                    if fast and not offset_tuned:
                        edge = np.flatnonzero(dc)
                        p[edge] = np.linspace(p[edge[0] - 1], p[edge[-1] + 1], len(edge))
                    if grid is None:
                        df = rate / nfft
                        n = int(round((stop - start) / df)) + 1
                        grid = start + df * np.arange(n)
                        acc, cnt, held = np.zeros(n), np.zeros(n), np.zeros(n)
                    idx = np.round((lo + f[sel] - start) / df).astype(int)
                    v = p[sel]
                    ok = (idx >= 0) & (idx < len(grid))
                    np.add.at(acc, idx[ok], v[ok])
                    np.add.at(cnt, idx[ok], 1)
                    np.maximum.at(held, idx[ok], v[ok])
                    if gain is None and want > step and k + 1 < len(los):
                        step, g = want, LADDER[want][0]
                        rx.regain(g)
        have = cnt > 0
        y = np.full(len(grid), np.nan)
        y[have] = dsp.db(held[have] if detector == "peak" else acc[have] / cnt[have])
        x, y = grid[have], y[have]
        mid = (start + stop) / 2
        return {"x": x, "y": y, "rbw_hz": rbw, "rate": rate, "segments": len(los), "nfft": nfft,
                "gain": [dict(zip(("attenuation_db", "lna_db", "if_db"), u)) for u in sorted(used)],
                "overload_at_hz": overload, "seconds": round(time.perf_counter() - t0, 1), "level_note": self.cal.rx_note(mid)}

    @staticmethod
    def _segment(rx: Receiver, nfft: int, averages: int) -> tuple[dsp.Psd, float]:
        psd = dsp.Psd(nfft, rx.rate)
        pk, left = 0.0, averages
        chunk = max(1, int((1 << 21) // (nfft // 2)) - 1)
        while left > 0:
            m = min(left, chunk)
            raw = rx.read_raw(psd.samples_for(m))
            pk = max(pk, peak_level(raw))
            psd.add(to_complex(raw))
            left -= m
            if left > 0:
                rx.flush()
        return psd, pk

    # -- one channel ------------------------------------------------------------------------------
    def grab(self, center: float, bandwidth: float, seconds: float, gain: RxGain | None) -> dict:
        """Offset-tuned capture of one channel. Returns samples with the channel at offset 'off'."""
        check_freq(center, "center_hz")
        top = self.kc.max_rate()
        # beside the LO at a safe rate, else around the LO at a safe rate, else beside the LO, else around it
        choices = [(bandwidth / w, limit, o) for limit in (self.kc.stream_rate(), top)
                   for w, o in ((USABLE - DC_GUARD, True), (2 * USABLE, False))]
        rate, offset = next(((r, o) for need, limit, o in choices if (r := pick_rate(max(need, MIN_RATE), limit))), (None, False))
        if rate is None:
            raise KcError(f"bandwidth_hz={bandwidth:g} is too wide; at most {2 * USABLE * top:g} with this USB connection")
        off = DC_GUARD * rate + bandwidth / 2 if offset else 0.0
        if center - off < MIN_HZ:
            off = -off
        n = int(seconds * rate)
        if not 256 <= n <= 20_000_000:
            raise KcError(f"duration: {256 / rate:.3g} to {20_000_000 / rate:.3g} s at this bandwidth")
        with self.kc.session() as s, s.receiver(center - off, rate, gain or RxGain(0, 20, 20)) as rx:
            g = gain or LADDER[autorange(rx, center)][0]
            raw = rx.read_raw(n)
        return {"x": to_complex(raw), "rate": rate, "off": off, "gain": g, "peak": peak_level(raw), "dc_inside": not offset}

    def _common(self, c: dict, center: float) -> dict:
        out = {"gain": c["gain"].as_dict(), "sample_rate": c["rate"], "adc_peak_dbfs": round(20 * math.log10(max(c["peak"], 1e-6)), 1),
               "level_note": self.cal.rx_note(center)}
        if c["peak"] >= OVERLOAD:
            out["OVERLOAD"] = "the receiver was saturated: reduce the gain (attenuation_db, lna_db, if_db)"
        if c["rate"] > self.kc.stream_rate():
            out["sample_loss_note"] = "short gaps in the samples are possible at this rate"
        if c["dc_inside"]:
            out["dc_note"] = "the LO (DC) lies in the middle of this channel; a narrow line there may be an artefact"
        return out

    def measure_channel(self, center: float, bandwidth: float, seconds: float, gain: RxGain | None) -> dict:
        c = self.grab(center, bandwidth, seconds, gain)
        x, rate, off = c["x"], c["rate"], c["off"]
        k = self.cal.rx_offset(c["gain"], center)
        n = min(int(2 ** np.floor(np.log2(len(x) / 2))), 1 << 16)
        n = max(min(n, dsp.fft_size(rate, bandwidth / 200)), 128)
        psd = dsp.Psd(n, rate)
        psd.add(x)
        f, p = psd.freqs() - off, psd.power("average")
        ch = np.abs(f) <= bandwidth / 2
        total = dsp.band_power(p[ch])
        fc, pc = dsp.carrier_frequency(x[: 1 << 21], rate, off - bandwidth / 2, off + bandwidth / 2)
        lo, hi = dsp.occupied_bandwidth(f[ch], p[ch])
        env = np.abs(dsp.lowpass_decimate(dsp.shift(x, off, rate), rate, bandwidth)[0]) ** 2
        return {
            "center_hz": center, "bandwidth_hz": bandwidth, "duration_s": len(x) / rate,
            "channel_power_dbm": round(float(dsp.db(total)) + k, 2),
            "power_density_dbm_hz": round(float(dsp.db(total / bandwidth)) + k, 2),
            "peak_power_dbm": round(float(dsp.db(env.max())) + k, 2),
            "papr_db": round(float(dsp.db(env.max() / max(env.mean(), dsp.EPS))), 2),
            "strongest_line_hz": round(center + fc - off, 1), "strongest_line_dbm": round(float(dsp.db(pc)) + k, 2),
            "occupied_bandwidth_99_hz": round(hi - lo, 1), "occupied_from_hz": round(center + lo, 1),
            "occupied_to_hz": round(center + hi, 1),
        } | self._common(c, center)

    def modulation(self, center: float, bandwidth: float, seconds: float, gain: RxGain | None) -> dict:
        c = self.grab(center, bandwidth, seconds, gain)
        x, r = dsp.lowpass_decimate(dsp.shift(c["x"], c["off"], c["rate"]), c["rate"], bandwidth)
        m = dsp.modulation(x, r)
        m["carrier_hz"] = round(center + m.pop("carrier_offset_hz"), 1)
        k = self.cal.rx_offset(c["gain"], center)
        return m | {"power_dbm": round(float(dsp.db((np.abs(x) ** 2).mean())) + k, 2)} | self._common(c, center)

    def power_vs_time(self, center: float, bandwidth: float, seconds: float, gain: RxGain | None, threshold: float | None) -> dict:
        c = self.grab(center, bandwidth, seconds, gain)
        x, r = dsp.lowpass_decimate(dsp.shift(c["x"], c["off"], c["rate"]), c["rate"], bandwidth)
        k = self.cal.rx_offset(c["gain"], center)
        y = dsp.db(np.abs(x) ** 2) + k
        t = np.arange(len(y)) / r
        # noise-like signals (OFDM) have deep short dips: detect bursts in power averaged over 10/bandwidth
        win = max(1, int(10 * r / bandwidth))
        smooth = dsp.db(np.convolve(np.abs(x) ** 2, np.ones(win) / win, "same")) + k
        lo, hi = float(np.percentile(smooth, 5)), float(smooth.max())
        out = {"x": t, "y": smooth, "averaging_s": win / r, "peak_dbm": round(float(y.max()), 2), "max_dbm": round(hi, 2), "median_dbm": round(float(np.median(y)), 2),
               "mean_power_dbm": round(float(dsp.db((np.abs(x) ** 2).mean())) + k, 2), "time_step_s": 1 / r}
        th = threshold if threshold is not None else ((lo + hi) / 2 if hi - lo > 15 else None)
        if th is not None:
            on = dsp.hysteresis(smooth, th, th - 3)
            d = np.diff(on.astype(int))
            rise, fall = np.flatnonzero(d == 1) + 1, np.flatnonzero(d == -1) + 1
            out["bursts"] = {"threshold_dbm": round(th, 1), "duty_cycle_pct": round(float(100 * on.mean()), 2), "rising_edges": len(rise)}
            if len(rise) and len(fall):
                f2 = fall[fall > rise[0]]
                w = (f2 - rise[: len(f2)]) / r
                if len(w):
                    out["bursts"] |= {"width_s_min_median_max": [float(f"{v:.4g}") for v in (w.min(), np.median(w), w.max())],
                                      "start_times_s": [round(float(v), 6) for v in rise[:20] / r]}
            if len(rise) > 1:
                out["bursts"]["median_period_s"] = float(f"{np.median(np.diff(rise)) / r:.4g}")
        return out | self._common(c, center)

    def demodulate(self, center: float, mode: str, bandwidth: float, seconds: float, path: Path, gain: RxGain | None) -> dict:
        c = self.grab(center, bandwidth, seconds, gain)
        audio_rate = 48_000
        x, r = dsp.lowpass_decimate(dsp.shift(c["x"], c["off"], c["rate"]), c["rate"], bandwidth, audio_rate)
        if mode in ("fm", "wfm"):
            a = dsp.fm_demod(x, r)
            if mode == "wfm":  # 50 us de-emphasis
                f = np.fft.rfftfreq(len(a), 1 / r)
                a = np.fft.irfft(np.fft.rfft(a) / (1 + 2j * np.pi * f * 50e-6), len(a))
        elif mode == "am":
            a = np.abs(x)
        else:  # usb / lsb: the dial frequency is center
            s = np.fft.fft(x)
            f = np.fft.fftfreq(len(x), 1 / r)
            side = f if mode == "usb" else -f
            s[(side < 100) | (side > bandwidth / 2)] = 0
            a = np.fft.ifft(s).real
        a = a - a.mean()
        t = np.arange(int(len(a) / r * audio_rate)) / audio_rate
        s = np.fft.rfft(a)
        s[np.fft.rfftfreq(len(a), 1 / r) > 0.45 * audio_rate] = 0
        a = np.interp(t, np.arange(len(a)) / r, np.fft.irfft(s, len(a)))
        pk = np.percentile(np.abs(a), 99.9)
        pcm = np.clip(a / max(pk, 1e-12) * 0.8, -1, 1)
        with wave.open(str(path), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(audio_rate)
            w.writeframes((pcm * 32767).astype("<i2").tobytes())
        return {"file": str(path), "seconds": round(len(pcm) / audio_rate, 3), "audio_rate": audio_rate} | self._common(c, center)

    def capture(self, center: float, rate: float, seconds: float, path: Path, gain: RxGain | None) -> dict:
        check_freq(center, "center_hz")
        self.kc.check_rate(rate)
        n = int(seconds * rate)
        if not 1 <= n <= MAX_CAPTURE_SAMPLES:
            raise KcError(f"duration_s: at most {MAX_CAPTURE_SAMPLES / rate:.4g} s at this rate")
        with self.kc.session() as s, s.receiver(center, rate, gain or RxGain(0, 20, 20)) as rx:
            g = gain or LADDER[autorange(rx, center)][0]
            rx.flush()
            rx.read_raw(1)
            t0 = time.perf_counter()
            raw = rx.read_raw(n)
            dt = time.perf_counter() - t0
        raw.astype("<i2").tofile(path)
        pk = peak_level(raw)
        meta = {
            "global": {"core:datatype": "ci16_le", "core:sample_rate": rate, "core:version": "1.0.0", "core:hw": "Deepace KC908U",
                       "kc908:full_scale": CLIP, "kc908:gain": g.as_dict(),
                       "kc908:dbfs_to_dbm": round(self.cal.rx_offset(g, center), 2), "kc908:level_note": self.cal.rx_note(center)},
            "captures": [{"core:sample_start": 0, "core:frequency": center}], "annotations": [],
        }
        mp = path.with_suffix(".sigmf-meta")
        mp.write_text(json.dumps(meta, indent=1), encoding="utf-8")
        out = {"file": str(path), "metadata": str(mp), "format": "interleaved little-endian int16 I,Q (SigMF ci16_le)", "samples": n,
               "sample_rate": rate, "bytes": n * 4, "center_hz": center, "full_scale_counts": CLIP, "gain": g.as_dict(),
               "adc_peak_dbfs": round(20 * math.log10(max(pk, 1e-6)), 1),
               "rms_dbfs": round(float(dsp.db((raw[: 1 << 22].astype(np.float64) ** 2).sum(1).mean() / CLIP**2)), 1)}
        if rate > 5e6:
            often = rate > self.kc.stream_rate()
            out["sample_loss_note"] = ("short gaps are likely at this rate" if often else
                                       "rare short gaps are possible (0 to 4 in 30 s)") + " and cannot be detected here"
        # reading slower than real time means lost samples; a short queue is already filled when we start
        if dt > n / rate * 1.02 + 0.05:
            out["WARNING"] = f"{n / rate:.3f} s of samples took {dt:.3f} s: samples were probably lost, use a lower rate"
        if pk >= OVERLOAD:
            out["OVERLOAD"] = "the receiver was saturated: reduce the gain"
        return out

    # -- calibration ----------------------------------------------------------------------------
    def calibrate_level(self, hz: float, dbm: float) -> dict:
        c = self.grab(hz, 100e3, 0.1, None)
        if c["peak"] >= OVERLOAD:
            raise KcError("The receiver is saturated: reduce the input level")
        _, p = dsp.carrier_frequency(c["x"], c["rate"], c["off"] - 50e3, c["off"] + 50e3)
        psd = dsp.Psd(2048, c["rate"])
        psd.add(c["x"])
        f, spec = psd.freqs(), psd.power("average")
        m = np.abs(f - c["off"]) < 50e3
        snr = float(dsp.db(spec[m].max()) - dsp.db(np.median(spec)))
        if snr < 25:
            raise KcError(f"No clear carrier within 50 kHz of {hz:g} Hz ({snr:.0f} dB above the noise; 25 dB needed)")
        k = dbm - float(dsp.db(spec[m].max())) + gain_db(c["gain"], hz)
        self.cal.data["rx"][f"{hz:.0f}"] = round(k, 2)
        self.cal.save()
        return {"frequency_hz": hz, "known_dbm": dbm, "k_db": round(k, 2), "gain": c["gain"].as_dict(), "carrier_to_noise_db": round(snr, 1),
                "stored_in": str(self.cal.path)}

    def calibrate_frequency(self, hz: float) -> dict:
        old, self.kc.ppm = self.kc.ppm, 0.0
        try:
            c = self.grab(hz, 100e3, 1.0, None)
            fc, _ = dsp.carrier_frequency(c["x"], c["rate"], c["off"] - 50e3, c["off"] + 50e3)
            ppm = (fc - c["off"]) / hz * 1e6
            if abs(ppm) > 20:
                raise KcError(f"The strongest line is {ppm:.1f} ppm away from {hz:g} Hz; that is not the reference signal")
            self.cal.data["ppm"] = round(ppm, 4)
            self.cal.save()
            old = ppm
        finally:
            self.kc.ppm = old
        return {"frequency_hz": hz, "ppm": round(ppm, 4), "stored_in": str(self.cal.path)}

    def calibrate_tx(self, hz: float, dbm: float, gain: int, att: int, amplitude: float) -> dict:
        k = dbm - gain + att - 20 * math.log10(amplitude)
        self.cal.data["tx"][f"{hz:.0f}"] = round(k, 2)
        self.cal.save()
        return {"frequency_hz": hz, "k_dbm": round(k, 2), "stored_in": str(self.cal.path)}

    # -- transmit -------------------------------------------------------------------------------
    def transmit(self, hz: float, waveform: str, gain: int, att: int, amplitude: float, duration_s: float, mod_hz: float,
                 depth_pct: float, deviation_hz: float, offset_hz: float, rate: float, max_drive: float) -> dict:
        check_freq(hz, "frequency_hz", TX_MIN_HZ, TX_MAX_HZ)
        n = Transmitter.BLOCK // 4 * 8
        off = round(offset_hz * n / rate) * rate / n
        x = make_waveform(waveform, n, rate, mod_hz, depth_pct, deviation_hz, off)
        info = {"waveform": waveform, "carrier_hz": hz, "lo_hz": hz - off}
        return self._send(hz - off, x, rate, gain, att, amplitude, duration_s, max_drive, info)

    def transmit_file(self, hz: float, path: Path, rate: float, gain: int, att: int, amplitude: float, duration_s: float,
                      max_drive: float) -> dict:
        if path.stat().st_size > 400_000_000:
            raise KcError("The file is larger than 400 MB")
        raw = np.fromfile(path, "<i2")
        raw = raw[: len(raw) // 2 * 2].reshape(-1, 2).astype(np.float32)
        x = raw[:, 0] + 1j * raw[:, 1]
        m = Transmitter.BLOCK // 4
        if len(x) < m:
            raise KcError(f"The file must contain at least {m} samples")
        x = x[: len(x) // m * m]
        x = x / max(float(np.abs(x).max()), 1e-9)
        info = {"waveform": str(path), "samples_repeated": len(x), "carrier_hz": hz}
        return self._send(hz, x, rate, gain, att, amplitude, duration_s, max_drive, info)

    def _send(self, hz, x, rate, gain, att, amplitude, duration_s, max_drive, info) -> dict:
        check_freq(hz, "LO frequency", TX_MIN_HZ, TX_MAX_HZ)
        self.kc.check_rate(rate)
        if not 0 <= gain <= 89 or not 0 <= att <= 31:
            raise KcError("gain_db: 0 to 89, attenuation_db: 0 to 31")
        if not 0 < amplitude <= 1:
            raise KcError("amplitude: above 0, at most 1")
        if not 0 < duration_s <= MAX_TX_S:
            raise KcError(f"duration_s: above 0, at most {MAX_TX_S:g}")
        drive = gain - att + 20 * math.log10(amplitude)
        if drive > max_drive:
            raise KcError(f"gain - attenuation + amplitude = {drive:.1f} dB exceeds the limit of {max_drive:g} dB (KC908_TX_MAX_DRIVE_DB)")
        dbm, note = self.cal.tx_dbm(hz, gain, att, amplitude)
        info = info | {"gain_db": gain, "attenuation_db": att, "amplitude": amplitude, "sample_rate": rate,
                       "peak_output_dbm": dbm, "peak_output_note": note}
        return self.kc.transmit(hz, rate, tx_words(x * amplitude, False), att, gain, duration_s, info)


def make_waveform(kind: str, n: int, rate: float, mod_hz: float, depth_pct: float, deviation_hz: float, offset_hz: float) -> np.ndarray:
    """One seamless period of n samples with a peak amplitude of 1; frequencies are rounded to the period."""
    t = np.arange(n) / rate

    def grid(hz: float) -> float:
        return round(hz * n / rate) * rate / n

    off, fm = grid(offset_hz), grid(mod_hz)
    if kind != "cw" and fm == 0:
        raise KcError(f"modulation_hz: at least {rate / n:.3g}")
    if max(abs(off), abs(mod_hz)) + (abs(deviation_hz) if kind == "fm" else 0) > 0.4 * rate:
        raise KcError("The signal does not fit into 40 % of the sample rate: increase sample_rate")
    carrier = np.exp(2j * np.pi * off * t)
    if kind == "cw":
        return carrier
    if kind == "am":
        m = depth_pct / 100
        if not 0 <= m <= 1:
            raise KcError("am_depth_pct: 0 to 100")
        return carrier * (1 + m * np.cos(2 * np.pi * fm * t)) / (1 + m)
    if kind == "fm":
        return carrier * np.exp(1j * deviation_hz / fm * np.sin(2 * np.pi * fm * t))
    if kind == "two_tone":
        return (np.exp(2j * np.pi * grid(offset_hz - mod_hz / 2) * t) + np.exp(2j * np.pi * grid(offset_hz + mod_hz / 2) * t)) / 2
    raise KcError(f"waveform {kind!r}: use cw, am, fm or two_tone")
