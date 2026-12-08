"""Signal processing. Complex input, |x| = 1 is 0 dBFS (a full-scale carrier has 0 dBFS)."""

import numpy as np

# 5-term flat-top (as in SciPy): carrier level error < 0.01 dB between bins
_FLAT = (0.21557895, -0.41663158, 0.277263158, -0.083578947, 0.006947368)
RBW_BINS = 3.72  # -3 dB width
ENBW_BINS = 3.77
EPS = 1e-30


def flattop(n: int) -> np.ndarray:
    k = 2 * np.pi * np.arange(n) / n
    return sum(a * np.cos(i * k) for i, a in enumerate(_FLAT)).astype(np.float32)


def db(p) -> np.ndarray:
    return 10 * np.log10(np.maximum(p, EPS))


def fft_size(rate: float, rbw: float) -> int:
    """Smallest power of two that gives at most this RBW."""
    return int(2 ** np.ceil(np.log2(max(RBW_BINS * rate / rbw, 64))))


class Psd:
    """Averaged and peak power spectrum, 50 % overlap, fftshifted, as power of an equivalent carrier per bin."""

    def __init__(self, nfft: int, rate: float):
        self.n, self.rate = nfft, rate
        self.win = flattop(nfft)
        self._scale = 1.0 / float(self.win.sum()) ** 2
        self._sum = np.zeros(nfft)
        self.peak = np.zeros(nfft)
        self.count = 0

    def samples_for(self, averages: int) -> int:
        return self.n + (averages - 1) * (self.n // 2)

    def add(self, x: np.ndarray) -> None:
        x = x - x.mean()  # DC offset of the zero-IF receiver
        hop, batch = self.n // 2, max(1, (1 << 20) // self.n)
        frames = (len(x) - self.n) // hop + 1
        view = np.lib.stride_tricks.sliding_window_view(x, self.n)[::hop][:frames]
        for i in range(0, frames, batch):
            p = np.abs(np.fft.fft(view[i : i + batch] * self.win, axis=1)) ** 2 * self._scale
            self._sum += p.sum(0)
            self.peak = np.maximum(self.peak, p.max(0))
        self.count += frames

    def power(self, detector: str) -> np.ndarray:
        return np.fft.fftshift(self.peak if detector == "peak" else self._sum / max(self.count, 1))

    def freqs(self) -> np.ndarray:
        return np.fft.fftshift(np.fft.fftfreq(self.n, 1 / self.rate))


def band_power(p: np.ndarray) -> float:
    """Total power of adjacent bins of a power spectrum."""
    return float(p.sum() / ENBW_BINS)


def occupied_bandwidth(f: np.ndarray, p: np.ndarray, fraction: float = 0.99) -> tuple[float, float]:
    c = np.cumsum(p)
    lo = np.searchsorted(c, (1 - fraction) / 2 * c[-1])
    hi = np.searchsorted(c, (1 + fraction) / 2 * c[-1])
    return float(f[lo]), float(f[min(hi, len(f) - 1)])


def find_peaks(f: np.ndarray, y: np.ndarray, count: int, excursion_db: float, threshold: float | None, rbw: float) -> list:
    """Strongest maxima that rise by excursion_db above the lowest point towards any higher maximum on both sides."""
    out: list = []
    floor = float(np.median(y)) + excursion_db if threshold is None else threshold
    n = len(y)
    cand = np.flatnonzero((y[1:-1] >= y[:-2]) & (y[1:-1] > y[2:])) + 1
    for i in cand[np.argsort(y[cand])[::-1]]:
        if y[i] < floor or len(out) >= count:
            break
        ok = True
        for step in (-1, 1):
            j, low = i, y[i]
            while 0 <= j + step < n:
                j += step
                if y[j] > y[i] or (y[j] == y[i] and step < 0):
                    break
                low = min(low, y[j])
                if y[i] - low >= excursion_db:
                    break
            if y[i] - low < excursion_db:
                ok = False
                break
        if ok and all(abs(f[i] - q["x"]) > rbw for q in out):
            out.append({"x": float(f[i]), "level": round(float(y[i]), 2)})
    return out


def decimate_minmax(x: np.ndarray, y: np.ndarray, points: int) -> list:
    """At most about this many [x, y] pairs that keep minima and maxima."""
    if len(x) <= points:
        idx = np.arange(len(x))
    else:
        edges = np.linspace(0, len(x), max(points // 2, 1) + 1).astype(int)
        idx = np.unique(np.concatenate([[a + np.argmin(y[a:b]), a + np.argmax(y[a:b])] for a, b in zip(edges, edges[1:]) if b > a]))
    return [[round(float(x[i]), 6), round(float(y[i]), 2)] for i in idx]


def hysteresis(y: np.ndarray, high: float, low: float) -> np.ndarray:
    """True from the crossing of high until the crossing of low."""
    state = np.where(y > high, 1, np.where(y < low, 0, -1))
    idx = np.where(state >= 0, np.arange(len(y)), 0)
    np.maximum.accumulate(idx, out=idx)
    return state[idx] == 1


def carrier_frequency(x: np.ndarray, rate: float, lo: float, hi: float) -> tuple[float, float]:
    """Frequency offset and power of the strongest line between lo and hi (interpolated)."""
    n = len(x)
    w = np.hanning(n)
    s = np.abs(np.fft.fft((x - x.mean()) * w))
    f = np.fft.fftfreq(n, 1 / rate)
    m = np.where((f >= lo) & (f <= hi), s, 0)
    i = int(m.argmax())
    a, b, c = (np.log(max(s[(i + k) % n], 1e-30)) for k in (-1, 0, 1))
    d = 0.5 * (a - c) / (a - 2 * b + c) if a - 2 * b + c else 0.0
    f0 = float(f[i] + d * rate / n)
    # level from a flat-top spectrum: independent of the position between the bins
    v = np.vdot(np.exp(2j * np.pi * f0 / rate * np.arange(n)), (x - x.mean()) * flattop(n)) / flattop(n).sum()
    return f0, float(abs(v) ** 2)


def shift(x: np.ndarray, hz: float, rate: float) -> np.ndarray:
    """Move the spectrum by -hz."""
    return x * np.exp(-2j * np.pi * hz / rate * np.arange(len(x)))


def lowpass_decimate(x: np.ndarray, rate: float, bandwidth: float, max_out: float | None = None) -> tuple[np.ndarray, float]:
    """FFT brick-wall (raised-cosine edge) filter to +-bandwidth/2 and integer decimation to at least 2.5x the bandwidth."""
    dec = max(1, int(rate // max(2.5 * bandwidth, max_out or 0)))
    n = len(x) // dec * dec
    s = np.fft.fft(x[:n])
    f = np.abs(np.fft.fftfreq(n, 1 / rate))
    e = 0.1 * bandwidth
    s *= np.clip(0.5 + 0.5 * np.cos(np.pi * np.clip((f - bandwidth / 2 + e / 2) / e, 0, 1)), 0, 1)
    k = n // dec
    if dec > 1:
        s = np.concatenate([s[: (k + 1) // 2], s[n - k // 2 :]])
    return np.fft.ifft(s) / dec, rate / dec


def fm_demod(x: np.ndarray, rate: float) -> np.ndarray:
    """Instantaneous frequency in Hz (one sample shorter)."""
    return np.angle(x[1:] * np.conj(x[:-1])) * rate / (2 * np.pi)


def modulation(x: np.ndarray, rate: float) -> dict:
    """AM depth and FM deviation of one signal; x is already filtered to the channel."""
    n = len(x)
    edge = n // 20
    env = np.abs(x)[edge:-edge]
    f = fm_demod(x, rate)[edge:-edge]
    carrier = float(f.mean())
    dev = f - carrier
    hi, lo = np.percentile(env, 99.9), np.percentile(env, 0.1)
    out = {
        "carrier_offset_hz": round(carrier, 1),
        "am_depth_pct": round(float(100 * (hi - lo) / max(hi + lo, EPS)), 1),
        "fm_peak_deviation_hz": round(float(np.percentile(np.abs(dev), 99.9)), 1),
        "fm_rms_deviation_hz": round(float(dev.std()), 1),
        "papr_db": round(float(db((env**2).max() / max((env**2).mean(), EPS))), 2),
    }
    for key, sig in (("am", env - env.mean()), ("fm", dev)):
        s = np.abs(np.fft.rfft(sig * np.hanning(len(sig))))
        i = int(s[1:].argmax()) + 1
        if s[i] > 8 * np.median(s):
            out[f"{key}_modulation_frequency_hz"] = round(i * rate / len(sig), 2)
    return out
