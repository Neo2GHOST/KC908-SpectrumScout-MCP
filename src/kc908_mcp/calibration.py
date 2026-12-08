"""Levels. The instrument does not calibrate the IQ data it sends over USB, so the host has to.

dBm at the port = dBFS + K(f) - gain(f). K comes from calibrate_level (known input level); without it a rough estimate is
used. The gain tables were measured relative to each other on one KC908U, see docs/NOTES.md.
"""

import json
import os
from pathlib import Path

import numpy as np

from .device import RxGain

K_ESTIMATE_DB, K_UNCERTAINTY_DB = 20.0, 10.0
TX_K_ESTIMATE_DBM, TX_K_UNCERTAINTY_DB = -78.0, 15.0  # dBm = K + gain - attenuation + 20 log10(amplitude)
VALID_RATIO = 1.15  # a calibration point is used within +-15 % of its frequency

IF_SET = [0, 2, 4, 6, 8, 10, 12, 15, 18, 20, 25, 30]
IF_REAL = [0, 2.0, 3.8, 5.8, 7.8, 9.8, 11.8, 13.9, 17.0, 18.8, 22.9, 27.5]
ATT_SET = [0, 1, 5, 9, 10, 11, 15, 19, 20, 25, 30, 31]
ATT_REAL = [0, 0.8, 4.5, 8.2, 9.2, 10.1, 14.0, 17.9, 19.0, 23.8, 28.8, 29.7]
LNA_F = [433.9e6, 868.3e6, 2450e6]
LNA1_REAL = [19.1, 20.3, 21.9]  # 868 MHz interpolated
LNA2_REAL = [18.0, 20.1, 21.9]


def gain_db(g: RxGain, hz: float) -> float:
    x = np.log(max(hz, 1.0))
    lna = 0.0
    if g.lna_db >= 20:
        lna += np.interp(x, np.log(LNA_F), LNA1_REAL)
    if g.lna_db >= 40:
        lna += np.interp(x, np.log(LNA_F), LNA2_REAL)
    return float(lna + np.interp(g.if_db, IF_SET, IF_REAL) - np.interp(g.attenuation_db, ATT_SET, ATT_REAL))


class Calibration:
    def __init__(self, path: Path | None = None):
        env = os.environ.get("KC908_CALIBRATION")
        self.path = path or (Path(env) if env else Path(__file__).resolve().parents[2] / "data" / "calibration.json")
        self.data: dict = {"rx": {}, "tx": {}, "ppm": 0.0}
        if self.path.is_file():
            self.data |= json.loads(self.path.read_text(encoding="utf-8"))

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.data, indent=1), encoding="utf-8")
        tmp.replace(self.path)

    def _nearest(self, kind: str, hz: float) -> float | None:
        best = None
        for f, k in self.data[kind].items():
            r = max(float(f), hz) / max(min(float(f), hz), 1.0)
            if r <= VALID_RATIO and (best is None or r < best[0]):
                best = (r, k)
        return best[1] if best else None

    def rx_offset(self, g: RxGain, hz: float) -> float:
        """Add this to dBFS to get dBm at the port."""
        k = self._nearest("rx", hz)
        return (K_ESTIMATE_DB if k is None else k) - gain_db(g, hz)

    def rx_note(self, hz: float) -> str:
        if self._nearest("rx", hz) is not None:
            return "calibrated with a known input level (calibrate)"
        return f"ESTIMATED absolute level, about +-{K_UNCERTAINTY_DB:g} dB (not calibrated here); relative levels are good"

    def tx_dbm(self, hz: float, gain: float, att: float, amplitude: float) -> tuple[float, str]:
        k = self._nearest("tx", hz)
        note = "calibrated" if k is not None else f"ESTIMATED, about +-{TX_K_UNCERTAINTY_DB:g} dB"
        k = TX_K_ESTIMATE_DBM if k is None else k
        return round(k + gain - att + 20 * float(np.log10(max(amplitude, 1e-9))), 1), note
