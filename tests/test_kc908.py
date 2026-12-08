"""Offline tests with a simulated device; byte sequences as recorded on a real KC908U or in the vendor sources."""

import json
import struct
import time

import numpy as np
import pytest

from kc908_mcp import d3xx, device, dsp, radio
from kc908_mcp.calibration import K_ESTIMATE_DB, Calibration, gain_db
from kc908_mcp.device import CLIP, LADDER, KcError, RxGain

ID_REPLY = bytes.fromhex("efcdab8967452310" "00000000200000804100000032303235303535353336") + bytes(2000)
PAR_REPLY = bytes(64) + bytes.fromhex(
    "efcdab8967452310" "000000002e00008041000000" "f5124b433930380000 00" "f5310000cc10" "f5590000cc10" "f5a50000cc10" "f5874600cc10"
) + bytes(1500)


class FakeDevice:
    """Records commands; answers the two queries; delivers a tone on the IQ pipe."""

    opened = []

    def __init__(self, index=0):
        self.cmds, self.pending, self.closed = [], [], False
        self.tone, self.amp, self.fail_tx, self.drains = 0.1, 1000.0, False, []
        FakeDevice.opened.append(self)

    def set_timeout(self, *a):
        pass

    def write(self, pipe, data):
        assert pipe == 0x02 and len(data) == 200
        length, cmd = struct.unpack_from("<H", data, 4)[0], struct.unpack_from("<I", data, 8)[0]
        self.cmds.append((cmd, data[12:length]))
        if cmd in (0x41, 0x42):
            self.pending.append(ID_REPLY if cmd == 0x41 else PAR_REPLY)
        return len(data)

    def read(self, pipe, size):
        if not self.pending:
            raise d3xx.D3xxError("read", d3xx.FT_TIMEOUT)
        return self.pending.pop(0)

    def versions(self):
        return {}

    def chip_config(self):
        return {}

    def close(self):
        self.closed = True

    def names(self):
        return [c for c, _ in self.cmds]


class FakePipe:
    def __init__(self, dev, pipe, block, depth):
        self.dev, self.block, self.depth, self.pending, self.n, self.written = dev, block, depth, 0, 0, []
        dev.pipe = self

    def submit(self, data=None):
        if data is not None:
            assert len(data) == self.block
        self.pending += 1

    def complete(self):
        self.pending -= 1
        if self.dev.fail_tx:
            raise d3xx.D3xxError("stream", 4)
        time.sleep(0.001)
        m = self.block // 4
        x = self.dev.amp * np.exp(2j * np.pi * self.dev.tone * (self.n + np.arange(m)))
        self.n += m
        a = np.empty((m, 2), np.int16)
        a[:, 0], a[:, 1] = np.round(x.real), np.round(x.imag)
        return memoryview(a.tobytes())

    def drain(self, seconds=1.0):
        last = [c for c in self.dev.names() if c & 0x7F in (device.START, device.STOP)][-1]
        self.dev.drains.append(last & 0x7F == device.START)
        while self.pending:
            try:
                self.complete()
            except d3xx.D3xxError:
                return False
        return True

    def close(self):
        assert self.pending == 0 or self.dev.fail_tx, "closing with queued transfers risks a hang in the driver"
        self.pending = 0


class FakeWatchdog:
    def __init__(self):
        self.text = b""
        self.stdin = self
        self.closed = False

    def write(self, b):
        self.text += b

    def close(self):
        self.closed = True


@pytest.fixture
def rig(monkeypatch, tmp_path):
    FakeDevice.opened = []
    dogs = []
    monkeypatch.setattr(d3xx, "Device", FakeDevice)
    monkeypatch.setattr(d3xx, "AsyncPipe", FakePipe)
    monkeypatch.setattr(d3xx, "list_devices", lambda: [{"index": 0, "usb_speed": "USB 2 High Speed"}])
    monkeypatch.setattr(device, "start_watchdog", lambda i: dogs.append(FakeWatchdog()) or dogs[-1])
    monkeypatch.setattr(device, "COMMAND_S", 0.0)
    monkeypatch.setattr(device, "SETTLE_S", 0.002)
    monkeypatch.setattr(device, "OPEN_RETRY_S", 0.5)
    r = radio.Radio(device.KC908(), Calibration(tmp_path / "cal.json"))
    r.dogs = dogs
    return r


# ------------------------------------------------------------------------------------------ protocol
def test_packets_match_vendor_capture():
    assert device.packet(9).hex().startswith("000000000c00008009000000") and len(device.packet(9)) == 200
    assert device.packet(5, struct.pack("<I", 40_000_000)).hex().startswith("0000000010000080050000000" "05a6202")
    assert device.packet(8, b"\xff").hex().startswith("000000000d00008008000000ff")
    assert device.packet(0x84, b"\x0a").hex().startswith("000000000d000080840000000a")


def test_replies():
    assert device.parse_id(device.find_reply(ID_REPLY)) == "2025055536"
    p = device.parse_parameters(device.find_reply(PAR_REPLY))
    assert p["name"] == "KC908" and p["port2_rx_hz"] == [0, 4_300_000_000] and p["port2_tx_hz"] == [70_000_000, 4_300_000_000]
    assert device.find_reply(bytes(2048)) is None


def test_identify_and_session_stops_leftover_transmission(rig):
    with rig.kc.session() as s:
        assert s.identify()["serial"] == "2025055536"
    d = FakeDevice.opened[0]
    assert d.names()[:3] == [device.CONNECT, device.STOP | device.TX, device.STOP]
    assert not d.closed
    with rig.kc.session():
        pass
    assert len(FakeDevice.opened) == 1, "the connection is reused"
    rig.kc.disconnect()
    assert d.names()[-1] == device.DISCONNECT and d.closed


def test_idle_connection_is_closed(rig, monkeypatch):
    monkeypatch.setattr(device, "IDLE_CLOSE_S", 0.2)
    with rig.kc.session():
        time.sleep(0.4)  # not while in use
    d = FakeDevice.opened[0]
    assert not d.closed
    time.sleep(0.6)
    assert d.closed and rig.kc.usb()["usb_speed"] == "USB 2 High Speed"


def test_reconnect_after_the_cable_was_pulled(rig):
    with rig.kc.session():
        pass

    def broken(pipe, data):
        raise d3xx.D3xxError("write", 32)

    FakeDevice.opened[0].write = broken
    with rig.kc.session() as s:
        assert s.identify()["serial"] == "2025055536"
    assert len(FakeDevice.opened) == 2 and FakeDevice.opened[0].closed


def test_open_is_retried(rig, monkeypatch):
    real, calls = device.KC908._open_once, []

    def flaky(self):
        calls.append(1)
        if len(calls) < 2:
            raise d3xx.D3xxError("FT_Create", 2)
        return real(self)

    monkeypatch.setattr(device.KC908, "_open_once", flaky)
    with rig.kc.session():
        pass
    assert len(calls) == 2
    monkeypatch.setattr(device.KC908, "_open_once", lambda self: (_ for _ in ()).throw(d3xx.D3xxError("FT_Create", 2)))
    rig.kc.disconnect()
    with pytest.raises(KcError, match="cannot be opened"), rig.kc.session():
        pass


def test_device_error_drops_the_connection(rig):
    with pytest.raises(d3xx.D3xxError), rig.kc.session():
        raise d3xx.D3xxError("stream", 32)
    assert FakeDevice.opened[0].closed
    with rig.kc.session():
        pass
    assert len(FakeDevice.opened) == 2


def test_no_answer(rig):
    with rig.kc.session() as s:
        FakeDevice.opened[0].write = lambda pipe, data: len(data)
        with pytest.raises(KcError, match="Remote Mode"):
            s.query(0x41)


def test_factory_calibration_never_sent(rig):
    rig.measure_channel(433.92e6, 100e3, 0.02, None)
    rig.transmit(433.92e6, "cw", 50, 31, 0.5, 5, 1000, 50, 5000, 100e3, 2e6, 60)
    rig.kc.tx_off()
    assert all(0xC0 not in d.names() and 0xC1 not in d.names() for d in FakeDevice.opened)


# ------------------------------------------------------------------------------------------ gain, levels
def test_gain_validation():
    for bad in ((32, 0, 0), (0, 10, 0), (0, 0, 31), (-1, 0, 0)):
        with pytest.raises(KcError):
            RxGain(*bad)
    assert radio.parse_gain(None, None, None) is None
    assert radio.parse_gain(10, 20, 5) == RxGain(10, 20, 5)
    with pytest.raises(KcError):
        radio.parse_gain(10, None, None)


def test_ladder_is_monotonic():
    totals = [g.total for g, _ in LADDER]
    limits = [lim for _, lim in LADDER]
    assert totals == sorted(totals) and limits == sorted(limits, reverse=True)


def test_wanted_step():
    f, top = 433e6, len(LADDER) - 1
    for i, (g, limit) in enumerate(LADDER):
        dbfs = min(limit - 3, 15) - K_ESTIMATE_DB + gain_db(g, f)
        if dbfs < -1:
            assert radio.wanted_step(g, 10 ** (dbfs / 20), f, top) >= i  # suitable: never less gain
    assert radio.wanted_step(LADDER[6][0], 1.0, f, top) < 6  # saturated: less gain
    assert radio.wanted_step(LADDER[0][0], 1.0, f, top) == 0
    assert radio.wanted_step(LADDER[6][0], 1e-4, f, 5) == 5


def test_overlapping_gain_tables():
    assert gain_db(RxGain(0, 0, 0), 1e9) == 0
    assert 18 < gain_db(RxGain(0, 20, 0), 433.9e6) < 20 and 41 < gain_db(RxGain(0, 40, 0), 2.45e9) < 46
    assert gain_db(RxGain(20, 0, 0), 1e9) == -19


def test_calibration_file(tmp_path):
    c = Calibration(tmp_path / "x" / "cal.json")
    g = RxGain(0, 20, 20)
    assert "ESTIMATED" in c.rx_note(433e6)
    c.data["rx"]["433920000"] = 17.0
    c.data["tx"]["433920000"] = -80.0
    c.save()
    c = Calibration(tmp_path / "x" / "cal.json")
    assert "calibrated" in c.rx_note(450e6) and "ESTIMATED" in c.rx_note(900e6)
    assert c.rx_offset(g, 433.92e6) == pytest.approx(17 - gain_db(g, 433.92e6))
    assert c.tx_dbm(434e6, 60, 10, 0.5) == (-36.0, "calibrated")


# ------------------------------------------------------------------------------------------ DSP
@pytest.mark.parametrize("frac", [0.0, 0.25, 0.5])
def test_psd_level_does_not_depend_on_bin_position(frac):
    n, fs = 1024, 2e6
    f = (100 + frac) * fs / n
    x = 0.1 * np.exp(2j * np.pi * f / fs * np.arange(1 << 15))
    p = dsp.Psd(n, fs)
    p.add(x)
    assert dsp.db(p.power("average").max()) == pytest.approx(-20, abs=0.03)
    assert dsp.db(p.power("peak").max()) == pytest.approx(-20, abs=0.03)


def test_psd_noise_power():
    rng = np.random.default_rng(1)
    x = (rng.normal(size=1 << 18) + 1j * rng.normal(size=1 << 18)) * 0.01
    p = dsp.Psd(1024, 1e6)
    p.add(x)
    assert dsp.db(dsp.band_power(p.power("average"))) == pytest.approx(dsp.db(2e-4), abs=0.1)


def test_carrier_frequency_and_level():
    x = 0.2 * np.exp(2j * np.pi * 123456.7 / 2e6 * np.arange(100000))
    f, p = dsp.carrier_frequency(x, 2e6, 0, 500e3)
    assert f == pytest.approx(123456.7, abs=0.5) and dsp.db(p) == pytest.approx(20 * np.log10(0.2), abs=0.02)


def test_find_peaks():
    f = np.arange(1000.0)
    y = np.full(1000, -100.0) + np.sin(f)
    for i, v in ((100, -20), (103, -22), (500, -50), (800, -95)):
        y[i] = v
    assert [p["x"] for p in dsp.find_peaks(f, y, 10, 8, None, 5)] == [100, 500]
    assert len(dsp.find_peaks(f, y, 1, 8, None, 1)) == 1
    assert dsp.find_peaks(f, np.full(1000, -100.0), 5, 8, None, 1) == []


def test_modulation_am_fm():
    fs, t = 200e3, np.arange(40000) / 200e3
    am = dsp.modulation(0.1 * (1 + 0.5 * np.cos(2 * np.pi * 1000 * t)) * np.exp(2j * np.pi * 300 * t), fs)
    assert am["am_depth_pct"] == pytest.approx(50, abs=1) and am["carrier_offset_hz"] == pytest.approx(300, abs=2)
    assert am["am_modulation_frequency_hz"] == pytest.approx(1000, abs=6)
    fm = dsp.modulation(np.exp(5j * np.sin(2 * np.pi * 1000 * t)), fs)
    assert fm["fm_peak_deviation_hz"] == pytest.approx(5000, rel=0.02) and fm["am_depth_pct"] < 0.5
    assert fm["fm_modulation_frequency_hz"] == pytest.approx(1000, abs=6)


def test_lowpass_decimate_keeps_tone():
    x = np.exp(2j * np.pi * 1000 / 2e6 * np.arange(200000)) + np.exp(2j * np.pi * 300e3 / 2e6 * np.arange(200000))
    y, r = dsp.lowpass_decimate(x, 2e6, 20e3)
    assert r == 50e3 and np.abs(y[100:-100]).mean() == pytest.approx(1, abs=0.01) and np.abs(y[100:-100]).std() < 0.01


def test_hysteresis():
    y = np.array([0, 5, 9, 11, 9, 8, 11, 6, 9, 0])
    assert dsp.hysteresis(y, 10, 7).tolist() == [0, 0, 0, 1, 1, 1, 1, 0, 0, 0]


def test_decimate_minmax_keeps_extremes():
    y = np.zeros(10000)
    y[1234], y[8000] = 5, -7
    v = [b for _, b in dsp.decimate_minmax(np.arange(10000.0), y, 100)]
    assert max(v) == 5 and min(v) == -7 and len(v) <= 100


# ------------------------------------------------------------------------------------------ segments
@pytest.mark.parametrize("start,stop", [(0, 4.3e9), (433e6, 434e6), (0, 2e6), (100e3, 30e6), (400e6, 420e6), (4.29e9, 4.3e9)])
@pytest.mark.parametrize("fast", [False, True])
def test_segments_cover_the_span(start, stop, fast):
    rate, los, offset = radio.segments(start, stop, 10e6, fast)
    f = np.linspace(start, stop, 20001)
    covered = np.zeros(len(f), bool)
    for lo in los:
        assert lo >= 0
        d = np.abs(f - lo)
        covered |= (d <= radio.USABLE * rate + 1) & ((d > 10e3) | fast)
    assert covered.all()
    if offset:
        assert len(los) == 1 and (np.abs(f - los[0]) >= radio.DC_GUARD * rate - 1).all()


# ------------------------------------------------------------------------------------------ measurements
def tone(rig, hz, lo, rate, amp):
    """Make the simulated device deliver a line at hz."""

    real = FakeDevice.__init__

    def init(self, index=0):
        real(self, index)
        self.tone, self.amp = (hz - lo) / rate, amp

    return init


def test_spectrum_of_a_simulated_carrier(rig, monkeypatch):
    start, stop = 433.42e6, 434.42e6
    rate, los, _ = radio.segments(start, stop, 10e6, False)
    monkeypatch.setattr(FakeDevice, "__init__", tone(rig, 433.92e6, los[0], rate, CLIP / 10))
    g = RxGain(0, 20, 20)
    r = rig.spectrum(start, stop, 3000, 10, "average", g, False)
    i = r["y"].argmax()
    assert abs(r["x"][i] - 433.92e6) < 2000
    assert r["y"][i] == pytest.approx(-20 + K_ESTIMATE_DB - gain_db(g, los[0]), abs=0.1)
    assert not r["overload_at_hz"] and r["segments"] == 1


def test_sweep_of_many_segments(rig, monkeypatch):
    r = rig.spectrum(400e6, 440e6, 50e3, 2, "peak", None, False)
    assert r["segments"] > 5 and np.all(np.isfinite(r["y"])) and len(r["x"]) > 1000
    r = rig.spectrum(400e6, 440e6, 50e3, 2, "average", None, True)
    assert np.all(np.isfinite(r["y"])) and len(r["y"]) == round(40e6 / (10e6 / r["nfft"])) + 1


def test_overload_is_reported(rig, monkeypatch):
    rate, los, _ = radio.segments(433e6, 434e6, 10e6, False)
    monkeypatch.setattr(FakeDevice, "__init__", tone(rig, 433.5e6, los[0], rate, CLIP))
    assert rig.spectrum(433e6, 434e6, None, 2, "average", RxGain(0, 40, 30), False)["overload_at_hz"]
    assert "OVERLOAD" in rig.measure_channel(433.92e6, 100e3, 0.02, None)


def test_bad_requests(rig):
    for args in ((5e9, 6e9), (434e6, 433e6), (433e6, 433.0001e6)):
        with pytest.raises(KcError):
            rig.spectrum(*args, None, 1, "average", None, False)
    with pytest.raises(KcError, match="limit"):
        rig.spectrum(0, 4.3e9, 100, 100, "average", None, False)
    with pytest.raises(KcError, match="too wide"):
        rig.measure_channel(1e9, 30e6, 0.01, None)


def test_queue_is_drained_before_stop(rig):
    rig.measure_channel(433.92e6, 100e3, 0.02, None)
    send(rig)
    rig.kc.tx_off()
    assert FakeDevice.opened[0].drains == [True, True]


def test_rates(rig, monkeypatch):
    assert (rig.kc.max_rate(), rig.kc.stream_rate()) == (10e6, 10e6)
    monkeypatch.setattr(d3xx, "list_devices", lambda: [{"index": 0, "usb_speed": "USB 3 SuperSpeed"}])
    assert (rig.kc.max_rate(), rig.kc.stream_rate()) == (40e6, 15e6)
    for bw, rate, dc in ((100e3, 2e6, False), (5e6, 15e6, False), (12e6, 15e6, True), (14e6, 40e6, False), (30e6, 40e6, True)):
        c = rig.grab(1e9, bw, 0.001, RxGain(0, 20, 20))
        assert (c["rate"], c["dc_inside"]) == (rate, dc), bw


def test_capture_iq(rig, tmp_path):
    p = tmp_path / "a.sigmf-data"
    r = rig.capture(433.92e6, 2e6, 0.1, p, RxGain(0, 20, 20))
    assert p.stat().st_size == r["bytes"] == 800_000
    meta = json.loads((tmp_path / "a.sigmf-meta").read_text())
    assert meta["global"]["core:sample_rate"] == 2e6 and meta["captures"][0]["core:frequency"] == 433.92e6
    with pytest.raises(KcError, match="USB 2"):
        rig.capture(433.92e6, 20e6, 0.1, p, None)


def test_demodulate_writes_wav(rig, tmp_path):
    for mode, bw in (("am", 8e3), ("fm", 12.5e3), ("wfm", 200e3), ("usb", 6e3), ("lsb", 6e3)):
        r = rig.demodulate(100e6, mode, bw, 0.2, tmp_path / f"{mode}.wav", RxGain(0, 20, 20))
        assert r["seconds"] == pytest.approx(0.2, abs=0.01)


def test_calibrate_level_and_frequency(rig, monkeypatch):
    off = radio.DC_GUARD * 2e6 + 50e3
    monkeypatch.setattr(FakeDevice, "__init__", tone(rig, 500e6 + 500.0, 500e6 - off, 2e6, 2000))
    r = rig.calibrate_level(500e6, -40.0)
    assert "calibrated" in rig.cal.rx_note(500e6)
    m = rig.measure_channel(500e6, 100e3, 0.05, None)
    assert m["strongest_line_dbm"] == pytest.approx(-40, abs=0.1), r
    assert rig.calibrate_frequency(500e6)["ppm"] == pytest.approx(1.0, abs=0.01)
    assert rig.kc.ppm == pytest.approx(1.0, abs=0.01)


def test_ppm_is_applied_to_commands(rig):
    rig.kc.ppm = 1.0
    with rig.kc.session() as s:
        s.set_freq(1e9)
    assert struct.unpack("<Q", dict(FakeDevice.opened[0].cmds)[device.FREQ])[0] == 1_000_001_000


# ------------------------------------------------------------------------------------------ transmit
def send(rig, **k):
    a = dict(hz=433.92e6, waveform="cw", gain=60, att=31, amplitude=0.5, duration_s=10, mod_hz=1000, depth_pct=50,
             deviation_hz=5000, offset_hz=100e3, rate=2e6, max_drive=60) | k
    return rig.transmit(**a)


def test_tx_words():
    w = device.tx_words(np.array([1 + 0j, -1j, 0.5 + 0.5j]), False)
    assert w.tolist() == [[1300 << 4, 0], [0, -(1300 << 4)], [650 << 4, 650 << 4]]


def test_transmit_and_off(rig):
    info = send(rig)
    d = FakeDevice.opened[0]
    c = dict(d.cmds)
    assert struct.unpack("<Q", c[0x82])[0] == pytest.approx(433.92e6 - 100e3, abs=20)
    assert c[0x81] == b"\x01" and c[0x83] == b"\x1f" and c[0x84] == b"\x3c"
    assert info["off_in_s"] > 5
    with pytest.raises(KcError, match="tx_off"):
        rig.measure_channel(433.92e6, 100e3, 0.02, None)
    assert rig.kc.tx_off()["was_transmitting"]
    assert d.names()[-1] == device.STOP | device.TX
    assert rig.dogs[0].text == b"ok" and rig.dogs[0].closed and rig.kc.transmitting is None


def test_transmission_ends_by_itself(rig):
    send(rig, duration_s=0.6)
    time.sleep(1.2)
    assert rig.kc.transmitting is None and rig.kc.last_tx_end == "duration elapsed"
    assert device.STOP | device.TX in FakeDevice.opened[0].names()[5:]


def test_stream_error_stops_the_transmission(rig, monkeypatch):
    real = FakeDevice.__init__

    def init(self, index=0):
        real(self, index)
        self.fail_tx = True

    monkeypatch.setattr(FakeDevice, "__init__", init)
    with pytest.raises(KcError, match="failed"):
        send(rig)
    assert rig.kc.transmitting is None and FakeDevice.opened[0].names()[-1] == device.STOP | device.TX


def test_failed_stop_leaves_the_work_to_the_watchdog(rig):
    send(rig)
    d = FakeDevice.opened[0]

    def broken(pipe, data):
        raise d3xx.D3xxError("write", 4)

    d.write = broken
    with pytest.raises(d3xx.D3xxError):
        rig.kc.tx_off()
    assert rig.dogs[0].text == b"" and rig.dogs[0].closed and d.closed


@pytest.mark.parametrize("bad", [dict(gain=89, att=0), dict(gain=90), dict(att=32), dict(amplitude=0), dict(amplitude=1.1), dict(hz=5e9),
                                 dict(duration_s=0), dict(duration_s=1e6), dict(rate=1e6), dict(rate=20e6), dict(offset_hz=900e3),
                                 dict(waveform="am", depth_pct=120), dict(waveform="fm", mod_hz=0), dict(waveform="noise")])
def test_transmit_limits(rig, bad):
    with pytest.raises(KcError):
        send(rig, **bad)
    assert not any(device.START | device.TX in d.names() for d in FakeDevice.opened)


@pytest.mark.parametrize("kind", ["cw", "am", "fm", "two_tone"])
def test_waveforms_are_seamless_and_bounded(kind):
    n = 131072
    x = radio.make_waveform(kind, n, 2e6, 1000, 50, 5000, 100e3)
    assert np.abs(x).max() <= 1 + 1e-9
    s = np.abs(np.fft.fft(np.concatenate([x, x])))
    assert s[1::2].max() < 1e-6 * s.max()  # periodic in n: no odd lines


def test_transmit_file(rig, tmp_path):
    p = tmp_path / "x.sigmf-data"
    np.full((40000, 2), 1000, "<i2").tofile(p)
    r = rig.transmit_file(433.92e6, p, 2e6, 50, 31, 0.5, 5, 60)
    assert r["samples_repeated"] == 32768
    rig.kc.tx_off()
    np.zeros((100, 2), "<i2").tofile(p)
    with pytest.raises(KcError):
        rig.transmit_file(433.92e6, p, 2e6, 50, 31, 0.5, 5, 60)


def test_only_measurements_are_repeated(monkeypatch):
    from kc908_mcp import server

    registered = {}
    monkeypatch.setattr(server.mcp, "tool", lambda annotations: lambda fn: registered.setdefault(fn.__name__, fn))
    calls = []

    def op():
        calls.append(1)
        if len(calls) == 1:
            raise d3xx.D3xxError("write", 32)
        return "ok"

    op.__name__ = "measure"
    assert server.tool(server.READ)(op)() == "ok" and len(calls) == 2
    calls.clear()
    op.__name__ = "emit"
    with pytest.raises(Exception, match="OTHER_ERROR"):
        server.tool(server.ACTIVE)(op)()
    assert len(calls) == 1
