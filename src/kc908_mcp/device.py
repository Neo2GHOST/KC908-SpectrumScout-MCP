"""KC908 over USB (remote mode): commands, IQ reception, IQ transmission.

Protocol from the official "kcsdr developer reference" (Deepace, 2026-10-23), see docs/NOTES.md.
Command 0xC0 (factory calibration) is deliberately not implemented.
"""

import struct
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

import numpy as np

from . import d3xx

# commands; TX variants have bit 7 set
PORT, FREQ, ATT, GAIN, BANDWIDTH, START, STOP, EXT_AMP, CONNECT, DISCONNECT = range(1, 11)
TX = 0x80
QUERY_ID, QUERY_PARAMETERS = 0x41, 0x42
REPLY_MAGIC = bytes.fromhex("efcdab8967452310")
PACKET = 200
REPLY_READ = 2048

MIN_RATE, MAX_RATE = 2e6, 40e6
USB2_MAX_RATE = 10e6  # no sample loss in 2 s tests
USB3_STREAM_RATE = 15e6  # 0 to 4 gaps in 30 s up to here, about 20 per second at 40e6 (docs/NOTES.md)
RX_PORT, TX_PORT = 2, 1  # KC908U/V/T: port 1 = source, port 2 = receiver
LNA_STEPS = (0, 20, 40)
CLIP = 10727  # measured saturation of the IQ samples (counts), the same at every rate; defined as 0 dBFS
# the instrument executes commands one after the other, each within about 25-50 ms
COMMAND_S = 0.05
IDLE_CLOSE_S = 60.0  # the connection is kept open between calls, see docs/NOTES.md
OPEN_RETRY_S = 10.0
SETTLE_S = 0.05  # LNA and LO settling after the last command
TX_FULL = 1300  # vendor's full-scale amplitude (12 bit, left aligned)


class KcError(Exception):
    pass


@dataclass(frozen=True)
class RxGain:
    attenuation_db: int = 0  # 0..31, 1 dB steps
    lna_db: int = 20  # 0, 20, 40
    if_db: int = 20  # 0..30

    def __post_init__(self):
        if not 0 <= self.attenuation_db <= 31:
            raise KcError("attenuation_db: 0 to 31")
        if self.lna_db not in LNA_STEPS:
            raise KcError("lna_db: 0, 20 or 40")
        if not 0 <= self.if_db <= 30:
            raise KcError("if_db: 0 to 30")

    @property
    def total(self) -> int:
        """Nominal gain; calibration.py has the measured one."""
        return self.lna_db + self.if_db - self.attenuation_db

    def as_dict(self) -> dict:
        return {"attenuation_db": self.attenuation_db, "lna_db": self.lna_db, "if_db": self.if_db}


# Automatic gain: settings from least to most gain with the strongest estimated input level (dBm) they are used for.
# The limits keep the LNAs out of compression (with 40 dB the input IP3 is only about -42 dBm) and the ADC below -12 dBFS.
LADDER = [(RxGain(30, 0, 20), 99.0), (RxGain(20, 0, 20), 8.0), (RxGain(10, 0, 20), -2.0), (RxGain(0, 0, 20), -12.0),
          (RxGain(0, 0, 30), -22.0), (RxGain(0, 20, 30), -40.0), (RxGain(0, 40, 30), -62.0)]
SWEEP_TOP = 5  # wide sweeps: signals outside the captured band also drive the LNA


def packet(cmd: int, data: bytes = b"") -> bytes:
    """8-byte header (type 'command' in the top nibble, length in bytes), command, data, zero padding to 200 bytes."""
    n = 12 + len(data)
    return (struct.pack("<IHHI", 0, n, 0x8000, cmd) + data).ljust(PACKET, b"\0")


def find_reply(block: bytes) -> bytes | None:
    """The 200 bytes after the magic word, or None."""
    i = block.find(REPLY_MAGIC)
    return block[i + 8 : i + 8 + PACKET] if i >= 0 else None


def parse_id(reply: bytes) -> str:
    return reply[12:32].split(b"\0")[0].decode("ascii", "replace")


def parse_parameters(reply: bytes) -> dict:
    """Name and frequency ranges (MHz) of both ports."""
    body = reply[12:]
    name = body[2:10].split(b"\0")[0].decode("ascii", "replace")
    out: dict = {"name": name}
    for i, key in enumerate(("port1_rx", "port2_rx", "port1_tx", "port2_tx")):
        lo, hi = struct.unpack_from("<HH", body, 10 + 6 * i + 2)
        out[key + "_hz"] = [lo * 1_000_000, hi * 1_000_000]
    return out


class Session:
    """The opened device in remote control."""

    def __init__(self, dev, ppm: float = 0.0):
        self.dev, self.ppm = dev, ppm
        for p in (d3xx.EP_CMD_OUT, d3xx.EP_IQ_OUT, d3xx.EP_REPLY_IN, d3xx.EP_IQ_IN):
            dev.set_timeout(p, 2000)

    def command(self, cmd: int, data: bytes = b"") -> None:
        self.dev.write(d3xx.EP_CMD_OUT, packet(cmd, data))
        time.sleep(0.01)

    def query(self, cmd: int, tries: int = 3) -> bytes:
        for _ in range(tries):
            self.command(cmd)
            try:
                for _ in range(6):
                    reply = find_reply(self.dev.read(d3xx.EP_REPLY_IN, REPLY_READ))
                    if reply is not None:
                        return reply
            except d3xx.D3xxError as e:
                if e.status != d3xx.FT_TIMEOUT:
                    raise
        raise KcError(
            "The KC908 does not answer. On the instrument: FUNC -> Remote Mode -> ENTER (display 'Waiting for connection'), "
            "and do not press back."
        )

    def identify(self) -> dict:
        return {"serial": parse_id(self.query(QUERY_ID))} | parse_parameters(self.query(QUERY_PARAMETERS))

    # -- receive --------------------------------------------------------------------------------
    def set_gain(self, g: RxGain) -> None:
        self.command(ATT, bytes([g.attenuation_db]))
        self.command(GAIN, bytes([g.if_db]))
        self.command(EXT_AMP, struct.pack("<b", g.lna_db // 20 - 1))

    def set_freq(self, hz: float, tx: int = 0) -> None:
        self.command(FREQ | tx, struct.pack("<Q", round(hz * (1 + self.ppm * 1e-6))))

    @contextmanager
    def receiver(self, center_hz: float, rate: float, gain: RxGain):
        """Running, settled IQ stream."""
        self.command(PORT, bytes([RX_PORT]))
        self.set_freq(center_hz)
        self.set_gain(gain)
        self.command(BANDWIDTH, struct.pack("<I", round(rate)))
        time.sleep(6 * COMMAND_S)
        rx = Receiver(self, rate)
        try:
            rx.start()
            rx.settle(2)
            yield rx
        finally:
            rx.stop()


class Receiver:
    DEPTH = 16

    def __init__(self, session: Session, rate: float):
        self.s, self.rate = session, rate
        # about 6 ms per transfer, within sensible limits
        self.block = int(min(max(2 ** round(np.log2(rate * 4 * 0.0065)), 1 << 16), 1 << 19))
        self._pipe = None
        self._rest = np.empty(0, np.int16)

    def start(self) -> None:
        self._pipe = d3xx.AsyncPipe(self.s.dev, d3xx.EP_IQ_IN, self.block, self.DEPTH)
        for _ in range(self.DEPTH):
            self._pipe.submit()
        self.s.command(START)

    def stop(self) -> None:
        pipe, self._pipe = self._pipe, None
        try:
            if pipe is not None:
                pipe.drain()  # before STOP, while data still flow
            self.s.command(STOP)
        finally:
            if pipe is not None:
                pipe.close()

    def _next(self) -> np.ndarray:
        data = np.frombuffer(self._pipe.complete(), np.int16).copy()
        self._pipe.submit()
        return data

    def settle(self, commands: int = 1) -> None:
        """Discard everything until this many commands have taken effect; then the queue holds only fresh samples."""
        self._rest = np.empty(0, np.int16)
        end = time.perf_counter() + commands * COMMAND_S + SETTLE_S
        while time.perf_counter() < end:
            self._next()

    def flush(self) -> None:
        """Drop stale samples after a pause in reading (the device loses samples while nobody reads)."""
        self.settle(0)

    def retune(self, hz: float) -> None:
        self.s.set_freq(hz)
        self.settle()

    def regain(self, g: RxGain) -> None:
        self.s.set_gain(g)
        self.settle(3)

    def read_raw(self, n: int) -> np.ndarray:
        """n consecutive samples, int16 array (n, 2)."""
        out = np.empty(2 * n, np.int16)
        have = min(len(self._rest), 2 * n)
        out[:have] = self._rest[:have]
        self._rest = self._rest[have:]
        while have < 2 * n:
            data = self._next()
            take = min(len(data), 2 * n - have)
            out[have : have + take] = data[:take]
            have += take
            self._rest = data[take:]
        return out.reshape(n, 2)

    def read(self, n: int) -> np.ndarray:
        """n consecutive complex samples, |x| = 1 at the saturation level (0 dBFS)."""
        return to_complex(self.read_raw(n))


def to_complex(raw: np.ndarray) -> np.ndarray:
    x = np.empty(len(raw), np.complex64)
    x.real, x.imag = raw[:, 0], raw[:, 1]
    x /= CLIP
    return x


def tx_words(x: np.ndarray, swap: bool) -> np.ndarray:
    """Complex samples (|x| <= 1) -> interleaved int16 as the device expects them (12 bits, left aligned)."""
    a = np.empty((len(x), 2), np.int16)
    i, q = np.round(x.real * TX_FULL), np.round(x.imag * TX_FULL)
    a[:, 0], a[:, 1] = ((q, i) if swap else (i, q))
    return a << 4


class Transmitter:
    """Repeats a waveform on port 1 in a background thread until stopped."""

    BLOCK = 1 << 16
    DEPTH = 16

    def __init__(self, session: Session, freq_hz: float, rate: float, words: np.ndarray, attenuation_db: int, gain_db: int):
        n = self.BLOCK // 4
        if len(words) % n:
            raise ValueError("the waveform must fill whole blocks")
        self._blocks = [words[k : k + n].tobytes() for k in range(0, len(words), n)]
        self.s, self.freq_hz, self.rate, self.att, self.gain = session, freq_hz, rate, attenuation_db, gain_db
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.error: str | None = None
        self.blocks_sent = 0
        self._pipe = None

    def start(self) -> None:
        s = self.s
        s.command(PORT | TX, bytes([TX_PORT]))
        s.set_freq(self.freq_hz, TX)
        s.command(ATT | TX, bytes([self.att]))
        s.command(GAIN | TX, bytes([self.gain]))
        s.command(BANDWIDTH | TX, struct.pack("<I", round(self.rate)))
        time.sleep(0.5)
        self._pipe = d3xx.AsyncPipe(s.dev, d3xx.EP_IQ_OUT, self.BLOCK, self.DEPTH)
        s.command(START | TX)
        self._thread.start()

    def _run(self) -> None:
        k = 0
        try:
            while not self._stop.is_set():
                while self._pipe.pending < self.DEPTH:
                    self._pipe.submit(self._blocks[k])
                    k = (k + 1) % len(self._blocks)
                self._pipe.complete()
                self.blocks_sent += 1
            self._pipe.drain()  # while the device still takes samples
        except Exception as e:  # noqa: BLE001
            self.error = f"{type(e).__name__}: {e}"

    def stop(self) -> None:
        """Always tries to send the stop command, even after a stream error."""
        self._stop.set()
        if self._thread.ident is not None:
            self._thread.join(1)
        try:
            self.s.command(STOP | TX)
        finally:
            if self._thread.ident is not None:
                self._thread.join(5)
            if self._pipe is not None:
                self._pipe.close()
                self._pipe = None


class KC908:
    """Keeps the connection between operations and closes it after IDLE_CLOSE_S without use."""

    def __init__(self, index: int = 0):
        self.index = index
        self.ppm = 0.0  # reference error: the device's frequency scale reads high by this much
        self.lock = threading.RLock()
        self._tx: Transmitter | None = None
        self._tx_info: dict | None = None
        self._timer: threading.Timer | None = None
        self._watchdog: subprocess.Popen | None = None
        self.last_tx_end: str | None = None
        self._session: Session | None = None
        self._idle_timer: threading.Timer | None = None
        self._in_use = False
        self._usb: dict = {}

    def _open(self) -> Session:
        """Connect; opening sometimes makes the device re-enumerate on USB 3, so try again for a while."""
        end, error = time.monotonic() + OPEN_RETRY_S, None
        while True:
            try:
                devices = d3xx.list_devices()
                if self.index < len(devices):
                    s = self._open_once()
                    self._usb = devices[self.index]
                    return s
            except d3xx.D3xxError as e:
                error = e
            if time.monotonic() > end:
                break
            time.sleep(0.3)
        raise KcError(
            (f"The KC908 cannot be opened ({error}); is another program such as HDSDR using it? " if error else
             "No KC908 (FTDI FT601) found. ") +
            "Connect the USB 3.0 port on the left side (not the charging port) and enable FUNC -> Remote Mode -> ENTER; the "
            "FTDI D3XX driver must be installed."
        )

    def _open_once(self) -> Session:
        s = Session(d3xx.Device(self.index), self.ppm)
        try:
            time.sleep(0.1)
            s.command(CONNECT)
            time.sleep(0.1)
            # A transmission whose host process died goes on as a carrier; connecting does not end it.
            s.command(STOP | TX)
            s.command(STOP)  # likewise for a reception
            time.sleep(2 * COMMAND_S)
        except Exception:
            s.dev.close()
            raise
        return s

    @staticmethod
    def _close(s: Session) -> None:
        try:
            s.command(DISCONNECT)
            time.sleep(0.05)
        finally:
            s.dev.close()

    def _acquire(self) -> Session:
        """The connected session (checked), or a new one. Call with the lock held."""
        if self._idle_timer is not None:
            self._idle_timer.cancel()
            self._idle_timer = None
        s, self._session = self._session, None
        if s is not None:
            try:
                s.command(CONNECT)  # fails if the cable was pulled; harmless otherwise
                s.ppm = self.ppm
                return s
            except d3xx.D3xxError:
                self._discard(s)
        return self._open()

    def _release(self, s: Session) -> None:
        """Keep the connection for the next call and close it after a while without use."""
        self._session = s
        self._idle_timer = threading.Timer(IDLE_CLOSE_S, self._idle_close, (s,))
        self._idle_timer.daemon = True
        self._idle_timer.start()

    @staticmethod
    def _discard(s: Session) -> None:
        try:
            s.dev.close()
        except d3xx.D3xxError:
            pass

    def _idle_close(self, s: Session) -> None:
        with self.lock:
            if self._session is s:
                self.disconnect()

    def disconnect(self) -> None:
        """Release the instrument (other programs, keypad)."""
        with self.lock:
            if self._idle_timer is not None:
                self._idle_timer.cancel()
                self._idle_timer = None
            s, self._session = self._session, None
            if s is not None:
                try:
                    self._close(s)
                except d3xx.D3xxError:
                    pass

    def usb(self) -> dict:
        with self.lock:
            if self._session is not None or self._tx is not None or self._in_use:
                return self._usb  # the library reports no details of an open device
            devices = d3xx.list_devices()
            return devices[self.index] if self.index < len(devices) else {}

    @contextmanager
    def session(self):
        with self.lock:
            if self._tx is not None:
                raise KcError("The KC908 is transmitting (no duplex): call tx_off first")
            s = self._acquire()
            self._in_use = True
            try:
                yield s
            except BaseException as e:
                if isinstance(e, d3xx.D3xxError):
                    self._discard(s)
                else:
                    self._release(s)
                raise
            else:
                self._release(s)
            finally:
                self._in_use = False

    def max_rate(self) -> float:
        return MAX_RATE if "USB 3" in self.usb().get("usb_speed", "") else USB2_MAX_RATE

    def stream_rate(self) -> float:
        return min(self.max_rate(), USB3_STREAM_RATE)

    def check_rate(self, rate: float) -> None:
        top = self.max_rate()
        if not MIN_RATE <= rate <= top:
            raise KcError(f"sample rate {rate:g}: allowed 2e6 to {top:g} S/s" +
                          (" (USB 2 connection; USB 3 allows 40e6)" if top < MAX_RATE else ""))

    # -- transmit -------------------------------------------------------------------------------
    @property
    def transmitting(self) -> dict | None:
        with self.lock:
            if self._tx is None:
                return None
            info = dict(self._tx_info)
            if self._tx.error:
                info["error"] = self._tx.error
            info["off_in_s"] = round(max(0.0, info.pop("_until") - time.monotonic()), 1)
            return info

    def transmit(self, freq_hz: float, rate: float, words: np.ndarray, att: int, gain: int, duration_s: float, info: dict):
        with self.lock:
            self.tx_off("replaced by a new transmission")
            s = self._acquire()
            try:
                self._watchdog = start_watchdog(self.index)
                tx = Transmitter(s, freq_hz, rate, words, att, gain)
                try:
                    tx.start()
                except Exception:
                    tx.stop()
                    raise
            except Exception:
                self._discard(s)
                self._dismiss_watchdog(False)
                raise
            self._tx, self._tx_info = tx, info | {"_until": time.monotonic() + duration_s}
            self._timer = threading.Timer(duration_s, self._expire, (tx,))
            self._timer.daemon = True
            self._timer.start()
        time.sleep(0.3)
        if tx.error:
            err = tx.error
            self.tx_off(f"failed: {err}")
            raise KcError(f"The transmission failed: {err}")
        return self.transmitting

    def _dismiss_watchdog(self, ok: bool = True) -> None:
        """ok=False: the stop command failed; let the watchdog try it on a fresh connection."""
        w, self._watchdog = self._watchdog, None
        if w is None:
            return
        try:
            if ok:
                w.stdin.write(b"ok")
            w.stdin.close()
        except OSError:
            pass

    def _expire(self, tx: Transmitter) -> None:
        with self.lock:
            if self._tx is tx:
                self.tx_off("duration elapsed")

    def tx_off(self, reason: str = "tx_off") -> dict:
        with self.lock:
            tx, self._tx = self._tx, None
            if self._timer is not None:
                self._timer.cancel()
                self._timer = None
            if tx is None:
                return {"transmitting": False, "was_transmitting": False}
            self.last_tx_end = reason
            sent, error = tx.blocks_sent, tx.error
            stopped = False
            try:
                tx.stop()
                stopped = True
            finally:
                if stopped and not error:
                    self._release(tx.s)
                else:
                    self._discard(tx.s)
                self._dismiss_watchdog(stopped)
            return {"transmitting": False, "was_transmitting": True, "stream_blocks_sent": sent, "stream_error": error}


# ------------------------------------------------------------------------------------------ watchdog
def emergency_stop(index: int) -> None:
    """Connect and stop a transmission left behind by a dead process."""
    s = Session(d3xx.Device(index))
    try:
        time.sleep(0.1)
        s.command(CONNECT)
        time.sleep(0.1)
        s.command(STOP | TX)
        time.sleep(0.1)
        s.command(DISCONNECT)
        time.sleep(0.05)
    finally:
        s.dev.close()


def start_watchdog(index: int) -> subprocess.Popen:
    """Helper process that stops the transmitter if this process dies."""
    flags = subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0
    return subprocess.Popen(
        [sys.executable, "-m", "kc908_mcp.watchdog", str(index)], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, creationflags=flags,
    )
