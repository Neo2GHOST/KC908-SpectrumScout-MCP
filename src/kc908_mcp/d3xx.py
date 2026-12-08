"""Minimal ctypes wrapper of the FTDI D3XX library (FT601 USB 3.0 FIFO bridge).

The chip configuration (EEPROM) is only read, never written.
"""

import ctypes as ct
import os
import threading
import time
from pathlib import Path

EP_CMD_OUT, EP_IQ_OUT, EP_REPLY_IN, EP_IQ_IN = 0x02, 0x03, 0x82, 0x83
FT_OK, FT_TIMEOUT, FT_IO_PENDING, FT_IO_INCOMPLETE = 0, 19, 24, 25

STATUS = (
    "OK INVALID_HANDLE DEVICE_NOT_FOUND DEVICE_NOT_OPENED IO_ERROR INSUFFICIENT_RESOURCES INVALID_PARAMETER "
    "INVALID_BAUD_RATE DEVICE_NOT_OPENED_FOR_ERASE DEVICE_NOT_OPENED_FOR_WRITE FAILED_TO_WRITE_DEVICE "
    "EEPROM_READ_FAILED EEPROM_WRITE_FAILED EEPROM_ERASE_FAILED EEPROM_NOT_PRESENT EEPROM_NOT_PROGRAMMED INVALID_ARGS "
    "NOT_SUPPORTED NO_MORE_ITEMS TIMEOUT OPERATION_ABORTED RESERVED_PIPE INVALID_CONTROL_REQUEST_DIRECTION "
    "INVALID_CONTROL_REQUEST_TYPE IO_PENDING IO_INCOMPLETE HANDLE_EOF BUSY NO_SYSTEM_RESOURCES DEVICE_LIST_NOT_READY "
    "DEVICE_NOT_CONNECTED INCORRECT_DEVICE_PATH OTHER_ERROR"
).split()


class D3xxError(Exception):
    def __init__(self, what: str, status: int):
        self.status = status
        name = STATUS[status] if status < len(STATUS) else status
        super().__init__(f"{what}: FT_{name}")


class Overlapped(ct.Structure):
    _fields_ = [("Internal", ct.c_void_p), ("InternalHigh", ct.c_void_p), ("Offset", ct.c_ulong),
                ("OffsetHigh", ct.c_ulong), ("hEvent", ct.c_void_p)]


class _Node(ct.Structure):
    _fields_ = [("Flags", ct.c_ulong), ("Type", ct.c_ulong), ("ID", ct.c_ulong), ("LocId", ct.c_ulong),
                ("SerialNumber", ct.c_char * 16), ("Description", ct.c_char * 32), ("ftHandle", ct.c_void_p)]


class _ChipConfig(ct.Structure):
    _fields_ = [("VendorID", ct.c_ushort), ("ProductID", ct.c_ushort), ("StringDescriptors", ct.c_ubyte * 128),
                ("bInterval", ct.c_ubyte), ("PowerAttributes", ct.c_ubyte), ("PowerConsumption", ct.c_ushort),
                ("Reserved2", ct.c_ubyte), ("FIFOClock", ct.c_ubyte), ("FIFOMode", ct.c_ubyte),
                ("ChannelConfig", ct.c_ubyte), ("OptionalFeatureSupport", ct.c_ushort),
                ("BatteryChargingGPIOConfig", ct.c_ubyte), ("FlashEEPROMDetection", ct.c_ubyte),
                ("MSIO_Control", ct.c_ulong), ("GPIO_Control", ct.c_ulong)]


_dll = None


def _wait(event, ms: int) -> int:
    """WaitForSingleObject; 0 = signalled."""
    k = ct.windll.kernel32
    k.WaitForSingleObject.argtypes, k.WaitForSingleObject.restype = [ct.c_void_p, ct.c_ulong], ct.c_ulong
    return k.WaitForSingleObject(event, ms)


def dll_path() -> Path:
    env = os.environ.get("KC908_D3XX_DLL")
    return Path(env) if env else Path(__file__).resolve().parents[2] / "vendor" / "FTD3XX.dll"


def lib():
    global _dll
    if _dll is None:
        path = dll_path()
        if not path.is_file():
            raise FileNotFoundError(f"{path} not found: copy the x64 FTD3XX.dll there (see README) or set KC908_D3XX_DLL")
        d = ct.WinDLL(str(path))
        h, u8, u32, p = ct.c_void_p, ct.c_ubyte, ct.c_ulong, ct.POINTER
        protos = {
            "FT_CreateDeviceInfoList": [p(u32)],
            "FT_GetDeviceInfoList": [p(_Node), p(u32)],
            "FT_Create": [h, u32, p(h)],
            "FT_Close": [h],
            "FT_WritePipe": [h, u8, h, u32, p(u32), h],
            "FT_ReadPipe": [h, u8, h, u32, p(u32), h],
            "FT_GetOverlappedResult": [h, h, p(u32), ct.c_int],
            "FT_InitializeOverlapped": [h, h],
            "FT_ReleaseOverlapped": [h, h],
            "FT_SetPipeTimeout": [h, u8, u32],
            "FT_AbortPipe": [h, u8],
            "FT_SetStreamPipe": [h, u8, u8, u8, u32],
            "FT_ClearStreamPipe": [h, u8, u8, u8],
            "FT_GetChipConfiguration": [h, h],
            "FT_GetDriverVersion": [h, p(u32)],
            "FT_GetLibraryVersion": [p(u32)],
        }
        for name, args in protos.items():
            fn = getattr(d, name)
            fn.argtypes, fn.restype = args, ct.c_ulong
        _dll = d
    return _dll


def _bounded(fn, *args, seconds: float = 3.0) -> bool:
    """Call a driver function that may never return; False = it has not returned (its thread is abandoned)."""
    t = threading.Thread(target=fn, args=args, daemon=True)
    t.start()
    t.join(seconds)
    return not t.is_alive()


def _check(what: str, status: int) -> None:
    if status != FT_OK:
        raise D3xxError(what, status)


def _version(v: int) -> str:
    return f"{v >> 24}.{v >> 16 & 0xFF}.{v & 0xFFFF}"


def list_devices() -> list[dict]:
    """All FT60x devices; opens nothing."""
    d, n = lib(), ct.c_ulong(0)
    _check("FT_CreateDeviceInfoList", d.FT_CreateDeviceInfoList(ct.byref(n)))
    if not n.value:
        return []
    nodes = (_Node * n.value)()
    _check("FT_GetDeviceInfoList", d.FT_GetDeviceInfoList(nodes, ct.byref(n)))
    return [
        {"index": i, "usb_serial": x.SerialNumber.decode("ascii", "replace"),
         "description": x.Description.decode("ascii", "replace"), "id": f"{x.ID:08X}",
         "usb_speed": "USB 3 SuperSpeed" if x.Flags & 4 else "USB 2 High Speed" if x.Flags & 2 else "unknown",
         "in_use": bool(x.Flags & 1)}
        for i, x in enumerate(nodes[: n.value])
    ]


class Device:
    """An open FT601. Every transfer is bounded by the pipe timeout."""

    def __init__(self, index: int = 0):
        self._d = lib()
        self._h = ct.c_void_p()
        _check("FT_Create (is another program such as HDSDR using the device?)",
               self._d.FT_Create(ct.c_void_p(index), 0x10, ct.byref(self._h)))

    def close(self) -> None:
        if self._h:
            h, self._h = self._h, ct.c_void_p()
            if not _bounded(self._d.FT_Close, h):
                raise D3xxError("FT_Close hangs in the driver; reconnect the USB cable of the KC908", FT_TIMEOUT)

    def versions(self) -> dict:
        drv, dl = ct.c_ulong(), ct.c_ulong()
        self._d.FT_GetDriverVersion(self._h, ct.byref(drv))
        self._d.FT_GetLibraryVersion(ct.byref(dl))
        return {"d3xx_driver": _version(drv.value), "d3xx_library": _version(dl.value)}

    def chip_config(self) -> dict:
        c = _ChipConfig()
        _check("FT_GetChipConfiguration", self._d.FT_GetChipConfiguration(self._h, ct.byref(c)))
        return {"vid_pid": f"{c.VendorID:04X}:{c.ProductID:04X}", "fifo_clock": c.FIFOClock, "fifo_mode": c.FIFOMode,
                "channel_config": c.ChannelConfig, "optional_features": c.OptionalFeatureSupport}

    def set_timeout(self, pipe: int, ms: int) -> None:
        _check("FT_SetPipeTimeout", self._d.FT_SetPipeTimeout(self._h, pipe, ms))

    def set_stream(self, pipe: int, size: int) -> None:
        _check("FT_SetStreamPipe", self._d.FT_SetStreamPipe(self._h, 0, 0, pipe, size))

    def clear_stream(self, pipe: int) -> None:
        self._d.FT_ClearStreamPipe(self._h, 0, 0, pipe)

    def abort(self, pipe: int) -> bool:
        """With queued transfers and no data flowing the driver (1.3.0.2, USB 3) may never return from this."""
        return _bounded(self._d.FT_AbortPipe, self._h, pipe)

    def write(self, pipe: int, data: bytes) -> int:
        n = ct.c_ulong(0)
        buf = ct.create_string_buffer(data, len(data))
        st = self._d.FT_WritePipe(self._h, pipe, buf, len(data), ct.byref(n), None)
        if st != FT_OK:
            self.abort(pipe)
            raise D3xxError(f"write to pipe 0x{pipe:02X}", st)
        return n.value

    def read(self, pipe: int, size: int) -> bytes:
        """Blocking read; raises D3xxError (FT_TIMEOUT) when nothing arrives within the pipe timeout."""
        n = ct.c_ulong(0)
        buf = ct.create_string_buffer(size)
        st = self._d.FT_ReadPipe(self._h, pipe, buf, size, ct.byref(n), None)
        if st != FT_OK:
            self.abort(pipe)
            raise D3xxError(f"read from pipe 0x{pipe:02X}", st)
        return buf.raw[: n.value]


class AsyncPipe:
    """Queue of overlapped transfers of one fixed size on one pipe, completed in order.

    Waiting is bounded here: the driver's pipe timeout does not reliably end overlapped transfers.
    """

    TIMEOUT_MS = 3000
    _leaked: list = []  # buffers that the driver may still write to; must never be freed

    def __init__(self, dev: Device, pipe: int, block: int, depth: int):
        self._dev, self._d, self._pipe = dev, dev._d, pipe
        self.block, self.depth = block, depth
        self._buf = [ct.create_string_buffer(block) for _ in range(depth)]
        self._ov = [Overlapped() for _ in range(depth)]
        self._n = [ct.c_ulong(0) for _ in range(depth)]
        self._head, self.pending = 0, 0
        self._init = 0
        try:
            dev.set_stream(pipe, block)
            for o in self._ov:
                _check("FT_InitializeOverlapped", self._d.FT_InitializeOverlapped(dev._h, ct.byref(o)))
                self._init += 1
        except Exception:
            self.close()
            raise

    def submit(self, data: bytes | None = None) -> None:
        """Queue a read, or a write of exactly one block."""
        i = (self._head + self.pending) % self.depth
        fn = self._d.FT_ReadPipe
        if data is not None:
            if len(data) != self.block:
                raise ValueError("a write must be exactly one block")
            ct.memmove(self._buf[i], data, self.block)
            fn = self._d.FT_WritePipe
        st = fn(self._dev._h, self._pipe, self._buf[i], self.block, ct.byref(self._n[i]), ct.byref(self._ov[i]))
        if st not in (FT_OK, FT_IO_PENDING):
            raise D3xxError(f"transfer on pipe 0x{self._pipe:02X}", st)
        self.pending += 1

    def complete(self, timeout_ms: int | None = None) -> memoryview:
        """Wait for the oldest transfer. The view is valid until the slot is reused.

        After a timeout the transfer is still pending.
        """
        i = self._head
        if _wait(self._ov[i].hEvent, self.TIMEOUT_MS if timeout_ms is None else timeout_ms) != 0:
            raise D3xxError(f"stream on pipe 0x{self._pipe:02X}", FT_TIMEOUT)
        st = self._d.FT_GetOverlappedResult(self._dev._h, ct.byref(self._ov[i]), ct.byref(self._n[i]), 0)
        if st == FT_IO_INCOMPLETE:
            raise D3xxError(f"stream on pipe 0x{self._pipe:02X}", FT_TIMEOUT)
        self._head, self.pending = (i + 1) % self.depth, self.pending - 1
        if st != FT_OK:
            raise D3xxError(f"stream on pipe 0x{self._pipe:02X}", st)
        return memoryview(self._buf[i])[: self._n[i].value]

    def drain(self, seconds: float = 1.0) -> bool:
        """Let the queued transfers finish while the device is still streaming; True = nothing is queued any more."""
        end = time.monotonic() + seconds
        while self.pending:
            before = self.pending
            try:
                self.complete(max(0, int(1000 * (end - time.monotonic()))))
            except D3xxError:
                if self.pending == before:
                    return False
        return True

    def close(self) -> None:
        """Drain first. Aborting is the last resort, because the driver may hang in it."""
        if self.pending:
            aborted = self._dev.abort(self._pipe)
            if not aborted or not self.drain():  # keep the memory alive for the driver
                self._leaked.append((self._buf, self._ov, self._n))
                self.pending = self._init = 0
                raise D3xxError("transfers could not be aborted; reconnect the USB cable of the KC908", FT_TIMEOUT)
        for o in self._ov[: self._init]:
            self._d.FT_ReleaseOverlapped(self._dev._h, ct.byref(o))
        self._init = 0
        self._dev.clear_stream(self._pipe)
