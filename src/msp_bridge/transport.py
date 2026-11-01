"""
MSP transports: a serial port (pyserial, lazy import) and a loopback pair
for tests and for linking with the flight controller simulator without hardware.

The interface is minimal and synchronous: write(bytes) and read(max_bytes, timeout) → bytes
(empty bytes = no data). Frame parsing is separate, in codec.MspDecoder.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable, Deque, Optional, Tuple


class TransportError(IOError):
    """The port is closed, the cable is disconnected or the library is unavailable."""


class Transport:
    name: str = "transport"

    def write(self, data: bytes) -> int:
        raise NotImplementedError

    def read(self, max_bytes: int = 4096, timeout: float = 0.0) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass

    @property
    def is_open(self) -> bool:
        return True

    @property
    def in_waiting(self) -> int:
        return 0

    # context manager
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


# ----------------------------------------------------------------------------- serial
def _import_pyserial():
    try:
        import serial  # type: ignore
    except ImportError as exc:  # pragma: no cover - depends on the environment
        raise TransportError(
            "pyserial is not installed: for SerialTransport run `pip install pyserial` "
            "(the `serial` module). Tests and the simulator work without it via LoopbackTransport."
        ) from exc
    if not hasattr(serial, "Serial"):
        raise TransportError(
            "the `serial` module was imported, but it is not pyserial (no Serial class) — "
            "perhaps the `serial` package is installed instead of `pyserial`."
        )
    return serial


class SerialTransport(Transport):
    """
    UART/USB port of the flight controller. For Betaflight MSP: 8N1, 115200 baud by default
    (the msp_baudrate value in the `serial …` of the author's dump). The exclusive parameter blocks
    the port being opened simultaneously by the Configurator (supported by pyserial ≥ 3.3 on POSIX).
    """

    def __init__(self, port: str, baudrate: int = 115200, write_timeout: float = 0.5,
                 exclusive: bool = True, open_now: bool = True):
        self.port_name = port
        self.baudrate = int(baudrate)
        self.write_timeout = write_timeout
        self.exclusive = exclusive
        self.name = f"serial:{port}@{baudrate}"
        self._ser = None
        self.bytes_tx = 0
        self.bytes_rx = 0
        if open_now:
            self.open()

    def open(self) -> None:
        serial = _import_pyserial()
        try:
            self._ser = serial.Serial(
                port=self.port_name, baudrate=self.baudrate, bytesize=8, parity="N", stopbits=1,
                timeout=0, write_timeout=self.write_timeout, exclusive=self.exclusive,
            )
        except Exception as exc:          # serial.SerialException and OS errors
            raise TransportError(f"could not open {self.port_name}: {exc}") from exc

    @property
    def is_open(self) -> bool:
        return self._ser is not None and bool(getattr(self._ser, "is_open", False))

    @property
    def in_waiting(self) -> int:
        if not self.is_open:
            return 0
        try:
            return int(self._ser.in_waiting)
        except Exception:
            return 0

    def write(self, data: bytes) -> int:
        if not self.is_open:
            raise TransportError(f"{self.name}: port closed")
        try:
            n = self._ser.write(bytes(data))
        except Exception as exc:
            raise TransportError(f"{self.name}: write error: {exc}") from exc
        self.bytes_tx += n or 0
        return n or 0

    def read(self, max_bytes: int = 4096, timeout: float = 0.0) -> bytes:
        if not self.is_open:
            raise TransportError(f"{self.name}: port closed")
        try:
            self._ser.timeout = timeout
            if timeout <= 0:
                n = min(max_bytes, self.in_waiting)
                data = self._ser.read(n) if n > 0 else b''
            else:
                data = self._ser.read(1)
                if data:
                    n = min(max_bytes - 1, self.in_waiting)
                    if n > 0:
                        data += self._ser.read(n)
        except Exception as exc:
            raise TransportError(f"{self.name}: read error: {exc}") from exc
        self.bytes_rx += len(data)
        return bytes(data)

    def reset_input_buffer(self) -> None:
        if self.is_open:
            self._ser.reset_input_buffer()

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None


# ----------------------------------------------------------------------------- loopback
FaultFn = Callable[[bytes], bytes]


class LoopbackTransport(Transport):
    """
    One end of a virtual cable. LoopbackTransport.pair() → (host, flight controller):
    whatever one writes, the other reads. For tests:
      * set_fault(fn) — fn(bytes) → bytes is applied to outgoing data (corruption, byte loss);
      * inject(bytes) — feed "noise" directly into the input buffer of this end;
      * disconnect() — "pull the cable": write raises TransportError, read returns b'';
      * chunk_size — read returns at most chunk_size bytes at a time (checks byte-at-a-time parsing).
    Thread-safe (Condition); read with timeout>0 blocks until data arrives or the timeout expires.
    """

    def __init__(self, name: str = "loopback"):
        self.name = name
        self._rx: Deque[bytes] = deque()
        self._cv = threading.Condition()
        self._peer: Optional["LoopbackTransport"] = None
        self._open = True
        self._fault: Optional[FaultFn] = None
        self.chunk_size: Optional[int] = None
        self.bytes_tx = 0
        self.bytes_rx = 0
        self.writes = 0

    @classmethod
    def pair(cls, name_a: str = "host", name_b: str = "fc") -> Tuple["LoopbackTransport", "LoopbackTransport"]:
        a, b = cls(name_a), cls(name_b)
        a._peer, b._peer = b, a
        return a, b

    # --- fault control ---
    def set_fault(self, fn: Optional[FaultFn]) -> None:
        self._fault = fn

    def inject(self, data: bytes) -> None:
        self._deliver(bytes(data))

    def disconnect(self) -> None:
        self._open = False
        with self._cv:
            self._cv.notify_all()

    def reconnect(self) -> None:
        self._open = True

    # --- Transport ---
    @property
    def is_open(self) -> bool:
        return self._open

    @property
    def in_waiting(self) -> int:
        with self._cv:
            return sum(len(chunk) for chunk in self._rx)

    def _deliver(self, data: bytes) -> None:
        if not data:
            return
        with self._cv:
            self._rx.append(data)
            self._cv.notify_all()

    def write(self, data: bytes) -> int:
        if not self._open or self._peer is None or not self._peer._open:
            raise TransportError(f"{self.name}: line broken")
        data = bytes(data)
        self.writes += 1
        self.bytes_tx += len(data)
        if self._fault is not None:
            data = self._fault(data)
        self._peer._deliver(data)
        return len(data)

    def read(self, max_bytes: int = 4096, timeout: float = 0.0) -> bytes:
        if self.chunk_size:
            max_bytes = min(max_bytes, self.chunk_size)
        deadline = time.monotonic() + timeout if timeout > 0 else None
        with self._cv:
            while not self._rx and self._open:
                if deadline is None:
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cv.wait(remaining)
            out = bytearray()
            while self._rx and len(out) < max_bytes:
                chunk = self._rx[0]
                take = max_bytes - len(out)
                if len(chunk) <= take:
                    out += chunk
                    self._rx.popleft()
                else:
                    out += chunk[:take]
                    self._rx[0] = chunk[take:]
        self.bytes_rx += len(out)
        return bytes(out)

    def close(self) -> None:
        self.disconnect()


# ----------------------------------------------------------------------------- helpers
def make_byte_dropper(every_n: int) -> FaultFn:
    """A fault for set_fault: drops every nth byte of the outgoing buffer."""
    counter = {"i": 0}

    def fault(data: bytes) -> bytes:
        out = bytearray()
        for b in data:
            counter["i"] += 1
            if counter["i"] % every_n != 0:
                out.append(b)
        return bytes(out)
    return fault


def make_bit_flipper(byte_index: int, mask: int = 0x01) -> FaultFn:
    """A fault: inverts the bits of mask in byte byte_index of every write()."""
    def fault(data: bytes) -> bytes:
        if byte_index < len(data):
            out = bytearray(data)
            out[byte_index] ^= mask
            return bytes(out)
        return data
    return fault
