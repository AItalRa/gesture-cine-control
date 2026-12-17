"""
SBUS decoder for the pilot's DJI FPV Remote Controller 3 (RC3 -> Goggles 3 -> O4 Air Unit -> yellow SBUS wire).

Used by Neo mode: the onboard computer is the flight controller's only receiver (feature RX_MSP), so it reads the
pilot's SBUS itself and hands the aircraft to the pilot when the override switch is on.

Frame (25 bytes): 0x0F | 22 bytes = 16 channels x 11 bits, LSB first | flags | 0x00.
Flags byte: bit0 ch17, bit1 ch18, bit2 frame lost, bit3 failsafe (uwarg SBUS notes; rosflight rc_sbus.cpp).
Raw -> microseconds: 192..1792 maps to 1000..2000 in Betaflight, i.e. us = 5*raw/8 + 880.
Electrical (NOT handled here, NOT verified on hardware): SBUS is inverted UART 100000 baud 8E2
(DJI "SBUS Baud Fast" = 200000); the Radxa UART needs an external inverter unless the pin can invert.
Stdlib only.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

FRAME_LEN = 25
HEADER = 0x0F
FOOTER = 0x00
CHANNELS = 16

FLAG_CH17 = 0x01
FLAG_CH18 = 0x02
FLAG_FRAME_LOST = 0x04
FLAG_FAILSAFE = 0x08


def raw_to_us(raw: int) -> int:
    return (5 * raw) // 8 + 880


def us_to_raw(us: int) -> int:
    return max(0, min(2047, ((us - 880) * 8 + 2) // 5))


@dataclass(frozen=True)
class SbusFrame:
    raw: List[int]
    flags: int

    @property
    def us(self) -> List[int]:
        return [raw_to_us(v) for v in self.raw]

    @property
    def failsafe(self) -> bool:
        return bool(self.flags & FLAG_FAILSAFE)

    @property
    def frame_lost(self) -> bool:
        return bool(self.flags & FLAG_FRAME_LOST)


def decode(frame: bytes) -> SbusFrame:
    if len(frame) != FRAME_LEN or frame[0] != HEADER or frame[-1] != FOOTER:
        raise ValueError("not an SBUS frame")
    bits = int.from_bytes(frame[1:23], "little")
    raw = [(bits >> (11 * i)) & 0x7FF for i in range(CHANNELS)]
    return SbusFrame(raw=raw, flags=frame[23])


def encode(raw: List[int], flags: int = 0) -> bytes:
    """Builds a frame (tests and bench tools)."""
    if len(raw) != CHANNELS:
        raise ValueError("SBUS carries 16 channels")
    bits = 0
    for i, v in enumerate(raw):
        if not 0 <= v <= 0x7FF:
            raise ValueError("SBUS channel out of range")
        bits |= v << (11 * i)
    return bytes([HEADER]) + bits.to_bytes(22, "little") + bytes([flags & 0xFF, FOOTER])


class SbusParser:
    """Byte-stream parser that resynchronises after garbage. Feed bytes, read complete frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok = 0
        self.resyncs = 0

    def feed(self, data: bytes) -> List[SbusFrame]:
        self._buf.extend(data)
        out: List[SbusFrame] = []
        while True:
            start = self._buf.find(bytes([HEADER]))
            if start < 0:
                self._buf.clear()
                return out
            if start:
                del self._buf[:start]
                self.resyncs += 1
            if len(self._buf) < FRAME_LEN:
                return out
            cand = bytes(self._buf[:FRAME_LEN])
            if cand[-1] == FOOTER:
                out.append(decode(cand))
                self.frames_ok += 1
                del self._buf[:FRAME_LEN]
            else:
                del self._buf[:1]
                self.resyncs += 1


@dataclass(frozen=True)
class PilotInput:
    """What Neo mode needs to know about the pilot at one instant."""
    channels_us: Optional[List[int]]   # None = no fresh SBUS frame (RC3 off, not linked, wire loose)
    failsafe: bool = False

    @property
    def present(self) -> bool:
        return self.channels_us is not None and not self.failsafe
