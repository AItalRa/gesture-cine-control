"""
Encoders for feeding the controller's channels into an EdgeTX radio as TRAINER input (the recommended path A
route, docs/research/phone_to_drone_link.md): the pilot's radio stays the master, the phone only "is the
student". Two transports, both checked against the sources:

  1. SBUS into an AUX serial port set to "SBUS Trainer" (model trainer mode "Master/Serial").
     EdgeTX radio/src/sbus.cpp (main 8b784b6): 25-byte frame, 0x0F start, 0x00 end, flags at byte 23
     (bit 2 frame lost, bit 3 failsafe: such frames are IGNORED), 16 × 11-bit channels with the CRSF packing,
     trainer value = (v − 0x3E0) · 5/8; the frame is accepted only when the UART goes idle with exactly 25 bytes
     buffered, so frames need a pause between them. radio/src/serial.cpp: 100000 baud, 8E2, RX; "SBUS Trainer"
     sets no inversion (normal UART polarity), "SBUS Trn Inv." exists on STM32H7/H7RS/H5 only.
  2. ESP-NOW "head tracker" message to the ELRS TX backpack (trainer-input feature, ELRS V4 + TX Backpack 1.5.2 +
     EdgeTX 2.11, ExpressLRS/Docs docs/software/trainer-input.md): an MSPv2 request with function 0x0383
     (MSP_ELRS_BACKPACK_SET_PTR, ExpressLRS/Backpack lib/MSP/msptypes.h) whose payload is N little-endian u16
     CRSF channel values (Backpack src/module_base.cpp; ExpressLRS src/lib/Backpack/devBackpack.cpp
     processPanTiltRollPacket). With "HT Start Channel = EdgeTX" the TX module sends them back to the radio as a
     0x16 frame, decoded by trainer mode "Master/CRSF" (EdgeTX telemetry/crossfire.cpp). The phone cannot send
     ESP-NOW itself (no public Android API found): a small ESP32 between phone and backpack is needed, and it
     must transmit from the MAC derived from the bind phrase (Backpack src/Tx_main.cpp). That bridge firmware is
     NOT part of this repository yet.

Only the four sticks are ever encoded (trainer "stick" mode overrides only the 4 sticks, EdgeTX
datastructs_private.h TrainerData mix[4]); the ARM channel is never part of a trainer frame. Use stick mode on a
pilot switch, never "Chans" mode (it bypasses all mixes and limits, the arm channel included).
On loss of trainer frames the radio keeps the last values for up to 1 s (TRAINER_IN_VALID_TIMEOUT), then
returns to the pilot's sticks.
"""
from __future__ import annotations

from typing import List, Sequence

from crsf import protocol as P
from msp_bridge import codec as MSP

SBUS_FRAME_SIZE = 25
SBUS_START = 0x0F
SBUS_END = 0x00
SBUS_FLAG_FRAME_LOST = 1 << 2
SBUS_FLAG_FAILSAFE = 1 << 3
SBUS_BAUD = 100000                     # 8E2: 12 bits per byte → 3.0 ms per frame
MSP_ELRS_BACKPACK_SET_PTR = 0x0383
TRAINER_STICKS = 4


def edgetx_trainer_value(ticks: int) -> int:
    """What EdgeTX stores in trainerInput[] for an 11-bit value (SBUS and CRSF trainer use the same formula).
    C integer division truncates toward zero; Python's // floors, so emulate C."""
    v = (int(ticks) - P.TICKS_MID) * 5
    return int(v / 8)


def stick_ticks(frame_us: Sequence[float], count: int = TRAINER_STICKS) -> List[int]:
    """The first ``count`` channels (the sticks, in the controller's channel-map order) as 11-bit values."""
    if not 1 <= count <= TRAINER_STICKS:
        raise P.CrsfError("a trainer frame carries the 4 sticks at most")
    return [P.us_to_ticks(v) for v in frame_us[:count]]


def encode_sbus(ticks: Sequence[int], frame_lost: bool = False, failsafe: bool = False) -> bytes:
    """16 channels (missing ones are filled with the center 992) → one 25-byte SBUS frame."""
    vals = list(ticks) + [P.TICKS_MID] * (P.CHANNEL_COUNT - len(ticks))
    if len(vals) != P.CHANNEL_COUNT:
        raise P.CrsfError("at most 16 channels")
    flags = (SBUS_FLAG_FRAME_LOST if frame_lost else 0) | (SBUS_FLAG_FAILSAFE if failsafe else 0)
    return bytes([SBUS_START]) + P.pack_channels(vals) + bytes([flags, SBUS_END])


def decode_sbus(frame: bytes) -> List[int]:
    if len(frame) != SBUS_FRAME_SIZE or frame[0] != SBUS_START or frame[-1] != SBUS_END:
        raise P.CrsfError("not an SBUS frame")
    return P.unpack_channels(frame[1:23])


def sbus_flags(frame: bytes) -> int:
    return frame[23]


def sbus_trainer_frame(frame_us: Sequence[float]) -> bytes:
    """Controller frame (16 µs) → SBUS trainer frame with ONLY the sticks set (others at center, ignored by
    stick-mode trainer)."""
    return encode_sbus(stick_ticks(frame_us))


def sbus_release_frame() -> bytes:
    """A frame EdgeTX ignores (failsafe flag): sending only these makes the radio drop the trainer within 1 s."""
    return encode_sbus([], failsafe=True)


def encode_set_ptr(ticks: Sequence[int]) -> bytes:
    """MSPv2 request 0x0383 with N u16 little-endian CRSF values (what the ESP32 bridge relays over ESP-NOW)."""
    if not 1 <= len(ticks) <= P.CHANNEL_COUNT:
        raise P.CrsfError("1..16 values")
    payload = bytearray()
    for t in ticks:
        t = int(t)
        if not P.TICKS_MIN <= t <= P.TICKS_MAX:
            raise P.CrsfError(f"{t} outside 172..1811 (the backpack would forward it as is)")
        payload += t.to_bytes(2, "little")
    return MSP.encode_v2(MSP_ELRS_BACKPACK_SET_PTR, bytes(payload), MSP.DIR_REQUEST)


def backpack_trainer_message(frame_us: Sequence[float]) -> bytes:
    """Controller frame → the 0x0383 message with the 4 sticks only (channels 5–16 are not sent, so the TX
    module marks them 'do not update'; in EdgeTX mode they reach the radio as 0 = −620, unused by stick mode)."""
    return encode_set_ptr(stick_ticks(frame_us))
