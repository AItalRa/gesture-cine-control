"""
CRSF (Crossfire / ExpressLRS serial protocol) codec in pure Python (stdlib only).

Everything here is checked against public sources (shallow clones read on 07.11.2026):
  * TBS CRSF specification, github.com/tbs-fpv/tbs-crsf-spec, crsf.md (main, a73f7dc):
    frame structure, length range 2..62, CRC8 poly 0xD5 over type+payload, command CRC8 poly 0xBA,
    device addresses, 0x14 Link Statistics, 0x16 RC Channels Packed (TICKS_TO_US / US_TO_TICKS),
    0x32 direct commands (example frames used as test vectors), 0x3A.0x10 timing correction.
  * Betaflight, github.com/betaflight/betaflight: src/main/rx/crsf.c, rx/crsf.h, rx/crsf_protocol.h
    (master dda87bf and 2025.12-maintenance): an RC frame is accepted only when its first byte is
    0xC8 (CRSF_ADDRESS_FLIGHT_CONTROLLER); µs = 0.62477120195241 * ticks + 881 for 0x16;
    the captured frames of src/test/unit/rx_crsf_unittest.cc are our test vectors.
  * ExpressLRS, github.com/ExpressLRS/ExpressLRS, src/include/crsf_protocol.h (master caf1ccd):
    CRSF_CHANNEL_VALUE_STD_MIN 172 = 988 µs, MID 992 = 1500 µs, STD_MAX 1811 = 2012 µs;
    lib/tx-crsf/TXModuleEndpoint.cpp: an RC frame of length 24 arms by CH5 (AUX1), a frame of length 25
    carries a status byte (bit 0 armed, bit 1 "arm by CH5").
  * EdgeTX, github.com/EdgeTX/edgetx, radio/src/pulses/crossfire.cpp (main 8b784b6): the radio sends
    0x16 frames with center 0x3E0 = 992 and an optional 23rd status byte; radio/src/telemetry/crossfire.cpp
    reads 0x3A.0x10 values big-endian in units of 100 ns.

Byte order inside CRSF frames is big-endian, EXCEPT the 11-bit channel packing of 0x16, which is
little-endian bit order (channel 1 in the lowest bits of the first byte), as in the spec's bit-field struct
and in Betaflight's unpacking.

Nothing in this module talks to hardware. It only builds and parses bytes.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Iterator, List, Optional, Sequence, Tuple

# ----------------------------------------------------------------------------- constants
SYNC_BYTE = 0xC8                 # "serial sync byte" (spec) = flight controller address

# Device addresses (spec, "Device Addresses")
ADDRESS_BROADCAST = 0x00
ADDRESS_USB = 0x10
ADDRESS_BLUETOOTH_WIFI = 0x12
ADDRESS_WIFI_RECEIVER = 0x13
ADDRESS_FLIGHT_CONTROLLER = 0xC8
ADDRESS_RADIO = 0xEA             # "Remote Control" (the handset)
ADDRESS_RECEIVER = 0xEC
ADDRESS_TX_MODULE = 0xEE

# Frame types used here (spec; Betaflight rx/crsf_protocol.h)
FRAMETYPE_GPS = 0x02
FRAMETYPE_BATTERY_SENSOR = 0x08
FRAMETYPE_HEARTBEAT = 0x0B
FRAMETYPE_LINK_STATISTICS = 0x14
FRAMETYPE_RC_CHANNELS_PACKED = 0x16
FRAMETYPE_SUBSET_RC_CHANNELS_PACKED = 0x17
FRAMETYPE_ATTITUDE = 0x1E
FRAMETYPE_FLIGHT_MODE = 0x21
FRAMETYPE_DEVICE_PING = 0x28
FRAMETYPE_DEVICE_INFO = 0x29
FRAMETYPE_COMMAND = 0x32
FRAMETYPE_RADIO_ID = 0x3A
FRAMETYPE_MSP_REQ = 0x7A
FRAMETYPE_MSP_RESP = 0x7B
FRAMETYPE_MSP_WRITE = 0x7C

EXTENDED_FRAMETYPE_MIN = 0x28    # spec: types below 0x27 are broadcast frames with a short header
RADIO_ID_TIMING_CORRECTION = 0x10

FRAME_SIZE_MAX = 64              # whole frame incl. sync and CRC (spec, Betaflight CRSF_FRAME_SIZE_MAX)
FRAME_LENGTH_MIN = 2             # the length byte counts type + payload + CRC; valid 2..62 (spec)
FRAME_LENGTH_MAX = FRAME_SIZE_MAX - 2

# 0x16 channel encoding
CHANNEL_COUNT = 16
CHANNEL_BITS = 11
RC_PAYLOAD_SIZE = 22             # 16 × 11 bit
TICKS_MIN = 172                  # 988 µs  (ELRS CRSF_CHANNEL_VALUE_STD_MIN, Betaflight CRSF_DIGITAL_CHANNEL_MIN)
TICKS_MID = 992                  # 1500 µs (spec, ELRS, EdgeTX CROSSFIRE_CENTER 0x3E0)
TICKS_MAX = 1811                 # 2012 µs (ELRS CRSF_CHANNEL_VALUE_STD_MAX, Betaflight CRSF_DIGITAL_CHANNEL_MAX)
TICKS_LIMIT = (1 << CHANNEL_BITS) - 1
US_MIN = 988
US_MID = 1500
US_MAX = 2012
BETAFLIGHT_SCALE = 0.62477120195241   # Betaflight rx/crsf.h CRSF_RC_CHANNEL_SCALE_LEGACY
BETAFLIGHT_OFFSET = 881.0             # Betaflight rx/crsf.c crsfReadRawRC (0x16)

# Status byte after the 22 channel bytes (EdgeTX createCrossfireChannelsFrame, ELRS TXModuleEndpoint)
RC_STATUS_ARMED = 0x01
RC_STATUS_ARMING_MODE_CH5 = 0x02

# Link statistics: up_rf_power enum → mW (spec; Betaflight uplinkTXPowerStatesMw)
TX_POWER_MW = (0, 10, 25, 100, 500, 1000, 2000, 250, 50)
LINK_STATISTICS_PAYLOAD_SIZE = 10


class CrsfError(ValueError):
    """Malformed CRSF data or an argument that cannot be encoded."""


# ----------------------------------------------------------------------------- CRC
def _make_crc_table(poly: int) -> Tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return tuple(table)


CRC8_D5_TABLE = _make_crc_table(0xD5)   # DVB-S2, frame CRC (spec "CRC")
CRC8_BA_TABLE = _make_crc_table(0xBA)   # command CRC of 0x32 frames (spec "0x32 Direct Commands")


def crc8_d5(data: Iterable[int], crc: int = 0) -> int:
    """CRC8 DVB-S2 (poly 0xD5, init 0), the CRSF frame CRC. Same as Betaflight crc8_dvb_s2."""
    for b in data:
        crc = CRC8_D5_TABLE[(crc ^ b) & 0xFF]
    return crc


def crc8_ba(data: Iterable[int], crc: int = 0) -> int:
    """CRC8 poly 0xBA (init 0): the extra command CRC inside 0x32 frames."""
    for b in data:
        crc = CRC8_BA_TABLE[(crc ^ b) & 0xFF]
    return crc


# ----------------------------------------------------------------------------- µs <-> ticks
def us_to_ticks(us: float) -> int:
    """µs → 11-bit value, the spec's US_TO_TICKS rounded to the nearest tick (1500 µs → 992).
    Values outside 988..2012 µs are clamped to 172..1811: we never send E.Limits values."""
    us = min(max(float(us), US_MIN), US_MAX)
    return int(min(max(round(TICKS_MID + (us - US_MID) * 8.0 / 5.0), TICKS_MIN), TICKS_MAX))


def ticks_to_us(ticks: int) -> float:
    """11-bit value → µs by the spec's TICKS_TO_US, exact (not rounded)."""
    return US_MID + (int(ticks) - TICKS_MID) * 5.0 / 8.0


def ticks_to_us_betaflight(ticks: int) -> float:
    """What Betaflight's crsfReadRawRC returns for a 0x16 frame (float, before rx ranges/deadband)."""
    return BETAFLIGHT_SCALE * float(int(ticks)) + BETAFLIGHT_OFFSET


# ----------------------------------------------------------------------------- 11-bit packing
def pack_channels(ticks: Sequence[int]) -> bytes:
    """16 values 0..2047 → 22 bytes, channel 1 in the least significant bits (LSB-first bit order)."""
    if len(ticks) != CHANNEL_COUNT:
        raise CrsfError(f"need exactly {CHANNEL_COUNT} channels, got {len(ticks)}")
    acc = 0
    for i, t in enumerate(ticks):
        t = int(t)
        if not 0 <= t <= TICKS_LIMIT:
            raise CrsfError(f"channel {i + 1}: {t} does not fit in 11 bits")
        acc |= t << (CHANNEL_BITS * i)
    return acc.to_bytes(RC_PAYLOAD_SIZE, "little")


def unpack_channels(payload: bytes) -> List[int]:
    """22 bytes → 16 values (extra bytes, e.g. the EdgeTX status byte, are ignored)."""
    if len(payload) < RC_PAYLOAD_SIZE:
        raise CrsfError(f"RC payload too short: {len(payload)} < {RC_PAYLOAD_SIZE}")
    acc = int.from_bytes(bytes(payload[:RC_PAYLOAD_SIZE]), "little")
    return [(acc >> (CHANNEL_BITS * i)) & TICKS_LIMIT for i in range(CHANNEL_COUNT)]


# ----------------------------------------------------------------------------- frames
@dataclass(frozen=True)
class Frame:
    """A parsed frame. ``payload`` excludes type and CRC; for extended frames it starts after dest/origin."""
    sync: int
    type: int
    payload: bytes
    dest: Optional[int] = None
    origin: Optional[int] = None

    @property
    def is_extended(self) -> bool:
        return self.dest is not None

    def to_bytes(self) -> bytes:
        if self.is_extended:
            return build_extended_frame(self.type, self.dest, self.origin, self.payload, sync=self.sync)
        return build_frame(self.type, self.payload, sync=self.sync)


def build_frame(frame_type: int, payload: bytes = b"", sync: int = SYNC_BYTE) -> bytes:
    """<sync><len><type><payload><crc8 D5 over type+payload>."""
    body = bytes([frame_type & 0xFF]) + bytes(payload)
    length = len(body) + 1
    if not FRAME_LENGTH_MIN <= length <= FRAME_LENGTH_MAX:
        raise CrsfError(f"frame length {length} outside {FRAME_LENGTH_MIN}..{FRAME_LENGTH_MAX}")
    return bytes([sync & 0xFF, length]) + body + bytes([crc8_d5(body)])


def build_extended_frame(frame_type: int, dest: int, origin: int, payload: bytes = b"",
                         sync: int = SYNC_BYTE) -> bytes:
    """Extended header: <sync><len><type><dest><origin><payload><crc>."""
    return build_frame(frame_type, bytes([dest & 0xFF, origin & 0xFF]) + bytes(payload), sync=sync)


def build_command_frame(dest: int, origin: int, command_id: int, command_payload: bytes = b"",
                        sync: int = SYNC_BYTE) -> bytes:
    """0x32 direct command: the payload ends with a CRC8 0xBA over type, dest, origin, command id and payload."""
    inner = bytes([command_id & 0xFF]) + bytes(command_payload)
    cmd_crc = crc8_ba(bytes([FRAMETYPE_COMMAND, dest & 0xFF, origin & 0xFF]) + inner)
    return build_extended_frame(FRAMETYPE_COMMAND, dest, origin, inner + bytes([cmd_crc]), sync=sync)


def command_crc_ok(frame: Frame) -> bool:
    """Checks the inner 0xBA CRC of a parsed 0x32 frame."""
    if frame.type != FRAMETYPE_COMMAND or not frame.is_extended or len(frame.payload) < 2:
        return False
    data = bytes([FRAMETYPE_COMMAND, frame.dest, frame.origin]) + frame.payload[:-1]
    return crc8_ba(data) == frame.payload[-1]


def rc_channels_payload(ticks: Sequence[int], status: Optional[int] = None) -> bytes:
    """22 channel bytes, plus the optional status byte (EdgeTX/ELRS 'arming mode switch')."""
    payload = pack_channels(ticks)
    if status is not None:
        if not 0 <= int(status) <= 0xFF:
            raise CrsfError("status must be one byte")
        payload += bytes([int(status)])
    return payload


def build_rc_channels_frame(channels_us: Sequence[float], status: Optional[int] = None,
                            sync: int = SYNC_BYTE) -> bytes:
    """16 channel values in µs → a 0x16 frame. Values are clamped to 988..2012 µs (see us_to_ticks).

    ``status``: None → the standard 22-byte payload (ELRS: CH5 decides arming);
    an int → a 23rd status byte (ELRS: bit 1 = arm by CH5, else bit 0 = armed)."""
    if len(channels_us) != CHANNEL_COUNT:
        raise CrsfError(f"need exactly {CHANNEL_COUNT} channels, got {len(channels_us)}")
    return build_frame(FRAMETYPE_RC_CHANNELS_PACKED,
                       rc_channels_payload([us_to_ticks(v) for v in channels_us], status), sync=sync)


def decode_rc_channels(frame: Frame) -> Tuple[List[int], Optional[int]]:
    """A 0x16 frame → (16 tick values, status byte or None)."""
    if frame.type != FRAMETYPE_RC_CHANNELS_PACKED:
        raise CrsfError(f"not an RC channels frame: type 0x{frame.type:02X}")
    ticks = unpack_channels(frame.payload)
    status = frame.payload[RC_PAYLOAD_SIZE] if len(frame.payload) > RC_PAYLOAD_SIZE else None
    return ticks, status


# ----------------------------------------------------------------------------- link statistics
@dataclass(frozen=True)
class LinkStatistics:
    """0x14 payload (spec): RSSI values are stored as positive numbers = −dBm."""
    up_rssi_ant1: int
    up_rssi_ant2: int
    up_link_quality: int     # %
    up_snr: int              # dB, signed
    active_antenna: int
    rf_profile: int          # ELRS puts its packet-rate index here (not the spec's 4/50/150 fps enum)
    up_rf_power: int         # enum, see TX_POWER_MW
    down_rssi: int
    down_link_quality: int   # %
    down_snr: int            # dB, signed

    @property
    def up_rssi_dbm(self) -> int:
        """The better antenna, in dBm (negative)."""
        return -min(self.up_rssi_ant1, self.up_rssi_ant2) if self.up_rssi_ant2 else -self.up_rssi_ant1

    @property
    def up_rf_power_mw(self) -> Optional[int]:
        return TX_POWER_MW[self.up_rf_power] if 0 <= self.up_rf_power < len(TX_POWER_MW) else None

    def to_payload(self) -> bytes:
        vals = (self.up_rssi_ant1, self.up_rssi_ant2, self.up_link_quality, self.up_snr, self.active_antenna,
                self.rf_profile, self.up_rf_power, self.down_rssi, self.down_link_quality, self.down_snr)
        signed = (False, False, False, True, False, False, False, False, False, True)
        out = bytearray()
        for v, s in zip(vals, signed):
            v = int(v)
            if s:
                if not -128 <= v <= 127:
                    raise CrsfError(f"signed field {v} out of range")
                out.append(v & 0xFF)
            else:
                if not 0 <= v <= 255:
                    raise CrsfError(f"unsigned field {v} out of range")
                out.append(v)
        return bytes(out)

    def to_frame(self, sync: int = SYNC_BYTE) -> bytes:
        return build_frame(FRAMETYPE_LINK_STATISTICS, self.to_payload(), sync=sync)

    @classmethod
    def from_payload(cls, payload: bytes) -> "LinkStatistics":
        if len(payload) < LINK_STATISTICS_PAYLOAD_SIZE:
            raise CrsfError(f"link statistics payload too short: {len(payload)}")
        p = payload

        def s8(b: int) -> int:
            return b - 256 if b > 127 else b
        return cls(p[0], p[1], p[2], s8(p[3]), p[4], p[5], p[6], p[7], p[8], s8(p[9]))


# ----------------------------------------------------------------------------- other telemetry
def decode_flight_mode(frame: Frame) -> str:
    """0x21: a null-terminated ASCII string. Betaflight sends e.g. 'ANGL', 'ACRO', 'HOR', '!FS!', 'RTH'
    and appends '*' (ready to arm), '!' (arming disabled) or '?' while disarmed (telemetry/crsf.c)."""
    if frame.type != FRAMETYPE_FLIGHT_MODE:
        raise CrsfError(f"not a flight mode frame: type 0x{frame.type:02X}")
    raw = frame.payload.split(b"\x00", 1)[0]
    return raw.decode("ascii", "replace")


@dataclass(frozen=True)
class TimingCorrection:
    """0x3A.0x10 from the TX module to the radio: the module's wanted frame interval and the radio's lag."""
    interval_us: float       # LSB 100 ns on the wire
    offset_us: float         # positive = data came too early (spec)


def decode_timing_correction(frame: Frame) -> TimingCorrection:
    if frame.type != FRAMETYPE_RADIO_ID or not frame.is_extended or len(frame.payload) < 9 \
            or frame.payload[0] != RADIO_ID_TIMING_CORRECTION:
        raise CrsfError("not a 0x3A.0x10 timing correction frame")
    interval = int.from_bytes(frame.payload[1:5], "big", signed=False)
    offset = int.from_bytes(frame.payload[5:9], "big", signed=True)
    return TimingCorrection(interval / 10.0, offset / 10.0)


def build_timing_correction(interval_us: float, offset_us: float,
                            dest: int = ADDRESS_RADIO, origin: int = ADDRESS_TX_MODULE) -> bytes:
    payload = (bytes([RADIO_ID_TIMING_CORRECTION])
               + int(round(interval_us * 10)).to_bytes(4, "big", signed=False)
               + int(round(offset_us * 10)).to_bytes(4, "big", signed=True))
    return build_extended_frame(FRAMETYPE_RADIO_ID, dest, origin, payload)


# ----------------------------------------------------------------------------- stream parser
class StreamParser:
    """Byte stream → frames, with resynchronisation.

    A frame candidate starts at any byte (the spec allows 0xC8, 0x00 or a device address as the first byte;
    ``accept_sync`` narrows it). The length byte must be 2..62 and the CRC must match; otherwise the parser
    drops ONE byte and looks again, so a corrupted byte cannot hide the frames after it.
    ``gap_timeout_s`` (optional, needs timestamps): a pause longer than this inside a frame restarts the
    search, like Betaflight's CRSF_TIME_NEEDED_PER_FRAME_US check.
    """

    def __init__(self, accept_sync: Optional[Iterable[int]] = None, gap_timeout_s: Optional[float] = None):
        self.accept_sync = None if accept_sync is None else frozenset(int(b) for b in accept_sync)
        self.gap_timeout_s = gap_timeout_s
        self._buf = bytearray()
        self._last_byte_time: Optional[float] = None
        self.frames = 0
        self.crc_errors = 0
        self.length_errors = 0
        self.dropped_bytes = 0

    def reset(self) -> None:
        self.dropped_bytes += len(self._buf)
        self._buf.clear()

    def feed(self, data: bytes, now: Optional[float] = None) -> List[Frame]:
        if now is not None and self.gap_timeout_s is not None and self._buf \
                and self._last_byte_time is not None and now - self._last_byte_time > self.gap_timeout_s:
            self.reset()
        if now is not None:
            self._last_byte_time = now
        self._buf.extend(data)
        return list(self._drain())

    def _drop(self, n: int = 1) -> None:
        del self._buf[:n]
        self.dropped_bytes += n

    def _next_complete_frame(self, start: int) -> Optional[int]:
        buf = self._buf
        for k in range(start, len(buf) - 3):
            if self.accept_sync is not None and buf[k] not in self.accept_sync:
                continue
            length = buf[k + 1]
            if not FRAME_LENGTH_MIN <= length <= FRAME_LENGTH_MAX or k + length + 2 > len(buf):
                continue
            if crc8_d5(buf[k + 2:k + length + 1]) == buf[k + length + 1]:
                return k
        return None

    def _drain(self) -> Iterator[Frame]:
        buf = self._buf
        while len(buf) >= 2:
            if self.accept_sync is not None and buf[0] not in self.accept_sync:
                self._drop()
                continue
            length = buf[1]
            if not FRAME_LENGTH_MIN <= length <= FRAME_LENGTH_MAX:
                self.length_errors += 1
                self._drop()
                continue
            total = length + 2
            if len(buf) < total:
                # Either a real frame still arriving or a false start inside garbage. If a complete frame with a
                # valid CRC already sits later in the buffer, the start was false: skip to it instead of waiting.
                k = self._next_complete_frame(1)
                if k is None:
                    if len(buf) > 4 * FRAME_SIZE_MAX:     # cannot be one frame: shed the oldest byte
                        self._drop()
                        continue
                    return
                self._drop(k)
                continue
            body = bytes(buf[2:total - 1])
            if crc8_d5(body) != buf[total - 1]:
                self.crc_errors += 1
                self._drop()
                continue
            sync = buf[0]
            del buf[:total]
            self.frames += 1
            yield parse_body(sync, body)


def parse_body(sync: int, body: bytes) -> Frame:
    """type + payload (CRC already checked) → Frame; extended types get dest/origin split off."""
    ftype = body[0]
    payload = body[1:]
    if ftype >= EXTENDED_FRAMETYPE_MIN and len(payload) >= 2:
        return Frame(sync, ftype, bytes(payload[2:]), dest=payload[0], origin=payload[1])
    return Frame(sync, ftype, bytes(payload))


def parse_frame(data: bytes) -> Frame:
    """Exactly one frame → Frame (raises CrsfError on bad length or CRC)."""
    if len(data) < 4:
        raise CrsfError("frame too short")
    length = data[1]
    if not FRAME_LENGTH_MIN <= length <= FRAME_LENGTH_MAX:
        raise CrsfError(f"bad length byte {length}")
    if len(data) != length + 2:
        raise CrsfError(f"length byte says {length + 2} bytes, got {len(data)}")
    body = bytes(data[2:-1])
    if crc8_d5(body) != data[-1]:
        raise CrsfError(f"CRC mismatch: 0x{crc8_d5(body):02X} != 0x{data[-1]:02X}")
    return parse_body(data[0], body)


def frame_airtime_s(frame_len_bytes: int, baud: int) -> float:
    """Time on the wire for 8N1 (10 bits per byte)."""
    return frame_len_bytes * 10.0 / float(baud)
