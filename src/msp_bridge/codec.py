"""
MSP (MultiWii Serial Protocol) codec, v1 and v2 — as in Betaflight.

The frame format was checked against the Betaflight sources, branch 2025.12-maintenance
(the author's firmware 2025.12.1, MSP API 1.47), file src/main/msp/msp_serial.c
(mspSerialProcessReceivedPacketData — receive, mspSerialEncode — send):

  MSP v1:          '$' 'M' dir  size:u8  cmd:u8  payload[size]  xor
                   xor = XOR(size, cmd, payload)                        (checksum1)
  jumbo v1:        size == 255, then the real size u16 LE — only from the flight controller
                   to the host (on receive the flight controller drops size > MSP_PORT_INBUF_SIZE=192)
  MSP v2 native:   '$' 'X' dir  flags:u8  cmd:u16 LE  size:u16 LE  payload  crc8
                   crc8 = crc8_dvb_s2 (polynomial 0xD5, init 0) over flags..payload (checksum2)
  MSP v2 over v1:  '$' 'M' dir  size:u8  cmd=255  [flags:u8 cmd:u16 size:u16] payload crc8 xor
                   crc8 — over the v2 header and payload; xor — over the whole v1 body, including crc8

  dir: '<' request to the flight controller, '>' response, '!' error response (MSP_RESULT_ERROR).
  crc8_dvb_s2: src/main/common/crc.c (crc8_calc with poly 0xD5), crc.h (#define crc8_dvb_s2).

The decoder is a byte-at-a-time state machine (like in the flight controller), but with two differences
in favor of robustness: on a checksum error or garbage inside a frame, the search
resumes from the byte after '$' (a frame "hidden" in garbage is not lost),
and an incomplete frame is dropped on timeout (line break).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

MSP_V1 = 1
MSP_V2_OVER_V1 = 2
MSP_V2_NATIVE = 3

DIR_REQUEST = ord('<')
DIR_RESPONSE = ord('>')
DIR_ERROR = ord('!')

MSP_V2_FRAME_ID = 255                 # msp_protocol.h: MSP_V2_FRAME — the v2-inside-v1 marker
JUMBO_FRAME_SIZE_LIMIT = 255          # msp_serial.c: size==255 → then a u16 real size
MSP_PORT_INBUF_SIZE = 192             # msp_serial.h: the flight controller does not accept a longer payload
MSP_PORT_OUTBUF_SIZE = 4096 + 16      # msp_serial.h (USE_FLASHFS): maximum flight controller response
MAX_V1_PAYLOAD = 254                  # without jumbo: size < 255


class MspCodecError(ValueError):
    """Invalid frame parameters (size, command, direction)."""


def crc8_dvb_s2(crc: int, byte: int) -> int:
    """crc8_calc(crc, a, 0xD5) from common/crc.c — one byte."""
    crc ^= byte
    for _ in range(8):
        if crc & 0x80:
            crc = ((crc << 1) ^ 0xD5) & 0xFF
        else:
            crc = (crc << 1) & 0xFF
    return crc


def crc8_dvb_s2_update(crc: int, data: bytes) -> int:
    for b in data:
        crc = crc8_dvb_s2(crc, b)
    return crc


def xor_checksum(data: bytes, start: int = 0) -> int:
    crc = start
    for b in data:
        crc ^= b
    return crc & 0xFF


@dataclass
class MspFrame:
    cmd: int
    payload: bytes = b''
    direction: int = DIR_REQUEST
    version: int = MSP_V1
    flags: int = 0

    @property
    def is_request(self) -> bool:
        return self.direction == DIR_REQUEST

    @property
    def is_response(self) -> bool:
        return self.direction in (DIR_RESPONSE, DIR_ERROR)

    @property
    def is_error(self) -> bool:
        return self.direction == DIR_ERROR

    def __repr__(self) -> str:
        return (f"MspFrame(cmd={self.cmd}, dir={chr(self.direction)!r}, v={self.version}, "
                f"len={len(self.payload)})")


# ----------------------------------------------------------------------------- encoding
def _check_common(cmd: int, payload: bytes, direction: int) -> None:
    if direction not in (DIR_REQUEST, DIR_RESPONSE, DIR_ERROR):
        raise MspCodecError(f"direction must be '<', '>' or '!', got {direction!r}")
    if not isinstance(payload, (bytes, bytearray)):
        raise MspCodecError("payload must be bytes")
    if cmd < 0:
        raise MspCodecError(f"negative cmd {cmd}")


def encode_v1(cmd: int, payload: bytes = b'', direction: int = DIR_REQUEST,
              allow_jumbo: bool = False) -> bytes:
    """
    An MSP v1 frame. cmd 0..254 (255 is reserved for v2-over-v1). A payload of >= 255 bytes
    needs a jumbo frame (allow_jumbo=True) — this is how the flight controller replies; it does not accept jumbo itself.
    """
    _check_common(cmd, payload, direction)
    payload = bytes(payload)
    if cmd > 254:
        raise MspCodecError(f"cmd {cmd} does not fit in MSP v1 (255 = MSP_V2_FRAME)")
    n = len(payload)
    if n >= JUMBO_FRAME_SIZE_LIMIT:
        if not allow_jumbo:
            raise MspCodecError(f"payload of {n} bytes: MSP v1 needs a jumbo frame or MSP v2")
        if n > 0xFFFF:
            raise MspCodecError(f"payload of {n} bytes does not fit in a jumbo frame")
        header = bytes((JUMBO_FRAME_SIZE_LIMIT, cmd, n & 0xFF, n >> 8))
    else:
        header = bytes((n, cmd))
    body = header + payload
    return b'$M' + bytes((direction,)) + body + bytes((xor_checksum(body),))


def encode_v2(cmd: int, payload: bytes = b'', direction: int = DIR_REQUEST, flags: int = 0) -> bytes:
    """An MSP v2 native frame ('$X'). cmd 0..65535, payload up to 65535 bytes."""
    _check_common(cmd, payload, direction)
    payload = bytes(payload)
    if cmd > 0xFFFF:
        raise MspCodecError(f"cmd {cmd} does not fit in u16")
    if len(payload) > 0xFFFF:
        raise MspCodecError("payload longer than 65535 bytes")
    if not 0 <= flags <= 0xFF:
        raise MspCodecError("flags must be 0..255")
    n = len(payload)
    hdr = bytes((flags, cmd & 0xFF, cmd >> 8, n & 0xFF, n >> 8))
    crc = crc8_dvb_s2_update(0, hdr + payload)
    return b'$X' + bytes((direction,)) + hdr + payload + bytes((crc,))


def encode_v2_over_v1(cmd: int, payload: bytes = b'', direction: int = DIR_REQUEST,
                      flags: int = 0) -> bytes:
    """An MSP v2 frame packed into v1 (cmd=255). Useful for ports that only know '$M'."""
    _check_common(cmd, payload, direction)
    payload = bytes(payload)
    if cmd > 0xFFFF:
        raise MspCodecError(f"cmd {cmd} does not fit in u16")
    n = len(payload)
    v1_size = 5 + n + 1          # v2 header + payload + crc8
    if v1_size >= JUMBO_FRAME_SIZE_LIMIT:
        raise MspCodecError(f"payload of {n} bytes does not fit in v2-over-v1 without jumbo; use encode_v2")
    hdr2 = bytes((flags, cmd & 0xFF, cmd >> 8, n & 0xFF, n >> 8))
    crc2 = crc8_dvb_s2_update(0, hdr2 + payload)
    body = bytes((v1_size, MSP_V2_FRAME_ID)) + hdr2 + payload + bytes((crc2,))
    return b'$M' + bytes((direction,)) + body + bytes((xor_checksum(body),))


def encode(frame: MspFrame) -> bytes:
    if frame.version == MSP_V1:
        return encode_v1(frame.cmd, frame.payload, frame.direction)
    if frame.version == MSP_V2_NATIVE:
        return encode_v2(frame.cmd, frame.payload, frame.direction, frame.flags)
    if frame.version == MSP_V2_OVER_V1:
        return encode_v2_over_v1(frame.cmd, frame.payload, frame.direction, frame.flags)
    raise MspCodecError(f"unknown MSP version {frame.version}")


# ----------------------------------------------------------------------------- decoding
@dataclass
class DecoderStats:
    frames: int = 0               # valid frames received
    garbage_bytes: int = 0        # bytes outside frames (garbage, line noise)
    checksum_errors: int = 0      # frames with a wrong checksum
    header_errors: int = 0        # frames with an invalid header (size, version)
    truncated: int = 0            # incomplete frames dropped by timeout/reset
    oversize: int = 0             # frames longer than max_payload

    def as_dict(self) -> dict:
        return dict(self.__dict__)


class MspDecoder:
    """
    Streaming decoder: feed(bytes) → a list of frames. Bytes can be fed in any chunks.

    * Garbage outside frames is counted and discarded.
    * On a checksum/header error, parsing continues from the byte after the
      '$' of the corrupted candidate (unlike the flight controller, which simply resets
      the state machine) — so a frame is not lost if a '$' appeared in the garbage before it.
    * expire(now) / feed(..., now=...) drops a frame that did not arrive in full within
      partial_timeout_s (line break); such a frame is counted in stats.truncated.
    """

    def __init__(self, max_payload: int = MSP_PORT_OUTBUF_SIZE, partial_timeout_s: Optional[float] = 0.5):
        self.max_payload = int(max_payload)
        self.partial_timeout_s = partial_timeout_s
        self.stats = DecoderStats()
        self._buf = bytearray()           # bytes of the current candidate, starting with '$'
        self._last_byte_time: Optional[float] = None

    # --- state ---
    def reset(self) -> None:
        if self._buf:
            self.stats.truncated += 1
        self._buf.clear()
        self._last_byte_time = None

    @property
    def pending_bytes(self) -> int:
        return len(self._buf)

    def expire(self, now: float, frames: Optional[List[MspFrame]] = None) -> bool:
        """
        Drops an incomplete frame if more than partial_timeout_s has passed since the last byte.
        Inside a "stuck" candidate a real frame may be hiding (a false '$M<' in the noise
        before it) — so instead of clearing, it resynchronizes from the next '$';
        the frames found are added to frames (if a list was passed).
        """
        if (self._buf and self.partial_timeout_s is not None and self._last_byte_time is not None
                and now - self._last_byte_time > self.partial_timeout_s):
            self.stats.truncated += 1
            self._last_byte_time = None
            sink: List[MspFrame] = [] if frames is None else frames
            self._resync()
            while self._buf:
                status = self._try_parse(sink)
                if status == 'need_more':
                    break
                if status == 'bad':
                    self._resync()
                    continue
                self._skip_to_sync()
            if self._buf:
                self._last_byte_time = now
            return True
        return False

    # --- parsing ---
    def feed(self, data: bytes, now: Optional[float] = None) -> List[MspFrame]:
        frames: List[MspFrame] = []
        if now is not None:
            self.expire(now, frames)
        for byte in bytes(data):
            self._feed_byte(byte, frames)
        if now is not None and self._buf:
            self._last_byte_time = now
        return frames

    def _feed_byte(self, byte: int, frames: List[MspFrame]) -> None:
        if not self._buf:
            if byte == 0x24:              # '$'
                self._buf.append(byte)
            else:
                self.stats.garbage_bytes += 1
            return
        self._buf.append(byte)
        # Usually a frame completes exactly on the current byte. After resynchronization the buffer
        # may contain a tail with one more frame — hence the loop.
        while self._buf:
            status = self._try_parse(frames)
            if status == 'need_more':
                return
            if status == 'bad':
                self._resync()
                continue
            # 'ok': the frame was accepted and cut out; the tail may contain garbage up to the next '$'
            self._skip_to_sync()

    def _skip_to_sync(self) -> None:
        nxt = self._buf.find(b'$')
        if nxt < 0:
            self.stats.garbage_bytes += len(self._buf)
            self._buf.clear()
        elif nxt > 0:
            self.stats.garbage_bytes += nxt
            del self._buf[:nxt]

    def _resync(self) -> None:
        """Drop the '$' of the corrupted candidate and continue from the next '$' inside the buffer."""
        nxt = self._buf.find(b'$', 1)
        if nxt < 0:
            self.stats.garbage_bytes += len(self._buf)
            self._buf.clear()
        else:
            self.stats.garbage_bytes += nxt
            del self._buf[:nxt]

    def _try_parse(self, frames: List[MspFrame]) -> str:
        buf = self._buf
        n = len(buf)
        if n < 3:
            # '$' then 'M' or 'X', then the direction
            if n >= 2 and buf[1] not in (0x4D, 0x58):          # 'M', 'X'
                return 'bad'
            return 'need_more'
        if buf[1] not in (0x4D, 0x58) or buf[2] not in (DIR_REQUEST, DIR_RESPONSE, DIR_ERROR):
            self.stats.header_errors += 1
            return 'bad'
        direction = buf[2]
        if buf[1] == 0x58:                                     # 'X' — MSP v2 native
            if n < 8:
                return 'need_more'
            flags = buf[3]
            cmd = buf[4] | (buf[5] << 8)
            size = buf[6] | (buf[7] << 8)
            if size > self.max_payload:
                self.stats.oversize += 1
                return 'bad'
            total = 8 + size + 1
            if n < total:
                return 'need_more'
            payload = bytes(buf[8:8 + size])
            if crc8_dvb_s2_update(0, bytes(buf[3:8 + size])) != buf[8 + size]:
                self.stats.checksum_errors += 1
                return 'bad'
            frames.append(MspFrame(cmd, payload, direction, MSP_V2_NATIVE, flags))
            self._accept(total)
            return 'ok'

        # 'M' — MSP v1 (possibly jumbo or v2-over-v1)
        if n < 5:
            return 'need_more'
        size = buf[3]
        cmd = buf[4]
        body_start = 3
        if size == JUMBO_FRAME_SIZE_LIMIT and cmd != MSP_V2_FRAME_ID:
            if n < 7:
                return 'need_more'
            size = buf[5] | (buf[6] << 8)
            payload_start = 7
        else:
            payload_start = 5
        if size > self.max_payload:
            self.stats.oversize += 1
            return 'bad'
        total = payload_start + size + 1
        if n < total:
            return 'need_more'
        body = bytes(buf[body_start:payload_start + size])
        if xor_checksum(body) != buf[payload_start + size]:
            self.stats.checksum_errors += 1
            return 'bad'
        payload = bytes(buf[payload_start:payload_start + size])
        if cmd == MSP_V2_FRAME_ID:
            # v2 inside v1: payload = [flags, cmd16, size16, data, crc8]
            if len(payload) < 6:
                self.stats.header_errors += 1
                return 'bad'
            flags = payload[0]
            cmd2 = payload[1] | (payload[2] << 8)
            size2 = payload[3] | (payload[4] << 8)
            if 5 + size2 + 1 != len(payload):
                self.stats.header_errors += 1
                return 'bad'
            if crc8_dvb_s2_update(0, payload[:5 + size2]) != payload[5 + size2]:
                self.stats.checksum_errors += 1
                return 'bad'
            frames.append(MspFrame(cmd2, payload[5:5 + size2], direction, MSP_V2_OVER_V1, flags))
        else:
            frames.append(MspFrame(cmd, payload, direction, MSP_V1))
        self._accept(total)
        return 'ok'

    def _accept(self, total: int) -> None:
        self.stats.frames += 1
        del self._buf[:total]
        self._last_byte_time = None


def decode_all(data: bytes) -> List[MspFrame]:
    """Parse the whole buffer (convenient for tests)."""
    return MspDecoder().feed(data)
