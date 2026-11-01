"""A minimal WebSocket (RFC 6455) on the Python standard library.

Implements exactly what the visualizer needs:
  * the HTTP -> WebSocket handshake (Sec-WebSocket-Accept);
  * encoding/decoding of frames (text, binary, ping/pong, close);
  * assembly of fragmented messages.

There are no external dependencies: the visualizer server runs in the same place as
the simulator (only numpy is needed, which simulator/ already requires).
"""
from __future__ import annotations

import base64
import hashlib
import os
import struct
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Union

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

OP_CONTINUATION = 0x0
OP_TEXT = 0x1
OP_BINARY = 0x2
OP_CLOSE = 0x8
OP_PING = 0x9
OP_PONG = 0xA
CONTROL_OPCODES = (OP_CLOSE, OP_PING, OP_PONG)

CLOSE_NORMAL = 1000
CLOSE_GOING_AWAY = 1001
CLOSE_PROTOCOL_ERROR = 1002
CLOSE_TOO_BIG = 1009

MAX_FRAME_PAYLOAD = 1 << 20   # 1 MiB per frame
MAX_MESSAGE_SIZE = 4 << 20    # 4 MiB per assembled message


class ProtocolError(Exception):
    """A WebSocket/HTTP protocol violation on the client's side."""


# ---------------------------------------------------------------------------
# Handshake
# ---------------------------------------------------------------------------

def compute_accept(key: str) -> str:
    """Sec-WebSocket-Accept = base64(sha1(key + GUID))."""
    digest = hashlib.sha1((key.strip() + WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def parse_http_request(raw: bytes) -> Tuple[str, str, Dict[str, str]]:
    """Parses the request line and headers of an HTTP request.

    Returns (method, path, headers); header names are lower-case.
    """
    text = raw.decode("latin-1")
    lines = text.split("\r\n")
    parts = lines[0].split(" ")
    if len(parts) < 3 or not parts[2].startswith("HTTP/"):
        raise ProtocolError("bad request line")
    method, path = parts[0].upper(), parts[1]
    headers: Dict[str, str] = {}
    for line in lines[1:]:
        if not line:
            continue
        if ":" not in line:
            raise ProtocolError("bad header line")
        name, value = line.split(":", 1)
        headers[name.strip().lower()] = value.strip()
    return method, path, headers


def is_websocket_upgrade(headers: Dict[str, str]) -> bool:
    upgrade = headers.get("upgrade", "").lower()
    connection = [t.strip() for t in headers.get("connection", "").lower().split(",")]
    return upgrade == "websocket" and "upgrade" in connection and "sec-websocket-key" in headers


def build_handshake_response(key: str) -> bytes:
    return (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {compute_accept(key)}\r\n"
        "\r\n"
    ).encode("ascii")


# ---------------------------------------------------------------------------
# Frames
# ---------------------------------------------------------------------------

def _apply_mask(data: bytes, key: bytes) -> bytes:
    """XOR of the payload with a 4-byte key (the same for masking and unmasking)."""
    if not data:
        return b""
    n = len(data)
    key_stream = (key * (n // 4 + 1))[:n]
    return (int.from_bytes(data, "big") ^ int.from_bytes(key_stream, "big")).to_bytes(n, "big")


def encode_frame(payload: bytes, opcode: int = OP_TEXT, fin: bool = True, mask: bool = False) -> bytes:
    """Builds one frame. The server sends unmasked, the client (in tests) masked."""
    if opcode in CONTROL_OPCODES and len(payload) > 125:
        raise ValueError("control frame payload must be <= 125 bytes")
    header = bytearray()
    header.append((0x80 if fin else 0x00) | (opcode & 0x0F))
    length = len(payload)
    mask_bit = 0x80 if mask else 0x00
    if length < 126:
        header.append(mask_bit | length)
    elif length < (1 << 16):
        header.append(mask_bit | 126)
        header += struct.pack("!H", length)
    else:
        header.append(mask_bit | 127)
        header += struct.pack("!Q", length)
    if mask:
        key = os.urandom(4)
        header += key
        payload = _apply_mask(payload, key)
    return bytes(header) + payload


def encode_text(text: str, mask: bool = False) -> bytes:
    return encode_frame(text.encode("utf-8"), OP_TEXT, mask=mask)


def encode_close(code: int = CLOSE_NORMAL, reason: str = "", mask: bool = False) -> bytes:
    return encode_frame(struct.pack("!H", code) + reason.encode("utf-8")[:120], OP_CLOSE, mask=mask)


def encode_pong(payload: bytes = b"", mask: bool = False) -> bytes:
    return encode_frame(payload, OP_PONG, mask=mask)


def encode_ping(payload: bytes = b"", mask: bool = False) -> bytes:
    return encode_frame(payload, OP_PING, mask=mask)


def parse_close_payload(payload: bytes) -> Tuple[Optional[int], str]:
    if len(payload) < 2:
        return None, ""
    code = struct.unpack("!H", payload[:2])[0]
    return code, payload[2:].decode("utf-8", errors="replace")


@dataclass
class Frame:
    fin: bool
    opcode: int
    payload: bytes
    masked: bool


def decode_frame(buf: Union[bytes, bytearray, memoryview]) -> Tuple[Optional[Frame], int]:
    """Decodes one frame from the start of the buffer.

    Returns (frame, number of bytes consumed) or (None, 0) if there is not
    enough data yet. Raises ProtocolError on a protocol violation.
    """
    n = len(buf)
    if n < 2:
        return None, 0
    b0, b1 = buf[0], buf[1]
    if b0 & 0x70:
        raise ProtocolError("RSV bits set without extension")
    fin = bool(b0 & 0x80)
    opcode = b0 & 0x0F
    if opcode not in (OP_CONTINUATION, OP_TEXT, OP_BINARY) and opcode not in CONTROL_OPCODES:
        raise ProtocolError(f"unknown opcode {opcode}")
    masked = bool(b1 & 0x80)
    length = b1 & 0x7F
    offset = 2
    if length == 126:
        if n < 4:
            return None, 0
        length = struct.unpack("!H", bytes(buf[2:4]))[0]
        offset = 4
    elif length == 127:
        if n < 10:
            return None, 0
        length = struct.unpack("!Q", bytes(buf[2:10]))[0]
        offset = 10
    if length > MAX_FRAME_PAYLOAD:
        raise ProtocolError("frame too big")
    if opcode in CONTROL_OPCODES and (length > 125 or not fin):
        raise ProtocolError("invalid control frame")
    key = b""
    if masked:
        if n < offset + 4:
            return None, 0
        key = bytes(buf[offset:offset + 4])
        offset += 4
    total = offset + length
    if n < total:
        return None, 0
    payload = bytes(buf[offset:total])
    if masked:
        payload = _apply_mask(payload, key)
    return Frame(fin=fin, opcode=opcode, payload=payload, masked=masked), total


class MessageDecoder:
    """Accumulates bytes from the socket and yields complete messages (opcode, payload).

    Fragmented text/binary messages are joined; control
    frames (ping/pong/close) are returned immediately as they arrive.
    """

    def __init__(self, require_masked: bool = False):
        self.require_masked = require_masked
        self._buf = bytearray()
        self._fragments: List[bytes] = []
        self._fragment_opcode: Optional[int] = None
        self._fragment_size = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self._buf += data
        messages: List[Tuple[int, bytes]] = []
        while True:
            frame, consumed = decode_frame(self._buf)
            if frame is None:
                break
            del self._buf[:consumed]
            if self.require_masked and not frame.masked:
                raise ProtocolError("client frames must be masked")
            if frame.opcode in CONTROL_OPCODES:
                messages.append((frame.opcode, frame.payload))
                continue
            if frame.opcode == OP_CONTINUATION:
                if self._fragment_opcode is None:
                    raise ProtocolError("continuation without start")
            else:
                if self._fragment_opcode is not None:
                    raise ProtocolError("new message inside fragmented one")
                self._fragment_opcode = frame.opcode
            self._fragments.append(frame.payload)
            self._fragment_size += len(frame.payload)
            if self._fragment_size > MAX_MESSAGE_SIZE:
                raise ProtocolError("message too big")
            if frame.fin:
                payload = b"".join(self._fragments)
                opcode = self._fragment_opcode
                self._fragments = []
                self._fragment_opcode = None
                self._fragment_size = 0
                messages.append((opcode, payload))
        return messages
