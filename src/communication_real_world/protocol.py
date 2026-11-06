import binascii
import struct
from typing import List, Optional, Tuple

from communication_real_world.addressing import Address


class DroneCommandPacket:
    """
    Binary high-level control packet (Mobile Node ↔ drone/simulator).
    The protocol transmits states/modes, not low-level pulses.

    Two frame formats, distinguished by the sync word (both are our own design;
    0xAA55 is a common generic synchronization pattern, not anyone's proprietary one):

    v1 (original, no addresses) — sync 0xAA 0x55:
        [AA 55][seq:u8][cmd:u8][len:u8][payload:len][crc16:u16 LE]
    v2 (addressed) — sync 0xAA 0x56:
        [AA 56][seq:u8][cmd:u8][src_type:u8][src_num:u8][dst_type:u8][dst_num:u8]
        [len:u8][payload:len][crc16:u16 LE]

    crc16 = crc32(everything before the CRC field) & 0xFFFF — as in v1.

    Backward compatibility:
      * pack() without addresses gives exactly the same v1 frame byte for byte as before
        (on little-endian platforms — Android/ARM, x86 — the format did not change,
        the CRC byte order is now fixed explicitly);
      * unpack() accepts both formats; src/dst of v1 frames are None;
      * an old receiver (knowing only 0xAA55) silently ignores v2 frames:
        the sync word does not match → None, no exceptions.
    """
    SYNC_V1 = b'\xAA\x55'
    SYNC_V2 = b'\xAA\x56'
    HEADER = SYNC_V1            # historical field name
    SYNC_WORDS = (SYNC_V1, SYNC_V2)

    _HEAD_V1 = struct.Struct('<BBB')        # seq, cmd, len
    _HEAD_V2 = struct.Struct('<BBBBBBB')    # seq, cmd, src_t, src_n, dst_t, dst_n, len
    _CRC = struct.Struct('<H')
    V1_OVERHEAD = len(SYNC_V1) + _HEAD_V1.size + _CRC.size   # 7
    V2_OVERHEAD = len(SYNC_V2) + _HEAD_V2.size + _CRC.size   # 11
    MAX_PAYLOAD = 0xFF

    # Command types (modes/system states):
    CMD_COMMAND_TELEMETRY = 0xF0        # a command that requires telemetry (e.g. SET_ACTION)
    CMD_ACTIVE_TRACKER_CONTROL = 0xF1   # VPU/ActiveTrack control
    CMD_FILE_NAVIGATION = 0xF2          # file navigation / camera activation

    CMD_SET_THRUST = 0x10
    CMD_SET_ACTION = 0x11
    CMD_MODE_CHANGE = 0x12
    CMD_FEEDBACK = 0x13                 # an indication for the person (payloads.FeedbackPayload), node → drone; no motion

    CMD_BATTERY_STATUS = 0x20           # battery telemetry (payloads.BatteryStatusPayload), drone → node

    def __init__(self, seq: int, cmd_type: int, payload: bytes,
                 src: Optional[Address] = None, dst: Optional[Address] = None):
        self.seq = seq
        self.cmd_type = cmd_type
        self.payload = payload
        self.crc = 0
        # If only one address is given, the other is treated as broadcast/unspecified.
        if src is not None or dst is not None:
            src = Address.BROADCAST if src is None else src
            dst = Address.BROADCAST if dst is None else dst
        self.src: Optional[Address] = src
        self.dst: Optional[Address] = dst

    # --- properties ---
    @property
    def version(self) -> int:
        """1 — a frame without addresses (0xAA55), 2 — an addressed frame (0xAA56)."""
        return 2 if self.src is not None else 1

    @property
    def is_addressed(self) -> bool:
        return self.version == 2

    def is_for(self, node: Address) -> bool:
        """Whether the packet is addressed to node `node` (v1 frames without an address go to everyone)."""
        return self.dst is None or self.dst.matches(node)

    # --- packing ---
    def pack(self) -> bytes:
        length = len(self.payload)
        if length > self.MAX_PAYLOAD:
            raise ValueError(f"payload longer than {self.MAX_PAYLOAD} bytes: {length}")
        if self.version == 1:
            body = self.SYNC_V1 + self._HEAD_V1.pack(self.seq, self.cmd_type, length) + self.payload
        else:
            body = (self.SYNC_V2
                    + self._HEAD_V2.pack(self.seq, self.cmd_type,
                                         self.src.type, self.src.number,
                                         self.dst.type, self.dst.number, length)
                    + self.payload)
        self.crc = binascii.crc32(body) & 0xFFFF
        return body + self._CRC.pack(self.crc)

    # --- unpacking ---
    @classmethod
    def frame_length(cls, data: bytes) -> Optional[int]:
        """Full length of a frame starting at data[0]; None — the header is incomplete/unknown."""
        if len(data) < 2:
            return None
        sync = bytes(data[:2])
        if sync == cls.SYNC_V1:
            if len(data) < 5:
                return None
            return cls.V1_OVERHEAD + data[4]
        if sync == cls.SYNC_V2:
            if len(data) < 9:
                return None
            return cls.V2_OVERHEAD + data[8]
        return None

    @classmethod
    def unpack(cls, data: bytes) -> Optional["DroneCommandPacket"]:
        """Parse one frame. Any error (short data, foreign sync word, CRC) → None."""
        data = bytes(data)
        if len(data) < cls.V1_OVERHEAD:
            return None
        sync = data[:2]
        if sync == cls.SYNC_V1:
            seq, cmd_type, length = cls._HEAD_V1.unpack_from(data, 2)
            head_end = 2 + cls._HEAD_V1.size
            src = dst = None
        elif sync == cls.SYNC_V2:
            if len(data) < cls.V2_OVERHEAD:
                return None
            seq, cmd_type, src_t, src_n, dst_t, dst_n, length = cls._HEAD_V2.unpack_from(data, 2)
            head_end = 2 + cls._HEAD_V2.size
            src, dst = Address(src_t, src_n), Address(dst_t, dst_n)
        else:
            return None

        end = head_end + length
        if len(data) < end + cls._CRC.size:
            return None
        payload = data[head_end:end]
        (received_crc,) = cls._CRC.unpack_from(data, end)
        if (binascii.crc32(data[:end]) & 0xFFFF) != received_crc:
            return None

        packet = cls(seq, cmd_type, payload, src, dst)
        packet.crc = received_crc
        return packet

    @classmethod
    def split_stream(cls, buffer: bytes) -> Tuple[List["DroneCommandPacket"], bytes]:
        """
        Parsing a byte stream (serial / UDP concatenation): finds frames by the sync word,
        discards garbage and broken frames. Returns (packets, unread remainder).

        The remainder starts with the earliest candidate that has not arrived in full
        (it must be completed by the following bytes). If a complete valid frame is found after such a
        candidate, the candidate is considered garbage (frames do not overlap).
        """
        buffer = bytes(buffer)
        packets: List[DroneCommandPacket] = []
        n = len(buffer)
        pos = 0
        pending: Optional[int] = None       # start of the earliest incomplete candidate
        while True:
            j = buffer.find(b'\xAA', pos)
            if j < 0:
                break
            if n - j < 2:                   # a lone 0xAA at the end — possibly the start of a sync word
                if pending is None:
                    pending = j
                break
            if buffer[j + 1] not in (0x55, 0x56):
                pos = j + 1
                continue
            frame_len = cls.frame_length(buffer[j:])
            if frame_len is None or j + frame_len > n:
                if pending is None:         # the frame has not arrived in full — or garbage; the next call will decide
                    pending = j
                pos = j + 1
                continue
            packet = cls.unpack(buffer[j:j + frame_len])
            if packet is None:
                pos = j + 1                 # false sync word / broken CRC
                continue
            packets.append(packet)
            pending = None                  # a valid frame: the earlier "incomplete" candidates were garbage
            pos = j + frame_len
        remainder = buffer[pending:] if pending is not None else b''
        return packets, remainder

    def __repr__(self) -> str:
        addr = f", src={self.src}, dst={self.dst}" if self.is_addressed else ""
        return (f"DroneCommandPacket(seq={self.seq}, cmd_type=0x{self.cmd_type:02X}, "
                f"len={len(self.payload)}{addr})")
