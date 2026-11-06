import struct

class PayloadBase:
    """Base class for all protocol payloads."""
    def pack(self) -> bytes:
        raise NotImplementedError()

    @classmethod
    def unpack(cls, data: bytes):
        raise NotImplementedError()

class PositionPayload(PayloadBase):
    """
    Payload representing a 3D position [x, y, z] in meters.
    Structure: [f, f, f] (3 floats, 12 bytes)
    """
    FORMAT = 'fff'
    SIZE = struct.calcsize(FORMAT)

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = x
        self.y = y
        self.z = z

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.x, self.y, self.z)

    @classmethod
    def unpack(cls, data: bytes):
        if len(data) < cls.SIZE:
            return None
        unpacked = struct.unpack(cls.FORMAT, data[:cls.SIZE])
        return cls(*unpacked)

class ControlPayload(PayloadBase):
    """
    Payload for drone control commands (Roll, Pitch, Yaw, Thrust).
    Structure: [f, f, f, f] (4 floats, 16 bytes)
    """
    FORMAT = 'ffff'
    SIZE = struct.calcsize(FORMAT)

    def __init__(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, thrust: float = 0.0):
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw
        self.thrust = thrust

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.roll, self.pitch, self.yaw, self.thrust)

    @classmethod
    def unpack(cls, data: bytes):
        if len(data) < cls.SIZE:
            return None
        unpacked = struct.unpack(cls.FORMAT, data[:cls.SIZE])
        return cls(*unpacked)

class StatusPayload(PayloadBase):
    """
    Status/Telemetry payload from drone.
    Structure: [f, f, f, H] (Position x,y,z and a 2-byte status code)
    """
    FORMAT = 'fffH'
    SIZE = struct.calcsize(FORMAT)

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0, status_code: int = 0):
        self.x = x
        self.y = y
        self.z = z
        self.status_code = status_code

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.x, self.y, self.z, self.status_code)

    @classmethod
    def unpack(cls, data: bytes):
        if len(data) < cls.SIZE:
            return None
        unpacked = struct.unpack(cls.FORMAT, data[:cls.SIZE])
        return cls(*unpacked[:-1], unpacked[-1])


class BatteryStatusPayload(PayloadBase):
    """
    Battery telemetry (drone / flight controller → Mobile Node),
    cmd_type = DroneCommandPacket.CMD_BATTERY_STATUS.
    Structure (little-endian): [f voltage_v][B percent][B cell_count][B flags] — 7 bytes.
      percent    — 0..100, 255 = unknown (the node then estimates the charge from the voltage);
      cell_count — number of cells, 0 = unknown;
      flags      — bit0 LOW, bit1 CRITICAL (as computed by the source), bit7 ESTIMATED.
    """
    FORMAT = '<fBBB'
    SIZE = struct.calcsize(FORMAT)
    PERCENT_UNKNOWN = 255
    FLAG_LOW = 0x01
    FLAG_CRITICAL = 0x02
    FLAG_ESTIMATED = 0x80

    def __init__(self, voltage_v: float = 0.0, percent: int = PERCENT_UNKNOWN,
                 cell_count: int = 0, flags: int = 0):
        self.voltage_v = float(voltage_v)
        self.percent = int(percent)
        self.cell_count = int(cell_count)
        self.flags = int(flags)

    @property
    def percent_or_none(self):
        return None if self.percent == self.PERCENT_UNKNOWN else self.percent

    @property
    def cell_voltage_or_none(self):
        return self.voltage_v / self.cell_count if self.cell_count > 0 else None

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.voltage_v, self.percent & 0xFF,
                           self.cell_count & 0xFF, self.flags & 0xFF)

    @classmethod
    def unpack(cls, data: bytes):
        if len(data) < cls.SIZE:
            return None
        return cls(*struct.unpack(cls.FORMAT, data[:cls.SIZE]))


class FeedbackPayload(PayloadBase):
    """
    Feedback for the person in front of the drone (Mobile Node → drone), cmd_type = DroneCommandPacket.CMD_FEEDBACK.
    An indication only: the drone must not start any new movement because of it.
    Structure (little-endian): [B event][B pattern][B count][B duration_10ms] — 4 bytes.
      event          — EVENT_COMMAND_READY (1): the 3 s left fist was accepted, the right-hand command may start now;
                       EVENT_COMMAND_CANCELLED (2): command mode was left without a command;
      pattern        — PATTERN_LED_BLINK (1, default); PATTERN_ATTITUDE_WIGGLE (2) is reserved for a drone whose own
                       controller can rock in place (not implemented in this project: the simulator only records it);
      count          — number of pulses (0..255);
      duration_10ms  — duration of one pulse in units of 10 ms (0..2.55 s).
    Unknown event/pattern codes are kept as numbers (a newer sender, an older receiver).
    """
    FORMAT = '<BBBB'
    SIZE = struct.calcsize(FORMAT)
    EVENT_COMMAND_READY = 1
    EVENT_COMMAND_CANCELLED = 2
    PATTERN_LED_BLINK = 1
    PATTERN_ATTITUDE_WIGGLE = 2
    EVENTS = {"COMMAND_READY": EVENT_COMMAND_READY, "COMMAND_CANCELLED": EVENT_COMMAND_CANCELLED}
    PATTERNS = {"LED_BLINK": PATTERN_LED_BLINK, "ATTITUDE_WIGGLE": PATTERN_ATTITUDE_WIGGLE}

    def __init__(self, event: int = EVENT_COMMAND_READY, pattern: int = PATTERN_LED_BLINK,
                 count: int = 2, duration_10ms: int = 20):
        self.event = int(event)
        self.pattern = int(pattern)
        self.count = int(count)
        self.duration_10ms = int(duration_10ms)

    @property
    def duration_s(self) -> float:
        return self.duration_10ms / 100.0

    @classmethod
    def from_command(cls, command: dict) -> "FeedbackPayload":
        """From the node command ``{'type': 'FEEDBACK', 'event': 'COMMAND_READY', 'pattern': 'LED_BLINK', ...}``."""
        event = command.get("event", "COMMAND_READY")
        pattern = command.get("pattern", "LED_BLINK")
        event = cls.EVENTS[event] if isinstance(event, str) else int(event)
        pattern = cls.PATTERNS[pattern] if isinstance(pattern, str) else int(pattern)
        duration = int(round(float(command.get("duration_s", 0.2)) * 100.0))
        return cls(event, pattern, int(command.get("count", 2)), max(0, min(duration, 255)))

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.event & 0xFF, self.pattern & 0xFF,
                           self.count & 0xFF, self.duration_10ms & 0xFF)

    @classmethod
    def unpack(cls, data: bytes):
        if len(data) < cls.SIZE:
            return None
        return cls(*struct.unpack(cls.FORMAT, data[:cls.SIZE]))
