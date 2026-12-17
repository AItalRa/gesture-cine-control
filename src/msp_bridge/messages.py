"""
MSP message identifiers and formats used by the bridge.

Everything is checked against the Betaflight sources, branch 2025.12-maintenance (the author's firmware
2025.12.1, MSP API 1.47); differences of 4.5-maintenance (4.5.2, API 1.46) are noted:
  * src/main/msp/msp_protocol.h            — message numbers
  * src/main/msp/msp.c                     — payload formats (mspProcessOutCommand / InCommand)
  * src/main/msp/msp_box.c                 — permanentId of the boxes (modes), BOXIDS paging by 32
  * src/main/fc/runtime_config.h           — armingDisableFlags bits
  * src/main/fc/rc_modes.h                 — MODE_STEP_TO_CHANNEL_VALUE(step) = 900 + 25*step
  * src/main/fc/rc_controls.h              — rcData order: ROLL, PITCH, YAW, THROTTLE, AUX1…
  * src/main/rx/rx.h, pg/rx.h              — MAX_SUPPORTED_RC_CHANNEL_COUNT 18, rx_min/max_usec
  * src/main/sensors/battery.h             — batteryState_e
  * src/main/io/serial.h                   — serialPortFunction_e, port identifiers
  * src/main/config/feature.h              — features bits
Units are converted to SI (V, A, m, m/s, degrees and radians; mAh is kept as in MSP).
Decoders tolerate a "tail": newer API versions append fields to the end of the payload.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

# ----------------------------------------------------------------------------- message numbers
MSP_API_VERSION = 1
MSP_FC_VARIANT = 2
MSP_FC_VERSION = 3
MSP_BOARD_INFO = 4
MSP_BUILD_INFO = 5
MSP_NAME = 10
MSP_MODE_RANGES = 34
MSP_FEATURE_CONFIG = 36
MSP_RX_CONFIG = 44
MSP_RX_MAP = 64
MSP_SET_ARMING_DISABLED = 99
MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_RAW_GPS = 106
MSP_COMP_GPS = 107
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_BOXNAMES = 116
MSP_BOXIDS = 119
MSP_BATTERY_STATE = 130
MSP_GPS_RESCUE = 135
MSP_STATUS_EX = 150
MSP_UID = 160
MSP_SET_RAW_RC = 200
MSP_SET_RTC = 246
MSP_V2_FRAME = 255
MSP2_COMMON_SERIAL_CONFIG = 0x1009
MSP2_MCU_INFO = 0x300C

MESSAGE_NAMES: Dict[int, str] = {
    v: k for k, v in globals().items() if k.startswith("MSP") and isinstance(v, int)
}

# ----------------------------------------------------------------------------- RC constants
MAX_SUPPORTED_RC_CHANNEL_COUNT = 18       # rx.h
NON_AUX_CHANNEL_COUNT = 4                 # rx.h
RX_MAPPABLE_CHANNEL_COUNT = 8             # rx.h (MSP_RX_MAP returns 8 bytes)
RX_MIN_USEC_DEFAULT = 885                 # the author's dump and the official guide: rx_min_usec = 885
RX_MAX_USEC_DEFAULT = 2115                # rx_max_usec = 2115
PWM_RANGE_MIN = 1000                      # rx.h
PWM_RANGE_MAX = 2000
RC_MID = 1500
CHANNEL_RANGE_MIN = 900                   # rc_modes.h
CHANNEL_RANGE_STEP = 25

# rc_controls.h: rcData order (the MSP_RC reply) — ROLL, PITCH, YAW, THROTTLE, AUX1..AUXn
RC_ALIAS_ORDER = ("roll", "pitch", "yaw", "throttle")

# ----------------------------------------------------------------------------- boxes (modes)
# msp_box.c, the boxes[] table: permanentId → name (as in MSP_BOXNAMES). Removed IDs are skipped.
BOX_NAMES_BY_PERMANENT_ID: Dict[int, str] = {
    0: "ARM", 1: "ANGLE", 2: "HORIZON", 3: "ALTHOLD", 4: "ANTI GRAVITY", 5: "MAG",
    6: "HEADFREE", 7: "HEADADJ", 8: "CAMSTAB", 11: "POS HOLD", 12: "PASSTHRU", 13: "BEEPER",
    15: "LEDLOW", 17: "CALIB", 19: "OSD DISABLE", 20: "TELEMETRY", 23: "SERVO1", 24: "SERVO2",
    25: "SERVO3", 26: "BLACKBOX", 27: "FAILSAFE", 28: "AIR MODE", 29: "3D DISABLE",
    30: "FPV ANGLE MIX", 31: "BLACKBOX ERASE", 32: "CAMERA CONTROL 1", 33: "CAMERA CONTROL 2",
    34: "CAMERA CONTROL 3", 35: "FLIP OVER AFTER CRASH", 36: "PREARM",
    37: "GPS BEEP SATELLITE COUNT", 39: "VTX PIT MODE", 40: "USER1", 41: "USER2", 42: "USER3",
    43: "USER4", 44: "PID AUDIO", 45: "PARALYZE", 46: "GPS RESCUE", 47: "ACRO TRAINER",
    48: "VTX CONTROL DISABLE", 49: "LAUNCH CONTROL", 50: "MSP OVERRIDE",
    51: "STICK COMMANDS DISABLE", 52: "BEEPER MUTE", 53: "READY", 54: "LAP TIMER RESET",
    55: "CHIRP",
}
BOX_ARM = 0
BOX_ANGLE = 1
BOX_HORIZON = 2
BOX_ALTHOLD = 3
BOX_POSHOLD = 11
BOX_FAILSAFE = 27
BOX_GPS_RESCUE = 46
BOX_MSP_OVERRIDE = 50
BOX_PREARM = 36

# ----------------------------------------------------------------------------- flags
# runtime_config.h (2025.12): armingDisableFlags_e, bit i → name. 4.5 has no ALTHOLD/POSHOLD
# (there ARM_SWITCH = bit 26); the number of bits arrives in MSP_STATUS (ARMING_DISABLE_FLAGS_COUNT).
ARMING_DISABLE_FLAG_NAMES: Tuple[str, ...] = (
    "NO_GYRO", "FAILSAFE", "RX_FAILSAFE", "NOT_DISARMED", "BOXFAILSAFE", "RUNAWAY_TAKEOFF",
    "CRASH_DETECTED", "THROTTLE", "ANGLE", "BOOT_GRACE_TIME", "NOPREARM", "LOAD", "CALIBRATING",
    "CLI", "CMS_MENU", "BST", "MSP", "PARALYZE", "GPS", "RESC", "DSHOT_TELEM", "REBOOT_REQUIRED",
    "DSHOT_BITBANG", "ACC_CALIBRATION", "MOTOR_PROTOCOL", "CRASHFLIP", "ALTHOLD", "POSHOLD",
    "ARM_SWITCH",
)
ARMING_DISABLE_FLAG_NAMES_4_5: Tuple[str, ...] = ARMING_DISABLE_FLAG_NAMES[:26] + ("ARM_SWITCH",)
# 2026.6 (API 1.48, fc/runtime_config.h @2026.6.2): ARMING_DISABLED_AUTOPILOT = 1 << 28 was inserted,
# ARMING_DISABLED_ARM_SWITCH moved to bit 29; bits 0..27 are unchanged.
ARMING_DISABLE_FLAG_NAMES_2026_6: Tuple[str, ...] = ARMING_DISABLE_FLAG_NAMES[:28] + ("AUTOPILOT", "ARM_SWITCH")
ARMING_DISABLED_MSP_BIT = 16

# msp.c MSP_STATUS: sensors — bit 0 ACC, 1 BARO, 2 MAG, 3 GPS, 4 RANGEFINDER, 5 GYRO, 6 OPTICALFLOW (2025.12)
SENSOR_FLAG_NAMES: Tuple[str, ...] = ("ACC", "BARO", "MAG", "GPS", "RANGEFINDER", "GYRO", "OPTICALFLOW")

# battery.h batteryState_e
BATTERY_STATE_NAMES: Tuple[str, ...] = ("OK", "WARNING", "CRITICAL", "NOT_PRESENT", "INIT")

# feature.h
FEATURE_BITS: Dict[str, int] = {
    "RX_PPM": 0, "INFLIGHT_ACC_CAL": 2, "RX_SERIAL": 3, "MOTOR_STOP": 4, "SERVO_TILT": 5,
    "SOFTSERIAL": 6, "GPS": 7, "OPTICALFLOW": 8, "RANGEFINDER": 9, "TELEMETRY": 10, "3D": 12,
    "RX_PARALLEL_PWM": 13, "RX_MSP": 14, "RSSI_ADC": 15, "LED_STRIP": 16, "DASHBOARD": 17,
    "OSD": 18, "CHANNEL_FORWARDING": 20, "TRANSPONDER": 21, "AIRMODE": 22, "RX_SPI": 25,
    "ESC_SENSOR": 27, "ANTI_GRAVITY": 28,
}

# io/serial.h serialPortFunction_e (bit → name); "serial … 131073" = MSP | VTX_MSP
SERIAL_FUNCTION_BITS: Dict[str, int] = {
    "MSP": 0, "GPS": 1, "TELEMETRY_FRSKY_HUB": 2, "TELEMETRY_HOTT": 3, "TELEMETRY_LTM": 4,
    "TELEMETRY_SMARTPORT": 5, "RX_SERIAL": 6, "BLACKBOX": 7, "TELEMETRY_MAVLINK": 9,
    "ESC_SENSOR": 10, "VTX_SMARTAUDIO": 11, "TELEMETRY_IBUS": 12, "VTX_TRAMP": 13,
    "RCDEVICE": 14, "LIDAR_TF": 15, "FRSKY_OSD": 16, "VTX_MSP": 17, "GIMBAL": 18,
}
# io/serial.h serialPortIdentifier_e: legacy numbers 0..9 = UART1..UART10 (as in the 4.5 CLI:
# "serial 3 …" = UART4), 20 = USB VCP, 30/31 softserial. In 2025.12 the CLI prints names (UART4).
SERIAL_PORT_IDENTIFIERS: Dict[int, str] = {i: f"UART{i + 1}" for i in range(10)}
SERIAL_PORT_IDENTIFIERS.update({20: "USB_VCP", 30: "SOFTSERIAL1", 31: "SOFTSERIAL2"})


def flag_names(value: int, names: Sequence[str]) -> List[str]:
    out = [name for bit, name in enumerate(names) if value & (1 << bit)]
    extra = value >> len(names)
    bit = len(names)
    while extra:
        if extra & 1:
            out.append(f"BIT{bit}")
        extra >>= 1
        bit += 1
    return out


class MspDecodeError(ValueError):
    """The payload is too short or does not match the message format."""


def _need(payload: bytes, n: int, what: str) -> None:
    if len(payload) < n:
        raise MspDecodeError(f"{what}: payload of {len(payload)} bytes, at least {n} needed")


def _pstring(payload: bytes, offset: int) -> Tuple[str, int]:
    """sbufWritePString: u8 length + bytes. Returns (string, new offset)."""
    if offset >= len(payload):
        return "", offset
    n = payload[offset]
    raw = payload[offset + 1:offset + 1 + n]
    return raw.decode("ascii", "replace"), offset + 1 + n


# ----------------------------------------------------------------------------- identification
@dataclass(frozen=True)
class ApiVersion:
    protocol: int
    major: int
    minor: int

    @property
    def text(self) -> str:
        return f"{self.major}.{self.minor}"

    def at_least(self, major: int, minor: int) -> bool:
        return (self.major, self.minor) >= (major, minor)


def decode_api_version(payload: bytes) -> ApiVersion:
    _need(payload, 3, "MSP_API_VERSION")
    return ApiVersion(payload[0], payload[1], payload[2])


def decode_fc_variant(payload: bytes) -> str:
    _need(payload, 4, "MSP_FC_VARIANT")
    return payload[:4].decode("ascii", "replace")


@dataclass(frozen=True)
class FcVersion:
    """
    4.5: (major, minor, patch) = (4, 5, 2).
    2025.12 (calendar version): bytes = (year − 2000, month, patch) + the FC_VERSION_STRING string.
    """
    a: int
    b: int
    patch: int
    text: Optional[str] = None

    @property
    def is_calver(self) -> bool:
        return self.a >= 20            # 25 → 2025

    @property
    def display(self) -> str:
        if self.text:
            return self.text
        if self.is_calver:
            return f"{2000 + self.a}.{self.b}.{self.patch}"
        return f"{self.a}.{self.b}.{self.patch}"


def decode_fc_version(payload: bytes) -> FcVersion:
    _need(payload, 3, "MSP_FC_VERSION")
    text = None
    if len(payload) > 3:
        text, _ = _pstring(payload, 3)
    return FcVersion(payload[0], payload[1], payload[2], text or None)


@dataclass(frozen=True)
class BoardInfo:
    board_identifier: str
    hardware_revision: int
    fc_type: int                       # 0 = FC, 2 = FC with MAX7456
    target_capabilities: int
    target_name: str
    board_name: str
    manufacturer_id: str
    signature: bytes = b''
    mcu_type_id: Optional[int] = None


def decode_board_info(payload: bytes) -> BoardInfo:
    _need(payload, 8, "MSP_BOARD_INFO")
    ident = payload[:4].decode("ascii", "replace")
    hw_rev = struct.unpack_from("<H", payload, 4)[0]
    fc_type = payload[6]
    caps = payload[7]
    target_name, off = _pstring(payload, 8)
    board_name, off = _pstring(payload, off)
    manufacturer, off = _pstring(payload, off)
    signature = payload[off:off + 32]
    off += 32
    mcu = payload[off] if off < len(payload) else None
    return BoardInfo(ident, hw_rev, fc_type, caps, target_name, board_name, manufacturer, signature, mcu)


def decode_name(payload: bytes) -> str:
    return payload.split(b'\x00', 1)[0].decode("ascii", "replace")


# ----------------------------------------------------------------------------- status and modes
@dataclass
class FcStatus:
    cycle_time_us: int
    i2c_errors: int
    sensors: int
    flight_mode_flags: int                 # bits = indices of the active boxes (MSP_BOXIDS order)
    pid_profile: int
    cpu_load_percent: int
    arming_disable_flags: int = 0
    arming_disable_flag_count: int = 0
    config_state: int = 0
    core_temperature_c: Optional[int] = None
    rate_profile: Optional[int] = None     # MSP_STATUS_EX only
    pid_profile_count: Optional[int] = None
    rate_profile_count: Optional[int] = None

    @property
    def sensor_names(self) -> List[str]:
        return flag_names(self.sensors, SENSOR_FLAG_NAMES)

    def arming_disable_names(self, api: Optional[ApiVersion] = None) -> List[str]:
        names = ARMING_DISABLE_FLAG_NAMES
        if api is not None and not api.at_least(1, 47):
            names = ARMING_DISABLE_FLAG_NAMES_4_5
        elif api is not None and api.at_least(1, 48):
            names = ARMING_DISABLE_FLAG_NAMES_2026_6
        return flag_names(self.arming_disable_flags, names)

    @property
    def arming_disabled_by_msp(self) -> bool:
        return bool(self.arming_disable_flags & (1 << ARMING_DISABLED_MSP_BIT))

    def active_boxes(self, box_ids: Sequence[int]) -> List[int]:
        """
        permanentId of the active modes. msp_box.c packFlightModeFlags: bit i corresponds to
        the i-th ACTIVE box in MSP_BOXIDS order, so without the box_ids list the bits cannot be read.
        """
        out = []
        for idx, pid in enumerate(box_ids):
            if self.flight_mode_flags & (1 << idx):
                out.append(pid)
        return out

    def active_box_names(self, box_ids: Sequence[int]) -> List[str]:
        return [BOX_NAMES_BY_PERMANENT_ID.get(pid, f"ID{pid}") for pid in self.active_boxes(box_ids)]

    def is_box_active(self, box_ids: Sequence[int], permanent_id: int) -> bool:
        return permanent_id in self.active_boxes(box_ids)

    def armed(self, box_ids: Sequence[int]) -> bool:
        return self.is_box_active(box_ids, BOX_ARM)


def decode_status(payload: bytes, extended: bool = False) -> FcStatus:
    """
    msp.c (2025.12) MSP_STATUS / MSP_STATUS_EX:
      u16 cycleTime, u16 i2cErrors, u16 sensors, u32 flightModeFlags[0..31], u8 pidProfile,
      u16 cpuLoad, {EX: u8 pidProfileCount, u8 rateProfile | STATUS: u16 gyroCycleTime(0)},
      u8 byteCount, byteCount bytes of flags (bits 32+), u8 armingDisableFlagsCount,
      u32 armingDisableFlags, u8 configState, u16 coreTemp (API 1.46), u8 rateProfileCount (1.47).
    """
    _need(payload, 11, "MSP_STATUS")
    cycle, i2c, sensors, flags32, pid_profile = struct.unpack_from("<HHHIB", payload, 0)
    off = 11
    cpu = struct.unpack_from("<H", payload, off)[0] if len(payload) >= off + 2 else 0
    off += 2
    status = FcStatus(cycle, i2c, sensors, flags32, pid_profile, cpu)
    if extended:
        if len(payload) >= off + 2:
            status.pid_profile_count = payload[off]
            status.rate_profile = payload[off + 1]
        off += 2
    else:
        off += 2                                   # gyro cycle time (always 0)
    if len(payload) > off:
        byte_count = payload[off] & 0x0F
        off += 1
        extra = payload[off:off + byte_count]
        off += byte_count
        for i, b in enumerate(extra):
            status.flight_mode_flags |= b << (32 + 8 * i)
    if len(payload) >= off + 5:
        status.arming_disable_flag_count = payload[off]
        status.arming_disable_flags = struct.unpack_from("<I", payload, off + 1)[0]
        off += 5
    if len(payload) > off:
        status.config_state = payload[off]
        off += 1
    if len(payload) >= off + 2:
        status.core_temperature_c = struct.unpack_from("<H", payload, off)[0]
        off += 2
    if len(payload) > off:
        status.rate_profile_count = payload[off]
    return status


def decode_box_ids(payload: bytes) -> List[int]:
    """MSP_BOXIDS: u8 permanentId of each active box, a page of 32 (msp_box.c serializeBoxReply)."""
    return list(payload)


def encode_box_page_request(page: int) -> bytes:
    return bytes((page & 0xFF,))


@dataclass(frozen=True)
class ModeRange:
    permanent_id: int
    aux_channel_index: int          # 0 = AUX1 → rcData channel index 4 (the 5th channel)
    start_us: int
    end_us: int

    @property
    def channel_index(self) -> int:
        """Channel index in rcData / the SET_RAW_RC frame (0 = roll … 4 = AUX1)."""
        return NON_AUX_CHANNEL_COUNT + self.aux_channel_index

    @property
    def is_configured(self) -> bool:
        return self.start_us < self.end_us

    @property
    def box_name(self) -> str:
        return BOX_NAMES_BY_PERMANENT_ID.get(self.permanent_id, f"ID{self.permanent_id}")

    def contains(self, value_us: int) -> bool:
        return self.is_configured and self.start_us <= value_us <= self.end_us


def decode_mode_ranges(payload: bytes) -> List[ModeRange]:
    """MSP_MODE_RANGES: 4 bytes per slot: permanentId, auxChannelIndex, startStep, endStep."""
    out = []
    for i in range(0, len(payload) - len(payload) % 4, 4):
        pid, aux, s, e = payload[i:i + 4]
        out.append(ModeRange(pid, aux, CHANNEL_RANGE_MIN + CHANNEL_RANGE_STEP * s,
                             CHANNEL_RANGE_MIN + CHANNEL_RANGE_STEP * e))
    return out


def encode_mode_range_steps(start_us: int, end_us: int) -> Tuple[int, int]:
    """Inverse conversion for the simulator: µs → CLI steps of "aux … 1800 2100"."""
    return (start_us - CHANNEL_RANGE_MIN) // CHANNEL_RANGE_STEP, (end_us - CHANNEL_RANGE_MIN) // CHANNEL_RANGE_STEP


# ----------------------------------------------------------------------------- attitude and altitude
@dataclass(frozen=True)
class Attitude:
    roll_deg: float
    pitch_deg: float
    yaw_deg: float

    @property
    def roll_rad(self) -> float:
        return math.radians(self.roll_deg)

    @property
    def pitch_rad(self) -> float:
        return math.radians(self.pitch_deg)

    @property
    def yaw_rad(self) -> float:
        return math.radians(self.yaw_deg)


def decode_attitude(payload: bytes) -> Attitude:
    """MSP_ATTITUDE: i16 roll (0.1°), i16 pitch (0.1°), i16 yaw (1°, 0..359) — msp.c."""
    _need(payload, 6, "MSP_ATTITUDE")
    roll, pitch, yaw = struct.unpack_from("<hhh", payload, 0)
    return Attitude(roll / 10.0, pitch / 10.0, float(yaw))


def encode_attitude(roll_deg: float, pitch_deg: float, yaw_deg: float) -> bytes:
    return struct.pack("<hhh", int(round(roll_deg * 10)), int(round(pitch_deg * 10)),
                       int(round(yaw_deg)) % 360)


@dataclass(frozen=True)
class Altitude:
    altitude_m: float
    vario_mps: float


def decode_altitude(payload: bytes) -> Altitude:
    """MSP_ALTITUDE: i32 altitude (cm), i16 variometer (cm/s)."""
    _need(payload, 6, "MSP_ALTITUDE")
    alt_cm, vario = struct.unpack_from("<ih", payload, 0)
    return Altitude(alt_cm / 100.0, vario / 100.0)


def encode_altitude(altitude_m: float, vario_mps: float) -> bytes:
    return struct.pack("<ih", int(round(altitude_m * 100)), int(round(vario_mps * 100)))


# ----------------------------------------------------------------------------- power
@dataclass(frozen=True)
class Analog:
    voltage_v: float            # getBatteryVoltage(), 0.01 V (u16 field at the end)
    mah_drawn: int
    rssi: int                   # 0..1023
    amperage_a: float           # i16, 0.01 A
    voltage_legacy_v: float     # u8, 0.1 V

    @property
    def rssi_percent(self) -> float:
        return self.rssi * 100.0 / 1023.0


def decode_analog(payload: bytes) -> Analog:
    """MSP_ANALOG: u8 vbat(0.1 V), u16 mAh, u16 rssi, i16 current(0.01 A), u16 vbat(0.01 V) — msp.c."""
    _need(payload, 7, "MSP_ANALOG")
    legacy, mah, rssi, amps = struct.unpack_from("<BHHh", payload, 0)
    volt = struct.unpack_from("<H", payload, 7)[0] / 100.0 if len(payload) >= 9 else legacy / 10.0
    return Analog(volt, mah, rssi, amps / 100.0, legacy / 10.0)


def encode_analog(voltage_v: float, mah_drawn: int, rssi: int, amperage_a: float) -> bytes:
    legacy = min(255, int(round(voltage_v * 10)))
    return struct.pack("<BHHhH", legacy, int(mah_drawn) & 0xFFFF, int(rssi) & 0xFFFF,
                       max(-32768, min(32767, int(round(amperage_a * 100)))), int(round(voltage_v * 100)) & 0xFFFF)


@dataclass(frozen=True)
class BatteryState:
    cell_count: int             # 0 = battery not detected
    capacity_mah: int
    voltage_v: float            # 0.01 V
    mah_drawn: int
    amperage_a: float
    state: int                  # batteryState_e
    voltage_legacy_v: float

    @property
    def state_name(self) -> str:
        return BATTERY_STATE_NAMES[self.state] if 0 <= self.state < len(BATTERY_STATE_NAMES) else f"STATE{self.state}"

    @property
    def present(self) -> bool:
        return self.cell_count > 0 and self.state not in (3, 4)

    @property
    def cell_voltage_v(self) -> Optional[float]:
        return self.voltage_v / self.cell_count if self.cell_count > 0 else None


def decode_battery_state(payload: bytes) -> BatteryState:
    """MSP_BATTERY_STATE: u8 cells, u16 capacity, u8 vbat(0.1 V), u16 mAh, i16 current(0.01 A), u8 state, u16 vbat(0.01 V)."""
    _need(payload, 8, "MSP_BATTERY_STATE")
    cells, cap, legacy, mah, amps, state = struct.unpack_from("<BHBHhB", payload, 0)
    volt = struct.unpack_from("<H", payload, 9)[0] / 100.0 if len(payload) >= 11 else legacy / 10.0
    return BatteryState(cells, cap, volt, mah, amps / 100.0, state, legacy / 10.0)


def encode_battery_state(cell_count: int, capacity_mah: int, voltage_v: float, mah_drawn: int,
                         amperage_a: float, state: int) -> bytes:
    legacy = min(255, int(round(voltage_v * 10)))
    return struct.pack("<BHBHhBH", cell_count & 0xFF, int(capacity_mah) & 0xFFFF, legacy,
                       int(mah_drawn) & 0xFFFF, max(-32768, min(32767, int(round(amperage_a * 100)))),
                       state & 0xFF, int(round(voltage_v * 100)) & 0xFFFF)


# ----------------------------------------------------------------------------- GPS
@dataclass(frozen=True)
class RawGps:
    fix: int
    num_sat: int
    lat_deg: float
    lon_deg: float
    alt_m: float                # u16 meters (msp.c: altCm/100 for compatibility)
    ground_speed_mps: float     # u16 cm/s
    ground_course_deg: float    # u16 0.1°
    pdop: Optional[float]       # u16 ×100 (API 1.44+)

    @property
    def has_fix(self) -> bool:
        return self.fix != 0


def decode_raw_gps(payload: bytes) -> RawGps:
    _need(payload, 16, "MSP_RAW_GPS")
    fix, sats, lat, lon, alt, speed, course = struct.unpack_from("<BBiiHHH", payload, 0)
    pdop = struct.unpack_from("<H", payload, 16)[0] / 100.0 if len(payload) >= 18 else None
    return RawGps(fix, sats, lat / 1e7, lon / 1e7, float(alt), speed / 100.0, course / 10.0, pdop)


def encode_raw_gps(fix: int, num_sat: int, lat_deg: float, lon_deg: float, alt_m: float,
                   ground_speed_mps: float, ground_course_deg: float, pdop: float = 99.99) -> bytes:
    return struct.pack("<BBiiHHHH", fix & 0xFF, num_sat & 0xFF, int(round(lat_deg * 1e7)),
                       int(round(lon_deg * 1e7)), max(0, min(0xFFFF, int(round(alt_m)))),
                       int(round(ground_speed_mps * 100)) & 0xFFFF,
                       int(round(ground_course_deg * 10)) % 3600, int(round(pdop * 100)) & 0xFFFF)


# ----------------------------------------------------------------------------- RC
@dataclass(frozen=True)
class RcChannels:
    """
    MSP_RC reply: rcData by rc_alias_e — ROLL, PITCH, YAW, THROTTLE, AUX1… (rc_controls.h).
    Note: this is NOT the frame order of MSP_SET_RAW_RC (that uses the receiver order, `map`, AETR for the author).
    """
    channels: Tuple[int, ...]

    @property
    def roll(self) -> Optional[int]:
        return self.channels[0] if len(self.channels) > 0 else None

    @property
    def pitch(self) -> Optional[int]:
        return self.channels[1] if len(self.channels) > 1 else None

    @property
    def yaw(self) -> Optional[int]:
        return self.channels[2] if len(self.channels) > 2 else None

    @property
    def throttle(self) -> Optional[int]:
        return self.channels[3] if len(self.channels) > 3 else None

    @property
    def aux(self) -> Tuple[int, ...]:
        return self.channels[4:]

    def aux_value(self, aux_index: int) -> Optional[int]:
        """aux_index 0 = AUX1."""
        i = NON_AUX_CHANNEL_COUNT + aux_index
        return self.channels[i] if i < len(self.channels) else None


def decode_gps_rescue_hover_throttle(payload: bytes) -> int:
    """
    MSP_GPS_RESCUE (135) reply, msp.c @2025.12.1 and @2026.6.2: u16 maxAngle, u16 returnAltitudeM,
    u16 descentDistanceM, u16 groundSpeedCmS, u16 throttleMin, u16 throttleMax, u16 hoverThrottle, …
    → autopilotConfig()->hoverThrottle = the CLI setting `ap_hover_throttle` (µs; default 1275,
    pg/autopilot_multirotor.c), the hover throttle used by altitude/position hold and GPS Rescue.
    Answered only by builds with USE_GPS_RESCUE (multirotor).
    """
    _need(payload, 14, "MSP_GPS_RESCUE")
    return struct.unpack_from("<H", payload, 12)[0]


def encode_gps_rescue(hover_throttle_us: int, throttle_min_us: int = 1100, throttle_max_us: int = 1700) -> bytes:
    """MSP_GPS_RESCUE reply as the simulator sends it (the defaults of the other fields are not modelled)."""
    return struct.pack("<HHHHHHHBBHHBBHH", 45, 30, 20, 750, throttle_min_us, throttle_max_us,
                       hover_throttle_us, 2, 8, 750, 125, 0, 0, 15, 10)


def decode_rc(payload: bytes) -> RcChannels:
    n = len(payload) // 2
    return RcChannels(struct.unpack_from(f"<{n}H", payload, 0) if n else ())


def encode_rc_channels(channels: Sequence[int]) -> bytes:
    """Payload of MSP_SET_RAW_RC and MSP_RC: N × u16 LE (µs). 1..18 channels (msp.c: more — MSP_RESULT_ERROR)."""
    n = len(channels)
    if not 1 <= n <= MAX_SUPPORTED_RC_CHANNEL_COUNT:
        raise MspDecodeError(f"channel count must be 1..{MAX_SUPPORTED_RC_CHANNEL_COUNT}, got {n}")
    vals = []
    for v in channels:
        v = int(v)
        if not 0 <= v <= 0xFFFF:
            raise MspDecodeError(f"channel value {v} is outside u16")
        vals.append(v)
    return struct.pack(f"<{n}H", *vals)


encode_set_raw_rc = encode_rc_channels


def decode_rx_map(payload: bytes) -> Tuple[int, ...]:
    """MSP_RX_MAP: rcmap[alias] = receiver channel index (8 bytes). AETR1234 → (0,1,3,2,4,5,6,7)."""
    return tuple(payload[:RX_MAPPABLE_CHANNEL_COUNT])


def rcmap_from_string(map_str: str) -> Tuple[int, ...]:
    """
    As parseRcChannels in Betaflight: the letters 'AERT1234' = aliases ROLL, PITCH, YAW, THROTTLE,
    AUX1..4; the position of a letter in the string = the receiver channel. 'AETR1234' → rcmap[YAW]=3, rcmap[THROTTLE]=2.
    """
    letters = "AERT1234"
    s = map_str.strip().upper()
    if len(s) != 8 or sorted(s) != sorted(letters):
        raise MspDecodeError(f"map must be a permutation of the letters AERT1234, got {map_str!r}")
    rcmap = [0] * 8
    for position, ch in enumerate(s):
        rcmap[letters.index(ch)] = position
    return tuple(rcmap)


def rcmap_to_string(rcmap: Sequence[int]) -> str:
    letters = "AERT1234"
    out = [""] * 8
    for alias, position in enumerate(rcmap[:8]):
        out[position] = letters[alias]
    return "".join(out)


@dataclass(frozen=True)
class RxConfig:
    serialrx_provider: int
    maxcheck: int
    midrc: int
    mincheck: int
    rx_min_usec: int
    rx_max_usec: int


def decode_rx_config(payload: bytes) -> RxConfig:
    """MSP_RX_CONFIG (first 12 bytes): u8 provider, u16 maxcheck, u16 midrc, u16 mincheck, u8 spektrum, u16 rx_min, u16 rx_max.
    msp_override_channels_mask is NOT transmitted in MSP_RX_CONFIG (checked against msp.c 2025.12) — read it via the CLI."""
    _need(payload, 12, "MSP_RX_CONFIG")
    prov, maxc, mid, minc, _spek, rmin, rmax = struct.unpack_from("<BHHHBHH", payload, 0)
    return RxConfig(prov, maxc, mid, minc, rmin, rmax)


def encode_rx_config(cfg: RxConfig) -> bytes:
    return struct.pack("<BHHHBHH", cfg.serialrx_provider, cfg.maxcheck, cfg.midrc, cfg.mincheck, 0,
                       cfg.rx_min_usec, cfg.rx_max_usec) + bytes(2)


def encode_set_arming_disabled(disable: bool, disable_runaway_takeoff: bool = False) -> bytes:
    """
    MSP_SET_ARMING_DISABLED: u8 command (1 → setArmingDisabled(ARMING_DISABLED_MSP) and disarm,
    if it was armed; 0 → lift the prohibition), u8 disableRunawayTakeoff. msp.c 2025.12.
    """
    return bytes((1 if disable else 0, 1 if disable_runaway_takeoff else 0))


@dataclass(frozen=True)
class SerialPortConfig:
    identifier: int
    function_mask: int
    msp_baud_index: int
    gps_baud_index: int
    telemetry_baud_index: int
    blackbox_baud_index: int

    @property
    def name(self) -> str:
        return SERIAL_PORT_IDENTIFIERS.get(self.identifier, f"PORT{self.identifier}")

    @property
    def functions(self) -> List[str]:
        return [n for n, bit in SERIAL_FUNCTION_BITS.items() if self.function_mask & (1 << bit)]


def decode_serial_config_v2(payload: bytes) -> List[SerialPortConfig]:
    """MSP2_COMMON_SERIAL_CONFIG: u8 count, then per port u8 id, u32 functionMask, 4 × u8 baud index."""
    _need(payload, 1, "MSP2_COMMON_SERIAL_CONFIG")
    count = payload[0]
    out = []
    off = 1
    for _ in range(count):
        if len(payload) < off + 9:
            break
        ident, mask, b1, b2, b3, b4 = struct.unpack_from("<BIBBBB", payload, off)
        out.append(SerialPortConfig(ident, mask, b1, b2, b3, b4))
        off += 9
    return out


def encode_serial_config_v2(ports: Sequence[SerialPortConfig]) -> bytes:
    body = bytes((len(ports),))
    for p in ports:
        body += struct.pack("<BIBBBB", p.identifier, p.function_mask, p.msp_baud_index,
                            p.gps_baud_index, p.telemetry_baud_index, p.blackbox_baud_index)
    return body


def decode_feature_config(payload: bytes) -> List[str]:
    _need(payload, 4, "MSP_FEATURE_CONFIG")
    value = struct.unpack_from("<I", payload, 0)[0]
    return [name for name, bit in FEATURE_BITS.items() if value & (1 << bit)]
