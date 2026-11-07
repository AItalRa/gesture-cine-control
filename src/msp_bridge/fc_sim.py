"""
Betaflight flight controller simulator for the MSP bridge: answers requests like the author's SpeedyBee F405 AIO
(board SPBE/SPEEDYBEEF405AIO, Betaflight 2025.12.1, MSP API 1.47, craft «Master 3X»),
without hardware. Needed for tests and for linking with simulator/ (update_from_drone).

The RC semantics are reproduced from the 2025.12-maintenance sources:
  * rx/msp.c rxMspFrameReceive: a SET_RAW_RC frame is copied into mspFrame[], channels beyond the end of
    the frame are zeroed; values are HELD until the next frame (no timeout — Betaflight guide:
    on 4.5.x/2025.12.x "held indefinitely").
  * 2026.6 (SimConfig.msp_rc_fresh_ms = 300, rx/msp.c @2026.6.2 rxMspIsRcChannelFresh): an overridden channel
    uses the MSP value only if a frame CONTAINING that channel arrived within 300 ms; otherwise the receiver
    value is used (a dead sender → back to the transmitter after 300 ms, a short frame → the missing
    channels stay with the transmitter). SimConfig.for_firmware("2026.6") selects this behaviour.
  * rx/msp_override.c rxMspOverrideReadRawRc: for receiver channel chan it takes
    constrain(mspFrame[chan], rx_min_usec, rx_max_usec) if BOXMSPOVERRIDE is active and bit
    chan is set in msp_override_channels_mask; otherwise the receiver value.
  * rx/rx.c readRxChannelsApplyRanges: rcData[alias] = sample(rcmap[alias]) — so MSP_RC
    returns the order ROLL, PITCH, YAW, THROTTLE, AUX…, while a SET_RAW_RC frame uses the `map` order.
  * config/config.c validateAndFixConfig: on save the MSP OVERRIDE switch channel bit
    is cleared from the mask; mask 0 → the MSP OVERRIDE mode is removed.
  * msp.c MSP_SET_RAW_RC: > 18 channels → error response ('!').
  * ARM in the simulator is only via the ARM channel from mode ranges (like the author's: AUX4 1800–2100)
    when no prohibition flags are set; MSP_SET_ARMING_DISABLED(1) sets ARMING_DISABLED_MSP
    and disarms.
This is a development model, NOT verified on a real board.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

from msp_bridge import messages as M
from msp_bridge.codec import (DIR_ERROR, DIR_REQUEST, DIR_RESPONSE, MSP_V1, MSP_V2_NATIVE,
                              MSP_V2_OVER_V1, MspDecoder, MspFrame, encode_v1, encode_v2,
                              encode_v2_over_v1)
from msp_bridge.transport import Transport

# the author's aux lines (betaflight-dumps/BTFL_cli_backup_MASTER_3X_20260127_080722_SPEEDYBEEF405AIO.txt, 2025.12.1):
# aux <slot> <permanentId> <auxIndex> <start> <end> …
AUTHOR_AUX_LINES: List[Sequence[int]] = [
    (0, 0, 3, 1800, 2100),    # ARM            — AUX4 (channel 8)
    (1, 1, 0, 1375, 1675),    # ANGLE          — AUX1 middle
    (2, 2, 0, 900, 1200),     # HORIZON        — AUX1 low
    (3, 27, 1, 1800, 2100),   # FAILSAFE       — AUX2 high
    (4, 46, 2, 1800, 2100),   # GPS RESCUE     — AUX3 high
    (5, 13, 1, 900, 1200),    # BEEPER         — AUX2 low
    (6, 35, 4, 1800, 2100),   # FLIP OVER AFTER CRASH — AUX5 high
    (7, 52, 1, 1350, 1650),   # BEEPER MUTE    — AUX2 middle
]

# Active boxes of a typical build with GPS/OSD/blackbox (the order of boxId_e from rc_modes.h →
# this is how packFlightModeFlags numbers the bits). The set depends on features/build —
# the simulator takes a plausible set; the bridge still reads it via MSP_BOXIDS.
DEFAULT_ACTIVE_BOX_IDS: List[int] = [
    0, 1, 2, 3, 4, 5, 6, 7, 11, 13, 15, 17, 19, 20, 26, 27, 28, 30, 31, 35, 36, 37, 39,
    40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55,
]


@dataclass
class SimBattery:
    cell_count: int = 4
    capacity_mah: int = 1300
    voltage_v: float = 15.6
    amperage_a: float = 1.2
    mah_drawn: int = 0
    # thresholds from the author's dump: vbat_warning_cell_voltage 3.60, vbat_min_cell_voltage 3.40
    warning_cell_v: float = 3.60
    min_cell_v: float = 3.40
    present: bool = True

    @property
    def cell_voltage(self) -> float:
        return self.voltage_v / self.cell_count if self.cell_count else 0.0

    @property
    def state(self) -> int:
        if not self.present or self.cell_count == 0:
            return 3                       # BATTERY_NOT_PRESENT
        if self.cell_voltage <= self.min_cell_v:
            return 2                       # CRITICAL
        if self.cell_voltage <= self.warning_cell_v:
            return 1                       # WARNING
        return 0


@dataclass
class SimGps:
    fix: int = 1
    num_sat: int = 11
    lat_deg: float = 55.0
    lon_deg: float = 37.0
    alt_m: float = 180.0
    ground_speed_mps: float = 0.0
    ground_course_deg: float = 0.0
    pdop: float = 1.5


@dataclass
class SimConfig:
    board_identifier: str = "S405"
    board_name: str = "SPEEDYBEEF405AIO"
    manufacturer_id: str = "SPBE"
    target_name: str = "STM32F405"
    craft_name: str = "Master 3X"
    api_version: tuple = (1, 47)                  # 2025.12.1; for 4.5.2 — (1, 46)
    fc_version: tuple = (25, 12, 1)               # (year−2000, month, patch); 4.5.2 → (4, 5, 2)
    fc_version_text: Optional[str] = "2025.12.1"  # pstring after the 3 bytes (calver only)
    rc_map: str = "AETR1234"
    rx_min_usec: int = 885
    rx_max_usec: int = 2115
    mincheck: int = 1050
    maxcheck: int = 1900
    midrc: int = 1500
    msp_override_channels_mask: int = 0
    msp_override_failsafe: bool = False
    rc_channel_count: int = 16                    # SBUS
    msp_rc_fresh_ms: Optional[int] = None         # None = 4.5/2025.12 (hold forever); 300 = 2026.6
    ap_hover_throttle: Optional[int] = 1275       # default of 2025.12.1/2026.6.2 (pg/autopilot_multirotor.c);
                                                  # None = a build without GPS Rescue (MSP_GPS_RESCUE → error)
    aux_lines: List[Sequence[int]] = field(default_factory=lambda: list(AUTHOR_AUX_LINES))
    active_box_ids: List[int] = field(default_factory=lambda: list(DEFAULT_ACTIVE_BOX_IDS))
    features: int = (1 << 3) | (1 << 7) | (1 << 18) | (1 << 22) | (1 << 28)  # RX_SERIAL GPS OSD AIRMODE ANTI_GRAVITY
    serial_ports: List[M.SerialPortConfig] = field(default_factory=lambda: [
        # the author's dump (2025.12): USB VCP MSP, UART1 MSP, UART2 RX_SERIAL, UART3 MSP|VTX_MSP,
        # UART4 free, UART5 GPS, UART6 free. Baud indices: 5 = 115200, 4 = 57600.
        M.SerialPortConfig(20, 1, 5, 4, 0, 5), M.SerialPortConfig(0, 1, 5, 4, 0, 5),
        M.SerialPortConfig(1, 64, 5, 4, 0, 5), M.SerialPortConfig(2, 131073, 5, 4, 0, 5),
        M.SerialPortConfig(3, 0, 5, 4, 0, 5), M.SerialPortConfig(4, 2, 5, 4, 0, 5),
        M.SerialPortConfig(5, 0, 5, 4, 0, 5),
    ])


    @classmethod
    def for_firmware(cls, firmware: str = "2025.12") -> "SimConfig":
        """The author's board on a given firmware line: "2025.12" (2025.12.1, API 1.47) or "2026.6" (2026.6.2, API 1.48)."""
        if firmware == "2025.12":
            return cls()
        if firmware == "2026.6":
            return cls(api_version=(1, 48), fc_version=(26, 6, 2), fc_version_text="2026.6.2", msp_rc_fresh_ms=300)
        raise ValueError(f"unknown firmware line {firmware!r}: expected 2025.12 or 2026.6")


class FlightControllerSim:
    """
    The flight controller at one end of a LoopbackTransport. service() reads incoming bytes and replies;
    tick(dt) advances telemetry; receiver — transmitter channels (receiver order, µs).
    """

    def __init__(self, transport: Transport, config: Optional[SimConfig] = None):
        self.transport = transport
        self.cfg = config or SimConfig()
        self.decoder = MspDecoder()
        self.rcmap = M.rcmap_from_string(self.cfg.rc_map)
        self.receiver: List[int] = [1500, 1500, 1000, 1500] + [1000] * (self.cfg.rc_channel_count - 4)
        self.msp_frame: List[int] = [0] * M.MAX_SUPPORTED_RC_CHANNEL_COUNT
        self.msp_frames_received = 0
        self.last_msp_channel_count = 0
        self.last_msp_frame_time_s: Optional[float] = None
        self.mode_ranges: List[M.ModeRange] = []
        for slot in self.cfg.aux_lines:
            _, pid, aux, start, end = slot[:5]
            self.mode_ranges.append(M.ModeRange(pid, aux, start, end))
        self.arming_disable_flags = 0
        self.armed = False
        self.arm_events: List[str] = []
        self.attitude = M.Attitude(0.0, 0.0, 0.0)
        self.altitude_m = 0.0
        self.vario_mps = 0.0
        self.battery = SimBattery()
        self.gps = SimGps()
        self.rssi = 900
        self.time_s = 0.0
        self.cycle_time_us = 250
        self.cpu_load = 23
        self.core_temp_c = 41
        self.requests_seen: Dict[int, int] = {}
        self.unknown_commands: List[int] = []
        self.reply_version_override: Optional[int] = None
        self.respond = True              # False — "the flight controller is silent" (timeout test)
        self.apply_validate_and_fix()

    # ------------------------------------------------------------------ configuration
    def apply_validate_and_fix(self) -> None:
        """config.c validateAndFixConfig: clears the MSP OVERRIDE channel bit from the mask; mask 0 → no mode."""
        if not self.cfg.msp_override_channels_mask:
            self.mode_ranges = [mr for mr in self.mode_ranges if mr.permanent_id != M.BOX_MSP_OVERRIDE]
            return
        for mr in self.mode_ranges:
            if mr.permanent_id == M.BOX_MSP_OVERRIDE:
                self.cfg.msp_override_channels_mask &= ~(1 << mr.channel_index)

    def set_mode_range(self, permanent_id: int, aux_index: int, start_us: int, end_us: int) -> None:
        self.mode_ranges = [mr for mr in self.mode_ranges if mr.permanent_id != permanent_id]
        self.mode_ranges.append(M.ModeRange(permanent_id, aux_index, start_us, end_us))
        self.apply_validate_and_fix()

    def mode_range(self, permanent_id: int) -> Optional[M.ModeRange]:
        for mr in self.mode_ranges:
            if mr.permanent_id == permanent_id and mr.is_configured:
                return mr
        return None

    # ------------------------------------------------------------------ RC
    def set_receiver(self, **channels: int) -> None:
        """set_receiver(roll=1500, throttle=1000, aux4=1000) — transmitter values in µs."""
        cm_letters = self.cfg.rc_map.upper()
        for name, value in channels.items():
            name = name.lower()
            if name in ("roll", "pitch", "throttle", "yaw"):
                idx = cm_letters.index({"roll": "A", "pitch": "E", "throttle": "T", "yaw": "R"}[name])
            elif name.startswith("aux"):
                idx = 4 + int(name[3:]) - 1
            else:
                raise ValueError(name)
            while idx >= len(self.receiver):
                self.receiver.append(1000)
            self.receiver[idx] = int(value)

    def set_override_switch(self, on: bool) -> None:
        """The pilot flips the MSP OVERRIDE switch (the channel from the mode range of box 50)."""
        mr = self.mode_range(M.BOX_MSP_OVERRIDE)
        if mr is None:
            raise RuntimeError("the MSP OVERRIDE mode is not assigned (a mask and an aux line with permanentId 50 are required)")
        self.set_receiver(**{f"aux{mr.aux_channel_index + 1}": mr.end_us - 100 if on else mr.start_us - 200})

    def box_active_by_receiver(self, permanent_id: int) -> bool:
        """The mode is active if the value of the RECEIVER CHANNEL (not MSP) falls into the range — as for ARM/OVERRIDE."""
        for mr in self.mode_ranges:
            if mr.permanent_id == permanent_id and mr.is_configured:
                idx = mr.channel_index
                raw = self.receiver[idx] if idx < len(self.receiver) else 1000
                if mr.contains(raw):
                    return True
        return False

    def box_active(self, permanent_id: int) -> bool:
        """Box activity by the final rcData (after the MSP override) — like IS_RC_MODE_ACTIVE in the flight controller."""
        rc = self.rc_data()
        for mr in self.mode_ranges:
            if mr.permanent_id == permanent_id and mr.is_configured:
                idx = mr.channel_index
                if idx < len(rc) and mr.contains(rc[idx]):
                    return True
        return False

    @property
    def override_active(self) -> bool:
        # rc_modes: mode activity is computed from rcData, but the switch channel is not in the mask
        # (validateAndFixConfig), so it is equivalent to the receiver value.
        return bool(self.cfg.msp_override_channels_mask) and self.box_active_by_receiver(M.BOX_MSP_OVERRIDE)

    def msp_channel_fresh(self, chan: int) -> bool:
        """2026.6 rxMspIsRcChannelFresh; always True on 4.5/2025.12 (no freshness check there)."""
        if self.cfg.msp_rc_fresh_ms is None:
            return True
        if self.last_msp_frame_time_s is None or chan >= self.last_msp_channel_count:
            return False
        return (self.time_s - self.last_msp_frame_time_s) * 1000.0 <= self.cfg.msp_rc_fresh_ms

    def raw_sample(self, chan: int) -> int:
        """rxMspOverrideReadRawRc: receiver channel chan → µs after the MSP override."""
        rx_sample = self.receiver[chan] if chan < len(self.receiver) else 1000
        if self.cfg.msp_override_channels_mask and self.override_active \
                and (self.cfg.msp_override_channels_mask >> chan) & 1 and self.msp_channel_fresh(chan):
            return max(self.cfg.rx_min_usec, min(self.cfg.rx_max_usec, self.msp_frame[chan]))
        return rx_sample

    def rc_data(self) -> List[int]:
        """rcData in the order ROLL, PITCH, YAW, THROTTLE, AUX1… (rcmap applies to the first 8)."""
        out = []
        n = max(len(self.receiver), 8)
        for alias in range(n):
            raw = self.rcmap[alias] if alias < len(self.rcmap) else alias
            out.append(self.raw_sample(raw))
        return out

    # ------------------------------------------------------------------ arming
    def update_arming(self) -> None:
        arm_range = self.mode_range(M.BOX_ARM)
        want = self.box_active(M.BOX_ARM) if arm_range is not None else False
        if want and not self.armed:
            if self.arming_disable_flags:
                self.arm_events.append("ARM_REFUSED")
            else:
                self.armed = True
                self.arm_events.append("ARMED")
        elif not want and self.armed:
            self.armed = False
            self.arm_events.append("DISARMED")

    # ------------------------------------------------------------------ telemetry/physics
    def tick(self, dt: float) -> None:
        self.time_s += dt
        self.battery.mah_drawn += int(self.battery.amperage_a * dt / 3.6)
        self.update_arming()

    def update_from_drone(self, drone) -> None:
        """
        Link with simulator.Drone (angles = roll, pitch, yaw in rad; pos[2] = altitude, m;
        vel[2] = vertical speed). Not verified with the Drone.update() physics, getters only.
        """
        import math
        angles = getattr(drone, "angles", None)
        if angles is not None and len(angles) >= 3:
            self.attitude = M.Attitude(math.degrees(float(angles[0])), math.degrees(float(angles[1])),
                                       math.degrees(float(angles[2])) % 360.0)
        pos = getattr(drone, "pos", None)
        if pos is not None and len(pos) >= 3:
            self.altitude_m = float(pos[2])
        vel = getattr(drone, "vel", None)
        if vel is not None and len(vel) >= 3:
            self.vario_mps = float(vel[2])

    # ------------------------------------------------------------------ MSP servicing
    def service(self, max_bytes: int = 4096) -> int:
        """Read incoming bytes and reply. Returns the number of frames processed."""
        data = self.transport.read(max_bytes)
        if not data:
            return 0
        frames = self.decoder.feed(data)
        for frame in frames:
            if frame.direction != DIR_REQUEST:
                continue
            self.requests_seen[frame.cmd] = self.requests_seen.get(frame.cmd, 0) + 1
            payload, ok = self.handle(frame.cmd, frame.payload)
            if self.respond:
                self.transport.write(self._reply(frame, payload, ok))
        return len(frames)

    def _reply(self, request: MspFrame, payload: bytes, ok: bool) -> bytes:
        direction = DIR_RESPONSE if ok else DIR_ERROR
        version = self.reply_version_override or request.version
        if version == MSP_V2_NATIVE:
            return encode_v2(request.cmd, payload, direction, request.flags)
        if version == MSP_V2_OVER_V1:
            return encode_v2_over_v1(request.cmd, payload, direction, request.flags)
        return encode_v1(request.cmd, payload, direction, allow_jumbo=True)

    def handle(self, cmd: int, payload: bytes):
        """→ (reply payload, ok). ok=False → a '!' frame as MSP_RESULT_ERROR."""
        cfg = self.cfg
        if cmd == M.MSP_API_VERSION:
            return bytes((0, cfg.api_version[0], cfg.api_version[1])), True
        if cmd == M.MSP_FC_VARIANT:
            return b"BTFL", True
        if cmd == M.MSP_FC_VERSION:
            out = bytes(cfg.fc_version)
            if cfg.fc_version_text:
                s = cfg.fc_version_text.encode()
                out += bytes((len(s),)) + s
            return out, True
        if cmd == M.MSP_BOARD_INFO:
            out = cfg.board_identifier.encode()[:4].ljust(4, b"\x00") + struct.pack("<H", 0) + bytes((2, 1))
            for s in (cfg.target_name, cfg.board_name, cfg.manufacturer_id):
                b = s.encode()
                out += bytes((len(b),)) + b
            out += bytes(32) + bytes((3,)) + bytes((0,)) + struct.pack("<H", 8000) + struct.pack("<I", 0) + bytes((2, 1))
            return out, True
        if cmd == M.MSP_NAME:
            return cfg.craft_name.encode(), True
        if cmd == M.MSP_FEATURE_CONFIG:
            return struct.pack("<I", cfg.features), True
        if cmd == M.MSP_RX_CONFIG:
            return M.encode_rx_config(M.RxConfig(2, cfg.maxcheck, cfg.midrc, cfg.mincheck,
                                                 cfg.rx_min_usec, cfg.rx_max_usec)) + bytes(26), True
        if cmd == M.MSP_RX_MAP:
            return bytes(self.rcmap), True
        if cmd == M.MSP_MODE_RANGES:
            out = b""
            slots = list(self.mode_ranges)[:20]
            for mr in slots:
                s, e = M.encode_mode_range_steps(mr.start_us, mr.end_us)
                out += bytes((mr.permanent_id, mr.aux_channel_index, s, e))
            out += bytes((0, 0, 0, 0)) * (20 - len(slots))
            return out, True
        if cmd in (M.MSP_BOXIDS, M.MSP_BOXNAMES):
            page = payload[0] if payload else 0
            ids = cfg.active_box_ids[page * 32:(page + 1) * 32]
            if cmd == M.MSP_BOXIDS:
                return bytes(ids), True
            return "".join(M.BOX_NAMES_BY_PERMANENT_ID.get(i, f"ID{i}") + ";" for i in ids).encode(), True
        if cmd in (M.MSP_STATUS, M.MSP_STATUS_EX):
            return self._status_payload(cmd == M.MSP_STATUS_EX), True
        if cmd == M.MSP_ATTITUDE:
            return M.encode_attitude(self.attitude.roll_deg, self.attitude.pitch_deg, self.attitude.yaw_deg), True
        if cmd == M.MSP_ALTITUDE:
            return M.encode_altitude(self.altitude_m, self.vario_mps), True
        if cmd == M.MSP_ANALOG:
            b = self.battery
            return M.encode_analog(b.voltage_v if b.present else 0.0, b.mah_drawn, self.rssi, b.amperage_a), True
        if cmd == M.MSP_BATTERY_STATE:
            b = self.battery
            return M.encode_battery_state(b.cell_count if b.present else 0, b.capacity_mah,
                                          b.voltage_v if b.present else 0.0, b.mah_drawn, b.amperage_a, b.state), True
        if cmd == M.MSP_RAW_GPS:
            g = self.gps
            return M.encode_raw_gps(g.fix, g.num_sat, g.lat_deg, g.lon_deg, g.alt_m, g.ground_speed_mps,
                                    g.ground_course_deg, g.pdop), True
        if cmd == M.MSP_RC:
            return M.encode_rc_channels(self.rc_data()[:cfg.rc_channel_count]), True
        if cmd == M.MSP_GPS_RESCUE:
            if cfg.ap_hover_throttle is None:
                self.unknown_commands.append(cmd)
                return b"", False
            return M.encode_gps_rescue(cfg.ap_hover_throttle), True
        if cmd == M.MSP_SET_RAW_RC:
            count = len(payload) // 2
            if count > M.MAX_SUPPORTED_RC_CHANNEL_COUNT:
                return b"", False
            values = struct.unpack_from(f"<{count}H", payload, 0) if count else ()
            for i in range(M.MAX_SUPPORTED_RC_CHANNEL_COUNT):
                self.msp_frame[i] = values[i] if i < count else 0
            self.msp_frames_received += 1
            self.last_msp_channel_count = count
            self.last_msp_frame_time_s = self.time_s
            self.update_arming()
            return b"", True
        if cmd == M.MSP_SET_ARMING_DISABLED:
            command = payload[0] if payload else 0
            if command:
                self.arming_disable_flags |= 1 << M.ARMING_DISABLED_MSP_BIT
                if self.armed:
                    self.armed = False
                    self.arm_events.append("DISARMED_BY_MSP")
            else:
                self.arming_disable_flags &= ~(1 << M.ARMING_DISABLED_MSP_BIT)
            return b"", True
        if cmd == M.MSP2_COMMON_SERIAL_CONFIG:
            return M.encode_serial_config_v2(cfg.serial_ports), True
        if cmd == M.MSP_UID:
            return struct.pack("<III", 0x0035001A, 0x3034510B, 0x33363232), True
        self.unknown_commands.append(cmd)
        return b"", False

    def _status_payload(self, extended: bool) -> bytes:
        flags = 0
        for idx, pid in enumerate(self.cfg.active_box_ids):
            active = self.armed if pid == M.BOX_ARM else self.box_active(pid)
            if active:
                flags |= 1 << idx
        sensors = 0b100001 | (0b1000 if self.gps.fix or True else 0) | 0b10   # ACC, GYRO, GPS, BARO
        out = struct.pack("<HHHIB", self.cycle_time_us, 0, sensors, flags & 0xFFFFFFFF, 0)
        out += struct.pack("<H", self.cpu_load)
        if extended:
            out += bytes((4, 0))
        else:
            out += struct.pack("<H", 0)
        extra = (flags >> 32).to_bytes(2, "little")
        out += bytes((len(extra),)) + extra
        api_148 = tuple(self.cfg.api_version) >= (1, 48)
        out += bytes((30 if api_148 else 29,)) + struct.pack("<I", self.arming_disable_flags)
        out += bytes((0,))
        out += struct.pack("<H", self.core_temp_c)
        out += bytes((4,))
        if api_148:
            out += bytes((1, 0))                   # 1.48: BATTERY_PROFILE_COUNT, current battery profile
        return out
