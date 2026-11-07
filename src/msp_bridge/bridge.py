"""
MspBridge — ties together the transport, codec, telemetry and override control.

Synchronous, no threads: call run_cycle(now) in your own loop (≥ 100 Hz for 50 Hz
control and telemetry polling) or run_for(seconds) for real time. Time
is injected (clock), so everything is tested on a virtual transport with a fake clock.

Data flow:
  handshake()  → flight controller identification, MSP_BOXIDS (paged), MSP_MODE_RANGES, MSP_RX_MAP,
                 MSP_RX_CONFIG, features, serial ports; the check "this is Betaflight, API ≥ 1.46".
  run_cycle()  → pump() reads bytes and dispatches replies; poll_telemetry() sends requests on
                 a schedule; control_tick() sends MSP_SET_RAW_RC from RcOverride.
  snapshot     → TelemetrySnapshot in SI units; battery_payload() → BatteryStatusPayload (the project's protocol v2,
                 CMD_BATTERY_STATUS); sensor_data() → a dict for MobileNode/fail-safe.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from communication_real_world.payloads import BatteryStatusPayload
from msp_bridge import messages as M
from msp_bridge.codec import (DIR_REQUEST, MSP_V1, MSP_V2_NATIVE, MspDecoder, MspFrame, encode_v1,
                              encode_v2)
from msp_bridge.control import ArmGuard, OverrideConfig, RcOverride
from msp_bridge.transport import Transport, TransportError


class MspTimeout(TimeoutError):
    """The flight controller did not reply within the allotted time."""


class MspError(RuntimeError):
    """The flight controller replied with an error frame ('!') or the reply could not be parsed."""


class LinkLost(IOError):
    """The transport is broken (TransportError on write/read)."""


@dataclass
class TelemetrySnapshot:
    time: float = 0.0
    api: Optional[M.ApiVersion] = None
    variant: Optional[str] = None
    fc_version: Optional[M.FcVersion] = None
    board: Optional[M.BoardInfo] = None
    craft_name: Optional[str] = None
    box_ids: List[int] = field(default_factory=list)
    mode_ranges: List[M.ModeRange] = field(default_factory=list)
    rcmap: Optional[tuple] = None
    rx_config: Optional[M.RxConfig] = None
    features: List[str] = field(default_factory=list)
    serial_ports: List[M.SerialPortConfig] = field(default_factory=list)
    status: Optional[M.FcStatus] = None
    attitude: Optional[M.Attitude] = None
    altitude: Optional[M.Altitude] = None
    analog: Optional[M.Analog] = None
    battery: Optional[M.BatteryState] = None
    gps: Optional[M.RawGps] = None
    rc: Optional[M.RcChannels] = None
    hover_throttle_us: Optional[int] = None    # `ap_hover_throttle` from MSP_GPS_RESCUE (None: not answered)
    updated: Dict[int, float] = field(default_factory=dict)      # cmd → time of the last reply

    # --- derived ---
    @property
    def armed(self) -> Optional[bool]:
        if self.status is None or not self.box_ids:
            return None
        return self.status.armed(self.box_ids)

    @property
    def active_modes(self) -> List[str]:
        if self.status is None or not self.box_ids:
            return []
        return self.status.active_box_names(self.box_ids)

    @property
    def msp_override_active(self) -> Optional[bool]:
        if self.status is None or not self.box_ids:
            return None
        return self.status.is_box_active(self.box_ids, M.BOX_MSP_OVERRIDE)

    @property
    def pack_voltage_v(self) -> Optional[float]:
        if self.battery is not None and self.battery.present:
            return self.battery.voltage_v
        if self.analog is not None and self.analog.voltage_v > 0:
            return self.analog.voltage_v
        return None

    @property
    def cell_count(self) -> Optional[int]:
        return self.battery.cell_count if self.battery is not None and self.battery.cell_count > 0 else None

    def age(self, cmd: int, now: float) -> Optional[float]:
        t = self.updated.get(cmd)
        return None if t is None else now - t


# Betaflight serves at most ONE MSP command per port per run of the SERIAL task (msp/msp_serial.c
# mspProcessPacket: "process one command at a time so as not to block"), and that task runs at
# serial_update_rate_hz = 100 Hz by default (io/serial.c, fc/tasks.c; 2025.12.1 and 2026.6.2). So one MSP
# port handles ≤ 100 commands/s; anything above that waits in the UART buffer and delays MSP_SET_RAW_RC.
MSP_COMMANDS_PER_SECOND_PER_PORT = 100.0

# Telemetry polling: 44 requests/s + MSP_SET_RAW_RC at 50 Hz = 94 commands/s, inside the budget above.
# (Until 06.11.2026 it was 59 requests/s → 109 commands/s with override, i.e. over the budget.)
DEFAULT_SCHEDULE_HZ: Dict[int, float] = {
    M.MSP_STATUS: 10.0,
    M.MSP_ATTITUDE: 10.0,
    M.MSP_ALTITUDE: 5.0,
    M.MSP_ANALOG: 2.0,
    M.MSP_BATTERY_STATE: 2.0,
    M.MSP_RAW_GPS: 5.0,
    M.MSP_RC: 10.0,
}


class MspBridge:
    def __init__(self, transport: Transport, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, request_timeout_s: float = 0.25,
                 retries: int = 2, link_timeout_s: float = 1.0, profile=None,
                 schedule_hz: Optional[Dict[int, float]] = None, prefer_v2: bool = False):
        self.transport = transport
        self.clock = clock
        self.sleep = sleep
        self.request_timeout_s = request_timeout_s
        self.retries = retries
        self.link_timeout_s = link_timeout_s
        self.profile = profile
        self.prefer_v2 = prefer_v2
        self.decoder = MspDecoder(partial_timeout_s=request_timeout_s)
        self.snapshot = TelemetrySnapshot()
        self.schedule_hz = dict(DEFAULT_SCHEDULE_HZ if schedule_hz is None else schedule_hz)
        self._next_poll: Dict[int, float] = {}
        self._pending: Dict[int, float] = {}          # cmd → send time (waiting for a reply)
        self.override: Optional[RcOverride] = None
        self.last_rx_time: Optional[float] = None
        self.link_ok = False
        self.events: List[str] = []
        # Called while waiting for a reply inside request(): in tests — to serve the flight controller simulator
        # and advance the fake clock; not needed in real time (pump blocks on read).
        self.idle_hook: Optional[Callable[[], None]] = None
        self.stats = {"tx_frames": 0, "rx_frames": 0, "timeouts": 0, "errors": 0,
                      "rc_frames": 0, "unsolicited": 0, "link_lost": 0}
        self.last_raw: Dict[int, bytes] = {}
        self.rx_counts: Dict[int, int] = {}            # cmd → number of decoded replies (telemetry rate check)

    # ------------------------------------------------------------------ low level
    def _now(self, now: Optional[float]) -> float:
        return self.clock() if now is None else float(now)

    def send(self, cmd: int, payload: bytes = b'', version: Optional[int] = None) -> None:
        if version is None:
            version = MSP_V2_NATIVE if (self.prefer_v2 or cmd > 254) else MSP_V1
        data = encode_v2(cmd, payload) if version == MSP_V2_NATIVE else encode_v1(cmd, payload)
        try:
            self.transport.write(data)
        except TransportError as exc:
            self._link_lost(str(exc))
            raise LinkLost(str(exc)) from exc
        self.stats["tx_frames"] += 1

    def _link_lost(self, why: str) -> None:
        self.stats["link_lost"] += 1
        self.link_ok = False
        self.events.append(f"LINK_LOST: {why}")
        if self.override is not None and self.override.is_streaming:
            self.override.stop(self._now(None), f"transport broken: {why}")

    def pump(self, now: Optional[float] = None, timeout: float = 0.0) -> List[MspFrame]:
        """Read everything available, parse it, dispatch the replies. Returns the received frames."""
        now = self._now(now)
        try:
            data = self.transport.read(4096, timeout)
        except TransportError as exc:
            self._link_lost(str(exc))
            raise LinkLost(str(exc)) from exc
        frames = self.decoder.feed(data, now=now)
        for frame in frames:
            if frame.direction == DIR_REQUEST:
                continue                              # nobody asks us questions
            self.stats["rx_frames"] += 1
            self.last_rx_time = now
            self.link_ok = True
            if frame.cmd in self._pending:
                del self._pending[frame.cmd]
            else:
                self.stats["unsolicited"] += 1
            if frame.is_error:
                self.stats["errors"] += 1
                self.events.append(f"MSP error reply cmd={frame.cmd}")
                continue
            self._dispatch(frame, now)
        # expired requests
        for cmd, sent in list(self._pending.items()):
            if now - sent > self.request_timeout_s:
                del self._pending[cmd]
                self.stats["timeouts"] += 1
        if self.last_rx_time is not None and now - self.last_rx_time > self.link_timeout_s and self.link_ok:
            self.link_ok = False
            self.events.append(f"LINK_SILENT: no replies for > {self.link_timeout_s:g} s")
        return frames

    def request(self, cmd: int, payload: bytes = b'', timeout: Optional[float] = None,
                retries: Optional[int] = None, version: Optional[int] = None) -> MspFrame:
        """Synchronous request-reply. MspTimeout after retries repeats; MspError on a '!' frame."""
        timeout = self.request_timeout_s if timeout is None else timeout
        retries = self.retries if retries is None else retries
        last_exc: Optional[Exception] = None
        for attempt in range(retries + 1):
            self.send(cmd, payload, version)
            sent = self._now(None)
            self._pending[cmd] = sent
            deadline = sent + timeout
            while True:
                now = self._now(None)
                remaining = deadline - now
                if remaining <= 0:
                    break
                frames = self.pump(now, timeout=0.0 if self.idle_hook is not None else min(remaining, 0.02))
                for frame in frames:
                    if frame.cmd == cmd and frame.is_response:
                        if frame.is_error:
                            raise MspError(f"the flight controller rejected the command {M.MESSAGE_NAMES.get(cmd, cmd)}")
                        return frame
                if self.idle_hook is not None:
                    self.idle_hook()
            self.stats["timeouts"] += 1
            last_exc = MspTimeout(f"no reply to {M.MESSAGE_NAMES.get(cmd, cmd)} within {timeout:g} s "
                                  f"(attempt {attempt + 1}/{retries + 1})")
        self._pending.pop(cmd, None)
        assert last_exc is not None
        raise last_exc

    # ------------------------------------------------------------------ parsing replies
    def _dispatch(self, frame: MspFrame, now: float) -> None:
        s = self.snapshot
        cmd, p = frame.cmd, frame.payload
        self.last_raw[cmd] = p
        try:
            if cmd == M.MSP_API_VERSION:
                s.api = M.decode_api_version(p)
            elif cmd == M.MSP_FC_VARIANT:
                s.variant = M.decode_fc_variant(p)
            elif cmd == M.MSP_FC_VERSION:
                s.fc_version = M.decode_fc_version(p)
            elif cmd == M.MSP_BOARD_INFO:
                s.board = M.decode_board_info(p)
            elif cmd == M.MSP_NAME:
                s.craft_name = M.decode_name(p)
            elif cmd == M.MSP_MODE_RANGES:
                s.mode_ranges = M.decode_mode_ranges(p)
            elif cmd == M.MSP_RX_MAP:
                s.rcmap = M.decode_rx_map(p)
            elif cmd == M.MSP_RX_CONFIG:
                s.rx_config = M.decode_rx_config(p)
            elif cmd == M.MSP_FEATURE_CONFIG:
                s.features = M.decode_feature_config(p)
            elif cmd == M.MSP2_COMMON_SERIAL_CONFIG:
                s.serial_ports = M.decode_serial_config_v2(p)
            elif cmd in (M.MSP_STATUS, M.MSP_STATUS_EX):
                s.status = M.decode_status(p, extended=(cmd == M.MSP_STATUS_EX))
            elif cmd == M.MSP_ATTITUDE:
                s.attitude = M.decode_attitude(p)
            elif cmd == M.MSP_ALTITUDE:
                s.altitude = M.decode_altitude(p)
            elif cmd == M.MSP_ANALOG:
                s.analog = M.decode_analog(p)
            elif cmd == M.MSP_BATTERY_STATE:
                s.battery = M.decode_battery_state(p)
            elif cmd == M.MSP_RAW_GPS:
                s.gps = M.decode_raw_gps(p)
            elif cmd == M.MSP_RC:
                s.rc = M.decode_rc(p)
            elif cmd == M.MSP_GPS_RESCUE:
                s.hover_throttle_us = M.decode_gps_rescue_hover_throttle(p)
            elif cmd == M.MSP_SET_RAW_RC:
                self.stats["rc_frames"] += 1          # acknowledgement (empty reply)
        except M.MspDecodeError as exc:
            self.stats["errors"] += 1
            self.events.append(f"decode cmd={cmd}: {exc}")
            return
        s.updated[cmd] = now
        s.time = now
        self.rx_counts[cmd] = self.rx_counts.get(cmd, 0) + 1

    # ------------------------------------------------------------------ handshake
    def handshake(self, require_betaflight: bool = True) -> TelemetrySnapshot:
        self.request(M.MSP_API_VERSION)
        self.request(M.MSP_FC_VARIANT)
        if require_betaflight and self.snapshot.variant != "BTFL":
            raise MspError(f"expected Betaflight (BTFL), the flight controller reports {self.snapshot.variant!r}")
        self.request(M.MSP_FC_VERSION)
        self.request(M.MSP_BOARD_INFO)
        for cmd in (M.MSP_NAME, M.MSP_FEATURE_CONFIG, M.MSP_RX_MAP, M.MSP_RX_CONFIG, M.MSP_MODE_RANGES):
            try:
                self.request(cmd)
            except MspError:
                self.events.append(f"handshake: {M.MESSAGE_NAMES.get(cmd, cmd)} is not supported")
        try:
            self.request(M.MSP2_COMMON_SERIAL_CONFIG, version=MSP_V2_NATIVE)
        except (MspError, MspTimeout):
            self.events.append("handshake: MSP2_COMMON_SERIAL_CONFIG unavailable")
        # ap_hover_throttle: the neutral-frame throttle when the profile says so (author's decision 07.11.2026)
        try:
            self.request(M.MSP_GPS_RESCUE)
        except (MspError, MspTimeout):
            self.events.append("handshake: MSP_GPS_RESCUE unavailable — ap_hover_throttle unknown (build without GPS Rescue?)")
        # BOXIDS paged (msp_box.c: 32 per page)
        ids: List[int] = []
        for page in range(8):
            frame = self.request(M.MSP_BOXIDS, M.encode_box_page_request(page))
            chunk = M.decode_box_ids(frame.payload)
            ids.extend(chunk)
            if len(chunk) < 32:
                break
        self.snapshot.box_ids = ids
        api = self.snapshot.api
        if api is not None and not api.at_least(1, 46):
            self.events.append(f"API {api.text} < 1.46: the MSP_STATUS/RAW_GPS formats were verified only for 1.46/1.47")
        return self.snapshot

    # ------------------------------------------------------------------ telemetry
    def poll_telemetry(self, now: Optional[float] = None) -> List[int]:
        """Send the requests whose period has expired (does not wait for replies — pump will dispatch them)."""
        now = self._now(now)
        sent: List[int] = []
        for cmd, hz in self.schedule_hz.items():
            if hz <= 0:
                continue
            due = self._next_poll.get(cmd, now)
            if now >= due:
                if cmd in self._pending:
                    continue                           # the previous request is still in flight
                self.send(cmd)
                self._pending[cmd] = now
                self._next_poll[cmd] = now + 1.0 / hz
                sent.append(cmd)
        return sent

    def override_config(self, **overrides) -> OverrideConfig:
        """OverrideConfig from the profile, with the flight controller's ap_hover_throttle read at handshake."""
        return OverrideConfig.from_profile(self.profile, hover_throttle_us=self.snapshot.hover_throttle_us, **overrides)

    def planned_command_rate_hz(self, override_rate_hz: Optional[float] = None) -> float:
        """MSP commands per second this bridge will send: the telemetry schedule plus MSP_SET_RAW_RC."""
        rate = sum(hz for hz in self.schedule_hz.values() if hz > 0)
        if override_rate_hz is None and self.override is not None:
            override_rate_hz = self.override.config.rate_hz
        return rate + (override_rate_hz or 0.0)

    # ------------------------------------------------------------------ control
    def attach_override(self, config: OverrideConfig, guard: Optional[ArmGuard] = None,
                        verify: bool = True) -> RcOverride:
        """
        Create an override controller with ARM protection based on the handshake data (mode ranges).
        verify=True — refuse on problems from verify_override_setup() (except warnings).
        """
        if guard is None:
            guard = ArmGuard(self.snapshot.mode_ranges, config.arm_channel_indices)
        if verify:
            problems = [p for p in self.verify_override_setup(config, guard) if p.startswith("ERROR")]
            if problems:
                raise MspError("override is unsafe: " + "; ".join(problems))
        self.override = RcOverride(config, guard, self.clock)
        return self.override

    def verify_override_setup(self, config: OverrideConfig, guard: Optional[ArmGuard] = None) -> List[str]:
        """List of "ERROR: …" / "WARNING: …" / "INFO: …" strings from the handshake data (empty = everything consistent)."""
        s = self.snapshot
        out: List[str] = []
        guard = guard or ArmGuard(s.mode_ranges, config.arm_channel_indices)
        try:
            guard.check_mask(config.mask)
        except Exception as exc:
            out.append(f"ERROR: {exc}")
        if s.mode_ranges and not guard.arm_on_switch:
            out.append("ERROR: ARM is not assigned to a transmitter channel (aux … 0 …) — the guide requires a physical ARM")
        if s.mode_ranges and guard.override_channel is None:
            out.append("WARNING: the MSP OVERRIDE mode (permanentId 50) is not assigned — override will not turn on; "
                       "first set msp_override_channels_mask, save, then an aux line with 50")
        if s.rcmap is not None and tuple(s.rcmap[:8]) != tuple(config.channel_map.rcmap):
            out.append(f"ERROR: the flight controller map {M.rcmap_to_string(s.rcmap)} ≠ the bridge map "
                       f"{config.channel_map.map_string} — the channel order of the frame will not match")
        if s.rx_config is not None:
            if (s.rx_config.rx_min_usec, s.rx_config.rx_max_usec) != (config.rx_min_usec, config.rx_max_usec):
                out.append(f"WARNING: the flight controller rx_min/max_usec {s.rx_config.rx_min_usec}/{s.rx_config.rx_max_usec} "
                           f"≠ configuration {config.rx_min_usec}/{config.rx_max_usec}")
        if "RX_MSP" in s.features:
            out.append("ERROR: the RX_MSP feature is enabled (MSP as the only receiver) — bench use only, "
                       "in flight MSP OVERRIDE with a real receiver is required")
        if s.api is not None and s.api.at_least(1, 48):
            if s.api.at_least(1, 49):
                out.append("WARNING: API ≥ 1.49 (Betaflight 2026.12+): serial ports are configured per feature and "
                           "the message formats of this version were not verified")
            else:
                out.append("INFO: API 1.48 (Betaflight 2026.6): the overridden channels return to the transmitter "
                           "300 ms after MSP frames stop (rx/msp.c RX_MSP_RC_FRAME_FRESH_MS); the replies the bridge "
                           "reads were compared with the 2026.6.2 sources (compatible: MSP_STATUS_EX gained 2 trailing "
                           "bytes, ARMING_DISABLED_AUTOPILOT took bit 28)")
        return out

    def control_tick(self, now: Optional[float] = None) -> Optional[List[int]]:
        """Send a SET_RAW_RC frame if the controller says it is time. Returns the frame or None."""
        if self.override is None or not self.override.is_streaming:
            return None
        now = self._now(now)
        frame = self.override.next_frame(now)
        if frame is None:
            return None
        self.send(M.MSP_SET_RAW_RC, M.encode_set_raw_rc(frame), MSP_V1)
        self._pending[M.MSP_SET_RAW_RC] = now        # the flight controller acknowledges with an empty reply
        return frame

    def run_cycle(self, now: Optional[float] = None) -> TelemetrySnapshot:
        now = self._now(now)
        self.pump(now)
        self.poll_telemetry(now)
        self.control_tick(now)
        return self.snapshot

    def run_for(self, seconds: float, cycle_hz: float = 200.0, on_cycle: Optional[Callable[["MspBridge"], None]] = None) -> None:
        """Real time: a loop with period 1/cycle_hz (≥ 2× the control rate)."""
        period = 1.0 / cycle_hz
        end = self.clock() + seconds
        while True:
            now = self.clock()
            if now >= end:
                break
            self.run_cycle(now)
            if on_cycle is not None:
                on_cycle(self)
            self.sleep(max(0.0, period - (self.clock() - now)))

    # ------------------------------------------------------------------ safety (bench)
    def bench_inhibit_arming(self, inhibit: bool, force: bool = False) -> None:
        """
        MSP_SET_ARMING_DISABLED: inhibit=True sets ARMING_DISABLED_MSP — the flight controller will NOT let
        you arm, and if it is already armed — it DISARMS (msp.c). Therefore only on a bench without props;
        with a known ARMED state without force — refusal. Lifting the prohibition (False) arms nothing.
        """
        if inhibit and self.snapshot.armed and not force:
            raise MspError("the flight controller is armed: arming prohibition over MSP disarms it — refused (force=True for the bench)")
        self.request(M.MSP_SET_ARMING_DISABLED, M.encode_set_arming_disabled(inhibit))

    # ------------------------------------------------------------------ outputs for the project
    def battery_payload(self) -> Optional[BatteryStatusPayload]:
        """BatteryStatusPayload for CMD_BATTERY_STATUS: voltage and cells from MSP, percentage —
        an estimate from the profile (ESTIMATED flag) or 255 (unknown)."""
        s = self.snapshot
        voltage = s.pack_voltage_v
        if voltage is None:
            return None
        cells = s.cell_count or 0
        flags = 0
        if s.battery is not None:
            if s.battery.state == 1:
                flags |= BatteryStatusPayload.FLAG_LOW
            elif s.battery.state == 2:
                flags |= BatteryStatusPayload.FLAG_CRITICAL
        percent = BatteryStatusPayload.PERCENT_UNKNOWN
        if self.profile is not None and cells:
            est = self.profile.battery.percent_from_pack_voltage(voltage, cells)
            if est is not None:
                percent = int(round(est))
                flags |= BatteryStatusPayload.FLAG_ESTIMATED
        return BatteryStatusPayload(voltage, percent, cells, flags)

    def sensor_data(self, now: Optional[float] = None) -> Dict[str, object]:
        """Dict in the format understood by simulator.MobileNode (the 'battery' key etc.)."""
        s = self.snapshot
        now = self._now(now)
        data: Dict[str, object] = {"link_ok": self.link_ok, "msp_time": s.time}
        if s.pack_voltage_v is not None:
            batt: Dict[str, object] = {"voltage": s.pack_voltage_v}
            if s.cell_count:
                batt["cell_count"] = s.cell_count
                batt["cell_voltage"] = s.pack_voltage_v / s.cell_count
            if s.battery is not None:
                batt["state"] = s.battery.state_name
                batt["mah_drawn"] = s.battery.mah_drawn
                batt["amperage_a"] = s.battery.amperage_a
            data["battery"] = batt
        if s.attitude is not None:
            data["attitude"] = {"roll_rad": s.attitude.roll_rad, "pitch_rad": s.attitude.pitch_rad,
                                "yaw_rad": s.attitude.yaw_rad, "roll_deg": s.attitude.roll_deg,
                                "pitch_deg": s.attitude.pitch_deg, "yaw_deg": s.attitude.yaw_deg}
        if s.altitude is not None:
            data["altitude_m"] = s.altitude.altitude_m
            data["vario_mps"] = s.altitude.vario_mps
        if s.gps is not None:
            data["gps"] = {"fix": s.gps.has_fix, "num_sat": s.gps.num_sat, "lat_deg": s.gps.lat_deg,
                           "lon_deg": s.gps.lon_deg, "alt_m": s.gps.alt_m,
                           "ground_speed_mps": s.gps.ground_speed_mps, "course_deg": s.gps.ground_course_deg}
        if s.status is not None:
            data["armed"] = s.armed
            data["modes"] = s.active_modes
            data["msp_override_active"] = s.msp_override_active
            data["arming_disable_flags"] = s.status.arming_disable_names(s.api)
        if s.rc is not None:
            data["rc"] = {"roll": s.rc.roll, "pitch": s.rc.pitch, "yaw": s.rc.yaw, "throttle": s.rc.throttle,
                          "aux": list(s.rc.aux)}
        if self.override is not None:
            data["override"] = self.override.status()
        return data

    def close(self) -> None:
        if self.override is not None and self.override.is_streaming:
            self.override.stop(reason="bridge.close()")
        self.transport.close()
