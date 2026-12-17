"""
Safety layer for RC channels sent over CRSF: setpoints (tilt, yaw rate, throttle) → 16-channel 0x16 frames.

The same safety scheme as msp_bridge.control (and the same classes: ChannelMap, ArmGuard, SlewLimiter):
  * NEVER arm. ARM channels can never be controlled; in every frame they carry ``disarm_us`` (default 1000 µs,
    outside every ARM range); ArmGuard checks each frame before it leaves. ELRS arms by CH5 (AUX1) when the
    RC frame has no status byte (ExpressLRS lib/tx-crsf/TXModuleEndpoint.cpp), so CH5 is ALWAYS treated as an ARM
    channel in addition to the ones the profile names; a status byte, if used, may never carry the ARMED bit.
  * Tilt and yaw-rate limits are physical (degrees, deg/s) and turned into stick deflection with the FC's own
    rate curve (crsf.rates, ACTUAL rates, ANGLE mode). A held roll/pitch deflection only means a bounded TILT in
    ANGLE mode; in ACRO it means continuous rotation. So by default sticks leave neutral only while the FC
    reports ANGLE mode in CRSF flight-mode telemetry (0x21 'ANGL'), received less than ``telemetry_timeout_s``
    ago. A path without telemetry must say so explicitly (``require_flight_modes=None``).
  * Throttle is not controlled by default (the pilot keeps it). Controlling it requires a hover value, a
    window around it and a fail-safe value (like msp_bridge's failsafe_throttle_us).
  * Rate limiting of every channel (µs/s); a command-source watchdog: no setpoint for ``source_timeout_s`` →
    neutral frame (sticks centered, throttle at its fail-safe value), and the frames keep coming (NEUTRAL_HOLD),
    so a link that holds the last value never holds a manoeuvre.
  * Optional link-quality gate on 0x14 link statistics: uplink LQ below ``min_link_quality`` → neutral.

What happens when the frames STOP (the phone app dies, the cable is pulled) is decided by the device that
receives them (TX module or radio), not here. See docs/research/phone_to_drone_link.md.

Stick convention (Betaflight): higher µs = roll right, pitch forward (nose down), yaw right, more throttle.
Positive setpoints here follow the same directions.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from crsf import protocol as P
from crsf.rates import AUTHOR_RATES, BetaflightRates
from msp_bridge.control import ArmAttemptError, ArmGuard, ChannelMap, OverrideConfigError, SlewLimiter
from msp_bridge.messages import NON_AUX_CHANNEL_COUNT, ModeRange

STICKS = ("roll", "pitch", "yaw", "throttle")
ELRS_ARM_CHANNEL_INDEX = 4            # CH5 = AUX1
DEFAULT_RATE_HZ = 50.0
MIN_RATE_HZ = 25.0

STATE_IDLE = "IDLE"
STATE_ACTIVE = "ACTIVE"
STATE_NEUTRAL = "NEUTRAL"             # streaming neutral frames: source lost or a gate is closed
STATE_STOPPED = "STOPPED"


class CrsfConfigError(OverrideConfigError):
    """Unsafe or contradictory CRSF link configuration."""


@dataclass
class CrsfLinkConfig:
    channel_map: ChannelMap = field(default_factory=ChannelMap)
    controlled: Tuple[str, ...] = ("roll", "pitch", "yaw")
    rate_hz: float = DEFAULT_RATE_HZ
    # physical limits (defaults: simulator.motion_limits.NEO2_NEAR_PERSON, see crsf.gesture_rc.limits_from_motion)
    max_tilt_deg: float = 5.8
    max_yaw_rate_dps: float = 68.1
    rates: BetaflightRates = AUTHOR_RATES
    # throttle (only if "throttle" in controlled)
    hover_throttle_us: Optional[int] = None
    throttle_window_us: int = 100        # throttle may move hover ± this
    failsafe_throttle_us: Optional[int] = None
    idle_throttle_us: int = 1000         # value of an uncontrolled throttle channel
    # channels nobody controls
    neutral_us: int = P.US_MID
    aux_idle_us: int = 1000
    aux_fixed_us: Dict[int, int] = field(default_factory=dict)   # {AUX number (1 = AUX1): µs}, e.g. a mode switch
    # ARM
    arm_channel_indices: Tuple[int, ...] = (ELRS_ARM_CHANNEL_INDEX,)
    arm_ranges: Tuple[ModeRange, ...] = ()
    disarm_us: int = 1000
    status_byte: Optional[int] = None   # None: 22-byte payload (ELRS arms by CH5); int: 23rd byte, never ARMED
    # slew limits, µs/s
    slew_us_per_s: Dict[str, float] = field(default_factory=lambda: {
        "roll": 1000.0, "pitch": 1000.0, "yaw": 1000.0, "throttle": 500.0, "aux": 4000.0})
    neutral_slew_multiplier: float = 2.0
    # watchdog and gates
    source_timeout_s: float = 0.5
    require_flight_modes: Optional[Tuple[str, ...]] = ("ANGL",)
    telemetry_timeout_s: float = 1.0
    min_link_quality: Optional[int] = 70
    link_stats_timeout_s: float = 1.0

    def __post_init__(self):
        self.validate()

    @property
    def period_s(self) -> float:
        return 1.0 / self.rate_hz

    def index(self, name: str) -> int:
        return self.channel_map.index(name)

    @property
    def all_arm_channels(self) -> Tuple[int, ...]:
        idx = set(int(i) for i in self.arm_channel_indices) | {ELRS_ARM_CHANNEL_INDEX}
        idx |= {mr.channel_index for mr in self.arm_ranges if mr.is_configured}
        return tuple(sorted(idx))

    def validate(self) -> None:
        for name in self.controlled:
            if name not in STICKS:
                raise CrsfConfigError(f"only sticks can be controlled ({STICKS}); got {name!r}")
        if len(set(self.controlled)) != len(self.controlled) or not self.controlled:
            raise CrsfConfigError("controlled: a non-empty list without repeats")
        if self.rate_hz < MIN_RATE_HZ:
            raise CrsfConfigError(f"rate_hz must be ≥ {MIN_RATE_HZ:g}")
        if not 0.0 < self.max_tilt_deg <= self.rates.angle_limit_deg:
            raise CrsfConfigError(f"max_tilt_deg must be in (0, angle_limit = {self.rates.angle_limit_deg:g}]")
        if not 0.0 < self.max_yaw_rate_dps <= self.rates.yaw.max_dps:
            raise CrsfConfigError(f"max_yaw_rate_dps must be in (0, {self.rates.yaw.max_dps:g}]")
        for idx in self.all_arm_channels:
            if idx < NON_AUX_CHANNEL_COUNT:
                raise CrsfConfigError(f"channel {idx + 1} is a stick and is declared ARM: refused")
            aux = idx - NON_AUX_CHANNEL_COUNT + 1
            if aux in self.aux_fixed_us:
                raise CrsfConfigError(f"AUX{aux} (channel {idx + 1}) is an ARM channel: it cannot be set")
        guard = self.guard()
        probe = self._probe_frame()
        guard.check_frame(probe)              # disarm/aux values outside every ARM range
        if self.status_byte is not None:
            if not 0 <= int(self.status_byte) <= 0xFF:
                raise CrsfConfigError("status_byte must be one byte")
            if int(self.status_byte) & P.RC_STATUS_ARMED:
                raise CrsfConfigError("status_byte with the ARMED bit is forbidden")
        if "throttle" in self.controlled:
            if self.hover_throttle_us is None or self.failsafe_throttle_us is None:
                raise CrsfConfigError("throttle controlled: set hover_throttle_us and failsafe_throttle_us")
            lo, hi = self.throttle_bounds
            if not P.US_MIN <= lo < hi <= P.US_MAX:
                raise CrsfConfigError("hover ± window must stay inside 988..2012 µs")
            if not lo <= self.failsafe_throttle_us <= self.hover_throttle_us:
                raise CrsfConfigError("failsafe_throttle_us must be in [hover − window, hover]")
        if self.source_timeout_s <= 0:
            raise CrsfConfigError("source_timeout_s must be > 0")
        for aux, us in self.aux_fixed_us.items():
            if not 1 <= int(aux) <= P.CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT:
                raise CrsfConfigError(f"no AUX{aux} in a 16-channel frame")
            if not P.US_MIN <= int(us) <= P.US_MAX:
                raise CrsfConfigError(f"AUX{aux}: {us} µs outside 988..2012")

    @property
    def throttle_bounds(self) -> Tuple[int, int]:
        h = int(self.hover_throttle_us or 0)
        return h - int(self.throttle_window_us), h + int(self.throttle_window_us)

    def guard(self) -> ArmGuard:
        return ArmGuard(mode_ranges=self.arm_ranges, arm_channel_indices=self.all_arm_channels)

    def _probe_frame(self) -> List[int]:
        return CrsfRcController.base_frame(self)


# ----------------------------------------------------------------------------- telemetry gates
@dataclass
class TelemetryState:
    flight_mode: Optional[str] = None
    flight_mode_time: Optional[float] = None
    link: Optional[P.LinkStatistics] = None
    link_time: Optional[float] = None

    def observe(self, frame: P.Frame, now: float) -> None:
        if frame.type == P.FRAMETYPE_FLIGHT_MODE:
            self.flight_mode = P.decode_flight_mode(frame)
            self.flight_mode_time = now
        elif frame.type == P.FRAMETYPE_LINK_STATISTICS and len(frame.payload) >= P.LINK_STATISTICS_PAYLOAD_SIZE:
            self.link = P.LinkStatistics.from_payload(frame.payload)
            self.link_time = now


# ----------------------------------------------------------------------------- controller
@dataclass
class LinkEvent:
    time: float
    kind: str
    detail: str = ""


class CrsfRcController:
    """
    set_setpoint(...) when the command source has a new value; next_frame(now) on every loop tick returns the
    16 channel values (µs) when a frame is due; next_crsf(now) returns the encoded 0x16 frame.
    observe(frame, now) feeds telemetry frames (0x21 flight mode, 0x14 link statistics) to the gates.
    """

    def __init__(self, config: CrsfLinkConfig, clock: Callable[[], float] = time.monotonic):
        self.config = config
        self.guard = config.guard()
        self.clock = clock
        self.telemetry = TelemetryState()
        self.state = STATE_IDLE
        self.events: List[LinkEvent] = []
        self._setpoint: Dict[str, float] = {}
        self._targets = self.base_frame(config)
        self._limiter = SlewLimiter(self._rates())
        self._next_due: Optional[float] = None
        self._last_frame_time: Optional[float] = None
        self._last_source_time: Optional[float] = None
        self._gate_reason: Optional[str] = None
        self.frames_sent = 0
        self.frames_blocked = 0

    # ---------------------------------------------------------------- frame building
    @staticmethod
    def base_frame(cfg: CrsfLinkConfig) -> List[int]:
        """The neutral frame: sticks centered, throttle at fail-safe/idle, AUX fixed or idle, ARM at disarm."""
        cm = cfg.channel_map
        arm = set(cfg.all_arm_channels)
        frame = []
        for i in range(P.CHANNEL_COUNT):
            if i < NON_AUX_CHANNEL_COUNT:
                name = cm.name(i)
                if name == "throttle":
                    if "throttle" in cfg.controlled and cfg.failsafe_throttle_us is not None:
                        frame.append(int(cfg.failsafe_throttle_us))
                    else:
                        frame.append(int(cfg.idle_throttle_us))
                else:
                    frame.append(int(cfg.neutral_us))
            elif i in arm:
                frame.append(int(cfg.disarm_us))
            else:
                aux = i - NON_AUX_CHANNEL_COUNT + 1
                frame.append(int(cfg.aux_fixed_us.get(aux, cfg.aux_idle_us)))
        return frame

    def _rates(self) -> List[float]:
        cm, s = self.config.channel_map, self.config.slew_us_per_s
        out = []
        for i in range(P.CHANNEL_COUNT):
            name = cm.name(i) if i < NON_AUX_CHANNEL_COUNT else "aux"
            out.append(float(s.get(name, s.get("aux", 4000.0))))
        return out

    def _event(self, kind: str, detail: str, now: float) -> None:
        self.events.append(LinkEvent(now, kind, detail))
        if len(self.events) > 500:
            del self.events[:-500]

    def _now(self, now: Optional[float]) -> float:
        return self.clock() if now is None else float(now)

    # ---------------------------------------------------------------- lifecycle
    def start(self, now: Optional[float] = None) -> None:
        now = self._now(now)
        self._targets = self.base_frame(self.config)
        self._limiter.reset(self._targets)
        self._setpoint = {}
        self._next_due = now
        self._last_source_time = None
        self.state = STATE_NEUTRAL
        self._gate_reason = "no setpoint yet"
        self._event("START", f"controlled={','.join(self.config.controlled)}, {self.config.rate_hz:g} Hz, "
                             f"ARM channels {[i + 1 for i in self.config.all_arm_channels]} held at "
                             f"{self.config.disarm_us} µs", now)

    def stop(self, now: Optional[float] = None, reason: str = "") -> None:
        now = self._now(now)
        self.state = STATE_STOPPED
        self._event("STOP", reason, now)

    @property
    def is_streaming(self) -> bool:
        return self.state in (STATE_ACTIVE, STATE_NEUTRAL)

    # ---------------------------------------------------------------- inputs
    def observe(self, frame: P.Frame, now: Optional[float] = None) -> None:
        self.telemetry.observe(frame, self._now(now))

    def set_setpoint(self, roll_deg: float = 0.0, pitch_deg: float = 0.0, yaw_rate_dps: float = 0.0,
                     throttle: Optional[float] = None, now: Optional[float] = None) -> Dict[str, float]:
        """Physical setpoint; returns what was actually applied after the limits.
        roll_deg > 0 roll right, pitch_deg > 0 nose down (forward), yaw_rate_dps > 0 yaw right,
        throttle ∈ [−1, 1] = hover ± window (only if throttle is controlled; otherwise must be None/0)."""
        cfg = self.config
        now = self._now(now)
        applied: Dict[str, float] = {}
        for name, val in (("roll", roll_deg), ("pitch", pitch_deg)):
            v = float(val or 0.0)
            if v and name not in cfg.controlled:
                raise CrsfConfigError(f"{name} is not a controlled channel")
            applied[name] = max(-cfg.max_tilt_deg, min(cfg.max_tilt_deg, v))
        y = float(yaw_rate_dps or 0.0)
        if y and "yaw" not in cfg.controlled:
            raise CrsfConfigError("yaw is not a controlled channel")
        applied["yaw"] = max(-cfg.max_yaw_rate_dps, min(cfg.max_yaw_rate_dps, y))
        if throttle is not None and float(throttle) != 0.0 and "throttle" not in cfg.controlled:
            raise CrsfConfigError("throttle is not a controlled channel")
        applied["throttle"] = max(-1.0, min(1.0, float(throttle or 0.0)))
        self._setpoint = applied
        self._last_source_time = now
        return dict(applied)

    def setpoint_to_frame(self, sp: Dict[str, float]) -> List[int]:
        cfg, rates = self.config, self.config.rates
        frame = self.base_frame(cfg)
        for name in ("roll", "pitch"):
            if name in cfg.controlled:
                x = rates.deflection_for_tilt(name, sp.get(name, 0.0))
                frame[cfg.index(name)] = int(round(rates.us_for_deflection(name, x)))
        if "yaw" in cfg.controlled:
            x = rates.deflection_for_yaw_rate(sp.get("yaw", 0.0))
            frame[cfg.index("yaw")] = int(round(rates.us_for_deflection("yaw", x)))
        if "throttle" in cfg.controlled:
            lo, hi = cfg.throttle_bounds
            t = sp.get("throttle", 0.0)
            h = int(cfg.hover_throttle_us)
            frame[cfg.index("throttle")] = int(round(h + t * (hi - h if t > 0 else h - lo)))
        return frame

    # ---------------------------------------------------------------- gates
    def gate_reason(self, now: float) -> Optional[str]:
        """Why sticks must stay neutral right now (None = they may move)."""
        cfg, tel = self.config, self.telemetry
        if self._last_source_time is None:
            return "no setpoint yet"
        if now - self._last_source_time > cfg.source_timeout_s:
            return f"command source silent > {cfg.source_timeout_s:g} s"
        if cfg.require_flight_modes is not None:
            if tel.flight_mode is None or tel.flight_mode_time is None:
                return "no flight-mode telemetry"
            if now - tel.flight_mode_time > cfg.telemetry_timeout_s:
                return f"flight-mode telemetry older than {cfg.telemetry_timeout_s:g} s"
            mode = tel.flight_mode.rstrip("*!?")
            if mode not in cfg.require_flight_modes:
                return f"flight mode {tel.flight_mode!r} not in {list(cfg.require_flight_modes)}"
        if cfg.min_link_quality is not None:
            if tel.link is None or tel.link_time is None:
                return "no link statistics"
            if now - tel.link_time > cfg.link_stats_timeout_s:
                return f"link statistics older than {cfg.link_stats_timeout_s:g} s"
            if tel.link.up_link_quality < cfg.min_link_quality:
                return f"uplink LQ {tel.link.up_link_quality}% < {cfg.min_link_quality}%"
        return None

    # ---------------------------------------------------------------- output
    def next_frame(self, now: Optional[float] = None) -> Optional[List[int]]:
        now = self._now(now)
        if not self.is_streaming or self._next_due is None or now < self._next_due:
            return None
        cfg = self.config
        self._next_due += cfg.period_s
        if self._next_due < now:
            self._next_due = now + cfg.period_s

        reason = self.gate_reason(now)
        if reason is None:
            if self.state != STATE_ACTIVE:
                self._event("ACTIVE", "sticks may move", now)
            self.state = STATE_ACTIVE
            target = self.setpoint_to_frame(self._setpoint)
            mult = 1.0
        else:
            if self.state != STATE_NEUTRAL or reason != self._gate_reason:
                self._event("NEUTRAL", reason, now)
            self.state = STATE_NEUTRAL
            target = self.base_frame(cfg)
            mult = cfg.neutral_slew_multiplier
        self._gate_reason = reason

        dt = 0.0 if self._last_frame_time is None else min(now - self._last_frame_time, 2 * cfg.period_s)
        frame = self._limiter.step(target, dt, mult)
        # ARM channels never slew: they are pinned to the disarm value in every frame.
        for idx in cfg.all_arm_channels:
            frame[idx] = int(cfg.disarm_us)
        try:
            self.guard.check_frame(frame)
        except ArmAttemptError as exc:       # cannot happen by construction; refuse anyway
            self.frames_blocked += 1
            self._event("BLOCKED", str(exc), now)
            frame = self.base_frame(cfg)
            self._limiter.reset(frame)
        self._last_frame_time = now
        self.frames_sent += 1
        return frame

    def next_crsf(self, now: Optional[float] = None) -> Optional[bytes]:
        frame = self.next_frame(now)
        if frame is None:
            return None
        return P.build_rc_channels_frame(frame, status=self.config.status_byte)

    def status(self) -> Dict[str, object]:
        return {"state": self.state, "gate": self._gate_reason, "setpoint": dict(self._setpoint),
                "frames_sent": self.frames_sent, "frames_blocked": self.frames_blocked,
                "arm_channels": [i + 1 for i in self.config.all_arm_channels],
                "flight_mode": self.telemetry.flight_mode,
                "uplink_lq": None if self.telemetry.link is None else self.telemetry.link.up_link_quality}


def config_from_profile(profile, **overrides) -> CrsfLinkConfig:
    """From profiles/*.json: msp.channel_map, msp.arm_aux_channel (+ CH5 always), betaflight_rates."""
    raw = getattr(profile, "raw", profile) or {}
    msp = raw.get("msp", {}) if isinstance(raw, dict) else {}
    kwargs: Dict[str, object] = {"channel_map": ChannelMap(str(msp.get("channel_map", "AETR1234")))}
    arm: List[int] = []
    if msp.get("arm_aux_channel") is not None:
        arm.append(NON_AUX_CHANNEL_COUNT + int(msp["arm_aux_channel"]) - 1)
    kwargs["arm_channel_indices"] = tuple(arm) + (ELRS_ARM_CHANNEL_INDEX,)
    rates = BetaflightRates.from_profile(raw)
    if rates is not None:
        kwargs["rates"] = rates
    kwargs.update(overrides)
    return CrsfLinkConfig(**kwargs)
