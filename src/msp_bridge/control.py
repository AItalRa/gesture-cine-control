"""
Control via MSP_SET_RAW_RC in MSP OVERRIDE mode — the safety side of the bridge.

Rules (checked against the Betaflight 2025.12-maintenance sources and the official guide
"Controlling Betaflight From a Companion Computer Over MSP"):

  * The flight controller replaces with MSP values only the channels whose bits are set in
    msp_override_channels_mask, and only while the pilot holds the MSP OVERRIDE mode
    (rx/msp_override.c: rxMspOverrideReadRawRc). All other channels always come from the transmitter.
  * A SET_RAW_RC frame is N × u16 µs in RECEIVER channel order (`map`, the author's is AETR1234:
    roll, pitch, throttle, yaw, AUX1…). In override mode values are clamped to
    rx_min_usec..rx_max_usec (885..2115 in the dump). Channels that are not sent are zeroed by the flight controller
    (rx/msp.c: rxMspFrameReceive), and 0 → 885 after clamping: therefore every frame
    must contain all channels up to and including the highest mask bit.
  * ARM is NEVER put on a channel controlled by MSP; the code does not produce values
    that fall into the ARM range, even if the channel is not in the mask (ArmGuard).
  * On 4.5.x and 2025.12.x, when sending stops, the flight controller HOLDS the last MSP values
    indefinitely (guide: "the last received MSP values are held indefinitely… Verified on 4.5.2");
    channels return to the transmitter only via the pilot's MSP OVERRIDE switch. Therefore, when the
    command source (vision/planner) is lost, the bridge by default switches to a NEUTRAL frame
    and keeps sending it (the NEUTRAL_HOLD policy) rather than going silent. The STOP policy (a few
    neutral frames and then silence) is kept as the task required, with a warning.
  * The default send rate is 50 Hz (guide: 25–50 Hz; task: ≥ 50 Hz). MSP in the flight controller
    is served by the SERIAL task at 100 Hz, RX at 33 Hz (fc/tasks.c).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from msp_bridge.messages import (
    BOX_ARM, BOX_MSP_OVERRIDE, MAX_SUPPORTED_RC_CHANNEL_COUNT, NON_AUX_CHANNEL_COUNT,
    RX_MIN_USEC_DEFAULT, RX_MAX_USEC_DEFAULT, PWM_RANGE_MIN, PWM_RANGE_MAX, RC_MID,
    ModeRange, encode_rc_channels, rcmap_from_string,
)

STICK_NAMES = ("roll", "pitch", "throttle", "yaw")
MIN_RATE_HZ = 25.0          # official guide: 25–50 Hz
DEFAULT_RATE_HZ = 50.0      # task requirement: ≥ 50 Hz


class OverrideConfigError(ValueError):
    """Unsafe or contradictory override configuration."""


class ArmAttemptError(RuntimeError):
    """An attempt to set a value that would arm the flight controller, or to control the ARM channel."""


# ----------------------------------------------------------------------------- channel map
@dataclass(frozen=True)
class ChannelMap:
    """
    Receiver channel order (CLI `map`, the Betaflight default and the author's — AETR1234).
    index('throttle') → the throttle position in the SET_RAW_RC frame; AUX_n → index 4 + n − 1.
    """
    map_string: str = "AETR1234"

    def __post_init__(self):
        rcmap_from_string(self.map_string)          # validation

    @property
    def letters(self) -> str:
        return self.map_string.upper()

    def index(self, name: str) -> int:
        name = name.lower()
        if name in STICK_NAMES:
            letter = {"roll": "A", "pitch": "E", "throttle": "T", "yaw": "R"}[name]
            return self.letters.index(letter)
        if name.startswith("aux"):
            n = int(name[3:])
            if n < 1 or NON_AUX_CHANNEL_COUNT + n - 1 >= MAX_SUPPORTED_RC_CHANNEL_COUNT:
                raise OverrideConfigError(f"no channel {name}")
            return NON_AUX_CHANNEL_COUNT + n - 1
        raise OverrideConfigError(f"unknown channel name {name!r}")

    def name(self, index: int) -> str:
        if index < NON_AUX_CHANNEL_COUNT:
            return {"A": "roll", "E": "pitch", "T": "throttle", "R": "yaw"}[self.letters[index]]
        return f"aux{index - NON_AUX_CHANNEL_COUNT + 1}"

    @property
    def rcmap(self) -> Tuple[int, ...]:
        """Like MSP_RX_MAP: rcmap[alias ROLL,PITCH,YAW,THROTTLE,AUX1..4] = receiver channel index."""
        return rcmap_from_string(self.map_string)

    def mask_of(self, *names: str) -> int:
        mask = 0
        for n in names:
            mask |= 1 << self.index(n)
        return mask

    def describe_mask(self, mask: int) -> List[str]:
        return [self.name(i) for i in range(MAX_SUPPORTED_RC_CHANNEL_COUNT) if mask & (1 << i)]


def highest_bit(mask: int) -> int:
    return mask.bit_length() - 1


# ----------------------------------------------------------------------------- configuration
LOSS_NEUTRAL_HOLD = "NEUTRAL_HOLD"
LOSS_STOP = "STOP"


@dataclass
class OverrideConfig:
    channel_map: ChannelMap = field(default_factory=ChannelMap)
    # By default the companion controls only roll/pitch/yaw; throttle stays with the pilot —
    # so the companion dying does not touch the throttle. The guide's full variant (mask=15) must be explicit.
    mask: Optional[int] = None
    channel_count: int = 8
    rate_hz: float = DEFAULT_RATE_HZ
    stick_min_us: int = PWM_RANGE_MIN
    stick_max_us: int = PWM_RANGE_MAX
    rx_min_usec: int = RX_MIN_USEC_DEFAULT
    rx_max_usec: int = RX_MAX_USEC_DEFAULT
    neutral_us: int = RC_MID
    aux_idle_us: int = PWM_RANGE_MIN          # AUX channels not controlled: low (outside the author's ARM 1800–2100)
    failsafe_throttle_us: Optional[int] = None  # required if throttle is in the mask
    slew_us_per_s: Dict[str, float] = field(default_factory=lambda: {
        "roll": 1000.0, "pitch": 1000.0, "yaw": 1000.0, "throttle": 500.0, "aux": 4000.0})
    failsafe_slew_multiplier: float = 2.0
    # Fraction of the stick half-range allowed for roll and pitch (1.0 = full stick = Betaflight angle_limit in
    # Angle mode). simulator/envelope.py bridge_overrides() derives it from the envelope's max tilt:
    # tilt / angle_limit (docs/research/flight_envelope.md). The default keeps the old behaviour.
    roll_pitch_limit: float = 1.0
    source_timeout_s: float = 0.5
    loss_policy: str = LOSS_NEUTRAL_HOLD
    stop_after_neutral_frames: int = 25
    arm_channel_indices: Tuple[int, ...] = ()      # in addition to those found in mode ranges
    override_channel_index: Optional[int] = None  # channel of the MSP OVERRIDE switch (from mode ranges)

    def __post_init__(self):
        if self.mask is None:
            self.mask = self.channel_map.mask_of("roll", "pitch", "yaw")
        self.validate()

    # --- requests ---
    def is_masked(self, index: int) -> bool:
        return bool(self.mask & (1 << index))

    def is_masked_name(self, name: str) -> bool:
        return self.is_masked(self.channel_map.index(name))

    @property
    def masked_names(self) -> List[str]:
        return self.channel_map.describe_mask(self.mask)

    @property
    def period_s(self) -> float:
        return 1.0 / self.rate_hz

    def validate(self) -> None:
        cm = self.channel_map
        if not isinstance(self.mask, int) or self.mask <= 0:
            raise OverrideConfigError("mask must be a positive integer (a channel bitmap)")
        if self.mask >= (1 << MAX_SUPPORTED_RC_CHANNEL_COUNT):
            raise OverrideConfigError(f"mask uses channels above {MAX_SUPPORTED_RC_CHANNEL_COUNT}")
        if not 1 <= self.channel_count <= MAX_SUPPORTED_RC_CHANNEL_COUNT:
            raise OverrideConfigError("channel_count must be 1..18")
        if self.channel_count < highest_bit(self.mask) + 1:
            raise OverrideConfigError(
                f"channel_count={self.channel_count} is less than the highest mask channel "
                f"({highest_bit(self.mask) + 1}): the flight controller will zero the missing channels → 885 µs")
        if self.rate_hz < MIN_RATE_HZ:
            raise OverrideConfigError(f"rate_hz must be ≥ {MIN_RATE_HZ:g} Hz")
        if not self.rx_min_usec <= self.stick_min_us < self.neutral_us < self.stick_max_us <= self.rx_max_usec:
            raise OverrideConfigError("expected rx_min ≤ stick_min < neutral < stick_max ≤ rx_max")
        for idx in self.arm_channel_indices:
            if self.is_masked(idx):
                raise OverrideConfigError(
                    f"channel {idx + 1} ({cm.name(idx)}) is taken by ARM and cannot be in the override mask")
        if self.override_channel_index is not None and self.is_masked(self.override_channel_index):
            raise OverrideConfigError(
                "the MSP OVERRIDE switch channel cannot be overridden over MSP (the flight controller itself clears this bit on save)")
        if self.is_masked_name("throttle") and self.failsafe_throttle_us is None:
            raise OverrideConfigError(
                "throttle in the mask: set failsafe_throttle_us (the throttle of the neutral frame when the "
                "command source is lost, e.g. hover − 100 µs)")
        if self.failsafe_throttle_us is not None and not self.stick_min_us <= self.failsafe_throttle_us <= self.stick_max_us:
            raise OverrideConfigError("failsafe_throttle_us is outside the stick range")
        if self.loss_policy not in (LOSS_NEUTRAL_HOLD, LOSS_STOP):
            raise OverrideConfigError(f"loss_policy: {LOSS_NEUTRAL_HOLD} or {LOSS_STOP}")
        if self.source_timeout_s <= 0:
            raise OverrideConfigError("source_timeout_s must be > 0")
        if not 0.0 < self.roll_pitch_limit <= 1.0:
            raise OverrideConfigError("roll_pitch_limit must be in (0, 1]")

    def stick_range_us(self, name: str) -> Tuple[int, int]:
        """Allowed µs range of a stick channel (roll/pitch narrowed by roll_pitch_limit)."""
        if name in ("roll", "pitch") and self.roll_pitch_limit < 1.0:
            half = (self.stick_max_us - self.stick_min_us) / 2.0 * self.roll_pitch_limit
            return int(math.ceil(self.neutral_us - half)), int(math.floor(self.neutral_us + half))
        return self.stick_min_us, self.stick_max_us

    @classmethod
    def from_profile(cls, profile, hover_throttle_us: Optional[int] = None, **overrides) -> "OverrideConfig":
        """
        From profiles/*.json (DeviceProfile.raw['msp']): channel_map, override_mask, channel_count,
        rate_hz, rx_min_usec, rx_max_usec, failsafe_throttle_us, arm_aux_channel (1 = AUX1),
        msp_override_aux_channel, roll_pitch_limit, source_timeout_s. Explicit overrides take precedence.
        failsafe_throttle_source = "fc_ap_hover_throttle" (the author's decision of 07.11.2026): the throttle of
        the neutral frame is the flight controller's own hover throttle, `ap_hover_throttle`, read over MSP
        (MspBridge.handshake → snapshot.hover_throttle_us) and passed here as hover_throttle_us.
        """
        raw = getattr(profile, "raw", profile) or {}
        msp = raw.get("msp", {}) if isinstance(raw, dict) else {}
        kwargs: Dict[str, object] = {}
        cm = ChannelMap(str(msp.get("channel_map", "AETR1234")))
        kwargs["channel_map"] = cm
        if msp.get("override_mask") is not None:
            kwargs["mask"] = int(msp["override_mask"])
        for key in ("channel_count", "rx_min_usec", "rx_max_usec", "failsafe_throttle_us"):
            if msp.get(key) is not None:
                kwargs[key] = int(msp[key])
        for key in ("rate_hz", "roll_pitch_limit", "source_timeout_s"):
            if msp.get(key) is not None:
                kwargs[key] = float(msp[key])
        if msp.get("failsafe_throttle_source") == "fc_ap_hover_throttle" and kwargs.get("failsafe_throttle_us") is None:
            if hover_throttle_us is not None:
                kwargs["failsafe_throttle_us"] = int(hover_throttle_us)
            elif "failsafe_throttle_us" not in overrides and _mask_has_throttle(overrides.get("mask", kwargs.get("mask")), cm):
                raise OverrideConfigError(
                    "the profile takes the neutral-frame throttle from the flight controller's ap_hover_throttle, "
                    "but it is unknown: run the handshake first (MSP_GPS_RESCUE) or give failsafe_throttle_us")
        arm_idx: List[int] = []
        if msp.get("arm_aux_channel") is not None:
            arm_idx.append(NON_AUX_CHANNEL_COUNT + int(msp["arm_aux_channel"]) - 1)
        kwargs["arm_channel_indices"] = tuple(arm_idx)
        if msp.get("msp_override_aux_channel") is not None:
            kwargs["override_channel_index"] = NON_AUX_CHANNEL_COUNT + int(msp["msp_override_aux_channel"]) - 1
        kwargs.update(overrides)
        return cls(**kwargs)


def _mask_has_throttle(mask: Optional[int], cm: ChannelMap) -> bool:
    return mask is not None and bool(int(mask) & (1 << cm.index("throttle")))


# ----------------------------------------------------------------------------- ARM protection
class ArmGuard:
    """
    Knows which channels and value ranges mean ARM (from MSP_MODE_RANGES and/or
    the configuration), and does not let the bridge either include them in the mask or send an "arming" value.
    """

    def __init__(self, mode_ranges: Optional[Iterable[ModeRange]] = None,
                 arm_channel_indices: Iterable[int] = ()):
        self.arm_ranges: List[ModeRange] = []
        self.override_ranges: List[ModeRange] = []
        self._arm_channels = set(int(i) for i in arm_channel_indices)
        if mode_ranges:
            for mr in mode_ranges:
                if not mr.is_configured:
                    continue
                if mr.permanent_id == BOX_ARM:
                    self.arm_ranges.append(mr)
                    self._arm_channels.add(mr.channel_index)
                elif mr.permanent_id == BOX_MSP_OVERRIDE:
                    self.override_ranges.append(mr)

    @property
    def arm_channels(self) -> Tuple[int, ...]:
        return tuple(sorted(self._arm_channels))

    @property
    def override_channel(self) -> Optional[int]:
        return self.override_ranges[0].channel_index if self.override_ranges else None

    @property
    def arm_on_switch(self) -> bool:
        """ARM is assigned to a real channel (as the guide requires). If not — arming by sticks/otherwise."""
        return bool(self._arm_channels)

    def check_mask(self, mask: int) -> None:
        for idx in self._arm_channels:
            if mask & (1 << idx):
                raise OverrideConfigError(f"channel {idx + 1} is assigned to ARM — it cannot be in the override mask")
        oc = self.override_channel
        if oc is not None and mask & (1 << oc):
            raise OverrideConfigError(f"channel {oc + 1} is the MSP OVERRIDE switch, it cannot be overridden")

    def check_frame(self, channels: Sequence[int]) -> None:
        """No ARM channel may carry a value from the ARM range (even outside the mask)."""
        for mr in self.arm_ranges:
            idx = mr.channel_index
            if idx < len(channels) and mr.contains(int(channels[idx])):
                raise ArmAttemptError(
                    f"value {channels[idx]} µs on channel {idx + 1} falls into the ARM range "
                    f"{mr.start_us}–{mr.end_us}: refused")
        for idx in self._arm_channels:
            if idx < len(channels) and not self.arm_ranges and int(channels[idx]) > RC_MID:
                raise ArmAttemptError(f"channel {idx + 1} is declared an ARM channel: values above the center are forbidden")


# ----------------------------------------------------------------------------- rate limiter
class SlewLimiter:
    """Limits the rate of change of each channel (µs/s); the first call is unrestricted."""

    def __init__(self, rates_us_per_s: Sequence[float]):
        self.rates = [float(r) for r in rates_us_per_s]
        self.current: Optional[List[float]] = None

    def reset(self, values: Optional[Sequence[float]] = None) -> None:
        self.current = None if values is None else [float(v) for v in values]

    def step(self, target: Sequence[float], dt: float, multiplier: float = 1.0) -> List[int]:
        if self.current is None or dt <= 0:
            if self.current is None:
                self.current = [float(v) for v in target]
            return [int(round(v)) for v in self.current]
        out = []
        for i, tgt in enumerate(target):
            rate = self.rates[i] if i < len(self.rates) else self.rates[-1]
            max_step = rate * multiplier * dt
            cur = self.current[i]
            delta = float(tgt) - cur
            if abs(delta) > max_step:
                cur += max_step if delta > 0 else -max_step
            else:
                cur = float(tgt)
            self.current[i] = cur
            out.append(int(round(cur)))
        return out


# ----------------------------------------------------------------------------- controller
STATE_IDLE = "IDLE"
STATE_STREAMING = "STREAMING"
STATE_SOURCE_LOST = "SOURCE_LOST"
STATE_STOPPED = "STOPPED"


@dataclass
class OverrideEvent:
    time: float
    kind: str
    detail: str = ""


class RcOverride:
    """
    Forms SET_RAW_RC frames at a given rate from normalized commands
    (roll/pitch/yaw ∈ [−1, 1], throttle ∈ [0, 1]) or direct values in µs.

    Cycle: set_sticks(...) as commands arrive; next_frame(now) on every loop tick —
    returns the list of channels when it is time to send a frame (otherwise None). If the commands were not updated for
    source_timeout_s, the controller moves to SOURCE_LOST and sends a neutral frame
    (NEUTRAL_HOLD — indefinitely; STOP — stop_after_neutral_frames times, then silent).
    Arming is impossible: ArmGuard checks the mask at start and every frame before sending.
    """

    def __init__(self, config: OverrideConfig, guard: Optional[ArmGuard] = None,
                 clock: Callable[[], float] = time.monotonic):
        self.config = config
        self.guard = guard or ArmGuard(arm_channel_indices=config.arm_channel_indices)
        self.guard.check_mask(config.mask)
        self.clock = clock
        self.state = STATE_IDLE
        self.events: List[OverrideEvent] = []
        self._targets: List[int] = self._neutral_frame()
        self._limiter = SlewLimiter(self._rates())
        self._next_due: Optional[float] = None
        self._last_frame_time: Optional[float] = None
        self._last_source_time: Optional[float] = None
        self._neutral_frames_sent = 0
        self.frames_sent = 0
        self.frames_blocked = 0
        self._frame_times: List[float] = []

    # --- service ---
    def _rates(self) -> List[float]:
        cm, s = self.config.channel_map, self.config.slew_us_per_s
        rates = []
        for i in range(self.config.channel_count):
            name = cm.name(i)
            rates.append(float(s.get(name, s.get("aux", 4000.0))))
        return rates

    def _neutral_frame(self) -> List[int]:
        cfg, cm = self.config, self.config.channel_map
        frame = []
        for i in range(cfg.channel_count):
            name = cm.name(i)
            if name == "throttle":
                frame.append(cfg.failsafe_throttle_us if cfg.failsafe_throttle_us is not None else cfg.stick_min_us)
            elif name in ("roll", "pitch", "yaw"):
                frame.append(cfg.neutral_us)
            else:
                frame.append(cfg.aux_idle_us)
        return frame

    def _event(self, kind: str, detail: str = "", now: Optional[float] = None) -> None:
        self.events.append(OverrideEvent(self.clock() if now is None else now, kind, detail))

    def _now(self, now: Optional[float]) -> float:
        return self.clock() if now is None else float(now)

    # --- lifecycle ---
    def start(self, now: Optional[float] = None) -> None:
        now = self._now(now)
        self.guard.check_mask(self.config.mask)
        self._targets = self._neutral_frame()
        self._limiter.reset(self._targets)
        self._next_due = now
        self._last_source_time = now
        self._neutral_frames_sent = 0
        self.state = STATE_STREAMING
        self._event("START", f"mask={self.config.mask} ({', '.join(self.config.masked_names)}), "
                             f"{self.config.rate_hz:g} Hz, {self.config.channel_count} channels", now)

    def stop(self, now: Optional[float] = None, reason: str = "") -> None:
        """Stop sending. WARNING: a 4.5/2025.12 flight controller will keep holding the last frame."""
        now = self._now(now)
        self.state = STATE_STOPPED
        self._event("STOP", reason, now)

    @property
    def is_streaming(self) -> bool:
        return self.state in (STATE_STREAMING, STATE_SOURCE_LOST)

    # --- commands ---
    @staticmethod
    def _clamp(v: float, lo: int, hi: int) -> int:
        return int(round(max(lo, min(hi, v))))

    def set_sticks(self, roll: Optional[float] = None, pitch: Optional[float] = None,
                   yaw: Optional[float] = None, throttle: Optional[float] = None,
                   now: Optional[float] = None) -> None:
        """roll/pitch/yaw ∈ [−1, 1] (−1 = stick_min, +1 = stick_max), throttle ∈ [0, 1]."""
        cfg = self.config
        half = (cfg.stick_max_us - cfg.stick_min_us) / 2.0
        for name, val in (("roll", roll), ("pitch", pitch), ("yaw", yaw)):
            if val is not None:
                self._set_index(cfg.channel_map.index(name),
                                self._clamp(cfg.neutral_us + half * float(val), *cfg.stick_range_us(name)))
        if throttle is not None:
            self._set_index(cfg.channel_map.index("throttle"),
                            self._clamp(cfg.stick_min_us + 2 * half * float(throttle), cfg.stick_min_us, cfg.stick_max_us))
        self._touch_source(now)

    def set_channel_us(self, name_or_index, value_us: int, now: Optional[float] = None) -> None:
        idx = name_or_index if isinstance(name_or_index, int) else self.config.channel_map.index(name_or_index)
        if not 0 <= idx < self.config.channel_count:
            raise OverrideConfigError(f"channel {idx} is outside a frame of {self.config.channel_count} channels")
        name = self.config.channel_map.name(idx)
        lo, hi = self.config.stick_range_us(name) if name in STICK_NAMES else (self.config.stick_min_us,
                                                                              self.config.stick_max_us)
        self._set_index(idx, self._clamp(value_us, lo, hi))
        self._touch_source(now)

    def set_aux(self, aux_number: int, value_us: int, now: Optional[float] = None) -> None:
        """AUX n (1 = AUX1). Allowed only for channels in the mask and not taken by ARM."""
        idx = NON_AUX_CHANNEL_COUNT + aux_number - 1
        if idx in self.guard.arm_channels:
            raise ArmAttemptError(f"AUX{aux_number} is an ARM channel, controlling it from code is forbidden")
        if not self.config.is_masked(idx):
            raise OverrideConfigError(f"AUX{aux_number} is not in the override mask — the flight controller will ignore it")
        self.set_channel_us(idx, value_us, now)

    def _set_index(self, idx: int, value: int) -> None:
        if idx in self.guard.arm_channels:
            raise ArmAttemptError(f"channel {idx + 1} is an ARM channel, controlling it from code is forbidden")
        probe = list(self._targets)
        probe[idx] = value
        self.guard.check_frame(probe)
        self._targets = probe

    def _touch_source(self, now: Optional[float]) -> None:
        now = self._now(now)
        self._last_source_time = now
        if self.state == STATE_SOURCE_LOST:
            self.state = STATE_STREAMING
            self._neutral_frames_sent = 0
            self._event("SOURCE_RESTORED", now=now)

    # --- sending frames ---
    def frame_due(self, now: Optional[float] = None) -> bool:
        if not self.is_streaming or self._next_due is None:
            return False
        return self._now(now) >= self._next_due

    def next_frame(self, now: Optional[float] = None) -> Optional[List[int]]:
        """List of channels for SET_RAW_RC if it is time to send a frame; otherwise None."""
        now = self._now(now)
        if not self.is_streaming or self._next_due is None or now < self._next_due:
            return None
        cfg = self.config
        period = cfg.period_s
        self._next_due += period
        if self._next_due < now:                 # fell behind by more than a period — do not catch up with a queue
            self._next_due = now + period

        # source watchdog
        if self.state == STATE_STREAMING and self._last_source_time is not None \
                and now - self._last_source_time > cfg.source_timeout_s:
            self.state = STATE_SOURCE_LOST
            self._neutral_frames_sent = 0
            self._event("SOURCE_LOST", f"no commands > {cfg.source_timeout_s:g} s → neutral frame "
                                       f"({cfg.loss_policy})", now)

        if self.state == STATE_SOURCE_LOST:
            if cfg.loss_policy == LOSS_STOP and self._neutral_frames_sent >= cfg.stop_after_neutral_frames:
                self.stop(now, "STOP policy: neutral frames sent, sending stopped "
                               "(the flight controller holds the last frame until the pilot turns MSP OVERRIDE off)")
                return None
            target = self._neutral_frame()
            multiplier = cfg.failsafe_slew_multiplier
        else:
            target = self._targets
            multiplier = 1.0

        dt = 0.0 if self._last_frame_time is None else min(now - self._last_frame_time, 2 * period)
        frame = self._limiter.step(target, dt, multiplier)
        try:
            self.guard.check_frame(frame)
        except ArmAttemptError as exc:
            self.frames_blocked += 1
            self._event("BLOCKED", str(exc), now)
            frame = self._neutral_frame()
            self._limiter.reset(frame)
        self._last_frame_time = now
        self.frames_sent += 1
        if self.state == STATE_SOURCE_LOST:
            self._neutral_frames_sent += 1
        self._frame_times.append(now)
        if len(self._frame_times) > 200:
            del self._frame_times[:-200]
        return frame

    def next_payload(self, now: Optional[float] = None) -> Optional[bytes]:
        frame = self.next_frame(now)
        return None if frame is None else encode_rc_channels(frame)

    # --- observation ---
    @property
    def targets(self) -> List[int]:
        return list(self._targets)

    @property
    def last_frame(self) -> Optional[List[int]]:
        return None if self._limiter.current is None else [int(round(v)) for v in self._limiter.current]

    def measured_rate_hz(self, window_s: float = 1.0, now: Optional[float] = None) -> float:
        if not self._frame_times:
            return 0.0
        now = self._now(now)
        recent = [t for t in self._frame_times if now - t <= window_s]
        return len(recent) / window_s if recent else 0.0

    def status(self) -> Dict[str, object]:
        return {
            "state": self.state,
            "mask": self.config.mask,
            "masked": self.config.masked_names,
            "frames_sent": self.frames_sent,
            "frames_blocked": self.frames_blocked,
            "last_frame": self.last_frame,
            "targets": self.targets,
            "arm_channels": [i + 1 for i in self.guard.arm_channels],
        }
