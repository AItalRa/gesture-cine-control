"""
Gesture command → RC setpoints → CRSF frames (path A: the phone recognises, the ELRS link carries sticks).

Input: the intents the gesture engine already produces (vision_engine, demo_webcam.DRONE_COMMANDS):
EXECUTE_DRONY, EXECUTE_ROCKET, EXECUTE_ORBIT, EXECUTE_FOLLOW, COMMAND_MODE_*, EXECUTE_SINE_LAND, the confirmed
landing {"type": "SET_ACTION", "action": "LAND"}, plus STOP/CANCEL. Output: setpoints for CrsfRcController,
which applies the limits, the ARM protection and the gates, and encodes the frames.

Limits come from simulator.motion_limits (default NEO2_NEAR_PERSON: body tilt 5.8°, turn rate 68.1 deg/s,
v_vertical 0.5 m/s — the envelope of the author's own close-to-a-person footage). They are used as caps, not
as a model of the FPV quad.

HONEST STATUS: the manoeuvres are OPEN-LOOP stick programs (a tilt for a time, a yaw rate for a time). With no
position feedback the real path depends on wind, battery and the quad; FOLLOW is a proportional loop on the
person's position in the frame, fed by the caller. Nothing here has flown. Landing is NOT automated on this
path: LAND → sticks neutral (hover in ANGLE mode with the pilot's throttle) and a PILOT_LAND event; the pilot
lands and disarms. ROCKET needs throttle control and is refused when throttle stays with the pilot (default).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Mapping, Optional, Union

from crsf.link import CrsfLinkConfig, CrsfRcController

try:  # reading constants only; simulator/ belongs to another session and is not modified here
    from simulator.motion_limits import NEO2_NEAR_PERSON, MotionLimits
except ImportError:  # pragma: no cover - simulator is part of this repository
    NEO2_NEAR_PERSON = None
    MotionLimits = None  # type: ignore

Command = Union[str, Mapping[str, Any]]

EV_ACCEPTED = "ACCEPTED"
EV_REFUSED = "REFUSED"
EV_DONE = "DONE"
EV_INTERRUPTED = "INTERRUPTED"
EV_PILOT_LAND = "PILOT_LAND"
EV_VISION_LOST = "VISION_LOST"
EV_TRACK_LOST = "TRACK_LOST"


def limits_from_motion(limits=None) -> Dict[str, float]:
    """max_tilt_deg / max_yaw_rate_dps for CrsfLinkConfig from a MotionLimits."""
    lim = limits if limits is not None else NEO2_NEAR_PERSON
    return {"max_tilt_deg": float(lim.body_tilt_deg), "max_yaw_rate_dps": float(lim.turn_rate_dps)}


@dataclass
class ManeuverParams:
    drony_tilt_fraction: float = 1.0      # of max_tilt_deg, pitch back
    drony_climb: float = 0.5              # throttle fraction of the window (only if throttle is controlled)
    drony_s: float = 2.0
    rocket_climb: float = 1.0
    rocket_s: float = 1.5
    orbit_tilt_fraction: float = 0.6      # roll toward the outside of the circle
    orbit_period_s: float = 20.0          # one turn; yaw rate = 360 / period, capped by the limit
    orbit_direction: int = 1              # +1: drone moves to its right, yaws left (target stays ahead)
    follow_yaw_gain: float = 1.0          # yaw = gain · dx · max_yaw   (dx ∈ [−1, 1], + = person right of center)
    follow_pitch_gain: float = 1.0        # pitch = gain · size_error · max_tilt (+ = person too small → forward)
    follow_track_timeout_s: float = 0.5
    vision_timeout_s: float = 0.5         # no recognised frame for this long → stop feeding setpoints


@dataclass
class _Maneuver:
    name: str
    start: float
    duration: Optional[float]             # None = until replaced (FOLLOW)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0


@dataclass
class AdapterEvent:
    time: float
    kind: str
    command: str
    detail: str = ""


class GestureRcAdapter:
    """
    handle(command, now) when the gesture engine emits a command;
    note_vision(now) on every frame the recogniser processed (the watchdog input);
    update_tracking(dx, size_error, now) for FOLLOW;
    tick(now) on every loop step → the CRSF frame to send, or None.
    """

    def __init__(self, controller: CrsfRcController, params: Optional[ManeuverParams] = None,
                 clock: Optional[Callable[[], float]] = None):
        self.controller = controller
        self.params = params or ManeuverParams()
        self.clock = clock or controller.clock
        self.active: Optional[_Maneuver] = None
        self.events: List[AdapterEvent] = []
        self._last_vision: Optional[float] = None
        self._vision_ok = False
        self._track: Optional[Dict[str, float]] = None
        self._track_time: Optional[float] = None

    @property
    def cfg(self) -> CrsfLinkConfig:
        return self.controller.config

    def _now(self, now: Optional[float]) -> float:
        return self.clock() if now is None else float(now)

    def _event(self, now: float, kind: str, command: str, detail: str = "") -> AdapterEvent:
        ev = AdapterEvent(now, kind, command, detail)
        self.events.append(ev)
        return ev

    # ---------------------------------------------------------------- inputs
    def note_vision(self, now: Optional[float] = None) -> None:
        self._last_vision = self._now(now)

    def update_tracking(self, dx: float, size_error: float, now: Optional[float] = None) -> None:
        self._track = {"dx": max(-1.0, min(1.0, float(dx))), "size": max(-1.0, min(1.0, float(size_error)))}
        self._track_time = self._now(now)

    @staticmethod
    def command_name(command: Command) -> str:
        if isinstance(command, Mapping):
            if command.get("type") == "SET_ACTION":
                return f"SET_ACTION_{str(command.get('action', '')).upper()}"
            return str(command.get("intent_name") or command.get("type") or "")
        return str(command)

    def handle(self, command: Command, now: Optional[float] = None) -> AdapterEvent:
        now = self._now(now)
        name = self.command_name(command)
        cfg, p = self.cfg, self.params
        thr = "throttle" in cfg.controlled

        def start(m: _Maneuver, detail: str = "") -> AdapterEvent:
            if self.active is not None:
                self._event(now, EV_INTERRUPTED, self.active.name, f"by {name}")
            self.active = m
            return self._event(now, EV_ACCEPTED, name, detail)

        if name == "EXECUTE_DRONY":
            note = "" if thr else "no climb: throttle stays with the pilot"
            return start(_Maneuver("DRONY", now, p.drony_s, pitch=-p.drony_tilt_fraction * cfg.max_tilt_deg,
                                   throttle=p.drony_climb if thr else 0.0), note)
        if name == "EXECUTE_ROCKET":
            if not thr:
                return self._event(now, EV_REFUSED, name, "ROCKET needs throttle control; the pilot holds throttle")
            return start(_Maneuver("ROCKET", now, p.rocket_s, throttle=p.rocket_climb))
        if name == "EXECUTE_ORBIT":
            yaw = min(360.0 / p.orbit_period_s, cfg.max_yaw_rate_dps)
            d = 1 if p.orbit_direction >= 0 else -1
            return start(_Maneuver("ORBIT", now, 360.0 / yaw, roll=d * p.orbit_tilt_fraction * cfg.max_tilt_deg,
                                   yaw=-d * yaw), "open loop: no position feedback")
        if name == "EXECUTE_FOLLOW":
            self._track, self._track_time = None, None
            return start(_Maneuver("FOLLOW", now, None), "needs update_tracking() every frame")
        if name in ("EXECUTE_SINE_LAND", "SET_ACTION_LAND"):
            self._stop_active(now, name)
            kind = EV_PILOT_LAND if name == "SET_ACTION_LAND" else EV_ACCEPTED
            detail = ("sticks neutral, the pilot lands and disarms (no automatic landing on path A)"
                      if name == "SET_ACTION_LAND" else "hover while the landing is confirmed")
            return self._event(now, kind, name, detail)
        if name in ("STOP", "CANCEL", "COMMAND_MODE_CANCELLED", "SET_ACTION_HOVER"):
            self._stop_active(now, name)
            return self._event(now, EV_ACCEPTED, name, "sticks neutral")
        if name == "COMMAND_MODE_ENTERED":
            return self._event(now, EV_ACCEPTED, name, "no motion")
        return self._event(now, EV_REFUSED, name, "unknown command")

    def _stop_active(self, now: float, by: str) -> None:
        if self.active is not None:
            self._event(now, EV_INTERRUPTED, self.active.name, f"by {by}")
        self.active = None

    # ---------------------------------------------------------------- loop
    def current_setpoint(self, now: float) -> Dict[str, float]:
        m, p, cfg = self.active, self.params, self.cfg
        if m is None:
            return {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0}
        if m.duration is not None and now - m.start >= m.duration:
            self._event(now, EV_DONE, m.name)
            self.active = None
            return self.current_setpoint(now)
        if m.name == "FOLLOW":
            if self._track is None or self._track_time is None or now - self._track_time > p.follow_track_timeout_s:
                if self._track is not None:
                    self._event(now, EV_TRACK_LOST, "FOLLOW", "no target update → neutral")
                    self._track = None
                return {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0}
            return {"roll": 0.0, "pitch": p.follow_pitch_gain * self._track["size"] * cfg.max_tilt_deg,
                    "yaw": p.follow_yaw_gain * self._track["dx"] * cfg.max_yaw_rate_dps, "throttle": 0.0}
        return {"roll": m.roll, "pitch": m.pitch, "yaw": m.yaw, "throttle": m.throttle}

    def tick(self, now: Optional[float] = None) -> Optional[bytes]:
        """Feeds the controller (only while the recogniser is alive) and returns the frame due, if any."""
        now = self._now(now)
        alive = self._last_vision is not None and now - self._last_vision <= self.params.vision_timeout_s
        if alive:
            sp = self.current_setpoint(now)
            self.controller.set_setpoint(sp["roll"], sp["pitch"], sp["yaw"],
                                         sp["throttle"] if "throttle" in self.cfg.controlled else None, now=now)
        elif self._vision_ok:
            # The recogniser went silent: stop feeding, the controller's watchdog goes neutral; the manoeuvre
            # is dropped, not resumed when frames return.
            self._event(now, EV_VISION_LOST, self.active.name if self.active else "-", "manoeuvre dropped")
            self.active = None
        self._vision_ok = alive
        return self.controller.next_crsf(now)


def make_link(profile=None, limits=None, **config_overrides) -> GestureRcAdapter:
    """Convenience: profile + MotionLimits → config → controller → adapter."""
    from crsf.link import config_from_profile
    kwargs: Dict[str, Any] = dict(limits_from_motion(limits)) if (limits is not None or NEO2_NEAR_PERSON) else {}
    kwargs.update(config_overrides)
    cfg = config_from_profile(profile, **kwargs) if profile is not None else CrsfLinkConfig(**kwargs)
    controller = CrsfRcController(cfg)
    return GestureRcAdapter(controller)
