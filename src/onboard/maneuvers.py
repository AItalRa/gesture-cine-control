"""
Gesture intents → bounded stick setpoints for msp_bridge.RcOverride.set_sticks().

Only roll, pitch and yaw are ever commanded (throttle stays with the pilot, see config.validate_config).
Every value is clipped to config `limits` (themselves capped by config.HARD_CAPS), every manoeuvre has a
time limit, and any doubt ends in the neutral setpoint (all sticks centred = hover in ANGLE mode under the
pilot's throttle).

Sign conventions (Betaflight sticks): roll > 0 = right, pitch > 0 = forward (stick up), yaw > 0 = nose right.
The camera looks forward from the drone; a person right of the image centre is right of the drone.

Manoeuvres (author's gestures in docs/GESTURES_SPEC.md; trajectories are this session's simple first version,
NOT flight tested):
  DRONY  — fly back: pitch = −max_pitch for drony_s ("and up" needs throttle → left to the pilot).
  ORBIT  — circle the person: roll = +max_roll, yaw keeps the person centred horizontally, for orbit_s.
  FOLLOW — keep the person centred (yaw) and at the size seen at the start (pitch), for follow_s.
  ROCKET — needs throttle: refused, logged.
  LAND   — the confirmed "sit down" signal (LandConfirmation) → hover (neutral); the pilot lands.
A manoeuvre stops on: its time limit, limits.max_maneuver_s, the person lost for person_lost_s
(ORBIT/FOLLOW), a new command-mode entry or cancel, the landing signal, or the gate closing
(mode not active, not armed, MSP OVERRIDE off, battery warning, firmware too old — decided by the service).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

INTENT_TO_MANEUVER = {
    "EXECUTE_DRONY": "DRONY",
    "EXECUTE_ORBIT": "ORBIT",
    "EXECUTE_FOLLOW": "FOLLOW",
    "EXECUTE_ROCKET": "ROCKET",
}
STOP_INTENTS = ("COMMAND_MODE_ENTERED", "COMMAND_MODE_CANCELLED", "EXECUTE_SINE_LAND",
                "LAND_CONFIRMED", "LAND_CANCELLED")
TRACKING = ("ORBIT", "FOLLOW")
EVENT_LOG_SIZE = 50


@dataclass
class Person:
    """Where the person is in the frame (normalized 0..1) and how big (shoulder width / frame width)."""
    cx: float
    cy: float
    scale: float
    t: float


@dataclass
class Setpoint:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    maneuver: Optional[str] = None

    @property
    def is_neutral(self) -> bool:
        return self.roll == 0.0 and self.pitch == 0.0 and self.yaw == 0.0

    def as_dict(self) -> Dict[str, Any]:
        return {"roll": round(self.roll, 4), "pitch": round(self.pitch, 4), "yaw": round(self.yaw, 4),
                "maneuver": self.maneuver}


NEUTRAL = Setpoint()


def _clip(v: float, limit: float) -> float:
    return max(-limit, min(limit, float(v)))


@dataclass
class _Running:
    name: str
    started: float
    ends: float
    ref_scale: Optional[float] = None
    person_seen: Optional[float] = None


class ManeuverController:
    def __init__(self, config: Dict[str, Any]):
        self.events: List[Dict[str, Any]] = []
        self.running: Optional[_Running] = None
        self.update_config(config)

    def update_config(self, config: Dict[str, Any]) -> None:
        self.limits = dict(config["limits"])
        self.params = dict(config["maneuvers"])
        self.enabled = set(self.params["enabled"])

    # ------------------------------------------------------------------ events
    def _event(self, now: float, kind: str, detail: str = "") -> None:
        self.events.append({"t": round(float(now), 3), "kind": kind, "detail": detail})
        if len(self.events) > EVENT_LOG_SIZE:
            del self.events[:-EVENT_LOG_SIZE]

    def stop(self, now: float, reason: str) -> None:
        if self.running is not None:
            self._event(now, "STOP", f"{self.running.name}: {reason}")
            self.running = None

    # ------------------------------------------------------------------ intents
    def on_intent(self, intent: Optional[str], now: float, gate_ok: bool, gate_reason: str = "",
                  person: Optional[Person] = None) -> None:
        if not intent:
            return
        if intent in STOP_INTENTS:
            if intent == "LAND_CONFIRMED":
                self._event(now, "LAND", "landing confirmed: hovering, the pilot lands (no throttle on MSP)")
            self.stop(now, intent)
            return
        name = INTENT_TO_MANEUVER.get(intent)
        if name is None:
            return
        if name == "ROCKET":
            self._event(now, "REFUSED", "ROCKET needs throttle; the onboard computer never controls throttle")
            return
        if name not in self.enabled:
            self._event(now, "REFUSED", f"{name} is disabled in the settings")
            return
        if not gate_ok:
            self._event(now, "REFUSED", f"{name}: {gate_reason}")
            return
        if name in TRACKING and person is None:
            self._event(now, "REFUSED", f"{name}: no person in the frame")
            return
        duration = min(float(self.params[f"{name.lower()}_s"]), float(self.limits["max_maneuver_s"]))
        if self.running is not None:
            self.stop(now, f"replaced by {name}")
        self.running = _Running(name, now, now + duration,
                                ref_scale=person.scale if person is not None else None,
                                person_seen=person.t if person is not None else None)
        self._event(now, "START", f"{name} for {duration:g} s")

    # ------------------------------------------------------------------ setpoint
    def setpoint(self, now: float, gate_ok: bool, gate_reason: str = "",
                 person: Optional[Person] = None) -> Setpoint:
        r = self.running
        if r is None:
            return NEUTRAL
        if not gate_ok:
            self.stop(now, gate_reason or "gate closed")
            return NEUTRAL
        if now >= r.ends:
            self.stop(now, "time limit")
            return NEUTRAL
        if person is not None:
            r.person_seen = person.t
        if r.name in TRACKING:
            if r.person_seen is None or now - r.person_seen > float(self.params["person_lost_s"]):
                self.stop(now, "person lost")
                return NEUTRAL
        lim = self.limits
        yaw = 0.0
        if person is not None and r.name in TRACKING:
            yaw = _clip(float(self.params["yaw_gain"]) * (person.cx - 0.5), lim["max_yaw"])
        if r.name == "DRONY":
            return Setpoint(pitch=-float(lim["max_pitch"]), maneuver=r.name)
        if r.name == "ORBIT":
            return Setpoint(roll=float(lim["max_roll"]), yaw=yaw, maneuver=r.name)
        if r.name == "FOLLOW":
            pitch = 0.0
            if person is not None and r.ref_scale:
                err = (r.ref_scale - person.scale) / r.ref_scale       # > 0: the person got smaller (farther)
                pitch = _clip(float(self.params["pitch_gain"]) * err, lim["max_pitch"])
            return Setpoint(pitch=pitch, yaw=yaw, maneuver=r.name)
        self.stop(now, "unknown manoeuvre")
        return NEUTRAL

    def status(self) -> Dict[str, Any]:
        r = self.running
        return {"running": None if r is None else {"name": r.name, "started": round(r.started, 3),
                                                    "ends": round(r.ends, 3)},
                "events": list(self.events[-10:])}
