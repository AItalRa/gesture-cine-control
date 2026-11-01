"""Landing confirmation for the "sit down" signal (SineControl): a shared state machine for ``MobileNode`` and ``MobileAppManager``.

Author's decision (``docs/GESTURES_SPEC.md``, item 7): the "sit down" signal is connected to the real landing command
ONLY with confirmation: landing after the signal is held, with the possibility of cancelling before descent starts.
A false landing is more dangerous than a miss, so any uncertainty is resolved in favor of cancelling.

State machine::

    IDLE --request(intent EXECUTE_SINE_LAND)--> PENDING --update(dt, pose_held, cancel)--> CONFIRMED | CANCELLED

* PENDING: the person must hold the final pose of the signal (sideways to the drone, arm lowered; a squat does not interfere).
  ``pose_held`` is given by ``SineControl.land_pose_held()``: True means holding, False means left the pose (turned,
  raised the arm, walked off), None means there is no pose in the frame (lost, or the frame was given to hand gestures).
* CONFIRMED: the pose was held for a total of ``confirm_seconds``; only after that does the node send ``SET_ACTION LAND``.
* CANCELLED: explicit cancel; per the author's decision (chat 01.11.2026) the cancel gesture is a WITHDRAWN LEFT FIST
  (the fist is shown and then lowered/unclenched: ``cancel='left_fist_withdrawn'``); as a safeguard any
  hand command gesture also cancels (``'hand_gesture'``). In addition: the pose is left/lost for longer than ``pose_grace_seconds``
  (``pose_left`` / ``pose_lost``), or ``pending_timeout_seconds`` expired without confirmation (``timeout``:
  a "blinking" pose must not accumulate the hold indefinitely).
After CONFIRMED/CANCELLED the machine goes back to IDLE; details are in the returned event and ``last_event``.

A repeated signal during PENDING changes nothing (``request()`` returns None); the timer is not reset
or extended. What to do with a signal after descent has started is up to the node (it ignores it).
The landing command does not interrupt video recording: ``land_command()`` carries ``keep_recording: True`` (the author's
requirement: recording runs continuously after takeoff, scenario changes do not stop it).
Dependencies: standard library only.
"""
from __future__ import annotations

from typing import Any, Dict, Optional

LAND_EVENT_TYPE = "LAND_EVENT"
EVENT_PENDING = "LAND_PENDING"
EVENT_CONFIRMED = "LAND_CONFIRMED"
EVENT_CANCELLED = "LAND_CANCELLED"
EVENT_TOUCHDOWN = "LAND_TOUCHDOWN"

CANCEL_LEFT_FIST_WITHDRAWN = "left_fist_withdrawn"  # left fist shown and withdrawn: the cancel gesture (author's decision)
CANCEL_HAND_GESTURE = "hand_gesture"   # a hand command gesture while waiting: a safeguard cancel
CANCEL_POSE_LEFT = "pose_left"         # left the pose (turned, raised the arm, walked off)
CANCEL_POSE_LOST = "pose_lost"         # the pose was missing from the frame for longer than the tolerance
CANCEL_TIMEOUT = "timeout"             # confirmation did not accumulate within the maximum time

_EPS = 1e-6  # accumulating dt over frames gives 1.9999999 instead of 2.0, so compare with a margin


def land_command(reason: str, **details: Any) -> Dict[str, Any]:
    """Landing command for the drone. ``keep_recording: True`` means do NOT stop video recording."""
    cmd: Dict[str, Any] = {"type": "SET_ACTION", "action": "LAND", "reason": reason, "keep_recording": True}
    cmd.update({k: v for k, v in details.items() if v is not None})
    return cmd


class LandConfirmation:
    """Landing confirmation timer with cancel before descent starts. See the module docstring."""

    CONFIRM_SECONDS = 3.0          # holding the final pose AFTER the signal before descent starts: 3 s per the
                                   # author's decision (chat 01.11.2026); landing can be cancelled the whole time (item 7)
    POSE_GRACE_SECONDS = 0.5       # the pose may "blink"/disappear (or a hand may take over the frame) for this long
                                   # without cancelling: ~15 frames at 30 fps; longer means cancel (session's choice)
    PENDING_TIMEOUT_SECONDS = 6.0  # confirmation wait limit (2 x CONFIRM_SECONDS, session's choice): with
                                   # a blinking pose the hold accumulates slowly, an infinite wait is unacceptable

    IDLE = "IDLE"
    PENDING = "PENDING"

    def __init__(self, confirm_seconds: Optional[float] = None, pose_grace_seconds: Optional[float] = None,
                 pending_timeout_seconds: Optional[float] = None):
        self.confirm_seconds = float(self.CONFIRM_SECONDS if confirm_seconds is None else confirm_seconds)
        self.pose_grace_seconds = float(self.POSE_GRACE_SECONDS if pose_grace_seconds is None
                                        else pose_grace_seconds)
        self.pending_timeout_seconds = float(self.PENDING_TIMEOUT_SECONDS if pending_timeout_seconds is None
                                             else pending_timeout_seconds)
        self.state = self.IDLE
        self.intent: Dict[str, Any] = {}
        self.held_seconds = 0.0      # total pose hold after the signal
        self.elapsed_seconds = 0.0   # time since the signal
        self.lost_seconds = 0.0      # consecutive time without holding the pose (False or None)
        self.last_miss: Optional[str] = None   # how the last "not holding" ended: pose_left / pose_lost
        self.last_event: Optional[Dict[str, Any]] = None

    # ----------------------------------------------------------------- state
    @property
    def pending(self) -> bool:
        return self.state == self.PENDING

    def reset(self) -> None:
        self.state = self.IDLE
        self.intent = {}
        self.held_seconds = 0.0
        self.elapsed_seconds = 0.0
        self.lost_seconds = 0.0
        self.last_miss = None

    def _event(self, name: str, reason: Optional[str] = None) -> Dict[str, Any]:
        event = {"type": LAND_EVENT_TYPE, "event": name, "reason": reason,
                 "held_seconds": round(self.held_seconds, 6), "elapsed_seconds": round(self.elapsed_seconds, 6),
                 "confidence": self.intent.get("confidence"), "squat": self.intent.get("squat"),
                 "arm": self.intent.get("arm")}
        self.last_event = event
        return event

    # --------------------------------------------------------------- actions
    def request(self, intent: Optional[Dict[str, Any]] = None) -> Optional[Dict[str, Any]]:
        """The "sit down" signal was received. Returns the LAND_PENDING event; if a wait is already in progress, None
        (a repeated signal does not touch the timer)."""
        if self.pending:
            return None
        self.reset()
        self.state = self.PENDING
        self.intent = dict(intent or {})
        return self._event(EVENT_PENDING)

    def cancel(self, reason: str) -> Optional[Dict[str, Any]]:
        """Cancel the wait (before descent starts). None if there was no wait."""
        if not self.pending:
            return None
        event = self._event(EVENT_CANCELLED, reason)
        self.reset()
        return event

    def update(self, dt: float, pose_held: Optional[bool], cancel: Optional[str] = None) -> Optional[Dict[str, Any]]:
        """One wait frame. Returns LAND_CONFIRMED / LAND_CANCELLED, otherwise None (waiting or IDLE).

        pose_held is the result of ``SineControl.land_pose_held()`` for this frame; cancel is the reason for an explicit cancel
        (for example, ``CANCEL_HAND_GESTURE``) or None.
        """
        if not self.pending:
            return None
        if cancel:
            return self.cancel(cancel)
        dt = max(float(dt), 0.0)
        self.elapsed_seconds += dt
        if pose_held is True:
            self.held_seconds += dt
            self.lost_seconds = 0.0
            self.last_miss = None
        else:
            self.lost_seconds += dt
            self.last_miss = CANCEL_POSE_LOST if pose_held is None else CANCEL_POSE_LEFT
            if self.lost_seconds > self.pose_grace_seconds + _EPS:
                return self.cancel(self.last_miss)
        if self.held_seconds + _EPS >= self.confirm_seconds:
            event = self._event(EVENT_CONFIRMED)
            self.reset()
            return event
        if self.elapsed_seconds > self.pending_timeout_seconds + _EPS:
            return self.cancel(CANCEL_TIMEOUT)
        return None

    def progress(self) -> Dict[str, Any]:
        """For telemetry/debugging."""
        return {"state": self.state, "held_seconds": self.held_seconds, "elapsed_seconds": self.elapsed_seconds,
                "lost_seconds": self.lost_seconds, "confirm_seconds": self.confirm_seconds}
