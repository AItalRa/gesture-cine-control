"""SineControl: a single "sit down" (landing) signal from the body pose (MediaPipe Pose, 33 landmarks).

Author (``docs/GESTURES_SPEC.md``, decision 3): a signal for long range, when the palm is no longer
distinguishable: turn sideways to the drone -> extend the arm forward (at shoulder level) -> lower the arm
down; a squat is an optional reinforcement. This is a SEQUENCE (a pose finite-state machine),
not three independent gestures: a squat alone, turning sideways alone, or a lowered
arm alone mean nothing.

State machine: IDLE -> SIDEWAYS -> ARM_FORWARD -> ARM_DOWN -> CONFIRMING -> COOLDOWN
  * each step is held for N frames (up to ``max_gap_frames`` consecutive gaps are tolerated);
  * the next step must complete no later than ``step_timeout_frames`` + its hold
    after the previous one completes, otherwise the machine returns to IDLE;
  * walking/movement (pelvis x shift or a change of the ankle distance over the window)
    resets the machine; the ankle term counts only frames where both ankles are VISIBLE
    (``min_visibility``): ankles below the frame edge are extrapolated by MediaPipe and jump during a squat;
  * after the "arm down" step the machine waits ``squat_wait_frames``: a squat -> confidence with a bonus,
    otherwise the base confidence; the signal is emitted ONCE, then a ``cooldown_frames`` pause.
A false landing is more dangerous than a miss, so the thresholds are strict: holds, timeouts, reset on movement.

The result of ``update()`` is ``Gesture.SINE_LAND`` (once) or ``Gesture.NONE``; details are in
``last_result`` (confidence, squat, arm). ``VisionProcessor`` turns this into
``{'intent_name': 'EXECUTE_SINE_LAND', 'command': 'LAND', ...}``.

Coordinate system as in MediaPipe: x to the right, y DOWN (normalized to the frame), z is depth
(closer to the camera = smaller), the 4th column is visibility (optional). Knee angles and leg length
are computed in 3D if z is informative, otherwise in projection (without z a frontal squat is not recognized).
Dependencies: numpy only. ``mediapipe`` is NOT imported at module load (there is a duck-typing
converter of results and a lazy ``create_pose_landmarker`` with a clear error).
Thresholds were tuned on synthetic landmarks; they have NOT been verified on a real camera.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any, Deque, Dict, Optional

import numpy as np

from vision_engine.gesture_detector import Gesture
from vision_engine.pose_landmarks import (POSE_NUM_LANDMARKS, PoseLandmark, as_pose_array,  # noqa: F401 (re-export)
                                          pose_z_informative)

P = PoseLandmark


@dataclass
class SineControlConfig:
    # --- step holds (frames at ~30 fps) ---
    sideways_hold_frames: int = 8          # "sideways to the drone" >= 8 frames (~0.27 s)
    arm_forward_hold_frames: int = 8       # "arm extended forward at shoulder level" >= 8 frames
    arm_down_hold_frames: int = 8          # "arm lowered down" >= 8 frames
    max_gap_frames: int = 3                # frame gaps inside a step (pose blinking)
    step_timeout_frames: int = 60          # the next step completes within <= 2 s (+ its hold) after the previous one
    squat_wait_frames: int = 15            # after "arm down" wait for a squat up to 0.5 s, then emit the base signal
    squat_hold_frames: int = 6             # a squat counts as reinforcement if visible for >= 6 frames
    cooldown_frames: int = 90              # after the signal, a 3 s pause; a repeated landing is not emitted
    # --- movement / walking (resets the machine) ---
    motion_window: int = 10
    max_hip_motion: float = 0.25           # pelvis x shift over the window, in torso lengths
    max_ankle_sep_variation: float = 0.30  # change of the ankle distance over the window, in torso lengths;
                                           # only frames with both ankles visible count (clip DJI_20261105095429_0001_D:
                                           # the feet were below the frame in 100 % of the "sit down" frames, visibility
                                           # 0.04-0.4, and the extrapolated ankles jumped by 0.6-1.1 torso in the squat)
    # --- geometry (in torso lengths) ---
    min_visibility: float = 0.5
    max_torso_tilt_deg: float = 45.0       # the person is standing (torso ~ vertical)
    sideways_max_width_ratio: float = 0.35      # entering "sideways": shoulder AND hip width < 0.35 torso (frontal ~ 0.8 / 0.5)
    sideways_keep_max_width_ratio: float = 0.5  # while the arm moves, a turn of up to 0.5 is allowed
    arm_forward_min_reach: float = 0.6          # |dx wrist-shoulder| >= 0.6 torso (a straight arm in profile ~ 1.1;
                                                # was 0.8: the author's arm measured 0.65-0.8 torso from a low drone
                                                # camera, clip DJI_20261105095429_0001_D — bench.tune proposal)
    arm_forward_max_vertical: float = 0.3       # |dy wrist-shoulder| <= 0.3 torso: "at shoulder level"
    arm_forward_min_straightness: float = 0.85  # |shoulder->wrist| / (|shoulder->elbow| + |elbow->wrist|)
    arm_down_min_drop: float = 0.7              # wrist below the shoulder by >= 0.7 torso (a hanging arm ~ 1.1)
    arm_down_max_horizontal: float = 0.5        # and not moved sideways by more than 0.5 torso
    squat_max_knee_angle_deg: float = 120.0     # straight legs ~ 175 degrees
    squat_max_hip_height_ratio: float = 0.8     # (ankle y - pelvis y) / leg length; standing ~ 0.95-1.0
    # --- signal confidence ---
    base_confidence: float = 0.75          # the full sequence without a squat
    squat_confidence_bonus: float = 0.2    # + squat -> 0.95


def _angle_deg(a: np.ndarray, b: np.ndarray, c: np.ndarray, dims: int) -> float:
    """Angle at vertex b (degrees) between the rays b->a and b->c."""
    v1 = a[:dims] - b[:dims]
    v2 = c[:dims] - b[:dims]
    n1 = float(np.linalg.norm(v1))
    n2 = float(np.linalg.norm(v2))
    if n1 < 1e-9 or n2 < 1e-9:
        return 180.0
    cos_angle = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
    return float(np.degrees(np.arccos(cos_angle)))


class SineControl:
    """Finite-state machine of the "sit down" signal from the pose. See the module docstring."""

    STATE_IDLE = "IDLE"
    STATE_SIDEWAYS = "SIDEWAYS"
    STATE_ARM_FORWARD = "ARM_FORWARD"
    STATE_ARM_DOWN = "ARM_DOWN"
    STATE_CONFIRMING = "CONFIRMING"
    STATE_COOLDOWN = "COOLDOWN"
    STATES = (STATE_IDLE, STATE_SIDEWAYS, STATE_ARM_FORWARD, STATE_ARM_DOWN, STATE_CONFIRMING, STATE_COOLDOWN)

    GESTURE_COMMANDS: Dict[str, Optional[str]] = {Gesture.SINE_LAND: "LAND"}

    def __init__(self, config: Optional[SineControlConfig] = None):
        self.config = config if config is not None else SineControlConfig()
        self.last_features: Optional[Dict[str, Any]] = None
        self.last_predicates: Dict[str, Any] = {}
        self.last_result: Optional[Dict[str, Any]] = None  # details of the last signal
        self.is_moving: bool = False
        self._hip_x: Deque[float] = deque(maxlen=self.config.motion_window)
        self._ankle_sep: Deque[float] = deque(maxlen=self.config.motion_window)
        self._state = self.STATE_IDLE
        self._hold = 0            # consecutive frames of the current step (tolerating gaps)
        self._gap = 0             # consecutive gaps inside the step
        self._since_step = 0      # frames since the previous step completed (timeout / squat wait / cooldown)
        self._arm: Optional[str] = None
        self._squat_frames = 0

    # ------------------------------------------------------------------ state
    @property
    def state(self) -> str:
        return self._state

    def reset(self) -> None:
        self.last_features = None
        self.last_predicates = {}
        self.is_moving = False
        self._hip_x.clear()
        self._ankle_sep.clear()
        self._to_idle()

    def _to_idle(self) -> None:
        self._state = self.STATE_IDLE
        self._hold = 0
        self._gap = 0
        self._since_step = 0
        self._arm = None
        self._squat_frames = 0

    def _enter(self, state: str) -> None:
        self._state = state
        self._hold = 0
        self._gap = 0
        self._since_step = 0

    def required_frames(self, state: str) -> int:
        cfg = self.config
        return {self.STATE_SIDEWAYS: cfg.sideways_hold_frames,
                self.STATE_ARM_FORWARD: cfg.arm_forward_hold_frames,
                self.STATE_ARM_DOWN: cfg.arm_down_hold_frames}.get(state, 0)

    def hold_progress(self) -> Dict[str, Any]:
        """Current machine state and step hold progress (for telemetry/debugging)."""
        return {"state": self._state, "frames": self._hold, "required": self.required_frames(self._state),
                "since_step": self._since_step, "arm": self._arm, "squat_frames": self._squat_frames}

    def land_pose_held(self) -> Optional[bool]:
        """Whether the person is holding the final pose of the "sit down" signal in the CURRENT frame (from ``last_predicates``
        after ``update()``): the torso is still sideways (``sideways_keep``) and the same arm that gave the signal
        is lowered; a squat (reinforcement) does not interfere with the pose. Needed for landing confirmation (GESTURES_SPEC.md item 7):
        the confirmation timer runs while the pose is held.

        True means holding; False means left the pose (turned, raised the arm, is walking: ``is_moving``);
        None means there is no pose in the frame (not recognized, or the frame was given to the hand: ``VisionProcessor`` passed None).
        """
        pred = self.last_predicates
        if not pred or not pred.get("valid"):
            return None
        if self.is_moving:
            return False
        arm = (self.last_result or {}).get("arm")
        down = pred.get("arm_down", {})
        arm_down = bool(down.get(arm)) if arm else any(down.values())
        return bool(pred.get("sideways_keep") and arm_down)

    # --------------------------------------------------------------- geometry
    def features(self, pose: Any) -> Optional[Dict[str, Any]]:
        """Geometric features of the pose (normalized by torso length). None means the input is unusable."""
        arr = as_pose_array(pose)
        if arr is None:
            return None
        cfg = self.config
        xy = arr[:, :2]
        use_z = pose_z_informative(arr)
        dims = 3 if use_z else 2
        vis = arr[:, 3] if arr.shape[1] >= 4 else None

        def visible(*idx: int) -> bool:
            return True if vis is None else bool(np.all(vis[list(idx)] >= cfg.min_visibility))

        def dist(i: int, j: int, d: int = 2) -> float:
            return float(np.linalg.norm(arr[i, :d] - arr[j, :d]))

        shoulder_mid = (xy[P.LEFT_SHOULDER] + xy[P.RIGHT_SHOULDER]) / 2.0
        hip_mid = (xy[P.LEFT_HIP] + xy[P.RIGHT_HIP]) / 2.0
        torso = float(np.linalg.norm(shoulder_mid - hip_mid))
        if torso < 1e-6:
            return None
        torso_vec = shoulder_mid - hip_mid  # must point up in the image (y < 0)
        tilt = float(np.degrees(np.arctan2(abs(torso_vec[0]), -torso_vec[1]))) if torso_vec[1] < 0 else 180.0

        feats: Dict[str, Any] = {
            "use_z": use_z,
            "torso": torso,
            "hip_mid": hip_mid.copy(),
            "torso_tilt_deg": tilt,
            "shoulder_ratio": dist(P.LEFT_SHOULDER, P.RIGHT_SHOULDER) / torso,
            "hip_ratio": dist(P.LEFT_HIP, P.RIGHT_HIP) / torso,
            "ankle_sep": dist(P.LEFT_ANKLE, P.RIGHT_ANKLE) / torso,
            "ankles_visible": visible(P.LEFT_ANKLE, P.RIGHT_ANKLE),
            "rotation_visible": visible(P.LEFT_SHOULDER, P.RIGHT_SHOULDER, P.LEFT_HIP, P.RIGHT_HIP),
            "arms": {},
            "legs": {},
        }
        for side, (s, e, w) in (("left", (P.LEFT_SHOULDER, P.LEFT_ELBOW, P.LEFT_WRIST)),
                                ("right", (P.RIGHT_SHOULDER, P.RIGHT_ELBOW, P.RIGHT_WRIST))):
            v = xy[w] - xy[s]
            full = dist(s, e) + dist(e, w)
            feats["arms"][side] = {
                "reach": abs(float(v[0])) / torso,          # horizontal reach of the wrist from the shoulder
                "vertical_offset": abs(float(v[1])) / torso,  # |vertical offset| from shoulder level
                "drop": float(v[1]) / torso,                # wrist below the shoulder (positive means below)
                "straightness": dist(s, w) / full if full > 1e-9 else 0.0,
                "visible": visible(s, e, w),
            }
        knee_angles, hip_heights = [], []
        for h, k, a in ((P.LEFT_HIP, P.LEFT_KNEE, P.LEFT_ANKLE), (P.RIGHT_HIP, P.RIGHT_KNEE, P.RIGHT_ANKLE)):
            knee_angles.append(_angle_deg(arr[h], arr[k], arr[a], dims))
            leg_len = dist(h, k, dims) + dist(k, a, dims)
            hip_heights.append((float(arr[a, 1]) - float(arr[h, 1])) / leg_len if leg_len > 1e-9 else 0.0)
        feats["legs"] = {
            "knee_angle_deg": float(np.mean(knee_angles)),
            "hip_height_ratio": float(np.mean(hip_heights)),
            "visible": visible(P.LEFT_HIP, P.RIGHT_HIP, P.LEFT_KNEE, P.RIGHT_KNEE, P.LEFT_ANKLE, P.RIGHT_ANKLE),
        }
        return feats

    def predicates(self, pose: Any) -> Dict[str, Any]:
        """Step features for one frame: sideways, sideways_keep, arm_forward[side], arm_down[side], squat."""
        feats = self.features(pose)
        self.last_features = feats
        empty = {"valid": False, "upright": False, "sideways": False, "sideways_keep": False,
                 "arm_forward": {"left": False, "right": False}, "arm_down": {"left": False, "right": False},
                 "squat": False}
        if feats is None:
            return empty
        cfg = self.config
        upright = feats["torso_tilt_deg"] <= cfg.max_torso_tilt_deg
        width = max(feats["shoulder_ratio"], feats["hip_ratio"])
        pred: Dict[str, Any] = {
            "valid": True,
            "upright": upright,
            "sideways": bool(upright and feats["rotation_visible"] and width < cfg.sideways_max_width_ratio),
            "sideways_keep": bool(upright and feats["rotation_visible"] and width < cfg.sideways_keep_max_width_ratio),
            "arm_forward": {}, "arm_down": {},
        }
        for side, arm in feats["arms"].items():
            pred["arm_forward"][side] = bool(
                upright and arm["visible"]
                and arm["reach"] >= cfg.arm_forward_min_reach
                and arm["vertical_offset"] <= cfg.arm_forward_max_vertical
                and arm["straightness"] >= cfg.arm_forward_min_straightness)
            pred["arm_down"][side] = bool(
                upright and arm["visible"]
                and arm["drop"] >= cfg.arm_down_min_drop
                and arm["reach"] <= cfg.arm_down_max_horizontal)
        legs = feats["legs"]
        pred["squat"] = bool(upright and legs["visible"]
                             and legs["knee_angle_deg"] < cfg.squat_max_knee_angle_deg
                             and legs["hip_height_ratio"] < cfg.squat_max_hip_height_ratio)
        return pred

    # ------------------------------------------------------------- automaton
    def _update_motion(self, feats: Optional[Dict[str, Any]]) -> None:
        cfg = self.config
        self.is_moving = False
        if feats is None:
            self._hip_x.clear()
            self._ankle_sep.clear()
            return
        self._hip_x.append(float(feats["hip_mid"][0]))
        # An invisible ankle is extrapolated by MediaPipe (e.g. the feet are below the frame edge for a camera on the
        # ground): its position is noise and jumps when the person squats, so it does not take part in the filter.
        # With the feet out of frame walking is caught by the pelvis shift alone.
        self._ankle_sep.append(float(feats["ankle_sep"]) if feats.get("ankles_visible", True) else float("nan"))
        if len(self._hip_x) >= 2:
            hip_motion = float(np.ptp(self._hip_x)) / feats["torso"]
            seps = np.asarray(self._ankle_sep, dtype=float)
            seps = seps[np.isfinite(seps)]
            ankle_variation = float(np.ptp(seps)) if len(seps) >= 2 else 0.0
            self.is_moving = hip_motion > cfg.max_hip_motion or ankle_variation > cfg.max_ankle_sep_variation

    def _hold_step(self, matched: bool) -> bool:
        """Accounts for the step hold; True means the step is complete (held for the required number of frames)."""
        if matched:
            self._hold += 1
            self._gap = 0
        else:
            self._gap += 1
            if self._gap > self.config.max_gap_frames:
                self._hold = 0  # the hold starts over (the step timeout keeps running)
                self._gap = 0
        return self._hold >= self.required_frames(self._state)

    def update(self, pose: Any) -> str:
        """Processes a frame. Returns Gesture.SINE_LAND (once) or Gesture.NONE."""
        cfg = self.config
        pred = self.predicates(pose)
        self.last_predicates = pred
        self._update_motion(self.last_features)

        if self._state == self.STATE_COOLDOWN:
            self._since_step += 1
            if self._since_step >= cfg.cooldown_frames:
                self._to_idle()
            return Gesture.NONE

        if self.is_moving:
            self._to_idle()           # walking/movement: the sequence is reset
            return Gesture.NONE

        if self._state == self.STATE_IDLE:
            if pred["sideways"]:
                self._enter(self.STATE_SIDEWAYS)
                self._hold = 1
                if self._hold >= self.required_frames(self._state):
                    self._enter(self.STATE_ARM_FORWARD)
            return Gesture.NONE

        if self._state == self.STATE_SIDEWAYS:
            if not pred["sideways"]:
                self._gap += 1
                if self._gap > cfg.max_gap_frames:
                    self._to_idle()
                return Gesture.NONE
            self._hold += 1
            self._gap = 0
            if self._hold >= cfg.sideways_hold_frames:
                self._enter(self.STATE_ARM_FORWARD)
            return Gesture.NONE

        if self._state in (self.STATE_ARM_FORWARD, self.STATE_ARM_DOWN):
            self._since_step += 1
            if self._since_step > cfg.step_timeout_frames + self.required_frames(self._state):
                self._to_idle()       # the next step did not follow in time
                return Gesture.NONE
            if self._state == self.STATE_ARM_FORWARD:
                sides = [s for s, ok in pred["arm_forward"].items() if ok]
                matched = bool(sides) and pred["sideways_keep"]
                if matched:
                    feats = self.last_features or {}
                    arms = feats.get("arms", {})
                    self._arm = max(sides, key=lambda s: arms.get(s, {}).get("reach", 0.0))
                if self._hold_step(matched):
                    self._enter(self.STATE_ARM_DOWN)
                return Gesture.NONE
            # STATE_ARM_DOWN: the same arm that was extended
            down = pred["arm_down"]
            matched = bool(down.get(self._arm)) if self._arm else any(down.values())
            if self._hold_step(matched):
                self._enter(self.STATE_CONFIRMING)
                self._squat_frames = 0
            return Gesture.NONE

        if self._state == self.STATE_CONFIRMING:
            self._since_step += 1
            if pred["squat"]:
                self._squat_frames += 1
            squat = self._squat_frames >= cfg.squat_hold_frames
            if squat or self._since_step >= cfg.squat_wait_frames:
                confidence = cfg.base_confidence + (cfg.squat_confidence_bonus if squat else 0.0)
                self.last_result = {"confidence": float(min(confidence, 1.0)), "squat": bool(squat),
                                    "arm": self._arm}
                self._enter(self.STATE_COOLDOWN)
                return Gesture.SINE_LAND
            return Gesture.NONE

        return Gesture.NONE


# ----------------------------------------------------------------- MediaPipe
def pose_array_from_mediapipe(result_or_landmarks: Any, person_index: int = 0) -> Optional[np.ndarray]:
    """Converts a MediaPipe Pose result to an ndarray (33, 4) WITHOUT importing mediapipe.

    Duck typing is supported:
    * Tasks API: ``PoseLandmarkerResult.pose_landmarks``: a list of people, each a list
      ``NormalizedLandmark`` (x, y, z, visibility);
    * legacy Solutions API: an object with ``.pose_landmarks.landmark`` (``NormalizedLandmarkList``);
    * just a list of objects with attributes x, y[, z, visibility].
    Unusable input -> None.
    """
    obj = result_or_landmarks
    if obj is None:
        return None
    if hasattr(obj, "pose_landmarks"):
        obj = obj.pose_landmarks
    if hasattr(obj, "landmark"):
        obj = obj.landmark
    if obj is None:
        return None
    if isinstance(obj, (list, tuple)):
        if not obj:
            return None
        if not hasattr(obj[0], "x"):  # list of people
            if person_index >= len(obj):
                return None
            obj = obj[person_index]
            if hasattr(obj, "landmark"):
                obj = obj.landmark
    try:
        rows = []
        for lm in obj:
            visibility = getattr(lm, "visibility", None)
            rows.append((float(lm.x), float(lm.y), float(getattr(lm, "z", 0.0) or 0.0),
                         1.0 if visibility is None else float(visibility)))
    except (TypeError, AttributeError):
        return None
    arr = np.asarray(rows, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < POSE_NUM_LANDMARKS:
        return None
    return arr


def create_pose_landmarker(model_path: str, **options: Any):
    """Lazy import of the MediaPipe Tasks API. A clear error if the package is missing.

    ``model_path`` is the path to ``pose_landmarker_*.task``. The result of ``detect()`` /
    ``detect_for_video()`` is converted via :func:`pose_array_from_mediapipe`.
    """
    try:
        from mediapipe.tasks.python import vision as mp_vision
        from mediapipe.tasks.python.core.base_options import BaseOptions
    except ImportError as exc:
        raise ImportError(
            "SineControl: a real camera requires the mediapipe package "
            "(pip install mediapipe) and the pose_landmarker.task model; "
            "tests and simulation run on numpy only."
        ) from exc
    landmarker_options = mp_vision.PoseLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=model_path), **options)
    return mp_vision.PoseLandmarker.create_from_options(landmarker_options)
