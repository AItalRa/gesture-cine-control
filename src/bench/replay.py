"""Offline run of landmarks through ``GestureDetector`` / ``SineControl`` / ``VisionProcessor``.

For every frame of the landmarks file the bench assembles the same inputs that the production code receives
(``LandmarkData`` per hand with ``side`` and ``confidence``; a pose (33, 4) with visibility) and runs three
engines in parallel on the same input:

* ``detector``  — a standalone ``GestureDetector.detect(hands, pose)``: "raw" gestures without the FSM
  (including COMMAND_MODE on every frame after a 3 s hold — events are grouped by their start);
* ``sine``      — a standalone ``SineControl.update(pose)``: the "land" signal without pausing on a hand;
* ``processor`` — ``VisionProcessor.process(dt, ...)``: the production FSM (PRE_COMMAND → COMMAND_READY → EXECUTE_*,
  SineControl paused when a hand is confidently detected).

The per-frame log contains the decisions, intermediate features (hand sizes, palm center, accumulated
ORBIT rotation, depth, DRONY path, ROCKET lift, FOLLOW frames, SineControl predicates and state,
FSM state) and DJI telemetry, if provided.

Two points without which an offline run is impossible/inaccurate:

1. ``GestureDetector`` counts the 3 s of COMMAND using ``time.time()``. The bench replaces the ``time`` module
   inside ``vision_engine.gesture_detector`` with a ``FrameClock`` (time = frame time) for the duration of the run.
   The ``vision_engine`` code is not changed. (Question for the author: it would be better to pass the frame time to ``detect()``.)
2. Hand side. It is most reliable to match a hand to the pose wrist (``side_source='pose'``, the default).
   Without a pose the MediaPipe label is used AS IS: on real output from a drone camera facing the person
   (clip DJI_20261105095429_0001_D, O4 Air Unit Pro, mediapipe 1.2.2) the label agreed with the pose side
   in 93 % of hands (3551 of 3812; 95 % with handedness score >= 0.9), so the "mirrored selfie" swap that the
   MediaPipe docs suggest is NOT needed for this setup. ``side_source='label-swapped'`` is kept for cameras
   that do mirror. The source of the side is written to the log (``*_side_source``).
"""
from __future__ import annotations

import csv
import json
import math
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, Iterator, List, Optional, Sequence, Tuple

import numpy as np

import vision_engine.gesture_detector as _gd_module
from vision_engine.gesture_detector import Gesture, GestureDetector
from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.pose_landmarks import PoseLandmark as P
from vision_engine.processor import VisionProcessor
from vision_engine.sine_control import SineControl, SineControlConfig

from bench.camera import CameraModel, ENGINE_DESIGN_FPS, effective_fps, fps_warning
from bench.landmarks import ClipHeader, FrameRecord, HandObs, read_jsonl
from bench.telemetry import Telemetry

SIDE_SOURCES = ("pose", "label", "label-swapped")
ENGINES = ("detector", "sine", "processor")
HAND_GESTURES = (Gesture.COMMAND_MODE, Gesture.DRONY, Gesture.ROCKET, Gesture.ORBIT, Gesture.FOLLOW)


# ------------------------------------------------------------------ clock
class FrameClock:
    """Replacement of ``time`` for the detector: ``time()`` returns the time of the current frame."""

    def __init__(self, t: float = 0.0):
        self.t = float(t)

    def time(self) -> float:
        return self.t


@contextmanager
def patched_clock(clock: FrameClock) -> Iterator[FrameClock]:
    """For the duration of the block ``vision_engine.gesture_detector.time`` → ``clock`` (all detector instances)."""
    original = _gd_module.time
    _gd_module.time = clock  # type: ignore[assignment]
    try:
        yield clock
    finally:
        _gd_module.time = original  # type: ignore[assignment]


# ------------------------------------------------------------------ config
class OverrideError(ValueError):
    pass


def detector_param_names() -> List[str]:
    return sorted(n for n in vars(GestureDetector) if n.isupper() and not n.startswith("_"))


def sine_param_names() -> List[str]:
    return sorted(SineControlConfig.__dataclass_fields__)


def apply_detector_overrides(detector: GestureDetector, overrides: Dict[str, Any]) -> None:
    """Sets constants on the INSTANCE (the class and the code are not changed)."""
    valid = set(detector_param_names())
    for k, v in overrides.items():
        if k not in valid:
            raise OverrideError(f"unknown GestureDetector constant: {k!r}; available: {', '.join(sorted(valid))}")
        default = getattr(GestureDetector, k)
        setattr(detector, k, type(default)(v) if isinstance(default, (int, float)) and not isinstance(default, bool) else v)


def make_sine_config(overrides: Dict[str, Any]) -> SineControlConfig:
    valid = set(sine_param_names())
    cfg = SineControlConfig()
    for k, v in overrides.items():
        if k not in valid:
            raise OverrideError(f"unknown SineControlConfig parameter: {k!r}; available: {', '.join(sorted(valid))}")
        default = getattr(cfg, k)
        setattr(cfg, k, type(default)(v))
    return cfg


def frame_scale_overrides(ratio: float) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Rescaling of the in-frames constants to a different frame rate: ratio = eff_fps / 30."""
    det: Dict[str, Any] = {}
    for name in detector_param_names():
        if name.endswith("_FRAMES"):
            det[name] = max(1, int(round(getattr(GestureDetector, name) * ratio)))
    sine: Dict[str, Any] = {}
    cfg = SineControlConfig()
    for name in sine_param_names():
        if name.endswith("_frames") or name == "motion_window":
            sine[name] = max(1, int(round(getattr(cfg, name) * ratio)))
    return det, sine


@dataclass
class ReplayConfig:
    engines: Tuple[str, ...] = ENGINES
    side_source: str = "pose"
    detector_overrides: Dict[str, Any] = field(default_factory=dict)
    sine_overrides: Dict[str, Any] = field(default_factory=dict)
    camera: Optional[CameraModel] = None     # provides ORBIT_FOCAL_NORMALIZED if the user did not set it
    fps: Optional[float] = None              # override the header fps
    fps_scale: bool = False                  # scale the in-frames constants to the effective fps
    aspect_correct: bool = False             # y → y·h/w (isotropic units); by default as in flight — off
    min_hand_score: float = 0.0              # hands with a handedness score below this are dropped
    merge_gap_s: float = 0.5                 # a repeat of the same gesture within this window is not a new event
    pose_match_max_torso: float = 0.6        # matching a hand to a pose wrist (as in the detector)
    processor_confidence: float = VisionProcessor.DEFAULT_CONFIDENCE_THRESHOLD

    def resolved_detector_overrides(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        if self.camera is not None:
            out.update(self.camera.detector_overrides())
        out.update(self.detector_overrides)
        return out


# --------------------------------------------------------------- inputs
def _opposite(side: str) -> str:
    return "right" if side == "left" else "left"


def _label_side(label: str) -> Optional[str]:
    lab = (label or "").strip().lower()
    return lab if lab in ("left", "right") else None


def match_hands_to_pose(hands: Sequence[HandObs], pose: Optional[np.ndarray], max_torso: float = 0.6,
                        min_visibility: float = 0.5) -> List[Optional[str]]:
    """Person side for each hand by the nearest pose wrist (greedy, no repeats). None — not matched."""
    n = len(hands)
    result: List[Optional[str]] = [None] * n
    if pose is None or n == 0:
        return result
    vis = pose[:, 3] if pose.shape[1] > 3 else np.ones(pose.shape[0])
    shoulder_mid = (pose[P.LEFT_SHOULDER, :2] + pose[P.RIGHT_SHOULDER, :2]) / 2.0
    hip_mid = (pose[P.LEFT_HIP, :2] + pose[P.RIGHT_HIP, :2]) / 2.0
    torso = float(np.linalg.norm(shoulder_mid - hip_mid))
    if torso < 1e-6:
        return result
    wrists = {"left": P.LEFT_WRIST, "right": P.RIGHT_WRIST}
    pairs = []
    for i, h in enumerate(hands):
        hw = h.lm[0, :2]
        for side, idx in wrists.items():
            if vis[idx] < min_visibility:
                continue
            d = float(np.linalg.norm(hw - pose[idx, :2]))
            if d <= max_torso * torso:
                pairs.append((d, i, side))
    used_hands, used_sides = set(), set()
    for d, i, side in sorted(pairs):
        if i in used_hands or side in used_sides:
            continue
        result[i] = side
        used_hands.add(i)
        used_sides.add(side)
    return result


def assign_sides(hands: Sequence[HandObs], pose: Optional[np.ndarray], cfg: ReplayConfig) -> List[Tuple[str, str]]:
    """[(side, source)] for each hand. source: pose | label | label-swapped | fallback."""
    out: List[Tuple[Optional[str], str]] = []
    by_pose = match_hands_to_pose(hands, pose, cfg.pose_match_max_torso) if cfg.side_source == "pose" else [None] * len(hands)
    for i, h in enumerate(hands):
        lab = _label_side(h.label)
        if cfg.side_source == "pose" and by_pose[i] is not None:
            out.append((by_pose[i], "pose"))
        elif cfg.side_source == "label-swapped" and lab is not None:
            out.append((_opposite(lab), "label-swapped"))
        elif lab is not None:
            out.append((lab, "label"))            # 'label', or 'pose' without a usable pose
        else:
            out.append((None, "unknown"))
    # two hands on one side: the more confident one stays, the second goes to the free side
    sides = [s for s, _ in out]
    for side in ("left", "right"):
        idx = [i for i, s in enumerate(sides) if s == side]
        if len(idx) > 1:
            idx.sort(key=lambda i: -hands[i].score)
            for i in idx[1:]:
                free = _opposite(side)
                if free not in sides:
                    sides[i] = free
                    out[i] = (free, out[i][1] + "+reassigned")
                else:
                    sides[i] = None
                    out[i] = (None, out[i][1] + "+dropped")
    final: List[Tuple[str, str]] = []
    for (s, src) in out:
        final.append((s if s is not None else "unknown", src))
    return final


def frame_inputs(rec: FrameRecord, cfg: ReplayConfig, aspect: float = 1.0
                 ) -> Tuple[List[LandmarkData], Optional[np.ndarray], List[Dict[str, Any]]]:
    """FrameRecord → (LandmarkData hands, pose (33,4) | None, hand descriptions for the log)."""
    pose = None if rec.pose is None else rec.pose.engine_array().copy()
    hands = [h for h in rec.hands if h.score >= cfg.min_hand_score]
    if cfg.aspect_correct and aspect > 0:
        if pose is not None:
            pose[:, 1] = pose[:, 1] / aspect
        hands = [HandObs(h.label, h.score, np.column_stack([h.lm[:, 0], h.lm[:, 1] / aspect, h.lm[:, 2]]), h.world)
                 for h in hands]
    sides = assign_sides(hands, pose, cfg)
    lds: List[LandmarkData] = []
    meta: List[Dict[str, Any]] = []
    for h, (side, src) in zip(hands, sides):
        if side == "unknown":
            meta.append({"label": h.label, "score": h.score, "side": side, "side_source": src, "used": False})
            continue
        lds.append(LandmarkData(np.array(h.lm, dtype=float, copy=True), side=side, confidence=h.score))
        meta.append({"label": h.label, "score": h.score, "side": side, "side_source": src, "used": True})
    return lds, pose, meta


# ----------------------------------------------------------------- events
@dataclass
class Event:
    t_s: float
    frame: int
    engine: str                 # detector | sine | processor
    gesture: str                # COMMAND_MODE | DRONY | ROCKET | ORBIT | FOLLOW | SINE_LAND | TRACKING
    details: Dict[str, Any] = field(default_factory=dict)

    def to_json(self) -> Dict[str, Any]:
        return {"t_s": round(self.t_s, 4), "frame": self.frame, "engine": self.engine, "gesture": self.gesture,
                "details": _jsonable(self.details)}


def intent_to_gesture(intent: Dict[str, Any]) -> Optional[str]:
    name = str(intent.get("intent_name", ""))
    if name == "COMMAND_MODE_ENTERED":
        return Gesture.COMMAND_MODE
    if name.startswith("EXECUTE_"):
        return name[len("EXECUTE_"):]
    if name == "INTENT_ACTIVATE_TRACKING":
        return "TRACKING"
    return None


class EventGrouper:
    """Groups per-frame firings into events by their start: the same gesture within merge_gap_s is a continuation."""

    def __init__(self, merge_gap_s: float):
        self.gap = merge_gap_s
        self._last: Dict[Tuple[str, str], float] = {}

    def onset(self, engine: str, gesture: str, t_s: float) -> bool:
        key = (engine, gesture)
        last = self._last.get(key)
        self._last[key] = t_s
        return last is None or (t_s - last) > self.gap


# ---------------------------------------------------------------- features
def _hand_features(det: GestureDetector, h: Optional[LandmarkData], prefix: str) -> Dict[str, Any]:
    if h is None:
        return {f"{prefix}_present": False}
    rec = det._hand_record(h)
    lm = h.landmarks
    out = {f"{prefix}_present": True, f"{prefix}_score": round(float(h.confidence), 3),
           f"{prefix}_size": round(float(rec["size"]), 5),
           f"{prefix}_palm_x": round(float(rec["palm_center"][0]), 5),
           f"{prefix}_palm_y": round(float(rec["palm_center"][1]), 5),
           f"{prefix}_wrist_x": round(float(lm[0, 0]), 5), f"{prefix}_wrist_y": round(float(lm[0, 1]), 5),
           f"{prefix}_fist": bool(rec["is_fist"]), f"{prefix}_open": bool(det._is_hand_open(rec)),
           f"{prefix}_flat": bool(det._is_flat_palm(rec)), f"{prefix}_index_up": bool(det._is_index_up(rec)),
           f"{prefix}_tilt_deg": round(float(det._hand_axis_tilt_deg(lm)), 1)}
    # palm orientation: "up" (current main) and "down" (the author's decision no. 5, appears in the detector later)
    out[f"{prefix}_palm_up"] = det._palm_facing_up(rec) if hasattr(det, "_palm_facing_up") else None
    out[f"{prefix}_palm_down"] = det._palm_facing_down(rec) if hasattr(det, "_palm_facing_down") else None
    return out


def _detector_state(det: GestureDetector, left: Optional[LandmarkData], right: Optional[LandmarkData],
                    clock: FrameClock) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    n = len(det.drony_points)
    out["drony_n"] = n
    if n >= 2:
        pts = np.array(det.drony_points)
        hand = float(np.median(det.drony_sizes)) if det.drony_sizes else 0.0
        disp = pts[-1] - pts[0]
        path = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        out["drony_disp_hand"] = round(float(np.linalg.norm(disp)) / hand, 3) if hand > 0 else None
        out["drony_angle_deg"] = round(float(np.degrees(np.arctan2(abs(disp[1]), abs(disp[0])))), 1)
        out["drony_straightness"] = round(float(np.linalg.norm(disp)) / path, 3) if path > 1e-9 else None
        if left is not None and hand > 0:
            fist = det._palm_center(left.landmarks)
            out["drony_approach_hand"] = round(float(np.linalg.norm(pts[0] - fist) - np.linalg.norm(pts[-1] - fist)) / hand, 3)
    out["orbit_n"] = len(det.orbit_points)
    out["orbit_rotation_image_turns"] = round(float(det.orbit_rotation) / (2 * math.pi), 3)
    out["orbit_depth_range_hand"] = round(float(det.orbit_depth_range), 3)
    out["orbit_axis_ratio"] = round(float(getattr(det, "orbit_axis_ratio", 0.0)), 3)
    out["orbit_step_ratio"] = round(float(det.orbit_step_ratio), 3) if math.isfinite(det.orbit_step_ratio) else None
    start = det.rocket_start
    out["rocket_frames"] = None if start is None else int(start["frames"])
    out["rocket_rise"] = None if (start is None or right is None) else round(float(start["y"] - right.landmarks[0, 1]), 4)
    out["follow_frames"] = int(det.follow_frames)
    out["follow_grace"] = int(det.follow_grace)
    cst = det.command_mode_start_time
    out["command_hold_s"] = None if cst is None else round(clock.t - cst, 3)
    out["cooldowns"] = dict(det.cooldowns) if det.cooldowns else None
    info = det.last_info
    out["left_fist"] = info.get("left_fist")
    out["left_fist_raised"] = info.get("left_fist_raised")
    out["pose_available"] = info.get("pose_available")
    return out


def _sine_state(sine: SineControl) -> Dict[str, Any]:
    prog = sine.hold_progress()
    pred = sine.last_predicates or {}
    feats = sine.last_features or {}
    out: Dict[str, Any] = {"sine_state": prog["state"], "sine_hold": prog["frames"], "sine_required": prog["required"],
                           "sine_since_step": prog["since_step"], "sine_arm": prog["arm"],
                           "sine_moving": bool(sine.is_moving), "sine_valid": bool(pred.get("valid", False)),
                           "sine_upright": bool(pred.get("upright", False)),
                           "sine_sideways": bool(pred.get("sideways", False)),
                           "sine_sideways_keep": bool(pred.get("sideways_keep", False)),
                           "sine_squat": bool(pred.get("squat", False))}
    for side in ("left", "right"):
        out[f"sine_arm_forward_{side[0]}"] = bool((pred.get("arm_forward") or {}).get(side, False))
        out[f"sine_arm_down_{side[0]}"] = bool((pred.get("arm_down") or {}).get(side, False))
    if feats:
        out["sine_torso"] = round(float(feats["torso"]), 4)
        out["sine_torso_tilt_deg"] = round(float(feats["torso_tilt_deg"]), 1)
        out["sine_width_ratio"] = round(float(max(feats["shoulder_ratio"], feats["hip_ratio"])), 3)
        for side in ("left", "right"):
            arm = feats["arms"].get(side, {})
            out[f"sine_reach_{side[0]}"] = round(float(arm.get("reach", 0.0)), 3)
            out[f"sine_drop_{side[0]}"] = round(float(arm.get("drop", 0.0)), 3)
            out[f"sine_straight_{side[0]}"] = round(float(arm.get("straightness", 0.0)), 3)
        out["sine_knee_deg"] = round(float(feats["legs"]["knee_angle_deg"]), 1)
        out["sine_hip_height"] = round(float(feats["legs"]["hip_height_ratio"]), 3)
        out["sine_ankles_visible"] = bool(feats.get("ankles_visible", True))
    return out


def _jsonable(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return [_jsonable(v) for v in obj.tolist()]
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj


# ----------------------------------------------------------------- replay
@dataclass
class ReplayResult:
    header: ClipHeader
    config: Dict[str, Any]
    rows: List[Dict[str, Any]]
    events: List[Event]
    warnings: List[str] = field(default_factory=list)
    eff_fps: Optional[float] = None

    def events_of(self, engine: str) -> List[Event]:
        return [e for e in self.events if e.engine == engine]

    def summary(self) -> Dict[str, Any]:
        counts: Dict[str, Dict[str, int]] = {}
        for e in self.events:
            counts.setdefault(e.engine, {})
            counts[e.engine][e.gesture] = counts[e.engine].get(e.gesture, 0) + 1
        n = len(self.rows)
        return {"clip": self.header.name, "frames": n, "eff_fps": self.eff_fps,
                "frames_with_hands": sum(1 for r in self.rows if r.get("n_hands", 0) > 0),
                "frames_with_pose": sum(1 for r in self.rows if r.get("pose_present")),
                "events": counts, "warnings": list(self.warnings)}


class Replayer:
    """One run (new engine instances on every ``run`` call)."""

    def __init__(self, cfg: Optional[ReplayConfig] = None):
        self.cfg = cfg or ReplayConfig()

    def _build(self, det_overrides: Dict[str, Any], sine_overrides: Dict[str, Any]
               ) -> Tuple[Optional[GestureDetector], Optional[SineControl], Optional[VisionProcessor]]:
        det = sine = proc = None
        if "detector" in self.cfg.engines:
            det = GestureDetector()
            apply_detector_overrides(det, det_overrides)
        if "sine" in self.cfg.engines:
            sine = SineControl(make_sine_config(sine_overrides))
        if "processor" in self.cfg.engines:
            proc = VisionProcessor(self.cfg.processor_confidence, sine_control=SineControl(make_sine_config(sine_overrides)))
            apply_detector_overrides(proc.gesture_detector, det_overrides)
        return det, sine, proc

    def run(self, header: ClipHeader, frames: Sequence[FrameRecord], telemetry: Optional[Telemetry] = None,
            keep_rows: bool = True) -> ReplayResult:
        cfg = self.cfg
        warnings: List[str] = []
        fps = cfg.fps or header.fps
        step = header.step
        if fps is None and len(frames) >= 2:
            dts = np.diff([f.t_s for f in frames])
            fps = float(1.0 / np.median(dts)) * step if np.median(dts) > 0 else None
        eff = effective_fps(fps, step)
        w = fps_warning(eff)
        if w:
            warnings.append(w)
        det_over = cfg.resolved_detector_overrides()
        sine_over = dict(cfg.sine_overrides)
        if cfg.fps_scale and eff:
            d_scaled, s_scaled = frame_scale_overrides(eff / ENGINE_DESIGN_FPS)
            det_over = {**d_scaled, **det_over}
            sine_over = {**s_scaled, **sine_over}
        aspect = 1.0
        if header.source.get("width") and header.source.get("height"):
            aspect = float(header.source["width"]) / float(header.source["height"])
        det, sine, proc = self._build(det_over, sine_over)
        grouper = EventGrouper(cfg.merge_gap_s)
        rows: List[Dict[str, Any]] = []
        events: List[Event] = []
        clock = FrameClock(frames[0].t_s if frames else 0.0)
        default_dt = 1.0 / eff if eff else 1.0 / ENGINE_DESIGN_FPS
        prev_t: Optional[float] = None
        with patched_clock(clock):
            for rec in frames:
                clock.t = rec.t_s
                dt = default_dt if prev_t is None else max(rec.t_s - prev_t, 1e-6)
                prev_t = rec.t_s
                hands, pose, meta = frame_inputs(rec, cfg, aspect)
                left = next((h for h in hands if h.side == "left"), None)
                right = next((h for h in hands if h.side == "right"), None)
                row: Dict[str, Any] = {"frame": rec.frame, "t_s": round(rec.t_s, 4), "dt": round(dt, 4),
                                       "n_hands": len(hands), "n_hands_raw": len(rec.hands),
                                       "pose_present": pose is not None,
                                       "pose_vis_mean": None if pose is None else round(float(pose[:, 3].mean()), 3),
                                       "hands_meta": meta}
                if det is not None:
                    gesture = det.detect(hands, pose=pose)
                    row["det_gesture"] = gesture
                    row.update(_hand_features(det, left, "l"))
                    row.update(_hand_features(det, right, "r"))
                    row.update(_detector_state(det, left, right, clock))
                    if gesture != Gesture.NONE:
                        row["det_info"] = _jsonable(dict(det.last_gesture_info))
                        if grouper.onset("detector", gesture, rec.t_s):
                            events.append(Event(rec.t_s, rec.frame, "detector", gesture, dict(det.last_gesture_info)))
                if sine is not None:
                    sg = sine.update(pose)
                    row["sine_gesture"] = sg
                    row.update(_sine_state(sine))
                    if sg != Gesture.NONE:
                        row["sine_info"] = _jsonable(dict(sine.last_result or {}))
                        if grouper.onset("sine", sg, rec.t_s):
                            events.append(Event(rec.t_s, rec.frame, "sine", sg, dict(sine.last_result or {})))
                if proc is not None:
                    intent = proc.process(dt, {"noise_level": 0.0}, visual_input=hands, pose_input=pose)
                    row["fsm_state"] = proc.state
                    row["fsm_timer"] = round(float(proc.timer), 3)
                    row["fsm_sine_state"] = proc.sine_control.state
                    if intent:
                        row["intent"] = str(intent.get("intent_name"))
                        row["intent_details"] = _jsonable({k: v for k, v in intent.items() if k != "intent_name"})
                        g = intent_to_gesture(intent)
                        if g and grouper.onset("processor", g, rec.t_s):
                            events.append(Event(rec.t_s, rec.frame, "processor", g, dict(intent)))
                if telemetry is not None:
                    row.update(telemetry.join(rec.frame, rec.t_s))
                if keep_rows:
                    rows.append(row)
        config = {"engines": list(cfg.engines), "side_source": cfg.side_source, "detector_overrides": det_over,
                  "sine_overrides": sine_over, "fps": fps, "step": step, "eff_fps": eff, "fps_scale": cfg.fps_scale,
                  "aspect_correct": cfg.aspect_correct, "min_hand_score": cfg.min_hand_score,
                  "merge_gap_s": cfg.merge_gap_s,
                  "camera": None if cfg.camera is None else cfg.camera.to_json()}
        return ReplayResult(header=header, config=config, rows=rows, events=events, warnings=warnings, eff_fps=eff)


def replay_file(landmarks_path: str, cfg: Optional[ReplayConfig] = None, telemetry: Optional[Telemetry] = None,
                keep_rows: bool = True) -> ReplayResult:
    header, frames = read_jsonl(landmarks_path)
    return Replayer(cfg).run(header, frames, telemetry, keep_rows=keep_rows)


# ------------------------------------------------------------------ output
def write_replay_jsonl(result: ReplayResult, path: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps({"type": "replay_header", "clip": result.header.to_json(), "config": _jsonable(result.config),
                            "summary": _jsonable(result.summary())}, ensure_ascii=False) + "\n")
        for e in result.events:
            f.write(json.dumps({"type": "event", **e.to_json()}, ensure_ascii=False) + "\n")
        for r in result.rows:
            f.write(json.dumps({"type": "row", **_jsonable(r)}, ensure_ascii=False, separators=(",", ":")) + "\n")


def write_replay_csv(result: ReplayResult, path: str) -> None:
    """Flat CSV of the per-frame log (dicts/lists as JSON strings)."""
    cols: List[str] = []
    seen = set()
    for r in result.rows:
        for k in r:
            if k not in seen:
                seen.add(k)
                cols.append(k)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in result.rows:
            w.writerow([_cell(r.get(c)) for c in cols])


def _cell(v: Any) -> Any:
    if v is None:
        return ""
    if isinstance(v, (dict, list, tuple)):
        return json.dumps(_jsonable(v), ensure_ascii=False)
    if isinstance(v, bool):
        return int(v)
    return v


def parse_overrides(items: Iterable[str]) -> Dict[str, Any]:
    """``NAME=VALUE`` → dict (numbers are converted: int/float/bool)."""
    out: Dict[str, Any] = {}
    for item in items or ():
        if "=" not in item:
            raise OverrideError(f"expected NAME=VALUE, got {item!r}")
        k, v = item.split("=", 1)
        out[k.strip()] = _parse_value(v.strip())
    return out


def _parse_value(v: str) -> Any:
    low = v.lower()
    if low in ("true", "false"):
        return low == "true"
    try:
        return int(v)
    except ValueError:
        pass
    try:
        return float(v)
    except ValueError:
        return v
