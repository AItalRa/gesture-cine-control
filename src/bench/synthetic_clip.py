"""Synthetic "clip" for bench self-checks and tests without MediaPipe: landmarks + labels.

Assembled from the generators ``tests/synthetic_hands.py`` and ``tests/synthetic_pose.py`` (numpy only)
in the ``bench.landmarks`` format: handedness is written as MediaPipe returned it on a real drone-camera
frame facing the person (clip DJI_20261105095429_0001_D: the person's left hand → label "Left", 93 % of
hands agree with the pose side), so that the "label → side from pose / from the label" path is exercised.
``mirrored_labels=True`` writes the opposite labels (a camera that mirrors the picture).

Scenario (30 fps): silence → COMMAND (fist 3.5 s) → ORBIT → silence → COMMAND → DRONY → … → ROCKET →
… → FOLLOW → silence → SINE_LAND (sideways → arm forward → down → squat) → negatives
(walking, waving an open palm, standing sideways without an arm). A label interval for each gesture.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Optional, Sequence, Tuple

import numpy as np

from bench.landmarks import ClipHeader, FrameRecord, HandObs, PoseObs
from vision_engine.mediapipe_engine import LandmarkData

FIST_XY = (0.62, 0.12)          # raised left fist (above the pose shoulder of make_pose())
ORBIT_CENTER = (0.45, 0.12)
DRONY_START, DRONY_END = (0.90, 0.40), (0.72, 0.22)
ROCKET_X, ROCKET_Y0, ROCKET_Y1 = 0.42, 0.26, 0.04


def _gen():
    from tests import synthetic_hands as H, synthetic_pose as Pz  # lazy import of the test generators
    return H, Pz


def mediapipe_label_for_side(side: str, mirrored: bool = False) -> str:
    """MediaPipe label for the person's side. On a real drone camera facing the person the label equals the
    person's side (verified 05.11.2026, see the module docstring); ``mirrored`` → the opposite label."""
    if mirrored:
        return "Right" if side == "left" else "Left"
    return "Left" if side == "left" else "Right"


def hand_obs(h: LandmarkData, score: float = 0.95, mirrored: bool = False) -> HandObs:
    return HandObs(label=mediapipe_label_for_side(h.side, mirrored), score=score,
                   lm=np.array(h.landmarks, dtype=float, copy=True))


def pose_obs(arr: Optional[np.ndarray]) -> Optional[PoseObs]:
    if arr is None:
        return None
    a = np.asarray(arr, dtype=float)
    if a.shape[1] == 4:
        a = np.hstack([a, np.ones((a.shape[0], 1))])
    return PoseObs(lm=a)


@dataclass
class Segment:
    name: str                       # label name (gesture) or 'none'
    frames: List[Tuple[List[LandmarkData], Optional[np.ndarray]]]
    label: Optional[str] = None     # which gesture to label (None — negative)


def _pose_for(hands: Sequence[LandmarkData], right_z: Optional[float] = None) -> np.ndarray:
    _, Pz = _gen()
    pose = Pz.make_pose()
    for h in hands:
        pose = Pz.attach_hand(pose, h.side, h.landmarks[0, :2], z=right_z if h.side == "right" else None)
    return pose


def seg_silence(n: int, name: str = "silence") -> Segment:
    _, Pz = _gen()
    return Segment(name, [([], Pz.make_pose()) for _ in range(n)])


def seg_fist(n: int) -> Segment:
    H, _ = _gen()
    hl = H.fist(FIST_XY)
    return Segment("command", [([hl], _pose_for([hl])) for _ in range(n)], label="COMMAND_MODE")


def seg_orbit(n: int = 40, R: float = 0.15, D: float = 1.0, S: float = 0.08, f: float = 0.8,
              size_noise: float = 0.0, pos_noise: float = 0.0, seed: int = 0) -> Segment:
    """Horizontal hand circle with the index finger up next to the fist (depth from the apparent size)."""
    H, _ = _gen()
    rng = np.random.default_rng(seed)
    hl = H.fist(FIST_XY)
    frames = []
    for th in np.linspace(0.0, 2 * np.pi, n):
        depth = D + R * np.sin(th)
        size = f * S / depth * (1.0 + rng.normal(0.0, size_noise))
        x = ORBIT_CENTER[0] + f * R * np.cos(th) / depth + rng.normal(0.0, pos_noise)
        y = ORBIT_CENTER[1] + rng.normal(0.0, pos_noise)
        hr = H.index_up((x, y), size=size)
        frames.append(([hl, hr], _pose_for([hl, hr], right_z=f * R * np.sin(th) / D)))
    return Segment("orbit", frames, label="ORBIT")


def seg_drony(n: int = 20) -> Segment:
    H, _ = _gen()
    hl = H.fist(FIST_XY)
    direction = np.array(DRONY_END) - np.array(DRONY_START)
    frames = []
    for t in np.linspace(0.0, 1.0, n):
        c = (DRONY_START[0] + t * direction[0], DRONY_START[1] + t * direction[1])
        hr = H.flat_palm(c, direction)
        frames.append(([hl, hr], _pose_for([hl, hr])))
    return Segment("drony", frames, label="DRONY")


def rocket_palm_normal() -> Tuple[float, float, float]:
    """Which way the ROCKET palm faces in the CURRENT detector: down (the author's decision no. 5, ``_palm_facing_down``)
    or up (the previous implementation). The synthetic data adapts so that the bench works with both versions."""
    from vision_engine.gesture_detector import GestureDetector
    return (0.0, 1.0, 0.0) if hasattr(GestureDetector, "_palm_facing_down") else (0.0, -1.0, 0.0)


def seg_rocket(n: int = 20) -> Segment:
    H, _ = _gen()
    hl = H.fist(FIST_XY)
    palm = rocket_palm_normal()
    frames = []
    for t in np.linspace(0.0, 1.0, n):
        hr = H.make_hand((ROCKET_X, ROCKET_Y0 + t * (ROCKET_Y1 - ROCKET_Y0)), point=(0, 0, -1), palm=palm)   # fingers at the drone
        frames.append(([hl, hr], _pose_for([hl, hr])))
    return Segment("rocket", frames, label="ROCKET")


def seg_follow(n: int = 36) -> Segment:
    """FOLLOW (05.11.2026): the right fist in front of the chest held ~1 s next to the raised left fist."""
    H, _ = _gen()
    hl = H.fist(FIST_XY)
    hr = H.fist((FIST_XY[0] - 0.2, FIST_XY[1] + 0.20), side="right")   # wrist between the shoulders and the hips
    return Segment("follow", [([hl, hr], _pose_for([hl, hr])) for _ in range(n)], label="FOLLOW")


def seg_sine_land(n_side: int = 25, n_fwd: int = 10, n_down: int = 10, n_tail: int = 20, squat: bool = True) -> Segment:
    """'Land': sideways (a pause ≥ motion_window + hold: the turn itself from the frontal position changes
    the distance between the ankles and counts as motion — the state machine resets until the window clears),
    then arm forward, down, squat."""
    _, Pz = _gen()
    frames = []
    frames += [([], Pz.make_pose(yaw_deg=90.0)) for _ in range(n_side)]
    frames += [([], Pz.make_pose(yaw_deg=90.0, arm_angles_deg=(0.0, 8.0), arm_swing_deg=(90.0, 0.0))) for _ in range(n_fwd)]
    frames += [([], Pz.make_pose(yaw_deg=90.0)) for _ in range(n_down)]
    tail = (lambda: Pz.make_pose(yaw_deg=90.0, knee_angles_deg=90.0)) if squat else (lambda: Pz.make_pose(yaw_deg=90.0))
    frames += [([], tail()) for _ in range(n_tail)]
    return Segment("sine_land", frames, label="SINE_LAND")


def seg_walking(n: int = 90) -> Segment:
    _, Pz = _gen()
    return Segment("walking", [([], p) for p in Pz.walking_frames(n=n, step_m=0.01)])


def seg_wave(n: int = 60) -> Segment:
    """Negative: an open right palm waves horizontally (without the left fist)."""
    H, _ = _gen()
    frames = []
    for i in range(n):
        x = 0.40 + 0.12 * np.sin(2 * np.pi * i / 20.0)
        hr = H.make_hand((x, 0.30), spread="spread")
        frames.append(([hr], _pose_for([hr])))
    return Segment("wave", frames)


def seg_sideways_idle(n: int = 60) -> Segment:
    _, Pz = _gen()
    return Segment("sideways_idle", [([], Pz.make_pose(yaw_deg=90.0)) for _ in range(n)])


DEFAULT_SCENARIO: Tuple[str, ...] = ("silence", "command", "orbit", "silence", "command", "drony", "silence", "command",
                                     "rocket", "silence", "command", "follow", "silence", "sine_land", "walking",
                                     "wave", "sideways_idle")


def build_segments(scenario: Sequence[str] = DEFAULT_SCENARIO, fps: float = 30.0, command_hold_s: float = 3.5,
                   **kw: Any) -> List[Segment]:
    makers = {
        "silence": lambda: seg_silence(int(fps * 1.0)),
        "command": lambda: seg_fist(int(round(fps * command_hold_s))),
        "orbit": lambda: seg_orbit(**kw.get("orbit", {})),
        "drony": lambda: seg_drony(**kw.get("drony", {})),
        "rocket": lambda: seg_rocket(**kw.get("rocket", {})),
        "follow": lambda: seg_follow(**kw.get("follow", {})),
        "sine_land": lambda: seg_sine_land(**kw.get("sine_land", {})),
        "walking": lambda: seg_walking(int(fps * 3.0)),
        "wave": lambda: seg_wave(int(fps * 2.0)),
        "sideways_idle": lambda: seg_sideways_idle(int(fps * 2.0)),
    }
    return [makers[name]() for name in scenario]


@dataclass
class SyntheticClip:
    header: ClipHeader
    frames: List[FrameRecord]
    intervals: List[Tuple[str, float, float, str]]   # (gesture, start_s, end_s, note)
    segments: List[Tuple[str, float, float]]         # (name, start_s, end_s)

    def labels_text(self) -> str:
        lines = ["# labels of the synthetic clip (bench.synthetic_clip)"]
        for g, a, b, note in self.intervals:
            lines.append(f"{g} {a:.3f}-{b:.3f}  # {note}")
        return "\n".join(lines) + "\n"


def build_clip(scenario: Sequence[str] = DEFAULT_SCENARIO, fps: float = 30.0, width: int = 1920, height: int = 1080,
               hand_score: float = 0.95, mirrored_labels: bool = False, name: str = "synthetic_clip",
               **kw: Any) -> SyntheticClip:
    """Synthetic clip: frames in the bench format and label intervals.

    The COMMAND_MODE interval extends to the end of the gesture following the fist: the detector emits COMMAND
    for as long as the fist is raised (including during ORBIT/DRONY/...).
    """
    segments = build_segments(scenario, fps=fps, **kw)
    frames: List[FrameRecord] = []
    intervals: List[Tuple[str, float, float, str]] = []
    seg_spans: List[Tuple[str, float, float]] = []
    idx = 0
    pending_command: Optional[Tuple[float, float]] = None
    for seg in segments:
        start = idx / fps
        for hands, pose in seg.frames:
            frames.append(FrameRecord(frame=idx, t_s=idx / fps,
                                      hands=[hand_obs(h, hand_score, mirrored_labels) for h in hands],
                                      pose=pose_obs(pose)))
            idx += 1
        end = (idx - 1) / fps
        seg_spans.append((seg.name, start, end))
        if seg.label == "COMMAND_MODE":
            pending_command = (start, end)
            continue
        if pending_command is not None:
            c_start, c_end = pending_command
            c_end = end if seg.label else c_end
            intervals.append(("COMMAND_MODE", c_start, c_end, "fist raised (COMMAND holds until the end of the next gesture)"))
            pending_command = None
        if seg.label:
            intervals.append((seg.label, start, end, seg.name))
    if pending_command is not None:
        intervals.append(("COMMAND_MODE", pending_command[0], pending_command[1], "fist raised"))
    header = ClipHeader(source={"name": name, "fps": fps, "width": width, "height": height, "frame_count": idx,
                                "duration_s": round(idx / fps, 3)},
                        extract={"step": 1, "backend": "synthetic", "scenario": list(scenario),
                                 "mirrored_labels": mirrored_labels},
                        camera={"width": width, "height": height, "fps": fps, "hfov_deg": 64.0,
                                "focal_normalized": 0.8, "source": "synthetic"})
    return SyntheticClip(header=header, frames=frames, intervals=intervals, segments=seg_spans)
