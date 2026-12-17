"""
Frame → gestures. The same chain as the webcam demo and the bench, nothing re-implemented:
MediaPipe Hands + Pose (bench.extract.MediaPipeLandmarkers, imported lazily) → demo_webcam.GestureDemo
(vision_engine.VisionProcessor + LandConfirmation, the hand side from the pose) → Recognition.

The models are NOT downloaded here: on the drone there is no internet. install.sh puts them into
vision.model_dir (verified against the pinned SHA-256 in bench.models); a missing model is a clear error.
Landmarks stay in memory; nothing is written to disk.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from onboard.maneuvers import Person

# MediaPipe Pose indices: shoulders 11/12, hips 23/24.
_SHOULDERS = (11, 12)
_HIPS = (23, 24)
MIN_VISIBILITY = 0.5


class ModelsMissing(RuntimeError):
    pass


@dataclass
class Recognition:
    t: float
    intent: Optional[str] = None
    land_event: Optional[str] = None          # LAND_CONFIRMED / LAND_CANCELLED in this frame
    person: Optional[Person] = None
    hands: int = 0
    pose: bool = False
    fsm_state: str = ""
    land_state: str = ""
    last_gesture: Optional[str] = None

    def intents(self) -> List[str]:
        """What the manoeuvre controller should see in this frame, in order."""
        out = [self.intent] if self.intent else []
        if self.land_event:
            out.append(self.land_event)
        return out

    def as_dict(self) -> Dict[str, Any]:
        return {"t": round(self.t, 3), "intent": self.intent, "land_event": self.land_event,
                "person": None if self.person is None else {"cx": round(self.person.cx, 3),
                                                            "cy": round(self.person.cy, 3),
                                                            "scale": round(self.person.scale, 3)},
                "hands": self.hands, "pose": self.pose, "fsm_state": self.fsm_state,
                "land_state": self.land_state, "last_gesture": self.last_gesture}


def person_from_pose(pose: Optional[np.ndarray], t: float) -> Optional[Person]:
    """Torso centre and size from a (33, ≥3) pose; None if the shoulders are not visible."""
    if pose is None:
        return None
    pose = np.asarray(pose, dtype=float)
    if pose.ndim != 2 or pose.shape[0] < 33:
        return None
    vis = pose[:, 3] if pose.shape[1] >= 4 else np.ones(pose.shape[0])
    if not all(vis[i] >= MIN_VISIBILITY for i in _SHOULDERS):
        return None
    sh = pose[list(_SHOULDERS), :2].mean(axis=0)
    pts = [i for i in _SHOULDERS + _HIPS if vis[i] >= MIN_VISIBILITY]
    centre = pose[pts, :2].mean(axis=0)
    if all(vis[i] >= MIN_VISIBILITY for i in _HIPS):
        hip = pose[list(_HIPS), :2].mean(axis=0)
        scale = float(np.hypot(*(sh - hip)))          # torso length: does not shrink when the person turns
    else:
        scale = float(np.hypot(*(pose[11, :2] - pose[12, :2])))
    if scale < 1e-3:
        return None
    return Person(cx=float(centre[0]), cy=float(centre[1]), scale=scale, t=float(t))


def _offline_downloader(url: str, dest: str) -> None:
    raise ModelsMissing(f"model file missing in vision.model_dir and there is no download on board ({url}); "
                        "run install.sh on a network, or copy the .task files into the model directory")


def create_mediapipe_landmarkers(vision_cfg: Dict[str, Any]):
    """MediaPipeLandmarkers from pre-installed, checksum-verified models (no download)."""
    from bench.extract import MediaPipeLandmarkers
    from bench.models import POSE_VARIANTS, ensure_model
    model_dir = vision_cfg["model_dir"]
    hand = ensure_model("hand_landmarker", model_dir=model_dir, downloader=_offline_downloader)
    pose = ensure_model(POSE_VARIANTS[vision_cfg["pose_model"]], model_dir=model_dir, downloader=_offline_downloader)
    return MediaPipeLandmarkers(hand, pose, num_hands=int(vision_cfg["num_hands"]), mode="video")


class GestureRecognizer:
    """
    landmarkers: anything with detect_hands(rgb, t_ms) / detect_pose(rgb, t_ms) (bench.extract.Landmarkers);
    None is allowed when only process_observations / process_engine_inputs are used (tests, replays).
    """

    def __init__(self, landmarkers=None, side_source: str = "pose", max_side: int = 640):
        from demo_webcam import GestureDemo
        self.landmarkers = landmarkers
        self.max_side = int(max_side)
        self.demo = GestureDemo(side_source=side_source)
        self._last_land_event = None

    def process(self, t: float, rgb: np.ndarray) -> Recognition:
        if self.landmarkers is None:
            raise RuntimeError("no landmarkers configured")
        from bench.extract import resize_max_side
        small, _ = resize_max_side(rgb, self.max_side)
        t_ms = int(round(t * 1000.0))
        hands = self.landmarkers.detect_hands(small, t_ms)
        pose = self.landmarkers.detect_pose(small, t_ms)
        return self.process_observations(t, hands, pose)

    def process_observations(self, t: float, hands: Sequence[Any], pose: Any) -> Recognition:
        """MediaPipe observations (bench.landmarks.HandObs / PoseObs)."""
        st, lds, pose_arr = self.demo.step_observations(t, hands, pose)
        return self._finish(t, st, len(lds), pose_arr)

    def process_engine_inputs(self, t: float, hands: Sequence[Any], pose: Optional[np.ndarray]) -> Recognition:
        """Engine inputs directly (vision_engine LandmarkData with the person's side, pose (33, 4))."""
        st = self.demo.step(t, list(hands), pose)
        return self._finish(t, st, len(hands), pose)

    def _finish(self, t: float, st, n_hands: int, pose_arr: Optional[np.ndarray]) -> Recognition:
        land_event = None
        ev = self.demo.land.last_event
        if ev is not None and ev is not self._last_land_event:
            self._last_land_event = ev
            if ev.get("event") in ("LAND_CONFIRMED", "LAND_CANCELLED"):
                land_event = ev["event"]
        return Recognition(t=t, intent=st.intent, land_event=land_event, person=person_from_pose(pose_arr, t),
                           hands=n_hands, pose=pose_arr is not None, fsm_state=st.fsm_state,
                           land_state=st.land_state,
                           last_gesture=None if st.last_gesture is None else st.last_gesture[1])

    def close(self) -> None:
        if self.landmarkers is not None and hasattr(self.landmarkers, "close"):
            self.landmarkers.close()
