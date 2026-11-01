"""Landmark extraction from video: MediaPipe Tasks API (HandLandmarker + PoseLandmarker), CPU.

Architecture — two interfaces, so that the core can be tested without MediaPipe and without video:

* ``FrameSource`` — a frame source: ``width, height, fps, frame_count`` and ``frames(step, start_s, end_s)``
  → an iterator of (frame_index, t_s, rgb uint8 HxWx3). The ``VideoFrameSource`` implementation uses cv2 (lazily).
* ``Landmarkers`` — ``detect_hands(rgb, t_ms)`` → a list of ``HandObs``; ``detect_pose(rgb, t_ms)`` → ``PoseObs`` | None.
  The ``MediaPipeLandmarkers`` implementation imports mediapipe lazily; models come via ``bench.models``.

``run_extract()`` ties them together: frame decimation (``step``), frame downscaling (``max_side``) before
detection, optionally cropping the person's region from the pose for the hand (``hand_crop`` — a hand at 4K and
10 m is only tens of pixels, and downscaling the whole frame to 1280 "eats" it), and JSONL/CSV output.

About coordinates: MediaPipe normalizes x by the frame width and y by the frame height, so downscaling the frame
does not change the coordinates. With cropping, the coordinates are remapped to the full frame (``map_crop_hands``).
Frame time is ``frame_index / fps`` (like ``t_s`` in the DJI telemetry CSV: step 1/fps); timestamps for
``detect_for_video`` are integer ms, monotonic.
"""
from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterator, List, Optional, Protocol, Tuple

import numpy as np

from bench import SCHEMA_VERSION
from bench.camera import CameraModel, make_camera
from bench.landmarks import (HAND_POINTS, POSE_POINTS, ClipHeader, FrameRecord, HandObs, JsonlWriter,
                             PoseObs, write_csv)
from bench.models import MODELS, DEFAULT_POSE, POSE_VARIANTS, ensure_model, model_info

Frame = Tuple[int, float, np.ndarray]


class FrameSource(Protocol):
    width: int
    height: int
    fps: float
    frame_count: int
    name: str

    def frames(self, step: int = 1, start_s: float = 0.0, end_s: Optional[float] = None) -> Iterator[Frame]: ...


class Landmarkers(Protocol):
    def detect_hands(self, rgb: np.ndarray, t_ms: int) -> List[HandObs]: ...
    def detect_pose(self, rgb: np.ndarray, t_ms: int) -> Optional[PoseObs]: ...
    def describe(self) -> Dict[str, Any]: ...
    def close(self) -> None: ...


# --------------------------------------------------------------------- video
def _import_cv2():
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise ImportError("bench.extract: reading video requires OpenCV: pip install opencv-python "
                          "(the bench tests run without it — via mocks)") from exc
    return cv2


class VideoFrameSource:
    """Frames from a file via OpenCV (BGR → RGB)."""

    def __init__(self, path: str):
        cv2 = _import_cv2()
        if not os.path.isfile(path):
            raise FileNotFoundError(path)
        self.path = path
        self.name = os.path.basename(path)   # only the file name goes into the header, not the path
        self._cv2 = cv2
        self._cap = cv2.VideoCapture(path)
        if not self._cap.isOpened():
            raise RuntimeError(f"OpenCV could not open the video: {path}")
        self.width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.fps = float(self._cap.get(cv2.CAP_PROP_FPS)) or 0.0
        self.frame_count = int(self._cap.get(cv2.CAP_PROP_FRAME_COUNT))

    def frames(self, step: int = 1, start_s: float = 0.0, end_s: Optional[float] = None) -> Iterator[Frame]:
        step = max(int(step), 1)
        fps = self.fps if self.fps > 0 else 30.0
        start_idx = int(round(start_s * fps)) if start_s > 0 else 0
        if start_idx > 0:
            self._cap.set(self._cv2.CAP_PROP_POS_FRAMES, start_idx)
        idx = start_idx
        while True:
            ok, bgr = self._cap.read()
            if not ok:
                break
            t_s = idx / fps
            if end_s is not None and t_s > end_s:
                break
            if (idx - start_idx) % step == 0:
                yield idx, t_s, self._cv2.cvtColor(bgr, self._cv2.COLOR_BGR2RGB)
            idx += 1

    def close(self) -> None:
        self._cap.release()


# ---------------------------------------------------------------- geometry
def resize_max_side(rgb: np.ndarray, max_side: int) -> Tuple[np.ndarray, float]:
    """Downscales the frame so that the longer side is ≤ max_side (0 — do not downscale). Returns (frame, scale)."""
    h, w = rgb.shape[:2]
    if max_side <= 0 or max(h, w) <= max_side:
        return rgb, 1.0
    scale = max_side / float(max(h, w))
    new_w, new_h = max(int(round(w * scale)), 1), max(int(round(h * scale)), 1)
    try:
        cv2 = _import_cv2()
        small = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_AREA)
    except ImportError:  # without OpenCV — crude decimation (enough for tests)
        ys = np.linspace(0, h - 1, new_h).astype(int)
        xs = np.linspace(0, w - 1, new_w).astype(int)
        small = rgb[ys][:, xs]
    return small, scale


def crop_box_from_pose(pose: PoseObs, width: int, height: int, margin: float = 0.35,
                       min_visibility: float = 0.3) -> Optional[Tuple[int, int, int, int]]:
    """Rectangle (x0, y0, x1, y1) in pixels around the visible pose points with a ``margin``
    (a fraction of the longer box side). Hands may stick out of the silhouette — the margin is needed."""
    lm = pose.lm
    vis = lm[:, 3] if lm.shape[1] > 3 else np.ones(lm.shape[0])
    pts = lm[vis >= min_visibility, :2]
    if len(pts) < 4:
        return None
    x0, y0 = pts.min(axis=0)
    x1, y1 = pts.max(axis=0)
    bw, bh = (x1 - x0) * width, (y1 - y0) * height
    pad = margin * max(bw, bh)
    X0 = int(max(0, np.floor(x0 * width - pad)))
    Y0 = int(max(0, np.floor(y0 * height - pad)))
    X1 = int(min(width, np.ceil(x1 * width + pad)))
    Y1 = int(min(height, np.ceil(y1 * height + pad)))
    if X1 - X0 < 16 or Y1 - Y0 < 16:
        return None
    return X0, Y0, X1, Y1


def map_crop_hands(hands: List[HandObs], box: Tuple[int, int, int, int], width: int, height: int) -> List[HandObs]:
    """Hand coordinates from the crop → normalized coordinates of the full frame.
    z in MediaPipe is "in x scale" → multiplied by crop_width / frame_width."""
    x0, y0, x1, y1 = box
    cw, ch = float(x1 - x0), float(y1 - y0)
    out = []
    for h in hands:
        lm = np.array(h.lm, dtype=float, copy=True)
        lm[:, 0] = (x0 + lm[:, 0] * cw) / width
        lm[:, 1] = (y0 + lm[:, 1] * ch) / height
        lm[:, 2] = lm[:, 2] * (cw / width)
        out.append(HandObs(label=h.label, score=h.score, lm=lm, world=h.world))
    return out


# ----------------------------------------------------------------- MediaPipe
def _landmarks_to_array(landmarks: Any, n: int, with_vis: bool) -> Optional[np.ndarray]:
    rows = []
    for lm in landmarks:
        row = [float(lm.x), float(lm.y), float(getattr(lm, "z", 0.0) or 0.0)]
        if with_vis:
            vis = getattr(lm, "visibility", None)
            pres = getattr(lm, "presence", None)
            row += [1.0 if vis is None else float(vis), 1.0 if pres is None else float(pres)]
        rows.append(row)
    if len(rows) != n:
        return None
    return np.asarray(rows, dtype=float)


def hands_from_result(result: Any, with_world: bool = False) -> List[HandObs]:
    """``HandLandmarkerResult`` (duck typing) → a list of HandObs. Without importing mediapipe."""
    out: List[HandObs] = []
    if result is None:
        return out
    all_lm = getattr(result, "hand_landmarks", None) or []
    all_hd = getattr(result, "handedness", None) or []
    all_world = getattr(result, "hand_world_landmarks", None) or []
    for i, lms in enumerate(all_lm):
        arr = _landmarks_to_array(lms, HAND_POINTS, with_vis=False)
        if arr is None:
            continue
        label, score = "unknown", 1.0
        if i < len(all_hd) and all_hd[i]:
            top = max(all_hd[i], key=lambda c: float(getattr(c, "score", 0.0)))
            label = str(getattr(top, "category_name", None) or getattr(top, "display_name", None) or "unknown")
            score = float(getattr(top, "score", 1.0))
        world = None
        if with_world and i < len(all_world):
            world = _landmarks_to_array(all_world[i], HAND_POINTS, with_vis=False)
        out.append(HandObs(label=label, score=score, lm=arr, world=world))
    return out


def pose_from_result(result: Any, with_world: bool = False, person_index: int = 0) -> Optional[PoseObs]:
    """``PoseLandmarkerResult`` (duck typing) → PoseObs of the first person. Without importing mediapipe."""
    if result is None:
        return None
    poses = getattr(result, "pose_landmarks", None) or []
    if person_index >= len(poses):
        return None
    arr = _landmarks_to_array(poses[person_index], POSE_POINTS, with_vis=True)
    if arr is None:
        return None
    world = None
    if with_world:
        worlds = getattr(result, "pose_world_landmarks", None) or []
        if person_index < len(worlds):
            world = _landmarks_to_array(worlds[person_index], POSE_POINTS, with_vis=False)
    return PoseObs(lm=arr, world=world)


class MediaPipeLandmarkers:
    """HandLandmarker + PoseLandmarker (Tasks API). mediapipe is imported only here."""

    def __init__(self, hand_model_path: str, pose_model_path: Optional[str], num_hands: int = 2,
                 mode: str = "video", hands_mode: Optional[str] = None,
                 min_hand_detection_confidence: float = 0.5, min_hand_presence_confidence: float = 0.5,
                 min_tracking_confidence: float = 0.5, min_pose_detection_confidence: float = 0.5,
                 min_pose_presence_confidence: float = 0.5, with_world: bool = False):
        try:
            import mediapipe as mp  # type: ignore
            from mediapipe.tasks.python import vision as mp_vision  # type: ignore
            from mediapipe.tasks.python.core.base_options import BaseOptions  # type: ignore
        except ImportError as exc:
            raise ImportError("bench.extract: the mediapipe package with the Tasks API is required (pip install mediapipe); "
                              "the bench tests run without it — via mocks") from exc
        self._mp = mp
        self._vision = mp_vision
        self.with_world = with_world
        self.mode = mode
        self.hands_mode = hands_mode or mode
        self.num_hands = int(num_hands)
        self._hand_model = hand_model_path
        self._pose_model = pose_model_path
        rm = {"video": mp_vision.RunningMode.VIDEO, "image": mp_vision.RunningMode.IMAGE}
        if mode not in rm or self.hands_mode not in rm:
            raise ValueError("mode must be 'video' or 'image'")
        self._hand = mp_vision.HandLandmarker.create_from_options(mp_vision.HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=hand_model_path), running_mode=rm[self.hands_mode],
            num_hands=self.num_hands, min_hand_detection_confidence=min_hand_detection_confidence,
            min_hand_presence_confidence=min_hand_presence_confidence,
            min_tracking_confidence=min_tracking_confidence))
        self._pose = None
        if pose_model_path:
            self._pose = mp_vision.PoseLandmarker.create_from_options(mp_vision.PoseLandmarkerOptions(
                base_options=BaseOptions(model_asset_path=pose_model_path), running_mode=rm[mode], num_poses=1,
                min_pose_detection_confidence=min_pose_detection_confidence,
                min_pose_presence_confidence=min_pose_presence_confidence,
                min_tracking_confidence=min_tracking_confidence))
        self._opts = {"num_hands": self.num_hands, "mode": mode, "hands_mode": self.hands_mode,
                      "min_hand_detection_confidence": min_hand_detection_confidence,
                      "min_hand_presence_confidence": min_hand_presence_confidence,
                      "min_tracking_confidence": min_tracking_confidence,
                      "min_pose_detection_confidence": min_pose_detection_confidence,
                      "min_pose_presence_confidence": min_pose_presence_confidence}
        self._last_hand_ts = -1
        self._last_pose_ts = -1

    def _image(self, rgb: np.ndarray):
        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        return self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)

    @staticmethod
    def _monotonic(ts: int, last: int) -> int:
        return ts if ts > last else last + 1

    def detect_hands(self, rgb: np.ndarray, t_ms: int) -> List[HandObs]:
        img = self._image(rgb)
        if self.hands_mode == "video":
            ts = self._monotonic(int(t_ms), self._last_hand_ts)
            self._last_hand_ts = ts
            res = self._hand.detect_for_video(img, ts)
        else:
            res = self._hand.detect(img)
        return hands_from_result(res, with_world=self.with_world)

    def detect_pose(self, rgb: np.ndarray, t_ms: int) -> Optional[PoseObs]:
        if self._pose is None:
            return None
        img = self._image(rgb)
        if self.mode == "video":
            ts = self._monotonic(int(t_ms), self._last_pose_ts)
            self._last_pose_ts = ts
            res = self._pose.detect_for_video(img, ts)
        else:
            res = self._pose.detect(img)
        return pose_from_result(res, with_world=self.with_world)

    def describe(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {"backend": "mediapipe", "mediapipe_version": getattr(self._mp, "__version__", "?")}
        d.update(self._opts)
        d["hand_model"] = model_info(self._hand_model, MODELS["hand_landmarker"])
        if self._pose_model:
            spec = next((s for s in MODELS.values() if s.filename == os.path.basename(self._pose_model)), None)
            d["pose_model"] = model_info(self._pose_model, spec) if spec else {"file": os.path.basename(self._pose_model)}
        return d

    def close(self) -> None:
        for lm in (self._hand, self._pose):
            if lm is not None and hasattr(lm, "close"):
                lm.close()


def create_landmarkers(pose: Optional[str] = DEFAULT_POSE, model_dir: Optional[str] = None, num_hands: int = 2,
                       mode: str = "video", hand_crop: bool = False, log: Optional[Callable[[str], None]] = None,
                       **kw: Any) -> MediaPipeLandmarkers:
    """Downloads/verifies the models and creates ``MediaPipeLandmarkers``. pose: lite|full|heavy|None."""
    hand_path = ensure_model("hand_landmarker", model_dir=model_dir, log=log)
    pose_path = None
    if pose:
        pose_path = ensure_model(POSE_VARIANTS.get(pose, pose), model_dir=model_dir, log=log)
    # with pose cropping the hand box "jumps" between frames — frame-to-frame tracking is meaningless
    hands_mode = "image" if hand_crop else mode
    return MediaPipeLandmarkers(hand_path, pose_path, num_hands=num_hands, mode=mode, hands_mode=hands_mode, **kw)


# ------------------------------------------------------------------ run
@dataclass
class ExtractOptions:
    step: int = 1                 # every Nth frame
    max_side: int = 1920          # longer frame side before detection (0 — original size)
    start_s: float = 0.0
    end_s: Optional[float] = None
    hand_crop: bool = False       # look for hands in a crop around the person (from pose), at the original resolution
    crop_margin: float = 0.35
    crop_max_side: int = 1280     # crop size before hand detection
    progress_every: int = 30
    extra_header: Dict[str, Any] = field(default_factory=dict)


@dataclass
class ExtractStats:
    frames: int = 0
    frames_with_hands: int = 0
    frames_with_pose: int = 0
    hands_total: int = 0
    elapsed_s: float = 0.0

    @property
    def frames_per_second(self) -> float:
        return self.frames / self.elapsed_s if self.elapsed_s > 0 else 0.0

    def as_dict(self) -> Dict[str, Any]:
        return {"frames": self.frames, "frames_with_hands": self.frames_with_hands,
                "frames_with_pose": self.frames_with_pose, "hands_total": self.hands_total,
                "elapsed_s": round(self.elapsed_s, 2), "processing_fps": round(self.frames_per_second, 2)}


def build_header(source: FrameSource, landmarkers: Landmarkers, opts: ExtractOptions, camera: CameraModel) -> ClipHeader:
    duration = source.frame_count / source.fps if source.fps and source.frame_count else None
    extract = {"step": opts.step, "max_side": opts.max_side, "start_s": opts.start_s, "end_s": opts.end_s,
               "hand_crop": opts.hand_crop, "crop_margin": opts.crop_margin, "crop_max_side": opts.crop_max_side,
               "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "schema": SCHEMA_VERSION}
    extract.update(landmarkers.describe())
    extract.update(opts.extra_header)
    return ClipHeader(source={"name": source.name, "fps": source.fps, "width": source.width, "height": source.height,
                              "frame_count": source.frame_count,
                              "duration_s": None if duration is None else round(duration, 3)},
                      extract=extract, camera=camera.to_json())


def extract_frame(rgb: np.ndarray, t_ms: int, landmarkers: Landmarkers, opts: ExtractOptions,
                  width: int, height: int) -> Tuple[List[HandObs], Optional[PoseObs]]:
    """One frame: pose on the downscaled frame; hands on the downscaled frame or in a pose-based crop."""
    small, _ = resize_max_side(rgb, opts.max_side)
    pose = landmarkers.detect_pose(small, t_ms)
    box = crop_box_from_pose(pose, width, height, opts.crop_margin) if (opts.hand_crop and pose is not None) else None
    if box is not None:
        x0, y0, x1, y1 = box
        crop, _ = resize_max_side(rgb[y0:y1, x0:x1], opts.crop_max_side)
        hands = map_crop_hands(landmarkers.detect_hands(crop, t_ms), box, width, height)
    else:
        hands = landmarkers.detect_hands(small, t_ms)
    return hands, pose


def run_extract(source: FrameSource, landmarkers: Landmarkers, out_path: str, opts: Optional[ExtractOptions] = None,
                camera: Optional[CameraModel] = None, csv_path: Optional[str] = None,
                log: Optional[Callable[[str], None]] = None) -> ExtractStats:
    """Video → JSONL (and optionally CSV). Frames are written as a stream."""
    opts = opts or ExtractOptions()
    say = log or (lambda s: None)
    camera = camera or make_camera(source.width, source.height, source.fps, assume_neo2=True)
    header = build_header(source, landmarkers, opts, camera)
    stats = ExtractStats()
    t0 = time.time()
    records: List[FrameRecord] = []
    with JsonlWriter(out_path, header) as writer:
        for idx, t_s, rgb in source.frames(opts.step, opts.start_s, opts.end_s):
            t_ms = int(round(t_s * 1000.0))
            hands, pose = extract_frame(rgb, t_ms, landmarkers, opts, source.width, source.height)
            rec = FrameRecord(frame=idx, t_s=t_s, hands=hands, pose=pose)
            writer.write(rec)
            if csv_path:
                records.append(rec)
            stats.frames += 1
            stats.hands_total += len(hands)
            stats.frames_with_hands += bool(hands)
            stats.frames_with_pose += pose is not None
            if opts.progress_every and stats.frames % opts.progress_every == 0:
                el = time.time() - t0
                say(f"frame {idx} t={t_s:7.2f}s  hands={len(hands)} pose={'yes' if pose else 'no'}  "
                    f"processed {stats.frames} ({stats.frames / el:.1f} frames/s)")
    stats.elapsed_s = time.time() - t0
    if csv_path:
        write_csv(csv_path, records)
    say(f"done: {stats.frames} frames, with hands {stats.frames_with_hands}, with pose {stats.frames_with_pose}, "
        f"{stats.elapsed_s:.1f} s → {out_path}")
    return stats


def stderr_log(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)
