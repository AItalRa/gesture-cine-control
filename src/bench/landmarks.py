"""Schema of the bench per-frame landmarks (JSONL / CSV) and conversion to ``vision_engine`` types.

JSONL format (one JSON line per record):

* the first line is the header::

    {"type": "header", "schema": "bench.landmarks/1",
     "source": {"name": "DJI_..._0098_D.MP4", "fps": 29.97, "width": 3840, "height": 2160,
                "frame_count": 332, "duration_s": 11.08},
     "extract": {...extraction parameters, models with sha256...},
     "camera": {...HFOV/focal length/fps and the source of these numbers...}}

* then one line per processed frame::

    {"type": "frame", "frame": 12, "t_s": 0.4004,
     "hands": [{"label": "Left", "score": 0.97, "lm": [[x, y, z], ... 21 points], "world": [...] | null}],
     "pose": {"lm": [[x, y, z, visibility, presence], ... 33 points], "world": [...] | null} | null}

Coordinates are as in MediaPipe: x, y are normalized by the frame width/height (y down), hand z is the depth
relative to the wrist in x scale; pose z is the depth relative to the pelvis. ``label`` is the handedness
AS MEDIAPIPE RETURNED IT (it assumes a mirrored selfie image; for a drone camera the labels
usually have to be swapped — ``bench.replay`` does this from the pose or via a flag).

CSV (``--csv``) — "long" format: one row per point
(frame, t_s, kind, inst, label, score, point, x, y, z, visibility, presence).
"""
from __future__ import annotations

import csv
import json
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, Iterator, List, Optional, Tuple

import numpy as np

from bench import SCHEMA_VERSION

HAND_POINTS = 21
POSE_POINTS = 33
ROUND = 5  # decimal places in the file (1e-5 of a frame ≈ 0.04 px at 4K)


class LandmarksFormatError(ValueError):
    """The landmarks file does not conform to the schema."""


@dataclass
class HandObs:
    label: str                      # 'Left' / 'Right' as returned by MediaPipe, otherwise 'unknown'
    score: float                    # handedness confidence (0..1)
    lm: np.ndarray                  # (21, 3) normalized x, y, z
    world: Optional[np.ndarray] = None  # (21, 3) meters (hand_world_landmarks), optional

    def to_json(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {"label": self.label, "score": round(float(self.score), 4),
                             "lm": _round_list(self.lm)}
        if self.world is not None:
            d["world"] = _round_list(self.world)
        return d

    @classmethod
    def from_json(cls, d: Dict[str, Any]) -> "HandObs":
        lm = np.asarray(d.get("lm"), dtype=float)
        if lm.shape != (HAND_POINTS, 3):
            raise LandmarksFormatError(f"hand: expected (21, 3), got {lm.shape}")
        world = d.get("world")
        return cls(label=str(d.get("label", "unknown")), score=float(d.get("score", 1.0)), lm=lm,
                   world=None if world is None else np.asarray(world, dtype=float))


@dataclass
class PoseObs:
    lm: np.ndarray                  # (33, 5): x, y, z, visibility, presence
    world: Optional[np.ndarray] = None  # (33, 3) meters, optional

    def to_json(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {"lm": _round_list(self.lm)}
        if self.world is not None:
            d["world"] = _round_list(self.world)
        return d

    @classmethod
    def from_json(cls, d: Dict[str, Any]) -> "PoseObs":
        lm = np.asarray(d.get("lm"), dtype=float)
        if lm.ndim != 2 or lm.shape[0] != POSE_POINTS or lm.shape[1] < 3:
            raise LandmarksFormatError(f"pose: expected (33, 3..5), got {lm.shape}")
        if lm.shape[1] < 5:  # pad visibility/presence with ones
            pad = np.ones((POSE_POINTS, 5 - lm.shape[1]))
            lm = np.hstack([lm, pad])
        world = d.get("world")
        return cls(lm=lm, world=None if world is None else np.asarray(world, dtype=float))

    def engine_array(self) -> np.ndarray:
        """(33, 4) [x, y, z, visibility] — input of ``vision_engine`` (``as_pose_array``)."""
        return np.asarray(self.lm[:, :4], dtype=float)


@dataclass
class FrameRecord:
    frame: int
    t_s: float
    hands: List[HandObs] = field(default_factory=list)
    pose: Optional[PoseObs] = None

    def to_json(self) -> Dict[str, Any]:
        return {"type": "frame", "frame": int(self.frame), "t_s": round(float(self.t_s), 6),
                "hands": [h.to_json() for h in self.hands],
                "pose": None if self.pose is None else self.pose.to_json()}

    @classmethod
    def from_json(cls, d: Dict[str, Any]) -> "FrameRecord":
        pose = d.get("pose")
        return cls(frame=int(d["frame"]), t_s=float(d["t_s"]),
                   hands=[HandObs.from_json(h) for h in d.get("hands", [])],
                   pose=None if pose is None else PoseObs.from_json(pose))


@dataclass
class ClipHeader:
    source: Dict[str, Any] = field(default_factory=dict)   # name, fps, width, height, frame_count, duration_s
    extract: Dict[str, Any] = field(default_factory=dict)  # extraction parameters, models
    camera: Dict[str, Any] = field(default_factory=dict)   # HFOV / focal length / source (bench.camera)
    schema: str = SCHEMA_VERSION

    @property
    def fps(self) -> Optional[float]:
        v = self.source.get("fps")
        return None if v is None else float(v)

    @property
    def name(self) -> str:
        return str(self.source.get("name", "clip"))

    @property
    def step(self) -> int:
        return int(self.extract.get("step", 1) or 1)

    def to_json(self) -> Dict[str, Any]:
        return {"type": "header", "schema": self.schema, "source": self.source,
                "extract": self.extract, "camera": self.camera}

    @classmethod
    def from_json(cls, d: Dict[str, Any]) -> "ClipHeader":
        schema = str(d.get("schema", ""))
        if not schema.startswith("bench.landmarks/"):
            raise LandmarksFormatError(f"unknown header schema: {schema!r}")
        return cls(source=dict(d.get("source", {})), extract=dict(d.get("extract", {})),
                   camera=dict(d.get("camera", {})), schema=schema)


def _round_list(arr: np.ndarray) -> List[List[float]]:
    a = np.asarray(arr, dtype=float)
    return [[round(float(v), ROUND) for v in row] for row in a]


# ------------------------------------------------------------------ JSONL
def write_jsonl(path: str, header: ClipHeader, frames: Iterable[FrameRecord]) -> int:
    """Writes the header and the frames. Returns the number of frames written."""
    n = 0
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(header.to_json(), ensure_ascii=False) + "\n")
        for rec in frames:
            f.write(json.dumps(rec.to_json(), ensure_ascii=False, separators=(",", ":")) + "\n")
            n += 1
    return n


class JsonlWriter:
    """Streaming writer (for extract: frames are written as they are processed)."""

    def __init__(self, path: str, header: ClipHeader):
        self._f = open(path, "w", encoding="utf-8")
        self._f.write(json.dumps(header.to_json(), ensure_ascii=False) + "\n")
        self.count = 0

    def write(self, rec: FrameRecord) -> None:
        self._f.write(json.dumps(rec.to_json(), ensure_ascii=False, separators=(",", ":")) + "\n")
        self.count += 1

    def close(self) -> None:
        self._f.close()

    def __enter__(self) -> "JsonlWriter":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


def iter_jsonl(path: str) -> Iterator[Tuple[Optional[ClipHeader], Optional[FrameRecord]]]:
    """Iterates over the file records: the first is (header, None), then (None, frame)."""
    with open(path, "r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                d = json.loads(line)
            except json.JSONDecodeError as exc:
                raise LandmarksFormatError(f"{path}:{line_no}: not JSON ({exc})") from exc
            kind = d.get("type")
            if kind == "header":
                yield ClipHeader.from_json(d), None
            elif kind == "frame":
                yield None, FrameRecord.from_json(d)
            else:
                raise LandmarksFormatError(f"{path}:{line_no}: unknown record type {kind!r}")


def read_jsonl(path: str) -> Tuple[ClipHeader, List[FrameRecord]]:
    header: Optional[ClipHeader] = None
    frames: List[FrameRecord] = []
    for h, rec in iter_jsonl(path):
        if h is not None:
            header = h
        elif rec is not None:
            frames.append(rec)
    if header is None:
        raise LandmarksFormatError(f"{path}: no header (line with type=header)")
    frames.sort(key=lambda r: r.frame)
    return header, frames


# -------------------------------------------------------------------- CSV
CSV_COLUMNS = ("frame", "t_s", "kind", "inst", "label", "score", "point", "x", "y", "z", "visibility", "presence")


def write_csv(path: str, frames: Iterable[FrameRecord]) -> int:
    """'Long' CSV: one row per point. Returns the number of rows."""
    n = 0
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLUMNS)
        for rec in frames:
            for i, h in enumerate(rec.hands):
                for p, (x, y, z) in enumerate(h.lm):
                    w.writerow([rec.frame, f"{rec.t_s:.6f}", "hand", i, h.label, f"{h.score:.4f}", p,
                                f"{x:.5f}", f"{y:.5f}", f"{z:.5f}", "", ""])
                    n += 1
            if rec.pose is not None:
                for p, row in enumerate(rec.pose.lm):
                    x, y, z = row[:3]
                    vis = row[3] if len(row) > 3 else 1.0
                    pres = row[4] if len(row) > 4 else 1.0
                    w.writerow([rec.frame, f"{rec.t_s:.6f}", "pose", 0, "", "", p,
                                f"{x:.5f}", f"{y:.5f}", f"{z:.5f}", f"{vis:.4f}", f"{pres:.4f}"])
                    n += 1
    return n


def hands_summary(frames: Iterable[FrameRecord]) -> Dict[str, Any]:
    """Short statistics for the file (for the report and the progress line)."""
    n = n_hands = n_pose = 0
    labels: Dict[str, int] = {}
    for rec in frames:
        n += 1
        if rec.hands:
            n_hands += 1
            for h in rec.hands:
                labels[h.label] = labels.get(h.label, 0) + 1
        if rec.pose is not None:
            n_pose += 1
    return {"frames": n, "frames_with_hands": n_hands, "frames_with_pose": n_pose, "hand_labels": labels}
