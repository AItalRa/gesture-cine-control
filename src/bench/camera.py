"""Drone camera for the bench: fps, HFOV, focal length in pixels and how they relate to the detector constants.

The only ``vision_engine`` constant that depends on the optics is ``GestureDetector.ORBIT_FOCAL_NORMALIZED``
(focal length as a fraction of the frame width; hand depth from its apparent size: Δz/S = f·(1/s − 1/s_ref)).
f_norm = focal_px / width = 1 / (2·tan(HFOV/2)). The value 0.8 in the code ≈ HFOV 64°.

Where to get the HFOV for the DJI Neo 2 (``data/DJI_METADATA_FIELDS.md``):
* field ``.3.2.15.1`` of the ``djmd`` metadata = 2052.4 in clip 0094 (3840×2880, 4:3) — POSSIBLY the focal
  length in pixels. This is NOT CONFIRMED (SRT has no such field). If so, the 4:3 HFOV ≈ 86°.
  For 16:9 (3840×2160, EIS normal) the field value is unknown: a 16:9 frame may be a crop of the same
  sensor (same focal length in px) or a different scale. Everything derived from this field is marked
  ``source: "assumption:.3.2.15"``.
* more reliable — measure it: film an object of known size at a known distance or pass
  ``--hfov`` from the manufacturer's specification (the DJI site was unavailable in the development environment — not verified).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

# Assumption (not confirmed): field .3.2.15.1 of the Neo 2 clip 0094 (4:3). See the module docstring.
NEO2_FOCAL_PX_ASSUMED_4_3 = 2052.4
NEO2_WIDTH_PX = 3840
NEO2_FPS = 29.97
ENGINE_DEFAULT_FOCAL_NORMALIZED = 0.8  # GestureDetector.ORBIT_FOCAL_NORMALIZED (synthetic)
ENGINE_DESIGN_FPS = 30.0               # in-frame thresholds were tuned "at ~30 fps"


class CameraError(ValueError):
    pass


def focal_normalized_from_hfov(hfov_deg: float) -> float:
    if not 1.0 < hfov_deg < 179.0:
        raise CameraError(f"HFOV out of range (1°, 179°): {hfov_deg}")
    return 1.0 / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))


def hfov_from_focal_normalized(f_norm: float) -> float:
    if f_norm <= 0:
        raise CameraError(f"focal length must be > 0: {f_norm}")
    return math.degrees(2.0 * math.atan(0.5 / f_norm))


def hfov_from_focal_px(focal_px: float, width_px: float) -> float:
    if focal_px <= 0 or width_px <= 0:
        raise CameraError("focal length and width must be > 0")
    return hfov_from_focal_normalized(focal_px / width_px)


@dataclass
class CameraModel:
    width: int
    height: int
    fps: float
    hfov_deg: Optional[float] = None
    focal_px: Optional[float] = None
    source: str = "unknown"          # 'param:hfov' | 'param:focal_px' | 'assumption:.3.2.15' | 'engine-default'
    notes: List[str] = field(default_factory=list)

    @property
    def focal_normalized(self) -> Optional[float]:
        if self.focal_px is not None and self.width:
            return float(self.focal_px) / float(self.width)
        if self.hfov_deg is not None:
            return focal_normalized_from_hfov(self.hfov_deg)
        return None

    @property
    def aspect(self) -> float:
        return float(self.width) / float(self.height) if self.height else float("nan")

    def detector_overrides(self) -> Dict[str, float]:
        """``GestureDetector`` constants that the bench sets on the INSTANCE (the code is not changed)."""
        f = self.focal_normalized
        return {} if f is None else {"ORBIT_FOCAL_NORMALIZED": float(f)}

    def to_json(self) -> Dict[str, Any]:
        f = self.focal_normalized
        return {"width": self.width, "height": self.height, "fps": self.fps,
                "hfov_deg": None if f is None else round(hfov_from_focal_normalized(f), 2),
                "focal_px": self.focal_px, "focal_normalized": None if f is None else round(f, 4),
                "source": self.source, "notes": list(self.notes)}

    @classmethod
    def from_json(cls, d: Dict[str, Any]) -> "CameraModel":
        return cls(width=int(d.get("width", 0) or 0), height=int(d.get("height", 0) or 0),
                   fps=float(d.get("fps", 0.0) or 0.0), hfov_deg=d.get("hfov_deg"),
                   focal_px=d.get("focal_px"), source=str(d.get("source", "unknown")),
                   notes=list(d.get("notes", [])))


def make_camera(width: int, height: int, fps: float, hfov_deg: Optional[float] = None,
                focal_px: Optional[float] = None, assume_neo2: bool = False) -> CameraModel:
    """Camera parameters from explicit arguments or the Neo 2 assumption.

    Priority: ``hfov_deg`` → ``focal_px`` → (``assume_neo2`` and width 3840) the .3.2.15 assumption →
    the detector default (f = 0.8, HFOV ≈ 64°) with a note.
    """
    notes: List[str] = []
    if hfov_deg is not None:
        focal_normalized_from_hfov(hfov_deg)  # validation
        return CameraModel(width, height, fps, hfov_deg=float(hfov_deg), source="param:hfov", notes=notes)
    if focal_px is not None:
        if focal_px <= 0:
            raise CameraError("focal_px must be > 0")
        return CameraModel(width, height, fps, focal_px=float(focal_px), source="param:focal_px", notes=notes)
    if assume_neo2 and width == NEO2_WIDTH_PX:
        notes.append("focal length 2052.4 px taken from field .3.2.15.1 of the DJI metadata of clip 0094 (4:3); "
                     "the meaning of the field is NOT confirmed — an assumption")
        if abs(width / max(height, 1) - 4.0 / 3.0) > 0.05:
            notes.append("frame is not 4:3: unknown whether the same focal length in px applies to 16:9 (crop or scaling)")
        return CameraModel(width, height, fps, focal_px=NEO2_FOCAL_PX_ASSUMED_4_3,
                           source="assumption:.3.2.15", notes=notes)
    notes.append("HFOV not set: kept the detector default focal length f = 0.8 (HFOV ≈ 64°), tuned on synthetic data")
    return CameraModel(width, height, fps, hfov_deg=hfov_from_focal_normalized(ENGINE_DEFAULT_FOCAL_NORMALIZED),
                       source="engine-default", notes=notes)


def effective_fps(fps: Optional[float], step: int) -> Optional[float]:
    """Frame rate AFTER decimation (``step`` — every Nth frame)."""
    if fps is None or fps <= 0:
        return None
    return float(fps) / max(int(step), 1)


def fps_warning(eff_fps: Optional[float], tolerance: float = 0.2) -> Optional[str]:
    """A warning if the frame rate is far from the 30 fps the in-frame thresholds were designed for."""
    if eff_fps is None:
        return "fps unknown: in-frame thresholds (windows, holds) were not rescaled"
    if abs(eff_fps - ENGINE_DESIGN_FPS) / ENGINE_DESIGN_FPS > tolerance:
        return (f"effective fps {eff_fps:.2f} differs from the design {ENGINE_DESIGN_FPS:.0f}: in-frame windows and "
                f"holds correspond to different time intervals (see --fps-scale)")
    return None
