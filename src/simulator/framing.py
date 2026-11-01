"""Framing and composition for shooting a person: portrait shots and the "hand must not cover the face" rule.

Author's remarks (GESTURES_SPEC.md): the DJI "does not fly in very close, I want portrait shooting" and
"when controlled by hand it does not watch the frame much, it lets the hand cover the face".

Here:
  * ShotPreset / PortraitPlanner: "face + shoulders" and "waist up" shots: the share of frame height given to the face,
    the distance to the face (for a portrait, closer than the general safe MIN_SAFE_DISTANCE_M but not closer than
    PORTRAIT_MIN_DISTANCE_M; author's decision of 01.11.2026), the camera position, heading and tilt; if the distance
    limit does not give the required magnification, which digital crop (zoom) is needed; the Neo 2 camera is 4:3 (NEO2_CAMERA_4_3);
  * PortraitApproach: a smooth approach to the shot point taking the real speed limits into account (motion_limits);
  * FaceOcclusionGuard: overlap of the face bbox by a hand bbox with hysteresis: wait / move the shooting point,
    and during a gesture (a hand near the face is expected) do not jerk the camera. Recording is NOT interrupted (author's requirement):
    the guard's decision concerns only camera motion and marking the frame.

World coordinates as in cinematography.py (+X right, +Y forward, +Z up; heading is look_at_yaw).
Image bbox: normalized [0, 1], x to the right, y down (as in MediaPipe): (x0, y0, x1, y1).
numpy only.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from simulator.cinematography import (
    CinematicMovement,
    CompositionAnalyzer,
    look_at_yaw,
    smoothstep,
)
from simulator.motion_limits import MotionLimits

# ----------------------------------------------------------------------------- human geometry
# Approximate adult anthropometry (m). Needed only to convert "face + shoulders" / "waist up"
# into frame height; the real face size in the frame comes from the detector, see face_height_m in plan().
HEAD_HEIGHT_M = 0.23          # chin -> top of the head
CHIN_TO_CHEST_M = 0.22        # chin -> middle of the chest (lower bound of the "face + shoulders" shot)
CHIN_TO_WAIST_M = 0.47        # chin -> waist (lower bound of the "waist up" shot)
HEADROOM_M = 0.10             # "air" above the top of the head

# General safe distance from the camera to the face, m, for ordinary micro-movements (push-in etc.).
# PROJECT POLICY, not DJI data (specifications from www.dji.com are unavailable in this environment, and there is no person
# position in the telemetry). Rationale: an adult's outstretched arm ~0.75 m + a ~0.45 m margin for position-hold error
# and a gust of wind. **Confirmed by the author on 01.11.2026** ("1.2 m: yes").
MIN_SAFE_DISTANCE_M = 1.2

# Lower distance limit for a PORTRAIT, m. Author's decision of 01.11.2026: for a portrait the drone "may fly
# closer" than the general safe distance rather than compensate with a crop. The value is an engineer's choice: the distance of a
# hand-held selfie (a phone is held ~0.5 m from the face); closer and the propeller wash hits the face and the drone blocks
# the interlocutor. At FOV ~70 degrees "waist up" (0.55-0.57 m) fits without a crop, while "face + shoulders" (0.38-0.39 m)
# hits this limit and is made up with a ~1.3x crop.
PORTRAIT_MIN_DISTANCE_M = 0.5

# Digital crop: 4K (3840x2160) -> 1080p gives exactly 2x with no loss of resolution at 1080p. More makes the picture softer.
MAX_DIGITAL_ZOOM = 2.0

# Default vertical field of view as in CompositionAnalyzer (70 degrees, 16:9). The real Neo 2 camera FOV is
# NOT confirmed: the field `.3.2.15.1` = 2052.4 px looks like a focal length for 4000x3000, which gives
# ~72.3 degrees vertically for 4:3 (data/DJI_METADATA_FIELDS.md, "not confirmed").
DEFAULT_FOV_DEG = 70.0
DEFAULT_ASPECT = 16 / 9

# Neo 2 camera for portraits. Author (01.11.2026): the Neo 2 has no vertical frame, a portrait is shot in 4:3;
# this is also more convenient: the frame is taller than 16:9 at the same distance. FOV from `.3.2.15.1` is NOT confirmed.
NEO2_FOCAL_PX_4000x3000 = 2052.4
NEO2_CAMERA_4_3 = {
    "fov_deg": math.degrees(2 * math.atan(1500 / NEO2_FOCAL_PX_4000x3000)),   # ≈ 72.3°
    "aspect": 4 / 3,
}

# The camera slightly above eye level is the classic portrait angle, and the face is not shot "from below".
CAMERA_ABOVE_FACE_M = 0.10


@dataclass(frozen=True)
class ShotPreset:
    """Shot plan: how many meters of the world fit vertically in the frame at the face distance."""
    name: str
    title: str
    frame_height_m: float                       # frame height in meters at the face plane
    camera_above_face_m: float = CAMERA_ABOVE_FACE_M

    @property
    def face_height_frac(self) -> float:
        """Share of the frame HEIGHT given to the face (chin -> top of the head)."""
        return HEAD_HEIGHT_M / self.frame_height_m

    @property
    def face_v(self) -> float:
        """Where the face center is vertically in normalized frame coordinates [-1, 1] (v > 0 is below center):
        the top of the frame = top of the head + HEADROOM_M."""
        from_top = HEADROOM_M + HEAD_HEIGHT_M / 2.0
        return -1.0 + 2.0 * from_top / self.frame_height_m


SHOTS: Dict[str, ShotPreset] = {
    # "face + shoulders" (medium close-up): the bottom of the frame is the middle of the chest
    "close_up": ShotPreset("close_up", "face + shoulders", HEADROOM_M + HEAD_HEIGHT_M + CHIN_TO_CHEST_M),
    # "waist up" (medium shot): the bottom of the frame is the waist
    "medium": ShotPreset("medium", "waist up", HEADROOM_M + HEAD_HEIGHT_M + CHIN_TO_WAIST_M),
}


@dataclass
class PortraitPlan:
    shot: str
    face_pos: np.ndarray
    camera_pos: np.ndarray
    yaw: float                      # camera heading (convention cinematography.look_at_yaw)
    pitch: float                    # camera tilt, > 0 means down
    distance_m: float               # camera -> face distance (after the lower limit)
    ideal_distance_m: float         # distance for the required magnification without the limit
    face_height_frac_desired: float
    face_height_frac_achieved: float
    face_v: float
    zoom: float                     # the crop the plan was computed with
    zoom_required: float            # the crop needed for the desired magnification at distance_m
    distance_clamped: bool          # the distance had to be increased to the lower limit (min_distance_m)
    feasible: bool                  # the desired magnification is reachable by a crop <= MAX_DIGITAL_ZOOM
    min_distance_m: float = MIN_SAFE_DISTANCE_M   # which lower limit applied in this plan
    below_safe_distance: bool = False  # the plan takes the drone closer than the general safe distance (author's decision)
    pitch_ok: Optional[bool] = None  # tilt within the observed camera travel (if limits are given)
    notes: List[str] = field(default_factory=list)


class PortraitPlanner:
    """Computes the shooting point for a portrait shot with a given share of the frame for the face."""

    def __init__(self, fov_deg: float = DEFAULT_FOV_DEG, aspect: float = DEFAULT_ASPECT,
                 min_distance_m: float = MIN_SAFE_DISTANCE_M, zoom_max: float = MAX_DIGITAL_ZOOM,
                 limits: Optional[MotionLimits] = None,
                 portrait_min_distance_m: float = PORTRAIT_MIN_DISTANCE_M,
                 prefer_close: bool = True):
        """prefer_close=True (author's decision): for the sake of magnification the drone flies closer than min_distance_m, but not
        closer than portrait_min_distance_m; the rest of the magnification comes from a crop. prefer_close=False: not closer than
        min_distance_m, magnification by crop only."""
        if not 1.0 <= fov_deg < 180.0:
            raise ValueError("fov_deg must be in (1, 180)")
        if min_distance_m <= 0 or portrait_min_distance_m <= 0:
            raise ValueError("distances must be > 0")
        if portrait_min_distance_m > min_distance_m:
            raise ValueError("portrait_min_distance_m cannot be greater than min_distance_m")
        self.fov_deg = float(fov_deg)
        self.aspect = float(aspect)
        self.min_distance_m = float(min_distance_m)
        self.portrait_min_distance_m = float(portrait_min_distance_m)
        self.prefer_close = bool(prefer_close)
        self.zoom_max = float(zoom_max)
        self.limits = limits

    @classmethod
    def for_neo2(cls, **kwargs) -> "PortraitPlanner":
        """Planner with the Neo 2 camera in 4:3 (FOV ~ 72.3 degrees vertically, not confirmed)."""
        params = dict(NEO2_CAMERA_4_3)
        params.update(kwargs)
        return cls(**params)

    @property
    def floor_m(self) -> float:
        """The effective lower distance limit."""
        return self.portrait_min_distance_m if self.prefer_close else self.min_distance_m

    def focal(self, zoom: float = 1.0) -> float:
        """Normalized focal length (half the frame vertically = 1), as in CompositionAnalyzer."""
        return zoom / math.tan(math.radians(self.fov_deg) / 2.0)

    def distance_for_face_fraction(self, face_frac: float, face_height_m: float = HEAD_HEIGHT_M,
                                   zoom: float = 1.0) -> float:
        """The distance at which a face of height face_height_m occupies face_frac of the frame height."""
        if not 0.0 < face_frac <= 1.0:
            raise ValueError("face_frac must be in (0, 1]")
        return face_height_m * self.focal(zoom) / (2.0 * face_frac)

    def face_fraction_at(self, distance_m: float, face_height_m: float = HEAD_HEIGHT_M,
                         zoom: float = 1.0) -> float:
        return face_height_m * self.focal(zoom) / (2.0 * distance_m)

    @staticmethod
    def resolve(shot) -> ShotPreset:
        if isinstance(shot, ShotPreset):
            return shot
        if shot not in SHOTS:
            raise ValueError(f"unknown shot {shot!r}; available: {sorted(SHOTS)}")
        return SHOTS[shot]

    def plan(self, shot, face_pos: np.ndarray, drone_pos: np.ndarray, zoom: float = 1.0,
             face_height_m: float = HEAD_HEIGHT_M) -> PortraitPlan:
        """Shooting point at the current azimuth (the drone does not circle the person), at a safe distance,
        the camera slightly above the eyes; heading toward the face; tilt so that the face center lands on the plan's face_v."""
        preset = self.resolve(shot)
        if zoom < 1.0:
            raise ValueError("zoom (crop) cannot be less than 1")
        face = np.asarray(face_pos, dtype=float)
        drone = np.asarray(drone_pos, dtype=float)
        notes: List[str] = []

        desired = preset.face_height_frac * (face_height_m / HEAD_HEIGHT_M)  # scale for the real face
        ideal = preset.frame_height_m * (face_height_m / HEAD_HEIGHT_M) * self.focal(zoom) / 2.0
        floor = self.floor_m
        distance = max(ideal, floor)
        clamped = distance > ideal + 1e-12
        below_safe = distance < self.min_distance_m - 1e-12
        achieved = self.face_fraction_at(distance, face_height_m, zoom)
        zoom_required = zoom * distance / ideal if clamped else zoom
        feasible = zoom_required <= self.zoom_max + 1e-9
        if clamped:
            notes.append(f"distance {ideal:.2f} m is closer than the limit {floor:.2f} m -> "
                         f"{distance:.2f} m; face {achieved:.0%} of the frame height instead of {desired:.0%}; "
                         f"crop {zoom_required:.2f}x needed" + ("" if feasible else f" > {self.zoom_max}x (unreachable)"))
        if below_safe:
            notes.append(f"approach closer than the general safe distance {self.min_distance_m:.2f} m "
                         f"(portrait, author's decision): approach smoothly, the person must see the drone")

        dz = preset.camera_above_face_m
        if dz >= distance:
            dz = 0.5 * distance
            notes.append("distance is less than the camera rise above the face: the rise was reduced")
        horiz = math.sqrt(distance * distance - dz * dz)
        bearing = drone[:2] - face[:2]
        norm = float(np.linalg.norm(bearing))
        if norm < 1e-9:
            bearing = np.array([0.0, -1.0])      # drone above the face: stand to the south, the camera looks along +Y
            notes.append("drone is above the target: azimuth chosen by default (the camera looks along +Y)")
        else:
            bearing = bearing / norm
        camera_pos = np.array([face[0] + bearing[0] * horiz, face[1] + bearing[1] * horiz, face[2] + dz])
        yaw = look_at_yaw(camera_pos, face)
        # Target angle below the optical axis before tilt = atan2(dz, horiz); we want tan(angle after) = v / focal.
        placement = math.atan(preset.face_v / self.focal(zoom))      # < 0: the face is above the frame center
        pitch = math.atan2(dz, horiz) - placement
        pitch_ok = self.limits.camera_pitch_ok(pitch) if self.limits is not None else None
        if pitch_ok is False and pitch > 0:
            # Downward tilt exceeds the observed camera travel: lower the camera toward eye level (smaller dz)
            # by as much as needed (but not below the eyes); the face position in the frame is preserved.
            max_down = math.radians(self.limits.camera_pitch_down_deg)
            elev = max(0.0, max_down + placement)                    # permissible atan2(dz, horiz)
            dz_new = distance * math.sin(elev)
            if dz_new < dz:
                notes.append(f"downward tilt {math.degrees(pitch):.1f} deg is more than the camera travel "
                             f"{self.limits.camera_pitch_down_deg} deg -> camera lowered from +{dz:.2f} to +{dz_new:.2f} m above the face")
                dz = dz_new
                horiz = math.sqrt(distance * distance - dz * dz)
                camera_pos = np.array([face[0] + bearing[0] * horiz, face[1] + bearing[1] * horiz, face[2] + dz])
                yaw = look_at_yaw(camera_pos, face)
                pitch = math.atan2(dz, horiz) - placement
                pitch_ok = self.limits.camera_pitch_ok(pitch)
        if pitch_ok is False:
            notes.append(f"camera tilt {math.degrees(pitch):.1f} deg is outside the observed travel "
                         f"[-{self.limits.camera_pitch_up_deg}, {self.limits.camera_pitch_down_deg}]°")
        return PortraitPlan(
            shot=preset.name, face_pos=face, camera_pos=camera_pos, yaw=yaw, pitch=pitch,
            distance_m=distance, ideal_distance_m=ideal,
            face_height_frac_desired=desired, face_height_frac_achieved=achieved, face_v=preset.face_v,
            zoom=zoom, zoom_required=zoom_required, distance_clamped=clamped, feasible=feasible,
            min_distance_m=floor, below_safe_distance=below_safe, pitch_ok=pitch_ok, notes=notes,
        )

    def project_face(self, plan: PortraitPlan) -> Optional[Tuple[float, float]]:
        """Where the face center projects at the plan's (camera_pos, yaw, pitch): for self-checking."""
        cam = CompositionAnalyzer._world_to_camera(plan.face_pos, plan.camera_pos, plan.yaw, plan.pitch)
        return CompositionAnalyzer._camera_to_image(cam, self.fov_deg, self.aspect)


class PortraitApproach(CinematicMovement):
    """Smooth straight-line approach from start_pos to end_pos (smoothstep). If limits are given,
    the duration is stretched so that the speed/acceleration peaks do not exceed the real ones."""

    def __init__(self, target_pos: np.ndarray, start_pos: np.ndarray, end_pos: np.ndarray,
                 duration: float = 4.0, limits: Optional[MotionLimits] = None):
        super().__init__(target_pos, duration)
        self.start_pos = np.array(start_pos, dtype=float)
        self.end_pos = np.array(end_pos, dtype=float)
        self.requested_duration = float(duration)
        self.duration_clamped = False
        delta = self.end_pos - self.start_pos
        self.path_horizontal = float(np.hypot(delta[0], delta[1]))
        self.path_vertical = float(abs(delta[2]))
        if limits is not None:
            minimum = limits.min_duration_line(self.path_horizontal, self.path_vertical, "ease_in_out")
            self.duration, self.duration_clamped = limits.clamp_duration(duration, minimum)
        if self.duration <= 0:
            self.duration = 1e-6

    def update(self, dt: float, current_pos: np.ndarray) -> np.ndarray:
        self.elapsed += dt
        t = min(self.elapsed / self.duration, 1.0)
        if t >= 1.0:
            self.finished = True
        return self.start_pos + (self.end_pos - self.start_pos) * smoothstep(t)


# ----------------------------------------------------------------------------- face occlusion
BBox = Tuple[float, float, float, float]


def bbox_from_points(points: np.ndarray, margin: float = 0.0) -> Optional[BBox]:
    """Bbox (x0, y0, x1, y1) from points (N, 2+) in frame coordinates; margin is a fraction of the larger side."""
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return None
    pts = pts[np.isfinite(pts[:, :2]).all(axis=1)]
    if pts.shape[0] == 0:
        return None
    x0, y0 = pts[:, 0].min(), pts[:, 1].min()
    x1, y1 = pts[:, 0].max(), pts[:, 1].max()
    pad = margin * max(x1 - x0, y1 - y0)
    return (float(x0 - pad), float(y0 - pad), float(x1 + pad), float(y1 + pad))


def face_bbox_from_pose(pose_xy: np.ndarray, margin: float = 0.35) -> Optional[BBox]:
    """Face bbox from MediaPipe Pose points 0-10 (nose, eyes, ears, mouth). The points lie inside the face,
    so the bbox is expanded by margin (the chin and forehead are not labeled)."""
    pts = np.asarray(pose_xy, dtype=float)
    if pts.ndim != 2 or pts.shape[0] < 11:
        return None
    return bbox_from_points(pts[:11, :2], margin)


def hand_bbox_from_landmarks(landmarks: np.ndarray, margin: float = 0.1) -> Optional[BBox]:
    """Hand bbox from the 21 MediaPipe Hands points (x, y normalized)."""
    return bbox_from_points(np.asarray(landmarks, dtype=float)[:, :2], margin)


def bbox_area(b: BBox) -> float:
    return max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])


def bbox_intersection(a: BBox, b: BBox) -> Optional[BBox]:
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    if x1 <= x0 or y1 <= y0:
        return None
    return (x0, y0, x1, y1)


def face_occlusion_ratio(face: BBox, hands: Iterable[BBox]) -> float:
    """Share of the face area covered by hands (union of overlaps; for >= 3 hands, the sum, no more than 1)."""
    area = bbox_area(face)
    if area <= 0:
        return 0.0
    inter = [r for r in (bbox_intersection(face, h) for h in hands) if r is not None]
    if not inter:
        return 0.0
    covered = sum(bbox_area(r) for r in inter)
    if len(inter) == 2:
        both = bbox_intersection(inter[0], inter[1])
        if both is not None:
            covered -= bbox_area(both)
    return float(min(1.0, covered / area))


@dataclass
class OcclusionDecision:
    state: str            # 'clear' | 'occluded' | 'repositioning' | 'no_face'
    ratio: float          # share of the face under hands in this frame
    frame_ok: bool        # the face is clear: the frame is usable as a portrait
    action: str           # 'none' | 'hold' (wait, do not touch the camera) | 'reposition' (move the shooting point)
    sidestep: int         # which way to move the camera: -1 left (in the frame), +1 right, 0 none needed
    reason: str


class FaceOcclusionGuard:
    """The "hand must not cover the face" rule with hysteresis.

    Occlusion is counted if >= enter_ratio of the face area is covered by a hand for enter_frames consecutive frames;
    it is cleared when < exit_ratio for exit_frames consecutive frames. While the face is occluded the action is 'hold':
    do not continue the portrait move, the frame is marked frame_ok=False (recording is not interrupted).
    If the occlusion lasts reposition_after_frames frames OUTSIDE a gesture, 'reposition' is issued once
    with the camera shift direction, then cooldown_frames without repeated shifts.
    During a gesture (gesture_active) and gesture_grace_frames after it a hand near the face is expected: the persistent
    occlusion counter is frozen and the camera is not jerked.
    """

    def __init__(self, enter_ratio: float = 0.25, exit_ratio: float = 0.10,
                 enter_frames: int = 15, exit_frames: int = 10,
                 reposition_after_frames: int = 45, gesture_grace_frames: int = 15,
                 cooldown_frames: int = 90):
        if not 0.0 <= exit_ratio < enter_ratio <= 1.0:
            raise ValueError("need 0 <= exit_ratio < enter_ratio <= 1")
        self.enter_ratio, self.exit_ratio = float(enter_ratio), float(exit_ratio)
        self.enter_frames, self.exit_frames = int(enter_frames), int(exit_frames)
        self.reposition_after_frames = int(reposition_after_frames)
        self.gesture_grace_frames = int(gesture_grace_frames)
        self.cooldown_frames = int(cooldown_frames)
        self.reset()

    def reset(self) -> None:
        self.state = "clear"
        self._occ_run = 0            # consecutive frames with occlusion
        self._clear_run = 0          # consecutive frames without occlusion
        self._persistent = 0         # frames of persistent occlusion outside a gesture (toward the reposition threshold)
        self._grace = 0              # remaining "grace" frames after a gesture
        self._cooldown = 0
        self._last_sidestep = 0
        self.last_decision: Optional[OcclusionDecision] = None

    @property
    def in_cooldown(self) -> bool:
        return self._cooldown > 0

    @staticmethod
    def _sidestep(face: BBox, hands: Sequence[BBox]) -> int:
        """A hand to the right of the face center -> move the camera left (a nearby object shifts right more than the face), and vice versa."""
        fcx = 0.5 * (face[0] + face[2])
        overl = [(bbox_area(r), 0.5 * (h[0] + h[2])) for h in hands
                 for r in (bbox_intersection(face, h),) if r is not None]
        if not overl:
            return 0
        area, hcx = max(overl)
        return -1 if hcx >= fcx else 1

    def update(self, face_bbox: Optional[BBox], hand_bboxes: Sequence[BBox],
               gesture_active: bool = False) -> OcclusionDecision:
        if self._cooldown > 0:
            self._cooldown -= 1
        if gesture_active:
            self._grace = self.gesture_grace_frames
        in_gesture = gesture_active or self._grace > 0   # exactly gesture_grace_frames frames after a gesture
        if not gesture_active and self._grace > 0:
            self._grace -= 1

        if face_bbox is None or bbox_area(face_bbox) <= 0:
            decision = OcclusionDecision("no_face", 0.0, False, "hold", 0, "face not found")
            self.last_decision = decision
            return decision

        hands = [h for h in hand_bboxes if h is not None]
        ratio = face_occlusion_ratio(face_bbox, hands)
        threshold = self.enter_ratio if self.state == "clear" else self.exit_ratio
        occluded_now = ratio >= threshold
        if occluded_now:
            self._occ_run += 1
            self._clear_run = 0
            self._last_sidestep = self._sidestep(face_bbox, hands) or self._last_sidestep
        else:
            self._clear_run += 1
            self._occ_run = 0

        entered_now = False
        if self.state == "clear":
            if self._occ_run >= self.enter_frames:
                self.state = "occluded"
                self._persistent = 0
                entered_now = True
        elif self._clear_run >= self.exit_frames:
            self.state = "clear"
            self._persistent = 0

        if self.state == "clear":
            reason = "face is clear"
            if occluded_now:
                reason = "hand near the face, waiting for confirmation" + (" (gesture)" if in_gesture else "")
            decision = OcclusionDecision("clear", ratio, True, "none", 0, reason)
        else:
            action, sidestep = "hold", 0
            if in_gesture:
                reason = "hand near the face during a gesture: waiting, not touching the camera"
            else:
                if not entered_now:
                    self._persistent += 1      # frames of persistent occlusion after entering the state
                reason = "face is occluded: waiting"
                # Repeated shift (if the first did not help): only after the cooldown
                if self._persistent >= self.reposition_after_frames and self._cooldown == 0:
                    action = "reposition"
                    sidestep = self._last_sidestep or -1
                    self.state = "repositioning"
                    self._cooldown = self.cooldown_frames
                    reason = f"occlusion persists: moving the shooting point ({'left' if sidestep < 0 else 'right'})"
                elif self.state == "repositioning":
                    reason = "moving the shooting point, waiting for the face to clear"
            decision = OcclusionDecision(self.state, ratio, False, action, sidestep, reason)
        self.last_decision = decision
        return decision
