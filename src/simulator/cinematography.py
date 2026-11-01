"""Frame composition and drone micro-movements.

COORDINATE SYSTEMS AND HEADING CONVENTION (shared by simulator/, main.py and visualizer/):
  World:  +X right (east), +Y forward (north), +Z up.
  Camera: +X right, +Y down, +Z forward (into the scene); the frame is normalized to [-1, 1] on both axes,
          u > 0 is right of center, v > 0 is below center; fov is VERTICAL, aspect = width/height.
  Heading psi (yaw): camera view direction forward = (sin psi, cos psi, 0).
          psi = 0: the camera looks along +Y; psi > 0: rotation CLOCKWISE seen from above (toward +X).
          This is a compass heading, like body_yaw in DJI telemetry with X = east, Y = north.
          The "look at the target" heading: look_at_yaw(drone_pos, target_pos) = atan2(dx, dy).
          DO NOT confuse it with the mathematical angle atan2(dy, dx) from +X counterclockwise: psi = pi/2 - theta
          (yaw_from_math_angle). main.py made exactly this mistake until 01.11.2026.
  Camera pitch: > 0 means the camera looks down (rotation about the camera X axis after the heading).
  Drone.angles[2] (psi of the physical model, R_z counterclockwise from +X) is a DIFFERENT convention:
          camera_yaw = drone_psi_to_camera_yaw(psi) = pi/2 - psi. DECISION (engineering; the author left it to
          discretion on 01.11.2026): the body's "forward" = the body +X axis, as in Drone._get_rotation_matrix
          (roll about X, pitch about Y: the standard body frame). When connecting the physics to
          CinematicController, convert exactly this way.
          visualizer/sim_bridge.py writes the camera heading directly into drone.angles[2] (kinematics without physics).

Composition lines in normalized coordinates [-1, 1]:
  thirds         : +-1/3        (33.3 % / 66.7 % of the frame width and height),
  golden ratio   : +-(2/phi - 1) = +-0.236 (38.2 % / 61.8 % of the frame).
  Before 01.11.2026 it was +-1/phi = +-0.618, which is 19.1 % / 80.9 % of the frame, lines at the edges (a bug found
  by the visualizer session). Frame fraction: frame_fraction(u) = (u + 1) / 2.
"""
import math
import numpy as np
from typing import List, Tuple, Optional, TYPE_CHECKING

from simulator.motion_limits import MotionLimits

if TYPE_CHECKING:  # pragma: no cover
    from simulator.framing import OcclusionDecision, PortraitPlan

# Rule of thirds grid lines (normalized coordinates: -1 to 1)
THIRDS_X = [-1/3, 1/3]
THIRDS_Y = [-1/3, 1/3]

# Golden ratio: lines at 1/φ² = 38.2 % and 1/φ = 61.8 % of the frame → ±(2/φ − 1) in [-1, 1]
PHI = (1 + 5**0.5) / 2
GOLDEN_FRACTIONS = (1 / PHI**2, 1 / PHI)          # (0.382, 0.618): fractions of frame width/height
GOLDEN_X = [2 * f - 1 for f in GOLDEN_FRACTIONS]  # [-0.236, +0.236]
GOLDEN_Y = [2 * f - 1 for f in GOLDEN_FRACTIONS]

# Sideways shift of the shooting point under persistent face occlusion by a hand (an arc around the person, degrees).
# 20 degrees at a distance of 1.2 m is ~0.4 m sideways: the hand (~0.3 m closer than the face) moves across the frame by about
# a face width relative to the face (parallax), and the face is revealed.
OCCLUSION_SIDESTEP_DEG = 20.0


# ----------------------------------------------------------------------------- heading and frame fractions
def look_at_yaw(drone_pos, target_pos) -> float:
    """Camera heading at which it looks at the target (horizontally): psi = atan2(dx, dy)."""
    dx = float(target_pos[0] - drone_pos[0])
    dy = float(target_pos[1] - drone_pos[1])
    return math.atan2(dx, dy)


def yaw_to_forward(yaw: float) -> np.ndarray:
    """Unit camera view vector in the world for heading psi: (sin psi, cos psi, 0)."""
    return np.array([math.sin(yaw), math.cos(yaw), 0.0])


def yaw_from_math_angle(theta: float) -> float:
    """Mathematical angle theta = atan2(dy, dx) (from +X counterclockwise) -> camera heading psi = pi/2 - theta."""
    return math.pi / 2 - theta


def drone_psi_to_camera_yaw(psi: float) -> float:
    """Drone.angles[2] of the physical model (R_z from +X counterclockwise, "forward" = body +X axis) -> camera heading."""
    return yaw_from_math_angle(psi)


def wrap_angle(a: float) -> float:
    """Wraps an angle to (-pi, pi]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def frame_fraction(u: float) -> float:
    """Normalized frame coordinate [-1, 1] -> fraction of frame width/height [0, 1] from the left/top edge."""
    return (u + 1.0) / 2.0


def smoothstep(t: float) -> float:
    """Smooth profile 3t^2 - 2t^3 on [0, 1] (ease_in_out)."""
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


class CompositionAnalyzer:
    """
    Analyzes scene composition using rule of thirds and golden ratio.
    All coordinate operations assume a pinhole camera model.
    Axis and heading conventions are in the module docstring.
    """

    @staticmethod
    def _world_to_camera(target_pos: np.ndarray,
                         drone_pos: np.ndarray,
                         drone_yaw: float,
                         drone_pitch: float = 0.0) -> np.ndarray:
        """
        Projects world-space target into camera-local coordinates.
        World: +X right, +Y forward, +Z up.
        Camera: +X right, +Y down, +Z forward (into scene).
        drone_yaw is the camera heading: forward = (sin psi, cos psi) (see look_at_yaw); drone_pitch > 0 means down.
        """
        rel = target_pos - drone_pos
        cos_y, sin_y = np.cos(drone_yaw), np.sin(drone_yaw)
        # World forward (+Y) and right (+X) rotated by yaw
        right_x =  cos_y
        right_y = -sin_y
        forward_x =  sin_y
        forward_y =  cos_y
        cam_x = rel[0] * right_x + rel[1] * right_y
        cam_y = -rel[2]  # world Z up -> camera Y down
        cam_z = rel[0] * forward_x + rel[1] * forward_y
        # Apply pitch: rotate around camera X axis
        cos_p, sin_p = np.cos(drone_pitch), np.sin(drone_pitch)
        y_rot = cos_p * cam_y - sin_p * cam_z
        z_rot = sin_p * cam_y + cos_p * cam_z
        return np.array([cam_x, y_rot, z_rot])

    @staticmethod
    def _camera_to_image(point_3d: np.ndarray,
                         fov_deg: float = 70.0,
                         aspect: float = 16/9) -> Optional[Tuple[float, float]]:
        """Projects a 3D camera-space point onto normalized image coords [-1,1]."""
        if point_3d[2] <= 0:
            return None
        fov_rad = np.deg2rad(fov_deg)
        focal = 1.0 / np.tan(fov_rad / 2)
        nx = focal * point_3d[0] / point_3d[2] / aspect
        ny = focal * point_3d[1] / point_3d[2]
        if abs(nx) > 1.5 or abs(ny) > 1.5:
            return None
        return (nx, ny)

    @staticmethod
    def project(target_pos: np.ndarray, drone_pos: np.ndarray, drone_yaw: float,
                drone_pitch: float = 0.0, fov_deg: float = 70.0,
                aspect: float = 16/9) -> Optional[Tuple[float, float]]:
        """Projection of the target into normalized frame coordinates (u, v), or None if outside the frame/behind the camera."""
        cam = CompositionAnalyzer._world_to_camera(target_pos, drone_pos, drone_yaw, drone_pitch)
        return CompositionAnalyzer._camera_to_image(cam, fov_deg, aspect)

    @staticmethod
    def _grid_score(uv: Optional[Tuple[float, float]], xs, ys) -> float:
        if uv is None:
            return 0.0
        u, v = uv
        min_dist = min(np.hypot(u - gx, v - gy) for gx in xs for gy in ys)
        # Max possible distance in normalized coords is ~sqrt(2)
        return max(0.0, 1.0 - min_dist / 1.2)

    @staticmethod
    def rule_of_thirds_score(target_pos: np.ndarray,
                             drone_pos: np.ndarray,
                             drone_yaw: float,
                             drone_pitch: float = 0.0,
                             fov_deg: float = 70.0) -> float:
        """
        Returns composition score [0,1] based on rule of thirds.
        1.0 = target perfectly at a thirds intersection.
        0.0 = target at frame edge or outside.
        """
        uv = CompositionAnalyzer.project(target_pos, drone_pos, drone_yaw, drone_pitch, fov_deg)
        return CompositionAnalyzer._grid_score(uv, THIRDS_X, THIRDS_Y)

    @staticmethod
    def golden_ratio_score(target_pos: np.ndarray,
                           drone_pos: np.ndarray,
                           drone_yaw: float,
                           drone_pitch: float = 0.0,
                           fov_deg: float = 70.0) -> float:
        """
        Returns composition score [0,1] based on golden ratio intersections.
        """
        uv = CompositionAnalyzer.project(target_pos, drone_pos, drone_yaw, drone_pitch, fov_deg)
        return CompositionAnalyzer._grid_score(uv, GOLDEN_X, GOLDEN_Y)

    @staticmethod
    def ideal_position(target_pos: np.ndarray,
                       drone_pos: np.ndarray,
                       drone_yaw: float,
                       distance: float = 5.0,
                       method: str = "thirds") -> np.ndarray:
        """
        Computes the ideal drone position to frame the target using
        rule of thirds or golden ratio.

        Returns the recommended drone position as np.ndarray.
        """
        # Place the drone at a position that puts the target
        # at a thirds/golden intersection when looking at the target.
        # For simplicity: place drone at a distance along the line
        # from target to drone, but offset vertically.
        direction = drone_pos - target_pos
        dist = np.linalg.norm(direction)
        if dist < 0.01:
            return drone_pos.copy()
        direction /= dist
        # Apply a small vertical offset to create a thirds composition
        if method == "thirds":
            offset_ratio = 1/3
        else:
            offset_ratio = 1/PHI
        # Move the drone so the target appears at the upper-third intersection
        # This means the drone should be slightly below and to the side
        ideal = target_pos + direction * distance
        # Add a vertical offset so the target is at y = 1/3 of frame
        ideal[2] += distance * offset_ratio * 0.5
        return ideal


class CinematicMovement:
    """Base class for cinematic micro-movements."""

    def __init__(self, target_pos: np.ndarray, duration: float = 3.0, speed: float = 1.0):
        self.target_pos = np.array(target_pos, dtype=float)
        self.duration = duration
        self.requested_duration = float(duration)
        self.duration_clamped = False     # True if limits stretched the duration
        self.speed = speed
        self.elapsed = 0.0
        self.finished = False

    def _apply_limits(self, limits: Optional[MotionLimits], minimum: float) -> None:
        """Stretches duration up to minimum if real limits are given."""
        if limits is None:
            return
        self.duration, self.duration_clamped = limits.clamp_duration(self.duration, minimum)

    def update(self, dt: float, current_pos: np.ndarray) -> np.ndarray:
        """Returns the next drone position. Override in subclasses."""
        raise NotImplementedError

    def is_finished(self) -> bool:
        return self.finished or self.elapsed >= self.duration

    def reset(self):
        self.elapsed = 0.0
        self.finished = False


class PushIn(CinematicMovement):
    """Smoothly move the drone closer to the target along a fixed approach vector.

    limits are the real constraints (motion_limits.MotionLimits): the duration is stretched so
    that the speed/acceleration peaks over the path |start_distance - end_distance| do not exceed the limits."""

    def __init__(self, target_pos: np.ndarray,
                 start_distance: float,
                 end_distance: float,
                 start_pos: np.ndarray = None,
                 duration: float = 3.0,
                 ease: str = "ease_in_out",
                 limits: Optional[MotionLimits] = None):
        super().__init__(target_pos, duration)
        self.start_distance = start_distance
        self.end_distance = end_distance
        self.start_pos = start_pos
        self.ease = ease
        lh, lv = self._path_components()
        self._apply_limits(limits, limits.min_duration_line(lh, lv, ease) if limits else 0.0)

    def _approach_dir(self) -> Optional[np.ndarray]:
        base_pos = self.start_pos if self.start_pos is not None else self.target_pos - np.array([0, self.start_distance, 0])
        approach_dir = self.target_pos - base_pos
        approach_dist = np.linalg.norm(approach_dir)
        if approach_dist < 0.001:
            return None
        return approach_dir / approach_dist

    def _path_components(self) -> Tuple[float, float]:
        d = self._approach_dir()
        if d is None:
            return 0.0, 0.0
        length = abs(self.start_distance - self.end_distance)
        return length * float(np.hypot(d[0], d[1])), length * float(abs(d[2]))

    def _ease_factor(self, t: float) -> float:
        if self.ease == "linear":
            return t
        elif self.ease == "ease_in":
            return t * t
        elif self.ease == "ease_out":
            return 1 - (1 - t) * (1 - t)
        else:
            return t * t * (3 - 2 * t)

    def update(self, dt: float, current_pos: np.ndarray) -> np.ndarray:
        self.elapsed += dt
        t = min(self.elapsed / self.duration, 1.0)
        if t >= 1.0:
            self.finished = True
        ef = self._ease_factor(t)
        approach_dir = self._approach_dir()
        if approach_dir is None:
            return current_pos.copy()
        current_dist = self.start_distance + (self.end_distance - self.start_distance) * ef
        new_pos = self.target_pos - approach_dir * current_dist
        return new_pos


class PullOut(CinematicMovement):
    """Smoothly move the drone away from the target along a fixed retreat vector."""

    def __init__(self, target_pos: np.ndarray,
                 start_distance: float,
                 end_distance: float,
                 start_pos: np.ndarray = None,
                 duration: float = 3.0,
                 ease: str = "ease_out",
                 limits: Optional[MotionLimits] = None):
        super().__init__(target_pos, duration)
        self.start_distance = start_distance
        self.end_distance = end_distance
        self.start_pos = start_pos
        self.ease = ease
        if limits is not None:
            length = abs(end_distance - start_distance)
            if start_pos is not None:
                d = np.asarray(start_pos, dtype=float) - self.target_pos
                n = np.linalg.norm(d)
                d = d / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])
            else:
                d = np.array([1.0, 0.0, 0.0])   # the direction is known only in update(); treated as horizontal
            lh, lv = length * float(np.hypot(d[0], d[1])), length * float(abs(d[2]))
            self._apply_limits(limits, limits.min_duration_line(lh, lv, ease))

    def _ease_factor(self, t: float) -> float:
        if self.ease == "linear":
            return t
        elif self.ease == "ease_out":
            return 1 - (1 - t) * (1 - t)
        else:
            return t * t * (3 - 2 * t)

    def update(self, dt: float, current_pos: np.ndarray) -> np.ndarray:
        self.elapsed += dt
        t = min(self.elapsed / self.duration, 1.0)
        if t >= 1.0:
            self.finished = True
        ef = self._ease_factor(t)
        # Fixed retreat vector away from target
        if self.start_pos is not None:
            retreat_dir = self.start_pos - self.target_pos
        else:
            retreat_dir = current_pos - self.target_pos
        retreat_dist = np.linalg.norm(retreat_dir)
        if retreat_dist < 0.001:
            retreat_dir = np.array([1.0, 0.0, 0.0])
        else:
            retreat_dir /= retreat_dist
        current_dist = self.start_distance + (self.end_distance - self.start_distance) * ef
        new_pos = self.target_pos + retreat_dir * current_dist
        return new_pos


class Sweep(CinematicMovement):
    """Lateral arc movement around the target.

    The arc angle is mathematical (atan2(dy, dx) from +X counterclockwise) around the target; it has
    nothing to do with the camera heading: during an orbit the camera looks at the target (look_at_yaw).
    limits: the duration is stretched by the tangential speed, accelerations and the camera angular
    speed. The jump to the arc start point (if the drone is not on it) is not accounted for by limits; use
    CinematicController.start_sweep(from_current=True)."""

    def __init__(self, target_pos: np.ndarray,
                 radius: float,
                 start_angle_deg: float,
                 end_angle_deg: float,
                 altitude: float,
                 duration: float = 4.0,
                 ease: str = "ease_in_out",
                 limits: Optional[MotionLimits] = None):
        super().__init__(target_pos, duration)
        self.radius = radius
        self.start_angle = np.deg2rad(start_angle_deg)
        self.end_angle = np.deg2rad(end_angle_deg)
        self.altitude = altitude
        self.ease = ease
        if limits is not None:
            self._apply_limits(limits, limits.min_duration_arc(radius, self.end_angle - self.start_angle, ease))

    def _ease_factor(self, t: float) -> float:
        if self.ease == "linear":
            return t
        elif self.ease == "ease_in_out":
            return t * t * (3 - 2 * t)
        else:
            return t

    def update(self, dt: float, current_pos: np.ndarray) -> np.ndarray:
        self.elapsed += dt
        t = min(self.elapsed / self.duration, 1.0)
        if t >= 1.0:
            self.finished = True
        ef = self._ease_factor(t)
        angle = self.start_angle + (self.end_angle - self.start_angle) * ef
        x = self.target_pos[0] + self.radius * np.cos(angle)
        y = self.target_pos[1] + self.radius * np.sin(angle)
        return np.array([x, y, self.altitude])


class CinematicController:
    """
    High-level controller for cinematic drone movements.
    Combines composition analysis with micro-movement generation.

    limits are the real Neo 2 constraints (motion_limits.NEO2_NEAR_PERSON etc.); None means no constraints
    (behavior before 01.11.2026). gimbal_pitch is the camera tilt set by the last portrait plan
    (> 0 means down); used in get_composition_score.
    """

    def __init__(self, drone, limits: Optional[MotionLimits] = None):
        self.drone = drone
        self.limits = limits
        self.active_movement: Optional[CinematicMovement] = None
        self.target_pos: Optional[np.ndarray] = None
        self.composer = CompositionAnalyzer()
        self.gimbal_pitch = 0.0
        self.desired_yaw: Optional[float] = None
        self.portrait_plan: Optional["PortraitPlan"] = None
        self.occlusion_guard = None            # created lazily in observe_frame()
        self.last_occlusion: Optional["OcclusionDecision"] = None
        self.last_reposition: Optional[dict] = None

    def set_target(self, target_pos: np.ndarray):
        self.target_pos = np.array(target_pos, dtype=float)

    def start_push_in(self, target_pos: np.ndarray = None,
                      end_distance: float = 2.0,
                      duration: float = 3.0):
        if target_pos is not None:
            self.set_target(target_pos)
        if self.target_pos is None:
            return
        start_dist = np.linalg.norm(self.drone.pos - self.target_pos)
        self.active_movement = PushIn(
            self.target_pos, start_dist, end_distance,
            start_pos=self.drone.pos.copy(), duration=duration, limits=self.limits)

    def start_pull_out(self, target_pos: np.ndarray = None,
                       end_distance: float = 8.0,
                       duration: float = 3.0):
        if target_pos is not None:
            self.set_target(target_pos)
        if self.target_pos is None:
            return
        start_dist = np.linalg.norm(self.drone.pos - self.target_pos)
        self.active_movement = PullOut(
            self.target_pos, start_dist, end_distance,
            start_pos=self.drone.pos.copy(), duration=duration, limits=self.limits)

    def start_sweep(self, target_pos: np.ndarray = None,
                    radius: Optional[float] = 4.0,
                    arc_deg: float = 90.0,
                    duration: float = 4.0,
                    from_current: bool = False):
        """Arc around the target. By default (as before) the arc is centered on the current azimuth;
        the drone jumps to its start. from_current=True: the arc starts at the current azimuth
        and goes through arc_deg (the sign is the direction: + counterclockwise seen from above, i.e. the camera moves right in the frame);
        radius=None means the current horizontal radius (no jump)."""
        if target_pos is not None:
            self.set_target(target_pos)
        if self.target_pos is None:
            return
        offset = self.drone.pos - self.target_pos
        current_angle = np.rad2deg(np.arctan2(offset[1], offset[0]))
        if radius is None:
            radius = float(np.hypot(offset[0], offset[1]))
            if radius < 1e-6:
                return
        if from_current:
            start_angle, end_angle = current_angle, current_angle + arc_deg
        else:
            start_angle = current_angle - arc_deg / 2
            end_angle = current_angle + arc_deg / 2
        self.active_movement = Sweep(
            self.target_pos, radius, start_angle, end_angle,
            self.drone.pos[2], duration, limits=self.limits)

    # ------------------------------------------------------------------ portrait
    def start_portrait(self, shot: str = "close_up", face_pos: np.ndarray = None,
                       duration: float = 4.0, zoom: float = 1.0, planner=None,
                       face_height_m: Optional[float] = None,
                       prefer_close: bool = True) -> Optional["PortraitPlan"]:
        """Portrait shot: the target (or face_pos) is the face; a smooth approach to the plan point, the duration
        is stretched by limits. prefer_close=True (author's decision of 01.11.2026): for the sake of magnification the drone
        flies closer than the general safe distance, but not closer than framing.PORTRAIT_MIN_DISTANCE_M;
        False means not closer than framing.MIN_SAFE_DISTANCE_M. The default planner uses the Neo 2 camera in 4:3.
        Returns a PortraitPlan (camera, heading, tilt, magnification, required crop) or None without a target."""
        from simulator.framing import HEAD_HEIGHT_M, PortraitApproach, PortraitPlanner
        if face_pos is not None:
            self.set_target(face_pos)
        if self.target_pos is None:
            return None
        if planner is None:
            planner = PortraitPlanner.for_neo2(limits=self.limits, prefer_close=prefer_close)
        plan = planner.plan(shot, self.target_pos, self.drone.pos, zoom=zoom,
                            face_height_m=HEAD_HEIGHT_M if face_height_m is None else face_height_m)
        self.active_movement = PortraitApproach(self.target_pos, self.drone.pos.copy(), plan.camera_pos,
                                                duration=duration, limits=self.limits)
        self.portrait_plan = plan
        self.gimbal_pitch = plan.pitch
        self.desired_yaw = plan.yaw
        return plan

    # ------------------------------------------------------------------ hand does not cover the face
    def observe_frame(self, face_bbox, hand_bboxes, gesture_active: bool = False,
                      sidestep_deg: float = OCCLUSION_SIDESTEP_DEG,
                      duration: float = 2.0) -> "OcclusionDecision":
        """A frame from the detector: face and hand bboxes ([0, 1], x right, y down). Hysteresis is in FaceOcclusionGuard.
        action 'hold' means wait (the frame is marked frame_ok=False, recording is not interrupted);
        action 'reposition' means, if the drone is free, a sideways shift along an arc around the target from the current azimuth.
        Shifting the camera left in the frame = the arc angle decreases (see the test), right = it increases."""
        from simulator.framing import FaceOcclusionGuard
        if self.occlusion_guard is None:
            self.occlusion_guard = FaceOcclusionGuard()
        decision = self.occlusion_guard.update(face_bbox, hand_bboxes, gesture_active)
        self.last_occlusion = decision
        if decision.action == "reposition" and self.target_pos is not None and not self.is_active():
            arc = decision.sidestep * sidestep_deg
            self.start_sweep(radius=None, arc_deg=arc, duration=duration, from_current=True)
            self.last_reposition = {"arc_deg": arc, "sidestep": decision.sidestep, "reason": decision.reason}
        return decision

    def update(self, dt: float) -> Optional[np.ndarray]:
        """Updates the active movement and returns target position or None."""
        if self.active_movement is None or self.active_movement.is_finished():
            self.active_movement = None
            return None
        return self.active_movement.update(dt, self.drone.pos)

    def get_composition_score(self, method: str = "thirds") -> float:
        """Frame evaluation at the current position. drone.angles[2] is interpreted as the camera heading (the module's
        convention; this is how visualizer/sim_bridge sets it). For a physical Drone use drone_psi_to_camera_yaw()."""
        if self.target_pos is None:
            return 0.0
        if method == "golden":
            return self.composer.golden_ratio_score(
                self.target_pos, self.drone.pos, self.drone.angles[2], self.gimbal_pitch)
        return self.composer.rule_of_thirds_score(
            self.target_pos, self.drone.pos, self.drone.angles[2], self.gimbal_pitch)

    def is_active(self) -> bool:
        return self.active_movement is not None and not self.active_movement.is_finished()
