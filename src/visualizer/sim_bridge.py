"""The bridge between the simulator (simulator/) and the web visualizer.

What it does:
  * holds the simulator objects: Drone (the state carrier), CinematicController
    (push-in / pull-out / sweep micro-movements) and CompositionAnalyzer (frame evaluation);
  * moves the drone kinematically along CinematicController trajectories, the same way as
    the demo in main.py (the Drone.update() physics loop is not used here);
  * computes the camera heading (yaw) and gimbal tilt (pitch) so that the target lands
    on the chosen frame point: the center, a thirds intersection or the golden ratio;
  * forms JSON state snapshots for the WebSocket and executes browser commands.

All projections and composition evaluations come from simulator/cinematography.py
(CompositionAnalyzer, THIRDS_*, GOLDEN_*): the visualizer duplicates nothing,
so the grid in the browser always matches what the simulator evaluates.
"""
from __future__ import annotations

import collections
import copy
import math
from typing import Any, Deque, Dict, List, Optional, Tuple

import numpy as np

from simulator.drone import Drone
from simulator.cinematography import (
    CompositionAnalyzer,
    CinematicController,
    GOLDEN_X,
    GOLDEN_Y,
    PHI,
    THIRDS_X,
    THIRDS_Y,
)

# Default camera parameters in CompositionAnalyzer (fov is vertical, aspect 16:9).
FOV_DEG = 70.0
ASPECT = 16 / 9

HUMAN_HEIGHT = 1.75          # height of the person figure in the scene (m), for rendering only
PLAN_MAX_POINTS = 240        # points in the trajectory preview
DEFAULT_TRAIL_MAX = 6000     # points of the flown trajectory (2 min at 50 Hz)

# The demo schedule repeats run_cinematic_demo() from main.py one to one.
DEMO_SCHEDULE: Tuple[Tuple[float, str, Dict[str, float]], ...] = (
    (0.5, "push_in", {"end_distance": 2.0, "duration": 3.0}),
    (4.0, "sweep", {"arc_deg": 120.0, "radius": 4.0, "duration": 4.0}),
    (8.0, "pull_out", {"end_distance": 8.0, "duration": 3.0}),
    (13.0, "push_in", {"end_distance": 2.5, "duration": 3.0}),
)
DEMO_DURATION = 16.0

# Where in the frame to place the target. Coordinates are normalized [-1, 1], as in CompositionAnalyzer:
# u > 0 means right of center, v > 0 means below center (the camera Y axis points down).
FRAMINGS: Dict[str, Tuple[float, float]] = {
    "center": (0.0, 0.0),
    "thirds_left": (THIRDS_X[0], THIRDS_Y[0]),
    "thirds_right": (THIRDS_X[1], THIRDS_Y[0]),
    "golden_left": (GOLDEN_X[0], GOLDEN_Y[0]),
    "golden_right": (GOLDEN_X[1], GOLDEN_Y[0]),
}


class CommandError(ValueError):
    """An invalid command from the client (unknown or with bad parameters)."""


def wrap_angle(a: float) -> float:
    """Wraps an angle to (-pi, pi]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def look_at_yaw(drone_pos: np.ndarray, target_pos: np.ndarray) -> float:
    """The heading at which the camera axis looks at the target.

    CompositionAnalyzer convention: forward = (sin psi, cos psi), i.e. psi = 0 means forward along +Y.
    """
    dx = float(target_pos[0] - drone_pos[0])
    dy = float(target_pos[1] - drone_pos[1])
    return math.atan2(dx, dy)


def solve_gimbal(drone_pos: np.ndarray,
                 target_pos: np.ndarray,
                 u_desired: float,
                 v_desired: float,
                 fov_deg: float = FOV_DEG,
                 aspect: float = ASPECT,
                 fallback_yaw: float = 0.0) -> Tuple[float, float]:
    """Finds the camera (yaw, pitch) so that the target projects onto the frame point (u, v).

    The geometry is exactly as in CompositionAnalyzer._world_to_camera/_camera_to_image:
    first a rotation by yaw, then a tilt (pitch > 0 means the camera looks down).
    The solution is analytic. Notation: D is the horizontal distance to the target,
    h is the target's offset "down" in camera coordinates, alpha is the heading deviation from
    the direction to the target, beta is the angle of the target below the optical axis (tan beta = v / focal).
      pitch = atan2(h, D cos alpha) - beta                 (gives exactly v)
      cos^2 alpha = (f^2 D^2 - K h^2) / (D^2 (f^2 + K)),  K = (u * aspect * cos beta)^2
    If u is unreachable (the target is almost under the drone), alpha is limited to +-90 degrees.
    """
    rel = np.asarray(target_pos, dtype=float) - np.asarray(drone_pos, dtype=float)
    dx, dy, dz = float(rel[0]), float(rel[1]), float(rel[2])
    horiz = math.hypot(dx, dy)
    focal = 1.0 / math.tan(math.radians(fov_deg) / 2)
    beta = math.atan(v_desired / focal)
    h = -dz                                   # the camera Y axis points down
    if horiz < 1e-9:
        # Target directly below/above the drone: the heading is undefined, a horizontal shift is unreachable.
        return fallback_yaw, math.atan2(h, 0.0) - beta
    yaw_la = look_at_yaw(drone_pos, target_pos)
    k = (u_desired * aspect * math.cos(beta)) ** 2
    cos2 = (focal ** 2 * horiz ** 2 - k * h ** 2) / (horiz ** 2 * (focal ** 2 + k))
    cos2 = max(0.0, min(1.0, cos2))
    cos_a = math.sqrt(cos2)
    sin_a = math.copysign(math.sqrt(1.0 - cos2), u_desired) if u_desired != 0.0 else 0.0
    alpha = math.atan2(sin_a, cos_a)
    pitch = math.atan2(h, horiz * cos_a) - beta
    return yaw_la - alpha, pitch


def _vec(a: Any, digits: int = 4) -> List[float]:
    return [round(float(x), digits) for x in np.asarray(a, dtype=float).tolist()]


def _num(params: Dict[str, Any], key: str, default: float, lo: float, hi: float) -> float:
    value = params.get(key, default)
    if value is None:
        value = default
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CommandError(f"parameter {key!r} must be a number")
    value = float(value)
    if not math.isfinite(value) or not (lo <= value <= hi):
        raise CommandError(f"parameter {key!r} is out of range [{lo}, {hi}]")
    return value


def _vec3(params: Dict[str, Any], key: str) -> np.ndarray:
    value = params.get(key)
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise CommandError(f"parameter {key!r} must be a list of three numbers")
    out = []
    for x in value:
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(float(x)):
            raise CommandError(f"parameter {key!r} must contain finite numbers")
        out.append(float(x))
    return np.array(out, dtype=float)


class SimulationBridge:
    """Simulation state for the visualizer: step, snapshot, commands."""

    def __init__(self,
                 dt: float = 0.02,
                 target: Tuple[float, float, float] = (3.0, 3.0, 1.8),
                 start_pos: Tuple[float, float, float] = (0.0, 0.0, 2.0),
                 framing: str = "center",
                 trail_max: int = DEFAULT_TRAIL_MAX):
        if framing not in FRAMINGS:
            raise ValueError(f"unknown framing {framing!r}; available: {sorted(FRAMINGS)}")
        self.dt = float(dt)
        self._initial_start = np.array(start_pos, dtype=float)
        self._initial_target = np.array(target, dtype=float)

        self.drone = Drone(dt=self.dt)
        self.drone.pos = self._initial_start.copy()
        self.cinematic = CinematicController(self.drone)
        self.cinematic.set_target(self._initial_target)
        self.analyzer = CompositionAnalyzer()

        self.framing = framing
        self.gimbal_pitch = 0.0
        self.time = 0.0
        self.step_count = 0
        self.epoch = 0                 # grows on reset -- the client clears the trail
        self.paused = False
        self.movement_name: Optional[str] = None
        self.planned_path: List[List[float]] = []
        self.plan_version = 0
        self.trail: Deque[List[float]] = collections.deque(maxlen=trail_max)
        self._demo_start: Optional[float] = None
        self._demo_index = 0
        self._update_orientation(None)
        self._append_trail()

    # ------------------------------------------------------------------ properties
    @property
    def target_pos(self) -> np.ndarray:
        return self.cinematic.target_pos

    @property
    def demo_running(self) -> bool:
        return self._demo_start is not None

    # ------------------------------------------------------------------ step
    def step(self) -> None:
        """One simulation step of duration dt (does nothing when paused)."""
        if self.paused:
            return
        self._run_demo_schedule()
        new_pos = self.cinematic.update(self.dt)
        if new_pos is not None:
            new_pos = np.asarray(new_pos, dtype=float)
            self.drone.vel = (new_pos - self.drone.pos) / self.dt
            self.drone.pos = new_pos
        else:
            if self.movement_name is not None:
                self.movement_name = None
                self.planned_path = []
                self.plan_version += 1
            self.drone.vel = np.zeros(3)
        self._update_orientation(self.dt)
        self.time += self.dt
        self.step_count += 1
        self._append_trail()

    def _run_demo_schedule(self) -> None:
        if self._demo_start is None:
            return
        elapsed = self.time - self._demo_start
        while self._demo_index < len(DEMO_SCHEDULE) and elapsed >= DEMO_SCHEDULE[self._demo_index][0]:
            _, name, params = DEMO_SCHEDULE[self._demo_index]
            self._start_movement(name, dict(params))
            self._demo_index += 1
        if self._demo_index >= len(DEMO_SCHEDULE) and elapsed >= DEMO_DURATION:
            self._demo_start = None
            self._demo_index = 0

    def _update_orientation(self, dt: Optional[float]) -> None:
        prev_yaw = float(self.drone.angles[2])
        u_d, v_d = FRAMINGS[self.framing]
        yaw, pitch = solve_gimbal(self.drone.pos, self.target_pos, u_d, v_d,
                                  FOV_DEG, ASPECT, fallback_yaw=prev_yaw)
        yaw = prev_yaw + wrap_angle(yaw - prev_yaw)   # without jumps through +-pi
        if dt:
            self.drone.ang_vel[2] = (yaw - prev_yaw) / dt
        self.drone.angles[2] = yaw
        self.gimbal_pitch = pitch

    def _append_trail(self) -> None:
        self.trail.append(_vec(self.drone.pos))

    # ------------------------------------------------------------------ movements
    def _start_movement(self, name: str, params: Dict[str, Any]) -> Dict[str, Any]:
        duration = _num(params, "duration", 3.0, 0.1, 120.0)
        if name == "push_in":
            end_distance = _num(params, "end_distance", 2.0, 0.1, 50.0)
            self.cinematic.start_push_in(end_distance=end_distance, duration=duration)
            used = {"end_distance": end_distance, "duration": duration}
        elif name == "pull_out":
            end_distance = _num(params, "end_distance", 8.0, 0.1, 50.0)
            self.cinematic.start_pull_out(end_distance=end_distance, duration=duration)
            used = {"end_distance": end_distance, "duration": duration}
        elif name == "sweep":
            offset = self.drone.pos - self.target_pos
            current_radius = float(math.hypot(offset[0], offset[1]))
            radius = _num(params, "radius", max(current_radius, 0.1), 0.1, 50.0)
            arc_deg = _num(params, "arc_deg", 90.0, -720.0, 720.0)
            duration = _num(params, "duration", 4.0, 0.1, 120.0)
            self.cinematic.start_sweep(radius=radius, arc_deg=arc_deg, duration=duration)
            used = {"radius": radius, "arc_deg": arc_deg, "duration": duration}
        else:
            raise CommandError(f"unknown movement {name!r}")
        if not self.cinematic.is_active():
            raise CommandError("the movement did not start (no target?)")
        self.movement_name = name
        self._compute_plan()
        return used

    def _compute_plan(self) -> None:
        """Runs a copy of the active movement to the end -- a trajectory preview."""
        movement = self.cinematic.active_movement
        if movement is None:
            self.planned_path = []
            self.plan_version += 1
            return
        probe = copy.deepcopy(movement)
        pos = self.drone.pos.copy()
        points = [pos.tolist()]
        steps = 0
        while not probe.is_finished() and steps < 20000:
            pos = np.asarray(probe.update(self.dt, pos), dtype=float)
            points.append(pos.tolist())
            steps += 1
        if len(points) > PLAN_MAX_POINTS:
            idx = np.linspace(0, len(points) - 1, PLAN_MAX_POINTS).astype(int)
            points = [points[i] for i in idx]
        self.planned_path = [_vec(p) for p in points]
        self.plan_version += 1

    # ------------------------------------------------------------------ commands
    def handle_command(self, message: Dict[str, Any]) -> Dict[str, Any]:
        """Executes a browser command and returns a reply (ack/error) to send to the client."""
        if not isinstance(message, dict):
            return {"type": "error", "message": "a JSON object was expected"}
        cmd = message.get("cmd")
        if not isinstance(cmd, str):
            return {"type": "error", "message": "no 'cmd' field"}
        try:
            result = self._dispatch(cmd, message)
        except CommandError as exc:
            return {"type": "error", "cmd": cmd, "message": str(exc)}
        response = {"type": "ack", "cmd": cmd, "ok": True}
        if result:
            response.update(result)
        return response

    def _dispatch(self, cmd: str, params: Dict[str, Any]) -> Dict[str, Any]:
        if cmd in ("push_in", "pull_out", "sweep"):
            self._demo_start = None
            self._demo_index = 0
            return {"params": self._start_movement(cmd, params)}
        if cmd == "demo":
            self.cinematic.active_movement = None
            self.movement_name = None
            self._compute_plan()
            self._demo_start = self.time
            self._demo_index = 0
            return {"schedule": [[t, n, dict(p)] for t, n, p in DEMO_SCHEDULE]}
        if cmd == "stop":
            self.cinematic.active_movement = None
            self.movement_name = None
            self._demo_start = None
            self._demo_index = 0
            self._compute_plan()
            return {}
        if cmd == "pause":
            self.paused = True
            return {"paused": True}
        if cmd == "resume":
            self.paused = False
            return {"paused": False}
        if cmd == "toggle_pause":
            self.paused = not self.paused
            return {"paused": self.paused}
        if cmd == "reset":
            self.reset()
            return {"epoch": self.epoch}
        if cmd == "set_framing":
            mode = params.get("mode")
            if mode not in FRAMINGS:
                raise CommandError(f"unknown framing {mode!r}; available: {sorted(FRAMINGS)}")
            self.framing = mode
            self._update_orientation(None)
            return {"framing": mode}
        if cmd == "set_target":
            pos = _vec3(params, "pos")
            self._check_bounds(pos, "pos")
            self.cinematic.set_target(pos)
            self._update_orientation(None)
            note = None
            if self.cinematic.is_active():
                note = "the active movement will continue relative to the previous target (CinematicController behavior)"
            return {"target": _vec(pos), "note": note}
        if cmd == "set_drone":
            pos = _vec3(params, "pos")
            self._check_bounds(pos, "pos")
            self.cinematic.active_movement = None
            self.movement_name = None
            self._demo_start = None
            self.drone.pos = pos
            self.drone.vel = np.zeros(3)
            self._update_orientation(None)
            self._compute_plan()
            return {"drone": _vec(pos)}
        if cmd == "hello":
            return {}
        raise CommandError(f"unknown command {cmd!r}")

    def _check_bounds(self, pos: np.ndarray, key: str) -> None:
        if np.any(pos < self.drone.bounds_min) or np.any(pos > self.drone.bounds_max):
            raise CommandError(
                f"{key} is outside the scene bounds {self.drone.bounds_min.tolist()} .. {self.drone.bounds_max.tolist()}")

    def reset(self) -> None:
        """Returns the scene to its initial state (positions, time, trail)."""
        self.cinematic.active_movement = None
        self.cinematic.set_target(self._initial_target.copy())
        self.drone.pos = self._initial_start.copy()
        self.drone.vel = np.zeros(3)
        self.drone.angles = np.zeros(3)
        self.drone.ang_vel = np.zeros(3)
        self.drone.is_crashed = False
        self.time = 0.0
        self.step_count = 0
        self.paused = False
        self.movement_name = None
        self._demo_start = None
        self._demo_index = 0
        self.trail.clear()
        self.epoch += 1
        self._update_orientation(None)
        self._compute_plan()
        self._append_trail()

    # ------------------------------------------------------------------ snapshots
    def config(self) -> Dict[str, Any]:
        """Static configuration for the client (sent once in hello)."""
        return {
            "dt": self.dt,
            "fov_deg": FOV_DEG,
            "aspect": ASPECT,
            "grid": {
                "thirds_x": list(THIRDS_X),
                "thirds_y": list(THIRDS_Y),
                "golden_x": list(GOLDEN_X),
                "golden_y": list(GOLDEN_Y),
                "phi": PHI,
            },
            "framings": {name: list(uv) for name, uv in FRAMINGS.items()},
            "bounds": {
                "min": _vec(self.drone.bounds_min),
                "max": _vec(self.drone.bounds_max),
            },
            "human_height": HUMAN_HEIGHT,
            "demo_schedule": [[t, n, dict(p)] for t, n, p in DEMO_SCHEDULE],
        }

    def plan_message(self) -> Dict[str, Any]:
        return {
            "type": "plan",
            "version": self.plan_version,
            "name": self.movement_name,
            "path": list(self.planned_path),
        }

    def hello_message(self) -> Dict[str, Any]:
        return {
            "type": "hello",
            "config": self.config(),
            "trail": list(self.trail),
            "plan": self.plan_message(),
            "state": self.snapshot(),
        }

    def snapshot(self) -> Dict[str, Any]:
        """Current state of the drone, target and composition (a JSON-compatible dict)."""
        drone = self.drone
        target = self.target_pos
        yaw = float(drone.angles[2])
        pitch = float(self.gimbal_pitch)
        cam = CompositionAnalyzer._world_to_camera(target, drone.pos, yaw, pitch)
        uv = CompositionAnalyzer._camera_to_image(cam, FOV_DEG, ASPECT)
        thirds = self.analyzer.rule_of_thirds_score(target, drone.pos, yaw, pitch, FOV_DEG)
        golden = self.analyzer.golden_ratio_score(target, drone.pos, yaw, pitch, FOV_DEG)
        movement = self.cinematic.active_movement
        movement_info = None
        if movement is not None and self.movement_name is not None:
            movement_info = {
                "name": self.movement_name,
                "elapsed": round(float(movement.elapsed), 4),
                "duration": round(float(movement.duration), 4),
                "progress": round(min(float(movement.elapsed) / float(movement.duration), 1.0), 4),
            }
        image = None
        in_frame = False
        if uv is not None:
            image = [round(float(uv[0]), 5), round(float(uv[1]), 5)]
            in_frame = bool(abs(uv[0]) <= 1.0 and abs(uv[1]) <= 1.0)
        return {
            "type": "state",
            "t": round(self.time, 4),
            "step": self.step_count,
            "epoch": self.epoch,
            "plan_version": self.plan_version,
            "drone": {
                "pos": _vec(drone.pos),
                "vel": _vec(drone.vel),
                "angles": _vec(drone.angles, 5),
                "ang_vel": _vec(drone.ang_vel),
                "crashed": bool(drone.is_crashed),
            },
            "camera": {
                "yaw": round(yaw, 5),
                "pitch": round(pitch, 5),
                "fov_deg": FOV_DEG,
                "aspect": round(ASPECT, 5),
            },
            "target": {
                "pos": _vec(target),
                "distance": round(float(np.linalg.norm(target - drone.pos)), 4),
                "image": image,
                "in_frame": in_frame,
            },
            "composition": {
                "thirds": round(float(thirds), 4),
                "golden": round(float(golden), 4),
                "framing": self.framing,
            },
            "movement": movement_info,
            "sim": {
                "paused": self.paused,
                "demo": self.demo_running,
                "dt": self.dt,
            },
        }
