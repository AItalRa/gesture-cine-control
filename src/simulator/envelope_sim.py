"""Point-mass simulator for the flight envelope (simulator/envelope.py, docs/research/flight_envelope.md).

What is modelled:
  * the drone is a 3D point: horizontal acceleration ≤ g·tan(tilt) with a jerk limit (the tilt ramp),
    vertical acceleration ≤ a_v, a velocity loop (the flight controller holding a velocity setpoint,
    as Betaflight 2026.6 position hold does with the stick as a velocity command);
  * delays: what the planner sees (the person and the drone) is `obs_delay` old, its commands reach the
    drone `cmd_delay` later; obs_delay + cmd_delay = the design latency of the path (A or B);
  * the person: standing, walking a path, or walking at the drone; can disappear from the frame;
  * failures: loss of the command link (the last command keeps acting for command_hold_s, then either the
    flight controller holds position — "poshold" — or, in plain Angle mode, the drone levels and coasts
    with only drag to slow it — "angle"), low battery, the person lost, false gestures (random mode requests).

The Supervisor is the mode logic of the envelope: it accepts or refuses mode requests, turns each mode into a
desired velocity, applies the battery / person-lost policy and passes everything through SafetyFilter.

Not modelled: wind, ground/ceiling effect, sensor noise, the actual gesture recognizer (requests are events),
Betaflight's own controllers. Only the standard library is used.
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, Dict, List, Optional, Sequence, Tuple

from simulator.envelope import (
    BATTERY_CRITICAL, BATTERY_OK, BATTERY_WARNING, DANGEROUS_MODES, Envelope, SafetyFilter, battery_state,
)

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]

CMD_LINK_S = 0.03          # share of the latency after the planner (radio / MSP link), s
COAST_DRAG_PER_S = 0.17    # linear drag of a level quad: Betaflight ap_velocity_drag_coeff default "5 deg at 5 m/s"
                           # (g·tan5°/5 m/s ≈ 0.17 1/s) — a tuning default, NOT a measurement of a whoop
POSITION_GAIN = 1.0        # 1/s, position error → velocity setpoint
HOVER_RETURN_SPEED = 0.5   # m/s, cap on the speed back to a hover point
MODES = ("HOVER", "APPROACH", "ORBIT", "ROCKET", "DRONY", "FOLLOW", "LAND", "LANDED")
NEEDS_PERSON = ("APPROACH", "ORBIT", "DRONY", "FOLLOW")


def _clip_norm2(x: float, y: float, r: float) -> Vec2:
    m = math.hypot(x, y)
    if m <= r or m == 0.0:
        return x, y
    return x * r / m, y * r / m


def _clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


# ============================================================================ the aircraft
class PointMass:
    """Velocity-tracking point mass with acceleration and jerk limits."""

    def __init__(self, env: Envelope, p: Vec3, tau_v: float = 0.25, drag: float = COAST_DRAG_PER_S):
        self.env = env
        self.p = list(p)
        self.v = [0.0, 0.0, 0.0]
        self.a = [0.0, 0.0]
        self.tau_v = tau_v
        self.drag = drag
        self.a_max = env.a_brake
        self.jerk = env.a_brake / env.tilt_ramp_s
        self.landed = p[2] <= 0.0

    def step(self, v_target: Optional[Vec3], dt: float, coast: bool = False) -> None:
        if self.landed and (v_target is None or v_target[2] <= 0.0):
            self.v = [0.0, 0.0, 0.0]
            self.a = [0.0, 0.0]
            return
        self.landed = False
        if coast or v_target is None:
            ax_des, ay_des = -self.drag * self.v[0], -self.drag * self.v[1]
            vz_t = 0.0
        else:
            ax_des = (v_target[0] - self.v[0]) / self.tau_v
            ay_des = (v_target[1] - self.v[1]) / self.tau_v
            vz_t = v_target[2]
        ax_des, ay_des = _clip_norm2(ax_des, ay_des, self.a_max)
        dax, day = _clip_norm2(ax_des - self.a[0], ay_des - self.a[1], self.jerk * dt)
        self.a[0] += dax
        self.a[1] += day
        az = _clip((vz_t - self.v[2]) / self.tau_v, -self.env.a_v, self.env.a_v)
        self.v[0] += self.a[0] * dt
        self.v[1] += self.a[1] * dt
        self.v[2] += az * dt
        for i in range(3):
            self.p[i] += self.v[i] * dt
        if self.p[2] <= 0.0:
            self.p[2] = 0.0
            self.v = [0.0, 0.0, 0.0]
            self.a = [0.0, 0.0]
            self.landed = True


# ============================================================================ the person
class Person:
    """A person as a vertical axis at (x, y). behaviour: 'stand', 'path' (waypoints, looped) or 'chase'
    (walks at the drone at `speed`). Stays inside the room (body radius 0.25 m) when a room is given."""

    BODY_RADIUS = 0.25

    def __init__(self, xy: Vec2, behaviour: str = "stand", speed: float = 0.0,
                 waypoints: Sequence[Vec2] = (), visible: Callable[[float], bool] = lambda t: True,
                 start_s: float = 0.0, stop_after_s: Optional[float] = None):
        self.p = list(xy)
        self.v = [0.0, 0.0]
        self.behaviour = behaviour
        self.speed = speed
        self.waypoints = list(waypoints)
        self._wp = 0
        self.visible = visible
        self.start_s = start_s
        self.stop_after_s = stop_after_s

    def step(self, t: float, dt: float, drone_xy: Vec2, room) -> None:
        vx = vy = 0.0
        moving = t >= self.start_s and (self.stop_after_s is None or t < self.stop_after_s)
        if moving and self.behaviour == "path" and self.waypoints:
            tx, ty = self.waypoints[self._wp]
            dx, dy = tx - self.p[0], ty - self.p[1]
            d = math.hypot(dx, dy)
            if d < 0.05:
                self._wp = (self._wp + 1) % len(self.waypoints)
            else:
                vx, vy = dx / d * self.speed, dy / d * self.speed
        elif moving and self.behaviour == "chase":
            dx, dy = drone_xy[0] - self.p[0], drone_xy[1] - self.p[1]
            d = math.hypot(dx, dy)
            if d > 0.3:
                vx, vy = dx / d * self.speed, dy / d * self.speed
        nx, ny = self.p[0] + vx * dt, self.p[1] + vy * dt
        if room is not None:
            m = self.BODY_RADIUS
            nx = _clip(nx, m, room.size_x - m)
            ny = _clip(ny, m, room.size_y - m)
        self.v = [(nx - self.p[0]) / dt, (ny - self.p[1]) / dt]
        self.p = [nx, ny]


# ============================================================================ mode logic
@dataclass
class Event:
    t: float
    kind: str
    detail: str = ""


class Supervisor:
    """Envelope mode logic: admission of mode requests, mode → desired velocity, battery and person-lost policy."""

    def __init__(self, env: Envelope):
        self.env = env
        self.filter = SafetyFilter(env)
        self.mode = "HOVER"
        self.events: List[Event] = []
        self.refused: List[Tuple[float, str, str]] = []
        self._hold: Optional[List[float]] = None
        self._params: Dict[str, object] = {}
        self._last_seen_t: Optional[float] = None
        self._person_xy: Optional[Vec2] = None
        self._person_v: Vec2 = (0.0, 0.0)
        self._warn_t0: Optional[float] = None
        self._battery = BATTERY_OK
        self._p: Vec3 = (0.0, 0.0, 0.0)
        self.landing = False
        self.cornered = False
        self._cornered_t0: Optional[float] = None

    # --- observations ---
    def person_known(self, t: float) -> bool:
        return self._last_seen_t is not None and t - self._last_seen_t <= self.env.vision_timeout_s

    UNCERTAINTY_CAP = 1.5   # m: after this the lost person is assumed to have stopped

    def _uncertainty(self, t: float) -> float:
        """How far the person may have walked (at the design speed) since the last detection."""
        if self._last_seen_t is None:
            return 0.0
        age = max(0.0, t - self._last_seen_t)
        return min(self.UNCERTAINTY_CAP, self.env.person_speed_design * age)

    def _set_mode(self, t: float, mode: str, detail: str = "") -> None:
        if mode == self.mode and mode != "HOVER":
            return
        self.events.append(Event(t, f"MODE {self.mode}→{mode}", detail))
        self.mode = mode
        self._params = {"t0": t, "p0": self._p}
        self._hold = [self._p[0], self._p[1], _clip(self._p[2], self.env.z_min, self.env.z_max)]
        self.landing = mode in ("LAND", "LANDED")

    # --- requests (gestures) ---
    def request(self, t: float, mode: str) -> Tuple[bool, str]:
        env = self.env
        ok, reason = True, ""
        if self.mode in ("LAND", "LANDED"):
            ok, reason = False, "landing in progress"
        elif mode == "LAND":
            pass
        elif mode not in MODES:
            ok, reason = False, "unknown mode"
        elif mode in DANGEROUS_MODES and self._battery != BATTERY_OK:
            ok, reason = False, f"battery {self._battery}"
        elif mode in NEEDS_PERSON and not self.person_known(t):
            ok, reason = False, "person not in frame"
        elif mode == "ORBIT":
            if env.room is not None:
                fits, r, v = env.orbit_fits(self._person_xy)
                if not fits:
                    ok, reason = False, f"no room for ORBIT r={r:.1f} m"
                else:
                    self._params_pending = {"r": r, "v": v}
            else:
                d = math.hypot(self._p[0] - self._person_xy[0], self._p[1] - self._person_xy[1])
                r = _clip(d, env.orbit_r_min, env.orbit_r_max_outdoor)
                self._params_pending = {"r": r, "v": env.orbit_speed_max(r)}
        elif mode == "ROCKET" and env.z_max - self._p[2] < 0.2:
            ok, reason = False, "no height left for ROCKET"
        if not ok:
            self.refused.append((t, mode, reason))
            self.events.append(Event(t, f"REFUSED {mode}", reason))
            return False, reason
        pending = getattr(self, "_params_pending", None)
        self._set_mode(t, mode, "request")
        if mode == "ORBIT" and pending:
            self._params.update(pending)
        if mode == "DRONY" and self._person_xy is not None:
            dx, dy = self._p[0] - self._person_xy[0], self._p[1] - self._person_xy[1]
            d = math.hypot(dx, dy) or 1.0
            self._params.update(dir=(dx / d, dy / d), origin=self._person_xy)
        self._params_pending = None
        return True, ""

    # --- one control step ---
    def step(self, t: float, p: Vec3, v: Vec3, person_xy: Optional[Vec2], person_v: Vec2,
             cell_v: Optional[float]) -> Vec3:
        env = self.env
        self._p = p
        if person_xy is not None:
            # the detection is one latency old: extrapolate the person to "now" with the measured velocity
            lat = env.path.design_s
            self._last_seen_t = t
            self._person_xy = (person_xy[0] + person_v[0] * lat, person_xy[1] + person_v[1] * lat)
            self._person_v = person_v
        # battery policy
        self._battery = battery_state(cell_v)
        if self._battery == BATTERY_CRITICAL and not self.landing:
            self._set_mode(t, "LAND", "battery CRITICAL")
        elif self._battery == BATTERY_WARNING:
            if self._warn_t0 is None:
                self._warn_t0 = t
                self.events.append(Event(t, "BATTERY WARNING"))
            if self.mode in DANGEROUS_MODES:
                self._set_mode(t, "HOVER", "battery WARNING")
            if t - self._warn_t0 >= env.battery_warning_land_s and not self.landing:
                self._set_mode(t, "LAND", "battery WARNING timeout")
        # person-lost policy
        if not self.person_known(t) and self._last_seen_t is not None:
            if self.mode in NEEDS_PERSON or self.mode == "ROCKET":
                self._set_mode(t, "HOVER", "person lost")
            if t - self._last_seen_t >= env.person_lost_land_s and not self.landing:
                self._set_mode(t, "LAND", "person lost too long")
        if self._hold is None:
            self._hold = [p[0], p[1], _clip(p[2], env.z_min, env.z_max)]
        v_des = self._desired(t, p)
        known = self.person_known(t)
        unc = self._uncertainty(t)
        pv = self._person_v if known else (0.0, 0.0)
        # a person who is not seen is assumed to walk at the drone at the design speed (the filter's worst case)
        approach = 0.0
        out = self.filter.filter(p, v_des, self._person_xy, pv, unc if not known else 0.0,
                                 landing=self.landing, approach_speed=approach, v_now=v)
        if self.mode == "HOVER" and ("person" in self.filter.info.active or self.filter.info.escape):
            self._hold = [p[0], p[1], self._hold[2]]     # pushed away: hover where we are, do not come back
        info = self.filter.info
        self.cornered = self.cornered or info.cornered
        # cornered by the walls with the person already inside d_min: the drone cannot get away — land (proposal)
        if known and info.cornered and info.person_gap is not None and info.person_gap < 0.0 and not self.landing:
            if self._cornered_t0 is None:
                self._cornered_t0 = t
            elif t - self._cornered_t0 >= env.cornered_land_s:
                self._set_mode(t, "LAND", "cornered, person inside d_min")
        else:
            self._cornered_t0 = None
        if self.mode == "LAND" and p[2] <= 0.02:
            self._set_mode(t, "LANDED", "touchdown")
        if self.mode == "LANDED":
            return (0.0, 0.0, -0.1)
        return out

    def _toward(self, p: Vec3, target: Sequence[float], cap: float) -> Vec3:
        vx, vy = _clip_norm2(POSITION_GAIN * (target[0] - p[0]), POSITION_GAIN * (target[1] - p[1]), cap)
        vz = POSITION_GAIN * (target[2] - p[2])
        return vx, vy, vz

    def _desired(self, t: float, p: Vec3) -> Vec3:
        env, mode, prm = self.env, self.mode, self._params
        hold = self._hold
        if mode == "HOVER":
            return self._toward(p, hold, min(env.v_max_h, HOVER_RETURN_SPEED))
        if mode == "LAND":
            vx, vy, _ = self._toward(p, hold, 0.3)
            return vx, vy, -(env.land_speed if p[2] < 1.0 else env.v_down)
        if mode == "LANDED":
            return 0.0, 0.0, 0.0
        px, py = self._person_xy if self._person_xy is not None else (hold[0], hold[1])
        dx, dy = p[0] - px, p[1] - py
        dist = math.hypot(dx, dy) or 1e-6
        ux, uy = dx / dist, dy / dist          # unit vector person → drone
        if mode == "APPROACH":
            target = (px + ux * env.standoff, py + uy * env.standoff, 1.5 if env.room else 2.0)
            return self._toward(p, target, 0.5)
        if mode == "FOLLOW":
            target = (px + ux * env.follow_distance, py + uy * env.follow_distance, env.follow_z)
            vx, vy, vz = self._toward(p, target, env.follow_speed_max)
            pvx, pvy = self._person_v
            vx, vy = _clip_norm2(vx + pvx, vy + pvy, env.follow_speed_max)
            return vx, vy, vz
        if mode == "ORBIT":
            r, v = float(prm.get("r", env.orbit_r_min)), float(prm.get("v", 0.0))
            z_o = _clip(float(prm["p0"][2]), env.orbit_z[0], env.orbit_z[1])
            tx, ty = -uy, ux                   # counter-clockwise tangent
            radial = POSITION_GAIN * (r - dist)
            vx, vy = tx * v + ux * radial, ty * v + uy * radial
            return vx, vy, POSITION_GAIN * (z_o - p[2])
        if mode == "ROCKET":
            z0 = float(prm["p0"][2])
            phase = prm.setdefault("phase", "up")
            top = env.rocket_top
            if phase == "up":
                if p[2] >= top - 0.1:
                    prm["phase"], prm["t_top"] = "top", t
                vz = min(env.v_up, POSITION_GAIN * (top - p[2]) + 0.05)
            elif phase == "top":
                vz = POSITION_GAIN * (top - p[2])
                if t - float(prm["t_top"]) >= 2.0:
                    prm["phase"] = "down"
            else:
                vz = max(-env.v_down, POSITION_GAIN * (z0 - p[2]))
                if p[2] <= z0 + 0.05:
                    self._set_mode(t, "HOVER", "ROCKET done")
            vx, vy, _ = self._toward(p, hold, 0.3)
            return vx, vy, vz
        if mode == "DRONY":
            ox, oy = prm.get("origin", (px, py))
            dirx, diry = prm.get("dir", (ux, uy))
            target = (ox + dirx * env.drony_distance_max, oy + diry * env.drony_distance_max, env.drony_z_max)
            vx, vy, vz = self._toward(p, target, env.drony_speed)
            return vx, vy, _clip(vz, -env.v_down, env.v_up)
        return 0.0, 0.0, 0.0


# ============================================================================ the run
@dataclass
class SimResult:
    env_name: str
    duration: float
    min_person_dist: float = math.inf
    min_wall_clearance: float = math.inf     # drone outer radius to the nearest wall (inf outdoors)
    max_z: float = 0.0
    min_ceiling_clearance: float = math.inf
    max_speed_h: float = 0.0
    max_drone_closing_inside: float = 0.0   # drone's own speed toward the person while closer than d_min
    cornered: bool = False                  # the filter could not keep the person distance without hitting a wall
    events: List[Event] = field(default_factory=list)
    refused: List[Tuple[float, str, str]] = field(default_factory=list)
    final_mode: str = ""
    final_p: Vec3 = (0.0, 0.0, 0.0)
    landed: bool = False
    trace: List[Tuple[float, float, float, float, str]] = field(default_factory=list)

    def modes_seen(self) -> List[str]:
        return [e.kind for e in self.events if e.kind.startswith("MODE")]


def simulate(env: Envelope, person: Person, duration: float, drone_start: Vec3,
             requests: Sequence[Tuple[float, str]] = (), dt: float = 0.02,
             cell_v: Callable[[float], Optional[float]] = lambda t: 4.0,
             command_loss_at: Optional[float] = None, loss_behaviour: str = "poshold",
             initial_mode: str = "HOVER", trace_every: int = 10) -> SimResult:
    """Run one scenario. requests: (time, mode) — the gesture events the recognizer would emit."""
    drone = PointMass(env, drone_start)
    sup = Supervisor(env)
    sup._p = tuple(drone_start)
    if initial_mode != "HOVER":
        sup._set_mode(0.0, initial_mode, "initial")
    obs_delay = max(0.0, env.path.design_s - CMD_LINK_S)
    obs_hist: Deque[Tuple[float, Vec3, Vec3, Optional[Vec2], Vec2]] = deque()
    cmd_q: Deque[Tuple[float, Vec3]] = deque()
    last_cmd: Optional[Vec3] = None
    last_arrival: float = 0.0
    pending = sorted(requests)
    res = SimResult(env.name, duration)
    room = env.room
    steps = int(round(duration / dt))
    for k in range(steps + 1):
        t = k * dt
        person.step(t, dt, (drone.p[0], drone.p[1]), room)
        visible = person.visible(t)
        obs_hist.append((t, tuple(drone.p), tuple(drone.v),
                         (person.p[0], person.p[1]) if visible else None, (person.v[0], person.v[1])))
        while len(obs_hist) > 1 and obs_hist[1][0] <= t - obs_delay + 1e-9:
            obs_hist.popleft()
        o_t, o_p, o_v, o_person, o_pv = obs_hist[0]
        while pending and pending[0][0] <= t + 1e-9:
            _, mode = pending.pop(0)
            sup.request(t, mode)
        v_cmd = sup.step(t, o_p, o_v, o_person, o_pv, cell_v(t))
        if command_loss_at is None or t < command_loss_at:
            cmd_q.append((t, v_cmd))
        while cmd_q and cmd_q[0][0] <= t - CMD_LINK_S + 1e-9:
            _, last_cmd = cmd_q.popleft()
            last_arrival = t
        stale = last_cmd is not None and t - last_arrival > env.command_hold_s
        if last_cmd is None:
            drone.step((0.0, 0.0, 0.0), dt)
        elif stale and loss_behaviour == "angle":
            drone.step(None, dt, coast=True)
        elif stale:
            drone.step((0.0, 0.0, 0.0), dt)      # flight controller position hold
        else:
            drone.step(last_cmd, dt)
        # metrics (truth)
        dpx, dpy = drone.p[0] - person.p[0], drone.p[1] - person.p[1]
        dist = math.hypot(dpx, dpy)
        if not drone.landed:
            res.min_person_dist = min(res.min_person_dist, dist)
            if dist < env.d_min and dist > 1e-9:
                closing = -(dpx * drone.v[0] + dpy * drone.v[1]) / dist
                res.max_drone_closing_inside = max(res.max_drone_closing_inside, closing)
        if room is not None:
            res.min_wall_clearance = min(res.min_wall_clearance,
                                         room.wall_distance(drone.p[0], drone.p[1]) - env.airframe.radius_m)
            res.min_ceiling_clearance = min(res.min_ceiling_clearance, room.ceiling - drone.p[2])
        res.max_z = max(res.max_z, drone.p[2])
        res.max_speed_h = max(res.max_speed_h, math.hypot(drone.v[0], drone.v[1]))
        if trace_every and k % trace_every == 0:
            res.trace.append((t, drone.p[0], drone.p[1], drone.p[2], sup.mode))
    res.events = sup.events
    res.refused = sup.refused
    res.final_mode = sup.mode
    res.cornered = sup.cornered
    res.final_p = tuple(drone.p)
    res.landed = drone.landed
    return res


def stopping_distance_sim(env: Envelope, v0: float, dt: float = 0.005) -> float:
    """Distance flown from the moment a stop is decided (the planner sees the drone at v0) until the speed reaches 0;
    the delay of the path is included. No command hold (the link is healthy)."""
    drone = PointMass(env, (0.0, 0.0, 10.0))
    drone.v = [0.0, v0, 0.0]
    delay = env.path.design_s
    t, travelled = 0.0, 0.0
    while True:
        target = (0.0, v0, 0.0) if t < delay else (0.0, 0.0, 0.0)
        y0 = drone.p[1]
        drone.step(target, dt)
        travelled += drone.p[1] - y0
        t += dt
        if t > delay and drone.v[1] <= 0.01:
            return travelled
        if t > 60.0:
            return math.inf


def coast_distance(v0: float, drag: float = COAST_DRAG_PER_S, v_end: float = 0.05) -> float:
    """Level quad, linear drag only: distance until the speed falls to v_end (v0 − v_end)/drag."""
    return max(0.0, v0 - v_end) / drag


# ============================================================================ standard scenarios
ROOM_CENTRE = (2.0, 2.5)
INDOOR_WALK = [(2.0, 2.2), (2.0, 2.9)]   # the person paces 0.7 m back and forth in the middle of the room


def scenario(name: str, env: Envelope, seed: int = 1) -> SimResult:
    """The named scenarios used by the tests and the document."""
    indoor = env.room is not None
    c = ROOM_CENTRE if indoor else (0.0, 0.0)
    start = (c[0], c[1] - env.standoff, 1.5)
    if name == "hover_portrait":
        return simulate(env, Person(c), 15.0, (c[0], c[1] - 3.0 if not indoor else 0.6, 1.5), [(0.5, "APPROACH")])
    if name == "orbit":
        return simulate(env, Person(c), 40.0, start, [(0.5, "ORBIT")])
    if name == "orbit_off_centre":
        p = (1.0, 1.2) if indoor else (0.0, 0.0)
        d = 1.6 if indoor else 6.0
        return simulate(env, Person(p), 10.0, (p[0] + d, p[1] + 0.2, 1.5), [(0.5, "ORBIT")])
    if name == "rocket":
        return simulate(env, Person(c), 40.0 if not indoor else 15.0, start, [(0.5, "ROCKET")])
    if name == "drony":
        return simulate(env, Person(c), 20.0, start, [(0.5, "DRONY")])
    if name == "follow_walk":
        if indoor:   # a slow walk in the middle of the room: a 4 × 5 m room leaves no space for more
            person = Person(INDOOR_WALK[0], "path", env.follow_speed_max, INDOOR_WALK)
            return simulate(env, person, 40.0, (INDOOR_WALK[0][0], INDOOR_WALK[0][1] - env.follow_distance, 1.5),
                            [(0.5, "FOLLOW")])
        wps = [(60.0, 0.0), (60.0, 1000.0)]
        person = Person((0.0, 0.0), "path", env.follow_speed_max, wps, start_s=1.0, stop_after_s=21.0)
        return simulate(env, person, 30.0, (-env.follow_distance, 0.0, 2.0), [(0.5, "FOLLOW")])
    if name in ("person_approaches", "person_approaches_fast"):
        # walks 1.0 m (indoor) / 6 m (outdoor) at the drone; "fast" is faster than the design speed (documents the limit)
        u = env.person_speed_design if name == "person_approaches" else (1.0 if indoor else 2.5)
        walk = 1.0 if indoor else 6.0
        pc = (2.0, 3.4) if indoor else c       # indoors: leave the drone 1.4 m of room behind it
        person = Person(pc, "chase", u, start_s=1.0, stop_after_s=1.0 + walk / u)
        return simulate(env, person, 12.0, (pc[0], pc[1] - env.standoff, 1.5), [])
    if name == "person_corners_drone":     # keeps walking at the drone: indoors the drone ends up in a corner
        person = Person(c, "chase", env.person_speed_design, start_s=1.0)
        return simulate(env, person, 20.0, start, [])
    if name == "person_lost":
        person = Person(c, visible=lambda t: t < 3.0)
        return simulate(env, person, 20.0, start, [(0.5, "ORBIT")] if not indoor else [(0.5, "FOLLOW")])
    if name == "command_loss":
        return simulate(env, Person(c), 20.0, start, [(0.5, "ORBIT")], command_loss_at=8.0)
    if name == "command_loss_follow":
        if indoor:
            person = Person(INDOOR_WALK[0], "path", env.follow_speed_max, INDOOR_WALK)
            return simulate(env, person, 20.0, (INDOOR_WALK[0][0], INDOOR_WALK[0][1] - env.follow_distance, 1.5),
                            [(0.5, "FOLLOW")], command_loss_at=6.3)
        wps = [(60.0, 0.0)]
        person = Person((0.0, 0.0), "path", env.follow_speed_max, wps, start_s=1.0)
        return simulate(env, person, 20.0, (-env.follow_distance, 0.0, 2.0), [(0.5, "FOLLOW")], command_loss_at=8.0)
    if name == "command_loss_angle_mode":   # no position hold: documents the danger
        return simulate(env, Person(c), 20.0, (c[0] - 1.0, c[1] - env.standoff, 1.5), [(0.5, "APPROACH")],
                        command_loss_at=1.2, loss_behaviour="angle")
    if name == "low_battery":
        # 3S at 3.9 V/cell, linear sag to the critical level over 60 s (a stand-in for a discharge curve)
        return simulate(env, Person(c), 70.0, start, [(0.5, "ORBIT"), (25.0, "ROCKET")],
                        cell_v=lambda t: 3.9 - (3.9 - 3.25) * t / 60.0)
    if name == "no_battery_telemetry":
        return simulate(env, Person(c), 10.0, start, [(0.5, "ORBIT")], cell_v=lambda t: None)
    if name == "sit_down":
        return simulate(env, Person(c), 20.0 if not indoor else 15.0, start, [(0.5, "FOLLOW"), (4.0, "LAND")])
    if name == "false_gestures":
        rng = random.Random(seed)
        reqs, t = [], 0.5
        while t < 115.0:
            reqs.append((t, rng.choice(["ORBIT", "ROCKET", "DRONY", "FOLLOW", "APPROACH", "HOVER"])))
            t += rng.uniform(0.3, 6.0)
        if indoor:
            wps = [(rng.uniform(0.6, 3.4), rng.uniform(0.6, 4.4)) for _ in range(12)]
        else:
            wps = [(rng.uniform(-20, 20), rng.uniform(-20, 20)) for _ in range(12)]
        gaps = sorted(rng.uniform(5, 110) for _ in range(6))
        visible = lambda tt: not any(g <= tt < g + rng_gap for g, rng_gap in zip(gaps, (0.5, 1.0, 0.2, 2.0, 0.4, 1.5)))
        person = Person(wps[0], "path", env.person_speed_design, wps, visible=visible)
        start2 = (wps[0][0], wps[0][1] + (env.standoff if indoor else env.standoff), 1.5)
        if indoor and not env.room.contains(start2[0], start2[1], env.keep_out):
            start2 = (wps[0][0], wps[0][1] - env.standoff, 1.5)
        return simulate(env, person, 120.0, start2, reqs)
    raise KeyError(name)


SCENARIOS = ("hover_portrait", "orbit", "orbit_off_centre", "rocket", "drony", "follow_walk", "person_approaches",
             "person_approaches_fast", "person_corners_drone", "person_lost", "command_loss", "command_loss_follow",
             "command_loss_angle_mode", "low_battery", "no_battery_telemetry", "sit_down", "false_gestures")


if __name__ == "__main__":   # pragma: no cover
    from simulator.envelope import ENVELOPES
    for env in ENVELOPES.values():
        for name in SCENARIOS:
            r = scenario(name, env)
            print(f"{env.name:10s} {name:26s} person {r.min_person_dist:6.2f} (d_min {env.d_min})  wall "
                  f"{r.min_wall_clearance:6.2f}  z {r.max_z:5.2f}  v {r.max_speed_h:4.2f}  final {r.final_mode:7s} "
                  f"closing {r.max_drone_closing_inside:4.2f} cornered {int(r.cornered)} refused {[x[1] for x in r.refused]}")
