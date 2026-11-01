"""Real motion limits of the DJI Neo 2 for micro-movement trajectories.

Where the numbers come from: tools/neo2_motion_limits.py, from the anonymized telemetry data/neo2/*_meta_anon.csv
(the `djmd` fields were verified against SRT and calculations, see data/DJI_METADATA_FIELDS.md). To recompute:
    cd src && python3 tools/neo2_motion_limits.py --python
The test tests/test_motion_limits.py compares the constants below with a recomputation from the CSV.

What the profiles mean:
  NEO2_NEAR_PERSON: p95 over two clips shot near a person (0098, 0139: 21 s, 640 frames,
                     range up to 10 m, height up to 3.5 m, EIS normal). This is the mode of our micro-movements
                     (push-in, pull-out, sweep, orbit, portrait approach). Yaw and camera tilt
                     barely changed in these clips (the drone was hovering), so their limits are taken from
                     fast flight (flight/p95); otherwise any orbit would be forbidden.
  NEO2_FLIGHT_P95 / NEO2_FLIGHT_P99: clip 0094 (204 s, 6113 frames, up to 14.5 m/s, height up to 57.6 m,
                     EIS off): the upper bound of what the drone really does. P99 is the "hard" limit.

An honest note on the data: the near group is only 21 seconds of two clips; the speed in the telemetry is quantized at
0.1 m/s, so accelerations are computed from the speed smoothed over 0.5 s; the camera tilt relative to
the body (camatt_pitch - body_pitch) has an unproven interpretation (see the field map), it is the observed
range, not the gimbal's rated travel. The camera rotation rate comes from quaternions, which the Neo 2
writes only with EIS off (present only in 0094).

Signs: the camera pitch in DJI telemetry is negative = down; in CompositionAnalyzer pitch > 0 = the camera
looks down. Here positive "down to" / "up to" values are stored.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

# Peaks of the normalized profiles s(t), t = elapsed / T (as in cinematography._ease_factor):
#   speed peak = k_v * L / T, acceleration peak = k_a * L / T^2.
# linear: acceleration is a step at the start, we do not limit by it (k_a = 0).
EASE_PEAK_FACTORS: Dict[str, Tuple[float, float]] = {
    "linear": (1.0, 0.0),
    "ease_in": (2.0, 2.0),        # s = t²
    "ease_out": (2.0, 2.0),       # s = 1 − (1 − t)²
    "ease_in_out": (1.5, 6.0),    # smoothstep s = 3t² − 2t³: s'(0.5) = 1.5, s''(0) = 6
}


def ease_peak_factors(ease: str) -> Tuple[float, float]:
    return EASE_PEAK_FACTORS.get(ease, EASE_PEAK_FACTORS["ease_in_out"])


@dataclass(frozen=True)
class MotionLimits:
    """Limits that a trajectory must not require of the drone."""
    name: str
    v_horizontal: float             # m/s, horizontal speed
    v_vertical: float               # m/s, vertical speed (|v_down|)
    a_horizontal: float             # m/s^2, from the speed smoothed over 0.5 s
    a_vertical: float               # m/s^2
    yaw_rate_dps: float             # deg/s, body yaw rate
    body_tilt_deg: float            # deg, |pitch| and |roll| of the body (max of the two)
    camera_pitch_down_deg: float    # deg, camera tilt down relative to the body (observed max)
    camera_pitch_up_deg: float      # deg, camera tilt up relative to the body
    camera_pitch_rate_dps: float    # deg/s, camera tilt rate
    camera_rotation_rate_dps: Optional[float]  # deg/s, camera rotation from quaternions (None means not measured)
    source: str                     # where the numbers came from

    # ------------------------------------------------------------ angular limits
    @property
    def turn_rate_dps(self) -> float:
        """Limit on the camera angular rate during an orbit: the body must yaw and the camera must keep up with it."""
        if self.camera_rotation_rate_dps is None:
            return self.yaw_rate_dps
        return min(self.yaw_rate_dps, self.camera_rotation_rate_dps)

    def camera_pitch_ok(self, pitch_rad: float) -> bool:
        """pitch in the CompositionAnalyzer convention: > 0 means the camera looks down."""
        deg = math.degrees(pitch_rad)
        return -self.camera_pitch_up_deg - 1e-9 <= deg <= self.camera_pitch_down_deg + 1e-9

    # ------------------------------------------------------------ minimum durations
    def min_duration_line(self, horizontal_len: float, vertical_len: float = 0.0,
                          ease: str = "ease_in_out") -> float:
        """Minimum duration of a straight-line movement so that the speed and acceleration peaks
        do not exceed the limits (horizontal and vertical are checked separately)."""
        k_v, k_a = ease_peak_factors(ease)
        lh, lv = abs(float(horizontal_len)), abs(float(vertical_len))
        t = 0.0
        if lh > 0:
            t = max(t, k_v * lh / self.v_horizontal)
            if k_a > 0:
                t = max(t, math.sqrt(k_a * lh / self.a_horizontal))
        if lv > 0:
            t = max(t, k_v * lv / self.v_vertical)
            if k_a > 0:
                t = max(t, math.sqrt(k_a * lv / self.a_vertical))
        return t

    def min_duration_arc(self, radius: float, arc_rad: float, ease: str = "ease_in_out") -> float:
        """Minimum duration of an arc around the target (sweep / orbit): tangential speed,
        centripetal and tangential acceleration, camera angular rate (it keeps the target in the frame)."""
        k_v, k_a = ease_peak_factors(ease)
        r, arc = abs(float(radius)), abs(float(arc_rad))
        if r <= 0 or arc <= 0:
            return 0.0
        path = r * arc
        t = k_v * path / self.v_horizontal
        t = max(t, k_v * math.degrees(arc) / self.turn_rate_dps)
        # centripetal: v^2 / r <= a_h  ->  v_peak <= sqrt(a_h * r)
        t = max(t, k_v * path / math.sqrt(self.a_horizontal * r))
        if k_a > 0:
            t = max(t, math.sqrt(k_a * path / self.a_horizontal))
        return t

    @staticmethod
    def clamp_duration(requested: float, minimum: float) -> Tuple[float, bool]:
        """Returns (duration, whether it was stretched)."""
        requested = float(requested)
        if minimum > requested + 1e-12:
            return float(minimum), True
        return requested, False


# ======================================================================= constants from the data
# Generated by: python3 tools/neo2_motion_limits.py --python (01.11.2026). Do not edit by hand;
# recompute with the script; tests/test_motion_limits.py checks that they match.
NEO2_NEAR_PERSON = MotionLimits(
    name='neo2_near_person',
    v_horizontal=1.5,
    v_vertical=0.5,
    a_horizontal=1.0,
    a_vertical=0.4,
    yaw_rate_dps=116.9,
    body_tilt_deg=5.8,
    camera_pitch_down_deg=21.2,
    camera_pitch_up_deg=30.7,
    camera_pitch_rate_dps=24.0,
    camera_rotation_rate_dps=68.1,
    source='near_person/p95 (640 frames: DJI_20260405101000_0098_D_meta_anon.csv, DJI_20260405102241_0139_D_meta_anon.csv); rotations: flight/p95 (6113 frames); camera tilt: all/min-max',
)

NEO2_FLIGHT_P95 = MotionLimits(
    name='neo2_flight_p95',
    v_horizontal=12.9,
    v_vertical=4.2,
    a_horizontal=4.7,
    a_vertical=2.0,
    yaw_rate_dps=116.9,
    body_tilt_deg=40.8,
    camera_pitch_down_deg=21.2,
    camera_pitch_up_deg=30.7,
    camera_pitch_rate_dps=24.0,
    camera_rotation_rate_dps=68.1,
    source='flight/p95 (6113 frames: DJI_20260405033643_0094_D_meta_anon.csv); rotations: flight/p95 (6113 frames); camera tilt: all/min-max',
)

NEO2_FLIGHT_P99 = MotionLimits(
    name='neo2_flight_p99',
    v_horizontal=14.1,
    v_vertical=6.5,
    a_horizontal=7.3,
    a_vertical=3.4,
    yaw_rate_dps=224.8,
    body_tilt_deg=55.2,
    camera_pitch_down_deg=21.2,
    camera_pitch_up_deg=30.7,
    camera_pitch_rate_dps=53.9,
    camera_rotation_rate_dps=77.9,
    source='flight/p99 (6113 frames: DJI_20260405033643_0094_D_meta_anon.csv); rotations: flight/p99 (6113 frames); camera tilt: all/min-max',
)

ALL_LIMITS: Dict[str, MotionLimits] = {
    "NEO2_NEAR_PERSON": NEO2_NEAR_PERSON,
    "NEO2_FLIGHT_P95": NEO2_FLIGHT_P95,
    "NEO2_FLIGHT_P99": NEO2_FLIGHT_P99,
}
