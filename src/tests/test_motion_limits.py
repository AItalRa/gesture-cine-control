"""Neo 2 motion limits: the constants are compared with a recomputation from data/neo2 (tools/neo2_motion_limits.py),
the minimum-duration formulas are checked numerically. numpy + csv only."""
import contextlib
import csv
import glob
import io
import math
import os
import unittest

import numpy as np

from simulator.motion_limits import (
    ALL_LIMITS,
    EASE_PEAK_FACTORS,
    MotionLimits,
    NEO2_FLIGHT_P95,
    NEO2_FLIGHT_P99,
    NEO2_NEAR_PERSON,
)
from tools import neo2_motion_limits as tool

DATA_DIR = tool.DEFAULT_DATA_DIR
PRIVATE_COLUMNS = {"latitude", "longitude", "lat", "lon", "abs_alt", "abs_alt_m", "datetime", "date", "time", "serial"}


def ease_profile(ease, t):
    if ease == "linear":
        return t
    if ease == "ease_in":
        return t * t
    if ease == "ease_out":
        return 1 - (1 - t) * (1 - t)
    return t * t * (3 - 2 * t)


class TestConstantsMatchData(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = tool.compute(DATA_DIR)
        cls.derived = tool.build_limits(cls.report)

    def test_data_present_and_grouped(self):
        self.assertEqual(set(self.report["groups"]), {"near_person", "flight", "all"})
        self.assertEqual(len(self.report["clips"]), 3)
        self.assertEqual(sum(1 for c in self.report["clips"].values() if c["group"] == "near_person"), 2)

    def test_constants_equal_recomputed(self):
        self.assertEqual(set(self.derived), set(ALL_LIMITS))
        for name, fields in self.derived.items():
            limits = ALL_LIMITS[name]
            for key, value in fields.items():
                self.assertEqual(getattr(limits, key), value, f"{name}.{key}: in code {getattr(limits, key)!r}, from the data {value!r}")

    def test_percentile_ordering(self):
        for key in ("v_horizontal", "v_vertical", "a_horizontal", "a_vertical", "yaw_rate_dps", "body_tilt_deg"):
            self.assertLessEqual(getattr(NEO2_NEAR_PERSON, key), getattr(NEO2_FLIGHT_P95, key), key)
            self.assertLessEqual(getattr(NEO2_FLIGHT_P95, key), getattr(NEO2_FLIGHT_P99, key), key)
        self.assertLess(NEO2_NEAR_PERSON.v_horizontal, 3.0)          # near a person the drone is slow
        self.assertGreater(NEO2_FLIGHT_P95.v_horizontal, 10.0)
        self.assertIn("near_person/p95", NEO2_NEAR_PERSON.source)
        self.assertIn("0098", NEO2_NEAR_PERSON.source)

    def test_quaternion_rate_matches_field_map(self):
        """data/DJI_METADATA_FIELDS.md: clip 0094: median 11.5, p95 68, p99 78 deg/s."""
        s = self.report["groups"]["flight"]["stats"]["camera_rotation_rate"]
        self.assertAlmostEqual(s["p50"], 11.5, delta=0.1)
        self.assertAlmostEqual(s["p95"], 68.0, delta=0.5)
        self.assertAlmostEqual(s["p99"], 78.0, delta=0.5)

    def test_csvs_are_anonymized(self):
        paths = sorted(glob.glob(os.path.join(DATA_DIR, "*.csv")))
        self.assertGreaterEqual(len(paths), 3)
        for path in paths:
            with open(path, newline="", encoding="utf-8") as fh:
                header = next(csv.reader(fh))
            self.assertFalse(set(h.lower() for h in header) & PRIVATE_COLUMNS, path)
            self.assertNotIn("_meta.csv", path)

    def test_cli_runs(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = tool.main(["--python", "--data", DATA_DIR])
        self.assertEqual(rc, 0)
        self.assertIn("NEO2_NEAR_PERSON = MotionLimits(", buf.getvalue())
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.assertEqual(tool.main(["--data", DATA_DIR]), 0)
        self.assertIn("near_person", buf.getvalue())


class TestMinDurations(unittest.TestCase):
    L = MotionLimits("t", v_horizontal=1.5, v_vertical=0.5, a_horizontal=1.0, a_vertical=0.4, yaw_rate_dps=90.0,
                     body_tilt_deg=5.0, camera_pitch_down_deg=20.0, camera_pitch_up_deg=30.0,
                     camera_pitch_rate_dps=20.0, camera_rotation_rate_dps=60.0, source="test")

    def _peaks(self, length, duration, ease, n=20000):
        t = np.linspace(0, 1, n + 1)
        s = ease_profile(ease, t) * length
        dt = duration / n
        v = np.diff(s) / dt
        a = np.diff(v) / dt
        return v.max(), np.abs(a).max()

    def test_line_peaks_at_or_below_limits_for_each_ease(self):
        for ease, (k_v, k_a) in EASE_PEAK_FACTORS.items():
            T = self.L.min_duration_line(6.0, 0.0, ease)
            v_peak, a_peak = self._peaks(6.0, T, ease)
            self.assertLessEqual(v_peak, self.L.v_horizontal * 1.001, ease)
            if k_a > 0:
                self.assertLessEqual(a_peak, self.L.a_horizontal * 1.01, ease)
                # the limit is reached by at least one criterion (the duration is not overestimated)
                self.assertTrue(math.isclose(v_peak, self.L.v_horizontal, rel_tol=0.01)
                                or math.isclose(a_peak, self.L.a_horizontal, rel_tol=0.02), ease)
            else:
                self.assertAlmostEqual(T, 6.0 / self.L.v_horizontal)

    def test_vertical_component_dominates_when_slow(self):
        T = self.L.min_duration_line(0.0, 2.0, "ease_in_out")
        v_peak, a_peak = self._peaks(2.0, T, "ease_in_out")
        self.assertLessEqual(v_peak, self.L.v_vertical * 1.001)
        self.assertLessEqual(a_peak, self.L.a_vertical * 1.01)
        self.assertGreater(self.L.min_duration_line(1.0, 2.0), self.L.min_duration_line(1.0, 0.0))
        self.assertEqual(self.L.min_duration_line(0.0, 0.0), 0.0)

    def test_arc_respects_turn_rate_and_centripetal(self):
        r, arc = 1.2, math.radians(90)
        T = self.L.min_duration_arc(r, arc)
        n = 20000
        t = np.linspace(0, 1, n + 1)
        ang = ease_profile("ease_in_out", t) * arc
        dt = T / n
        rate = np.degrees(np.diff(ang) / dt)
        self.assertLessEqual(rate.max(), self.L.turn_rate_dps * 1.001)
        xy = np.stack([r * np.cos(ang), r * np.sin(ang)], 1)
        v = np.diff(xy, axis=0) / dt
        a = np.diff(v, axis=0) / dt
        self.assertLessEqual(np.hypot(v[:, 0], v[:, 1]).max(), self.L.v_horizontal * 1.001)
        self.assertLessEqual(np.hypot(a[:, 0], a[:, 1]).max(), self.L.a_horizontal * 1.02)
        self.assertEqual(self.L.min_duration_arc(0.0, arc), 0.0)
        # a small radius: the camera angular rate limits; a large one: speed/acceleration
        self.assertAlmostEqual(self.L.min_duration_arc(0.05, arc), 1.5 * 90 / self.L.turn_rate_dps, places=9)
        self.assertGreater(self.L.min_duration_arc(10.0, arc), 1.5 * 90 / self.L.turn_rate_dps)

    def test_turn_rate_is_min_of_yaw_and_camera(self):
        self.assertEqual(self.L.turn_rate_dps, 60.0)
        no_cam = MotionLimits(**{**self.L.__dict__, "camera_rotation_rate_dps": None})
        self.assertEqual(no_cam.turn_rate_dps, 90.0)
        self.assertEqual(NEO2_NEAR_PERSON.turn_rate_dps, NEO2_NEAR_PERSON.camera_rotation_rate_dps)

    def test_camera_pitch_ok_sign_convention(self):
        self.assertTrue(self.L.camera_pitch_ok(math.radians(19.9)))      # down is positive
        self.assertFalse(self.L.camera_pitch_ok(math.radians(20.5)))
        self.assertTrue(self.L.camera_pitch_ok(math.radians(-29.9)))     # up is negative
        self.assertFalse(self.L.camera_pitch_ok(math.radians(-31.0)))

    def test_clamp_duration(self):
        self.assertEqual(MotionLimits.clamp_duration(3.0, 2.0), (3.0, False))
        self.assertEqual(MotionLimits.clamp_duration(1.0, 2.5), (2.5, True))


if __name__ == "__main__":
    unittest.main()
