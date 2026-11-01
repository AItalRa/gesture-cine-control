import math
import unittest
import numpy as np
from simulator.cinematography import (
    CompositionAnalyzer,
    CinematicMovement,
    PushIn,
    PullOut,
    Sweep,
    CinematicController,
    GOLDEN_X,
    GOLDEN_Y,
    GOLDEN_FRACTIONS,
    PHI,
    THIRDS_X,
    THIRDS_Y,
    OCCLUSION_SIDESTEP_DEG,
    drone_psi_to_camera_yaw,
    frame_fraction,
    look_at_yaw,
    wrap_angle,
    yaw_from_math_angle,
    yaw_to_forward,
)
from simulator.motion_limits import NEO2_NEAR_PERSON


FOV_DEG = 70.0
ASPECT = 16 / 9
FOCAL = 1.0 / math.tan(math.radians(FOV_DEG) / 2)


def target_at_frame_point(drone_pos, yaw, u, v, depth=5.0):
    """A world point that, with heading yaw (camera at drone_pos, pitch 0), projects to the frame's (u, v)."""
    cam_x = u * ASPECT * depth / FOCAL
    cam_y = v * depth / FOCAL
    forward = yaw_to_forward(yaw)
    right = np.array([math.cos(yaw), -math.sin(yaw), 0.0])
    return np.asarray(drone_pos, float) + forward * depth + right * cam_x + np.array([0.0, 0.0, -cam_y])


def peak_speed_accel(movement, start_pos, dt=0.01):
    """Speed and acceleration peaks of a movement trajectory (finite differences)."""
    pos = np.asarray(start_pos, float).copy()
    pts = [pos.copy()]
    while not movement.is_finished():
        pos = np.asarray(movement.update(dt, pos), float)
        pts.append(pos.copy())
    pts = np.array(pts)
    vel = np.diff(pts, axis=0) / dt
    speed_h = np.hypot(vel[:, 0], vel[:, 1])
    acc = np.diff(vel, axis=0) / dt
    acc_h = np.hypot(acc[:, 0], acc[:, 1])
    return float(speed_h.max()), float(acc_h[1:-1].max()) if len(acc_h) > 2 else 0.0, pts


class TestGoldenRatioConstants(unittest.TestCase):
    """Error (a) found by the visualizer: +-1/phi in [-1, 1] is 19 %/81 % of the frame, not 38.2 %/61.8 %."""

    def test_golden_lines_at_382_and_618_percent_of_frame(self):
        self.assertAlmostEqual(frame_fraction(GOLDEN_X[0]), 1 / PHI**2, places=12)   # 0.382
        self.assertAlmostEqual(frame_fraction(GOLDEN_X[1]), 1 / PHI, places=12)      # 0.618
        self.assertEqual(GOLDEN_X, GOLDEN_Y)
        self.assertAlmostEqual(abs(GOLDEN_X[0]), 2 / PHI - 1, places=12)             # ±0.236
        self.assertAlmostEqual(GOLDEN_FRACTIONS[0] + GOLDEN_FRACTIONS[1], 1.0, places=12)

    def test_golden_lines_lie_between_thirds_and_center(self):
        # The old value +-0.618 lay OUTSIDE the thirds lines (at the frame edges); this test catches it.
        for g in GOLDEN_X:
            self.assertLess(abs(g), abs(THIRDS_X[0]))
            self.assertGreater(abs(g), 0.0)
        self.assertAlmostEqual(frame_fraction(THIRDS_X[0]), 1 / 3)
        self.assertAlmostEqual(frame_fraction(THIRDS_X[1]), 2 / 3)

    def test_target_at_618_percent_scores_golden_one(self):
        drone = np.array([0.0, 0.0, 2.0])
        target = target_at_frame_point(drone, 0.0, GOLDEN_X[1], GOLDEN_Y[0])
        self.assertAlmostEqual(CompositionAnalyzer.golden_ratio_score(target, drone, 0.0), 1.0, places=6)
        # The same target at a thirds line is not the golden maximum, and vice versa
        self.assertLess(CompositionAnalyzer.rule_of_thirds_score(target, drone, 0.0), 1.0)
        thirds_target = target_at_frame_point(drone, 0.0, THIRDS_X[1], THIRDS_Y[0])
        self.assertAlmostEqual(CompositionAnalyzer.rule_of_thirds_score(thirds_target, drone, 0.0), 1.0, places=6)
        # The point of the old constants (81 % of the width, 19 % of the height) is now rated worse than 61.8 %/38.2 %
        old_target = target_at_frame_point(drone, 0.0, 1 / PHI, -1 / PHI)
        self.assertLess(CompositionAnalyzer.golden_ratio_score(old_target, drone, 0.0), 0.7)


class TestYawConvention(unittest.TestCase):
    """Error (b): main.py passed atan2(dy, dx) (the angle from +X), while the analyzer expects the heading atan2(dx, dy)."""

    TARGET = np.array([3.0, 3.0, 1.8])

    def test_look_at_yaw_cardinal_directions(self):
        o = np.zeros(3)
        self.assertAlmostEqual(look_at_yaw(o, [0, 1, 0]), 0.0)                 # +Y → 0
        self.assertAlmostEqual(look_at_yaw(o, [1, 0, 0]), math.pi / 2)         # +X -> +90 degrees (clockwise)
        self.assertAlmostEqual(look_at_yaw(o, [-1, 0, 0]), -math.pi / 2)
        self.assertAlmostEqual(abs(look_at_yaw(o, [0, -1, 0])), math.pi)

    def test_yaw_to_forward_matches_analyzer(self):
        for yaw in np.linspace(-math.pi, math.pi, 25):
            f = yaw_to_forward(yaw)
            cam = CompositionAnalyzer._world_to_camera(f * 3.0, np.zeros(3), yaw)
            self.assertAlmostEqual(cam[0], 0.0, places=9)       # straight ahead of the camera
            self.assertAlmostEqual(cam[2], 3.0, places=9)

    def test_look_at_yaw_centers_target_everywhere(self):
        rng = np.random.default_rng(1)
        for _ in range(100):
            drone = self.TARGET + np.array([rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-1, 1)])
            if np.hypot(*(drone[:2] - self.TARGET[:2])) < 2.0:   # the target is within the vertical field of view
                continue
            uv = CompositionAnalyzer.project(self.TARGET, drone, look_at_yaw(drone, self.TARGET))
            self.assertIsNotNone(uv)
            self.assertAlmostEqual(uv[0], 0.0, places=9)

    def test_math_angle_is_not_heading(self):
        """A case from MEMORY.md: drone (3, 7, 2) -> the old main.py gave 0.000, the look_at_yaw heading gives 0.647."""
        drone = np.array([3.0, 7.0, 2.0])
        wrong = math.atan2(self.TARGET[1] - drone[1], self.TARGET[0] - drone[0])
        right = look_at_yaw(drone, self.TARGET)
        self.assertEqual(CompositionAnalyzer.rule_of_thirds_score(self.TARGET, drone, wrong), 0.0)
        self.assertGreater(CompositionAnalyzer.rule_of_thirds_score(self.TARGET, drone, right), 0.6)
        self.assertAlmostEqual(wrap_angle(yaw_from_math_angle(wrong) - right), 0.0, places=12)
        # the two conventions coincide only on the diagonal dx == dy (push-in from (0, 0) to (3, 3))
        diag = np.array([0.0, 0.0, 2.0])
        self.assertAlmostEqual(math.atan2(3.0, 3.0), look_at_yaw(diag, self.TARGET))

    def test_drone_psi_conversion_matches_rotation_matrix(self):
        """Drone.angles[2] is R_z counterclockwise from +X; the body's "forward" = the +X axis."""
        for psi in np.linspace(-3, 3, 13):
            body_forward = np.array([math.cos(psi), math.sin(psi), 0.0])
            np.testing.assert_allclose(yaw_to_forward(drone_psi_to_camera_yaw(psi)), body_forward, atol=1e-12)

    def test_main_demo_uses_heading_convention(self):
        import main as demo
        analyzer = CompositionAnalyzer()
        drone = np.array([3.0, 7.0, 2.0])
        yaw, score = demo.demo_composition_row(analyzer, self.TARGET, drone)
        self.assertAlmostEqual(yaw, look_at_yaw(drone, self.TARGET))
        self.assertGreater(score, 0.6)


class TestSweepFromCurrentAndLimits(unittest.TestCase):
    class MockDrone:
        def __init__(self, pos):
            self.pos = np.array(pos, dtype=float)
            self.angles = np.zeros(3)

    def test_sweep_from_current_has_no_jump_and_negative_arc_moves_camera_left(self):
        target = np.array([0.0, 0.0, 1.5])
        drone = self.MockDrone([0.0, -4.0, 1.5])          # south of the target: the camera looks +Y, its "right" = +X
        ctrl = CinematicController(drone)
        ctrl.set_target(target)
        ctrl.start_sweep(radius=None, arc_deg=-OCCLUSION_SIDESTEP_DEG, duration=2.0, from_current=True)
        first = ctrl.update(0.001)
        np.testing.assert_allclose(first, drone.pos, atol=1e-3)      # no jump
        pos = first
        for _ in range(2500):
            nxt = ctrl.update(0.001)
            if nxt is None:
                break
            pos = nxt
        self.assertLess(pos[0], -0.5)                                 # moved to -X = left in the frame
        self.assertAlmostEqual(np.hypot(pos[0], pos[1]), 4.0, delta=1e-6)
        angle = math.degrees(math.atan2(pos[1], pos[0]))
        self.assertAlmostEqual(angle, -90.0 - OCCLUSION_SIDESTEP_DEG, delta=0.5)

    def test_default_sweep_keeps_old_centered_behaviour(self):
        drone = self.MockDrone([4.0, 0.0, 1.5])
        ctrl = CinematicController(drone)
        ctrl.set_target([0.0, 0.0, 1.5])
        ctrl.start_sweep(radius=4.0, arc_deg=90.0, duration=2.0)
        first = ctrl.update(1e-6)
        self.assertAlmostEqual(math.degrees(math.atan2(first[1], first[0])), -45.0, delta=1e-3)

    def test_push_in_limits_stretch_duration_and_cap_speed(self):
        target = np.array([0.0, 5.0, 1.5])
        start = np.array([0.0, 0.0, 1.5])
        free = PushIn(target, 5.0, 2.0, start_pos=start, duration=0.5)
        self.assertEqual(free.duration, 0.5)
        self.assertFalse(free.duration_clamped)
        limited = PushIn(target, 5.0, 2.0, start_pos=start, duration=0.5, limits=NEO2_NEAR_PERSON)
        self.assertTrue(limited.duration_clamped)
        self.assertEqual(limited.requested_duration, 0.5)
        self.assertGreaterEqual(limited.duration, 1.5 * 3.0 / NEO2_NEAR_PERSON.v_horizontal)
        v_peak, a_peak, pts = peak_speed_accel(limited, start)
        self.assertLessEqual(v_peak, NEO2_NEAR_PERSON.v_horizontal * 1.02)
        self.assertLessEqual(a_peak, NEO2_NEAR_PERSON.a_horizontal * 1.05)
        self.assertAlmostEqual(np.linalg.norm(pts[-1] - target), 2.0, places=6)

    def test_pull_out_and_sweep_limits_cap_speed(self):
        target = np.array([0.0, 0.0, 1.5])
        start = np.array([0.0, -2.0, 1.5])
        pull = PullOut(target, 2.0, 8.0, start_pos=start, duration=1.0, limits=NEO2_NEAR_PERSON)
        v_peak, _, _ = peak_speed_accel(pull, start)
        self.assertLessEqual(v_peak, NEO2_NEAR_PERSON.v_horizontal * 1.02)
        sweep = Sweep(target, radius=4.0, start_angle_deg=-90, end_angle_deg=30, altitude=1.5,
                      duration=1.0, limits=NEO2_NEAR_PERSON)
        self.assertTrue(sweep.duration_clamped)
        v_peak, a_peak, pts = peak_speed_accel(sweep, np.array([0.0, -4.0, 1.5]))
        self.assertLessEqual(v_peak, NEO2_NEAR_PERSON.v_horizontal * 1.02)
        self.assertLessEqual(a_peak, NEO2_NEAR_PERSON.a_horizontal * 1.05)   # incl. centripetal
        # the camera angular rate (the target at the frame center) is not above the turn limit
        ang = np.unwrap(np.arctan2(pts[:, 1], pts[:, 0]))
        rate = np.degrees(np.abs(np.diff(ang)) / 0.01)
        self.assertLessEqual(rate.max(), NEO2_NEAR_PERSON.turn_rate_dps * 1.02)

    def test_controller_without_limits_unchanged(self):
        drone = self.MockDrone([0.0, 0.0, 1.5])
        ctrl = CinematicController(drone)
        ctrl.set_target([0.0, 5.0, 1.5])
        ctrl.start_push_in(duration=0.5)
        self.assertEqual(ctrl.active_movement.duration, 0.5)
        self.assertIsNone(ctrl.limits)
        self.assertEqual(ctrl.gimbal_pitch, 0.0)



class TestCompositionAnalyzer(unittest.TestCase):
    def setUp(self):
        self.analyzer = CompositionAnalyzer()
        self.target = np.array([3.0, 3.0, 1.8])
        self.drone_pos = np.array([0.0, 0.0, 2.0])

    def test_rule_of_thirds_dead_center(self):
        score = self.analyzer.rule_of_thirds_score(
            self.target, self.drone_pos, 0.0)
        self.assertGreater(score, 0.3)
        self.assertLess(score, 0.8)

    def test_rule_of_thirds_off_center(self):
        """Target at rule-of-thirds intersection should score higher."""
        center_score = self.analyzer.rule_of_thirds_score(
            self.target, self.drone_pos, 0.0)
        offset_pos = np.array([0.8, 1.5, 2.5])
        offset_score = self.analyzer.rule_of_thirds_score(
            self.target, offset_pos, 0.3)
        self.assertNotEqual(center_score, offset_score)

    def test_golden_ratio_score(self):
        score = self.analyzer.golden_ratio_score(
            self.target, self.drone_pos, 0.0)
        self.assertGreaterEqual(score, 0.0)
        self.assertLessEqual(score, 1.0)

    def test_outside_frame_zero_score(self):
        score = self.analyzer.rule_of_thirds_score(
            self.target, np.array([10.0, -10.0, 1.5]), np.pi)
        self.assertEqual(score, 0.0)

    def test_identical_positions(self):
        """Drone at target should handle gracefully."""
        score = self.analyzer.rule_of_thirds_score(
            self.target, self.target, 0.0)
        self.assertGreaterEqual(score, 0.0)

    def test_ideal_position(self):
        ideal = self.analyzer.ideal_position(
            self.target, self.drone_pos, 0.0, method="thirds")
        self.assertEqual(len(ideal), 3)
        ideal_score = self.analyzer.rule_of_thirds_score(
            self.target, ideal, 0.0)
        self.assertGreater(ideal_score, 0.3)


class TestPushIn(unittest.TestCase):
    def setUp(self):
        self.target = np.array([0.0, 5.0, 1.5])
        self.start_pos = np.array([0.0, 0.0, 1.5])
        self.push = PushIn(
            self.target, start_distance=5.0, end_distance=2.0,
            start_pos=self.start_pos, duration=2.0)

    def test_moves_toward_target(self):
        pos = self.start_pos.copy()
        for _ in range(20):
            pos = self.push.update(0.1, pos)
        final_dist = np.linalg.norm(pos - self.target)
        start_dist = np.linalg.norm(self.start_pos - self.target)
        self.assertLess(final_dist, start_dist)

    def test_finishes_after_duration(self):
        for _ in range(30):
            self.push.update(0.1, self.start_pos)
        self.assertTrue(self.push.is_finished())

    def test_ease_in_initial(self):
        """First step should be small due to ease-in."""
        p1 = self.push.update(0.01, self.start_pos)
        p2 = self.push.update(0.1, self.start_pos)
        d1 = np.linalg.norm(p1 - self.start_pos)
        self.assertGreater(d1, 0)
        self.assertLess(d1, 1.0)

    def test_reset(self):
        for _ in range(30):
            self.push.update(0.1, self.start_pos)
        self.push.reset()
        self.assertFalse(self.push.is_finished())
        self.assertEqual(self.push.elapsed, 0.0)


class TestPullOut(unittest.TestCase):
    def setUp(self):
        self.target = np.array([0.0, 5.0, 1.5])
        self.start_pos = np.array([0.0, 3.0, 1.5])
        self.pull = PullOut(
            self.target, start_distance=2.0, end_distance=8.0,
            start_pos=self.start_pos, duration=2.0)

    def test_moves_away_from_target(self):
        pos = self.start_pos.copy()
        for _ in range(20):
            pos = self.pull.update(0.1, pos)
        final_dist = np.linalg.norm(pos - self.target)
        start_dist = np.linalg.norm(self.start_pos - self.target)
        self.assertGreater(final_dist, start_dist)

    def test_approaches_end_distance(self):
        for _ in range(30):
            self.pull.update(0.1, self.start_pos)
        pos = self.pull.update(0.1, self.start_pos)
        final_dist = np.linalg.norm(pos - self.target)
        self.assertAlmostEqual(final_dist, 8.0, delta=0.5)


class TestSweep(unittest.TestCase):
    def setUp(self):
        self.target = np.array([0.0, 0.0, 1.5])
        self.sweep = Sweep(
            self.target, radius=3.0,
            start_angle_deg=0, end_angle_deg=180,
            altitude=1.5, duration=2.0)

    def test_moves_along_arc(self):
        pos = np.array([3.0, 0.0, 1.5])
        for _ in range(20):
            pos = self.sweep.update(0.1, pos)
        self.assertAlmostEqual(pos[2], 1.5, delta=0.01)
        dist = np.linalg.norm(pos - self.target)
        self.assertAlmostEqual(dist, 3.0, delta=0.1)

    def test_reaches_end_angle(self):
        for _ in range(30):
            self.sweep.update(0.1, np.array([3.0, 0.0, 1.5]))
        pos = self.sweep.update(0.1, np.array([3.0, 0.0, 1.5]))
        self.assertAlmostEqual(pos[0], -3.0, delta=0.5)
        self.assertAlmostEqual(pos[1], 0.0, delta=0.5)


class TestCinematicController(unittest.TestCase):
    def setUp(self):
        class MockDrone:
            def __init__(self):
                self.pos = np.array([0.0, 0.0, 1.5])
                self.angles = np.zeros(3)
        self.drone = MockDrone()
        self.ctrl = CinematicController(self.drone)
        self.ctrl.set_target(np.array([0.0, 5.0, 1.5]))

    def test_initial_not_active(self):
        self.assertFalse(self.ctrl.is_active())

    def test_push_in_makes_active(self):
        self.ctrl.start_push_in(duration=1.0)
        self.assertTrue(self.ctrl.is_active())

    def test_sweep_makes_active(self):
        self.ctrl.start_sweep(duration=1.0)
        self.assertTrue(self.ctrl.is_active())

    def test_pull_out_makes_active(self):
        self.ctrl.start_pull_out(duration=1.0)
        self.assertTrue(self.ctrl.is_active())

    def test_update_returns_target_when_active(self):
        self.ctrl.start_push_in(duration=1.0)
        target = self.ctrl.update(0.1)
        self.assertIsNotNone(target)
        self.assertEqual(len(target), 3)

    def test_update_returns_none_when_inactive(self):
        target = self.ctrl.update(0.1)
        self.assertIsNone(target)

    def test_controller_inactive_after_movement_finishes(self):
        self.ctrl.start_push_in(duration=0.5)
        for _ in range(20):
            self.ctrl.update(0.1)
        self.assertFalse(self.ctrl.is_active())

    def test_composition_score_returns_value(self):
        score = self.ctrl.get_composition_score()
        self.assertGreaterEqual(score, 0.0)
        self.assertLessEqual(score, 1.0)

    def test_set_target(self):
        self.ctrl.set_target(np.array([1.0, 2.0, 3.0]))
        self.assertTrue(np.array_equal(
            self.ctrl.target_pos, [1.0, 2.0, 3.0]))

    def test_start_sweep_without_target_does_nothing(self):
        ctrl = CinematicController(self.drone)
        ctrl.start_sweep()
        self.assertFalse(ctrl.is_active())


if __name__ == "__main__":
    unittest.main()
