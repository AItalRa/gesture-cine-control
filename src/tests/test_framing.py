"""Portrait shots, a smooth approach and the "hand must not cover the face" rule (simulator/framing.py).
numpy and synthetic data only."""
import math
import unittest

import numpy as np

from simulator.cinematography import CinematicController, CompositionAnalyzer, Sweep, THIRDS_Y, look_at_yaw, wrap_angle
from simulator.framing import (
    CAMERA_ABOVE_FACE_M,
    HEAD_HEIGHT_M,
    MAX_DIGITAL_ZOOM,
    MIN_SAFE_DISTANCE_M,
    NEO2_CAMERA_4_3,
    PORTRAIT_MIN_DISTANCE_M,
    SHOTS,
    FaceOcclusionGuard,
    PortraitApproach,
    PortraitPlanner,
    bbox_from_points,
    face_bbox_from_pose,
    face_occlusion_ratio,
    hand_bbox_from_landmarks,
)
from simulator.motion_limits import NEO2_NEAR_PERSON
from tests.synthetic_hands import make_hand

FACE = np.array([3.0, 3.0, 1.62])          # eye level of a person ~1.75 m tall


class MockDrone:
    def __init__(self, pos):
        self.pos = np.array(pos, dtype=float)
        self.angles = np.zeros(3)


# ============================================================================ presets
class TestShotPresets(unittest.TestCase):
    def test_face_fraction_close_up_larger_than_medium(self):
        cu, md = SHOTS["close_up"], SHOTS["medium"]
        self.assertGreater(cu.face_height_frac, md.face_height_frac)
        self.assertAlmostEqual(cu.face_height_frac, 0.23 / 0.55, places=6)      # ~ 42 % of the frame height
        self.assertAlmostEqual(md.face_height_frac, 0.23 / 0.80, places=6)      # ≈ 29 %
        self.assertEqual(cu.title, "face + shoulders")
        self.assertEqual(md.title, "waist up")

    def test_face_center_in_upper_part_of_frame(self):
        for preset in SHOTS.values():
            self.assertLess(preset.face_v, 0.0)          # above the center
            self.assertGreater(preset.face_v, -0.7)      # but not at the very edge: there is air above the head
            top_of_head_v = preset.face_v - HEAD_HEIGHT_M / preset.frame_height_m   # half the face height = HEAD/2 -> in v: HEAD/frame
            self.assertGreater(top_of_head_v, -1.0)      # the top of the head is inside the frame


# ============================================================================ planner
class TestPortraitPlanner(unittest.TestCase):
    """A planner with prefer_close=False: not closer than the general safe distance (magnification by crop only)."""

    def setUp(self):
        self.planner = PortraitPlanner(limits=NEO2_NEAR_PERSON, prefer_close=False)
        self.drone = np.array([0.0, 0.0, 2.0])

    def test_distance_and_fraction_roundtrip(self):
        d = self.planner.distance_for_face_fraction(0.3)
        self.assertAlmostEqual(self.planner.face_fraction_at(d), 0.3, places=12)
        self.assertAlmostEqual(self.planner.distance_for_face_fraction(0.3, zoom=2.0), 2 * d, places=12)
        with self.assertRaises(ValueError):
            self.planner.distance_for_face_fraction(0.0)

    def test_plan_respects_min_safe_distance_and_reports_zoom(self):
        for name in SHOTS:
            plan = self.planner.plan(name, FACE, self.drone)
            self.assertGreaterEqual(plan.distance_m, MIN_SAFE_DISTANCE_M - 1e-9)
            self.assertAlmostEqual(np.linalg.norm(plan.camera_pos - FACE), plan.distance_m, places=9)
            self.assertTrue(plan.distance_clamped)                       # at FOV 70 degrees a portrait is closer than 1.2 m
            self.assertLess(plan.face_height_frac_achieved, plan.face_height_frac_desired)
            self.assertAlmostEqual(plan.zoom_required, plan.distance_m / plan.ideal_distance_m, places=9)
            self.assertAlmostEqual(plan.face_height_frac_achieved * plan.zoom_required,
                                   plan.face_height_frac_desired, places=9)
            self.assertEqual(plan.feasible, plan.zoom_required <= MAX_DIGITAL_ZOOM)
            self.assertTrue(plan.notes)
            self.assertFalse(plan.below_safe_distance)
            self.assertEqual(plan.min_distance_m, MIN_SAFE_DISTANCE_M)

    def test_face_projects_exactly_to_planned_point(self):
        for name in SHOTS:
            for drone in ([0.0, 0.0, 2.0], [7.0, -2.0, 0.5], [3.0, 9.0, 4.0]):
                plan = self.planner.plan(name, FACE, np.array(drone))
                uv = self.planner.project_face(plan)
                self.assertIsNotNone(uv)
                self.assertAlmostEqual(uv[0], 0.0, places=9)                  # horizontally centered
                self.assertAlmostEqual(uv[1], SHOTS[name].face_v, places=9)   # at the plan's height
                self.assertAlmostEqual(plan.yaw, look_at_yaw(plan.camera_pos, FACE), places=12)

    def test_camera_stays_on_current_bearing_and_above_eyes(self):
        plan = self.planner.plan("close_up", FACE, self.drone)
        to_drone = (self.drone - FACE)[:2]
        to_cam = (plan.camera_pos - FACE)[:2]
        cross = to_drone[0] * to_cam[1] - to_drone[1] * to_cam[0]
        self.assertAlmostEqual(cross, 0.0, places=9)                  # the same azimuth
        self.assertGreater(np.dot(to_drone, to_cam), 0.0)             # from the same side
        self.assertAlmostEqual(plan.camera_pos[2] - FACE[2], CAMERA_ABOVE_FACE_M, places=9)
        self.assertGreater(plan.pitch, 0.0)                           # the camera is slightly higher -> looks down
        self.assertTrue(plan.pitch_ok)

    def test_pitch_adapts_to_observed_camera_range(self):
        """Waist up puts the face high in the frame -> a tilt of 22.7 degrees > 21.2 degrees of the observed travel: the camera is lowered."""
        plan = self.planner.plan("medium", FACE, self.drone)
        self.assertTrue(plan.pitch_ok)
        self.assertLessEqual(math.degrees(plan.pitch), NEO2_NEAR_PERSON.camera_pitch_down_deg + 1e-6)
        self.assertLess(plan.camera_pos[2] - FACE[2], CAMERA_ABOVE_FACE_M)
        self.assertAlmostEqual(self.planner.project_face(plan)[1], SHOTS["medium"].face_v, places=9)
        free = PortraitPlanner(prefer_close=False).plan("medium", FACE, self.drone)   # without limits: does not adapt
        self.assertIsNone(free.pitch_ok)
        self.assertGreater(math.degrees(free.pitch), NEO2_NEAR_PERSON.camera_pitch_down_deg)

    def test_no_clamp_when_safe_distance_allows(self):
        close = PortraitPlanner(min_distance_m=0.2, portrait_min_distance_m=0.2)
        plan = close.plan("close_up", FACE, self.drone)
        self.assertFalse(plan.distance_clamped)
        self.assertTrue(plan.feasible)
        self.assertAlmostEqual(plan.zoom_required, 1.0)
        self.assertAlmostEqual(plan.face_height_frac_achieved, plan.face_height_frac_desired, places=12)
        self.assertAlmostEqual(plan.distance_m, plan.ideal_distance_m, places=12)
        self.assertEqual(plan.notes, [])

    def test_zoom_makes_portrait_feasible(self):
        planner = PortraitPlanner(min_distance_m=1.0, prefer_close=False)
        self.assertFalse(planner.plan("close_up", FACE, self.drone).feasible)   # a crop > 2x is needed
        self.assertTrue(planner.plan("medium", FACE, self.drone).feasible)      # 1.75x is enough
        zoomed = planner.plan("close_up", FACE, self.drone, zoom=2.0)
        self.assertAlmostEqual(zoomed.ideal_distance_m, 2 * planner.plan("close_up", FACE, self.drone).ideal_distance_m)
        self.assertGreater(zoomed.face_height_frac_achieved, planner.plan("close_up", FACE, self.drone).face_height_frac_achieved)
        with self.assertRaises(ValueError):
            planner.plan("close_up", FACE, self.drone, zoom=0.5)

    def test_real_face_height_scales_distance(self):
        small = self.planner.plan("close_up", FACE, self.drone, face_height_m=0.20)
        big = self.planner.plan("close_up", FACE, self.drone, face_height_m=0.26)
        self.assertLess(small.ideal_distance_m, big.ideal_distance_m)
        self.assertAlmostEqual(big.ideal_distance_m / small.ideal_distance_m, 0.26 / 0.20, places=9)

    def test_drone_above_face_uses_default_bearing(self):
        plan = self.planner.plan("close_up", FACE, FACE + np.array([0.0, 0.0, 3.0]))
        self.assertAlmostEqual(plan.yaw, 0.0, places=9)                # the camera looks along +Y
        self.assertLess(plan.camera_pos[1], FACE[1])
        self.assertTrue(any("by default" in n for n in plan.notes))

    def test_unknown_shot_and_bad_params(self):
        with self.assertRaises(ValueError):
            self.planner.plan("wide", FACE, self.drone)
        with self.assertRaises(ValueError):
            PortraitPlanner(fov_deg=200)
        with self.assertRaises(ValueError):
            PortraitPlanner(min_distance_m=0)
        with self.assertRaises(ValueError):
            PortraitPlanner(min_distance_m=1.0, portrait_min_distance_m=1.5)


class TestPortraitCloserByAuthorDecision(unittest.TestCase):
    """Author's decisions of 01.11.2026: 1.2 m is the general safe distance (yes); for a portrait the drone may fly
    closer (down to PORTRAIT_MIN_DISTANCE_M); there is no vertical frame, the camera is 4:3."""

    def setUp(self):
        self.drone = np.array([0.0, 0.0, 2.0])

    def test_defaults_prefer_close_and_report_below_safe(self):
        planner = PortraitPlanner(limits=NEO2_NEAR_PERSON)          # prefer_close=True by default
        self.assertTrue(planner.prefer_close)
        self.assertEqual(planner.floor_m, PORTRAIT_MIN_DISTANCE_M)
        self.assertLess(PORTRAIT_MIN_DISTANCE_M, MIN_SAFE_DISTANCE_M)
        medium = planner.plan("medium", FACE, self.drone)           # FOV 70 degrees: 0.57 m fits without a crop
        self.assertFalse(medium.distance_clamped)
        self.assertTrue(medium.below_safe_distance)
        self.assertAlmostEqual(medium.zoom_required, 1.0)
        self.assertAlmostEqual(medium.face_height_frac_achieved, medium.face_height_frac_desired, places=12)
        self.assertGreaterEqual(medium.distance_m, PORTRAIT_MIN_DISTANCE_M)
        self.assertTrue(any("closer than the general safe" in n for n in medium.notes))
        close_up = planner.plan("close_up", FACE, self.drone)       # 0.39 m -> limit 0.5 m, crop ~1.3x
        self.assertTrue(close_up.distance_clamped)
        self.assertAlmostEqual(close_up.distance_m, PORTRAIT_MIN_DISTANCE_M)
        self.assertTrue(close_up.below_safe_distance)
        self.assertTrue(close_up.feasible)
        self.assertLess(close_up.zoom_required, 1.5)
        self.assertEqual(close_up.min_distance_m, PORTRAIT_MIN_DISTANCE_M)
        for plan in (medium, close_up):                             # the plan geometry is still exact
            uv = planner.project_face(plan)
            self.assertAlmostEqual(uv[0], 0.0, places=9)
            self.assertAlmostEqual(uv[1], SHOTS[plan.shot].face_v, places=9)
            self.assertTrue(plan.pitch_ok)

    def test_prefer_close_false_keeps_safe_distance(self):
        strict = PortraitPlanner(prefer_close=False)
        plan = strict.plan("medium", FACE, self.drone)
        self.assertAlmostEqual(plan.distance_m, MIN_SAFE_DISTANCE_M)
        self.assertFalse(plan.below_safe_distance)

    def test_neo2_camera_4_3_preset(self):
        self.assertAlmostEqual(NEO2_CAMERA_4_3["aspect"], 4 / 3)
        self.assertAlmostEqual(NEO2_CAMERA_4_3["fov_deg"], 72.3, delta=0.1)   # 2·atan(1500/2052.4)
        planner = PortraitPlanner.for_neo2(limits=NEO2_NEAR_PERSON)
        self.assertAlmostEqual(planner.aspect, 4 / 3)
        plan = planner.plan("close_up", FACE, self.drone)
        self.assertAlmostEqual(plan.ideal_distance_m, SHOTS["close_up"].frame_height_m / (2 * math.tan(math.radians(planner.fov_deg) / 2)), places=9)
        self.assertLess(plan.ideal_distance_m, PortraitPlanner().plan("close_up", FACE, self.drone).ideal_distance_m)  # wider FOV -> closer
        uv = planner.project_face(plan)                              # projection with aspect 4:3: the face is centered
        self.assertAlmostEqual(uv[0], 0.0, places=9)
        self.assertAlmostEqual(uv[1], SHOTS["close_up"].face_v, places=9)
        overridden = PortraitPlanner.for_neo2(fov_deg=60.0)
        self.assertEqual(overridden.fov_deg, 60.0)


# ============================================================================ approach
class TestPortraitApproach(unittest.TestCase):
    def test_straight_line_smoothstep_and_limits(self):
        start, end = np.array([0.0, 0.0, 2.0]), np.array([3.0, 4.0, 1.7])     # 5 m horizontally, 0.3 m down
        free = PortraitApproach(FACE, start, end, duration=2.0)
        self.assertEqual(free.duration, 2.0)
        self.assertFalse(free.duration_clamped)
        mv = PortraitApproach(FACE, start, end, duration=2.0, limits=NEO2_NEAR_PERSON)
        self.assertTrue(mv.duration_clamped)
        self.assertGreaterEqual(mv.duration, 1.5 * 5.0 / NEO2_NEAR_PERSON.v_horizontal)
        pos, pts = start.copy(), []
        dt = 0.01
        while not mv.is_finished():
            pos = mv.update(dt, pos)
            pts.append(pos.copy())
        pts = np.array(pts)
        np.testing.assert_allclose(pts[-1], end, atol=1e-9)
        vel = np.diff(pts, axis=0) / dt
        self.assertLessEqual(np.hypot(vel[:, 0], vel[:, 1]).max(), NEO2_NEAR_PERSON.v_horizontal * 1.02)
        self.assertLessEqual(np.abs(vel[:, 2]).max(), NEO2_NEAR_PERSON.v_vertical * 1.02)
        # on the straight line between start and end
        d = (end - start) / np.linalg.norm(end - start)
        off = pts - start - np.outer((pts - start) @ d, d)
        self.assertLess(np.abs(off).max(), 1e-9)
        # monotonic, no reversal
        progress = (pts - start) @ d
        self.assertTrue(np.all(np.diff(progress) >= -1e-12))

    def test_mid_point_at_half_duration(self):
        start, end = np.zeros(3), np.array([2.0, 0.0, 0.0])
        mv = PortraitApproach(FACE, start, end, duration=2.0)
        np.testing.assert_allclose(mv.update(1.0, start), [1.0, 0.0, 0.0], atol=1e-12)


class TestControllerPortrait(unittest.TestCase):
    def test_start_portrait_moves_drone_to_plan_and_sets_gimbal(self):
        drone = MockDrone([0.0, 0.0, 2.0])
        ctrl = CinematicController(drone, limits=NEO2_NEAR_PERSON)
        ctrl.set_target(FACE)
        plan = ctrl.start_portrait("close_up", duration=1.0, prefer_close=False)
        self.assertIsNotNone(plan)
        self.assertTrue(ctrl.is_active())
        self.assertIs(ctrl.portrait_plan, plan)
        self.assertAlmostEqual(ctrl.gimbal_pitch, plan.pitch)
        self.assertAlmostEqual(ctrl.desired_yaw, plan.yaw)
        self.assertTrue(ctrl.active_movement.duration_clamped)        # 1 s for ~3 m is faster than real
        while ctrl.is_active():
            nxt = ctrl.update(0.02)
            if nxt is not None:
                drone.pos = nxt
        np.testing.assert_allclose(drone.pos, plan.camera_pos, atol=1e-9)
        self.assertAlmostEqual(np.linalg.norm(drone.pos - FACE), MIN_SAFE_DISTANCE_M, places=9)
        drone.angles[2] = plan.yaw
        self.assertGreater(ctrl.get_composition_score("thirds"), 0.6)   # the face is in the upper part of the frame
        # the controller plans for the Neo 2 camera (4:3, FOV 72.3 degrees); project with the same parameters
        uv = CompositionAnalyzer.project(FACE, drone.pos, drone.angles[2], ctrl.gimbal_pitch,
                                         NEO2_CAMERA_4_3["fov_deg"], NEO2_CAMERA_4_3["aspect"])
        self.assertAlmostEqual(uv[1], SHOTS["close_up"].face_v, places=9)
        # and with the default FOV 70 degrees the face is still in the upper part of the frame, centered
        uv70 = CompositionAnalyzer.project(FACE, drone.pos, drone.angles[2], ctrl.gimbal_pitch)
        self.assertAlmostEqual(uv70[0], 0.0, places=9)
        self.assertLess(uv70[1], 0.0)

    def test_start_portrait_default_goes_closer_with_neo2_camera(self):
        drone = MockDrone([0.0, 0.0, 2.0])
        ctrl = CinematicController(drone, limits=NEO2_NEAR_PERSON)
        ctrl.set_target(FACE)
        plan = ctrl.start_portrait("close_up", duration=1.0)
        self.assertTrue(plan.below_safe_distance)
        self.assertAlmostEqual(plan.distance_m, PORTRAIT_MIN_DISTANCE_M)
        self.assertTrue(plan.feasible)
        while ctrl.is_active():
            nxt = ctrl.update(0.02)
            if nxt is not None:
                drone.pos = nxt
        self.assertAlmostEqual(np.linalg.norm(drone.pos - FACE), PORTRAIT_MIN_DISTANCE_M, places=9)

    def test_start_portrait_without_target_returns_none(self):
        ctrl = CinematicController(MockDrone([0.0, 0.0, 2.0]))
        self.assertIsNone(ctrl.start_portrait())
        self.assertFalse(ctrl.is_active())


# ============================================================================ bbox and occlusion
class TestOcclusionGeometry(unittest.TestCase):
    FACE_BOX = (0.4, 0.3, 0.6, 0.5)

    def test_ratio_none_half_full(self):
        self.assertEqual(face_occlusion_ratio(self.FACE_BOX, []), 0.0)
        self.assertEqual(face_occlusion_ratio(self.FACE_BOX, [(0.7, 0.3, 0.9, 0.5)]), 0.0)
        self.assertAlmostEqual(face_occlusion_ratio(self.FACE_BOX, [(0.5, 0.3, 0.9, 0.5)]), 0.5)
        self.assertAlmostEqual(face_occlusion_ratio(self.FACE_BOX, [(0.0, 0.0, 1.0, 1.0)]), 1.0)

    def test_two_hands_union_not_double_counted(self):
        a, b = (0.4, 0.3, 0.55, 0.5), (0.45, 0.3, 0.6, 0.5)       # overlap each other
        self.assertAlmostEqual(face_occlusion_ratio(self.FACE_BOX, [a, b]), 1.0)
        self.assertAlmostEqual(face_occlusion_ratio(self.FACE_BOX, [a, a]), 0.75)

    def test_bbox_helpers(self):
        pts = np.array([[0.2, 0.3], [0.4, 0.1], [0.3, 0.5]])
        self.assertEqual(bbox_from_points(pts), (0.2, 0.1, 0.4, 0.5))
        padded = bbox_from_points(pts, margin=0.5)
        self.assertAlmostEqual(padded[0], 0.2 - 0.2)
        self.assertIsNone(bbox_from_points(np.zeros((0, 2))))
        pose = np.full((33, 3), 0.5)
        pose[:11, 0] = np.linspace(0.45, 0.55, 11)
        pose[:11, 1] = np.linspace(0.30, 0.36, 11)
        fb = face_bbox_from_pose(pose)
        self.assertLess(fb[0], 0.45)
        self.assertGreater(fb[3], 0.36)
        self.assertIsNone(face_bbox_from_pose(pose[:5]))
        hand = make_hand((0.5, 0.4), size=0.06)
        hb = hand_bbox_from_landmarks(hand.landmarks)
        xy = hand.landmarks[:, :2]
        self.assertTrue(np.all(xy[:, 0] >= hb[0]) and np.all(xy[:, 0] <= hb[2]))
        self.assertTrue(np.all(xy[:, 1] >= hb[1]) and np.all(xy[:, 1] <= hb[3]))


class TestFaceOcclusionGuard(unittest.TestCase):
    FACE_BOX = (0.45, 0.30, 0.55, 0.45)
    HAND_RIGHT = (0.50, 0.32, 0.60, 0.46)     # right half of the face (in the frame)
    HAND_LEFT = (0.40, 0.32, 0.50, 0.46)
    HAND_AWAY = (0.70, 0.60, 0.80, 0.75)

    def setUp(self):
        self.g = FaceOcclusionGuard()

    def run_frames(self, n, hands, gesture=False):
        last = None
        for _ in range(n):
            last = self.g.update(self.FACE_BOX, hands, gesture)
        return last

    def test_short_occlusion_is_ignored(self):
        d = self.run_frames(self.g.enter_frames - 1, [self.HAND_RIGHT])
        self.assertEqual(d.state, "clear")
        self.assertTrue(d.frame_ok)
        self.assertEqual(d.action, "none")
        d = self.run_frames(1, [self.HAND_AWAY])
        self.assertEqual(d.state, "clear")

    def test_sustained_occlusion_hold_then_release_with_hysteresis(self):
        d = self.run_frames(self.g.enter_frames, [self.HAND_RIGHT])
        self.assertEqual(d.state, "occluded")
        self.assertFalse(d.frame_ok)
        self.assertEqual(d.action, "hold")
        self.assertGreater(d.ratio, self.g.enter_ratio)
        # overlap between exit and enter: stay occluded (hysteresis)
        partial = (0.53, 0.32, 0.60, 0.46)    # ~20 % of the face
        ratio = face_occlusion_ratio(self.FACE_BOX, [partial])
        self.assertTrue(self.g.exit_ratio < ratio < self.g.enter_ratio)
        d = self.run_frames(self.g.exit_frames + 5, [partial])
        self.assertEqual(d.state, "occluded")
        # below exit: we exit exactly after exit_frames
        d = self.run_frames(self.g.exit_frames - 1, [self.HAND_AWAY])
        self.assertEqual(d.state, "occluded")
        d = self.run_frames(1, [self.HAND_AWAY])
        self.assertEqual(d.state, "clear")
        self.assertTrue(d.frame_ok)
        # and the same partial overlap in the clear state does not turn on occluded
        d = self.run_frames(self.g.enter_frames + 5, [partial])
        self.assertEqual(d.state, "clear")

    def test_persistent_occlusion_repositions_once_then_cooldown(self):
        events = []
        for i in range(self.g.enter_frames + self.g.reposition_after_frames + self.g.cooldown_frames + 60):
            d = self.g.update(self.FACE_BOX, [self.HAND_RIGHT])
            if d.action == "reposition":
                events.append((i, d.sidestep))
        self.assertEqual(len(events), 2)                                   # the second one is after the cooldown
        first, second = events
        self.assertEqual(first[0], self.g.enter_frames + self.g.reposition_after_frames - 1)
        self.assertEqual(first[1], -1)                                     # the hand on the right -> the camera moves left
        self.assertGreaterEqual(second[0] - first[0], self.g.cooldown_frames)

    def test_sidestep_direction_follows_hand_side(self):
        for _ in range(self.g.enter_frames + self.g.reposition_after_frames):
            d = self.g.update(self.FACE_BOX, [self.HAND_LEFT])
        self.assertEqual(d.action, "reposition")
        self.assertEqual(d.sidestep, +1)                                   # the hand on the left -> the camera moves right

    def test_gesture_freezes_reposition_and_grace_period(self):
        n = self.g.enter_frames + self.g.reposition_after_frames + 100
        for _ in range(n):
            d = self.g.update(self.FACE_BOX, [self.HAND_RIGHT], gesture_active=True)
            self.assertNotEqual(d.action, "reposition")
        self.assertEqual(d.state, "occluded")
        self.assertFalse(d.frame_ok)
        self.assertIn("gesture", d.reason)
        # the gesture ended, the hand is still at the face: grace frames, then the persistent-occlusion count from zero
        for i in range(self.g.gesture_grace_frames + self.g.reposition_after_frames - 1):
            d = self.g.update(self.FACE_BOX, [self.HAND_RIGHT])
            self.assertNotEqual(d.action, "reposition", i)
        d = self.g.update(self.FACE_BOX, [self.HAND_RIGHT])
        self.assertEqual(d.action, "reposition")

    def test_no_face(self):
        d = self.g.update(None, [self.HAND_RIGHT])
        self.assertEqual(d.state, "no_face")
        self.assertFalse(d.frame_ok)
        self.assertEqual(d.action, "hold")
        self.assertEqual(d.sidestep, 0)

    def test_bad_thresholds(self):
        with self.assertRaises(ValueError):
            FaceOcclusionGuard(enter_ratio=0.1, exit_ratio=0.2)


class TestControllerOcclusion(unittest.TestCase):
    FACE_BOX = (0.45, 0.30, 0.55, 0.45)
    HAND_RIGHT = (0.50, 0.32, 0.60, 0.46)

    def test_reposition_starts_sidestep_sweep_to_camera_left(self):
        target = np.array([0.0, 0.0, 1.6])
        drone = MockDrone([0.0, -1.5, 1.7])          # south: the camera looks +Y, "left" in the frame = -X
        ctrl = CinematicController(drone, limits=NEO2_NEAR_PERSON)
        ctrl.set_target(target)
        g = FaceOcclusionGuard()
        n = g.enter_frames + g.reposition_after_frames
        for i in range(n):
            d = ctrl.observe_frame(self.FACE_BOX, [self.HAND_RIGHT])
            if i < n - 1:
                self.assertFalse(ctrl.is_active())
        self.assertEqual(d.action, "reposition")
        self.assertTrue(ctrl.is_active())
        self.assertIsInstance(ctrl.active_movement, Sweep)
        self.assertEqual(ctrl.last_reposition["sidestep"], -1)
        self.assertLess(ctrl.last_reposition["arc_deg"], 0.0)
        first = ctrl.update(1e-4)
        np.testing.assert_allclose(first, drone.pos, atol=1e-3)     # no jump
        pos = first
        while ctrl.is_active():
            nxt = ctrl.update(0.02)
            if nxt is not None:
                pos = nxt
        self.assertLess(pos[0], -0.3)                                # moved left in the frame
        self.assertAlmostEqual(np.hypot(pos[0], pos[1]), 1.5, places=6)   # the distance is preserved
        self.assertAlmostEqual(pos[2], 1.7)
        # during the shift new frames with occlusion do not start a second movement
        self.assertFalse(ctrl.last_occlusion.frame_ok)

    def test_reposition_does_not_interrupt_active_movement(self):
        drone = MockDrone([0.0, -3.0, 1.7])
        ctrl = CinematicController(drone)
        ctrl.set_target([0.0, 0.0, 1.6])
        ctrl.start_push_in(end_distance=1.5, duration=100.0)
        g = FaceOcclusionGuard()
        for _ in range(g.enter_frames + g.reposition_after_frames):
            d = ctrl.observe_frame(self.FACE_BOX, [self.HAND_RIGHT])
        self.assertEqual(d.action, "reposition")
        self.assertIsNone(ctrl.last_reposition)
        self.assertFalse(isinstance(ctrl.active_movement, Sweep))

    def test_gesture_never_moves_camera(self):
        drone = MockDrone([0.0, -1.5, 1.7])
        ctrl = CinematicController(drone)
        ctrl.set_target([0.0, 0.0, 1.6])
        for _ in range(300):
            ctrl.observe_frame(self.FACE_BOX, [self.HAND_RIGHT], gesture_active=True)
        self.assertFalse(ctrl.is_active())
        self.assertIsNone(ctrl.last_reposition)


if __name__ == "__main__":
    unittest.main()
