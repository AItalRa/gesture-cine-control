"""Tests of hand gestures per the author's specification (docs/GESTURES_SPEC.md): synthetic landmarks, numpy only.

For each gesture, positive and negative scenarios (21 hand landmarks, 33 pose landmarks) and a check that
the OLD interpretation no longer fires: the fork for DRONY, a fist at the waist for COMMAND (with a pose),
a sway without depth for ORBIT, a rise of 0.2 of the frame without "above the head" and a palm TOWARD THE SKY for ROCKET
(author's decision item 5: the "paper plane" palm faces DOWN), a horizontal sweep for DRONY (item 6).
The generators are tests/synthetic_hands.py and tests/synthetic_pose.py.
"""
import time
import unittest

import numpy as np

from vision_engine.gesture_detector import GestureDetector, Gesture
from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.pose_landmarks import PoseLandmark as P
from vision_engine.processor import VisionProcessor
from tests.synthetic_hands import make_hand, fist, index_up, flat_palm
from tests.synthetic_pose import make_pose, attach_hand

# A raised left fist: above the pose's left shoulder (with make_pose() the shoulder is at y ~ 0.20, the torso 0.25).
FIST_XY = (0.62, 0.12)
WAIST_XY = (0.62, 0.50)        # fist at the waist: below the shoulder
MIRROR_R_XY = (0.38, 0.12)     # the right fist mirroring the left one: same level, the other side of the body (FOLLOW)
SD = {"noise_level": 0.02}


def pose_for(hands, right_z=None):
    """A pose whose wrists coincide with the wrists of the synthetic hands (for matching)."""
    pose = make_pose()
    for h in hands:
        pose = attach_hand(pose, h.side, h.landmarks[0, :2], z=right_z if h.side == "right" else None)
    return pose


class TestSyntheticHands(unittest.TestCase):
    """Hand generator sanity check against the detector predicates."""

    def setUp(self):
        self.d = GestureDetector()

    def rec(self, hand):
        return self.d._hand_record(hand)

    def test_finger_states(self):
        self.assertTrue(self.rec(fist((0.5, 0.5)))["is_fist"])
        open_hand = self.rec(make_hand((0.5, 0.5)))
        self.assertTrue(self.d._is_hand_open(open_hand) and not open_hand["is_fist"])
        self.assertTrue(self.d._is_index_up(self.rec(index_up((0.5, 0.5)))))
        v = self.rec(make_hand((0.5, 0.5), fingers="v"))
        self.assertFalse(self.d._is_hand_open(v) or self.d._is_flat_palm(v) or self.d._is_index_up(v))

    def test_flat_palm_vs_spread(self):
        together = self.rec(make_hand((0.5, 0.5), point=(-1, -1, 0), palm=(0, 0, -1)))
        spread = self.rec(make_hand((0.5, 0.5), spread="spread", point=(-1, -1, 0), palm=(0, 0, -1)))
        self.assertTrue(self.d._is_flat_palm(together))
        self.assertTrue(self.d._is_hand_open(spread))
        self.assertFalse(self.d._is_flat_palm(spread))

    def test_axis_tilt(self):
        self.assertAlmostEqual(self.d._hand_axis_tilt_deg(flat_palm((0.5, 0.5), (1, 0)).landmarks), 0.0, places=5)
        self.assertAlmostEqual(self.d._hand_axis_tilt_deg(flat_palm((0.5, 0.5), (1, 1)).landmarks), 45.0, places=5)
        self.assertAlmostEqual(self.d._hand_axis_tilt_deg(make_hand((0.5, 0.5)).landmarks), 90.0, places=5)

    def test_palm_orientation(self):
        up = self.rec(make_hand((0.5, 0.5), point=(1, 0, 0), palm=(0, -1, 0)))
        down = self.rec(make_hand((0.5, 0.5), point=(1, 0, 0), palm=(0, 1, 0)))
        camera = self.rec(make_hand((0.5, 0.5), point=(0, -1, 0), palm=(0, 0, -1)))
        flat2d = self.rec(make_hand((0.5, 0.5), point=(1, 0, 0), palm=(0, -1, 0), with_z=False))
        self.assertTrue(self.d._palm_facing_up(up))
        self.assertFalse(self.d._palm_facing_up(down))
        self.assertFalse(self.d._palm_facing_up(camera))
        self.assertIsNone(self.d._palm_facing_up(flat2d))
        # the left hand is mirrored: the normal is computed taking the side into account
        left_up = self.rec(make_hand((0.5, 0.5), side="left", point=(-1, 0, 0), palm=(0, -1, 0)))
        self.assertTrue(self.d._palm_facing_up(left_up))
        # "down" is the ROCKET requirement: up/toward the camera is not down; without z it is unknown
        self.assertTrue(self.d._palm_facing_down(down))
        self.assertFalse(self.d._palm_facing_down(up))
        self.assertFalse(self.d._palm_facing_down(camera))
        self.assertIsNone(self.d._palm_facing_down(flat2d))
        toward_camera_down = self.rec(make_hand((0.5, 0.5), point=(0, 0, -1), palm=(0, 1, 0)))
        self.assertTrue(self.d._palm_facing_down(toward_camera_down))

    def test_flat_palm_in_3d_when_fingers_point_at_camera(self):
        # fingers toward the camera: the hand is foreshortened in projection, the 2D spread/size is misleading; in 3D "together" and "spread" are distinguishable
        together = self.rec(make_hand((0.5, 0.5), point=(0, 0, -1), palm=(0, 1, 0)))
        spread = self.rec(make_hand((0.5, 0.5), point=(0, 0, -1), palm=(0, 1, 0), spread="spread"))
        self.assertTrue(self.d._is_flat_palm(together))
        self.assertFalse(self.d._is_flat_palm(spread))


class TestCommand(unittest.TestCase):
    """COMMAND: a left fist counts only with a raised arm (by the pose); without a pose, as before, but not verified."""

    def setUp(self):
        self.d = GestureDetector()

    def test_left_fist_state_with_pose(self):
        raised = fist(FIST_XY)
        self.assertEqual(self.d.left_fist_state([raised], pose_for([raised])), (True, True))
        waist = fist(WAIST_XY)
        self.assertEqual(self.d.left_fist_state([waist], pose_for([waist])), (True, False))
        open_left = make_hand(FIST_XY, side="left")
        self.assertEqual(self.d.left_fist_state([open_left], pose_for([open_left]))[0], False)

    def test_left_fist_state_without_pose_is_unverified(self):
        self.assertEqual(self.d.left_fist_state([fist(WAIST_XY)]), (True, None))

    def test_pose_of_another_person_does_not_verify(self):
        # the pose wrists are far from the hand (another person / desync): the check is impossible -> None
        hand = fist((0.1, 0.9))
        self.assertEqual(self.d.left_fist_state([hand], make_pose()), (True, None))

    def test_command_mode_requires_raised_fist_with_pose(self):
        raised = fist(FIST_XY)
        self.d.command_mode_start_time = time.time() - 3.1
        self.assertEqual(self.d.detect([raised], pose=pose_for([raised])), Gesture.COMMAND_MODE)
        self.assertTrue(self.d.last_info["arm_raised_verified"])
        # OLD interpretation: a fist at the waist for 3 s. With a pose it is not a command; the count
        # survives COMMAND_GRACE_FRAMES such frames (fist flicker on real output) and then resets.
        waist = fist(WAIST_XY)
        self.d.command_mode_start_time = time.time() - 3.1
        for _ in range(self.d.COMMAND_GRACE_FRAMES):
            self.assertEqual(self.d.detect([waist], pose=pose_for([waist])), Gesture.NONE)
            self.assertIsNotNone(self.d.command_mode_start_time)
        self.assertEqual(self.d.detect([waist], pose=pose_for([waist])), Gesture.NONE)
        self.assertIsNone(self.d.command_mode_start_time)
        self.assertEqual(self.d.last_info["left_fist_raised"], False)

    def test_command_count_survives_short_fist_flicker(self):
        # real MediaPipe output: the fist is mis-read as an open hand for 1-2 frames; the 3 s count goes on
        raised = fist(FIST_XY)
        self.d.command_mode_start_time = time.time() - 2.0
        start = self.d.command_mode_start_time
        self.assertEqual(self.d.detect([make_hand(FIST_XY, side="left", fingers="open")], pose=pose_for([raised])), Gesture.NONE)
        self.assertEqual(self.d.detect([], pose=None), Gesture.NONE)           # a frame without hands
        self.assertEqual(self.d.command_mode_start_time, start)
        self.d.command_mode_start_time = time.time() - 3.1
        self.assertEqual(self.d.detect([raised], pose=pose_for([raised])), Gesture.COMMAND_MODE)

    def test_command_count_restarts_after_long_loss(self):
        raised = fist(FIST_XY)
        self.d.command_mode_start_time = time.time() - 2.0
        for _ in range(self.d.COMMAND_GRACE_FRAMES + 1):
            self.d.detect([], pose=None)
        self.assertIsNone(self.d.command_mode_start_time)
        self.assertEqual(self.d.detect([raised], pose=pose_for([raised])), Gesture.NONE)
        self.assertAlmostEqual(self.d.command_mode_start_time, time.time(), delta=0.5)

    def test_command_mode_without_pose_is_unverified(self):
        self.d.command_mode_start_time = time.time() - 3.1
        self.assertEqual(self.d.detect([fist(WAIST_XY)]), Gesture.COMMAND_MODE)
        self.assertIsNone(self.d.last_info["left_fist_raised"])
        self.assertFalse(self.d.last_info["arm_raised_verified"])

    def test_processor_flags_arm_raised(self):
        proc = VisionProcessor(0.7)
        raised = fist(FIST_XY)
        pose = pose_for([raised])
        results = [proc.process(0.1, SD, visual_input=[raised], pose_input=pose) for _ in range(31)]
        entered = [r for r in results if r and r["intent_name"] == "COMMAND_MODE_ENTERED"]
        self.assertEqual(len(entered), 1)
        self.assertTrue(entered[0]["arm_raised_verified"])
        self.assertEqual(proc.state, "COMMAND_READY")

    def test_processor_fist_at_waist_with_pose_never_enters_command(self):
        proc = VisionProcessor(0.7)
        waist = fist(WAIST_XY)
        pose = pose_for([waist])
        results = [proc.process(0.1, SD, visual_input=[waist], pose_input=pose) for _ in range(40)]
        self.assertTrue(all(r is None for r in results))
        self.assertEqual(proc.state, "IDLE")

    def test_processor_without_pose_unverified_flag(self):
        proc = VisionProcessor(0.7)
        waist = fist(WAIST_XY)
        results = [proc.process(0.1, SD, visual_input=[waist]) for _ in range(31)]
        entered = [r for r in results if r and r["intent_name"] == "COMMAND_MODE_ENTERED"]
        self.assertEqual(len(entered), 1)
        self.assertFalse(entered[0]["arm_raised_verified"])


class TestDrony(unittest.TestCase):
    """DRONY: a flat "paper plane" palm moves diagonally toward the left fist."""

    START, END = (0.90, 0.40), (0.72, 0.22)    # a 45 degree diagonal toward the fist (0.62, 0.12)

    def setUp(self):
        self.d = GestureDetector()

    def sweep(self, p0, p1, n=20, hand=None, left=None, with_pose=False):
        hl = left if left is not None else fist(FIST_XY)
        direction = np.array(p1, dtype=float) - np.array(p0, dtype=float)
        if np.linalg.norm(direction) < 1e-9:
            direction = np.array([1.0, 0.0])
        hand = hand or (lambda c, dv: flat_palm(c, dv))
        results = []
        self.drony_info = None            # details at the moment DRONY fired
        for t in np.linspace(0.0, 1.0, n):
            c = (p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]))
            hr = hand(c, direction)
            results.append(self.d.detect([hl, hr], pose=pose_for([hl, hr]) if with_pose else None))
            if results[-1] == Gesture.DRONY:
                self.drony_info = dict(self.d.last_gesture_info)
        return results

    def test_flat_palm_diagonal_sweep_to_fist(self):
        results = self.sweep(self.START, self.END)
        self.assertIn(Gesture.DRONY, results)
        self.assertGreaterEqual(results.index(Gesture.DRONY), GestureDetector.DRONY_MIN_FRAMES - 1)
        self.assertEqual(results.count(Gesture.DRONY), 1)
        self.assertAlmostEqual(self.d.last_gesture_info["direction_deg"], 45.0, delta=1.0)

    def test_flat_palm_facing_camera_also_counts(self):
        # the palm normal is not checked in 2D; the main thing is that the fingers are extended and together, the axis is not vertical
        results = self.sweep(self.START, self.END,
                             hand=lambda c, dv: make_hand(c, point=(dv[0], dv[1], 0), palm=(0, 0, -1)))
        self.assertIn(Gesture.DRONY, results)

    def test_with_pose_and_raised_fist(self):
        self.assertIn(Gesture.DRONY, self.sweep(self.START, self.END, with_pose=True))

    def test_old_v_fork_is_not_drony(self):
        # OLD interpretation: the "fork" (index + middle) on the right, on a diagonal. Even with motion it is not DRONY.
        results = self.sweep(self.START, self.END,
                             hand=lambda c, dv: make_hand(c, fingers="v", point=(dv[0], dv[1], 0), palm=(0, 0, -1)))
        self.assertNotIn(Gesture.DRONY, results)
        self.d.reset()
        static_v = [self.d.detect([fist(FIST_XY), make_hand((0.80, 0.30), fingers="v")]) for _ in range(25)]
        self.assertNotIn(Gesture.DRONY, static_v)

    def test_static_flat_palm_is_not_drony(self):
        self.assertNotIn(Gesture.DRONY, self.sweep((0.80, 0.30), (0.80, 0.30), n=30))

    def test_horizontal_sweep_is_not_drony(self):
        # author's decision (item 6): a horizontal sweep toward the fist is not DRONY, even though the palm is flat and moves toward the fist
        results = self.sweep((0.95, 0.12), (0.75, 0.12))
        self.assertNotIn(Gesture.DRONY, results)
        self.assertEqual(results.count(Gesture.NONE), len(results))

    def test_near_horizontal_sweep_is_not_drony(self):
        # ~8 degrees from horizontal (below the 15 degree lower bound) is not a diagonal either
        results = self.sweep((0.95, 0.165), (0.72, 0.133))
        self.assertNotIn(Gesture.DRONY, results)
        angle = np.degrees(np.arctan2(0.165 - 0.133, 0.95 - 0.72))
        self.assertLess(angle, GestureDetector.DRONY_MIN_DIAGONAL_DEG)

    def test_near_vertical_sweep_is_not_drony(self):
        # ~82 degrees from horizontal (above the 75 degree upper bound) is not a diagonal
        results = self.sweep((0.68, 0.45), (0.65, 0.235))
        self.assertNotIn(Gesture.DRONY, results)
        angle = np.degrees(np.arctan2(0.45 - 0.235, 0.68 - 0.65))
        self.assertGreater(angle, GestureDetector.DRONY_MAX_DIAGONAL_DEG)

    def test_diagonal_boundaries_counted(self):
        # 20 and 70 degrees are inside the 15-75 degree range: they count, direction_deg lies in the range.
        # The hand axis is nearly horizontal here ("paper plane"), the whole palm moves.
        level_palm = lambda c, dv: flat_palm(c, (-1.0, -0.3))
        for angle_deg, p0 in ((20.0, (0.95, 0.24)), (70.0, (0.74, 0.45))):
            self.d.reset()
            end = (p0[0] - 0.35 * np.cos(np.radians(angle_deg)), p0[1] - 0.35 * np.sin(np.radians(angle_deg)))
            results = self.sweep(p0, end, hand=level_palm)
            self.assertIn(Gesture.DRONY, results, angle_deg)
            self.assertAlmostEqual(self.drony_info["direction_deg"], angle_deg, delta=1.0)

    def test_vertical_sweep_is_not_drony(self):
        self.assertNotIn(Gesture.DRONY, self.sweep((0.72, 0.45), (0.72, 0.20)))

    def test_sweep_away_from_fist_is_not_drony(self):
        self.assertNotIn(Gesture.DRONY, self.sweep(self.END, self.START))

    def test_spread_fingers_is_not_drony(self):
        results = self.sweep(self.START, self.END,
                             hand=lambda c, dv: make_hand(c, spread="spread", point=(dv[0], dv[1], 0), palm=(0, 0, -1)))
        self.assertNotIn(Gesture.DRONY, results)

    def test_vertical_palm_is_not_drony(self):
        # the palm is held vertically (fingers up) and moves diagonally: not a "paper plane"
        results = self.sweep(self.START, self.END, hand=lambda c, dv: make_hand(c, point=(0, -1, 0), palm=(0, 0, -1)))
        self.assertNotIn(Gesture.DRONY, results)

    def test_requires_raised_fist_with_pose(self):
        results = self.sweep(self.START, self.END, left=fist(WAIST_XY), with_pose=True)
        self.assertNotIn(Gesture.DRONY, results)

    def test_requires_left_fist(self):
        results = self.sweep(self.START, self.END, left=make_hand(FIST_XY, side="left"))
        self.assertNotIn(Gesture.DRONY, results)

    def test_processor_executes_drony_after_command(self):
        proc = VisionProcessor(0.7)
        hl = fist(FIST_XY)
        for _ in range(31):
            proc.process(0.1, SD, visual_input=[hl])
        self.assertEqual(proc.state, "COMMAND_READY")
        direction = np.array(self.END) - np.array(self.START)
        results = []
        for t in np.linspace(0.0, 1.0, 20):
            c = (self.START[0] + t * direction[0], self.START[1] + t * direction[1])
            results.append(proc.process(0.1, SD, visual_input=[hl, flat_palm(c, direction)]))
        executed = [r for r in results if r and r["intent_name"] == "EXECUTE_DRONY"]
        self.assertEqual(len(executed), 1)
        self.assertEqual(executed[0]["gesture"], Gesture.DRONY)
        self.assertAlmostEqual(executed[0]["direction_deg"], 45.0, delta=1.0)
        # the command consumed the waiting mode; the fist is still raised, so the FSM accumulates PRE_COMMAND again
        self.assertNotEqual(proc.state, "COMMAND_READY")


class TestRocket(unittest.TestCase):
    """ROCKET: a flat "paper plane" palm moves vertically from the chest toward the drone and ends above the head;
    the palm faces down or the camera (author's decisions items 5 and 9). A palm to the sky is not ROCKET."""

    def setUp(self):
        self.d = GestureDetector()

    def rise(self, y0=0.26, y1=0.04, n=20, palm=(0, 1, 0), point=(0, 0, -1), spread="together",
             with_z=True, with_pose=True, x_shift=0.0):
        results = []
        for t in np.linspace(0.0, 1.0, n):
            hr = make_hand((0.42 + x_shift * t, y0 + t * (y1 - y0)), point=point, palm=palm, spread=spread,
                           with_z=with_z)
            results.append(self.d.detect([hr], pose=pose_for([hr]) if with_pose else None))
        return results

    def test_palm_down_from_chest_above_head_with_pose(self):
        results = self.rise()
        self.assertIn(Gesture.ROCKET, results)
        self.assertEqual(results.count(Gesture.ROCKET), 1)
        self.assertTrue(self.d.last_gesture_info["height_verified"])
        self.assertTrue(self.d.last_gesture_info["palm_down_verified"])
        # fires only when the wrist is above the nose (not in the middle of the rise)
        self.assertGreaterEqual(results.index(Gesture.ROCKET), len(results) // 2)

    def test_palm_down_fingers_toward_camera(self):
        # the real orientation of the "paper plane" when rising in front of oneself: the fingers point at the drone (toward the camera),
        # the hand is foreshortened in projection; "fingers together" is checked in 3D
        results = self.rise(point=(0, 0, -1))
        self.assertIn(Gesture.ROCKET, results)
        self.assertTrue(self.d.last_gesture_info["palm_down_verified"])

    def test_old_palm_up_is_not_rocket(self):
        # OLD interpretation: the palm faces the sky. By the author's decision this is a mistake: not ROCKET.
        results = self.rise(palm=(0, -1, 0))
        self.assertNotIn(Gesture.ROCKET, results)
        self.assertEqual(results.count(Gesture.NONE), len(results))

    def test_spread_fingers_is_not_rocket(self):
        # palm down, but the fingers are spread: not a "paper plane"
        self.assertNotIn(Gesture.ROCKET, self.rise(spread="spread"))

    def test_rise_ending_at_shoulder_is_not_rocket_with_pose(self):
        # OLD interpretation: a rise of >= 0.2 of the frame. With a pose the finish must be above the head.
        results = self.rise(y0=0.45, y1=0.20)
        self.assertNotIn(Gesture.ROCKET, results)

    def test_vertical_palm_facing_camera_is_rocket(self):
        # author's decision item 9 (05.11.2026): the hand goes toward the drone and up, so from the drone's
        # angle the palm may face the camera — this is ROCKET too (the author's real clip, 36-38 s)
        results = []
        for t in np.linspace(0.0, 1.0, 20):
            hr = make_hand((0.42, 0.26 + t * (0.04 - 0.26)), point=(0, -1, 0), palm=(0, 0, -1))
            results.append(self.d.detect([hr], pose=pose_for([hr])))
        self.assertIn(Gesture.ROCKET, results)
        self.assertFalse(self.d.last_gesture_info["palm_down_verified"])
        self.assertEqual(self.d.last_gesture_info["palm_orientation"], "camera")

    def test_without_pose_and_depth_is_unverified(self):
        results = self.rise(y0=0.45, y1=0.10, with_z=False, with_pose=False, point=(0, -1, 0))   # 2D: fingers up
        self.assertIn(Gesture.ROCKET, results)
        self.assertFalse(self.d.last_gesture_info["height_verified"])
        self.assertFalse(self.d.last_gesture_info["palm_down_verified"])

    def test_without_pose_small_rise_is_not_rocket(self):
        self.assertNotIn(Gesture.ROCKET, self.rise(y0=0.45, y1=0.30, with_z=False, with_pose=False, point=(0, -1, 0)))

    def test_airplane_wing_at_the_top_is_not_rocket(self):
        # the near-vertical first half of a diagonal DRONY sweep ends above the head with the hand axis ~45 degrees
        # from horizontal (an "airplane wing"): on the author's real clip this fired ROCKET twice before the fix
        results = self.rise(point=(1, 1, 0), x_shift=0.1)
        self.assertNotIn(Gesture.ROCKET, results)
        results = self.rise(point=(1, 0, 0))
        self.assertNotIn(Gesture.ROCKET, results)

    def test_slanted_path_is_not_rocket(self):
        self.assertNotIn(Gesture.ROCKET, self.rise(x_shift=0.3))

    def test_fist_is_not_rocket(self):
        results = []
        for t in np.linspace(0.0, 1.0, 20):
            hr = fist((0.42, 0.26 + t * (0.04 - 0.26)), side="right")
            results.append(self.d.detect([hr], pose=pose_for([hr])))
        self.assertNotIn(Gesture.ROCKET, results)

    def test_processor_rocket_carries_flags(self):
        proc = VisionProcessor(0.7)
        hl = fist(FIST_XY)
        for _ in range(31):
            proc.process(0.1, SD, visual_input=[hl])
        results = []
        for t in np.linspace(0.0, 1.0, 20):
            hr = make_hand((0.42, 0.26 + t * (0.04 - 0.26)), point=(0, 0, -1), palm=(0, 1, 0))   # fingers at the drone
            results.append(proc.process(0.1, SD, visual_input=[hl, hr], pose_input=pose_for([hl, hr])))
        executed = [r for r in results if r and r["intent_name"] == "EXECUTE_ROCKET"]
        self.assertEqual(len(executed), 1)
        self.assertTrue(executed[0]["height_verified"])
        self.assertTrue(executed[0]["palm_down_verified"])

    def test_processor_old_palm_up_does_not_execute_rocket(self):
        proc = VisionProcessor(0.7)
        hl = fist(FIST_XY)
        for _ in range(31):
            proc.process(0.1, SD, visual_input=[hl])
        results = []
        for t in np.linspace(0.0, 1.0, 20):
            hr = make_hand((0.42, 0.26 + t * (0.04 - 0.26)), point=(1, 0, 0), palm=(0, -1, 0))
            results.append(proc.process(0.1, SD, visual_input=[hl, hr], pose_input=pose_for([hl, hr])))
        self.assertFalse(any(r and r["intent_name"] == "EXECUTE_ROCKET" for r in results))


class TestOrbit(unittest.TestCase):
    """ORBIT ("compass"): a hand with the index finger up draws a circle in the horizontal plane next to the fist."""

    CENTER = (0.45, 0.12)   # circle center (the hand is to the viewer's right, i.e. the person's right hand), next to the fist

    def setUp(self):
        self.d = GestureDetector()

    def horizontal_circle(self, n=40, turns=1.0, R=0.15, D=1.0, S=0.08, f=0.8, center=None, start=0.0,
                          ccw=False, size_mod=True, pose_z=False, size_noise=0.0, pos_noise=0.0, seed=0,
                          left=None, with_pose=None):
        """A circle of radius R (m) in the horizontal plane at a distance D (m) from the camera.

        Camera in front: hand x = f*R*cos(theta) / depth, visible hand size = f*S / depth;
        depth = D + R*sin(theta). pose_z: whether to give the wrist z from the pose (f*R*sin(theta) / D).
        """
        center = center or self.CENTER
        rng = np.random.default_rng(seed)
        thetas = start + np.linspace(0.0, 2 * np.pi * turns, n) * (-1 if ccw else 1)
        hl = left if left is not None else fist(FIST_XY)
        results = []
        for th in thetas:
            depth = D + R * np.sin(th)
            size = (f * S / depth if size_mod else f * S / D) * (1.0 + rng.normal(0.0, size_noise))
            x = center[0] + f * R * np.cos(th) / depth + rng.normal(0.0, pos_noise)
            y = center[1] + rng.normal(0.0, pos_noise)
            hr = index_up((x, y), size=size)
            use_pose = pose_z if with_pose is None else with_pose
            pose = pose_for([hl, hr], right_z=(f * R * np.sin(th) / D) if pose_z else 0.0) if use_pose else None
            results.append(self.d.detect([hl, hr], pose=pose))
        return results

    def test_wrap_angle_normalization(self):
        wrap = GestureDetector._wrap_angle
        self.assertAlmostEqual(wrap(0.0), 0.0)
        self.assertAlmostEqual(wrap(3.0), 3.0)
        self.assertAlmostEqual(wrap(-3.0), -3.0)
        self.assertAlmostEqual(wrap(-3.04 - 3.04), 2 * np.pi - 6.08, places=9)
        self.assertAlmostEqual(wrap(3.04 - (-3.04)), 6.08 - 2 * np.pi, places=9)
        self.assertAlmostEqual(wrap(np.pi), np.pi)
        self.assertAlmostEqual(wrap(-np.pi), np.pi)
        self.assertAlmostEqual(wrap(4 * np.pi + 0.5), 0.5, places=9)

    def test_signed_rotation_cancels_jitter(self):
        rot = GestureDetector._signed_rotation
        self.assertAlmostEqual(rot([3.04, -3.04, 3.04, -3.04, 3.04]), 0.0, places=9)
        self.assertAlmostEqual(rot(list(np.linspace(0, 2 * np.pi, 15))), 2 * np.pi, places=9)
        self.assertAlmostEqual(rot(list(np.linspace(0, -2 * np.pi, 15))), -2 * np.pi, places=9)

    def test_horizontal_circle_by_hand_size(self):
        results = self.horizontal_circle()
        self.assertIn(Gesture.ORBIT, results)
        self.assertEqual(self.d.last_gesture_info["plane"], "horizontal")
        self.assertEqual(self.d.last_gesture_info["depth_source"], "size")
        self.assertGreaterEqual(results.index(Gesture.ORBIT), int(0.85 * len(results)))
        self.assertEqual(results.count(Gesture.ORBIT), 1)

    def test_horizontal_circle_counterclockwise_and_offset_start(self):
        self.assertIn(Gesture.ORBIT, self.horizontal_circle(ccw=True))
        self.d.reset()
        self.assertIn(Gesture.ORBIT, self.horizontal_circle(start=-np.pi + 0.1))

    def test_horizontal_circle_by_pose_z_only(self):
        # the hand size does not change (for example, pinned by the tracker), the depth is visible only from the pose wrist z
        results = self.horizontal_circle(size_mod=False, pose_z=True)
        self.assertIn(Gesture.ORBIT, results)
        self.assertEqual(self.d.last_gesture_info["plane"], "horizontal")
        self.assertIn("pose", self.d.last_gesture_info["depth_source"])

    def test_horizontal_circle_with_size_and_pose(self):
        self.assertIn(Gesture.ORBIT, self.horizontal_circle(pose_z=True))

    def test_horizontal_circle_with_noise(self):
        for seed in range(3):
            self.d.reset()
            results = self.horizontal_circle(size_noise=0.01, pos_noise=0.002, seed=seed)
            self.assertIn(Gesture.ORBIT, results, f"seed {seed}")

    def test_swing_without_depth_is_not_orbit(self):
        # OLD bug: a hand sway left-right without a depth change would be taken for a circle
        results = self.horizontal_circle(size_mod=False)
        self.assertNotIn(Gesture.ORBIT, results)
        self.assertLess(self.d.orbit_depth_range, GestureDetector.ORBIT_MIN_DEPTH_RANGE_RATIO)

    def test_swing_with_noisy_size_is_not_orbit(self):
        # visible-size noise of up to 5 % per frame must not "fill in" depth for a sway
        for noise in (0.015, 0.05):
            for seed in range(12):
                self.d.reset()
                results = self.horizontal_circle(size_mod=False, size_noise=noise, pos_noise=0.002, seed=seed)
                self.assertNotIn(Gesture.ORBIT, results, f"noise {noise} seed {seed}")

    def test_horizontal_circle_with_3pct_noise_mostly_detected(self):
        # 3 % size noise per frame: the circle is still recognized (on most seeds)
        hits = 0
        for seed in range(6):
            self.d.reset()
            hits += Gesture.ORBIT in self.horizontal_circle(size_noise=0.03, pos_noise=0.003, seed=seed)
        self.assertGreaterEqual(hits, 5)

    def test_finger_twirl_is_not_orbit(self):
        # the hand stays in place, the index fingertip draws circles around the wrist
        hl = fist(FIST_XY)
        results = []
        for a in np.linspace(0, 4 * np.pi, 60):
            hr = index_up(self.CENTER)
            wrist = hr.landmarks[0]
            hr.landmarks[8] = [wrist[0] + 0.15 * np.cos(a), wrist[1] + 0.15 * np.sin(a), 0.0]
            results.append(self.d.detect([hl, hr]))
        self.assertNotIn(Gesture.ORBIT, results)

    def test_jitter_is_not_orbit(self):
        hl = fist(FIST_XY)
        rng = np.random.default_rng(5)
        results = [self.d.detect([hl, index_up((self.CENTER[0] + rng.normal(0, 0.004),
                                                 self.CENTER[1] + rng.normal(0, 0.004)),
                                                size=0.064 * (1 + rng.normal(0, 0.02)))])
                   for _ in range(90)]
        self.assertNotIn(Gesture.ORBIT, results)

    def test_half_circle_is_not_orbit(self):
        self.assertNotIn(Gesture.ORBIT, self.horizontal_circle(turns=0.5))

    def test_far_from_fist_is_not_orbit(self):
        self.assertNotIn(Gesture.ORBIT, self.horizontal_circle(center=(0.10, 0.60)))

    def test_tiny_circle_is_not_orbit(self):
        self.assertNotIn(Gesture.ORBIT, self.horizontal_circle(R=0.01))

    def test_image_plane_circle_still_accepted(self):
        # a "clock face" circle (in the frame plane) is acceptable, not the main variant
        hl = fist(FIST_XY)
        results = [self.d.detect([hl, index_up((self.CENTER[0] + 0.08 * np.cos(a), self.CENTER[1] + 0.08 * np.sin(a)))])
                   for a in np.linspace(0, 2 * np.pi, 40)]
        self.assertIn(Gesture.ORBIT, results)
        self.assertEqual(self.d.last_gesture_info["plane"], "image")

    def test_requires_left_fist(self):
        open_left = make_hand(FIST_XY, side="left")
        self.assertNotIn(Gesture.ORBIT, self.horizontal_circle(left=open_left))

    def test_requires_raised_fist_with_pose(self):
        self.assertNotIn(Gesture.ORBIT, self.horizontal_circle(left=fist(WAIST_XY), with_pose=True))

    def test_survives_brief_pose_flicker(self):
        hl = fist(FIST_XY)
        results = []
        for i, th in enumerate(np.linspace(0, 2 * np.pi, 40)):
            depth = 1.0 + 0.15 * np.sin(th)
            hr = index_up((self.CENTER[0] + 0.8 * 0.15 * np.cos(th) / depth, self.CENTER[1]), size=0.8 * 0.08 / depth)
            if i in (15, 16):
                hr.landmarks[8] = hr.landmarks[5]           # the finger "disappeared" for two frames
            results.append(self.d.detect([hl, hr]))
        self.assertIn(Gesture.ORBIT, results)


class TestFollow(unittest.TestCase):
    """FOLLOW (author's decision 05.11.2026): raised left fist + the right fist at the same level on the other side
    of the body (mirrored fists), held ~1 s."""

    HOLD = GestureDetector.FOLLOW_HOLD_FRAMES

    def setUp(self):
        self.d = GestureDetector()
        self.hl = fist(FIST_XY)
        self.hr = fist(MIRROR_R_XY, side="right")

    def test_mirrored_fists_held_fire_once(self):
        results = [self.d.detect([self.hl, self.hr]) for _ in range(self.HOLD + 10)]
        self.assertEqual(results.index(Gesture.FOLLOW), self.HOLD - 1)
        self.assertEqual(results.count(Gesture.FOLLOW), 1)
        self.assertFalse(self.d.last_gesture_info["level_verified"])    # no pose: measured in hand sizes

    def test_with_pose_level_is_verified(self):
        pose = pose_for([self.hl, self.hr])
        results = [self.d.detect([self.hl, self.hr], pose=pose) for _ in range(self.HOLD + 2)]
        self.assertIn(Gesture.FOLLOW, results)
        self.assertTrue(self.d.last_gesture_info["level_verified"])

    def test_right_fist_at_another_level_is_not_follow(self):
        for y in (0.32, 0.50, 0.95):                                # chest, waist, hanging arm
            d = GestureDetector()
            low = fist((MIRROR_R_XY[0], y), side="right")
            results = [d.detect([self.hl, low], pose=pose_for([self.hl, low])) for _ in range(self.HOLD + 10)]
            self.assertNotIn(Gesture.FOLLOW, results, y)

    def test_right_fist_next_to_the_left_one_is_not_follow(self):
        near = fist((FIST_XY[0] - 0.05, FIST_XY[1]), side="right")  # same level but on the same side (next to the fist)
        results = [self.d.detect([self.hl, near], pose=pose_for([self.hl, near])) for _ in range(self.HOLD + 10)]
        self.assertNotIn(Gesture.FOLLOW, results)

    def test_short_loss_of_the_right_hand_is_tolerated(self):
        results = [self.d.detect([self.hl, self.hr]) for _ in range(10)]
        results += [self.d.detect([self.hl]) for _ in range(GestureDetector.FOLLOW_GRACE_FRAMES)]
        results += [self.d.detect([self.hl, self.hr]) for _ in range(self.HOLD)]
        self.assertIn(Gesture.FOLLOW, results)

    def test_long_loss_of_the_right_hand_resets(self):
        [self.d.detect([self.hl, self.hr]) for _ in range(10)]
        [self.d.detect([self.hl]) for _ in range(GestureDetector.FOLLOW_GRACE_FRAMES + 1)]
        self.assertEqual(self.d.follow_frames, 0)

    def test_flickering_fist_is_not_follow(self):
        # an ORBIT finger mis-read as a fist in ~1 frame out of 4 never accumulates the hold inside the window
        idx = index_up(MIRROR_R_XY)
        results = [self.d.detect([self.hl, self.hr if i % 4 == 0 else idx]) for i in range(4 * self.HOLD)]
        self.assertNotIn(Gesture.FOLLOW, results)

    def test_open_right_hand_is_not_follow(self):
        open_right = make_hand(MIRROR_R_XY)
        self.assertNotIn(Gesture.FOLLOW, [self.d.detect([self.hl, open_right]) for _ in range(self.HOLD + 5)])

    def test_requires_raised_left_fist_with_pose(self):
        hl = fist(WAIST_XY)
        hr = fist((MIRROR_R_XY[0], WAIST_XY[1]), side="right")       # two fists at the waist: not raised
        results = [self.d.detect([hl, hr], pose=pose_for([hl, hr])) for _ in range(self.HOLD + 5)]
        self.assertNotIn(Gesture.FOLLOW, results)

    def test_lowering_the_left_fist_resets(self):
        [self.d.detect([self.hl, self.hr]) for _ in range(10)]
        self.d.detect([make_hand(FIST_XY, side="left", fingers="open"), self.hr])
        self.assertEqual(self.d.follow_frames, 0)

    def test_processor_executes_follow(self):
        proc = VisionProcessor(0.7)
        for _ in range(31):
            proc.process(0.1, SD, visual_input=[self.hl])
        results = [proc.process(0.1, SD, visual_input=[self.hl, self.hr]) for _ in range(self.HOLD + 5)]
        executed = [r for r in results if r and r["intent_name"] == "EXECUTE_FOLLOW"]
        self.assertEqual(len(executed), 1)


class TestDetectorBasics(unittest.TestCase):
    def setUp(self):
        self.detector = GestureDetector()

    def test_none_no_hands(self):
        self.assertEqual(self.detector.detect([]), Gesture.NONE)

    def test_none_short_fist(self):
        self.detector.command_mode_start_time = time.time() - 1.0
        self.assertEqual(self.detector.detect([fist(FIST_XY)]), Gesture.NONE)

    def test_legacy_zero_landmarks_fist(self):
        # all landmarks at zero are also a fist (no finger is "extended"); compatibility with old tests
        h = LandmarkData(np.zeros((21, 3)), side="left")
        self.detector.command_mode_start_time = time.time() - 3.1
        self.assertEqual(self.detector.detect([h]), Gesture.COMMAND_MODE)


class TestVisionProcessorFSM(unittest.TestCase):
    def setUp(self):
        self.proc = VisionProcessor(0.7)

    def test_idle_to_pre_command_with_fist(self):
        self.proc.process(0.1, SD, visual_input=[fist(FIST_XY)])
        self.assertEqual(self.proc.state, "PRE_COMMAND")

    def test_fist_3s_enters_command_ready(self):
        h = fist(FIST_XY)
        for _ in range(31):
            self.proc.process(0.1, SD, visual_input=[h])
        self.assertEqual(self.proc.state, "COMMAND_READY")

    def test_fist_count_survives_a_short_gap(self):
        # real MediaPipe output: the fist is lost for one frame (30 ms) — the 3 s count is not restarted
        h = fist(FIST_XY)
        for _ in range(20):
            self.proc.process(0.1, SD, visual_input=[h])
        self.proc.process(0.03, SD, visual_input=[])
        self.assertEqual(self.proc.state, "PRE_COMMAND")
        for _ in range(11):
            self.proc.process(0.1, SD, visual_input=[h])
        self.assertEqual(self.proc.state, "COMMAND_READY")

    def test_fist_count_restarts_after_a_long_gap(self):
        h = fist(FIST_XY)
        for _ in range(20):
            self.proc.process(0.1, SD, visual_input=[h])
        self.proc.process(0.5, SD, visual_input=[])
        self.assertEqual(self.proc.state, "IDLE")

    def test_legacy_target_tracking(self):
        for _ in range(4):
            self.proc.process(0.5, SD, [{"label": "target_drone", "confidence": 0.9}])
        res = self.proc.process(0.5, SD, [{"label": "target_drone", "confidence": 0.9}])
        self.assertEqual(res["intent_name"], "INTENT_ACTIVATE_TRACKING")

    def test_legacy_string_simulation(self):
        for _ in range(31):
            self.proc.process(0.1, SD, visual_input="left_fist")
        res = self.proc.process(0.1, SD, visual_input="right_hand_diagonal")
        self.assertEqual(res["intent_name"], "EXECUTE_DRONY")



class TestRealHandConventions(unittest.TestCase):
    """Conventions verified on real MediaPipe Hands output (clip DJI_20261105095429_0001_D, issue #5)."""

    def setUp(self):
        self.d = GestureDetector()

    def test_right_hand_thumb_is_on_the_right_of_the_frame_when_palm_faces_camera(self):
        # the person's right hand, palm toward the camera, fingers up: thumb tip x > pinky tip x
        h = make_hand((0.5, 0.5), side="right", fingers="open", spread="spread", palm=(0.0, 0.0, -1.0))
        self.assertGreater(h.landmarks[4, 0], h.landmarks[20, 0])
        h = make_hand((0.5, 0.5), side="left", fingers="open", spread="spread", palm=(0.0, 0.0, -1.0))
        self.assertLess(h.landmarks[4, 0], h.landmarks[20, 0])

    def test_palm_normal_from_real_right_hand_facing_down(self):
        # real MediaPipe landmarks of the author's right palm facing DOWN (t = 26.64 s of the clip, 4 decimals;
        # x, y are frame fractions, z relative to the wrist). The old cross-product order gave "up" here.
        lm = np.array([[0.5192, 0.5883, 0.0], [0.5312, 0.5867, 0.0024], [0.5416, 0.58, 0.0029],
                       [0.5488, 0.5756, 0.0022], [0.5551, 0.5722, 0.0016], [0.544, 0.5688, 0.0025],
                       [0.5554, 0.5635, 0.0004], [0.5629, 0.5606, -0.0014], [0.569, 0.5578, -0.0028],
                       [0.5428, 0.5685, -0.0007], [0.5548, 0.5629, -0.0031], [0.563, 0.5601, -0.005],
                       [0.57, 0.5569, -0.0065], [0.5412, 0.5702, -0.0042], [0.5527, 0.5648, -0.0062],
                       [0.5602, 0.5626, -0.0072], [0.5665, 0.56, -0.008], [0.5397, 0.5742, -0.0075],
                       [0.5476, 0.5708, -0.009], [0.5532, 0.5686, -0.0094], [0.558, 0.5664, -0.0099]])
        hand = self.d._hand_record(LandmarkData(lm, side="right", confidence=1.0))
        n = self.d._palm_normal(hand)
        self.assertIsNotNone(n)
        self.assertGreater(float(n[1]), 0.0, "normal must point down (+y) for a palm facing the ground")
        self.assertTrue(self.d._palm_facing_down(hand))
        self.assertFalse(self.d._palm_facing_up(hand))


class TestOrbitTails(unittest.TestCase):
    def setUp(self):
        self.d = GestureDetector()

    def test_tail_lengths(self):
        self.d.ORBIT_MIN_TAIL_FRAMES, self.d.ORBIT_TAIL_STEP_FRAMES = 25, 5
        self.assertEqual(self.d._orbit_tail_lengths(90), [90, 85, 80, 75, 70, 65, 60, 55, 50, 45, 40, 35, 30, 25])
        self.assertEqual(self.d._orbit_tail_lengths(27), [27])
        self.assertEqual(self.d._orbit_tail_lengths(12), [12])

    def test_circle_after_moving_into_place_is_found_in_the_tail(self):
        # the hand first travels 30 frames in a straight line (not a circle), then draws one clean circle:
        # the whole window is not round, the tail is
        fist_hand = fist(FIST_XY)
        pose = pose_for([fist_hand])
        size = 0.03
        cx, cy, r = FIST_XY[0] - 5.0 * size, FIST_XY[1] + 1.0 * size, 1.5 * size
        fired = []
        for i in range(30):
            x = cx - 3.0 * size + i * (3.0 * size) / 30.0
            g = self.d.detect([fist_hand, index_up((x, cy + r), size=size)], pose=pose)
            fired.append(g)
        for i in range(40):
            a = 2.0 * np.pi * i / 36.0
            g = self.d.detect([fist_hand, index_up((cx + r * np.cos(a), cy + r * np.sin(a)), size=size)], pose=pose)
            fired.append(g)
        self.assertIn(Gesture.ORBIT, fired)

class TestOrbitViewAngle(unittest.TestCase):
    """ORBIT robust to the viewing angle (06.11.2026, clip DJI_20261105095429_0001_D, camera on the ground at 3-4 m):
    the horizontal circle is a flat ellipse in the frame (minor/major 0.08-0.14), the depth from the hand size is
    noise, the finger is mis-read at the turning points and the right hand vanishes for 1-3 frames."""

    C = (0.45, 0.12)
    S = 0.03            # a small, distant hand

    def run_traj(self, xs, ys, sizes, drop=(), misread=()):
        d = GestureDetector()
        hl = fist(FIST_XY)
        out = []
        for i, (x, y, s) in enumerate(zip(xs, ys, sizes)):
            if i in drop:
                hands = [hl]
            elif i in misread:
                hands = [hl, make_hand((x, y), size=s, fingers="fist")]
            else:
                hands = [hl, index_up((x, y), size=s)]
            out.append(d.detect(hands))
        return d, out

    def ellipse(self, elev_deg, roll_deg=0.0, turns=2.0, n=70, size_noise=0.05, pos_noise=0.0008, seed=0, R=1.0):
        rng = np.random.default_rng(seed)
        th = np.linspace(0.0, 2 * np.pi * turns, n)
        u, v = R * self.S * np.cos(th), R * self.S * np.sin(th) * np.sin(np.radians(elev_deg))
        r = np.radians(roll_deg)
        xs = self.C[0] + u * np.cos(r) - v * np.sin(r) + rng.normal(0, pos_noise, n)
        ys = self.C[1] + u * np.sin(r) + v * np.cos(r) + rng.normal(0, pos_noise, n)
        return xs, ys, self.S * (1 + rng.normal(0, size_noise, n))

    def test_flat_ellipse_from_a_low_camera_counts(self):
        for elev in (6, 10, 25):
            for seed in range(3):
                d, out = self.run_traj(*self.ellipse(elev, seed=seed))
                self.assertIn(Gesture.ORBIT, out, f"elevation {elev} seed {seed}")
                self.assertEqual(d.last_gesture_info["plane"], "image")
                self.assertIsNone(d.last_gesture_info["depth_source"])     # 5 % size noise: no depth from size

    def test_tilted_ellipse_counts(self):
        for roll in (-15.0, 15.0):
            d, out = self.run_traj(*self.ellipse(12, roll_deg=roll))
            self.assertIn(Gesture.ORBIT, out, roll)

    def test_noisy_size_gives_no_depth(self):
        d = GestureDetector()
        self.assertLess(d._snr(1.0 + np.random.default_rng(1).normal(0, 0.05, 90)), d.ORBIT_DEPTH_MIN_SNR)
        self.assertGreater(d._snr(1.0 + 0.1 * np.sin(np.linspace(0, 4 * np.pi, 90))), d.ORBIT_DEPTH_MIN_SNR)

    def test_sway_with_8pct_size_noise_is_not_orbit(self):
        # before 06.11.2026: 4/200 false ORBIT at 8 % size noise (the noise "filled in" the depth)
        for seed in range(15):
            rng = np.random.default_rng(seed)
            t = np.arange(90)
            xs = self.C[0] + 2 * self.S * np.sin(2 * np.pi * t / 35) + rng.normal(0, 0.002, 90)
            ys = self.C[1] + rng.normal(0, 0.002, 90)
            _, out = self.run_traj(xs, ys, 0.064 * (1 + rng.normal(0, 0.08, 90)))
            self.assertNotIn(Gesture.ORBIT, out, seed)

    def test_figure_eight_is_not_orbit(self):
        # one lobe of a figure-eight is a closed loop around its own center; the tangent turns only ~260 degrees
        for seed in range(10):
            rng = np.random.default_rng(seed)
            t = np.arange(90)
            w, ph, A = 2 * np.pi / rng.uniform(25, 45), rng.uniform(0, 2 * np.pi), rng.uniform(1.0, 2.5) * 0.064
            xs = self.C[0] + A * np.sin(w * t + ph) + rng.normal(0, 0.002, 90)
            ys = self.C[1] + 0.4 * A * np.sin(2 * (w * t + ph)) + rng.normal(0, 0.002, 90)
            _, out = self.run_traj(xs, ys, np.full(90, 0.064))
            self.assertNotIn(Gesture.ORBIT, out, seed)

    def test_arc_diagonal_and_random_wander_are_not_orbit(self):
        for seed in range(10):
            rng = np.random.default_rng(seed)
            t = np.arange(90)
            w, A = 2 * np.pi / rng.uniform(25, 45), rng.uniform(1.0, 2.5) * 0.064
            x = A * np.sin(w * t)
            a = rng.uniform(0, np.pi)
            walk = np.cumsum(rng.normal(0, 0.004, (90, 2)), 0)
            walk = np.apply_along_axis(lambda c: np.convolve(c, np.ones(7) / 7, "same"), 0, walk)
            for name, (dx, dy) in {"arc": (x, 0.4 * x ** 2 / A), "diagonal": (x * np.cos(a), x * np.sin(a)),
                                   "wander": (walk[:, 0], walk[:, 1])}.items():
                xs = self.C[0] + dx + rng.normal(0, 0.002, 90)
                ys = self.C[1] + dy + rng.normal(0, 0.002, 90)
                _, out = self.run_traj(xs, ys, 0.064 * (1 + rng.normal(0, 0.03, 90)))
                self.assertNotIn(Gesture.ORBIT, out, f"{name} seed {seed}")

    def test_lost_hand_and_misread_finger_do_not_restart_the_circle(self):
        xs, ys, sizes = self.ellipse(12, turns=1.3, n=46)
        drop, misread = {12, 13, 14}, {22, 23, 24, 35}        # as on the clip: 1-3 frames each
        d, out = self.run_traj(xs, ys, sizes, drop=drop, misread=misread)
        self.assertIn(Gesture.ORBIT, out)
        # on main before 06.11.2026 a lost hand reset the window: the same trajectory gave no ORBIT
        self.assertGreaterEqual(d.last_gesture_info["index_up_share"], GestureDetector.ORBIT_MIN_INDEX_UP_SHARE)

    def test_long_loss_restarts(self):
        xs, ys, sizes = self.ellipse(12, turns=1.3, n=46)
        _, out = self.run_traj(xs, ys, sizes, drop=set(range(20, 20 + GestureDetector.ORBIT_POSE_GRACE_FRAMES + 2)))
        self.assertNotIn(Gesture.ORBIT, out)

    def test_mostly_misread_finger_is_not_orbit(self):
        # the hand draws the circle, but the finger is up in fewer than ORBIT_MIN_INDEX_UP_SHARE of the frames
        xs, ys, sizes = self.ellipse(12)
        misread = {i for i in range(len(xs)) if i % 2}        # every second frame: a fist instead of the finger
        _, out = self.run_traj(xs, ys, sizes, misread=misread)
        self.assertNotIn(Gesture.ORBIT, out)


if __name__ == "__main__":
    unittest.main()
