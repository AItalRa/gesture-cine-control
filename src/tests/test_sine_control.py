"""Tests of SineControl, the single "sit down" signal from the pose (sideways -> arm forward -> arm down; a squat reinforces it).

Synthetic landmarks (33 MediaPipe Pose landmarks), numpy only. The generator is tests/synthetic_pose.py.
It also checks that the OLD interpretation (three independent gestures: a squat alone, turning sideways alone,
a lowered arm alone) no longer produces a command.
"""
import sys
import unittest
from types import SimpleNamespace

import numpy as np

from vision_engine.gesture_detector import Gesture
from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.processor import VisionProcessor
from vision_engine.sine_control import (POSE_NUM_LANDMARKS, PoseLandmark as P, SineControl,
                                        SineControlConfig, as_pose_array, create_pose_landmarker,
                                        pose_array_from_mediapipe)
from tests.synthetic_pose import make_pose, walking_frames

CFG = SineControlConfig()


# ---- step poses (the person is turned sideways: yaw 90 degrees, left arm toward the camera) ----
def sideways(**kw):
    """Sideways to the camera, arms hanging (this is also "arm down")."""
    return make_pose(yaw_deg=90.0, **kw)


def arm_forward(**kw):
    """Sideways, the left arm extended forward horizontally at shoulder level."""
    return make_pose(yaw_deg=90.0, arm_angles_deg=(0.0, 8.0), arm_swing_deg=(90.0, 0.0), **kw)


def arm_half(**kw):
    """Sideways, the arm raised only halfway (30 degrees): neither "forward" nor "down", a filler for pauses."""
    return make_pose(yaw_deg=90.0, arm_angles_deg=(0.0, 8.0), arm_swing_deg=(30.0, 0.0), **kw)


def squat_sideways(**kw):
    return make_pose(yaw_deg=90.0, knee_angles_deg=90.0, **kw)


def full_sequence(n_side=10, n_fwd=10, n_down=10, n_tail=20, squat_tail=False, noise=0.0, rng=None):
    frames = [sideways(noise=noise, rng=rng) for _ in range(n_side)]
    frames += [arm_forward(noise=noise, rng=rng) for _ in range(n_fwd)]
    frames += [sideways(noise=noise, rng=rng) for _ in range(n_down)]
    tail = squat_sideways if squat_tail else sideways
    frames += [tail(noise=noise, rng=rng) for _ in range(n_tail)]
    return frames


def run(ctrl, frames):
    return [ctrl.update(f) for f in frames]


def land_indices(results):
    return [i for i, r in enumerate(results) if r == Gesture.SINE_LAND]


class TestSyntheticPoseSteps(unittest.TestCase):
    """Generator sanity check: the step predicates on reference poses."""

    def setUp(self):
        self.ctrl = SineControl()

    def test_sideways_pose(self):
        pred = self.ctrl.predicates(sideways())
        self.assertTrue(pred["sideways"] and pred["sideways_keep"])
        self.assertFalse(any(pred["arm_forward"].values()))
        self.assertTrue(pred["arm_down"]["left"] and pred["arm_down"]["right"])

    def test_arm_forward_pose(self):
        pred = self.ctrl.predicates(arm_forward())
        self.assertTrue(pred["sideways_keep"])
        self.assertTrue(pred["arm_forward"]["left"])
        self.assertFalse(pred["arm_forward"]["right"])
        self.assertFalse(pred["arm_down"]["left"])
        f = self.ctrl.features(arm_forward())["arms"]["left"]
        self.assertGreater(f["reach"], 1.0)
        self.assertLess(f["vertical_offset"], 0.1)

    def test_half_raised_arm_is_neither(self):
        pred = self.ctrl.predicates(arm_half())
        self.assertFalse(pred["arm_forward"]["left"])
        self.assertFalse(pred["arm_down"]["left"])

    def test_frontal_arm_forward_not_visible(self):
        # the arm is extended toward the camera: there is no reach in projection, the step is not read (that is why the author requires turning sideways)
        pred = self.ctrl.predicates(make_pose(arm_swing_deg=(90.0, 0.0)))
        self.assertFalse(pred["sideways"])
        self.assertFalse(any(pred["arm_forward"].values()))

    def test_squat_predicate(self):
        self.assertTrue(self.ctrl.predicates(squat_sideways())["squat"])
        self.assertFalse(self.ctrl.predicates(sideways())["squat"])
        self.assertFalse(self.ctrl.predicates(make_pose(knee_angles_deg=130.0))["squat"])


class TestLandSequence(unittest.TestCase):
    """Positive: the full sequence gives exactly one SINE_LAND signal."""

    def setUp(self):
        self.ctrl = SineControl()

    def test_sequence_without_squat(self):
        results = run(self.ctrl, full_sequence())
        idx = land_indices(results)
        self.assertEqual(len(idx), 1, results)
        # the signal comes no earlier than all three steps are held and the squat wait interval has elapsed
        expected_min = CFG.sideways_hold_frames + 10 + CFG.arm_down_hold_frames + CFG.squat_wait_frames - 1
        self.assertGreaterEqual(idx[0], expected_min)
        self.assertEqual(self.ctrl.last_result["squat"], False)
        self.assertAlmostEqual(self.ctrl.last_result["confidence"], CFG.base_confidence)
        self.assertEqual(self.ctrl.last_result["arm"], "left")
        self.assertEqual(self.ctrl.state, SineControl.STATE_COOLDOWN)

    def test_sequence_with_squat_boosts_confidence(self):
        results = run(self.ctrl, full_sequence(squat_tail=True))
        idx = land_indices(results)
        self.assertEqual(len(idx), 1, results)
        self.assertTrue(self.ctrl.last_result["squat"])
        self.assertAlmostEqual(self.ctrl.last_result["confidence"],
                               min(1.0, CFG.base_confidence + CFG.squat_confidence_bonus))
        # with a squat the signal comes earlier than on the wait timer
        results_plain = run(SineControl(), full_sequence())
        self.assertLess(idx[0], land_indices(results_plain)[0])

    def test_sequence_with_noise(self):
        rng = np.random.default_rng(7)
        results = run(self.ctrl, full_sequence(noise=0.004, rng=rng))
        self.assertEqual(len(land_indices(results)), 1, results)

    def test_brief_dropouts_tolerated(self):
        frames = full_sequence()
        for i in (3, 14, 25):                       # one gap inside each step
            frames[i] = None
        self.assertEqual(len(land_indices(run(self.ctrl, frames))), 1)

    def test_one_shot_and_cooldown(self):
        frames = full_sequence(n_tail=CFG.cooldown_frames // 2) + full_sequence(n_side=12)
        results = run(self.ctrl, frames)
        self.assertEqual(len(land_indices(results)), 1, "a repeat inside the cooldown must not give a second landing")
        frames = full_sequence(n_tail=CFG.cooldown_frames + 5) + full_sequence(n_side=20, n_fwd=12)
        results = run(SineControl(), frames)
        self.assertEqual(len(land_indices(results)), 2, "after the cooldown a new sequence gives the signal again")

    def test_hold_progress_reports_state(self):
        run(self.ctrl, [sideways()] * 3)
        progress = self.ctrl.hold_progress()
        self.assertEqual(progress["state"], SineControl.STATE_SIDEWAYS)
        self.assertEqual(progress["frames"], 3)
        self.assertEqual(progress["required"], CFG.sideways_hold_frames)
        self.ctrl.reset()
        self.assertEqual(self.ctrl.state, SineControl.STATE_IDLE)


class TestLandNegatives(unittest.TestCase):
    """Negative: the old interpretation (three independent gestures) and incomplete/broken sequences."""

    def setUp(self):
        self.ctrl = SineControl()

    def test_squat_alone_is_not_land(self):
        # OLD interpretation: a squat alone = landing. Now it is not.
        self.assertEqual(land_indices(run(self.ctrl, [squat_sideways()] * 80)), [])
        self.assertEqual(land_indices(run(SineControl(), [make_pose(knee_angles_deg=90.0)] * 80)), [])

    def test_sideways_alone_is_not_land(self):
        results = run(self.ctrl, [sideways()] * 200)
        self.assertEqual(land_indices(results), [])

    def test_arm_down_alone_is_not_land(self):
        # a person standing frontally with arms lowered: nothing
        self.assertEqual(land_indices(run(self.ctrl, [make_pose()] * 120)), [])

    def test_forward_without_turning_sideways_is_not_land(self):
        frames = [make_pose()] * 10 + [make_pose(arm_swing_deg=(90.0, 0.0))] * 10 + [make_pose()] * 40
        self.assertEqual(land_indices(run(self.ctrl, frames)), [])

    def test_forward_never_lowered_is_not_land(self):
        frames = [sideways()] * 10 + [arm_forward()] * 120
        results = run(self.ctrl, frames)
        self.assertEqual(land_indices(results), [])
        self.assertNotIn(self.ctrl.state, (SineControl.STATE_CONFIRMING, SineControl.STATE_COOLDOWN))

    def test_timeout_between_forward_and_down(self):
        # the arm is extended, then a long pause in an intermediate position, and only then lowered:
        # the "forward -> down" link is lost (timeout), no landing
        pause = CFG.step_timeout_frames + CFG.arm_down_hold_frames + 5
        frames = [sideways()] * 10 + [arm_forward()] * 10 + [arm_half()] * pause + [sideways()] * 40
        results = run(self.ctrl, frames)
        self.assertEqual(land_indices(results), [], "a pause longer than the timeout must reset the sequence")

    def test_long_sideways_stand_before_gesture_still_counts(self):
        # a person has been standing sideways for a long time (longer than the timeout) and then does "forward -> down": this is a legitimate signal,
        # the timeout protects the "forward -> down" link, not the moment of turning
        frames = [sideways()] * 200 + [arm_forward()] * 10 + [sideways()] * 30
        self.assertEqual(len(land_indices(run(self.ctrl, frames))), 1)

    def test_short_holds_do_not_count(self):
        frames = [sideways()] * 10 + [arm_forward()] * (CFG.arm_forward_hold_frames - 2) + [arm_half()] * 70 + [sideways()] * 30
        self.assertEqual(land_indices(run(self.ctrl, frames)), [])
        frames = [sideways()] * (CFG.sideways_hold_frames - 2) + [make_pose()] * 10 + [arm_forward()] * 10 + [sideways()] * 40
        self.assertEqual(land_indices(run(SineControl(), frames)), [])

    def test_walking_resets_sequence(self):
        frames = ([sideways()] * 10 + [arm_forward()] * 10
                  + walking_frames(20, yaw_deg=90.0, step_m=0.02)
                  + [sideways()] * 40)
        results = run(self.ctrl, frames)
        self.assertEqual(land_indices(results), [])

    def test_walking_and_random_motion_no_false_positive(self):
        rng = np.random.default_rng(3)
        frames = walking_frames(120, yaw_deg=90.0, step_m=0.02, noise=0.003, rng=rng)
        frames += walking_frames(120, yaw_deg=0.0, approach=0.002, noise=0.003, rng=rng)
        frames += [make_pose(yaw_deg=rng.uniform(-90, 90), knee_angles_deg=rng.uniform(90, 180),
                             arm_angles_deg=(rng.uniform(0, 70), rng.uniform(0, 70)),
                             arm_swing_deg=(rng.uniform(-90, 90), rng.uniform(-90, 90)),
                             offset=(rng.uniform(-0.4, 0.4), rng.uniform(-0.1, 0.1)),
                             noise=0.004, rng=rng) for _ in range(200)]
        self.assertEqual(land_indices(run(self.ctrl, frames)), [])

    def test_lying_person_is_ignored(self):
        pose = arm_forward()
        pose[:, [0, 1]] = pose[:, [1, 0]]           # the torso is horizontal
        pred = self.ctrl.predicates(pose)
        self.assertFalse(pred["upright"] or pred["sideways"] or any(pred["arm_forward"].values()))

    def test_invalid_inputs_are_none(self):
        for bad in (None, [], np.zeros((21, 3)), np.zeros((33,)), np.full((33, 3), np.nan), "not a pose",
                    np.zeros((33, 3))):
            self.assertEqual(self.ctrl.update(bad), Gesture.NONE, bad)
        self.assertIsNone(as_pose_array(np.zeros((10, 3))))
        self.assertIsNotNone(as_pose_array(LandmarkData(make_pose())))
        self.assertIsNotNone(as_pose_array([make_pose()]))

    def test_low_visibility_blocks_steps(self):
        pose = arm_forward()
        pose[[P.LEFT_WRIST, P.LEFT_ELBOW], 3] = 0.1
        self.assertFalse(self.ctrl.predicates(pose)["arm_forward"]["left"])
        pose = sideways()
        pose[P.LEFT_HIP, 3] = 0.2
        self.assertFalse(self.ctrl.predicates(pose)["sideways"])


def feet_out_of_frame(frames, rng, jump=0.15, visibility=0.1):
    """Copies of the frames with the feet below the frame edge, as on clip DJI_20261105095429_0001_D (a camera on the ground):
    MediaPipe extrapolates the ankles with a low visibility and their positions jump from frame to frame."""
    out = []
    for f in frames:
        if f is None:
            out.append(None)
            continue
        f = np.array(f, dtype=float, copy=True)
        for idx in (P.LEFT_ANKLE, P.RIGHT_ANKLE, P.LEFT_HEEL, P.RIGHT_HEEL, P.LEFT_FOOT_INDEX, P.RIGHT_FOOT_INDEX):
            f[idx, :2] += rng.uniform(-jump, jump, 2)
            f[idx, 3] = visibility
        out.append(f)
    return out


class TestFeetOutOfFrame(unittest.TestCase):
    """Walking filter with the feet out of frame (clip DJI_20261105095429_0001_D, 06.11.2026): the ankles were invisible in
    100 % of the frames and their extrapolated positions jumped during the squat, so the second "sit down" was read as walking."""

    def test_invisible_ankles_are_flagged(self):
        pose = sideways()
        self.assertTrue(SineControl().features(pose)["ankles_visible"])
        pose[P.LEFT_ANKLE, 3] = 0.1
        self.assertFalse(SineControl().features(pose)["ankles_visible"])

    def test_sequence_with_jumping_invisible_ankles_lands(self):
        rng = np.random.default_rng(11)
        frames = feet_out_of_frame(full_sequence(squat_tail=True), rng)
        self.assertEqual(len(land_indices(run(SineControl(), frames))), 1)

    def test_same_jumps_with_visible_ankles_still_reset(self):
        # the filter itself is unchanged: visible feet that jump like that are movement
        rng = np.random.default_rng(11)
        frames = feet_out_of_frame(full_sequence(squat_tail=True), rng, visibility=1.0)
        self.assertEqual(land_indices(run(SineControl(), frames)), [])

    def test_walking_with_feet_out_of_frame_resets(self):
        rng = np.random.default_rng(5)
        frames = ([sideways()] * 10 + [arm_forward()] * 10
                  + walking_frames(20, yaw_deg=90.0, step_m=0.02)
                  + [sideways()] * 40)
        self.assertEqual(land_indices(run(SineControl(), feet_out_of_frame(frames, rng))), [])

    def test_fuzz_feet_out_of_frame_no_false_landing(self):
        # walking across the frame, walking toward the camera, random poses, all with extrapolated feet: never a landing
        for seed in range(5):
            rng = np.random.default_rng(100 + seed)
            frames = walking_frames(120, yaw_deg=90.0, step_m=0.02, noise=0.003, rng=rng)
            frames += walking_frames(120, yaw_deg=0.0, approach=0.002, noise=0.003, rng=rng)
            frames += [make_pose(yaw_deg=rng.uniform(-90, 90), knee_angles_deg=rng.uniform(90, 180),
                                 arm_angles_deg=(rng.uniform(0, 70), rng.uniform(0, 70)),
                                 arm_swing_deg=(rng.uniform(-90, 90), rng.uniform(-90, 90)),
                                 offset=(rng.uniform(-0.4, 0.4), rng.uniform(-0.1, 0.1)),
                                 noise=0.004, rng=rng) for _ in range(300)]
            ctrl = SineControl()
            self.assertEqual(land_indices(run(ctrl, feet_out_of_frame(frames, rng))), [], seed)


class TestVisionProcessorLand(unittest.TestCase):
    """Integration into the VisionProcessor FSM: the intent format, hand priority (pause, not reset)."""

    def setUp(self):
        self.proc = VisionProcessor(0.7)
        self.sd = {"noise_level": 0.02}

    @staticmethod
    def left_fist(confidence=1.0):
        return LandmarkData(np.zeros((21, 3)), side="left", confidence=confidence)

    def test_land_intent_format(self):
        results = [self.proc.process(0.1, self.sd, pose_input=f) for f in full_sequence(squat_tail=True)]
        pose_results = [r for r in results if r and r.get("source") == "pose"]
        self.assertEqual(len(pose_results), 1, results)
        intent = pose_results[0]
        self.assertEqual(intent["intent_name"], "EXECUTE_SINE_LAND")
        self.assertEqual(intent["gesture"], Gesture.SINE_LAND)
        self.assertEqual(intent["command"], "LAND")
        self.assertTrue(intent["squat"])
        self.assertAlmostEqual(intent["confidence"], 0.95)
        self.assertEqual(intent["arm"], "left")

    def test_brief_confident_hand_pauses_but_does_not_reset(self):
        frames = full_sequence()
        hands_at = {12, 13}                           # two frames with a confident hand in the middle of the "arm forward" step
        results = [self.proc.process(0.1, self.sd,
                                     visual_input=[self.left_fist()] if i in hands_at else None,
                                     pose_input=f) for i, f in enumerate(frames)]
        self.assertEqual(sum(1 for r in results if r and r.get("source") == "pose"), 1)

    def test_long_confident_hand_blocks_land(self):
        frames = full_sequence(n_tail=0)
        results = [self.proc.process(0.1, self.sd, visual_input=[self.left_fist()], pose_input=f) for f in frames]
        self.assertFalse(any(r and r.get("source") == "pose" for r in results))

    def test_visible_open_hand_does_not_block(self):
        # real MediaPipe output: hands hanging at the sides are detected in most frames; only a COMMAND fist pauses
        frames = full_sequence()
        lm = np.zeros((21, 3)); lm[[8, 12, 16, 20], 1] = -0.2          # four fingertips far from the wrist: an open hand
        open_hand = LandmarkData(lm, side="left", confidence=0.95)
        results = [self.proc.process(0.1, self.sd, visual_input=[open_hand], pose_input=f) for f in frames]
        self.assertEqual(sum(1 for r in results if r and r.get("source") == "pose"), 1)

    def test_low_confidence_hand_does_not_block(self):
        frames = full_sequence()
        results = [self.proc.process(0.1, self.sd, visual_input=[self.left_fist(confidence=0.3)], pose_input=f)
                   for f in frames]
        self.assertEqual(sum(1 for r in results if r and r.get("source") == "pose"), 1)

    def test_without_pose_input_behaviour_unchanged(self):
        self.assertIsNone(self.proc.process(0.1, self.sd))
        self.assertEqual(self.proc.state, "IDLE")
        self.proc.process(0.1, self.sd, visual_input="left_fist")
        self.assertEqual(self.proc.state, "PRE_COMMAND")

    def test_reset_clears_sequence(self):
        for f in full_sequence(n_tail=0)[:15]:
            self.proc.process(0.1, self.sd, pose_input=f)
        self.assertNotEqual(self.proc.sine_control.state, SineControl.STATE_IDLE)
        self.proc.reset()
        self.assertEqual(self.proc.sine_control.state, SineControl.STATE_IDLE)


class TestMediaPipeAdapter(unittest.TestCase):
    """The MediaPipe result converter (duck typing, without importing mediapipe) and the lazy import."""

    @staticmethod
    def _landmarks(arr):
        return [SimpleNamespace(x=float(r[0]), y=float(r[1]), z=float(r[2]), visibility=float(r[3])) for r in arr]

    def test_tasks_api_result(self):
        ref = arm_forward()
        result = SimpleNamespace(pose_landmarks=[self._landmarks(ref)])  # a list of people
        arr = pose_array_from_mediapipe(result)
        self.assertEqual(arr.shape, (33, 4))
        np.testing.assert_allclose(arr, ref)
        self.assertTrue(SineControl().predicates(arr)["arm_forward"]["left"])
        self.assertIsNone(pose_array_from_mediapipe(result, person_index=1))
        self.assertIsNone(pose_array_from_mediapipe(SimpleNamespace(pose_landmarks=[])))

    def test_legacy_solutions_result(self):
        ref = sideways()
        result = SimpleNamespace(pose_landmarks=SimpleNamespace(landmark=self._landmarks(ref)))
        np.testing.assert_allclose(pose_array_from_mediapipe(result), ref)
        self.assertIsNone(pose_array_from_mediapipe(SimpleNamespace(pose_landmarks=None)))
        self.assertIsNone(pose_array_from_mediapipe(None))

    def test_create_pose_landmarker_clear_error_without_mediapipe(self):
        saved = {k: sys.modules.pop(k) for k in list(sys.modules) if k == "mediapipe" or k.startswith("mediapipe.")}
        sys.modules["mediapipe"] = None  # simulate the package being absent
        try:
            with self.assertRaises(ImportError) as ctx:
                create_pose_landmarker("pose_landmarker.task")
            self.assertIn("pip install mediapipe", str(ctx.exception))
        finally:
            del sys.modules["mediapipe"]
            sys.modules.update(saved)

    def test_landmark_indices_match_mediapipe_if_installed(self):
        try:
            from mediapipe.tasks.python.vision import PoseLandmark as MPL
        except ImportError:
            self.skipTest("mediapipe is not installed, the indices cannot be cross-checked")
        self.assertEqual({m.name: int(m) for m in P}, {m.name: int(m.value) for m in MPL})
        self.assertEqual(len(P), POSE_NUM_LANDMARKS)


if __name__ == "__main__":
    unittest.main()
