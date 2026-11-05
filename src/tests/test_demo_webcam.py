"""The webcam demo logic without a camera (``demo_webcam``): a landmarks frame -> state -> overlay text.

numpy and synthetic data only (``tests/synthetic_hands.py``, ``tests/synthetic_pose.py``); cv2 and mediapipe are not needed
and must not be imported when the module is imported. Checked: entering command mode with a raised left fist,
FOLLOW in command mode, cancelling the mode by a withdrawn fist, landing with confirmation on the "sit down" signal
(wait -> confirmation -> LAND command; cancel by a withdrawn left fist), hand side matching
(by the pose and by the flipped MediaPipe label), overlay lines.
Run: PYTHONPATH=. python3 tests/test_demo_webcam.py
"""
import sys
import unittest

import numpy as np

import demo_webcam
from bench.landmarks import HandObs, PoseObs
from demo_webcam import DRONE_COMMANDS, GestureDemo, make_inputs, overlay_lines
from vision_engine.gesture_detector import Gesture, GestureDetector
from vision_engine.land_confirm import LandConfirmation
from vision_engine.processor import VisionProcessor
from tests.synthetic_hands import fist
from tests.synthetic_pose import attach_hand, make_pose

DT = 0.1                                   # a 10 fps "frame": timers are in seconds, SineControl holds are in frames
FIST_XY = (0.62, 0.12)                     # the left fist high in the frame (above the shoulder of the synthetic pose)
CONFIRM_FRAMES = int(round(LandConfirmation.CONFIRM_SECONDS / DT))        # 30
FIST_RELEASE_FRAMES = int(round(VisionProcessor.COMMAND_FIST_RELEASE_SECONDS / DT))  # 10


def pose_for(hands):
    """A frontal pose with the wrists aligned to the synthetic hands (for side matching and "arm raised")."""
    pose = make_pose()
    for h in hands:
        pose = attach_hand(pose, h.side, h.landmarks[0, :2])
    return pose


def sideways():
    return make_pose(yaw_deg=90.0)


def arm_forward():
    return make_pose(yaw_deg=90.0, arm_angles_deg=(0.0, 8.0), arm_swing_deg=(90.0, 0.0))


def land_sequence(tail):
    """Sideways -> arm forward -> arm down (+tail frames of holding the final pose)."""
    return [sideways()] * 10 + [arm_forward()] * 10 + [sideways()] * tail


class Runner:
    """Runs frames with step DT; collects intents and commands to the drone."""

    def __init__(self, demo=None):
        self.demo = demo or GestureDemo()
        self.t = 0.0
        self.states = []

    def run(self, frames):
        """frames: a list of (hands, pose). Returns the states."""
        out = []
        for hands, pose in frames:
            self.t += DT
            st = self.demo.step(self.t, hands, pose)
            out.append(st)
        self.states.extend(out)
        return out

    def intents(self, states):
        return [s.intent for s in states if s.intent]


class TestImportIsLight(unittest.TestCase):
    def test_module_does_not_import_cv2_or_mediapipe(self):
        self.assertNotIn("cv2", sys.modules)
        self.assertNotIn("mediapipe", sys.modules)
        self.assertTrue(callable(demo_webcam.main))


class TestCommandMode(unittest.TestCase):
    def setUp(self):
        self.r = Runner()
        self.hl = fist(FIST_XY)
        self.pose = pose_for([self.hl])

    def test_raised_fist_enters_command_mode(self):
        states = self.r.run([([self.hl], self.pose)] * 35)
        self.assertEqual(self.r.intents(states), ["COMMAND_MODE_ENTERED"])
        idx = next(i for i, s in enumerate(states) if s.intent)
        self.assertGreaterEqual((idx + 1) * DT, GestureDetector.COMMAND_HOLD_SECONDS - 1e-9)
        last = states[-1]
        self.assertEqual(last.fsm_state, "COMMAND_READY")
        self.assertTrue(last.left_fist)
        self.assertIs(last.left_fist_raised, True)
        self.assertEqual(last.last_gesture[1], Gesture.COMMAND_MODE)
        self.assertEqual(last.last_command[1], DRONE_COMMANDS["COMMAND_MODE_ENTERED"])
        text = "\n".join(overlay_lines(last))
        self.assertIn("FSM: COMMAND_READY", text)
        self.assertIn("left fist: yes, raised", text)
        self.assertIn("DRONE WOULD RECEIVE: enter COMMAND mode", text)

    def test_pre_command_shows_hold_progress(self):
        states = self.r.run([([self.hl], self.pose)] * 15)
        self.assertEqual(states[-1].fsm_state, "PRE_COMMAND")
        self.assertIn("hold 1.4/3.0 s", "\n".join(overlay_lines(states[-1])))

    def test_follow_in_command_mode(self):
        self.r.run([([self.hl], self.pose)] * 35)
        lw = self.hl.landmarks[0, :2]
        hr = fist((lw[0] - 0.24, lw[1]), side="right")           # the right fist mirrors the left one (05.11.2026)
        pose = pose_for([self.hl, hr])
        states = self.r.run([([self.hl, hr], pose)] * (GestureDetector.FOLLOW_HOLD_FRAMES + 5))
        self.assertEqual(self.r.intents(states), ["EXECUTE_FOLLOW"])
        fired = next(s for s in states if s.intent)
        self.assertEqual(fired.fsm_state, "IDLE")                # the command was given: command mode is over
        last = states[-1]
        self.assertEqual(last.fsm_state, "PRE_COMMAND")          # the fist is still raised: the 3 s count started anew
        self.assertEqual(last.last_gesture[1], Gesture.FOLLOW)
        self.assertIn("start FOLLOW", last.last_command[1])
        self.assertIn("hands: left(given), right(given)", "\n".join(overlay_lines(last)))

    def test_withdrawn_fist_cancels_command_mode(self):
        self.r.run([([self.hl], self.pose)] * 35)
        states = self.r.run([([], make_pose())] * (FIST_RELEASE_FRAMES + 3))
        self.assertEqual(self.r.intents(states), ["COMMAND_MODE_CANCELLED"])
        self.assertEqual(states[-1].fsm_state, "IDLE")
        self.assertEqual(states[-1].last_command[1], DRONE_COMMANDS["COMMAND_MODE_CANCELLED"])

    def test_reset_clears_everything(self):
        self.r.run([([self.hl], self.pose)] * 35)
        self.r.demo.reset()
        st = self.r.run([([], None)])[-1]
        self.assertEqual((st.fsm_state, st.last_gesture, st.last_command, st.events), ("IDLE", None, None, []))


class TestLanding(unittest.TestCase):
    def setUp(self):
        self.r = Runner()

    def _pending_index(self, states):
        idx = [i for i, s in enumerate(states) if s.intent == "EXECUTE_SINE_LAND"]
        self.assertEqual(len(idx), 1, [s.intent for s in states if s.intent])
        return idx[0]

    def test_signal_then_hold_confirms_land_command(self):
        states = self.r.run([([], p) for p in land_sequence(tail=CONFIRM_FRAMES + 40)])
        i = self._pending_index(states)
        self.assertEqual(states[i].land_state, LandConfirmation.PENDING)
        self.assertIn("LAND: PENDING  held 0.0/3 s", "\n".join(overlay_lines(states[i])))
        self.assertIn("hover, LAND_PENDING", states[i].last_command[1])
        confirmed = [j for j, s in enumerate(states) if "SET_ACTION LAND" in (s.last_command or (0, ""))[1]]
        self.assertTrue(confirmed, "no landing command appeared")
        j = confirmed[0]
        self.assertAlmostEqual((j - i) * DT, LandConfirmation.CONFIRM_SECONDS, delta=DT + 1e-9)
        self.assertEqual(states[j].land_state, LandConfirmation.IDLE)   # the machine is free again
        self.assertIn("keep_recording=True", states[j].last_command[1])
        self.assertIn("DRONE WOULD RECEIVE: SET_ACTION LAND", "\n".join(overlay_lines(states[-1])))
        self.assertTrue(any("LAND_PENDING" in e for e in states[-1].events))

    def test_left_fist_shown_then_withdrawn_cancels(self):
        states = self.r.run([([], p) for p in land_sequence(tail=30)])
        i = self._pending_index(states)
        self.assertEqual(states[-1].land_state, LandConfirmation.PENDING)
        hl = fist(FIST_XY)
        self.r.run([([hl], sideways())] * 2)                        # the fist is shown: waiting
        st = self.r.run([([], sideways())])[-1]                     # the fist is withdrawn -> immediate cancel
        self.assertEqual(st.land_state, LandConfirmation.IDLE)
        self.assertEqual(st.last_command[1], "keep hovering, landing cancelled")
        self.assertTrue(any("LAND_CANCELLED: left_fist_withdrawn" in e for e in st.events), st.events)
        self.assertNotIn("SET_ACTION LAND", "\n".join(s.last_command[1] for s in self.r.states if s.last_command))
        self.assertGreater(len(self.r.states), i)

    def test_pose_left_cancels_after_grace(self):
        states = self.r.run([([], p) for p in land_sequence(tail=30)])
        self._pending_index(states)
        states = self.r.run([([], make_pose())] * 10)                # turned to the camera: left the pose
        self.assertEqual(states[-1].land_state, LandConfirmation.IDLE)
        self.assertTrue(any("LAND_CANCELLED: pose_left" in e for e in states[-1].events), states[-1].events)


class TestInputs(unittest.TestCase):
    """Hand side: by the pose (reliable) or by the flipped MediaPipe label (the camera is not mirrored)."""

    def setUp(self):
        self.hl = fist(FIST_XY)                                      # the person's left hand
        self.hr = fist((0.30, 0.50), side="right")
        # For a NON-mirrored frame MediaPipe labels hands the other way round: the person's left is 'Right'
        self.obs = [HandObs("Right", 0.9, np.array(self.hl.landmarks)), HandObs("Left", 0.8, np.array(self.hr.landmarks))]

    def test_side_from_pose(self):
        pose = PoseObs(np.hstack([pose_for([self.hl, self.hr]), np.ones((33, 1))]))
        lds, arr, meta = make_inputs(self.obs, pose)
        self.assertEqual([h.side for h in lds], ["left", "right"])
        self.assertEqual([m["side_source"] for m in meta], ["pose", "pose"])
        self.assertEqual(arr.shape, (33, 4))
        self.assertEqual([h.confidence for h in lds], [0.9, 0.8])

    def test_side_from_label_without_pose(self):
        # without a pose the MediaPipe label is used as is (verified on a drone camera facing the person)
        lds, arr, meta = make_inputs(self.obs, None)
        self.assertIsNone(arr)
        self.assertEqual([h.side for h in lds], [o.label.lower() for o in self.obs])
        self.assertEqual({m["side_source"] for m in meta}, {"label"})
        lds, _, meta = make_inputs(self.obs, None, side_source="label-swapped")
        self.assertEqual([h.side for h in lds], ["left", "right"])
        self.assertEqual({m["side_source"] for m in meta}, {"label-swapped"})

    def test_step_observations_matches_step(self):
        demo = GestureDemo()
        pose = PoseObs(np.hstack([pose_for([self.hl]), np.ones((33, 1))]))
        st, lds, arr = demo.step_observations(0.1, [self.obs[0]], pose)
        self.assertEqual([h.side for h in lds], ["left"])
        self.assertEqual(st.hands[0]["side_source"], "pose")
        self.assertTrue(st.left_fist)
        self.assertEqual(st.fsm_state, "PRE_COMMAND")
        self.assertIn("hands: left(pose)", "\n".join(overlay_lines(st)))

    def test_bad_side_source_rejected(self):
        with self.assertRaises(ValueError):
            GestureDemo(side_source="guess")


class TestOverlay(unittest.TestCase):
    def test_empty_frame(self):
        st = GestureDemo().step(0.0, [], None)
        lines = overlay_lines(st)
        self.assertTrue(lines[0].startswith("t=   0.00s   FSM: IDLE"))
        self.assertIn("hands: none   pose: no   left fist: no", lines[1])
        self.assertEqual(lines[2], "last gesture: -")
        self.assertEqual(lines[3], "DRONE WOULD RECEIVE: -")
        self.assertEqual(len(lines), 4)

    def test_fist_without_pose_is_marked_unverified(self):
        st = GestureDemo().step(0.1, [fist(FIST_XY)], None)
        self.assertIs(st.left_fist_raised, None)
        self.assertIn("raise unverified (no pose)", "\n".join(overlay_lines(st)))

    def test_drone_command_texts_cover_all_intents(self):
        for intent in ("COMMAND_MODE_ENTERED", "COMMAND_MODE_CANCELLED", "EXECUTE_DRONY", "EXECUTE_ROCKET",
                       "EXECUTE_ORBIT", "EXECUTE_FOLLOW", "EXECUTE_SINE_LAND"):
            self.assertIn(intent, DRONE_COMMANDS)


if __name__ == "__main__":
    unittest.main(verbosity=1)
