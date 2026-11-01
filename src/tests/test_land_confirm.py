"""Landing on the "sit down" signal with confirmation (GESTURES_SPEC.md, author's decision item 7): numpy/synthetic data only.

Checked: the ``LandConfirmation`` machine (holding, cancel by pose/loss/gesture, timeout, repeat),
``SineControl.land_pose_held()``, integration into ``MobileNode`` (the shared landing path with the fail-safe, hovering
while waiting, LANDING -> LANDED) and ``MobileAppManager``; the author's scenarios: cancel before descent,
a repeated signal, a signal during ROCKET/ORBIT; video recording is not interrupted (``keep_recording``).
Run: PYTHONPATH=. python3 tests/test_land_confirm.py
"""
import unittest

import numpy as np

from communication_real_world.device_profile import load_profile
from mobile_app.core.app_manager import MobileAppManager
from simulator.mobile_node import MobileNode
from simulator.physics import MASS, G
from vision_engine.gesture_detector import Gesture
from vision_engine.land_confirm import (CANCEL_HAND_GESTURE, CANCEL_LEFT_FIST_WITHDRAWN, CANCEL_POSE_LEFT,
                                        CANCEL_POSE_LOST, CANCEL_TIMEOUT, EVENT_CANCELLED, EVENT_CONFIRMED,
                                        EVENT_PENDING, EVENT_TOUCHDOWN, LAND_EVENT_TYPE, LandConfirmation,
                                        land_command)
from vision_engine.processor import VisionProcessor
from vision_engine.sine_control import SineControl
from tests.synthetic_hands import fist
from tests.synthetic_pose import make_pose, walking_frames

DT = 0.1                                   # a 10 fps "frame": SineControl holds are in frames, timers are in seconds
CONFIRM_FRAMES = int(round(LandConfirmation.CONFIRM_SECONDS / DT))        # 30 (3 s, author's decision)
GRACE_FRAMES = int(round(LandConfirmation.POSE_GRACE_SECONDS / DT))       # 5
FIST_RELEASE_FRAMES = int(round(VisionProcessor.COMMAND_FIST_RELEASE_SECONDS / DT))  # 10
FIST_XY = (0.62, 0.12)                     # left fist (a synthetic hand): the pose is not matched with it -> "not verified"
COOLDOWN_FRAMES = SineControl().config.cooldown_frames                    # 90
HOVER = MASS * G


# ---- poses (the person is sideways to the drone, yaw 90 degrees, left arm toward the camera) ----
def sideways(**kw):
    return make_pose(yaw_deg=90.0, **kw)


def arm_forward(**kw):
    return make_pose(yaw_deg=90.0, arm_angles_deg=(0.0, 8.0), arm_swing_deg=(90.0, 0.0), **kw)


def squat_sideways(**kw):
    return make_pose(yaw_deg=90.0, knee_angles_deg=90.0, **kw)


def frontal(**kw):
    return make_pose(**kw)


def land_sequence(tail=0, n_side=10):
    """Sideways -> arm forward -> arm down (+tail frames of holding the final pose).

    The SineControl signal arrives at about frame 43 (8 + 10 + 8 hold + 15 squat wait), so for
    it to fire tail >= 25. After the pose change (frontal -> sideways) the walking filter considers the person
    to be moving for ~10 frames: a repeated sequence needs a longer "sideways" step (n_side >= 20).
    """
    return [sideways()] * n_side + [arm_forward()] * 10 + [sideways()] * tail


def sensor(z=5.0, percent=None):
    data = {'pos': np.array([0.0, 0.0, z]), 'noise_level': 0.02}
    if percent is not None:
        data['battery'] = {'percent': percent}
    return data


def is_event(out, name):
    return bool(out) and out.get('type') == LAND_EVENT_TYPE and out.get('event') == name


def is_land_cmd(out):
    return bool(out) and out.get('type') == 'SET_ACTION' and out.get('action') == 'LAND'


def is_thrust(out, value):
    return bool(out) and out.get('type') == 'SET_THRUST' and abs(out['value'] - value) < 1e-9


# ======================================================================= machine
class TestLandConfirmation(unittest.TestCase):
    def setUp(self):
        self.lc = LandConfirmation()

    def test_request_then_hold_confirms(self):
        ev = self.lc.request({'confidence': 0.75, 'arm': 'left', 'squat': False})
        self.assertEqual((ev['type'], ev['event']), (LAND_EVENT_TYPE, EVENT_PENDING))
        self.assertTrue(self.lc.pending)
        outs = [self.lc.update(DT, True) for _ in range(CONFIRM_FRAMES + 5)]
        idx = [i for i, o in enumerate(outs) if o is not None]
        self.assertEqual(idx, [CONFIRM_FRAMES - 1], outs)          # exactly one event, at 2.0 s of holding
        ev = outs[idx[0]]
        self.assertEqual(ev['event'], EVENT_CONFIRMED)
        self.assertAlmostEqual(ev['held_seconds'], LandConfirmation.CONFIRM_SECONDS, places=6)
        self.assertEqual((ev['confidence'], ev['arm']), (0.75, 'left'))
        self.assertFalse(self.lc.pending)                           # after confirmation the machine is free

    def test_pose_left_cancels_after_grace(self):
        self.lc.request({})
        for _ in range(5):
            self.assertIsNone(self.lc.update(DT, True))
        outs = [self.lc.update(DT, False) for _ in range(GRACE_FRAMES + 3)]
        idx = [i for i, o in enumerate(outs) if o is not None]
        self.assertEqual(idx, [GRACE_FRAMES])                       # on the frame after the tolerance expires
        self.assertEqual((outs[idx[0]]['event'], outs[idx[0]]['reason']), (EVENT_CANCELLED, CANCEL_POSE_LEFT))
        self.assertFalse(self.lc.pending)

    def test_pose_lost_cancels_after_grace(self):
        self.lc.request({})
        outs = [self.lc.update(DT, None) for _ in range(GRACE_FRAMES + 2)]
        ev = [o for o in outs if o][0]
        self.assertEqual((ev['event'], ev['reason']), (EVENT_CANCELLED, CANCEL_POSE_LOST))

    def test_brief_flicker_is_tolerated(self):
        self.lc.request({})
        frames = [True] * 5 + [None] * (GRACE_FRAMES - 1) + [True] * CONFIRM_FRAMES
        outs = [self.lc.update(DT, held) for held in frames]
        events = [o for o in outs if o]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['event'], EVENT_CONFIRMED)
        self.assertAlmostEqual(events[0]['held_seconds'], LandConfirmation.CONFIRM_SECONDS, places=6)

    def test_explicit_cancel_is_immediate(self):
        self.lc.request({})
        self.lc.update(DT, True)
        ev = self.lc.update(DT, True, cancel=CANCEL_HAND_GESTURE)
        self.assertEqual((ev['event'], ev['reason']), (EVENT_CANCELLED, CANCEL_HAND_GESTURE))
        self.assertFalse(self.lc.pending)
        self.assertIsNone(self.lc.update(DT, True))                 # further on: IDLE

    def test_flickering_pose_times_out_instead_of_confirming(self):
        # the pose is held for 0.3 s, disappears for 0.4 s (within the tolerance), and so on in a loop: the hold accumulates
        # too slowly: the wait limit fires, no landing
        self.lc.request({})
        frames = ([True] * 3 + [None] * 4) * 10
        outs = [self.lc.update(DT, held) for held in frames]
        events = [o for o in outs if o]
        self.assertEqual(len(events), 1)
        self.assertEqual((events[0]['event'], events[0]['reason']), (EVENT_CANCELLED, CANCEL_TIMEOUT))
        self.assertGreater(events[0]['elapsed_seconds'], LandConfirmation.PENDING_TIMEOUT_SECONDS)
        self.assertLess(events[0]['held_seconds'], LandConfirmation.CONFIRM_SECONDS)

    def test_repeat_request_during_pending_is_noop(self):
        self.lc.request({'confidence': 0.75})
        for _ in range(10):
            self.lc.update(DT, True)
        self.assertIsNone(self.lc.request({'confidence': 0.95}))   # a repeat neither resets nor extends
        self.assertAlmostEqual(self.lc.held_seconds, 1.0, places=6)
        self.assertEqual(self.lc.intent['confidence'], 0.75)

    def test_idle_update_and_cancel_are_none(self):
        self.assertIsNone(self.lc.update(DT, True))
        self.assertIsNone(self.lc.cancel(CANCEL_HAND_GESTURE))

    def test_confirm_time_is_three_seconds_per_author(self):
        self.assertEqual(LandConfirmation.CONFIRM_SECONDS, 3.0)
        self.assertEqual(MobileNode.LAND_CONFIRM_SECONDS, 3.0)
        self.assertEqual(MobileAppManager.LAND_CONFIRM_SECONDS, 3.0)

    def test_land_command_keeps_recording(self):
        cmd = land_command('sine_land', confidence=0.75, arm='left', squat=None)
        self.assertEqual((cmd['type'], cmd['action'], cmd['reason']), ('SET_ACTION', 'LAND', 'sine_land'))
        self.assertIs(cmd['keep_recording'], True)
        self.assertEqual(cmd['confidence'], 0.75)
        self.assertNotIn('squat', cmd)


# ============================================================ SineControl.land_pose_held
class TestLandPoseHeld(unittest.TestCase):
    def setUp(self):
        self.ctrl = SineControl()
        results = [self.ctrl.update(f) for f in land_sequence(tail=40)]
        self.assertIn(Gesture.SINE_LAND, results)
        self.assertEqual(self.ctrl.last_result['arm'], 'left')

    def held(self, pose):
        self.ctrl.update(pose)
        return self.ctrl.land_pose_held()

    def test_final_pose_variants(self):
        self.assertIs(self.held(sideways()), True)
        self.assertIs(self.held(squat_sideways()), True)            # a squat is reinforcement, it does not interfere with the pose
        self.assertIs(self.held(frontal()), False)                  # turned to the drone: left the pose
        self.assertIs(self.held(arm_forward()), False)              # raised the arm again: left the pose
        self.assertIsNone(self.held(None))                          # there is no pose (or the frame was given to the hand)

    def test_walking_is_not_held(self):
        results = [self.held(f) for f in walking_frames(12, yaw_deg=90.0, step_m=0.02)]
        self.assertIn(False, results)
        self.assertTrue(self.ctrl.is_moving)

    def test_other_arm_down_is_not_enough(self):
        # the signal was given by the left arm: the right one is lowered, while the left is extended forward: the pose is not held
        self.assertIs(self.held(arm_forward()), False)


# ===================================================================== MobileNode
class TestMobileNodeLanding(unittest.TestCase):
    def run_frames(self, node, frames, visual=None, sd=None):
        return [node.process(DT, sd or sensor(), visual_input=visual, pose_input=f) for f in frames]

    def reach_pending(self, node, visual=None, sd=None, n_side=10):
        """Runs the "sit down" sequence until the node emits LAND_PENDING; returns all outputs."""
        outs = []
        for f in land_sequence(tail=60, n_side=n_side):
            outs.append(node.process(DT, sd or sensor(), visual_input=visual, pose_input=f))
            if is_event(outs[-1], EVENT_PENDING):
                break
        self.assertTrue(is_event(outs[-1], EVENT_PENDING), outs[-5:])
        self.assertEqual(node.state, node.LAND_PENDING)
        return outs

    def enter_command_ready(self, node, sd=None):
        for _ in range(31):                                        # a legacy fist string >= 3 s -> COMMAND_READY
            node.process(DT, sd or sensor(), visual_input='left_fist')
        self.assertEqual(node.vision_processor.state, "COMMAND_READY")

    def test_hold_after_signal_lands_and_keeps_recording(self):
        node = MobileNode(target_altitude=5.0)
        pre = self.reach_pending(node)
        self.assertFalse(any(is_land_cmd(o) for o in pre), "landing before confirmation is not allowed")
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 5))
        land_idx = [i for i, o in enumerate(outs) if is_land_cmd(o)]
        self.assertEqual(land_idx, [CONFIRM_FRAMES - 1], outs)   # exactly one landing command, after 2 s of holding
        self.assertTrue(all(is_thrust(o, HOVER) for o in outs[:CONFIRM_FRAMES - 1]), "before confirmation: hovering")
        cmd = outs[land_idx[0]]
        self.assertEqual(cmd['reason'], 'sine_land')
        self.assertIs(cmd['keep_recording'], True)                 # video recording is not interrupted
        self.assertAlmostEqual(cmd['confidence'], 0.75)
        self.assertEqual(node.state, node.LANDING)
        for o in outs[land_idx[0] + 1:]:                           # descent: the same path as the fail-safe
            self.assertTrue(is_thrust(o, node.landing_thrust), o)
        self.assertLess(node.landing_thrust, HOVER)
        self.assertEqual([e['event'] for e in node.land_events], [EVENT_PENDING, EVENT_CONFIRMED])

    def test_touchdown_sets_landed_and_ignores_gestures(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        self.run_frames(node, [sideways()] * CONFIRM_FRAMES)
        self.assertEqual(node.state, node.LANDING)
        out = node.process(DT, sensor(z=0.0), pose_input=sideways())
        self.assertEqual(node.state, node.LANDED)
        self.assertTrue(is_thrust(out, 0.0))
        self.assertEqual(node.land_events[-1]['event'], EVENT_TOUCHDOWN)
        for _ in range(40):                                        # gestures and new signals after landing: nothing
            out = node.process(DT, sensor(z=0.0), visual_input='left_fist', pose_input=frontal())
        self.assertTrue(is_thrust(out, 0.0))
        self.assertEqual(node.state, node.LANDED)

    def test_cancel_before_descent_by_leaving_pose(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, [sideways()] * 5 + [frontal()] * 10)
        cancel_idx = [i for i, o in enumerate(outs) if is_event(o, EVENT_CANCELLED)]
        self.assertEqual(cancel_idx, [5 + GRACE_FRAMES], outs)
        self.assertEqual(outs[cancel_idx[0]]['reason'], CANCEL_POSE_LEFT)
        self.assertFalse(any(is_land_cmd(o) for o in outs))
        self.assertEqual(node.state, node.IDLE)                    # returned to where the signal came from
        self.assertFalse(node.land_confirm.pending)
        after = node.process(DT, sensor(), pose_input=frontal())
        self.assertEqual(after['type'], 'SET_THRUST')              # normal IDLE behavior, not a landing
        self.assertNotAlmostEqual(after['value'], node.landing_thrust)

    def test_cancel_by_walking(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, walking_frames(20, yaw_deg=90.0, step_m=0.02))
        events = [o for o in outs if is_event(o, EVENT_CANCELLED)]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['reason'], CANCEL_POSE_LEFT)
        self.assertFalse(any(is_land_cmd(o) for o in outs))

    def test_cancel_by_pose_lost(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, [None] * (GRACE_FRAMES + 3))
        events = [o for o in outs if is_event(o, EVENT_CANCELLED)]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['reason'], CANCEL_POSE_LOST)
        self.assertEqual(node.state, node.IDLE)

    def test_brief_pose_flicker_does_not_cancel(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        frames = [sideways()] * 4 + [None] * (GRACE_FRAMES - 1) + [squat_sideways()] * (CONFIRM_FRAMES + 2)
        outs = self.run_frames(node, frames)
        self.assertFalse(any(is_event(o, EVENT_CANCELLED) for o in outs))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(node.state, node.LANDING)

    def test_cancel_by_withdrawn_left_fist(self):
        # author's decision: the cancel gesture is a withdrawn left fist (showed the fist and lowered/unclenched it)
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, [sideways()] * 2, visual='left_fist')      # the fist is shown: still waiting
        self.assertTrue(all(is_thrust(o, HOVER) for o in outs), outs)
        self.assertTrue(node.land_confirm.pending)
        out = node.process(DT, sensor(), visual_input=None, pose_input=sideways())  # the fist is withdrawn -> immediate cancel
        self.assertTrue(is_event(out, EVENT_CANCELLED), out)
        self.assertEqual(out['reason'], CANCEL_LEFT_FIST_WITHDRAWN)
        self.assertEqual(node.state, node.IDLE)
        self.assertFalse(any(is_land_cmd(o) for o in outs))

    def test_cancel_by_withdrawn_fist_landmarks(self):
        # the same with 21 hand landmarks (the pose is not matched with the hand -> the fist is counted as "not verified")
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        node.process(DT, sensor(), visual_input=[fist(FIST_XY)], pose_input=sideways())
        self.assertTrue(node.land_confirm.pending)
        out = node.process(DT, sensor(), visual_input=[], pose_input=sideways())
        self.assertTrue(is_event(out, EVENT_CANCELLED), out)
        self.assertEqual(out['reason'], CANCEL_LEFT_FIST_WITHDRAWN)

    def test_fist_held_long_cancels_as_pose_lost(self):
        # the fist is shown and held: the frame is given to the hand, the pose is not confirmed -> cancel on pose loss (safeguard)
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, [sideways()] * (GRACE_FRAMES + 3), visual='left_fist')
        events = [o for o in outs if is_event(o, EVENT_CANCELLED)]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['reason'], CANCEL_POSE_LOST)
        self.assertFalse(any(is_land_cmd(o) for o in outs))

    def test_repeat_signal_after_cancel_lands(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        outs = self.run_frames(node, [frontal()] * (GRACE_FRAMES + 2))
        self.assertTrue(any(is_event(o, EVENT_CANCELLED) for o in outs))
        self.run_frames(node, [frontal()] * COOLDOWN_FRAMES)       # SineControl: the cooldown after the first signal
        self.reach_pending(node, n_side=25)                        # a repeated sequence: a new wait
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 2))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual([e['event'] for e in node.land_events],
                         [EVENT_PENDING, EVENT_CANCELLED, EVENT_PENDING, EVENT_CONFIRMED])

    def test_repeat_signal_during_landing_is_ignored(self):
        node = MobileNode(target_altitude=5.0)
        self.reach_pending(node)
        self.run_frames(node, [sideways()] * CONFIRM_FRAMES)
        self.assertEqual(node.state, node.LANDING)
        n_events = len(node.land_events)
        frames = [sideways()] * COOLDOWN_FRAMES + land_sequence(tail=40)
        outs = self.run_frames(node, frames)
        self.assertTrue(all(is_thrust(o, node.landing_thrust) for o in outs), "descent continues unchanged")
        self.assertEqual(len(node.land_events), n_events)          # neither a new wait nor a second command
        self.assertEqual(node.state, node.LANDING)

    def test_signal_during_rocket_interrupts_and_cancel_does_not_resume(self):
        node = MobileNode(target_altitude=5.0)
        self.enter_command_ready(node)
        node.process(DT, sensor(), visual_input='right_hand_vertical')
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'ROCKET'))
        self.assertTrue(is_thrust(node.process(DT, sensor()), 25.0))
        self.reach_pending(node)
        self.assertIsNone(node.current_action)                     # ROCKET is interrupted
        outs = self.run_frames(node, [sideways()] * 5)
        self.assertTrue(all(is_thrust(o, HOVER) for o in outs), "while waiting: hovering, not ROCKET")
        outs = self.run_frames(node, [frontal()] * (GRACE_FRAMES + 2))
        self.assertTrue(any(is_event(o, EVENT_CANCELLED) for o in outs))
        self.assertEqual(node.state, node.COMMAND_MODE)            # waiting for a new command, ROCKET not resumed
        self.assertIsNone(node.current_action)
        out = node.process(DT, sensor(), pose_input=frontal())
        self.assertFalse(is_thrust(out, 25.0))

    def test_signal_during_rocket_confirmed_lands(self):
        node = MobileNode(target_altitude=5.0)
        self.enter_command_ready(node)
        node.process(DT, sensor(), visual_input='right_hand_vertical')
        self.reach_pending(node)
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 2))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(node.state, node.LANDING)

    def test_signal_during_follow(self):
        # the author's observation: in FOLLOW the drone does not read the palm and keeps its distance; the "sit down" signal must work
        node = MobileNode(target_altitude=5.0)
        self.enter_command_ready(node)
        node.process(DT, sensor(), visual_input='right_hand_grasp_wrist')
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'FOLLOW'))
        self.reach_pending(node)                                   # the palm is not visible: only the pose
        self.assertIsNone(node.current_action)
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 2))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(node.state, node.LANDING)

    def test_signal_during_orbit(self):
        node = MobileNode(target_altitude=5.0)
        self.enter_command_ready(node)
        node.process(DT, sensor(), visual_input='right_hand_circle')
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'ORBIT'))
        self.assertEqual(node.process(DT, sensor()), {'type': 'SET_ACTION', 'action': 'ORBIT'})
        self.reach_pending(node)
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 2))
        self.assertFalse(any(o and o.get('action') == 'ORBIT' for o in outs), "ORBIT is interrupted during the wait")
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(node.state, node.LANDING)

    def test_failsafe_land_shares_command_path(self):
        fpv = load_profile("fpv_f405")
        node = MobileNode(target_altitude=5.0, profile=fpv)
        self.enter_command_ready(node, sd=sensor(percent=80))
        node.process(DT, sensor(percent=80), visual_input='right_hand_vertical')
        cmd = node.process(DT, sensor(percent=10))
        self.assertTrue(is_land_cmd(cmd))
        self.assertIs(cmd['keep_recording'], True)                 # an emergency landing does not interrupt recording either
        self.assertEqual(node.state, node.FAILSAFE_LAND)

    def test_land_signal_allowed_at_low_battery(self):
        # landing is not a "dangerous mode": at LOW / without telemetry the fail-safe does not block it
        fpv = load_profile("fpv_f405")
        node = MobileNode(target_altitude=5.0, profile=fpv)
        sd = sensor(percent=20)
        self.reach_pending(node, sd=sd)
        outs = self.run_frames(node, [sideways()] * (CONFIRM_FRAMES + 2), sd=sd)
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(node.failsafe_events, [])

    def test_critical_battery_during_pending_takes_over(self):
        fpv = load_profile("fpv_f405")
        node = MobileNode(target_altitude=5.0, profile=fpv)
        self.reach_pending(node, sd=sensor(percent=80))
        cmd = node.process(DT, sensor(percent=10), pose_input=sideways())
        self.assertTrue(is_land_cmd(cmd))
        self.assertNotEqual(cmd['reason'], 'sine_land')
        self.assertEqual(node.state, node.FAILSAFE_LAND)
        self.assertFalse(node.land_confirm.pending)

    def test_without_pose_behaviour_unchanged(self):
        node = MobileNode(target_altitude=5.0)
        out = node.process(DT, sensor())
        self.assertEqual(out, {'type': 'SET_THRUST', 'value': 10.0})
        self.assertEqual((node.state, node.land_events), (node.IDLE, []))


# =============================================================== MobileAppManager
class TestMobileAppManagerLanding(unittest.TestCase):
    def setUp(self):
        self.app = MobileAppManager(target_altitude=5.0)
        self.app.start()

    def run_frames(self, frames, visual=None):
        return [self.app.process(DT, sensor(), visual_input=visual, pose_input=f) for f in frames]

    def reach_pending(self, n_side=10):
        outs = []
        for f in land_sequence(tail=60, n_side=n_side):
            outs.append(self.app.process(DT, sensor(), pose_input=f))
            if is_event(outs[-1], EVENT_PENDING):
                break
        self.assertTrue(is_event(outs[-1], EVENT_PENDING), outs[-5:])
        self.assertEqual(self.app.current_state, "LAND_PENDING")
        return outs

    def enter_command_mode(self):
        for _ in range(31):
            self.app.process(DT, sensor(), visual_input='left_fist')
        self.assertEqual(self.app.current_state, "COMMAND_MODE")

    def test_hold_after_signal_lands_once_and_keeps_recording(self):
        pre = self.reach_pending()
        self.assertFalse(any(is_land_cmd(o) for o in pre))
        outs = self.run_frames([sideways()] * (CONFIRM_FRAMES + 10))
        land_idx = [i for i, o in enumerate(outs) if is_land_cmd(o)]
        self.assertEqual(land_idx, [CONFIRM_FRAMES - 1], outs)
        self.assertTrue(all(o is None for o in outs[:CONFIRM_FRAMES - 1]), "the phone does not control thrust: wait silently")
        self.assertIs(outs[land_idx[0]]['keep_recording'], True)
        self.assertEqual(outs[land_idx[0]]['reason'], 'sine_land')
        self.assertEqual(self.app.current_state, "LANDING")
        self.assertTrue(all(o is None for o in outs[land_idx[0] + 1:]))
        for _ in range(35):                                        # gestures after descent starts are ignored
            self.assertIsNone(self.app.process(DT, sensor(), visual_input='left_fist', pose_input=frontal()))
        self.assertEqual(self.app.current_state, "LANDING")

    def test_cancel_before_descent(self):
        self.reach_pending()
        outs = self.run_frames([sideways()] * 3 + [frontal()] * (GRACE_FRAMES + 3))
        events = [o for o in outs if is_event(o, EVENT_CANCELLED)]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['reason'], CANCEL_POSE_LEFT)
        self.assertFalse(any(is_land_cmd(o) for o in outs))
        self.assertEqual(self.app.current_state, "IDLE")

    def test_cancel_by_withdrawn_left_fist(self):
        self.reach_pending()
        self.assertIsNone(self.app.process(DT, sensor(), visual_input='left_fist', pose_input=sideways()))
        self.assertTrue(self.app.land_confirm.pending)
        out = self.app.process(DT, sensor(), visual_input=None, pose_input=sideways())
        self.assertTrue(is_event(out, EVENT_CANCELLED), out)
        self.assertEqual(out['reason'], CANCEL_LEFT_FIST_WITHDRAWN)
        self.assertEqual(self.app.current_state, "IDLE")

    def test_signal_during_follow(self):
        self.enter_command_mode()
        self.app.process(DT, sensor(), visual_input='right_hand_grasp_wrist')
        self.assertEqual((self.app.current_state, self.app.current_action), ("ACTION_MODE", "FOLLOW"))
        self.reach_pending()
        outs = self.run_frames([sideways()] * (CONFIRM_FRAMES + 2))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)
        self.assertEqual(self.app.current_state, "LANDING")

    def test_signal_during_rocket(self):
        self.enter_command_mode()
        self.app.process(DT, sensor(), visual_input='right_hand_vertical')
        self.assertEqual((self.app.current_state, self.app.current_action), ("ACTION_MODE", "ROCKET"))
        self.assertEqual(self.app.process(DT, sensor()), {"type": "SET_THRUST", "value": 25.0})
        self.reach_pending()
        self.assertIsNone(self.app.current_action)
        outs = self.run_frames([sideways()] * 5)
        self.assertTrue(all(o is None for o in outs), "ROCKET is interrupted: the 25 N thrust no longer applies")
        outs = self.run_frames([frontal()] * (GRACE_FRAMES + 2))
        self.assertTrue(any(is_event(o, EVENT_CANCELLED) for o in outs))
        self.assertEqual(self.app.current_state, "COMMAND_MODE")
        self.assertIsNone(self.app.current_action)

    def test_repeat_signal_during_landing_ignored(self):
        self.reach_pending()
        self.run_frames([sideways()] * CONFIRM_FRAMES)
        self.assertEqual(self.app.current_state, "LANDING")
        n_events = len(self.app.land_events)
        outs = self.run_frames([sideways()] * COOLDOWN_FRAMES + land_sequence(tail=40))
        self.assertTrue(all(o is None for o in outs))
        self.assertEqual(len(self.app.land_events), n_events)

    def test_repeat_signal_after_cancel(self):
        self.reach_pending()
        self.run_frames([frontal()] * (GRACE_FRAMES + 2 + COOLDOWN_FRAMES))
        self.assertEqual(self.app.current_state, "IDLE")
        self.reach_pending(n_side=25)
        outs = self.run_frames([sideways()] * (CONFIRM_FRAMES + 2))
        self.assertEqual(sum(1 for o in outs if is_land_cmd(o)), 1)

    def test_not_running_is_silent(self):
        self.app.stop()
        self.assertTrue(all(o is None for o in self.run_frames(land_sequence(tail=60))))


# ======================================= command mode: a withdrawn fist without a right-hand signal = cancel
class TestCommandModeCancel(unittest.TestCase):
    """Author's decision: after the 3 s fist there is no right-hand signal and the fist is withdrawn -> command mode is cancelled."""

    def enter(self, proc):
        for _ in range(31):
            proc.process(DT, sensor(), visual_input='left_fist')
        self.assertEqual(proc.state, "COMMAND_READY")

    def test_fist_withdrawn_cancels_command_ready(self):
        proc = VisionProcessor(0.7)
        self.enter(proc)
        outs = [proc.process(DT, sensor()) for _ in range(FIST_RELEASE_FRAMES + 2)]
        events = [o for o in outs if o]
        self.assertEqual(len(events), 1, outs)
        self.assertEqual(events[0]['intent_name'], 'COMMAND_MODE_CANCELLED')
        self.assertEqual(events[0]['reason'], 'left_fist_withdrawn')
        self.assertEqual(outs.index(events[0]), FIST_RELEASE_FRAMES)   # right after the 1.0 s tolerance
        self.assertEqual(proc.state, "IDLE")
        self.assertIsNone(proc.process(DT, sensor(), visual_input='right_hand_vertical'))  # a command without the mode: nothing

    def test_short_gap_before_command_still_executes(self):
        proc = VisionProcessor(0.7)
        self.enter(proc)
        for _ in range(FIST_RELEASE_FRAMES - 2):                   # 0.8 s without a fist: within the tolerance
            self.assertIsNone(proc.process(DT, sensor()))
        out = proc.process(DT, sensor(), visual_input='right_hand_vertical')
        self.assertEqual(out['intent_name'], 'EXECUTE_ROCKET')

    def test_fist_kept_keeps_command_ready(self):
        proc = VisionProcessor(0.7)
        self.enter(proc)
        outs = [proc.process(DT, sensor(), visual_input='left_fist') for _ in range(50)]
        # a legacy fist string mixes in the target -> the old INTENT_ACTIVATE_TRACKING is possible, but not a cancel
        self.assertFalse(any(o and o.get('intent_name') == 'COMMAND_MODE_CANCELLED' for o in outs))
        self.assertEqual(proc.state, "COMMAND_READY")

    def test_app_leaves_command_mode(self):
        app = MobileAppManager(target_altitude=5.0)
        app.start()
        for _ in range(31):
            app.process(DT, sensor(), visual_input='left_fist')
        self.assertEqual(app.current_state, "COMMAND_MODE")
        for _ in range(FIST_RELEASE_FRAMES + 2):
            app.process(DT, sensor())
        self.assertEqual(app.current_state, "IDLE")
        self.assertEqual(app.process(DT, sensor(), visual_input='right_hand_vertical'), None)
        self.assertNotEqual(app.current_state, "ACTION_MODE")

    def test_node_leaves_command_mode(self):
        node = MobileNode(target_altitude=5.0)
        for _ in range(31):
            node.process(DT, sensor(), visual_input='left_fist')
        node.state = node.COMMAND_MODE                             # as after an interrupted mode
        for _ in range(FIST_RELEASE_FRAMES + 2):
            node.process(DT, sensor())
        self.assertEqual(node.state, node.IDLE)


if __name__ == "__main__":
    unittest.main()
