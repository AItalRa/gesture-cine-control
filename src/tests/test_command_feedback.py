"""COMMAND_READY feedback and the early-command buffer (06.11.2026, clip DJI_20261105095429_0001_D).

On the clip the author started the right-hand command ~2.5 s after raising the fist, before the 3 s window closed
(DRONY at 23.46 s, COMMAND at 23.88 s), and the production FSM ignored it. Two changes are tested here:
  * entering command mode carries a FEEDBACK command for the drone (LED blink, no motion): the processor intent,
    the protocol frame (CMD_FEEDBACK + FeedbackPayload), the transmitter, the simulated receiver and MobileNode;
  * a right-hand command recognized <= VisionProcessor.EARLY_COMMAND_BUFFER_SECONDS before COMMAND_READY
    (with the fist held) is executed on the frame after COMMAND_MODE_ENTERED.
Synthetic data, numpy only.
"""
import unittest

import numpy as np

from communication_real_world.addressing import Address
from communication_real_world.payloads import FeedbackPayload
from communication_real_world.protocol import DroneCommandPacket
from drone_firmware.receiver import DroneFirmwareReceiver
from hardware_interface.mobile_transmitter import MobileTransmitter
from simulator.mobile_node import MobileNode
from vision_engine.gesture_detector import Gesture
from vision_engine.processor import VisionProcessor, feedback_command
from tests.synthetic_hands import fist, flat_palm

SD = {"noise_level": 0.02}
FIST_XY = (0.62, 0.12)
DT = 0.1


def scripted(proc, gestures_by_frame, fist_frames=None):
    """Replaces the hand recognition of ``proc`` with a script: frame i -> gesture (default NONE), fist held on
    the frames of ``fist_frames`` (default: always). Isolates the FSM from the detector."""
    frame = {"i": 0}

    def left_fist_state(visual_input, pose_input=None):
        held = fist_frames is None or frame["i"] in fist_frames
        return held, (True if held else None)

    def command_gesture(visual_input, pose_input=None):
        return gestures_by_frame.get(frame["i"], Gesture.NONE)

    proc._left_fist_state = left_fist_state
    proc._get_command_gesture = command_gesture

    def step():
        res = proc.process(DT, SD, visual_input=[])
        frame["i"] += 1
        return res
    return step


def run_steps(step, n):
    return [step() for _ in range(n)]


def intents(results):
    return [(i, r["intent_name"]) for i, r in enumerate(results) if r]


class TestCommandReadyFeedback(unittest.TestCase):
    def test_command_mode_entered_carries_feedback(self):
        proc = VisionProcessor()
        results = [proc.process(DT, SD, visual_input="left_fist") for _ in range(32)]
        entered = [r for r in results if r and r["intent_name"] == "COMMAND_MODE_ENTERED"]
        self.assertEqual(len(entered), 1)
        fb = entered[0]["feedback"]
        self.assertEqual(fb, feedback_command())
        self.assertEqual((fb["type"], fb["event"], fb["pattern"]), ("FEEDBACK", "COMMAND_READY", "LED_BLINK"))

    def test_payload_roundtrip_and_from_command(self):
        p = FeedbackPayload.from_command(feedback_command(count=3, duration_s=0.25))
        self.assertEqual((p.event, p.pattern, p.count, p.duration_10ms),
                         (FeedbackPayload.EVENT_COMMAND_READY, FeedbackPayload.PATTERN_LED_BLINK, 3, 25))
        q = FeedbackPayload.unpack(p.pack())
        self.assertEqual((q.event, q.pattern, q.count, q.duration_10ms), (1, 1, 3, 25))
        self.assertAlmostEqual(q.duration_s, 0.25)
        self.assertEqual(len(p.pack()), FeedbackPayload.SIZE)
        self.assertIsNone(FeedbackPayload.unpack(b"\x01\x01"))
        # the duration is clamped to one byte, unknown numeric codes are kept
        long = FeedbackPayload.from_command({"event": 7, "pattern": 9, "count": 1, "duration_s": 9.0})
        self.assertEqual((long.event, long.pattern, long.duration_10ms), (7, 9, 255))

    def test_transmitter_frame_v1_and_v2(self):
        for tx in (MobileTransmitter(DroneCommandPacket),
                   MobileTransmitter(DroneCommandPacket, src=Address(1, 1), dst=Address(3, 1))):
            frame = tx.pack_feedback(feedback_command())
            pkt = DroneCommandPacket.unpack(frame)
            self.assertIsNotNone(pkt)
            self.assertEqual(pkt.cmd_type, DroneCommandPacket.CMD_FEEDBACK)
            payload = FeedbackPayload.unpack(pkt.payload)
            self.assertEqual(payload.event, FeedbackPayload.EVENT_COMMAND_READY)
        self.assertNotIn(DroneCommandPacket.CMD_FEEDBACK,
                         (DroneCommandPacket.CMD_SET_THRUST, DroneCommandPacket.CMD_SET_ACTION,
                          DroneCommandPacket.CMD_MODE_CHANGE, DroneCommandPacket.CMD_BATTERY_STATUS))

    def test_receiver_records_feedback_without_motion(self):
        class FakeDrone:
            thrust = 4.9
            action_context = None
        drone = FakeDrone()
        rx = DroneFirmwareReceiver(drone)
        rx.receive_packet(feedback_command())
        rx.process_commands(0.02)
        self.assertEqual(rx.feedback, [feedback_command()])
        self.assertEqual((drone.thrust, drone.action_context), (4.9, None))

    def test_mobile_node_forwards_feedback(self):
        node = MobileNode()
        sensor = {"pos": np.array([0.0, 0.0, 5.0]), "noise_level": 0.02}
        cmds = [node.process(DT, sensor, visual_input="left_fist") for _ in range(32)]
        feedback = [c for c in cmds if c and c.get("type") == "FEEDBACK"]
        self.assertEqual(len(feedback), 1)
        self.assertEqual(feedback[0]["event"], "COMMAND_READY")
        self.assertEqual(node.feedback_events, feedback)


class TestEarlyCommandBuffer(unittest.TestCase):
    def test_command_just_before_ready_is_executed_after_it(self):
        proc = VisionProcessor()
        # frame 0 starts the count (IDLE -> PRE_COMMAND), it reaches 3.0 s on frame 30; DRONY recognized on frame 25
        # (0.5 s before)
        results = run_steps(scripted(proc, {25: Gesture.DRONY}), 32)
        self.assertEqual(intents(results), [(30, "COMMAND_MODE_ENTERED"), (31, "EXECUTE_DRONY")])
        self.assertTrue(results[31]["buffered"])
        self.assertAlmostEqual(results[31]["early_by_s"], 0.5, delta=0.051)
        self.assertEqual(proc.state, "IDLE")

    def test_command_too_early_is_ignored(self):
        proc = VisionProcessor()
        results = run_steps(scripted(proc, {19: Gesture.DRONY}), 40)    # 1.1 s before readiness
        self.assertEqual(intents(results), [(30, "COMMAND_MODE_ENTERED")])
        self.assertEqual(proc.state, "COMMAND_READY")

    def test_buffer_needs_the_fist_held_until_ready(self):
        proc = VisionProcessor()
        held = set(range(0, 26)) | set(range(30, 80))       # the fist drops for 0.4 s after the gesture -> IDLE
        results = run_steps(scripted(proc, {24: Gesture.ROCKET}, fist_frames=held), 80)
        names = [n for _, n in intents(results)]
        self.assertNotIn("EXECUTE_ROCKET", names)
        self.assertIn("COMMAND_MODE_ENTERED", names)           # the new count still works

    def test_buffer_can_be_disabled(self):
        proc = VisionProcessor()
        proc.EARLY_COMMAND_BUFFER_SECONDS = 0.0
        results = run_steps(scripted(proc, {25: Gesture.DRONY}), 35)
        self.assertEqual(intents(results), [(30, "COMMAND_MODE_ENTERED")])

    def test_fresh_command_after_ready_wins(self):
        proc = VisionProcessor()
        results = run_steps(scripted(proc, {25: Gesture.DRONY, 31: Gesture.ORBIT}), 35)
        self.assertEqual(intents(results), [(30, "COMMAND_MODE_ENTERED"), (31, "EXECUTE_ORBIT")])
        self.assertNotIn("buffered", results[31])

    def test_buffer_does_not_leak_into_the_next_count(self):
        proc = VisionProcessor()
        held = set(range(0, 26)) | set(range(40, 80))
        results = run_steps(scripted(proc, {24: Gesture.DRONY}, fist_frames=held), 80)
        self.assertEqual([n for _, n in intents(results)], ["COMMAND_MODE_ENTERED"])

    def test_real_detector_sweep_before_ready(self):
        # synthetic hands through the real GestureDetector: the fist alone for 18 frames, then a 20-frame diagonal
        # flat-palm sweep toward the fist; DRONY fires on its 9th frame (frame 26, count 2.6 s), 0.4 s before
        # COMMAND_READY (frame 30)
        proc = VisionProcessor()
        hl = fist(FIST_XY)
        start, end = np.array((0.90, 0.40)), np.array((0.72, 0.22))
        frames = [[hl]] * 18
        for t in np.linspace(0.0, 1.0, 20):
            frames.append([hl, flat_palm(tuple(start + t * (end - start)), end - start)])
        frames += [[hl]] * 10
        results = [proc.process(DT, SD, visual_input=f) for f in frames]
        names = [r["intent_name"] for r in results if r]
        self.assertIn("COMMAND_MODE_ENTERED", names)
        self.assertIn("EXECUTE_DRONY", names)
        self.assertLess(names.index("COMMAND_MODE_ENTERED"), names.index("EXECUTE_DRONY"))
        drony = next(r for r in results if r and r["intent_name"] == "EXECUTE_DRONY")
        self.assertTrue(drony["buffered"])
        self.assertAlmostEqual(drony["early_by_s"], 0.4, delta=0.051)
        # without the buffer the same sweep is lost (the behavior of main before 06.11.2026)
        proc = VisionProcessor()
        proc.EARLY_COMMAND_BUFFER_SECONDS = 0.0
        names = [r["intent_name"] for r in (proc.process(DT, SD, visual_input=f) for f in frames) if r]
        self.assertNotIn("EXECUTE_DRONY", names)


if __name__ == "__main__":
    unittest.main()
