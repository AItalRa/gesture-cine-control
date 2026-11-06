import numpy as np
import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from vision_engine.processor import VisionProcessor, feedback_command
from vision_engine.gesture_detector import Gesture


def test_vision():
    """FSM logic of VisionProcessor on legacy string gestures.

    Current contract (vision_engine/processor.py):
      IDLE --left_fist--> PRE_COMMAND --(fist >= 3 s)--> COMMAND_READY
      COMMAND_READY --command gesture--> {'intent_name': 'EXECUTE_<GESTURE>'} and back to IDLE.
    """
    print("--- Testing Vision Logic ---")
    vp = VisionProcessor()  # default confidence threshold (0.7)
    assert vp.confidence_threshold == VisionProcessor.DEFAULT_CONFIDENCE_THRESHOLD
    dt = 0.1
    sensor_data = {"noise_level": 0.02}

    # 1. IDLE -> PRE_COMMAND on a left fist
    res = vp.process(dt, sensor_data, visual_input="left_fist")
    assert res is None, res
    assert vp.state == "PRE_COMMAND", vp.state
    print("Test 1 (Idle -> PreCommand): PASSED")

    # 2. The fist is held ~3 s -> COMMAND_READY, the COMMAND_MODE_ENTERED event
    res = None
    for _ in range(40):
        res = vp.process(dt, sensor_data, visual_input="left_fist")
        if res is not None:
            break
    assert vp.state == "COMMAND_READY", vp.state
    # a legacy string carries no body pose, so the arm raise is marked as unverified
    # since 06.11.2026 entering command mode also carries the COMMAND_READY indication for the drone (LED blink)
    assert res == {"intent_name": "COMMAND_MODE_ENTERED", "gesture": Gesture.COMMAND_MODE,
                   "arm_raised_verified": False, "feedback": feedback_command()}, res
    print("Test 2 (PreCommand -> CommandReady after 3s): PASSED")

    # 3. A command gesture -> EXECUTE_ROCKET, the FSM returns to IDLE
    res = vp.process(dt, sensor_data, visual_input="right_hand_vertical")
    assert isinstance(res, dict) and res["intent_name"] == "EXECUTE_ROCKET", res
    assert res["gesture"] == Gesture.ROCKET, res
    assert vp.state == "IDLE", vp.state
    print("Test 3 (CommandReady -> EXECUTE_ROCKET -> Idle): PASSED")

    # 4. The fist is released before 3 s -> back to IDLE without a command
    vp.reset()
    vp.process(dt, sensor_data, visual_input="left_fist")
    res = vp.process(dt, sensor_data, visual_input=None)
    assert res is None and vp.state == "IDLE", (res, vp.state)
    print("Test 4 (PreCommand -> Idle when fist released): PASSED")

    # 5. An unknown string gives neither a command nor a state change
    res = vp.process(dt, sensor_data, visual_input="unknown_gesture")
    assert res is None and vp.state == "IDLE", (res, vp.state)
    print("Test 5 (unknown gesture ignored): PASSED")


if __name__ == "__main__":
    test_vision()
