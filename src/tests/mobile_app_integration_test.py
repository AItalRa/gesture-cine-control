import numpy as np
from mobile_app.core.app_manager import MobileAppManager

DT = 0.5  # step of a camera stream "frame", s


def mock_camera_stream():
    """Camera stream imitation: a frame + the gesture recognition result (legacy strings).

    The fist is held for 7 frames x 0.5 s = 3.5 s (the FSM threshold is 3 s), then the ROCKET
    command. 'right_hand_circle' will not become a command without a new fist hold.
    """
    gestures = ([None, None] + ["left_fist"] * 7 +
                ["right_hand_vertical", None, None, "right_hand_circle", None])
    for g in gestures:
        yield {"frame": np.zeros((480, 640, 3)), "gesture": g}


def test_mobile_app():
    print("--- Testing Mobile App Integration ---")

    app = MobileAppManager(target_altitude=5.0)
    assert app.process(DT, {"noise_level": 0.02}) is None  # the app is silent until start()
    app.start()

    sensor_data = {"pos": np.array([0.0, 0.0, 1.5]), "noise_level": 0.02}
    states, commands = [], []
    for i, frame in enumerate(mock_camera_stream()):
        cmd = app.process(DT, sensor_data, visual_input=frame["gesture"])
        states.append(app.current_state)
        commands.append(cmd)
        print(f"frame {i:02d} | gesture={str(frame['gesture']):>20} | state={app.current_state:>12} | cmd={cmd}")

    app.stop()
    assert app.process(DT, sensor_data) is None  # no commands after stop()

    assert "PRE_COMMAND" in states, states
    assert "COMMAND_MODE" in states, states
    assert app.current_state == "ACTION_MODE", app.current_state
    assert app.current_action == "ROCKET", app.current_action
    assert {"type": "SET_THRUST", "value": 25.0} in commands, commands
    print("Test Finished: PASSED")


if __name__ == "__main__":
    test_mobile_app()
