import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
import numpy as np
from simulator.drone import Drone as DroneSimulator
from vision_engine.processor import VisionProcessor

# Current VisionProcessor API: the target in the frame is passed as a list of detections.
TARGET_IN_FRAME = [{"label": "target_drone", "confidence": 0.9}]


def run_full_loop_test(duration: float, dt: float):
    print(f"Starting Full Loop Integration Test for {duration} seconds (dt={dt})...\n")

    sim = DroneSimulator(dt=dt)
    processor = VisionProcessor(confidence_threshold=0.7)

    total_steps = int(duration / dt)
    current_command = None
    state_log = {}

    print(f"{'Time':<8} | {'State':<12} | {'Cmd/Confidence':<30} | {'Noise':<6}")
    print("-" * 65)

    for step in range(total_steps):
        current_time = round(step * dt, 3)
        detections = None
        sensor_noise = 0.05  # base noise of the simulator sensors

        # SCENARIO DEFINITION:
        # 0-5s:   IDLE (no target).
        # 5-10s:  target in the frame (expect -> ACTIVE_MODE).
        # 10-15s: fast flight = high sensor noise + the target is still in the frame.
        # 15-20s: no target (expect -> IDLE).
        # 20-25s: ONLY high noise, no target -> false-positive check.
        if 5.0 <= current_time < 10.0:
            detections = TARGET_IN_FRAME
        elif 10.0 <= current_time < 15.0:
            detections = TARGET_IN_FRAME
            sensor_noise = 0.5
        elif 20.0 <= current_time < 25.0:
            sensor_noise = 0.5

        # 1. Get sensor data (noise is set via the simulator API)
        sensor_data = sim.get_sensor_data(noise_level=sensor_noise)

        # 2. Process Vision
        decision = processor.process(dt, sensor_data, detections)

        # 3. Command Management
        if decision:
            current_command = decision
        elif processor.state == "IDLE":
            current_command = None

        # 4. Update Simulation (VisionProcessor intents are not interpreted by the physics)
        sim.update(dt)
        state_log[current_time] = processor.state

        cmd_info = str(current_command)[:30] if current_command else "None"
        print(f"{current_time:4.1f}s | {processor.state:12} | {cmd_info:<30} | {sensor_data['noise_level']:.2f}")

    # Scenario checks
    assert state_log[4.0] == "IDLE", state_log[4.0]
    tracking_phase = [state_log[round(t, 3)] for t in np.arange(5.0, 15.0, dt)]
    assert "ACTIVE_MODE" in tracking_phase, f"the target in the frame did not lead to ACTIVE_MODE: {tracking_phase}"
    assert state_log[19.0] == "IDLE", state_log[19.0]
    noise_only_phase = [state_log[round(t, 3)] for t in np.arange(20.0, 25.0, dt)]
    assert all(s == "IDLE" for s in noise_only_phase), f"false trigger on noise without a target: {noise_only_phase}"
    assert not sim.is_crashed

    print("\n--- Test Completed ---")


if __name__ == "__main__":
    run_full_loop_test(duration=25.0, dt=1.0)
