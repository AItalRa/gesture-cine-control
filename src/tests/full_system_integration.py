import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from collections import Counter
import numpy as np
from simulator.drone import Drone
from simulator.environment import Environment
from simulator.sensors import SensorSuite
from simulator.network import NetworkSimulator
from simulator.mobile_node import MobileNode


def gesture_at(t: float, dt: float):
    """Gesture scenario (legacy VisionProcessor strings).

    The fist must be HELD for ≥ 3 s (FSM: PRE_COMMAND -> COMMAND_READY), so
    'left_fist' is fed on every frame from 2.0 to 5.5 s, then a single
    ROCKET command gesture at 6.0 s. After the command is executed the FSM returns
    to IDLE, so the single 'right_hand_circle' (9.0 s) and
    'right_hand_grasp_wrist' (12.0 s) without a new fist hold do not become
    commands — they are kept as a check that nothing breaks.
    """
    if 2.0 <= t < 5.55:
        return "left_fist"
    for t_cmd, g in ((6.0, "right_hand_vertical"),
                     (9.0, "right_hand_circle"),
                     (12.0, "right_hand_grasp_wrist")):
        if abs(t - t_cmd) < dt / 2:
            return g
    return None


def test_full_system():
    print("=== STARTING FULL SYSTEM INTEGRATION TEST ===")
    print("Scenario: Drone -> Sensor -> Network -> Mobile Node -> Network -> Drone")
    print("==============================================")

    drone = Drone()
    env = Environment()
    sensors = SensorSuite()
    mobile_node = MobileNode(target_altitude=3.0)

    uplink = NetworkSimulator(latency_ms=30, jitter_ms=10, packet_loss_rate=0.02)
    downlink = NetworkSimulator(latency_ms=30, jitter_ms=10, packet_loss_rate=0.02)

    dt = 0.1
    total_time = 15.0
    received = Counter()
    node_states = []
    last_telemetry = {'pos': drone.pos.copy()}

    print(f"{'Time':>6} | {'Drone Z':>10} | {'Node State':>12} | {'Gesture':>12} | {'Drone Action'}")
    print("-" * 70)

    for i in range(int(total_time / dt)):
        current_time = round((i + 1) * dt, 3)

        # 1. Drone Physics
        drone.update(dt)

        # 2. Sensors -> uplink (telemetry goes through the network with delay/losses)
        uplink.send({'pos': drone.pos.copy()}, current_time)
        for packet in uplink.receive(current_time):
            last_telemetry = packet

        # 3. Mobile Node
        gesture = gesture_at(current_time, dt)
        cmd = mobile_node.process(dt, last_telemetry, visual_input=gesture)
        node_states.append(mobile_node.get_status())
        if cmd:
            downlink.send(cmd, current_time)

        # 4. Drone Execution: NetworkSimulator.receive() returns the packets that arrived
        drone_action = "HOVER"
        for c in downlink.receive(current_time):
            received[c['type']] += 1
            if c['type'] == 'SET_THRUST':
                drone.thrust = c['value']
                drone_action = f"THRUST {c['value']:.1f}"
            elif c['type'] == 'SET_ACTION':
                drone_action = c['action']
                if c['action'] == "ORBIT":
                    drone.pos[0] += 0.05

        if i % 10 == 0:
            print(f"{current_time:>5.1f}s | {drone.pos[2]:>10.2f} | {mobile_node.get_status():>12} | "
                  f"{str(gesture):>12} | {drone_action}")

    print("-" * 70)
    print(f"Packets received by type: {dict(received)}; node states: {sorted(set(node_states))}; "
          f"drone.is_crashed={drone.is_crashed}")

    # Checks: the chain ran without exceptions, the FSM reached command execution
    assert received['SET_THRUST'] > 0, "no command reached the drone"
    assert mobile_node.get_status() == "ACTION_MODE", mobile_node.get_status()
    assert mobile_node.current_action == "ROCKET", mobile_node.current_action
    print("=== FULL SYSTEM INTEGRATION TEST PASSED ===")


if __name__ == "__main__":
    test_full_system()
