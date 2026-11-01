import numpy as np
import time
from simulator.drone import Drone
from simulator.environment import Environment
from simulator.sensors import SensorSuite
from simulator.network import NetworkSimulator
from simulator.mobile_node import MobileNode
from drone_firmware.receiver import DroneFirmwareReceiver

def run_full_system_test():
    print("--- Starting Full System Integration Test ---")
    
    # 1. Components Initialization
    drone = Drone()
    env = Environment()
    sensors = SensorSuite()
    
    # Mobile Node (Smart Phone)
    mobile_node = MobileNode(target_altitude=2.0)
    
    # Networking (Simulation of UDP/Wi-Fi)
    uplink = NetworkSimulator(latency_ms=30, jitter_ms=10, packet_loss_rate=0.01)
    downlink = NetworkSimulator(latency_ms=30, jitter_ms=10, packet_loss_rate=0.01)
    
    # Drone Receiver (Simulating Embedded Firmware)
    drone_receiver = DroneFirmwareReceiver(drone)
    
    # 2. Simulation Parameters
    dt = 0.02
    total_time = 15.0
    current_time = 0.0
    
    # Target for the node
    target_pos = np.array([0.0, 0.0, 2.0])
    
    # User Gesture Simulation Schedule
    gestures = {
        2.0: "left_fist",            # Enter Command Mode
        6.0: "right_hand_vertical",  # Rocket!
        9.0: "right_hand_circle",    # Orbit
        12.0: "right_hand_grasp_wrist" # Files
    }

    print(f"{'Time':>6} | {'Drone Z':>10} | {'Node State':>12} | {'Gesture':>12} | {'Drone Action'}")
    print("-" * 75)

    # 3. The Main Loop
    while current_time < total_time:
        # --- STEP A: DRONE PHYSICS & SENSING ---
        drone.update(dt)
        state = drone.get_state()
        
        # Generate noisy sensor data
        sensor_data = {
            'pos': state['pos'] + np.random.normal(0, 0.01, 3),
            'angles': state['angles'] + np.random.normal(0, 0.005, 3),
            'vel': state['vel'],
            'ang_vel': state['ang_vel']
        }
        
        # Send sensor data to Mobile Node (Uplink)
        uplink.send({'timestamp': current_time, 'data': sensor_data}, current_time)
        
        # --- STEP B: MOBILE NODE (Vision & Intelligence) ---
        # Check if a gesture is triggered from user input
        current_user_gesture = None
        for t, g in gestures.items():
            if abs(current_time - t) < dt/2:
                current_user_gesture = g
                break
        
        # Process visual frame (simulated)
        command = mobile_node.process(dt, sensor_data, visual_input=current_user_gesture)
        
        # If a command is generated (e.g. SET_ACTION), send it to Drone (Downlink)
        if command:
            downlink.send(command, current_time)
            
        # --- STEP C: DRONE-SIDE EXECUTION (Firmware) ---
        # 1. Receive commands from network
        incoming_commands = downlink.receive(current_time)
        drone_receiver.receive_packet(incoming_commands) # Note: In real systems, receiver handles it
        
        # 2. Apply received commands to the drone
        # For simplicity in this integration test, we apply command immediately if it arrives
        for cmd in incoming_commands:
            if cmd['type'] == 'SET_ACTION':
                if cmd['action'] == 'ORBIT':
                    drone.action_context = "ORBIT"
                elif cmd['action'] == 'ROCKET':
                    drone.thrust = 25.0 # Boost thrust
            elif cmd['type'] == 'SET_THRUST':
                drone.thrust = cmd['value']

        # If we are in orbit mode (simulated action)
        if mobile_node.state == "ACTION_MODE" and mobile_node.current_action == "ORBIT":
            # Let's simulate an orbit by changing position
            angle = current_time * 1.0
            drone.pos[0] = 3.0 * np.cos(angle)
            drone.pos[1] = 3.0 * np.sin(angle)
            drone.pos[2] = 3.0 # Maintain altitude
        elif mobile_node.state == "ACTION_MODE" and mobile_node.current_action == "ROCKET":
            # Rocket: Rapid ascent
            drone.pos[2] += 0.5 
            
        # Cleanup
        current_time += dt
        
        # --- D. TELEMETRY ---
        if int(current_time * 10) % 10 == 0:
            gest_str = current_user_gesture if current_user_gesture else "-"
            print(f"{current_time:>5.1f}s | {drone.pos[2]:>10.4f} | {mobile_node.get_status():>15} | {gest_str:>12} | {drone_action_name(drone)}")

def drone_action_name(drone):
    if drone.thrust > drone.mass * 9.81 + 1: return "ASCENDING"
    if drone.thrust < drone.mass * 9.81 - 1: return "DESCENDING"
    return "HOVER"

if __name__ == "__main__":
    run_full_system_test()
