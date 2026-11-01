import numpy as np
import sys
import os

# Add parent directory to path to import simulator modules
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from simulator.drone import Drone
from simulator.environment import Environment
from simulator.sensors import SensorSuite
from simulator.network import NetworkSimulator
from simulator.mobile_node import MobileNode

def run_scenario(latency=50, jitter=10, loss=0.02, noise=0.05, dt=0.05, duration=5.0):
    """
    Runs a simulation scenario and returns the root-mean-square error (RMSE) 
    of the Z-position compared to the target.
    """
    drone = Drone()
    env = Environment()
    sensors = SensorSuite()
    target_z = 5.0
    mobile_node = MobileNode(target_altitude=target_z)  # the target altitude is set here
    
    uplink = NetworkSimulator(latency_ms=latency, jitter_ms=jitter, packet_loss_rate=loss)
    downlink = NetworkSimulator(latency_ms=jitter, jitter_ms=jitter//2, packet_loss_rate=loss)
    
    dt = dt
    total_time = duration
    current_time = 0.0
    
    thrust_base = drone.mass * 9.81
    
    # Tracking performance
    position_errors = []

    while current_time < total_time:
        # 1. Physics & Sensing
        state = drone.get_state()
        # Add noise to state for the "perceived" state used by the node
        perceived_pos = state['pos'] + np.random.normal(0, noise, 3)
        
        sensor_packet = {
            'timestamp': current_time,
            'pos': perceived_pos,
            'accel': np.array([0,0,0]), # simplified
            'gyro': np.array([0,0,0])
        }
        uplink.send(sensor_packet, current_time)
        
        # 2. Mobile Node Processing
        incoming_sensors = uplink.receive(current_time)
        command = None
        if incoming_sensors:
            data = incoming_sensors[-1]  # NetworkSimulator.receive() returns the packets themselves
            command = mobile_node.process(dt, data)
        if command:
            downlink.send(command, current_time)
            
        # 3. Drone Execution
        incoming_commands = downlink.receive(current_time)
        current_thrust = thrust_base
        for cmd in incoming_commands:
            if cmd['type'] == 'SET_THRUST':
                current_thrust = cmd['value']
        
        # To make the test more meaningful, let's assume the drone follows the command
        # but with some lag/instability
        drone.apply_control(current_thrust, np.zeros(3))
        drone.update(dt)
        
        # Record error
        position_errors.append(np.abs(drone.pos[2] - target_z))
        current_time += dt

    return float(np.sqrt(np.mean(np.square(position_errors))))

def main():
    print("Starting Robustness Stress Test Suite...")
    print("-" * 50)
    
    scenarios = [
        ("Nominal", {"latency": 50, "jitter": 10, "loss": 0.02, "noise": 0.01}),
        ("High Latency", {"latency": 300, "jitter": 50, "loss": 0.02, "noise": 0.01}),
        ("High Jitter", {"latency": 50, "jitter": 100, "loss": 0.02, "noise": 0.01}),
        ("High Packet Loss", {"latency": 50, "jitter": 10, "loss": 0.2, "noise": 0.01}),
        ("High Sensor Noise", {"latency": 50, "jitter": 10, "loss": 0.02, "noise": 0.5}),
    ]
    
    results = []
    for name, params in scenarios:
        print(f"Running {name} scenario...", end=" ", flush=True)
        rmse = run_scenario(
            latency=params['latency'],
            jitter=params['jitter'],
            loss=params['loss'],
            noise=params['noise']
        )
        results.append((name, rmse))
        print(f"RMSE: {rmse:.4f}")
    
    print("-" * 50)
    print("Final Test Report (Lower RMSE is better):")
    for name, rmse in results:
        print(f"{name: <15} | RMSE: {rmse:.4f}")
    assert len(results) == len(scenarios)
    assert all(np.isfinite(rmse) for _, rmse in results), results

if __name__ == "__main__":
    main()
