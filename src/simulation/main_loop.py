import time
import numpy as np
import sys
import os

# Add project root to path for robust imports
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from simulator.drone import Drone as DroneSimulator
from vision_engine.processor import VisionProcessor
from hardware_interface.network_controller import NetworkController
from communication_real_world.protocol import DroneCommandPacket

class MainControlLoop:
    def __init__(self, dt: float = 0.1):
        # System Components
        self.sim = DroneSimulator(dt=dt)
        self.vp = VisionProcessor(confidence_threshold=0.7)
        self.nc = NetworkController(DroneCommandPacket)
        
        self.dt = dt

    def run_simulation(self, total_steps: int):
        print("--- Start: End-to-End Integration Test (Vision -> Network) ---")
        print(f"Parameters: dt={self.dt}s, steps={total_steps}")
        print("-" * 40)

        for step in range(total_steps):
            # --- DYNAMIC FEEDBACK: VISUAL INPUT INJECTION ---
            # We simulate how the physical movement of the drone affects visual_input.
            # In a real flight, as the drone moves (sim.position changes), 
            # it would see different-sized hands or different backgrounds.
            
            visual_input = None
            if step < 10:
                # Phase 1: Activate (The 'Left Fist' gesture)
                visual_input = "left_fist" 
            elif 10 <= step < 40:
                # Phase 2: Transition Period (Waiting for timer)
                pass
            elif step >= 40:
                # Phase 3: Command Execution (The 'Right Hand Vertical' gesture)
                visual_input = "right_hand_vertical"

            # 1. Get Sensor Data (The Physical state of the drone)
            sensor_data = self.sim.get_sensor_data()

            # 2. VPU (Vision-Language Layer) - Computes Intent
            # Map the visual_input string to mock detections for simulation purposes.
            detections = []
            if visual_input == "left_fist" or visual_input == "right_hand_vertical":
                detections = [{"label": "target_drone", "confidence": 0.9}]

            print(f"[Step {step:03}] State: {self.vp.state} | Pos: {np.round(self.sim.pos, 2)}")
            intent = self.vp.process(self.dt, sensor_data, detections)
            
            # 3. Decision & Actuation (The Control Loop)
            if intent:
                print(f"  >> [INTENT]: {intent}")
                packet = self.nc.convert_to_packet(intent)
                print(f"  >> [PACKET]: {packet.hex()}")
                self.sim.step()
            else:
                self.sim.step()

            # Real-time speed control (can be commented out for fast runs)
            # time.sleep(self.dt / 10)

        print("-" * 40)
        print("--- Simulation Complete ---")
        print(f"Final Position: {self.sim.pos}")

if __name__ == "__main__":
    # 60 steps (6 seconds) should cover the full transition-to-action cycle.
    loop = MainControlLoop(dt=0.1)
    loop.run_simulation(60)
