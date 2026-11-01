import time
import numpy as np
import sys
import os

# Add project root to path for robust imports
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from simulator.drone import Drone as DroneSimulator
from vision_engine.processor import VisionProcessor
from vision_engine.mediapipe_engine import MediaPipeGestureEngine
from vision_engine.modules.visual_pipeline import VisualPipeline

class FullSystemIntegrator:
    """
    Master Orchestrator for the Digital Twin.
    Integrates Physical Engine (Body) + Vision Pipeline (Brain).
    """
    def __init__(self, dt: float = 0.1):
        self.dt = dt
        # The Physical Body
        self.sim = DroneSimulator(dt=self.dt)
        # The Brain (using the pipeline we just tested)
        self.pipeline = VisualPipeline(simulation_mode=True, processor_dt=self.dt)
        
        self.is_running = False

    def run(self, total_steps: int):
        print("--- STARTING FULL SYSTEM INTEGRATION TEST (Full Loop) ---")
        print(f"Parameters: dt={self.dt}s, steps={total_steps}")
        print("-" * 50)
        
        self.pipeline.start()
        self.is_running = True

        try:
            for step in range(total_steps):
                # 1. Physics-to-Vision (The Feedback Loop)
                # Get current drone state (Position, Velocity)
                sensor_data = self.sim.get_sensor_data()
                
                # Simulate visual input injection (mimicking moving objects/gestures)
                # In a real-world case, the 'frame' comes from a camera. 
                # Here we pass the-override to simulate visual triggers.
                visual_input = None
                if step < 10:
                    # PHASE 1: ACTIVATE (Left Fist) -> Transitions to PRE_COMMAND
                    visual_input = "left_fist"
                elif 10 <= step < 30:
                    # PHASE 2: TRANSITION (Waiting in PRE_COMMAND)
                    pass
                elif step >= 30:
                    # PHASE 3: COMMAND EXECUTION (Right Hand Vertical) -> ACTIVE_MODE & ACTION
                    visual_input = "right_hand_vertical"

                # 2. Process the Visual Input (The Brain)
                # In reality, 'frame' would be provided. Here we use the override.
                print(f"[Step {step:03}] State: {self.pipeline.processor.state} | Pos: {np.round(self.sim.pos, 2)}")
                
                # Process the frame and get intent
                intent = self.pipeline.run_step(visual_input_override=visual_input)
                
                if intent:
                    print(f"  >> [INTENT DETECTED]: {intent}")
                    self.sim.step()
                else:
                    self.sim.step()

                if self.sim.pos[2] < 0 and step > 10:
                    print("--- Ground Contact Detected ---")
                    # For the test, we don't stop immediately to see the reaction.

        except Exception as e:
            print(f"!!! Critical Error during integration test: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self.pipeline.stop()
            self.is_running = False

        print("-" * 50)
        print("--- FULL SYSTEM INTEGRATION TEST COMPLETE ---")
        print(f"Final Position: {self.sim.pos}")

if __name__ == "__main__":
    # 100 steps (10 seconds) should cover the complete engagement cycle.
    integrator = FullSystemIntegrator(dt=0.1)
    integrator.run(total_steps=100)
