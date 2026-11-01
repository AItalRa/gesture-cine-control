import numpy as np
from vision_engine.processor import VisionProcessor
from vision_engine.modules.visual_pipeline import VisualPipeline

def run_simulation():
    print("=== Starting Full System Loop Simulation ===\n")
    
    # Initialize Components
    processor = VisionProcessor(confidence_threshold=0.7)
    pipeline = VisualPipeline(fov_deg=90.0)
    
    # Initial state (Drone at origin)
    drone_pos = np.array([0.0, 0.0, 1.0])
    drone_att = np.array([0.0, 0.0, 0.0]) # [phi, theta, psi]
    
    # Simulated objects in the world
    objects = [
        {'pos': np.array([1.0, 0.5, 1.0]), 'label': 'target_drone'}, # Target object
        {'pos': np.array([0.0, -5.0, 2.0]), 'label': 'obstacle'},    # Distant obstacle
        {'pos': np.array([2.0, 2.0, -1.0]), 'label': 'sky'}          # Out of field
    ]

    dt = 0.5 # Simulation step size (seconds)
    total_steps = 20
    tracking_actions = 0
    
    print(f"Simulating {total_steps} steps with dt={dt}s...\n")

    for step in range(total_steps):
        print(f"--- STEP {step:02} ---")
        
        # 1. Simulate sensor noise (environmental)
        # As simulation progresses, we might add movement to the drone.
        # For this test, let's move the drone slightly towards the target.
        drone_pos += np.array([0.1, 0.05, 0.0])
        
        # Simulated noise level (e.g., vibrations from flight)
        noise_level = 0.1 if step < 10 else 0.5 # Increased noise after step 10
        sensor_data = {"noise_level": noise_level}

        # 2. Run Visual Pipeline (Vision Layer)
        # In a real scenario, 'objects' would be the ground truth from the physics engine.
        detections = pipeline.process_frame(drone_pos, drone_att, objects)
        print(f"[Vision] Detected {len(detections)} objects: {detections}")

        # 3. Run Processor (Decision Layer)
        action = processor.process(dt, sensor_data, detections)

        # 4. Output result
        if action:
            # VisionProcessor contract: key 'intent_name' (+ 'confidence' only for tracking)
            print(f" >> [ACTION] {action['intent_name']} (Confidence: {action.get('confidence', 0.0):.2f})")
            if action['intent_name'] == "INTENT_ACTIVATE_TRACKING":
                tracking_actions += 1
        else:
            print(f" [Decision] Waiting/Idle. State: {processor.state}")

        print("-" * 30)
        
    assert tracking_actions > 0, "the target in the frame never led to INTENT_ACTIVATE_TRACKING"
    print(f"\n=== Simulation Completed (tracking actions: {tracking_actions}) ===")

if __name__ == "__main__":
    run_simulation()
