import numpy as np
from vision_engine.processor import VisionProcessor

def test_noise_handling():
    print("=== Testing High Noise Robustness ===")
    # Threshold is 0.7.
    processor = VisionProcessor(confidence_threshold=0.7)
    dt = 1.0
    
    print("\n--- Phase: Moving to ACTIVE_MODE ---")
    processor.process(dt, {"noise_level": 0.0}, [{"label": "target_drone", "confidence": 0.9}])
    processor.process(dt, {"noise_level": 0.0}, [{"label": "target_drone", "confidence": 0.9}])
    processor.process(dt, {"noise_level": 0.0}, [{"label": "target_drone", "confidence": 0.9}])
    processor.process(dt, {"noise_level": 0.0}, [{"label": "target_drone", "confidence": 0.9}])
    print(f"State: {processor.state}") # Should be ACTIVE_MODE

    print("\n--- Phase: High Noise (Expected drop to PRE_COMMAND) ---")
    # We give a very low confidence to force the drop.
    for i in range(10):
        res = processor.process(dt, {"noise_level": 0.8}, [{"label": "target_drone", "confidence": 0.1}])
        print(f"Step {i+1} | Result: {res} | State after: {processor.state}")

if __name__ == "__main__":
    test_noise_handling()
