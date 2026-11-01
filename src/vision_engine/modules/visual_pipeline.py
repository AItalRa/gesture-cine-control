import numpy as np
from typing import List, Dict, Any
try:
    from .camera_module import CameraModule
except ImportError:
    from camera_module import CameraModule

class VisualPipeline:
    """
    The processing pipeline for the Vision Layer.
    Coordinates sensor data and object detection to feed into the higher-level reasoning layer.
    """
    def __init__(self, fov_deg: float = 90.0):
        self.camera = CameraModule(fov_deg=fov_deg)

    def process_frame(self, drone_pos: np.ndarray, drone_att: np.ndarray, objects: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """
        Processes a single 'frame' of visual data.
        - drone_pos: [x, y, z] (world)
        - drone_att: [phi, theta, psi] (world)
        - objects: List of dicts with {'pos': [x, y, z], 'label': str}
        Returns: List of detected objects in the camera frame.
        """
        detections = []
        for obj in objects:
            detection = self.camera.detect_object(drone_pos, drone_att, obj['pos'])
            if detection:
                # Attach object label for context (Simulated)
                detection['label'] = obj.get('label', 'unknown')
                detections.append(detection)
        return detections

if __name__ == "__main__":
    # Test script
    pipeline = VisualPipeline(fov_deg=90.0)
    drone_pos = np.array([0, 0, 1])
    drone_att = np.array([0, 0, 0])
    
    objects = [
        {'pos': np.array([1, 0, 1]), 'label': 'target_drone'},
        {'pos': np.array([0, 5, 1]), 'label': 'obstacle'},
        {'pos': np.array([0, 0, 2]), 'label': 'target_drone'} # This is in front too
    ]

    print("Starting Visual Pipeline Test...")
    detections = pipeline.process_frame(drone_pos, drone_att, objects)
    print(f"Detected {len(detections)} objects: {detections}")
