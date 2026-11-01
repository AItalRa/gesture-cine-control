import numpy as np
from typing import List, Dict, Any, Optional

class CameraModule:
    """
    Simulates a monocular/stereo camera vision system.
    Translates 3D world coordinates of objects into local camera-frame detections.
    """
    def __init__(self, fov_deg: float = 90.0, resolution: tuple = (1280, 720)):
        self.fov_rad = np.radians(fov_deg)
        self.resolution = resolution
        # Aspect ratio for bounding box calculations
        self.aspect_ratio = resolution[0] / resolution[1]

    def _world_to_camera(self, drone_pos: np.ndarray, drone_att: np.ndarray, object_pos: np.ndarray) -> np.ndarray:
        """
        Transforms a world-space point to the camera's local coordinate system.
        Z is forward, X is right, Y is down (standard computer vision).
        """
        # 1. Translation: relative vector in world frame
        rel_pos_world = object_pos - drone_pos

        # 2. Rotation: We need the rotation matrix from world to body frame.
        phi, theta, psi = drone_att
        R_z = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        R_y = np.array([[np.cos(theta), 0, np.sin(theta)], [0, 1, 0], [-np.sin(theta), 0, np.cos(theta)]])
        R_x = np.array([[1, 0, 0], [0, np.cos(phi), -np.sin(phi)], [0, np.sin(phi), np.cos(phi)]])
        R_body_to_world = R_z @ R_y @ R_x
        R_world_to_body = R_body_to_world.T

        # Rotate to body frame
        rel_pos_body = R_world_to_body @ rel_pos_world

        # 3. Camera local frame (mapping body to camera)
        # Assume: camera points along X-body axis. 
        # Z_cam = body_x (forward)
        # X_cam = body_y (right)
        # Y_cam = body_z (down)
        cam_z = rel_pos_body[0]  # Depth
        cam_x = rel_pos_body[1]  # Right/Left
        cam_y = rel_pos_body[2]  # Down/Up
        
        return np.array([cam_x, cam_y, cam_z])

    def detect_object(self, drone_pos: np.ndarray, drone_att: np.ndarray, object_pos: np.ndarray) -> Optional[Dict[str, Any]]:
        """
        Simulates object detection from a single point.
        Returns the detected 3D position (relative) and bounding box info if within FOV.
        """
        cam_rel = self._world_to_camera(drone_pos, drone_att, object_pos)
        cam_x, cam_y, cam_z = cam_rel

        # Check if object is in front of the camera (cam_z > 0)
        if cam_z <= 0.1: # Too close or behind
            return None

        # Calculate FOV constraints (using angles)
        angle_x = np.arctan2(abs(cam_x), cam_z)
        angle_y = np.arctan2(abs(cam_y), cam_z)
        
        fov_x = self.fov_rad / 2
        fov_y = self.fov_rad / 2

        if angle_x <= fov_x and angle_y <= fov_y:
            return {
                "position_rel": cam_rel, # [x, y, z] in camera frame
                "distance": cam_z,
                "confidence": 0.95
            }
        
        return None

if __name__ == "__main__":
    cam = CameraModule(fov_deg=90.0)
    drone_pos = np.array([0, 0, 1]) # Drone at height 1
    drone_att = np.array([0, 0, 0]) # Level orientation
    
    # Test case 1: Object directly in front of the drone (at z=2, x=0.5)
    # If camera points along X-body axis (forward), rel_pos should be [1, 0, 0]
    # If object is at [1, 0, 1], rel_pos = [1, 0, 0] (x=1, y=0, z=0)
    # Wait, if drone_pos = [0,0,1] and obj_pos = [1, 0, 1], the delta is [1, 0, 0].
    # So cam_z = 1.0 (distance), cam_x = 0, cam_y = 0.
    obj_pos = np.array([1, 0, 1]) 
    
    print(f"Testing with object at {obj_pos} and drone at {drone_pos}")
    result = cam.detect_object(drone_pos, drone_att, obj_pos)
    print(f"Detection Result: {result}")
