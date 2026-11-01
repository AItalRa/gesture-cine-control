import numpy as np

class SpatialAnalyzer:
    """
    Handles 3D coordinate transformations and spatial planning.
    """
    def __init__(self, camera_fov=90.0):
        self.fov = np.radians(camera_fov)

    def estimate_object_3d(self, landmark_2d, drone_pose_matrix):
        """
        Project 2D image coordinates into 3D world space.
        landmark_2d: (x, y) in normalized [0, 1]
        drone_pose_matrix: 4x4 Homogeneous matrix
        """
        # Simplified: assume Z=2.0
        z = 2.0
        x_cam = (landmark_2d[0] - 0.5) * z
        y_cam = (0.5 - landmark_2d[1]) * z
        
        p_cam = np.array([x_cam, y_cam, z])
        # Transform to world: P_world = R * P_cam + T
        p_world = drone_pose_matrix @ np.append(p_cam, 1.0)
        return p_world[:3]
