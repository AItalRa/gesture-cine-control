import numpy as np
from typing import Dict, Any

class EKF6DOF:
    """
    Extended Kalman Filter for 6-DOF State Estimation.
    State Vector [x]: [px, py, pz, vx, vy, vz] (6 dimensions)
    """
    def __init__(self, dt: float):
        self.dt = dt
        self.n = 6
        # State estimate: [px, py, pz, vx, vy, vz]
        self.x = np.zeros((self.n, 1))
        # State covariance
        self.P = np.eye(self.n) * 1.0
        # Process noise
        self.Q = np.eye(self.n) * 0.01
        # Measurement noise (Initialized to small, will be updated dynamically)
        self.R = np.eye(3) * 0.1

    def predict(self):
        """
        Predict step using a Constant Velocity (CV) model.
        F = [I(3), dt*I(3); 0, I(3)]
        """
        F = np.array([
            [1, 0, 0, self.dt, 0, 0],
            [0, 1, 0, 0, self.dt, 0],
            [0, 0, 1, 0, 0, self.dt],
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 1, 0],
            [0, 0, 0, 0, 0, 1]
        ])
        self.x = np.dot(F, self.x)
        self.P = np.dot(np.dot(F, self.P), F.T) + self.Q

    def update_position(self, z: np.ndarray, noise_level: float):
        """
        Update step using 3D position measurement.
        z: [px, py, pz]
        """
        # H (Measurement matrix for position)
        H = np.array([
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0]
        ])

        # Update R based on dynamic noise (from simulation)
        self.R = np.eye(3) * (noise_level + 0.1)

        # Innovation
        y = z.reshape(-1, 1) - np.dot(H, self.x)
        # S = HPH^T + R
        S = np.dot(np.dot(H, self.P), H.T) + self.R
        # K = PH^T S^-1
        K = np.dot(np.dot(self.P, H.T), np.linalg.inv(S))
        
        self.x = self.x + np.dot(K, y)
        I = np.eye(self.n)
        self.P = np.dot((I - np.dot(K, H)), self.P)

    def get_state(self):
        """Returns position and velocity as numpy arrays."""
        return self.x[:3, 0], self.x[3:, 0]

if __name__ == "__main__":
    # Simple test: Tracking a moving 3D object.
    dt = 0.1
    ekf = EKF6DOF(dt=dt)
    
    # True state: Moving at [1, 0.5, -0.2] m/s
    true_pos = np.array([0.0, 0.0, 1.5])
    true_vel = np.array([1.0, 0.5, -0.2])
    
    print(f"{'Time':<6} | {'True Pos':<25} | {'EKF Pos':<25}")
    print("-" * 60)

    for i in range(30):
        # 1. Predict
        ekf.predict()

        # 2. Simulate true motion
        true_pos += true_vel * dt

        # 3. Generate noisy measurement (Position only)
        z = true_pos + np.random.normal(0, 0.2, 3)

        # 4. Update
        ekf.update_position(z, noise_level=0.2)

        # 5. Print
        pos_str = f"[{true_pos[0]:.2f}, {true_pos[1]:.2f}, {true_pos[2]:.2f}]"
        ekf_str = f"[{ekf.x[0,0]:.2f}, {ekf.x[1,0]:.2f}, {ekf.x[2,0]:.2f}]"
        print(f"{i*dt:4.1f}s | {pos_str:<25} | {ekf_str:<25}")
