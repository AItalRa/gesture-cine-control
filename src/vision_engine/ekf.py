import numpy as np

class EKF9DOF:
    """
    A 9-Degree of Freedom (9-DOF) Extended Kalman Filter.
    State Vector [x]: [px, py, pz, vx, vy, vz, phi, theta, psi]
    - Position [px, py,z] (m)
    - Velocity [vx, vy, vz] (m/s)
    - Attitude [phi, theta, psi] (rad - Euler angles: roll, pitch, yaw)
    """
    def __init__(self):
        # State vector: [pos(3), vel(3), att(3)]
        self.x = np.zeros(9)
        
        # Covariance matrix [P] (9x9)
        self.P = np.eye(9) * 0.1
        
        # Process noise covariance [Q] (9x9) - uncertainty in prediction
        self.Q = np.eye(9) * 0.01
        
        # Measurement noise covariance [R] (3x3) - uncertainty in position measurement
        self.R = np.eye(3) * 0.1

    def _get_rotation_matrix(self, att: np.ndarray) -> np.ndarray:
        """Returns the rotation matrix (Z-Y-X convention: yaw, pitch, roll)."""
        phi, theta, psi = att
        R_z = np.array([
            [np.cos(psi), -np.sin(psi), 0],
            [np.sin(psi),  np.cos(psi), 0],
            [0,            0,           1]
        ])
        R_y = np.array([
            [np.cos(theta), 0, np.sin(theta)],
            [0,             1, 0],
            [-np.sin(theta), 0, np.cos(theta)]
        ])
        R_x = np.array([
            [1, 0,           0],
            [0, np.cos(phi), -np.sin(phi)],
            [0, np.sin(phi),  np.cos(phi)]
        ])
        return R_z @ R_y @ R_x

    def predict(self, dt: float, accel_body: np.ndarray, gyro_body: np.ndarray):
        """
        Predict step using IMU (Accelerometer and Gyroscope).
        accel_body: [ax, ay, az] in body frame (includes gravity).
        gyro_body: [p, q, r] (angular velocities) in body frame.
        """
        # 1. Extract current state components
        pos = self.x[0:3]
        vel = self.x[3:6]
        att = self.x[6:9] # phi, theta, psi

        # 2. Rotation Matrix
        R_body_to_world = self._get_rotation_matrix(att)

        # 3. Update Position and Velocity (using accelerometer)
        # Standard: accel_w = R * accel_body + [0, 0, g]
        # If sensor is [0, 0, -9.81], accel_w = [0, 0, -9.81] + [0, 0, 9.81] = 0.
        gravity_vec = np.array([0, 0, 9.81])
        accel_w = R_body_to_world @ accel_body + gravity_vec
        
        new_pos = pos + vel * dt + 0.5 * accel_w * (dt**2)
        new_vel = vel + accel_w * dt

        # 4. Update Orientation (using gyro: omega = [p, q, r])
        new_att = att + gyro_body * dt 

        # Update state vector
        self.x[0:3] = new_pos
        self.x[3:6] = new_vel
        self.x[6:9] = new_att

        # 5. Predict Covariance: P = FPF^T + Q
        F = np.eye(9)
        # Jacobian for position/velocity: F[0:3, 3:6] = dt*I
        F[0:3, 3:6] = np.eye(3) * dt
        
        self.P = np.dot(np.dot(F, self.P), F.T) + self.Q

    def update_position(self, z: np.ndarray):
        """
        Update step using position measurement [px, py, pz].
        z: 3x1 array of measured positions.
        """
        H = np.zeros((3, 9))
        H[0:3, 0:3] = np.eye(3)
        self._apply_update(z, H)

    def update_velocity(self, z: np.ndarray):
        """
        Update step using velocity measurement [vx, vy, vz].
        z: 3x1 array of measured velocities.
        """
        H = np.zeros((3, 9))
        H[0:3, 3:6] = np.eye(3)
        self._apply_update(z, H)

    def update_attitude(self, z: np.ndarray):
        """
        Update step using attitude measurement [phi, theta, psi].
        z: 3x1 array of measured attitudes.
        """
        H = np.zeros((3, 9))
        H[0:3, 6:9] = np.eye(3)
        self._apply_update(z, H)

    def _apply_update(self, z: np.ndarray, H: np.ndarray):
        """Generic update function used by specific measurement updates."""
        # 1. Innovation (Residual): y = z - Hx
        y = z.reshape(-1, 1) - np.dot(H, self.x.reshape(9, 1))
        # 2. Innovation covariance: S = HPH^T + R
        S = np.dot(np.dot(H, self.P), H.T) + self.R
        # 3. Kalman gain: K = PH^T S^-1
        K = np.dot(np.dot(self.P, H.T), np.linalg.inv(S))
        # 4. Update state estimate: x = x + Ky
        self.x = self.x + np.dot(K, y.flatten())
        # 5. Update covariance: P = (I - KH)P
        I = np.eye(9)
        self.P = np.dot((I - np.dot(K, H)), self.P)

    def get_state(self):
        """Returns position, velocity, and attitude as numpy arrays."""
        return self.x[0:3], self.x[3:6], self.x[6:9]

if __name__ == "__main__":
    # Test script
    ekf = EKF9DOF()
    dt = 0.1
    # Stationary drone with gravity-included imu: [0, 0, -9.81]
    accel = np.array([0, 0, -9.81]) 
    gyro = np.array([0, 0, 0])
    # Target position for update
    z = np.array([1.0, 2.0, 3.0])
    
    print("Running EKF9DOF test...")
    for i in range(10):
        ekf.predict(dt, accel, gyro)
        ekf.update_position(z)
        pos, vel, att = ekf.get_state()
        print(f"Step {i}: Pos: {pos}, Vel: {vel}")
