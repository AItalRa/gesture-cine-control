import numpy as np

class KalmanFilter:
    """
    A basic Linear Kalman Filter for 1D or multi-dimensional constant velocity models.
    Used here for state estimation (Position, Velocity).
    """
    def __init__(self, dt: float, process_noise: float, measurement_noise: float):
        self.dt = dt
        # State vector [position, velocity]
        self.x = np.zeros((2, 1))
        
        # State transition matrix (Constant Velocity model)
        self.F = np.array([[1.0, self.dt],
                           [0.0, 1.0]])
        
        # Measurement matrix (We only measure position)
        self.H = np.array([[1.0, 0.0]])
        
        # Process noise covariance
        self.Q = np.eye(2) * process_noise
        
        # Measurement noise covariance
        self.R = np.array([[measurement_noise]])
        
        # Estimate error covariance
        self.P = np.eye(2)

    def predict(self):
        """Predict the next state."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, measurement: float):
        """Update the state with a new measurement."""
        z = np.array([[measurement]])
        y = z - (self.H @ self.x)  # Innovation
        S = self.H @ self.P @ self.H.T + self.R  # Innovation covariance
        K = self.P @ self.H.T @ np.linalg.inv(S)  # Kalman gain
        
        self.x = self.x + K @ y
        self.P = (np.eye(2) - K @ self.H) @ self.P

    def get_state(self):
        """Returns [position, velocity] as a 1D array."""
        return self.x.flatten()

class KalmanFilterMulti:
    """
    A multi-dimensional version of the KF for 3D position and 3D velocity.
    State vector: [x, y, z, vx, vy, vz] (6x1)
    """
    def __init__(self, dt: float, process_noise: float, measurement_noise: float):
        self.dt = dt
        self.x = np.zeros((6, 1))
        
        # State transition matrix (Constant Velocity model)
        self.F = np.array([
            [1, 0, 0, self.dt, 0,    0],
            [0, 1, 0, 0,    self.dt, 0],
            [0, 0, 1, 0,    0,      self.dt],
            [0, 0, 0, 1,    0,      0],
            [0, 0, 0, 0,    1,      0],
            [0, 0, 0, 0,    0,      1]
        ])
        
        # Measurement matrix (We measure 3D position [x, y, z])
        self.H = np.zeros((3, 6))
        self.H[0, 0] = 1
        self.H[1, 1] = 1
        self.H[2, 2] = 1
        
        self.Q = np.eye(6) * process_noise
        self.R = np.eye(3) * measurement_noise
        self.P = np.eye(6)

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, measurement: np.ndarray):
        """Update state with a 3D position measurement [x, y, z]."""
        z = measurement.reshape(3, 1)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ self.H) @ self.P

    def get_state(self):
        """Returns [x, y, z, vx, vy, vz] as a 1D array."""
        return self.x.flatten()
