import numpy as np

class KalmanFilter:
    """A simple Linear Kalman Filter for state estimation."""
    def __init__(self, A, H, Q, R, x0):
        """
        A: State transition matrix
        H: Measurement matrix
        Q: Process noise covariance
        R: Measurement noise covariance
        x0: Initial state estimate
        """
        self.A = A
        self.H = H
        self.Q = Q
        self.R = R
        self.x = x0
        self.P = np.eye(len(x0))

    def predict(self):
        """Predict the next state."""
        self.x = self.A @ self.x
        self.P = self.A @ self.P @ self.A.T + self.Q

    def update(self, z):
        """Update the state with a new measurement."""
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(len(self.x)) - K @ self.H) @ self.P
        return self.x

class DroneStateEstimator:
    """
    A wrapper to manage multiple Kalman filters for different degrees of freedom.
    For a drone, we can use separate filters for Position and Velocity in 3D.
    """
    def __init__(self, dt):
        self.dt = dt
        # State vector per axis: [position, velocity]
        A = np.array([[1.0, dt], 
                      [0.0, 1.0]])
        H = np.array([[1.0, 0.0]]) # Measuring position only (can be extended to velocity)
        Q = np.array([[0.01, 0], [0, 0.01]])
        R = np.array([[0.1]])
        x_init = np.array([[0.0], [0.0]])

        # We create 3 independent filters for X, Y, Z (assuming fixed orientation or using separate ones)
        # In a real drone, orientation is often estimated separately.
        self.pos_filters = [
            KalmanFilter(A, H, Q, R, x_init.copy()), # X
            KalmanFilter(A, H, Q, R, x_init.copy()), # Y
            KalmanFilter(A, H, Q, R, x_init.copy())  # Z
        ]

    def predict(self):
        for f in self.pos_filters:
            f.predict()

    def update_position(self, noisy_pos):
        """Update filters with position measurements."""
        for i in range(3):
            z = np.array([[noisy_pos[i]]])
            self.pos_filters[i].update(z)

    def get_estimated_pos(self):
        return np.array([f.x[0, 0] for f in self.pos_filters])

    def get_estimated_vel(self):
        return np.array([f.x[1, 0] for f in self.pos_filters])

if __name__ == "__main__":
    # Test DroneStateEstimator
    dt = 0.1
    estimator = DroneStateEstimator(dt)
    
    true_pos = np.array([0.0, 1.0, 2.0])
    
    print("Starting Estimator test...")
    for i in range(10):
        # Move true position (simulating flight)
        true_pos += np.array([0.5, 0.2, -0.1])
        
        # Predict
        estimator.predict()
        
        # Noisy measurement (simulated sensor)
        noisy_pos = true_pos + np.random.normal(0, 0.1, size=3)
        estimator.update_position(noisy_pos)
        
        est_pos = estimator.get_estimated_pos()
        print(f"Step {i}: True: {true_pos}, Estimated: {np.round(est_pos, 2)}")
