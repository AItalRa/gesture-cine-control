import numpy as np

class PIDController:
    def __init__(self, kp, ki, kd, limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = np.array([0.0, 0.0, 0.0])
        self.prev_error = np.array([0.0, 0.0, 0.0])

    def update(self, setpoint, measurement, dt):
        """
        Updates PID for 3D vectors.
        """
        setpoint = np.array(setpoint)
        measurement = np.array(measurement)
        error = setpoint - measurement
        
        self.integral += error * dt
        if self.limit is not None:
            self.integral = np.clip(self.integral, -self.limit, self.limit)
            
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        self.prev_error = error
        
        if self.limit is not None:
            output = np.clip(output, -self.limit, self.limit)
            
        return output
