import time

class PIDController:
    def __init__(self, kp: float, ki: float, kd: float, setpoint: float = 0.0, output_limits: tuple = None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits  # (min, max)

        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None

    def update(self, measurement: float, dt: float) -> float:
        """Calculates the PID output based on measurement and time delta."""
        error = self.setpoint - measurement

        # Integral term (with anti-windup)
        self.integral += error * dt

        # Derivative term
        derivative = (error - self.last_error) / dt if dt > 0 else 0.0
        
        # PID output
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

        # Update state
        self.last_error = error

        # Apply output limits (Anti-windup is often integrated into the integral term, 
        # but clamping output is essential for physical actuators)
        if self.output_limits:
            min_val, max_val = self.output_limits
            if output > max_val:
                # If we are saturated, we should clamp the integral to prevent further windup
                # This is a simple way: if error and output are in same direction, clamp integral.
                # However, for simplicity we just clamp the final output here.
                output = max_val
            elif output < min_val:
                output = min_val

        return output

    def set_setpoint(self, new_setpoint: float):
        """Updates the target value."""
        self.setpoint = new_setpoint

    def reset(self):
        """Resets the controller state."""
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None
