import numpy as np

class PIDController:
    """A simple Proportional-Integral-Derivative (PID) controller."""
    def __init__(self, kp: float, ki: float, kd: float, clamp_limit: float = 10.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.clamp_limit = clamp_limit
        
        self.prev_error = 0.0
        self.integral = 0.0

    def compute(self, current_val: float, setpoint: float, dt: float, output_clamp: float = None) -> float:
        error = setpoint - current_val
        self.integral += error * dt
        
        # Anti-windup: Clamp the integral term
        if abs(self.integral) > self.clamp_limit:
            self.integral = np.sign(self.integral) * self.clamp_limit

        derivative = (error - self.prev_error) / dt if dt > 0 else 0
        self.prev_error = error
        
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        
        if output_clamp is not None:
            output = np.clip(output, -output_clamp, output_clamp)
            
        return output

if __name__ == "__main__":
    # Test PID
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05)
    print("Testing PID (Set-point: 10, Current: 0)...")
    for i in range(10):
        val = pid.compute(0, 10, 0.1) # This is just to show the output logic
        print(f"Step {i}: Output = {val:.2f}")
