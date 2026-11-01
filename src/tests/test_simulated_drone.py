import numpy as np
from simulator.drone import Drone
from simulator.physics import MASS, G

class SimulatedDrone(Drone):
    def __init__(self):
        super().__init__()
        self.target_thrust = MASS * G  # Hover thrust
        self.target_torques = np.array([0.0, 0.0, 0.0])

    def apply_controls(self, dt):
        # Instead of direct input, we let the control loop update target_thrust and torques
        self.thrust = self.target_thrust
        # For rotation, we simulate a torque-based response in the update loop.
        # In reality, alpha (angular acceleration) is what we control via motor differentials.
        # We'll simulate that by setting the angular velocity delta directly (simplified).
        self.ang_vel += self.target_torques * dt

    def update(self, dt):
        # Apply controls before physics update
        self.apply_controls(dt)
        super().update(dt)

if __name__ == "__main__":
    # Simple test
    drone = SimulatedDrone()
    print("Initial State:", drone.get_state()['pos'])
    drone.target_thrust = MASS * G * 1.5 # Increase thrust
    for _ in range(10):
        drone.update(0.1)
    print("New State:", drone.get_state()['pos'])
