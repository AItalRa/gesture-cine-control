import numpy as np
from simulator.physics import MASS, G
from simulator.drone import Drone
from vision_engine.processor import VisionProcessor
from vision_engine.modules.visual_pipeline import VisualPipeline
from simulator.estimation import DroneStateEstimator

class SimulatedDrone(Drone):
    """Wrapper for simulation to allow direct control input."""
    def __init__(self):
        super().__init__()

class Controller:
    def __init__(self, mass):
        self.mass = mass
        # Gains - tuned for acceleration (m/s^2 and rad/s^2)
        self.kp_roll = 0.3
        self.kd_roll = 0.15
        self.kp_pitch = 0.3
        self.kd_pitch = 0.15
        self.kp_yaw = 0.3
        self.kd_yaw = 0.15

        self.kp_alt = 1.5
        self.kd_alt = 0.8

        # Target States (in absolute terms)
        self.target_height = 1.5
        self.base_yaw = 0.0
        self.target_dist = 1.5 # Desired distance from camera to object

    def update(self, drone: SimulatedDrone, detections: list, est_state: dict, dt: float):
        """Updates drone control inputs based on current state and visual detections."""
        
        # 1. Default targets (Level Flight)
        target_roll = 0.0
        target_pitch = 0.0
        target_yaw = self.base_yaw

        # 2. Visual Servoing (If object is detected, align drone's body to center it)
        if detections:
            # cam_x = lateral error (index 0), cam_y = vertical error (index 1), cam_z = depth/distance (index 2)
            cam_x = detections[0].get('position_rel', np.array([0, 0, 0]))[0]
            cam_y = detections[0].get('position_rel', np.array([0, 0, 0]))[1]
            cam_z = detections[0].get('position_rel', np.array([0, 0, 0]))[2]

            # Centering:
            # target_roll should counteract lateral error (cam_x). 
            # If object is to the right (positive x), we roll left.
            target_roll = -cam_x * 0.5

            # target_pitch should handle distance (cam_z) and vertical (cam_y)
            # If cam_z < self.target_dist (too close), we want to fly backward (positive pitch).
            # If cam_z > self.target_dist (too far), we want to fly forward (negative pitch).
            # If cam_y > 0 (object is above), we want to pitch up (positive pitch).
            target_pitch = (self.target_dist - cam_z) * 0.5 + cam_y * 1.0
            target_yaw = self.base_yaw
        else:
            # If no detection, keep level and hover at target height.
            target_roll = 0.0
            target_pitch = 0.0
            target_yaw = self.base_yaw

        # 3. Error calculation (using ESTIMATED state)
        error_roll = target_roll - est_state['angles'][0]
        error_pitch = target_pitch - est_state['angles'][1]
        error_yaw = target_yaw - est_state['angles'][2]

        # 4. Compute Torques (PD)
        roll_torque = self.kp_roll * error_roll - self.kd_roll * est_state['ang_vel'][0]
        pitch_torque = self.kp_pitch * error_pitch - self.kd_pitch * est_state['ang_vel'][1]
        yaw_torque = self.kp_yaw * error_yaw - self.kd_yaw * est_state['ang_vel'][2]
        
        drone.torques = np.array([roll_torque, pitch_torque, yaw_torque])

        # 5. Altitude Control (Thrust)
        error_alt = self.target_height - est_state['pos'][2]
        # Proportional-Derivative altitude control (using velocity for damping)
        accel_alt = (self.kp_alt * error_alt) - (self.kd_alt * est_state['vel'][2])
        drone.thrust = self.mass * (G + accel_alt)
        
        # Clamp thrust to physical limits (0.5x hover up to 3x hover)
        drone.thrust = np.clip(drone.thrust, 0.5 * self.mass * G, 3.0 * self.mass * G)


class ClosedLoopSimulator:
    def __init__(self):
        self.drone = SimulatedDrone()
        self.processor = VisionProcessor(confidence_threshold=0.5)
        self.pipeline = VisualPipeline(fov_deg=160.0) 
        # Target object in world space (X, Y, Z)
        self.objects = [{'pos': np.array([0.5, 0.0, 1.5]), 'label': 'target_drone'}]
        self.controller = Controller(MASS)
        self.estimator = DroneStateEstimator(dt=0.02) 
        self.dt = 0.02

    def run(self, steps=300):
        print("=== Starting Closed-Loop Simulation (with Estimation) ===")
        print(f"Target position (Ground Truth): {self.objects[0]['pos']}")
        print(f"Initial Drone pos: {np.round(self.drone.pos, 2)}\n")

        for step in range(steps):
            # 1. Physical update (Ground Truth)
            self.drone.update(self.dt)

            # 2. Sensor measurement (Visual & IMU data simulation)
            detections = self.pipeline.process_frame(self.drone.pos, self.drone.angles, self.objects)
            
            # 3. Estimation (The "Brain" part)
            noise_level = 0.02 # Reduced noise for a cleaner test
            noisy_pos = self.drone.pos + np.random.normal(0, noise_level, size=3)
            noisy_angles = self.drone.angles + np.random.normal(0, noise_level/10, size=3)
            noisy_ang_vel = self.drone.ang_vel + np.random.normal(0, noise_level/10, size=3)

            self.estimator.predict() 
            self.estimator.update_position(noisy_pos) 
            
            est_state = {
                'pos': self.estimator.get_estimated_pos(),
                'vel': self.estimator.get_estimated_vel(),
                'angles': noisy_angles, 
                'ang_vel': noisy_ang_vel
            }

            # 4. Control Action (using estimated state)
            action = self.processor.process(self.dt, {"noise_level": 0.1}, detections)
            self.controller.update(self.drone, detections, est_state, self.dt)

            if step % 20 == 0:
                # Print position (X, Y, Z) and angular errors
                status = f"Pos: {np.round(est_state['pos'], 2)} | Angles: {np.round(est_state['angles'], 2)}"
                print(f"Step {step:03} | State: {self.processor.state:14} | Action: {action['intent_name'] if action else 'NONE'} | {status}")

            if np.isnan(self.drone.pos).any():
                print(f"\n[FAILURE] Simulation exploded at step {step}!")
                return

        print("\n=== Simulation Completed Successfully ===")

if __name__ == "__main__":
    sim = ClosedLoopSimulator()
    sim.run(300)
