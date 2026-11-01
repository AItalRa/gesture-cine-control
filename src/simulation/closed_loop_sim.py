import numpy as np
from typing import List, Dict, Any
from simulator.drone import Drone as Drone6DOF
from simulator.filters import KalmanFilterMulti

# --- CONSTANTS ---
MASS = 0.15  # kg (DJI Neo 2)
G = 9.81     # m/s^2

class VisualPipeline:
    """Simulates the camera view and object detection based on drone pose."""
    def __init__(self, fov_deg: float = 160.0, motion_blur_factor: float = 0.05):
        self.fov_rad = np.deg2rad(fov_deg)
        self.motion_blur_factor = motion_blur_factor

    def process_frame(self, drone_pos: np.ndarray, drone_att: np.ndarray, 
                      drone_vel: np.ndarray, drone_ang_vel: np.ndarray, 
                      objects: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """
        Simulates vision-based detection with motion blur. 
        Returns a list of detections with relative coordinates (cam_x, cam_y, cam_z) 
        and confidence.
        """
        detections = []
        phi, theta, psi = drone_att 
        
        R_z = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        R_y = np.array([[np.cos(theta),  0, np.sin(theta)], [0, 1, 0], [-np.sin(theta), 0, np.cos(theta)]])
        R_x = np.array([[1, 0, 0], [0, np.cos(phi), -np.sin(phi)], [0, np.sin(phi), np.cos(phi)]])
        R_body_to_world = R_z @ R_y @ R_x
        R_world_to_body = R_body_to_world.T

        # Calculate motion blur magnitude
        motion_intensity = np.linalg.norm(drone_vel) * 0.1 + np.linalg.norm(drone_ang_vel) * self.motion_blur_factor

        for obj in objects:
            rel_pos_world = obj['pos'] - drone_pos
            rel_pos_body = R_world_to_body @ rel_pos_world
            
            # Introduce motion-induced positional error (simulated blur/jitter)
            if motion_intensity > 0.01:
                noise = (np.random.rand(3) - 0.5) * motion_intensity
                rel_pos_body += noise

            dist_to_cam = np.linalg.norm(rel_pos_body)
            if dist_to_cam < 0.1: 
                continue

            cos_angle = rel_pos_body[0] / dist_to_cam 
            if cos_angle > np.cos(self.fov_rad / 2):
                # Confidence drops as motion intensity increases (simulating blur reducing recognition)
                confidence = max(0.1, 0.95 - (motion_intensity * 0.2))
                
                if confidence > 0.3: # Threshold for detection reliability
                    detections.append({
                        'label': obj['label'],
                        'confidence': confidence,
                        'position_rel': np.array([rel_pos_body[0], rel_pos_body[1], rel_pos_body[2]])
                    })

        return detections

class Controller:
    def __init__(self, mass):
        self.mass = mass
        self.kp_roll = 0.15
        self.kd_roll = 0.08
        self.kp_pitch = 0.15
        self.kd_pitch = 0.08
        self.kp_yaw = 0.15
        self.kd_yaw = 0.08

        self.kp_alt = 1.5
        self.kd_alt = 0.7

        self.target_height = 1.5 
        self.base_yaw = 0.0
        self.target_dist = 1.5

        # Obstacle Avoidance Parameters (APF)
        self.repulsive_gain = 0.5
        self.influence_radius = 1.5

    def get_repulsive_vector(self, drone_pos: np.ndarray, obstacles: List[Dict[str, Any]]) -> np.ndarray:
        """Calculates a repulsive vector from obstacles using Artificial Potential Fields."""
        repulsive_vec = np.array([0.0, 0.0, 0.0])
        for obs in obstacles:
            obs_pos = obs.get('position', np.array([0, 0, 0]))
            dist_vec = drone_pos - obs_pos
            distance = np.linalg.norm(dist_vec)
            
            if 0 < distance < self.influence_radius:
                # Potential field formula: U = k * (1/d - 1/R)^2
                # Force is grad(U)
                magnitude = self.repulsive_gain * (1.0/distance - 1.0/self.influence_radius) / (distance**2)
                repulsive_vec += (dist_vec / distance) * magnitude
        return repulsive_vec

    def compute_control_v2(self, current_att: np.ndarray, current_ang_vel: np.ndarray, detections: List[Dict[str, Any]], est_state: np.ndarray, obstacles: List[Dict[str, Any]] = None) -> tuple:
        """
        Calculates the control inputs (thrust, [roll_torque, pitch_torque, yaw_torque]) 
        based on current attitude and velocity.
        """
        if obstacles is None:
            obstacles = []

        target_roll = 0.0
        target_pitch = 0.0
        target_yaw = self.base_yaw

        # 1. Target-driven commands (Attractive)
        if detections:
            cam_z = detections[0].get('position_rel', np.array([0, 0, 0]))[0]
            cam_x = detections[0].get('position_rel', np.array([0, 0, 0]))[1]
            target_roll = -cam_x * 0.2
            target_pitch = -(self.target_dist - cam_z) * 0.2

        # 2. Obstacle-driven commands (Repulsive)
        rep_vec = self.get_repulsive_vector(est_state[:3], obstacles)
        # Map repulsion to roll/pitch adjustments (Body-frame injection)
        target_roll += rep_vec[1] * 0.5
        target_pitch += rep_vec[0] * 0.5

        # 3. PID Control loop
        error_roll = target_roll - current_att[0]
        error_pitch = target_pitch - current_att[1]
        error_yaw = target_yaw - current_att[2]

        roll_torque = self.kp_roll * error_roll - self.kd_roll * current_ang_vel[0]
        pitch_torque = self.kp_pitch * error_pitch - self.kd_pitch * current_ang_vel[1]
        yaw_torque = self.kp_yaw * error_yaw - self.kd_yaw * current_ang_vel[2]
        
        error_alt = self.target_height - est_state[2] # use z from state
        est_vel_z = est_state[5]
        accel_alt = (self.kp_alt * error_alt) - (self.kd_alt * est_vel_z)
        total_thrust = self.mass * (G + accel_alt)

        return total_thrust, np.array([roll_torque, pitch_torque, yaw_torque])

    def update(self, drone: Drone6DOF, detections: List[Dict[str, Any]], est_state: np.ndarray, dt: float, obstacles: List[Dict[str, Any]] = None):
        """Maintains backwards compatibility for the simulator."""
        thrust, torques = self.compute_control_v2(drone.att, drone.ang_vel, detections, est_state, obstacles)
        drone.apply_control(thrust, torques)

class ClosedLoopSimulator:
    def __init__(self):
        self.drone = Drone6DOF(dt=0.02)
        self.pipeline = VisualPipeline()
        self.objects = [{'pos': np.array([2.0, 0.0, 1.5]), 'label': 'target_drone'}]
        self.obstacles = [{'position': np.array([1.0, 0.5, 1.5])}]
        self.controller = Controller(MASS)
        
        # Sensor Fusion: Kalman Filter for Position and Velocity [x, y, z, vx, vy, vz]
        self.kf = KalmanFilterMulti(dt=0.02, process_noise=0.01, measurement_noise=0.5)
        
        self.dt = 0.02

    def run(self, steps=500):
        print("=== Starting Closed-Loop Simulation with Obstacle Avoidance ===")
        print(f"Target position (Ground Truth): {self.objects[0]['pos']}")
        print(f"Obstacle position: {self.obstacles[0]['position']}")
        print(f"Initial Drone pos: {np.round(self.drone.pos, 2)}\n")

        for step in range(steps):
            # 1. Physical update (Ground Truth)
            self.drone.step()

            # 2. Capture Noisy Sensor Data (Simulated IMU/GPS)
            sensor_data = self.drone.get_sensor_data(noise_level=0.1)
            noisy_pos = sensor_data['pos']

            # 3. Sensor Fusion: Predict and Update
            self.kf.predict()
            self.kf.update(noisy_pos)
            est_state = self.kf.get_state()

            # 4. Vision-based detection (using ground truth position for the camera perspective)
            detections = self.pipeline.process_frame(
                self.drone.pos, 
                self.drone.att, 
                self.drone.vel, 
                self.drone.ang_vel, 
                self.objects
            )
            
            # 5. Control Action (using estimated state and obstacles)
            self.controller.update(self.drone, detections, est_state, self.dt, self.obstacles)
            
            if step % 50 == 0:
                print(f"Step {step:03} | Detections: {len(detections)} | Pos (True): {np.round(self.drone.pos, 2)} | Pos (Est): {np.round(est_state[:3], 2)}")
            
            if np.isnan(self.drone.pos).any():
                print(f"\n[FAILURE] Simulation exploded at step {step}!")
                return

        print("\n=== Simulation Completed Successfully ===")

if __name__ == "__main__":
    sim = ClosedLoopSimulator()
    sim.run(500)
