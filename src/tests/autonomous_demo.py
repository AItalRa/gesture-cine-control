import numpy as np
from hardware_interface.simulator import SimulatorInterface
from vision_engine.ekf import EKF9DOF
from vision_engine.pid_control import PIDController

class AutonomousAgent:
    def __init__(self, dt: float):
        self.dt = dt
        # Using the SimulatorInterface to decouple logic from physics engine
        self.hardware = SimulatorInterface(dt=dt)
        self.ekf = EKF9DOF()
        
        # Outer Loop: Position PID (Generates target angles in radians)
        self.pid_x = PIDController(kp=0.15, ki=0.0, kd=0.05) # Target Pitch
        self.pid_y = PIDController(kp=0.15, ki=0.0, kd=0.05) # Target Roll
        self.pid_z = PIDController(kp=1.8, ki=0.5, kd=0.2) # Thrust (Scaled for 0.15kg)
        
        # Inner Loop: Attitude PID (Generates torques to reach target angles)
        self.pid_att_x = PIDController(kp=0.1, ki=0.05, kd=0.02) # Pitch torque
        self.pid_att_y = PIDController(kp=0.1, ki=0.05, kd=0.02) # Roll torque

        # Obstacle Avoidance Parameters (APF)
        self.rho_0 = 1.5   # Influence distance (m)
        self.eta = 2.0     # Repulsion gain

    def get_repulsive_force(self, current_pos: np.ndarray, obstacles: list) -> np.array:
        """Calculates repulsive force vector using Artificial Potential Field (APF)."""
        force = np.array([0.0, 0.0, 0.0])
        for obs in obstacles:
            obs_pos = np.array(obs["position"])
            radius = obs["radius"]
            
            # Vector from obstacle to drone
            dist_vec = current_pos - obs_pos
            distance = np.linalg.norm(dist_vec) - radius # Distance to surface
            
            if 0 < distance < self.rho_0:
                # Repulsive force formula
                force += self.eta * (1.0/distance - 1.0/self.rho_0) * (1.0 / (distance**2)) * (dist_vec / np.linalg.norm(dist_vec))
            elif distance <= 0:
                # Collision/Too close - strong push-back
                force += self.eta * 10.0 * (dist_vec / np.linalg.norm(dist_vec))
        return force

    def run_mission(self, target_pos: np.array, duration: float):
        print(f"--- Mission Started ---")
        print(f"Target Position: {target_pos}\n")
        
        total_steps = int(duration / self.dt)
        
        for step in range(total_steps):
            # 1. Simulate Drone Physics (The environment moves)
            self.hardware.step()

            # 2. Get Sensor Measurement (The "Eye")
            sensor_data = self.hardware.get_sensor_data()
            # 3. EKF State Estimation (The "Brain")
            self.ekf.predict(self.dt, sensor_data["imu_accel"], sensor_data["ang_vel"])
            self.ekf.update_position(sensor_data["pos"])
            est_pos, est_vel, est_att = self.ekf.get_state()

            # 4. Obstacle Avoidance (The "Reactive Layer")
            obstacles = sensor_data.get("obstacles", [])
            repulsive_force = self.get_repulsive_force(est_pos, obstacles)
            
            # Add repulsion to the target (effectively pushing the drone away from obstacle while aiming for target)
            # We limit the influence to keep it stable.
            effective_target = target_pos + (repulsive_force * 0.5)

            # B. Outer Loop: Calculate target angles from position error (using effective_target)
            target_pitch = self.pid_x.compute(est_pos[0], effective_target[0], self.dt, output_clamp=0.5)
            target_roll = -self.pid_y.compute(est_pos[1], effective_target[1], self.dt, output_clamp=0.5)
            
            # C. Inner Loop: Calculate torques to reach target angles
            cmd_pitch_torque = self.pid_att_x.compute(est_att[1], target_pitch, self.dt, output_clamp=5.0)
            cmd_roll_torque = self.pid_att_y.compute(est_att[0], target_roll, self.dt, output_clamp=5.0)
            
            # D. Vertical Control: Thrust (Z)
            cmd_thrust = self.pid_z.compute(est_pos[2], target_pos[2], self.dt)
            gravity_force = self.hardware.mass * 9.81
            cmd_thrust += gravity_force

            # Apply control to simulator: moments = [roll, pitch, yaw]
            self.hardware.apply_control(thrust=cmd_thrust, moments=[cmd_roll_torque, cmd_pitch_torque, 0.0])

            # 5. Log results
            if step % 20 == 0 or step == total_steps - 1:
                print(f"Time: {step*self.dt:4.1f}s | Est_Pos: [{est_pos[0]:5.2f}, {est_pos[1]:5.2f}, {est_pos[2]:5.2f}] | Target: [{target_pos[0]:4.1f}, {target_pos[1]:4.1f}, {target_pos[2]:4.1f}]")

        print("\n--- Mission Completed ---")

if __name__ == "__main__":
    # Setup
    dt = 0.02
    agent = AutonomousAgent(dt=dt)
    
    # MISSION: Move to target while an obstacle is in the path.
    target = np.array([3.0, 3.0, 2.0])
    obstacle_pos = np.array([1.5, 3.0, 2.0]) # Obstacle placed in the path of X
    obstacle_radius = 0.8

    print(f"Adding obstacle at {obstacle_pos}...")
    agent.hardware.add_obstacle(obstacle_pos, obstacle_radius)

    agent.run_mission(target, duration=15.0)
