import numpy as np
from hardware_interface.simulator import SimulatorInterface
from vision_engine.ekf import EKF9DOF
from vision_engine.pid_control import PIDController

class AutonomousAgent:
    def __init__(self, dt: float):
        self.dt = dt
        self.hardware = SimulatorInterface(dt=dt)
        self.ekf = EKF9DOF()
        
        # PID Controllers
        self.pid_x = PIDController(kp=0.2, ki=0.0, kd=0.1)
        self.pid_y = PIDController(kp=0.2, ki=0.0, kd=0.1)
        self.pid_z = PIDController(kp=2.5, ki=0.5, kd=0.3)
        self.pid_att_x = PIDController(kp=0.15, ki=0.05, kd=0.05)
        self.pid_att_y = PIDController(kp=0.15, ki=0.05, kd=0.05)

        # APF Parameters
        self.rho_0 = 2.0   # Influence distance (m)
        self.eta = 5.0     # Repulsion gain

    def get_repulsive_force(self, current_pos: np.ndarray, obstacles: list) -> np.array:
        force = np.array([0.0, 0.0, 0.0])
        for obs in obstacles:
            obs_pos = np.array(obs["position"])
            radius = obs["radius"]
            dist_vec = current_pos - obs_pos
            distance = np.linalg.norm(dist_vec) - radius
            
            if 0 < distance < self.rho_0:
                # Avoidance force proportional to inverse square of distance
                force += self.eta * (1.0/distance - 1.0/self.rho_0) * (1.0 / (distance**2 + 0.01)) * (dist_vec / np.linalg.norm(dist_vec))
            elif distance <= 0:
                force += self.eta * 10.0 * (dist_vec / np.linalg.norm(dist_vec))
        return force

    def run_mission(self, target_pos: np.array, duration: float):
        print(f"--- Dynamic Mission Started ---")
        print(f"Target Position: {target_pos}\n")
        
        total_steps = int(duration / self.dt)
        
        for step in range(total_steps):
            # 1. Update Physics (Simulation)
            self.hardware.step()

            # 2. Sensing & EKF (Brain)
            sensor_data = self.hardware.get_sensor_data()
            self.ekf.predict(self.dt, sensor_data["imu_accel"], sensor_data["ang_vel"])
            self.ekf.update_position(sensor_data["pos"])
            est_pos, _, est_att = self.ekf.get_state()

            # 3. Obstacle Avoidance (Reflex)
            obstacles = sensor_data.get("obstacles", [])
            repulsive_force = self.get_repulsive_force(est_pos, obstacles)
            
            # We offset the target slightly to create a path clearance. 
            # In more advanced versions, we'd use vector sum or goal attraction.
            effective_target = target_pos + (repulsive_force * 0.8)

            # 4. Control Loop (PID)
            target_pitch = self.pid_x.compute(est_pos[0], effective_target[0], self.dt, output_clamp=0.5)
            target_roll = -self.pid_y.compute(est_pos[1], effective_target[1], self.dt, output_clamp=0.5)
            cmd_pitch_torque = self.pid_att_x.compute(est_att[1], target_pitch, self.dt, output_clamp=5.0)
            cmd_roll_torque = self.pid_att_y.compute(est_att[0], target_roll, self.dt, output_clamp=5.0)
            cmd_thrust = self.pid_z.compute(est_pos[2], target_pos[2], self.dt) + (self.hardware.mass * 9.81)

            # Apply
            self.hardware.apply_control(thrust=cmd_thrust, moments=[cmd_roll_torque, cmd_pitch_torque, 0.0])

            # Logging
            if step % 25 == 0:
                print(f"T:{step*self.dt:4.1f}s | Pos:{est_pos} | Force:{np.linalg.norm(repulsive_force):.2f}")

        print("\n--- Mission Completed ---")

if __name__ == "__main__":
    dt = 0.02
    agent = AutonomousAgent(dt=dt)
    
    target = np.array([5.0, 5.0, 2.0])
    # Add a dynamic obstacle moving across the path
    obs_pos = np.array([2.5, 0.0, 2.0])
    obs_vel = np.array([0.5, 0.8, 0.0]) # Moves toward the target path
    obstacle_radius = 1.0

    print(f"Adding dynamic obstacle at {obs_pos} with velocity {obs_vel}")
    agent.hardware.add_obstacle(obs_pos, obstacle_radius, velocity=obs_vel)

    agent.run_mission(target, duration=15.0)
