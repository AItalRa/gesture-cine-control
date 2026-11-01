import numpy as np
import time
from drone_simulator import Drone6DOF
from vision_engine.ekf import EKF9DOF
from control.pid_controller import PIDController

def run_closed_loop_simulation():
    # Simulation parameters
    dt = 0.02  # 50Hz control loop frequency
    sim_duration = 10.0  # seconds
    total_steps = int(sim_duration / dt)

    # Initialize Hardware/Software
    sim = Drone6DOF(dt=dt) # Error in class name: it should be Drone6DOF
    # Wait, let me check the simulator code again. It's Drone6DOF.
    
    # Correcting class name usage in my thought process
    sim = Drone6DOF(dt=dt)
    ekf = EKF9DOF()

    # Controllers
    # 1. Altitude Controller (Vertical position)
    # Needs to overcome gravity. If the PID outputs total thrust:
    # Output = Kp*e + Ki*integral + Kd*derivative. 
    # At hover (e=0, derivative=0), we need thrust = mass * g.
    # So we can either: 
    #   A) Setpoint = mass*g + Kp*e... (not intuitive)
    #   B) Use a feedforward term: thrust = hover_thrust + PID_output
    # We'll go with B.
    hover_thrust = sim.mass * 9.81
    altitude_pid = PIDController(kp=50.0, ki=10.0, kd=15.0, output_limits=(-hover_thrust, hover_thrust * 2))
    # Wait, if we use Feedforward, the PID should only handle the delta. 
    # Let's rethink: output = hover_thrust + pid_output. 
    # If error is 0, output should be hover_thrust. So pid_output = 0 at steady state.
    # This is better for tuning.

    # 2. Attitude Controllers (Roll, Pitch)
    # Moments: p, q, r.
    roll_pid = PIDController(kp=0.1, ki=0.01, kd=0.05, output_limits=(-0.05, 0.05))
    pitch_pid = PIDController(kp=0.1, ki=0.01, kd=0.05, output_limits=(-0.05, 0.05))
    yaw_pid = PIDController(kp=0.1, ki=0.01, kd=0.05, output_limits=(-0.05, 0.05))

    print(f"{'Step':<6} | {'Z (Truth)':<10} | {'Z (EKF)':<10} | {'Roll (Truth)':<10} | {'Pitch (Truth)':<10}")
    print("-" * 60)

    for step in range(total_steps):
        # 1. Simulation Step (Physics)
        sim.step()

        # 2. Sense (EKF Update)
        obs = sim.get_sensor_data(noise_level=0.01)
        # EKF Predict (IMU data from sensor)
        ekf.predict(dt, obs['imu_accel'], obs['ang_vel'])
        # EKF Update (Position/Attitude measurements)
        ekf.update_position(obs['pos'])
        # Note: We haven't implemented update_attitude or update_velocity in this simple test.
        # Let's add them if needed, but position update already helps Z.

        # Get estimated state from EKF
        est_pos, est_vel, est_att = ekf.get_state()

        # 3. Control (PID)
        # Target: Position [0, 0, 1.5] and Attitude [0, 0, 0]
        z_setpoint = 1.5
        
        # Altitude control: thrust = hover_thrust + altitude_pid(error)
        # We adjust the error based on setpoint. Since we want altitude_pid to output 0 at hover:
        # However, current PID uses error = setpoint - measurement.
        # If we use 'thrust = hover_thrust + altitude_pid.update(z_setpoint, dt)', then at error=0, output is 0.
        # This is perfect.
        altitude_delta = altitude_pid.update(est_pos[2], dt)
        total_thrust = hover_thrust + altitude_delta

        # Attitude control: moments[0]=roll, moments[1]=pitch, moments[2]=yaw
        # Need to map Euler angles correctly. 
        # In simulator, att is [phi (roll), theta (pitch), psi (yaw)]
        # But EKF code: roll=phi, pitch=theta, yaw=psi. 
        # We assume the control works on body frame moments (p, q, r).
        # For a quadcopter: 
        # roll_moment = pid.update(phi)
        # pitch_moment = pid.update(theta)
        # yaw_moment = pid.update(psi)
        roll_m = roll_pid.update(est_att[0], dt)
        pitch_m = pitch_pid.update(est_att[1], dt)
        yaw_m = yaw_pid.update(est_att[2], dt)
        moments = np.array([roll_m, pitch_m, yaw_m])

        # Apply Control
        sim.apply_control(thrust=total_thrust, moments=moments)

        # 4. Log Output
        if step % 10 == 0:
            print(f"{step:<6} | {sim.pos[2]:10.4f} | {est_pos[2]:10.4f} | {sim.att[0]:10.4f} | {sim.att[1]:10.4f}")
        
        if sim.is_crashed:
            print(f"CRASHED at step {step}")
            break

if __name__ == "__main__":
    run_closed_loop_simulation()
