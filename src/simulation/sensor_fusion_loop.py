import numpy as np
from drone_simulator import Drone6DOF
from vision_engine.ekf import EKF9DOF

def run_sensor_fusion_test():
    dt = 0.1
    sim = Drone6DOF(dt=dt)
    ekf = EKF9DOF()

    print(f"{'Step':<6} | {'Truth Pos (Z)':<15} | {'EKF Pos (Z)':<15} | {'Error (m)':<10}")
    print("-" * 55)

    # Upward thrust to cause movement in Z.
    climbing_thrust = 1.5 * sim.mass * 9.81 
    moments = np.array([0.05, 0.02, 0.0])

    for i in range(50):
        # 1. Apply control
        sim.apply_control(thrust=climbing_thrust, moments=moments)

        # 2. Step the physics
        sim.step()

        # --- SENSOR SIMULATION (FEEDING EKF) ---
        
        gravity_vec = np.array([0, 0, -9.81])
        # accel_w in simulator includes gravity: F = m*a => a = F/m.
        # We want to extract the "motion-only" acceleration from the sensor:
        a_motion = sim.accel_w - gravity_vec 
        
        R = sim._get_rotation_matrix()
        # The EKF assumes accel_body is the motion part (no gravity).
        accel_body = R.T @ a_motion 
        gyro_body = sim.ang_vel 

        # Add sensor noise
        noise_accel = np.random.normal(0, 0.1, 3)
        noise_gyro = np.random.normal(0, 0.01, 3)
        
        accel_body_noisy = accel_body + noise_accel
        gyro_body_noisy = gyro_body + noise_gyro

        # 3. Update EKF
        # Predict (IMU)
        ekf.predict(dt, accel_body_noisy, gyro_body_noisy)
        
        # Update (Vision/GPS sensor data)
        obs = sim.get_sensor_data(noise_level=0.05)
        ekf.update_position(obs['pos'])
        # We can also update velocity and attitude if the sensor provides them:
        ekf.update_velocity(obs['vel'])
        ekf.update_attitude(obs['att'])

        # 4. Print results
        truth_z = sim.pos[2]
        est_z = ekf.x[2]
        error_z = abs(truth_z - est_z)

        print(f"{i+1:<6} | {truth_z:15.4f} | {est_z:15.4f} | {error_z:10.4f}")

    print("-" * 55)
    print(f"Final Error (Z): {abs(sim.pos[2] - ekf.x[2]):.4f} m")

if __name__ == "__main__":
    run_sensor_fusion_test()
