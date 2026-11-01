import numpy as np
from drone_simulator import DroneSimulator
from vision_engine.ekf import EKF9DOF

def test_position_only():
    print("\n--- Testing Position-Only Update (No Velocity) ---")
    dt = 0.1
    sim = DroneSimulator(dt=dt)
    ekf = EKF9DOF()

    # Set thrust to hover
    hover_thrust = sim.mass * 9.81
    
    print(f"{'Step':<6} | {'Truth Pos (Z)':<15} | {'EKF Pos (Z)':<15} | {'Error (m)':<10}")
    print("-" * 55)

    for i in range(50):
        sim.apply_control(thrust=hover_thrust, moments=np.array([0, 0, 0]))
        sim.step()

        # IMU sensor (no gravity in accel_w)
        obs = sim.get_sensor_data(noise_level=0.02)
        accel_body = obs['imu_accel'] # This is (gravity_force / mass) + noise
        gyro_body = obs['ang_vel']

        ekf.predict(dt, accel_body, gyro_body)
        # ONLY update position to see if it's stable.
        ekf.update_position(obs['pos'])

        print(f"{i+1:<6} | {sim.pos[2]:15.4f} | {ekf.x[2]:15.4f} | {abs(sim.pos[2]-ekf.x[2]):10.4f}")

if __name__ == "__main__":
    test_position_only()

