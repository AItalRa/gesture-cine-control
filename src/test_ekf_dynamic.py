import numpy as np
from vision_engine.ekf import EKF9DOF

def test_ekf_dynamic():
    ekf = EKF9DOF()
    dt = 0.01
    
    # Simulate constant acceleration in X direction: 2 m/s^2
    # Gravity is [0, 0, -9.81] in world frame.
    # Sensor should read: accel_body = R^T * (accel_world - gravity_vec)
    # If drone is level (R=I), accel_body = [2, 0, -9.81]
    
    accel_body = np.array([2.0, 0.0, -9.81])
    gyro = np.array([0.0, 0.0, 0.1]) # small rotation
    
    # For truth tracking (what the real physics would do)
    true_pos = np.array([0.0, 0.0, 0.0])
    true_vel = np.array([0.0, 0.0, 0.0])
    
    print(f"{'Step':<5} | {'Est_Pos_X':<10} | {'Est_Vel_X':<10} | {'True_Pos_X':<10}")
    print("-" * 45)

    for i in range(100):
        # 1. Predict (IMU)
        ekf.predict(dt, accel_body, gyro)
        
        # 2. Simulate truth physics (to compare)
        true_vel += accel_body[:3] * dt # This is a simplification, not 6DOF physics
        # (In real life we'd use the full physics engine, but this is a unit test)
        # Let's just simulate the update with position measurements.
        true_pos += true_vel * dt
        
        # 3. Update (Position measurement - e.g., GPS/Vision)
        # We simulate a sensor that is accurate to within 0.1m
        z = true_pos + np.random.normal(0, 0.1, 3)
        ekf.update_position(z)
        
        est_pos, est_vel, _ = ekf.get_state()
        
        if i % 10 == 0:
            print(f"{i:<5} | {est_pos[0]:10.4f} | {est_vel[0]:10.4f} | {true_pos[0]:10.4f}")

if __name__ == "__main__":
    test_ekf_dynamic()
