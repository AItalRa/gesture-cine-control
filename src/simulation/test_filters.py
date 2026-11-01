import numpy as np
from filters import KalmanFilterMulti

def test_kf_convergence():
    print("=== Testing Multi-dimensional Kalman Filter Convergence ===")
    dt = 0.1
    steps = 200
    process_noise = 0.01
    measurement_noise = 0.5
    
    # True motion: constant velocity [1.0, -0.5, 0.2]
    true_vel = np.array([1.0, -0.5, 0.2])
    true_pos = np.array([0.0, 0.0, 0.0])
    
    kf = KalmanFilterMulti(dt=dt, process_noise=process_noise, measurement_noise=measurement_noise)
    
    # Initialize KF with 0 state
    kf.x = np.zeros((6, 1)) # [pos_x, pos_y, pos_z, vel_x, vel_y, vel_z]

    print(f"{'Step':<6} | {'True Pos':<25} | {'KF Pos':<25} | {'Error'}")
    print("-" * 75)

    for step in range(steps):
        # 1. Update ground truth (Physics)
        true_pos += true_vel * dt
        
        # 2. Generate noisy measurement
        measurement = true_pos + np.random.normal(0, np.sqrt(measurement_noise), 3)
        
        # 3. KF Predict and Update
        kf.predict()
        kf.update(measurement)
        
        # 4. Get state
        est_state = kf.get_state()
        est_pos = est_state[:3]
        
        # 5. Log-every-20 steps
        if step % 10 == 0 or step < 5:
            error = np.linalg.norm(true_pos - est_pos)
            print(f"{step:<6} | {str(np.round(true_pos, 2)):<25} | {str(np.round(est_pos, 2)):<25} | {error:.4f}")
        
        if step == steps - 1:
            print("-" * 75)
            print(f"Final Error (Position): {error:.4f}")
            print(f"Final Estimated Velocity: {np.round(est_state[3:], 2)}")
            print(f"True Velocity: {true_vel}")

if __name__ == "__main__":
    test_kf_convergence()
