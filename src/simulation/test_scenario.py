import numpy as np
from drone_simulator import DroneSimulator, Target, Obstacle

def run_scenario():
    # dt=0.1 for stability in this test
    sim = DroneSimulator(dt=0.1)
    
    # 1. Setup Environment
    target_pos = np.array([2.0, 2.0, 1.5])
    target_vel = np.array([-0.2, -0.2, 0.0])
    sim.set_target(target_pos, target_vel)
    
    obstacle_pos = np.array([1.0, 1.0, 1.5])
    obstacle_radius = 0.5
    sim.add_obstacle(obstacle_pos, obstacle_radius)

    print("--- Starting Scenario: Cascaded Control (PID-based) ---")
    print(f"Target starting at {target_pos}")
    print(f"Obstacle at {obstacle_pos}, radius {obstacle_radius}")
    print("-" * 50)

    # --- CONTROLLER GAINS ---
    # Position (Outer Loop) -> Desired Attitude
    kp_pos = 0.5        # Position gain (maps error to desired angle)
    kd_pos = 0.2        # Position damping (maps error to desired angle rate)
    kp_alt = 10.0       # Altitude gain
    kd_alt = 5.0        # Altitude damping

    # Attitude (Inner Loop) -> Moments
    kp_att = 0.5        # Angle gain
    kd_att = 0.2        # Angular velocity damping

    max_thrust = 3.0 * sim.mass * 9.81
    min_thrust = 0.5 * sim.mass * 9.81
    max_moments = 0.05   # Tightening moment limits for stability in simulation

    # State trackers for PID
    prev_error_xy = np.zeros(2)

    for step in range(100):
        # 1. Get Sensor Data
        sensor_data = sim.get_sensor_data(noise_level=0.02)
        
        if sim.is_crashed:
            print(f"CRASHED/IMPACT at step {step}! Position: {sim.pos}")
            break
        
        # 2. Processing (The Brain)
        current_pos = sensor_data['pos']
        target_det = sensor_data.get('target_detection')
        
        # Target detected?
        if target_det and target_det['confidence'] > 0.5:
            target_pos_sensor = target_det['position']
            
            # --- OUTER LOOP (Position to Attitude) ---
            error_xy = target_pos_sensor[:2] - current_pos[:2]
            # Desired roll/pitch (simple P-control on angle)
            desired_att_xy = error_xy * kp_pos 
            # Clamp desired tilt to reasonable limits (approx 20 degrees in rads)
            max_tilt = np.deg2rad(25)
            desired_att_xy = np.clip(desired_att_xy, -max_tilt, max_tilt)

            # --- INNER LOOP (Attitude to Moments) ---
            att_error = desired_att_xy - sensor_data['att'][:2] # roll, pitch error
            # We also add damping to the attitude control loop (Rate-PID)
            att_error_vel = -sensor_data['ang_vel'][:2] # d(angle)/dt
            
            # Moment calculation (P-controller on angle + D-term for rate)
            moments_xy = (att_error * kp_att) + (att_error_vel * kd_att)
            moments_xy = np.clip(moments_xy, -max_moments, max_moments)

            # --- VERTICAL CONTROL (Thrust) ---
            error_z = target_pos_sensor[2] - current_pos[2]
            # Correction for tilt: divide by cos(tilt) essentially? 
            # In simulation, thrust is always vertical. We need to counteract gravity + the tilt's effect.
            # Total needed thrust in Z-body frame would be roughly gravity / cos(tilt).
            # Let's use a simpler approach: constant compensation + error.
            thrust = (sim.mass * 9.81) + (error_z * kp_alt) - (sensor_data['vel'][2] * kd_alt)
            # As tilt increases, we need more thrust to maintain Z. 
            # Magnitude of vertical component is T * cos(tilt). 
            # If we want to maintain Z, we need T_total = gravity / cos(tilt).
            # But here we just treat it as a PID. To compensate for tilt, 
        else:
            # If target lost, hover
            target_pos_sensor = current_pos # Assume we want to stay where we are
            att_error = -sensor_data['att'][:2]
            moments_xy = att_error * kp_att 
            thrust = sim.mass * 9.81

        # Apply final control
        moments_final = np.array([moments_xy[0], moments_xy[1], 0.0])
        sim.apply_control(thrust=np.clip(thrust, min_thrust, max_thrust), moments=moments_final)

        # 3. Physics step
        sim.step()

        if step % 10 == 0:
            print(f"Step {step:03} | Pos: {current_pos.round(2)} | Target: {target_pos_sensor.round(2)}")

    print("-" * 50)
    print("Scenario Completed.")

if __name__ == "__main__":
    run_scenario()
