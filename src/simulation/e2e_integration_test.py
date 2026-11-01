import numpy as np
from simulator.drone import Drone as Drone6DOF
from simulation.closed_loop_sim import Controller, VisualPipeline, MASS, G
from simulator.network_sim import NetworkSimulator
from communication_real_world.protocol import DroneCommandPacket
from communication_real_world.payloads import ControlPayload
from simulator.filters import KalmanFilterMulti

class E2EIntegrationTest:
    def __init__(self):
        # 1. Hardware/Environment Setup
        self.drone = Drone6DOF(dt=0.02)
        # Simulate a wireless link with noise and latency
        self.network = NetworkSimulator(packet_loss_rate=0.1, latency_range=(0.01, 0.05))
        self.pipeline = VisualPipeline()
        self.controller = Controller(MASS)
        
        # 2. State Management
        self.seq_counter = 0
        self.kf = KalmanFilterMulti(dt=0.02, process_noise=0.01, measurement_noise=0.5)

        # Setup detection/objects (Target in front)
        self.objects = [{'pos': np.array([2.0, 0.0, 1.5]), 'label': 'target_drone'}]
        self.obstacles = [{'position': np.array([1.0, 0.5, 1.5])}]

    def drone_receiver_callback(self, packet_data: bytes):
        """Simulates the drone receiving and processing a command from the network."""
        packet = DroneCommandPacket.unpack(packet_data)
        if not packet:
            return

        # Unpack the command payload (the physical parameters)
        control_payload = ControlPayload.unpack(packet.payload)
        if not control_payload:
            return

        # Apply the command to the drone (Simulating the onboard Flight Controller)
        self.drone.apply_control(
            control_payload.thrust, 
            np.array([control_payload.roll, control_payload.pitch, control_payload.yaw])
        )

    def run_simulation(self, steps=500):
        print("=== Starting E2E Integration Test (Digital Twin Loop) ===")
        print(f"Protocol: DroneCommandPacket -> {ControlPayload.__name__}")
        print(f"Network Conditions: Loss={self.network.packet_loss_rate*100}%, Latency=({self.network.min_latency}, {self.network.max_latency})\n")

        for step in range(steps):
            # --- 1. PHYSICAL STEP (The Body / Ground Truth) ---
            self.drone.step()

            # --- 2. SENSOR STEP (The Sensors) ---
            sensor_data = self.drone.get_sensor_data(noise_level=0.1)
            noisy_pos = sensor_data['pos']

            # 3. SENSOR FUSION (The Brain - Localizing the Body)
            self.kf.predict()
            self.kf.update(noisy_pos)
            est_state = self.kf.get_state()

            # --- 3. BRAIN STEP (The Brain / Mobile Node)
            # a. Vision processing: Extract target from camera view
            detections = self.pipeline.process_frame(self.drone.pos, self.drone.att, self.drone.vel, self.drone.ang_vel, self.objects)
            
            # b. Decision Making: Compute control values (using the refined controller method)
            # We pass current drone attitude and angular velocity to mimic real sensors.
            # The controller calculates what the thrust/torques SHOULD be.
            thrust, torques = self.controller.compute_control_v2(
                current_att=self.drone.att, 
                current_ang_vel=self.drone.ang_vel, 
                detections=detections, 
                est_state=est_state, 
                obstacles=self.obstacles
            )

            # c. Packaging: Wrap the decision in a protocol-compliant packet
            cmd_payload = ControlPayload(
                roll=torques[0], 
                pitch=torques[1], 
                yaw=torques[2], 
                thrust=thrust
            )
            packet = DroneCommandPacket(seq=self.seq_counter % 256, cmd_type=0xF1, payload=cmd_payload.pack())
            self.seq_counter += 1

            # d. Transmission: Send via simulated wireless network
            self.network.send(packet.pack(), self.drone_receiver_callback)

            if step % 50 == 0:
                print(f"Step {step:03} | Pos (True): {np.round(self.drone.pos, 2)} | Pos (Est): {np.round(est_state[:3], 2)}")


            if np.isnan(self.drone.pos).any():
                print(f"\n[FAILURE] Simulation exploded at step {step}!")
                return

        print("\n=== E2E Simulation Completed Successfully ===")
        print(f"Final Position: {np.round(self.drone.pos, 2)}")

if __name__ == "__main__":
    test = E2EIntegrationTest()
    test.run_simulation(500)
