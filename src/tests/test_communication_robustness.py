import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
import unittest
import time
from communication_real_world.protocol import DroneCommandPacket
from communication_real_world.payloads import PositionPayload, ControlPayload
from simulator.network_sim import NetworkSimulator

class TestCommunicationRobustness(unittest.TestCase):
    def setUp(self):
        self.net = NetworkSimulator(packet_loss_rate=0.1, latency_range=(0.01, 0.03))
        self.seq_counter = 0

    def test_packet_integrity(self):
        payload = PositionPayload(x=1.2, y=3.4, z=5.6)
        payload_bytes = payload.pack()
        packet = DroneCommandPacket(seq=self.seq_counter, cmd_type=0xF1, payload=payload_bytes)
        packed_data = packet.pack()
        unpacked_packet = DroneCommandPacket.unpack(packed_data)
        self.assertIsNotNone(unpacked_packet)
        self.assertEqual(unpacked_packet.seq, self.seq_counter)
        unpacked_payload = PositionPayload.unpack(unpacked_packet.payload)
        self.assertAlmostEqual(unpacked_payload.x, 1.2, places=5)
        self.assertAlmostEqual(unpacked_payload.y, 3.4, places=5)
        self.assertAlmostEqual(unpacked_payload.z, 5.6, places=5)

    def test_network_transmission(self):
        received_data = []
        def callback(data):
            received_data.append(data)
        for i in range(10):
            payload = ControlPayload(roll=0.1, pitch=0.2, yaw=0.3, thrust=1.0)
            packet = DroneCommandPacket(seq=i, cmd_type=0xF1, payload=payload.pack())
            self.net.send(packet.pack(), callback)
        self.assertTrue(len(received_data) <= 10)
        print(f"Sent 10 packets. Received {len(received_data)} due to simulated loss.")

if __name__ == "__main__":
    unittest.main()
