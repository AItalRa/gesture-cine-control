import time
import random
import numpy as np

class HardwareBridge:
    """
    Simulates the communication bridge between the Mobile Node (Smartphone)
    and the Drone hardware (via DJI SDK / UDP).
    """
    def __init__(self, latency_ms=50, jitter_ms=15, packet_loss_rate=0.02):
        self.latency = latency_ms / 1000.0
        self.jitter = jitter_ms / 1000.0
        self.packet_loss_rate = packet_loss_rate
        self.packet_queue = []

    def send_command(self, command, current_time):
        """Sends a command from Node to Drone."""
        if random.random() < self.packet_loss_rate:
            return # Packet lost
            
        arrival_time = current_time + self.latency + random.uniform(0, self.jitter)
        self.packet_queue.append((arrival_time, command))
        self.packet_queue.sort(key=lambda x: x[0])

    def receive_commands(self, current_time):
        """Returns commands that have arrived at the drone."""
        received = []
        while self.packet_queue and self.packet_queue[0][0] <= current_time:
            received.append(self.packet_queue.pop(0)[1])
        return received

    def send_telemetry(self, data, current_time):
        """Simulates telemetry data from Drone to Mobile Node."""
        # In a real system, this would be a UDP stream
        # Here we'll just assume the data is available for the 'VisionEngine'
        return data # Simplified for simulation
