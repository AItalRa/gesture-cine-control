import random
import time
from typing import Any, Callable

class NetworkSimulator:
    """Callback-based network simulator with packet loss and latency."""
    def __init__(self, packet_loss_rate: float = 0.1, latency_range: tuple = (0.01, 0.05)):
        self.packet_loss_rate = packet_loss_rate
        self.min_latency, self.max_latency = latency_range
        self.queue = []

    def send(self, data: bytes, callback: Callable[[bytes], None]):
        if random.random() < self.packet_loss_rate:
            return
        latency = random.uniform(self.min_latency, self.max_latency)
        time.sleep(latency)
        callback(data)

    def clear_queue(self):
        self.queue = []
