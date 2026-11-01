import random
import time
from typing import Any, Callable

class NetworkSimulator:
    """
    Simulates unreliable network conditions (Packet Loss and Jitter/Latency).
    Used for testing the robustness of the communication protocol.
    """
    def __init__(self, packet_loss_rate: float = 0.1, latency_range: tuple = (0.01, 0.05)):
        """
        Args:
            packet_loss_rate: Probability (0.0 to 1.0) of a packet being lost.
            latency_range: Tuple (min_latency, max_latency) in seconds.
        """
        self.packet_loss_rate = packet_loss_rate
        self.min_latency, self.max_latency = latency_range
        self.queue = []

    def send(self, data: bytes, callback: Callable[[bytes], None]):
        """
        Simulates sending a packet over an unreliable network.
        The callback is triggered after the simulated delay.
        """
        # 1. Check for packet loss
        if random.random() < self.packet_loss_rate:
            # Packet dropped!
            return

        # 2. Calculate latency/jitter
        latency = random.uniform(self.min_latency, self.max_latency)
        
        # 3. Schedule the delivery (simplified for simulation purposes)
        # In a real async environment, we would use asyncio.sleep(latency)
        # For this synchronous simulation script, we'll simulate it by scheduling.
        self._schedule_delivery(data, latency, callback)

    def _schedule_delivery(self, data: bytes, latency: float, callback: Callable[[bytes], None]):
        # In a real simulator with loops, we'd use an event loop or time-based buffer.
        # For now, we will just execute it directly to show functionality 
        # but delay the call if this were a real system.
        time.sleep(latency) 
        callback(data)

    def clear_queue(self):
        """Clears any pending messages (if implemented with a real queue)."""
        self.queue = []

# Note: For the purpose of our flight simulation loop (which is synchronous), 
# we will refine this to be non-blocking if needed.
