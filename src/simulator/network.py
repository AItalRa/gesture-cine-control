import random
import time
import collections

class NetworkSimulator:
    def __init__(self, latency_ms=50, jitter_ms=10, packet_loss_rate=0.05):
        self.latency = latency_ms / 1000.0
        self.jitter = jitter_ms / 1000.0
        self.packet_loss_rate = packet_loss_rate
        
        # Queue of packets: (arrival_time, packet)
        self.queue = collections.deque()

    def send(self, packet, current_time):
        """
        Sends a packet with simulated latency, jitter, and loss.
        """
        # Check for packet loss
        if random.random() < self.packet_loss_rate:
            return # Packet is lost

        # Calculate arrival time with jitter
        arrival_delay = self.latency + random.uniform(0, self.jitter)
        arrival_time = current_time + arrival_delay
        
        self.queue.append((arrival_time, packet))
        # Sort queue by arrival time to ensure correct order
        # A simple way to keep it sorted if packets are sent chronologically
        # is to rely on the fact that arrival_time is non-decreasing for a fixed latency.
        # However, with jitter, we might need to sort.
        # For small number of packets, sorting is fine.
        self.queue = collections.deque(sorted(self.queue, key=lambda x: x[0]))

    def receive(self, current_time):
        """
        Returns a list of packets that have arrived by current_time.
        """
        received_packets = []
        while self.queue and self.queue[0][0] <= current_time:
            _, packet = self.queue.popleft()
            received_packets.append(packet)
        return received_packets

