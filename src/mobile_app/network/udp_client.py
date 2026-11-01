import socket
import struct
import time

class UDPClient:
    """
    Handles high-speed UDP communication from Mobile App to Drone.
    Optimized for minimal latency.
    """
    def __init__(self, target_ip: str, target_port: int):
        self.target_addr = (target_ip, target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False) # Non-blocking for real-time performance

    def send_command(self, cmd_type: int, payload: bytes):
        """
        Wraps payload in the defined protocol and sends via UDP.
        """
        # Simple protocol: [Type(1)][PayloadLen(1)][Payload(N)]
        header = struct.pack('BB', cmd_type, len(payload))
        packet = header + payload
        self.sock.sendto(packet, self.target_addr)

    def close(self):
        self.sock.close()

