import struct
import binascii
import time

class RobustUDPTransmitter:
    """
    Handles reliable command transmission over UDP.
    Implements: Sequence tracking, Checksums, and Command Framing.
    """
    def __init__(self, target_ip: str, target_port: int):
        self.target_addr = (target_ip, target_port)
        self.seq = 0
        # We'll use a simplified protocol for demonstration
        # [SEQ(1)][CMD_TYPE(1)][PAYLOAD_LEN(1)][PAYLOAD(N)][CRC16(2)]
        self.header_format = "!BBB" 
        self.crc_format = "!H"

    def send(self, cmd_type: int, payload: bytes):
        self.seq = (self.seq + 1) % 256
        header = struct.pack(self.header_format, self.seq, cmd_type, len(payload))
        packet_no_crc = header + payload
        crc = binascii.crc32(packet_no_crc) & 0xFFFF
        packet = packet_no_crc + struct.pack(self.crc_format, crc)
        
        # In real implementation: socket.sendto(packet, self.target_addr)
        return packet

class RobustUDPReceiver:
    """
    Handles robust packet reception and validation.
    """
    def __init__(self):
        self.received_buffer = []

    def process_packet(self, raw_data: bytes):
        if len(raw_data) < 5:
            return None
            
        # Extract header
        seq, cmd_type, length = struct.unpack("!BBB", raw_data[0:3])
        
        # Check payload and CRC
        if len(raw_data) < 5 + length + 2:
            return None
            
        payload = raw_data[3:3+length]
        received_crc = struct.unpack("!H", raw_data[3+length:5+length])[0]
        
        calc_crc = binascii.crc32(raw_data[0:3+length]) & 0xFFFF
        if calc_crc != received_crc:
            return None # CRC Mismatch
            
        return {"seq": seq, "type": cmd_type, "payload": payload}
