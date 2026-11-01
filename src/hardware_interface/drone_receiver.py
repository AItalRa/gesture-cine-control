import struct
from communication_real_world.protocol import DroneCommandPacket

class DroneReceiver:
    """
    Component residing on the drone's microcontroller.
    Receives binary packets and converts them back to control signals.

    Addressing (optional): if the node's own address (Address) is set,
    only frames addressed to it are accepted (exactly, to the whole type, or broadcast),
    as well as v1 frames without addresses. Foreign frames are dropped and counted in dropped_foreign.
    """
    def __init__(self, address=None):
        self.received_commands = []
        self.address = address
        self.dropped_invalid = 0   # broken CRC / foreign sync word / truncated data
        self.dropped_foreign = 0   # addressed to another node

    def process_raw_data(self, raw_data: bytes):
        packet = DroneCommandPacket.unpack(raw_data)
        if packet is None:
            self.dropped_invalid += 1
            return False
        if self.address is not None and not packet.is_for(self.address):
            self.dropped_foreign += 1
            return False
        self.received_commands.append(packet)
        return True

    def get_next_command(self):
        if not self.received_commands:
            return None
        return self.received_commands.pop(0)
