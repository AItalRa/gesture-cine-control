import struct
from communication_real_world.payloads import FeedbackPayload
from communication_real_world.protocol import DroneCommandPacket

class MobileTransmitter:
    """
    Component responsible for converting high-level commands 
    into binary packets for transmission.

    Addressing (optional): if src and/or dst are set (communication_real_world.addressing.Address),
    addressed v2 frames (sync 0xAA56) are produced; without addresses — the previous v1 frames (0xAA55).
    """
    def __init__(self, protocol_class, src=None, dst=None):
        self.protocol_class = protocol_class
        self.sequence_number = 0
        self.src = src
        self.dst = dst

    def send_command(self, cmd_type, payload: bytes) -> bytes:
        self.sequence_number = (self.sequence_number + 1) % 256
        if self.src is None and self.dst is None:
            packet = self.protocol_class(self.sequence_number, cmd_type, payload)
        else:
            packet = self.protocol_class(self.sequence_number, cmd_type, payload, src=self.src, dst=self.dst)
        return packet.pack()

    def pack_thrust(self, value: float) -> bytes:
        payload = struct.pack('f', float(value))
        return self.send_command(DroneCommandPacket.CMD_SET_THRUST, payload)

    def pack_action(self, action_id: int) -> bytes:
        payload = struct.pack('B', action_id)
        return self.send_command(DroneCommandPacket.CMD_SET_ACTION, payload)

    def pack_mode_change(self, mode_id: int) -> bytes:
        payload = struct.pack('B', mode_id)
        return self.send_command(DroneCommandPacket.CMD_MODE_CHANGE, payload)

    def pack_feedback(self, command: dict) -> bytes:
        """A FEEDBACK command of the node (e.g. ``VisionProcessor`` COMMAND_MODE_ENTERED ``['feedback']``) → CMD_FEEDBACK frame."""
        return self.send_command(DroneCommandPacket.CMD_FEEDBACK, FeedbackPayload.from_command(command).pack())
