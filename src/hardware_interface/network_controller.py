import struct
from communication_real_world.protocol import DroneCommandPacket
from typing import Any, Dict

class NetworkControllerError(Exception):
    """Custom exception for network or command protocol errors."""
    pass

class NetworkController:
    def __init__(self, protocol_class: type[DroneCommandPacket], src=None, dst=None):
        self.protocol = protocol_class
        self.last_sent_sequence = -1 # O4 packet counter
        # Sender/receiver addresses (Address) — optional; without them v1 frames are produced as before
        self.src = src
        self.dst = dst

    def convert_to_packet(self, intent_payload: Dict[str, Any]) -> bytes:
        """
        Takes a dict with a working intent (Vision Intent) and converts
        it into a binary packet suitable for the Main Core Board.
        """
        cmd_type = None
        payload = b''

        try:
            intent_type = intent_payload["intent_name"]

            if intent_type == "INTENT_ACTIVATE_TRACKING":
                # For ActiveTrack, pass the object ID and the scan mode type (int)
                object_id = int(intent_payload.get("target_id", 0))
                scan_mode = int(intent_payload.get("scan_mode", 1))
                # Packing two 32-bit integers: ObjectID + ScanMode
                payload = struct.pack('II', object_id, scan_mode)
                cmd_type = DroneCommandPacket.CMD_ACTIVE_TRACKER_CONTROL
            elif intent_type == "INTENT_INITIATE_FILE_BROWSE":
                # Command for accessing the built-in storage (eMMC/UFS)
                payload = struct.pack('B', 0x31) # Flag: START MEDIA BROWSING
                cmd_type = DroneCommandPacket.CMD_FILE_NAVIGATION
            elif intent_type == "INTENT_SYSTEM_DIAGNOSTIC":
                 # Send a diagnostics command for power consumption monitoring (PMU)
                payload = struct.pack('B', 0x10) # Flag: PDU DIAGNOSTICS REQUEST

            else:
                raise NetworkControllerError(f"Unknown or unsupported intent: {intent_type}")

        except (TypeError, ValueError) as e:
             raise NetworkControllerError(f"Failed to parse data for intent {intent_payload.get('intent_name')}: {e}")

        # Build the final O4/UDP packet
        self.last_sent_sequence = (self.last_sent_sequence + 1) % 256
        if self.src is None and self.dst is None:
            packet = self.protocol(
                seq=self.last_sent_sequence,
                cmd_type=cmd_type,
                payload=payload
            )
        else:
            packet = self.protocol(
                seq=self.last_sent_sequence,
                cmd_type=cmd_type,
                payload=payload,
                src=self.src,
                dst=self.dst
            )
        return packet.pack()

