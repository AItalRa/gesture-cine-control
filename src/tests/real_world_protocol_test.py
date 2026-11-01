import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import struct
from communication_real_world.protocol import DroneCommandPacket
from hardware_interface.mobile_transmitter import MobileTransmitter
from hardware_interface.drone_receiver import DroneReceiver

def test_protocol():
    print("--- Testing Binary Protocol (Mobile -> Drone) ---")
    
    transmitter = MobileTransmitter(DroneCommandPacket)
    receiver = DroneReceiver()
    
    # Test 1: Thrust Command
    print("Test 1: Thrust Command (Float)...", end=" ")
    thrust_value = 12.5
    packet = transmitter.pack_thrust(thrust_value)
    receiver.process_raw_data(packet)
    
    cmd = receiver.get_next_command()
    if cmd and cmd.cmd_type == DroneCommandPacket.CMD_SET_THRUST:
        val = struct.unpack('f', cmd.payload)[0]
        if abs(val - thrust_value) < 0.01:
            print("PASSED")
        else:
            print(f"FAILED (Expected {thrust_value}, got {val})")
    else:
        print("FAILED (Command not received or wrong type)")

    # Test 2: Action Command
    print("Test 2: Action Command (Byte)...", end=" ")
    action_id = 0x02
    packet = transmitter.pack_action(action_id)
    receiver.process_raw_data(packet)
    
    cmd = receiver.get_next_command()
    if cmd and cmd.cmd_type == DroneCommandPacket.CMD_SET_ACTION:
        val = struct.unpack('B', cmd.payload)[0]
        if val == action_id:
            print("PASSED")
        else:
            print(f"FAILED (Expected {action_id}, got {val})")
    else:
        print("FAILED")

    # Test 3: Mode Change
    print("Test 3: Mode Change (Byte)...", end=" ")
    mode_id = 0x03
    packet = transmitter.pack_mode_change(mode_id)
    receiver.process_raw_data(packet)
    
    cmd = receiver.get_next_command()
    if cmd and cmd.cmd_type == DroneCommandPacket.CMD_MODE_CHANGE:
        val = struct.unpack('B', cmd.payload)[0]
        if val == mode_id:
            print("PASSED")
        else:
            print(f"FAILED (Expected {mode_id}, got {val})")
    else:
        print("FAILED")

if __name__ == "__main__":
    test_protocol()
