import time
import numpy as np

class DroneFirmwareReceiver:
    """
    Simulates the microcontroller/flight controller side.
    Receives UDP packets and updates the drone's actuator setpoints.
    """
    def __init__(self, drone_instance):
        self.drone = drone_instance
        self.commands = []
        self.feedback = []   # FEEDBACK indications received (LED blink etc.); they never change the setpoints

    def receive_packet(self, packet):
        """Simulate receiving a packet via UDP/Serial."""
        self.commands.append(packet)

    def process_commands(self, dt):
        """Processes all received commands in the current step."""
        for cmd in self.commands:
            if cmd['type'] == 'SET_THRUST':
                # In real drone, this updates the ESC PWM values
                # Here we use it to set the thrust for the physics engine
                self.drone.thrust = cmd['value']
            elif cmd['type'] == 'SET_ACTION':
                self.drone.action_context = cmd['action']
            elif cmd['type'] == 'FEEDBACK':
                self.feedback.append(dict(cmd))   # an indication only: no thrust/attitude change
        self.commands = []

    def update(self, dt):
        """Physical step."""
        # In a real drone, we would apply PID/MPC here
        # For simulation, we'll just let the drone update its physics.
        pass

