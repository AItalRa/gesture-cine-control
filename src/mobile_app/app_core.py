import time
import numpy as np
from vision_engine.processor import VisionProcessor
from communication.bridge import HardwareBridge

class MobileAppCore:
    """
    Core logic of the smartphone application.
    Acts as the bridge between Vision (CV) and Hardware (Drone).
    """
    def __init__(self, target_altitude=3.0):
        self.vision = VisionProcessor()
        self.bridge = HardwareBridge(latency_ms=50, jitter_ms=15, packet_loss_rate=0.01)
        self.target_altitude = target_altitude
        self.running = False
        self.current_mode = "IDLE"

    def run_loop(self, camera_stream_iterator):
        """
        The main loop of the mobile app.
        camera_stream_iterator: an iterator yielding video frames.
        """
        self.running = True
        print("[MobileApp] Starting processing loop...")
        
        for frame in camera_stream_iterator:
            if not self.running:
                break
            
            # 1. Vision Processing (CV)
            # We pass the frame (simulated) to the vision processor
            # In a real app, this is where MediaPipe/YOLO runs
            gesture = self.vision.process_frame(frame, visual_input_type=frame.get('gesture'))
            
            # 2. Decision Making (FSM)
            command = self._decide(gesture, frame['pose'])
            
            # 3. Hardware Communication (Uplink)
            if command:
                # Send command to drone via the hardware bridge
                self.bridge.send_command(command, time.time())
            
            # Simulate processing time
            time.sleep(0.03) # 30 FPS simulation

    def _decide(self, gesture, drone_pose):
        # This replicates the logic from our MobileNode simulator
        # But here it is part of the mobile app's state machine
        if gesture == "left_fist_3s":
            self.current_mode = "COMMAND_MODE"
            return {"type": "MODE_CHANGE", "mode": "COMMAND_MODE"}
        
        if self.current_mode == "COMMAND_MODE":
            if gesture == "right_hand_vertical":
                return {"type": "SET_ACTION", "action": "ROCKET"}
            if gesture == "right_hand_circle":
                return {"type": "SET_ACTION", "action": "ORBIT"}
            if gesture == "right_hand_grasp_wrist":
                return {"type": "MODE_CHANGE", "mode": "FILES_MODE"}
        
        if self.current_mode == "ACTION_MODE":
            # Implement logic for continuous movement (e.g. Orbiting)
            return None # Handled by continuous command stream in real life

        return None

    def stop(self):
        self.running = False

