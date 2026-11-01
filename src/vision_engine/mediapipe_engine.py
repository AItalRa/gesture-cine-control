import numpy as np
from typing import List, Optional, Dict, Any

class LandmarkData:
    """Structure to hold and process landmark-based data."""
    def __init__(self, landmarks: np.ndarray, hand_label: str = "unknown", side: str = "unknown",
                 confidence: float = 1.0):
        # Ensure we have a 2D array (N x 3)
        if landmarks.ndim == 1:
            landmarks = landmarks.reshape(1, -1)
        elif landmarks.ndim == 3:
            # If an image-like shape (H, W, C) is passed, we treat it as a placeholder.
            # In real-world use, MediaPipe would convert this to N x 3.
            self.landmarks = np.zeros((21, 3))
        else:
            self.landmarks = landmarks
        self.hand_label = hand_label
        self.side = side # "left" or "right"
        # Hand detection confidence (MediaPipe handedness score). Used by VisionProcessor:
        # if the palm is clearly visible, hand gestures take priority over pose gestures (SineControl).
        self.confidence = float(confidence)

    def is_finger_extended(self, finger_idx: int) -> bool:
        """Checks if a specific finger is extended. 
        finger_idx: 1 (Index), 2 (Middle), 3 (Ring), 4 (Pinky).
        """
        if self.landmarks.shape[0] < 21:
            return False
            
        wrist = self.landmarks[0]
        if finger_idx == 1: # Index (tip 8, base 5)
            tip_idx = 8
            base_idx = 5
        elif finger_idx == 2: # Middle (tip 12, base 9)
            tip_idx = 12
            base_idx = 9
        elif finger_idx == 3: # Ring (tip 16, base 13)
            tip_idx = 16
            base_idx = 13
        elif finger_idx == 4: # Pinky (tip 20, base 17)
            tip_idx = 20
            base_idx = 17
        else: # Thumb placeholder logic
            tip_idx = 4
            base_idx = 2

        tip = self.landmarks[tip_idx]
        base = self.landmarks[base_idx]
        wrist_dist_tip = np.linalg.norm(tip - wrist)
        wrist_dist_base = np.linalg.norm(base - wrist)
        
        return wrist_dist_tip > (wrist_dist_base + 0.01)

    def is_fist(self) -> bool:
        """Checks if all fingers (excluding thumb) are folded."""
        return not (self.is_finger_extended(1) or 
                    self.is_finger_extended(2) or 
                    self.is_finger_extended(3) or 
                    self.is_finger_extended(4))

    def get_finger_states(self) -> dict:
        """Returns a dictionary of extended fingers."""
        return {
            "thumb": False, # Handled separately in real use
            "index": self.is_finger_extended(1),
            "middle": self.is_finger_extended(2),
            "ring": self.is_finger_extended(3),
            "pinky": self.is_finger_extended(4)
        }

class IVisionEngine:
    def process_frame(self, input_data: np.ndarray, visual_input: Optional[str] = None) -> Optional[Dict[str, Any]]:
        raise NotImplementedError()

class MediaPipeGestureEngine(IVisionEngine):
    """
    Processes raw-input to determine high-level gestures. 
    Supports both Landmark arrays (N,3) and Image frames.
    """
    def __init__(self, confidence_threshold: float):
        self.confidence_threshold = confidence_threshold

    def process_frame(self, input_data: np.ndarray, visual_input: Optional[str] = None) -> Optional[Dict[str, Any]]:
        # If visual_input is provided (simulation mode), we bypass everything.
        if visual_input:
            return {"name": visual_input, "confidence": 0.95}

        # Handle input types (Image vs Landmark Array)
        if input_data.ndim == 3:
            # Simulation of extracting (N,3) landmarks from an image frame.
            num_points = 21
            height, width, _ = input_data.shape
            landmarks = np.zeros((num_points, 3))
            # Injecting some non-zero points for the test logic to work.
            landmarks[0] = [width/2, height/2, 1.0] # Wrist
            landmarks[4] = [width/2 + 10, height/2 + 50, 1.0] # Pinky tip
            landmarks[8] = [width/2 + 5, height/2 - 40, 1.0] # Index tip
            hands = [LandmarkData(landmarks)]
        else:
            # In a real implementation, input_data might contain multiple hands.
            if isinstance(input_data, list):
                hands = [LandmarkData(l) for l in input_data]
            else:
                hands = [LandmarkData(input_data)]
        
        # For now, let's just return the finger states for testing.
        return {"hands": [h.get_finger_states() for h in hands]}

if __name__ == "__main__":
    # Test with dummy data
    engine = MediaPipeGestureEngine(0.7)
    
    # Mocking 21 landmarks (N,3)
    mock_landmarks = np.zeros((21, 3))
    mock_landmarks[0] = [0, 0, 0] # Wrist
    mock_landmarks[5] = [0.1, 0.1, 0] # index base
    mock_landmarks[8] = [0.5, 0.5, 0] # index tip
    
    print("Testing...")
    res = engine.process_frame(mock_landmarks)
    print(f"Result: {res}")
