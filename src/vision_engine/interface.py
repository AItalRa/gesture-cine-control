from abc import ABC, abstractmethod
from typing import Optional, Dict, Any
import numpy as np

class IVisionEngine(ABC):
    """
    Interface for the computer vision module.
    """
    @abstractmethod
    def process_frame(self, frame: np.ndarray) -> Optional[Dict[str, Any]]:
        """
        Accepts a frame and returns the recognized gesture.
        """
        pass

    @abstractmethod
    def get_tracking_data(self) -> Dict[str, Any]:
        """
        Returns data about the positions of objects.
        """
        pass

class DetectedGesture:
    """
    Class for a structured representation of a recognized gesture.
    """
    def __init__(self, name: str, confidence: float):
        self.name = name
        self.confidence = confidence
