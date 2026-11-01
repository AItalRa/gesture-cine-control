import numpy as np


def _import_cv2():
    """cv2 is imported lazily: tests and the simulator without a camera do not need it."""
    try:
        import cv2
    except ImportError as e:
        raise ImportError(
            "CameraInterface requires OpenCV: pip install opencv-python"
        ) from e
    return cv2


class CameraInterface:
    """
    Interface for capturing a video stream.
    Supports webcams, video files and RTSP streams.
    """
    def __init__(self, source=0):
        cv2 = _import_cv2()
        self.cap = cv2.VideoCapture(source)
        if not self.cap.isOpened():
            raise ValueError(f"Coulds not open video source: {source}")

    def get_frame(self) -> np.ndarray:
        """Captures a single frame from the stream."""
        ret, frame = self.cap.read()
        if not ret:
            return None
        return frame

    def release(self):
        """Releases the camera resources."""
        cap = getattr(self, "cap", None)
        if cap is not None:
            cap.release()

    def __del__(self):
        self.release()
