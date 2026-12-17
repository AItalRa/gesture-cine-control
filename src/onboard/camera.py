"""
Camera sources for the onboard service. Interface: open(), read() → (t_monotonic, rgb uint8 HxWx3) or None,
close(), name. read() must not block for long: the vision loop checks the camera watchdog between reads.

  * OpenCvCamera — cv2.VideoCapture, imported lazily:
      backend "gstreamer" — the CSI camera on Radxa OS. The default pipeline follows the Radxa ZERO 3 camera
        guide (`v4l2src device=/dev/video0 io-mode=4 ! videoconvert ! video/x-raw,format=NV12,…`), ending in
        an appsink that keeps only the newest frame. Needs an OpenCV built with GStreamer (Debian's
        python3-opencv; the pip opencv-python wheels are not — see docs/research/onboard_computer.md).
      backend "v4l2" — a USB UVC camera (MJPG) through OpenCV's V4L2 backend.
    Neither path is verified on the board.
  * BlankCamera — black frames at a fixed rate, for `python -m onboard --sim` on a PC.
No frame is ever written to disk by this package.
"""
from __future__ import annotations

import time
from typing import Any, Callable, Dict, Optional, Tuple

import numpy as np

Frame = Tuple[float, np.ndarray]


class CameraError(IOError):
    pass


def _import_cv2():
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise CameraError("OpenCV is not installed: on Radxa OS `sudo apt install python3-opencv` "
                          "(GStreamer support for the CSI camera), or `pip install opencv-python-headless` "
                          "for a USB camera only. Tests do not need it.") from exc
    return cv2


def gstreamer_pipeline(device: str, width: int, height: int, fps: int) -> str:
    """CSI camera pipeline (Radxa guide: v4l2src io-mode=4, NV12) → BGR for OpenCV, newest frame only."""
    return (f"v4l2src device={device} io-mode=4 ! "
            f"video/x-raw,format=NV12,width={int(width)},height={int(height)},framerate={int(fps)}/1 ! "
            f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false")


class CameraSource:
    name = "camera"

    def open(self) -> None:
        raise NotImplementedError

    def read(self) -> Optional[Frame]:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def describe(self) -> Dict[str, Any]:
        return {"name": self.name}


class OpenCvCamera(CameraSource):
    def __init__(self, cfg: Dict[str, Any], clock: Callable[[], float] = time.monotonic):
        self.cfg = dict(cfg)
        self.clock = clock
        self.backend = self.cfg["backend"]
        self.name = f"{self.backend}:{self.cfg['device']}"
        self._cap = None
        self._cv2 = None

    def open(self) -> None:
        cv2 = _import_cv2()
        self._cv2 = cv2
        c = self.cfg
        if self.backend == "gstreamer":
            pipeline = c["pipeline"] or gstreamer_pipeline(c["device"], c["width"], c["height"], c["fps"])
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            cap = cv2.VideoCapture(c["device"], cv2.CAP_V4L2)
            if c["fourcc"]:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["fourcc"][:4]))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(c["width"]))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(c["height"]))
            cap.set(cv2.CAP_PROP_FPS, int(c["fps"]))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            raise CameraError(f"could not open the camera ({self.name}); check the overlay / cable / device")
        self._cap = cap

    def read(self) -> Optional[Frame]:
        if self._cap is None:
            raise CameraError("camera is not open")
        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            return None
        if self.cfg.get("rotate_180"):
            bgr = bgr[::-1, ::-1]
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        return self.clock(), rgb

    def close(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            finally:
                self._cap = None

    def describe(self) -> Dict[str, Any]:
        c = self.cfg
        return {"name": self.name, "width": c["width"], "height": c["height"], "fps": c["fps"]}


class BlankCamera(CameraSource):
    """Black frames at `fps` (sleeps between frames). For --sim and manual checks of the web page."""
    name = "blank"

    def __init__(self, width: int = 320, height: int = 240, fps: float = 15.0,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep):
        self.shape = (int(height), int(width), 3)
        self.period = 1.0 / float(fps)
        self.clock, self.sleep = clock, sleep
        self._next = None

    def open(self) -> None:
        self._next = self.clock()

    def read(self) -> Optional[Frame]:
        now = self.clock()
        if self._next is not None and now < self._next:
            self.sleep(self._next - now)
        self._next = self.clock() + self.period
        return self.clock(), np.zeros(self.shape, dtype=np.uint8)


def make_camera(cfg: Dict[str, Any]) -> CameraSource:
    return OpenCvCamera(cfg["camera"])
