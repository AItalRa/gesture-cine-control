"""Indices and input normalization for MediaPipe Pose (33 landmarks): a shared module for the hand detector and SineControl.

Coordinate system as in MediaPipe: x to the right, y DOWN (normalized to the frame), z is depth
(closer to the camera = smaller; z scale ~ x scale), the 4th column is visibility (optional).
Dependencies: numpy only.
"""
from __future__ import annotations

from enum import IntEnum
from typing import Any, Optional

import numpy as np

POSE_NUM_LANDMARKS = 33


class PoseLandmark(IntEnum):
    """MediaPipe Pose landmark indices (33 landmarks)."""
    NOSE = 0
    LEFT_EYE_INNER = 1
    LEFT_EYE = 2
    LEFT_EYE_OUTER = 3
    RIGHT_EYE_INNER = 4
    RIGHT_EYE = 5
    RIGHT_EYE_OUTER = 6
    LEFT_EAR = 7
    RIGHT_EAR = 8
    MOUTH_LEFT = 9
    MOUTH_RIGHT = 10
    LEFT_SHOULDER = 11
    RIGHT_SHOULDER = 12
    LEFT_ELBOW = 13
    RIGHT_ELBOW = 14
    LEFT_WRIST = 15
    RIGHT_WRIST = 16
    LEFT_PINKY = 17
    RIGHT_PINKY = 18
    LEFT_INDEX = 19
    RIGHT_INDEX = 20
    LEFT_THUMB = 21
    RIGHT_THUMB = 22
    LEFT_HIP = 23
    RIGHT_HIP = 24
    LEFT_KNEE = 25
    RIGHT_KNEE = 26
    LEFT_ANKLE = 27
    RIGHT_ANKLE = 28
    LEFT_HEEL = 29
    RIGHT_HEEL = 30
    LEFT_FOOT_INDEX = 31
    RIGHT_FOOT_INDEX = 32


def as_pose_array(pose: Any) -> Optional[np.ndarray]:
    """Converts the input to an ndarray (N>=33, 2..4). Accepts an ndarray, LandmarkData (attribute
    ``landmarks``) or a list of them (the first is taken). Unusable input -> None."""
    if pose is None:
        return None
    if isinstance(pose, (list, tuple)):
        if not pose:
            return None
        pose = pose[0]
    landmarks = getattr(pose, "landmarks", pose)
    try:
        arr = np.asarray(landmarks, dtype=float)
    except (TypeError, ValueError):
        return None
    if arr.ndim != 2 or arr.shape[0] < POSE_NUM_LANDMARKS or arr.shape[1] < 2:
        return None
    if not np.all(np.isfinite(arr)):
        return None
    return arr


def pose_z_informative(arr: np.ndarray) -> bool:
    """z is present and not degenerate (not all zeros)."""
    return arr.shape[1] >= 3 and float(np.ptp(arr[:, 2])) > 1e-9
