"""Synthetic hands (21 MediaPipe Hands landmarks) for tests: numpy only.

The canonical skeleton is given in hand sizes (wrist -> middle finger base = 1) in the system
(a toward the thumb, b along the fingers, c out of the palm, where the palm "looks").
The hand is placed in frame coordinates (x right, y down, z depth as in MediaPipe: the wrist is 0,
smaller = closer to the camera) by the finger direction ``point`` and the palm normal ``palm``.
"""
import numpy as np

from vision_engine.mediapipe_engine import LandmarkData

# (a, b, c) of the palm and the thumb
_PALM = {0: (0.0, 0.0, 0.0), 1: (0.35, 0.25, 0.1), 2: (0.65, 0.5, 0.15), 3: (0.85, 0.75, 0.2), 4: (1.0, 0.95, 0.25),
         5: (0.35, 1.0, 0.0), 9: (0.0, 1.0, 0.0), 13: (-0.22, 0.95, 0.0), 17: (-0.45, 0.85, 0.0)}
_FINGERS = {"index": (5, 6, 7, 8), "middle": (9, 10, 11, 12), "ring": (13, 14, 15, 16), "pinky": (17, 18, 19, 20)}
_EXT_B = (1.0, 1.4, 1.65, 1.85)                       # joints of an extended finger along b
_CURL = ((1.0, 0.0), (1.05, 0.3), (0.85, 0.55), (0.6, 0.45))  # (b, c) of a curled finger: the tip at the palm
_TIP_A = {  # fingertip shift toward the thumb: together fingers converge slightly, spread ones diverge
    "together": {"index": 0.3, "middle": 0.0, "ring": -0.2, "pinky": -0.42},
    "spread": {"index": 0.7, "middle": 0.15, "ring": -0.4, "pinky": -0.8},
    "v": {"index": 0.6, "middle": -0.2, "ring": -0.2, "pinky": -0.42},
}
_EXTENDED = {"open": ("index", "middle", "ring", "pinky"), "fist": (), "index_up": ("index",),
             "v": ("index", "middle")}


def _unit(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise ValueError("zero direction vector")
    return v / n


def make_hand(center, size=0.065, side="right", fingers="open", spread="together",
              point=(0.0, -1.0, 0.0), palm=(0.0, 0.0, -1.0), with_z=True,
              noise=0.0, rng=None, confidence=1.0) -> LandmarkData:
    """A hand with the palm center at ``center`` (frame x, y).

    fingers: open | fist | index_up | v (index + middle, the old "fork").
    spread:  together | spread: how far the extended fingers are spread.
    point:   finger direction (frame coordinates: up = (0, -1, 0)).
    palm:    palm normal (where it faces): toward the camera (0, 0, -1), up (0, -1, 0), down (0, 1, 0).
    """
    v = _unit(point)
    n = np.asarray(palm, dtype=float)
    n = n - np.dot(n, v) * v                          # orthogonalize the normal to the finger direction
    if np.linalg.norm(n) < 1e-9:                      # the normal is parallel to the fingers: take a fallback
        for fallback in ((0.0, 0.0, -1.0), (1.0, 0.0, 0.0)):
            n = np.asarray(fallback) - np.dot(fallback, v) * v
            if np.linalg.norm(n) > 1e-9:
                break
    n = _unit(n)
    # Thumb side. Real chirality (verified on MediaPipe Hands output, clip DJI_20261105095429_0001_D):
    # the person's right hand with the palm toward a camera in front of them has the thumb on the
    # RIGHT of the frame (+x): n = (0, 0, -1), v = (0, -1, 0) -> v x n = (+1, 0, 0).
    u = np.cross(v, n) if side == "right" else np.cross(n, v)
    tip_a = _TIP_A["v" if fingers == "v" else spread]
    local = {}
    for idx, abc in _PALM.items():
        local[idx] = abc
    for name, joints in _FINGERS.items():
        a_mcp = _PALM[joints[0]][0]
        if name in _EXTENDED[fingers]:
            a_tip = tip_a[name]
            for k, (j, b) in enumerate(zip(joints, _EXT_B)):
                t = k / 3.0
                local[j] = (a_mcp + (a_tip - a_mcp) * t, b, 0.0)
        else:
            for j, (b, c) in zip(joints, _CURL):
                local[j] = (a_mcp, b, c)
    pts = np.zeros((21, 3))
    for idx, (a, b, c) in local.items():
        pts[idx] = size * (a * u + b * v + c * n)
    palm_center = pts[[0, 5, 9, 13, 17], :2].mean(axis=0)
    pts[:, 0] += center[0] - palm_center[0]
    pts[:, 1] += center[1] - palm_center[1]
    pts[:, 2] -= pts[0, 2]                            # z relative to the wrist, as in MediaPipe
    if not with_z:
        pts[:, 2] = 0.0
    if noise > 0:
        rng = rng if rng is not None else np.random.default_rng(0)
        pts += rng.normal(0.0, noise * size, pts.shape)
    return LandmarkData(pts, side=side, confidence=confidence)


def fist(center, side="left", **kw) -> LandmarkData:
    """A fist (all four fingers curled), left by default, palm toward the camera, fingers up."""
    return make_hand(center, side=side, fingers="fist", **kw)


def index_up(center, side="right", **kw) -> LandmarkData:
    """Index finger up, the others curled (a hand for ORBIT)."""
    return make_hand(center, side=side, fingers="index_up", **kw)


def flat_palm(center, direction, side="right", palm=(0.0, 1.0, 0.0), **kw) -> LandmarkData:
    """Paper plane: an open palm, fingers together and pointing along ``direction`` (frame x, y),
    the palm is horizontal by default (normal down)."""
    d = np.asarray(direction, dtype=float)
    return make_hand(center, side=side, fingers="open", spread="together",
                     point=(d[0], d[1], 0.0), palm=palm, **kw)
