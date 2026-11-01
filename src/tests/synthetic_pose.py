"""A synthetic pose (33 MediaPipe Pose landmarks) for tests: numpy only.

The skeleton is in meters: the pelvis at the origin, up = -y, toward the camera = -z, the person's left side = +x.
Projection into normalized frame coordinates (x right, y down, z is depth, the 4th column is visibility).
"""
import numpy as np

from vision_engine.pose_landmarks import POSE_NUM_LANDMARKS, PoseLandmark as P


def _rot_x(v, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]])


def make_pose(yaw_deg=0.0, knee_angles_deg=178.0, leg_swing_deg=(0.0, 0.0),
              arm_angles_deg=(8.0, 8.0), arm_swing_deg=(0.0, 0.0),
              center=(0.5, 0.45), scale=0.5, offset=(0.0, 0.0),
              noise=0.0, rng=None, with_z=True, visibility=1.0):
    """A synthetic skeleton (33, 4) in frame coordinates.

    yaw_deg         : rotation of the torso about the vertical (90 = sideways to the camera, left shoulder toward it).
    knee_angles_deg : the knee angle (a scalar or a pair): 180 = straight legs, a squat ~ 90.
    leg_swing_deg   : leg swing forward/back (walking), a pair.
    arm_angles_deg  : arm abduction (left, right) from the vertical to the side; at rest ~ 8 degrees.
    arm_swing_deg   : arm swing forward/back: 90 = the arm extended forward horizontally.
    offset          : body offset (m) along x/y; scale: meters -> frame fractions.
    """
    pts = np.zeros((POSE_NUM_LANDMARKS, 3))
    hip_half, shoulder_half, torso_h = 0.13, 0.20, 0.50
    pts[P.LEFT_HIP] = (hip_half, 0.0, 0.0)
    pts[P.RIGHT_HIP] = (-hip_half, 0.0, 0.0)
    pts[P.LEFT_SHOULDER] = (shoulder_half, -torso_h, 0.0)
    pts[P.RIGHT_SHOULDER] = (-shoulder_half, -torso_h, 0.0)
    head = {
        P.NOSE: (0.0, -0.66, -0.08),
        P.LEFT_EYE_INNER: (0.02, -0.69, -0.07), P.LEFT_EYE: (0.035, -0.69, -0.065),
        P.LEFT_EYE_OUTER: (0.05, -0.69, -0.06),
        P.RIGHT_EYE_INNER: (-0.02, -0.69, -0.07), P.RIGHT_EYE: (-0.035, -0.69, -0.065),
        P.RIGHT_EYE_OUTER: (-0.05, -0.69, -0.06),
        P.LEFT_EAR: (0.08, -0.67, 0.0), P.RIGHT_EAR: (-0.08, -0.67, 0.0),
        P.MOUTH_LEFT: (0.02, -0.61, -0.07), P.MOUTH_RIGHT: (-0.02, -0.61, -0.07),
    }
    for idx, xyz in head.items():
        pts[idx] = xyz

    upper_arm, forearm = 0.30, 0.27
    arms = (("left", (P.LEFT_SHOULDER, P.LEFT_ELBOW, P.LEFT_WRIST, P.LEFT_PINKY, P.LEFT_INDEX, P.LEFT_THUMB),
             +1, arm_angles_deg[0], arm_swing_deg[0]),
            ("right", (P.RIGHT_SHOULDER, P.RIGHT_ELBOW, P.RIGHT_WRIST, P.RIGHT_PINKY, P.RIGHT_INDEX, P.RIGHT_THUMB),
             -1, arm_angles_deg[1], arm_swing_deg[1]))
    for _, (s, e, w, pk, ix, th), sx, a_deg, swing_deg in arms:
        a, sw = np.radians(a_deg), np.radians(swing_deg)
        d = np.array([sx * np.sin(a), np.cos(a) * np.cos(sw), -np.cos(a) * np.sin(sw)])
        pts[e] = pts[s] + upper_arm * d
        pts[w] = pts[e] + forearm * d
        pts[pk] = pts[w] + 0.08 * d + np.array([sx * 0.02, 0.0, 0.0])
        pts[ix] = pts[w] + 0.09 * d
        pts[th] = pts[w] + 0.05 * d + np.array([-sx * 0.03, 0.0, 0.0])

    thigh, shank = 0.45, 0.45
    knees = knee_angles_deg if isinstance(knee_angles_deg, (tuple, list)) else (knee_angles_deg, knee_angles_deg)
    legs = ((P.LEFT_HIP, P.LEFT_KNEE, P.LEFT_ANKLE, P.LEFT_HEEL, P.LEFT_FOOT_INDEX, knees[0], leg_swing_deg[0]),
            (P.RIGHT_HIP, P.RIGHT_KNEE, P.RIGHT_ANKLE, P.RIGHT_HEEL, P.RIGHT_FOOT_INDEX, knees[1], leg_swing_deg[1]))
    for h, k, a, he, fi, knee_deg, swing in legs:
        phi = np.radians((180.0 - knee_deg) / 2.0)
        thigh_v = _rot_x(thigh * np.array([0.0, np.cos(phi), -np.sin(phi)]), swing)
        shank_v = _rot_x(shank * np.array([0.0, np.cos(phi), np.sin(phi)]), swing)
        pts[k] = pts[h] + thigh_v
        pts[a] = pts[k] + shank_v
        pts[he] = pts[a] + np.array([0.0, 0.04, 0.05])
        pts[fi] = pts[a] + np.array([0.0, 0.05, -0.12])

    psi = np.radians(yaw_deg)
    c, s = np.cos(psi), np.sin(psi)
    x, z = pts[:, 0].copy(), pts[:, 2].copy()
    pts[:, 0] = c * x + s * z
    pts[:, 2] = -s * x + c * z
    pts[:, 0] += offset[0]
    pts[:, 1] += offset[1]

    img = np.zeros((POSE_NUM_LANDMARKS, 4))
    img[:, 0] = center[0] + pts[:, 0] * scale
    img[:, 1] = center[1] + pts[:, 1] * scale
    img[:, 2] = pts[:, 2] * scale if with_z else 0.0
    if noise > 0:
        rng = rng if rng is not None else np.random.default_rng(0)
        img[:, :3] += rng.normal(0.0, noise, (POSE_NUM_LANDMARKS, 3))
    img[:, 3] = visibility
    return img


def walking_frames(n=90, yaw_deg=0.0, step_m=0.0, approach=0.0, noise=0.0, rng=None):
    """Walking: arms/legs swing in antiphase; x offset (step_m per frame) and/or approach."""
    frames = []
    for t in range(n):
        s = np.sin(2 * np.pi * t / 30.0)
        frames.append(make_pose(
            yaw_deg=yaw_deg,
            knee_angles_deg=(180.0 - 40.0 * max(0.0, s), 180.0 - 40.0 * max(0.0, -s)),
            leg_swing_deg=(25.0 * s, -25.0 * s),
            arm_swing_deg=(-30.0 * s, 30.0 * s),
            offset=(-0.6 + step_m * t if step_m else 0.0, 0.0),
            scale=0.35 + approach * t,
            noise=noise, rng=rng))
    return frames


def attach_hand(pose, side, wrist_xy, z=None):
    """Shifts the pose wrist (and the hand: pinky/index/thumb) to the wrist point of a MediaPipe Hands hand,
    so that the hand is matched with the pose. side is the PERSON's side ('left' -> PoseLandmark.LEFT_WRIST)."""
    pose = np.array(pose, dtype=float, copy=True)
    w = P.LEFT_WRIST if side == "left" else P.RIGHT_WRIST
    extras = (P.LEFT_PINKY, P.LEFT_INDEX, P.LEFT_THUMB) if side == "left" else (P.RIGHT_PINKY, P.RIGHT_INDEX, P.RIGHT_THUMB)
    shift = np.asarray(wrist_xy, dtype=float) - pose[w, :2]
    for idx in (w,) + extras:
        pose[idx, :2] += shift
    if z is not None and pose.shape[1] >= 3:
        pose[w, 2] = z
    return pose
