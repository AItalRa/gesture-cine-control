"""Hand gesture detector (MediaPipe Hands, 21 landmarks per hand) following the author's specification.

Primary source: ``docs/GESTURES_SPEC.md`` (the author's verbatim text + decisions of 01.11.2026):

* COMMAND: left fist, arm RAISED (wrist above the shoulder according to the body pose), held for 3 s.
  Without a pose the fist is counted as before, but ``last_info['left_fist_raised']`` is None
  (the raise was not verified).
* DRONY: right hand, a flat open palm held like a paper plane (4 fingers extended and together,
  hand axis closer to horizontal) that MOVES diagonally toward the left fist
  (over the frame window the distance to the fist shrinks, direction 15-75 degrees from horizontal).
  Author's decision (item 6): ONLY a diagonal sweep is counted; horizontal and
  vertical ones are not. The old two-finger "fork" without motion was a mistake and is not counted.
* ROCKET: right palm flat like a paper plane (fingers together) and facing DOWN (the palm normal
  computed from the hand z-coordinates points down); the hand moves vertically up from chest level and
  ends ABOVE THE HEAD (by pose: wrist above the nose; without pose, a rise of >= 0.2 of the frame, as
  before, flagged "not verified"). Author's decision (item 5): the earlier implementation "palm
  facing the sky" was a mistake; palm up is now NOT ROCKET.
* ORBIT ("compass"): raised left fist + right hand with the index finger up draws a circle
  in the HORIZONTAL plane ("stirring a pot"). A front camera sees an ellipse: the hand x
  moves left-right, the depth moves toward the camera and away from it. Depth is estimated from the visible size of the
  hand (inversely proportional) and/or from the wrist z of the pose; the signed rotation is computed
  in the (x, depth) plane after axis normalization. The depth from the hand size is used only when it stands
  out of the frame-to-frame size noise (at 3-4 m it does not). The same horizontal circle seen from a low or
  high camera is an ellipse in the frame plane; it is checked after aligning it to its principal axes, so a
  flattened or tilted ellipse counts as well as a "clock face" circle, as long as the finger is up and the
  fist is held. A short loss of a hand or a mis-read finger does not restart the trajectory.
* FOLLOW: left fist raised + the right fist at the same level on the other side held ~1 s (author's decision 05.11.2026;
  the old "grab the left wrist" merged the two hands for MediaPipe); when the hands overlap
  MediaPipe may lose one of them for several frames, so there is a frame tolerance.

Coordinate system as in MediaPipe: x to the right, y DOWN (normalized to the frame), hand z is
depth relative to the wrist (smaller = closer to the camera), z scale is approximately the x scale.
All thresholds are ``GestureDetector`` class constants with comments; they were tuned on
synthetic landmarks and have NOT been verified on a real camera.
"""
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import time

from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.pose_landmarks import PoseLandmark as P, as_pose_array, pose_z_informative


class Gesture:
    COMMAND_MODE = "COMMAND_MODE"
    DRONY = "DRONY"
    ROCKET = "ROCKET"
    ORBIT = "ORBIT"
    FOLLOW = "FOLLOW"
    SINE_LAND = "SINE_LAND"          # SineControl: a single "sit down" (landing) signal from the body pose
    NONE = "NONE"
    # Three independent SineControl gestures (SINE_ROTATION / SINE_SQUAT / SINE_HAND_DOWN) were replaced
    # on 01.11.2026 by the single SINE_LAND signal per the author's decision (GESTURES_SPEC.md, item 3).


# MediaPipe Hands indices
WRIST, THUMB_TIP = 0, 4
INDEX_MCP, INDEX_TIP = 5, 8
MIDDLE_MCP, MIDDLE_TIP = 9, 12
RING_MCP, RING_TIP = 13, 16
PINKY_MCP, PINKY_TIP = 17, 20
PALM_POINTS = (WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP)


class GestureDetector:
    # ------------------------------------------------------------------ general
    FINGER_EXTENDED_MARGIN = 0.01       # the tip is farther from the wrist than the base by at least this much (normalized coords)
    POSE_MIN_VISIBILITY = 0.5           # a pose point is considered visible
    POSE_HAND_MATCH_MAX_TORSO = 0.6     # a hand is "bound" to a pose wrist if it is closer than 0.6 torso lengths
    POSE_GRACE_FRAMES = 3               # for this many consecutive frames the hand pose may "blink" without resetting the gesture
    GESTURE_COOLDOWN_FRAMES = 15        # after firing, the same gesture is not emitted again for ~0.5 s
    FLAT_PALM_MAX_TIP_SPREAD_RATIO = 1.1  # "paper plane" (DRONY, ROCKET): index<->pinky fingertip spread
                                        # <= 1.1 hand sizes (fingers together ~ 0.7, spread apart ~ 1.5);
                                        # computed in 3D if hand z is available, otherwise in 2D
    PALM_FACING_MAX_ANGLE_DEG = 60.0    # palm "facing down/up": the palm normal deviates from that
                                        # direction by <= 60 degrees (needs hand z; without z it is not checked)

    # ---------------------------------------------------------------- COMMAND
    COMMAND_HOLD_SECONDS = 3.0          # fist is held for 3 s (per the author's text)
    COMMAND_RAISE_MARGIN_TORSO = 0.05   # "arm raised": wrist above the shoulder by at least 0.05 torso lengths
    COMMAND_GRACE_FRAMES = 5            # the fist may be mis-read / lost for up to 5 consecutive frames (~0.15 s)
                                        # without restarting the 3 s count. On real MediaPipe output the fist
                                        # flickers for 1-2 frames (clip DJI_20261105095429_0001_D: COMMAND fired
                                        # 3.9-6.4 s after the fist went up instead of 3 s). A fist withdrawn for
                                        # longer (16 and 32 frames in the same clip) still restarts the count.

    # ------------------------------------------------------------------ DRONY
    DRONY_WINDOW_FRAMES = 20            # palm trajectory window (~0.67 s at 30 fps)
    DRONY_MIN_FRAMES = 6                # fewer frames: no decision is made
    DRONY_MAX_AXIS_TILT_DEG = 60.0      # hand axis (wrist -> middle base) <= 60 degrees from horizontal: "paper plane",
                                        # not a vertical palm
    DRONY_MIN_PATH_RATIO = 1.5          # palm center displacement over the window >= 1.5 hand sizes (real motion, not jitter)
    DRONY_MIN_APPROACH_RATIO = 1.0      # distance to the left fist shrank by >= 1.0 hand sizes
    DRONY_MIN_DIAGONAL_DEG = 15.0       # movement direction 15..75 degrees from horizontal: "diagonal":
    DRONY_MAX_DIAGONAL_DEG = 75.0       # horizontal (< 15) and vertical (> 75) sweeps are not counted
                                        # (author's decision, GESTURES_SPEC.md item 6)
    DRONY_MIN_STRAIGHTNESS = 0.7        # |displacement| / path length >= 0.7: a sweep, not wandering

    # ----------------------------------------------------------------- ROCKET
    # Palm flat like a "paper plane" (FLAT_PALM_MAX_TIP_SPREAD_RATIO), facing down or the camera — not the sky
    # (PALM_FACING_MAX_ANGLE_DEG; author's decisions items 5 and 9).
    ROCKET_MAX_TILT_DEG = 30.0          # wrist path deviates from vertical by <= 30 degrees
    ROCKET_MIN_AXIS_TILT_DEG = 60.0     # at the top the fingers point up / at the drone: the hand axis (wrist -> middle
                                        # base, in 3D when hand z is available) is >= 60 degrees from the image horizontal.
                                        # The DRONY "airplane wing" is <= 60 degrees (DRONY_MAX_AXIS_TILT_DEG): the first
                                        # half of a diagonal DRONY sweep is near-vertical and ends above the head, and
                                        # fired ROCKET twice on the author's real clip (DJI_20261105095429_0001_D)
    ROCKET_MIN_RISE_NO_POSE = 0.2       # without pose: wrist rise >= 0.2 of the frame (previous behavior)
    ROCKET_START_MAX_ABOVE_SHOULDER_TORSO = 0.3  # start "from the chest": not above the shoulder by more than 0.3 torso
    ROCKET_ABOVE_HEAD_MARGIN_TORSO = 0.1         # finish "above the head": wrist above the nose by >= 0.1 torso (~ top of the head)
    ROCKET_MAX_FRAMES = 60              # the rise fits within ~2 s, otherwise counting starts over

    # ------------------------------------------------------------------ ORBIT
    ORBIT_WINDOW_FRAMES = 90            # analysis window (~3 s at 30 fps)
    ORBIT_MIN_FRAMES = 10               # fewer frames: no decision is made
    ORBIT_FULL_TURN = 2.0 * np.pi
    ORBIT_TURN_TOLERANCE = 0.1 * 2.0 * np.pi  # a circle is counted from ~324 degrees (90% of a turn)
    ORBIT_MIN_X_RANGE_RATIO = 0.7       # palm center x range >= 0.7 hand sizes (the hand moves, not just a finger)
    # Image plane (any viewing angle): the trajectory is aligned to its principal axes. Clip DJI_20261105095429_0001_D
    # (camera on the ground, 3-4 m): the author's horizontal circle is an ellipse with minor/major = 0.08-0.14 per turn,
    # minor-axis range 0.22-0.46 hand sizes, and the minor-axis motion is in quadrature with the major one (0.6-0.84).
    ORBIT_MIN_MAJOR_RANGE_RATIO = 1.0   # range along the MAJOR axis of the checked turn >= 1 hand size (clip: ~2; a random
                                        # wander of the hand can close a small loop of ~0.7 hand sizes)
    ORBIT_MIN_MINOR_RANGE_RATIO = 0.15  # range along the MINOR axis >= 0.15 hand sizes (was "y range >= 0.5" for a
                                        # "clock face" circle only)
    ORBIT_MIN_ELLIPSE_AXIS_RATIO = 0.07 # minor/major axis (std along the principal axes) >= 0.07
    ORBIT_MIN_MINOR_SNR = 2.0           # the minor-axis motion must stand out of the landmark noise: std of its 5-frame
                                        # moving average >= 2 x std of the residual (pure noise gives ~0.5); the same
                                        # signal-to-noise test is used for the depth proxies
    ORBIT_MIN_DEPTH_RANGE_RATIO = 1.0   # horizontal circle: depth range >= 1.0 hand sizes,
                                        # otherwise it is a left-right sway with no depth change
    ORBIT_MAX_ROUNDNESS = 0.45          # std(radius)/mean radius: the trajectory resembles a circle
    ORBIT_MIN_QUADRATURE_CORR = 0.5     # for a circle the second axis ~ derivative of the first (90 degree phase shift):
                                        # |corr(v, du)| >= 0.5 rejects a sway + noise on the second axis
    ORBIT_MAX_STEP_RATIO = 0.45         # mean step between neighboring points / mean radius <= 0.45:
                                        # a smooth trajectory (>= 14 points per turn); a noisy one gives ~0.6 and higher
    ORBIT_MIN_TANGENT_TURN = 0.9 * 2.0 * np.pi  # the direction of motion (tangent) also turns >= 90 % of a turn in the same
                                        # direction as the rotation around the center: true for a circle or an ellipse,
                                        # false for one lobe of a figure-eight (~260 degrees) or a random loop
    ORBIT_MIN_MONOTONE_SHARE = 0.75     # image plane: >= 75 % of the steps advance the angle in the rotation direction
                                        # (clip turns: 0.93-1.0; a closed loop of a random hand wander: 0.64-0.71)
    ORBIT_MAX_DIST_TO_FIST = 8.0        # circle center is no farther than 8 hand sizes from the left fist
                                        # (was 4: a real person draws the circle in front of the right shoulder,
                                        # ~5.7 hand sizes from the raised left fist in clip DJI_20261105095429_0001_D)
    ORBIT_MIN_TAIL_FRAMES = 25          # image-plane check also on trailing sub-windows of 25.. frames (~0.8 s):
    ORBIT_TAIL_STEP_FRAMES = 5          # one turn by a real person took ~1-1.5 s (25-50 frames at 33 fps)
    ORBIT_FOCAL_NORMALIZED = 0.8        # focal length as a fraction of frame width (HFOV ~ 64 degrees): depth dz/S = f*(1/s - 1/s_ref)
    ORBIT_DEPTH_SMOOTH_FRAMES = 3       # moving average of x and depth before estimating the rotation
                                        # (do not smooth more: size noise starts to look like smooth depth)
    ORBIT_MIN_DEPTH_ASPECT = 0.5        # depth range / x range >= 0.5: for a horizontal circle ~ 1,
                                        # for a left-right sway with size noise ~ 0.2-0.4
    ORBIT_POSE_Z_MIN_VALID_SHARE = 0.8  # the pose wrist z is used if >= 80% of the window frames have it
    ORBIT_DEPTH_MIN_SNR = 2.0           # a depth proxy (hand size, pose wrist z) is used only if std(smoothed) >= 2 x
                                        # std(noise): at 3-4 m (hand ~40 px) the size noise is larger than the depth
                                        # signal (clip DJI_20261105095429_0001_D: size SNR 1.8, quadrature 0.02-0.05)
    ORBIT_SNR_SMOOTH_FRAMES = 5         # noise = the residual after a 5-frame moving average
    ORBIT_POSE_GRACE_FRAMES = 10        # "blinking" without a reset (~0.3 s): the finger mis-read, the right hand or the
                                        # left fist lost (was 3; on the clip the finger is mis-read for 1-4 frames at the
                                        # turning points and the right hand vanished for 1-3 frames, which restarted the
                                        # window twice during the first two circles)
    ORBIT_MIN_INDEX_UP_SHARE = 0.6      # during the grace the palm path is still tracked, but >= 60 % of the checked frames
                                        # must show the finger up (clip: 75-85 %)

    # ----------------------------------------------------------------- FOLLOW
    # Author's decision (05.11.2026, GESTURES_SPEC.md item 8): left fist raised (command mode) + the RIGHT FIST at
    # the SAME LEVEL on the other side of the body (the fists mirror each other), held ~1 s. The old "grab the
    # left wrist" is dropped: on real MediaPipe output the two hands merge into one during the grab.
    FOLLOW_HOLD_FRAMES = 30             # the right fist is held for >= 30 frames (~1 s at 30 fps) ...
    FOLLOW_WINDOW_FRAMES = 40           # ... within the last 40 frames: short mis-reads of the fist are tolerated,
                                        # a fist that only flickers (e.g. an ORBIT finger mis-read, ~20 % of frames) is not
    FOLLOW_GRACE_FRAMES = 10            # the right hand may disappear / be mis-read for up to 10 consecutive frames
    FOLLOW_LEVEL_TOLERANCE_TORSO = 0.3  # "same level": |y right fist - y left fist| <= 0.3 torso (with pose) ...
    FOLLOW_LEVEL_TOLERANCE_HANDS = 2.0  # ... or <= 2 right-hand sizes (without pose)
    FOLLOW_MIN_SEPARATION_TORSO = 0.4   # "other side of the body": the fists are >= 0.4 torso apart horizontally ...
    FOLLOW_MIN_SEPARATION_HANDS = 3.0   # ... or >= 3 hand sizes (without pose); a fist next to the fist is ORBIT/DRONY territory

    def __init__(self):
        self.last_gesture = Gesture.NONE
        self.command_mode_start_time: Optional[float] = None
        self.command_miss_frames = 0        # consecutive frames without a raised left fist while the count runs
        self.history: List[List[Dict[str, Any]]] = []
        self.max_history = 60
        # Details of the current frame (left_fist, left_fist_raised, pose_available, ...).
        self.last_info: Dict[str, Any] = {}
        # Details of the last gesture that FIRED (kept until the next one fires).
        self.last_gesture_info: Dict[str, Any] = {}
        # Remaining cooldown frames per gesture: {gesture: frames}
        self.cooldowns: Dict[str, int] = {}
        self._reset_drony()
        self._reset_rocket()
        self._reset_orbit()
        self._reset_follow()

    def reset(self):
        self.last_gesture = Gesture.NONE
        self.command_mode_start_time = None
        self.command_miss_frames = 0
        self.history = []
        self.last_info = {}
        self.last_gesture_info = {}
        self.cooldowns = {}
        self._reset_drony()
        self._reset_rocket()
        self._reset_orbit()
        self._reset_follow()

    def _reset_windows(self):
        """A frame without hands: the motion windows restart; the COMMAND count survives short gaps
        (see ``_command_miss``), the ORBIT trajectory survives ORBIT_POSE_GRACE_FRAMES (see ``_orbit_miss``),
        and the cooldowns and history are kept."""
        self._reset_drony()
        self._reset_rocket()
        self._orbit_miss()
        self._reset_follow()

    def _command_miss(self):
        """A frame without a raised left fist: restart the 3 s count only after COMMAND_GRACE_FRAMES misses."""
        if self.command_mode_start_time is None:
            return
        self.command_miss_frames += 1
        if self.command_miss_frames > self.COMMAND_GRACE_FRAMES:
            self.command_mode_start_time = None
            self.command_miss_frames = 0

    # ============================================================ hand geometry
    def _update_history(self, hands: List[LandmarkData]):
        self.history.append([self._hand_record(h) for h in hands])
        if len(self.history) > self.max_history:
            self.history.pop(0)

    def _fire(self, details: Dict[str, Any]) -> bool:
        """A gesture fires: False if the gesture is still in cooldown; otherwise records the details
        (in last_info and, for a long time, in last_gesture_info) and starts the cooldown."""
        gesture = details["gesture"]
        if self.cooldowns.get(gesture, 0) > 0:
            return False
        self.last_info.update(details)
        self.last_gesture_info = dict(details)
        self.cooldowns[gesture] = self.GESTURE_COOLDOWN_FRAMES
        return True

    def _hand_record(self, h: LandmarkData) -> Dict[str, Any]:
        lm = h.landmarks
        return {
            "side": h.side,
            "landmarks": lm,
            "is_fist": h.is_fist(),
            "wrist": lm[WRIST],
            "palm_center": self._palm_center(lm),
            "size": self._hand_size(lm),
        }

    @staticmethod
    def _get_hand(hands: List[Dict[str, Any]], side: str) -> Optional[Dict[str, Any]]:
        return next((h for h in hands if h["side"] == side), None)

    @staticmethod
    def _palm_center(landmarks: np.ndarray) -> np.ndarray:
        """Palm center: the mean of the wrist and the bases of the four fingers (0, 5, 9, 13, 17).

        These points move together with the hand and barely depend on finger bending.
        """
        idx = [i for i in PALM_POINTS if i < landmarks.shape[0]]
        return np.asarray(landmarks[idx, :2], dtype=float).mean(axis=0)

    @staticmethod
    def _hand_size(landmarks: np.ndarray) -> float:
        """Hand size: wrist -> middle finger base (fallback: the index finger)."""
        wrist = landmarks[WRIST, :2]
        for i in (MIDDLE_MCP, INDEX_MCP):
            if landmarks.shape[0] > i:
                d = float(np.linalg.norm(landmarks[i, :2] - wrist))
                if d > 1e-6:
                    return d
        return 0.0

    @staticmethod
    def _hand_z_informative(landmarks: np.ndarray) -> bool:
        return landmarks.shape[1] >= 3 and float(np.ptp(landmarks[:, 2])) > 1e-9

    def _is_finger_extended_simple(self, landmarks: np.ndarray, finger_idx: int) -> bool:
        if landmarks.shape[0] < 21:
            return False
        wrist = landmarks[WRIST]
        tips = {1: (INDEX_TIP, INDEX_MCP), 2: (MIDDLE_TIP, MIDDLE_MCP),
                3: (RING_TIP, RING_MCP), 4: (PINKY_TIP, PINKY_MCP)}
        if finger_idx not in tips:
            return False
        tip_idx, base_idx = tips[finger_idx]
        return np.linalg.norm(landmarks[tip_idx] - wrist) > \
            np.linalg.norm(landmarks[base_idx] - wrist) + self.FINGER_EXTENDED_MARGIN

    def _is_hand_open(self, hand: Dict[str, Any]) -> bool:
        lm = hand["landmarks"]
        return all(self._is_finger_extended_simple(lm, f) for f in (1, 2, 3, 4))

    def _is_index_up(self, hand: Dict[str, Any]) -> bool:
        lm = hand["landmarks"]
        return (self._is_finger_extended_simple(lm, 1)
                and not self._is_finger_extended_simple(lm, 2)
                and not self._is_finger_extended_simple(lm, 3)
                and not self._is_finger_extended_simple(lm, 4))

    def _is_flat_palm(self, hand: Dict[str, Any]) -> bool:
        """Paper plane: four fingers extended and together (small index<->pinky fingertip spread).

        The spread and the hand size (wrist -> middle base) are taken in 3D when the hand z
        is informative: a palm pointing its fingers toward the camera (typical for ROCKET) is
        foreshortened in projection, and the 2D spread/size ratio becomes meaningless. Without z, in 2D.
        """
        if not self._is_hand_open(hand):
            return False
        lm = hand["landmarks"]
        dims = 3 if self._hand_z_informative(lm) else 2
        size = float(np.linalg.norm(lm[MIDDLE_MCP, :dims] - lm[WRIST, :dims]))
        if size <= 1e-9:
            return False
        spread = float(np.linalg.norm(lm[INDEX_TIP, :dims] - lm[PINKY_TIP, :dims]))
        return spread <= self.FLAT_PALM_MAX_TIP_SPREAD_RATIO * size

    @staticmethod
    def _hand_axis_tilt_deg(landmarks: np.ndarray) -> float:
        """Angle of the hand axis (wrist -> middle base) from horizontal, 0..90 degrees."""
        v = landmarks[MIDDLE_MCP, :2] - landmarks[WRIST, :2]
        if float(np.linalg.norm(v)) < 1e-9:
            return 90.0
        return float(np.degrees(np.arctan2(abs(v[1]), abs(v[0]))))

    def _hand_axis_from_horizontal_deg(self, landmarks: np.ndarray) -> float:
        """Angle of the hand axis (wrist -> middle base) from the image horizontal, 0..90 degrees, in 3D when
        hand z is informative (fingers pointing at the camera count as steep), otherwise in 2D."""
        dims = 3 if self._hand_z_informative(landmarks) else 2
        v = np.asarray(landmarks[MIDDLE_MCP, :dims] - landmarks[WRIST, :dims], dtype=float)
        n = float(np.linalg.norm(v))
        if n < 1e-9:
            return 90.0
        return float(np.degrees(np.arccos(min(1.0, abs(float(v[0])) / n))))

    def _palm_normal(self, hand: Dict[str, Any]) -> Optional[np.ndarray]:
        """Unit palm normal pointing outward (where the palm "looks") from the hand z; None means no z.

        MediaPipe frame: x right, y down, z toward the camera is NEGATIVE (smaller z = closer).
        For the person's right hand seen by a camera in front of them (not mirrored) the thumb is on
        the RIGHT of the frame when the palm faces the camera, so
        n = (index_MCP - wrist) x (pinky_MCP - wrist); for the left hand it is the opposite.
        Verified on real MediaPipe Hands output (clip DJI_20261105095429_0001_D, O4 Air Unit Pro,
        right palm facing down: 86 frames "down" / 0 "up" with this order, the reverse with the old one).
        """
        lm = hand["landmarks"]
        if not self._hand_z_informative(lm):
            return None
        a = np.asarray(lm[INDEX_MCP, :3] - lm[WRIST, :3], dtype=float)
        b = np.asarray(lm[PINKY_MCP, :3] - lm[WRIST, :3], dtype=float)
        n = np.cross(a, b) if hand["side"] != "left" else np.cross(b, a)
        norm = float(np.linalg.norm(n))
        if norm < 1e-12:
            return None
        return n / norm

    def _palm_facing(self, hand: Dict[str, Any], direction: Tuple[float, float, float]) -> Optional[bool]:
        """The palm faces ``direction`` (normal <= PALM_FACING_MAX_ANGLE_DEG from it); None means no hand z."""
        n = self._palm_normal(hand)
        if n is None:
            return None
        d = np.asarray(direction, dtype=float)
        d /= float(np.linalg.norm(d))
        return float(np.dot(n, d)) >= float(np.cos(np.radians(self.PALM_FACING_MAX_ANGLE_DEG)))

    def _palm_facing_up(self, hand: Dict[str, Any]) -> Optional[bool]:
        """Palm faces the sky (y grows downward, so "up" = -y). For ROCKET this is the WRONG interpretation (item 5)."""
        return self._palm_facing(hand, (0.0, -1.0, 0.0))

    def _palm_facing_down(self, hand: Dict[str, Any]) -> Optional[bool]:
        """Palm faces the ground ("down" = +y): the ROCKET requirement per the author's decision (item 5)."""
        return self._palm_facing(hand, (0.0, 1.0, 0.0))

    # ================================================================== body pose
    def _pose_context(self, pose: Any) -> Optional[Dict[str, Any]]:
        """Pose quantities the detector needs: torso, shoulders, wrists, nose. None means no pose or an unusable one."""
        arr = as_pose_array(pose)
        if arr is None:
            return None
        vis = arr[:, 3] if arr.shape[1] >= 4 else None

        def visible(*idx: int) -> bool:
            return True if vis is None else bool(np.all(vis[list(idx)] >= self.POSE_MIN_VISIBILITY))

        if not visible(P.LEFT_SHOULDER, P.RIGHT_SHOULDER, P.LEFT_HIP, P.RIGHT_HIP):
            return None
        shoulder_mid = (arr[P.LEFT_SHOULDER, :2] + arr[P.RIGHT_SHOULDER, :2]) / 2.0
        hip_mid = (arr[P.LEFT_HIP, :2] + arr[P.RIGHT_HIP, :2]) / 2.0
        torso = float(np.linalg.norm(shoulder_mid - hip_mid))
        if torso < 1e-6:
            return None
        z_ok = pose_z_informative(arr)
        sides = {"left": (P.LEFT_WRIST, P.LEFT_SHOULDER), "right": (P.RIGHT_WRIST, P.RIGHT_SHOULDER)}
        return {
            "torso": torso,
            "nose_y": float(arr[P.NOSE, 1]) if visible(P.NOSE) else None,
            "hip_y": float(hip_mid[1]),
            "wrist": {s: arr[w, :2].astype(float) for s, (w, _) in sides.items()},
            "wrist_ok": {s: visible(w, sh) for s, (w, sh) in sides.items()},
            "shoulder_y": {s: float(arr[sh, 1]) for s, (_, sh) in sides.items()},
            "wrist_z": {s: (float(arr[w, 2]) if z_ok else None) for s, (w, _) in sides.items()},
        }

    def _match_pose_wrist(self, hand: Dict[str, Any], ctx: Optional[Dict[str, Any]]) -> Optional[str]:
        """Which pose wrist matches the hand (the nearest); None means the pose did not match.

        Matching is by position rather than by the handedness label: in MediaPipe Hands the label
        depends on the image mirroring.
        """
        if ctx is None:
            return None
        hw = np.asarray(hand["wrist"][:2], dtype=float)
        best, best_d = None, None
        for side in ("left", "right"):
            if not ctx["wrist_ok"][side]:
                continue
            d = float(np.linalg.norm(hw - ctx["wrist"][side]))
            if best_d is None or d < best_d:
                best, best_d = side, d
        if best is None or best_d > self.POSE_HAND_MATCH_MAX_TORSO * ctx["torso"]:
            return None
        return best

    def _arm_raised(self, hand: Dict[str, Any], ctx: Optional[Dict[str, Any]]) -> Optional[bool]:
        """The pose wrist is above its shoulder by COMMAND_RAISE_MARGIN_TORSO; None means it cannot be checked."""
        side = self._match_pose_wrist(hand, ctx)
        if side is None:
            return None
        wrist_y = float(ctx["wrist"][side][1])
        return wrist_y < ctx["shoulder_y"][side] - self.COMMAND_RAISE_MARGIN_TORSO * ctx["torso"]

    def left_fist_state(self, hands: List[LandmarkData], pose: Any = None) -> Tuple[bool, Optional[bool]]:
        """(left hand is a fist, arm raised | None if there is no pose). For the VisionProcessor FSM."""
        left = next((h for h in hands if h.side == "left"), None)
        if left is None:
            return False, None
        fist = left.is_fist()
        raised = self._arm_raised(self._hand_record(left), self._pose_context(pose)) if fist else None
        return fist, raised

    # ===================================================================== DRONY
    def _reset_drony(self):
        self.drony_points: List[np.ndarray] = []
        self.drony_sizes: List[float] = []
        self.drony_tilts: List[float] = []
        self.drony_pose_misses = 0

    def _detect_drony(self, left_hand: Dict[str, Any], right_hand: Dict[str, Any], left_ok: bool) -> bool:
        """DRONY: a flat "paper plane" palm moves diagonally toward the left fist."""
        if not left_ok:
            self._reset_drony()
            return False
        if not self._is_flat_palm(right_hand):
            self.drony_pose_misses += 1
            if self.drony_pose_misses > self.POSE_GRACE_FRAMES:
                self._reset_drony()
            return False
        self.drony_pose_misses = 0
        size = right_hand["size"]
        if size <= 0.0:
            return False
        self.drony_points.append(right_hand["palm_center"])
        self.drony_sizes.append(size)
        self.drony_tilts.append(self._hand_axis_tilt_deg(right_hand["landmarks"]))
        while len(self.drony_points) > self.DRONY_WINDOW_FRAMES:
            self.drony_points.pop(0)
            self.drony_sizes.pop(0)
            self.drony_tilts.pop(0)
        if len(self.drony_points) < self.DRONY_MIN_FRAMES:
            return False

        hand = float(np.median(self.drony_sizes))
        pts = np.array(self.drony_points)
        disp = pts[-1] - pts[0]
        disp_len = float(np.linalg.norm(disp))
        path_len = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        if disp_len < self.DRONY_MIN_PATH_RATIO * hand:
            return False                                   # the hand barely moved
        if path_len <= 1e-9 or disp_len / path_len < self.DRONY_MIN_STRAIGHTNESS:
            return False                                   # wandering, not a sweep
        angle = float(np.degrees(np.arctan2(abs(disp[1]), abs(disp[0]))))
        if not (self.DRONY_MIN_DIAGONAL_DEG <= angle <= self.DRONY_MAX_DIAGONAL_DEG):
            return False                                   # not diagonal
        fist = np.asarray(left_hand["palm_center"], dtype=float)
        approach = float(np.linalg.norm(pts[0] - fist) - np.linalg.norm(pts[-1] - fist))
        if approach < self.DRONY_MIN_APPROACH_RATIO * hand:
            return False                                   # not toward the fist
        if float(np.median(self.drony_tilts)) > self.DRONY_MAX_AXIS_TILT_DEG:
            return False                                   # palm held vertically: not a "paper plane"
        fired = self._fire({"gesture": Gesture.DRONY, "approach_hand_units": approach / hand,
                            "direction_deg": angle})
        self._reset_drony()
        return fired

    # ==================================================================== ROCKET
    def _reset_rocket(self):
        self.rocket_start: Optional[Dict[str, Any]] = None
        self.rocket_y_start: Optional[float] = None   # compatibility: wrist y at the start of the rise

    def _detect_rocket(self, right_hand: Optional[Dict[str, Any]], ctx: Optional[Dict[str, Any]]) -> bool:
        """ROCKET: a flat "paper plane" palm (fingers together) moves from the chest toward the drone and
        up, ending above the head (author's decisions, GESTURES_SPEC.md items 5 and 9).

        The palm faces down or the drone/camera, depending on the viewing angle (item 9, 05.11.2026);
        only a palm turned to the sky (the old interpretation), spread fingers or a fist are not ROCKET.
        Without hand z the orientation cannot be checked: ``palm_down_verified`` / ``palm_orientation`` say so.
        """
        if right_hand is None or not self._is_flat_palm(right_hand):
            self._reset_rocket()
            return False
        facing_up = self._palm_facing_up(right_hand)
        if facing_up is True:
            self._reset_rocket()
            return False
        facing_down = self._palm_facing_down(right_hand)
        if facing_down is None:
            orientation = "unknown"                    # no hand z
        elif facing_down:
            orientation = "down"
        else:
            orientation = "camera" if self._palm_facing(right_hand, (0.0, 0.0, -1.0)) else "side"
        wx, wy = float(right_hand["wrist"][0]), float(right_hand["wrist"][1])
        side = self._match_pose_wrist(right_hand, ctx)
        start = self.rocket_start
        if start is None or wy > start["y"] or start["frames"] >= self.ROCKET_MAX_FRAMES:
            # counting starts from the lowest point of the open palm (or anew after a long pause)
            self.rocket_start = start = {
                "x": wx, "y": wy, "frames": 0,
                "shoulder_y": ctx["shoulder_y"][side] if (ctx is not None and side is not None) else None,
                "torso": ctx["torso"] if ctx is not None else None,
            }
            self.rocket_y_start = wy
            return False
        start["frames"] += 1
        rise = start["y"] - wy
        if rise <= 0.0:
            return False
        if abs(wx - start["x"]) > np.tan(np.radians(self.ROCKET_MAX_TILT_DEG)) * rise:
            return False                                   # the path is not vertical (yet)

        if ctx is not None and side is not None and ctx["nose_y"] is not None and start["shoulder_y"] is not None:
            torso = ctx["torso"]
            started_at_chest = start["y"] >= start["shoulder_y"] - self.ROCKET_START_MAX_ABOVE_SHOULDER_TORSO * torso
            above_head = wy < ctx["nose_y"] - self.ROCKET_ABOVE_HEAD_MARGIN_TORSO * torso
            success, height_verified = started_at_chest and above_head, True
        else:
            success, height_verified = rise > self.ROCKET_MIN_RISE_NO_POSE, False
        if not success:
            return False
        axis_deg = self._hand_axis_from_horizontal_deg(right_hand["landmarks"])
        if axis_deg < self.ROCKET_MIN_AXIS_TILT_DEG:
            return False                                   # an "airplane wing" at the top: a DRONY sweep, not a rocket
        fired = self._fire({"gesture": Gesture.ROCKET, "height_verified": height_verified, "axis_deg": axis_deg,
                            "palm_down_verified": facing_down is True, "palm_orientation": orientation,
                            "rise": rise})
        self._reset_rocket()
        return fired

    # ===================================================================== ORBIT
    @staticmethod
    def _wrap_angle(delta: float) -> float:
        """Normalizes an angle difference into the range (-pi, pi].

        atan2 "jumps" by ~2*pi when crossing +-180 degrees; without normalization such a jump
        looks like an instant rotation by almost a full circle.
        """
        two_pi = 2.0 * np.pi
        return float(np.pi - ((np.pi - delta) % two_pi))

    @classmethod
    def _signed_rotation(cls, angles: List[float]) -> float:
        """Accumulated signed rotation: sum of wrap(a[i] - a[i-1]). A full circle = +-2*pi,
        jitter and back-and-forth motion cancel out (unlike a sum of absolute values)."""
        return float(sum(cls._wrap_angle(a1 - a0) for a0, a1 in zip(angles[:-1], angles[1:])))

    @staticmethod
    def _smooth(values: np.ndarray, window: int) -> np.ndarray:
        """Moving average (window `window`, at the edges a truncated window)."""
        if window <= 1 or len(values) < 2:
            return np.asarray(values, dtype=float)
        kernel = np.ones(window) / window
        padded = np.pad(np.asarray(values, dtype=float), (window // 2, window - 1 - window // 2), mode="edge")
        return np.convolve(padded, kernel, mode="valid")

    def _circle_check(self, u: np.ndarray, v: np.ndarray, normalize: bool,
                      tangent: bool = False) -> Tuple[bool, float, float]:
        """Whether the trajectory (u, v) resembles a full circle: (ok, signed rotation, roundness).

        normalize=True: the axes are scaled to unit spread (for the "x, depth" plane,
        where the units and noise of the axes differ); a degenerate axis means not a circle.
        tangent=True: the direction of motion must also turn a full circle with the radius, and the angle must
        advance steadily (image plane, where a figure-eight lobe or a random loop can otherwise pass after the
        ellipse is stretched to a circle).
        """
        u = np.asarray(u, dtype=float)
        v = np.asarray(v, dtype=float)
        if normalize:
            su, sv = float(np.std(u)), float(np.std(v))
            if su < 1e-9 or sv < 1e-9:
                return False, 0.0, float("inf")
            u, v = (u - u.mean()) / su, (v - v.mean()) / sv
        rel = np.stack([u - u.mean(), v - v.mean()], axis=1)
        radii = np.linalg.norm(rel, axis=1)
        mean_r = float(radii.mean())
        if mean_r < 1e-9:
            return False, 0.0, float("inf")
        rotation = self._signed_rotation([float(a) for a in np.arctan2(rel[:, 1], rel[:, 0])])
        roundness = float(radii.std()) / mean_r
        steps = np.linalg.norm(np.diff(rel, axis=0), axis=1)
        self.orbit_step_ratio = float(steps.mean()) / mean_r if len(steps) else float("inf")
        # quadrature: for a real circle v(t) ~ +-du/dt (90 degree phase shift); for a sway + noise there is no correlation
        du = np.gradient(rel[:, 0])
        if float(np.std(du)) < 1e-9 or float(np.std(rel[:, 1])) < 1e-9:
            quadrature = 0.0
        else:
            quadrature = abs(float(np.corrcoef(rel[:, 1], du)[0, 1]))
        ok = (roundness <= self.ORBIT_MAX_ROUNDNESS
              and quadrature >= self.ORBIT_MIN_QUADRATURE_CORR
              and self.orbit_step_ratio <= self.ORBIT_MAX_STEP_RATIO
              and abs(rotation) >= self.ORBIT_FULL_TURN - self.ORBIT_TURN_TOLERANCE)
        if ok and tangent:
            # the tangent turns together with the radius: a convex loop, not a figure-eight lobe or a random loop
            vel = np.diff(self._smooth(rel[:, 0], 3)), np.diff(self._smooth(rel[:, 1], 3))
            speed = np.hypot(vel[0], vel[1])
            moving = speed > 1e-3 * mean_r
            heading = np.arctan2(vel[1][moving], vel[0][moving])
            turn = self._signed_rotation([float(a) for a in heading]) if len(heading) >= 2 else 0.0
            ok = turn * rotation > 0 and abs(turn) >= self.ORBIT_MIN_TANGENT_TURN
            # and the angle advances steadily: a circle, not a slow loop with back-and-forth steps (a random wander)
            angles = np.arctan2(rel[:, 1], rel[:, 0])
            steps_a = np.array([self._wrap_angle(b - a) for a, b in zip(angles[:-1], angles[1:])])
            ok = ok and float(np.mean(np.sign(steps_a) == np.sign(rotation))) >= self.ORBIT_MIN_MONOTONE_SHARE
        return ok, rotation, roundness

    def _orbit_tail_lengths(self, n: int) -> List[int]:
        """Lengths of the trailing sub-windows to check: the whole window, then every ORBIT_TAIL_STEP_FRAMES
        down to ORBIT_MIN_TAIL_FRAMES."""
        lengths = [n]
        k = n - self.ORBIT_TAIL_STEP_FRAMES
        while k >= max(self.ORBIT_MIN_TAIL_FRAMES, self.ORBIT_MIN_FRAMES):
            lengths.append(k)
            k -= self.ORBIT_TAIL_STEP_FRAMES
        return lengths

    def _reset_orbit(self):
        self.orbit_points: List[np.ndarray] = []
        self.orbit_hand_sizes: List[float] = []
        self.orbit_pose_z: List[float] = []
        self.orbit_index_up: List[bool] = []   # per tracked point: the finger was seen up
        self.orbit_pose_misses = 0
        self.orbit_axis_ratio: float = 0.0
        self.orbit_depth_snr: Dict[str, float] = {}
        self.orbit_angles: List[float] = []
        self.orbit_rotation: float = 0.0
        self.orbit_depth_range: float = 0.0
        self.orbit_step_ratio: float = 0.0

    def _orbit_miss(self) -> None:
        """A frame without the ORBIT pose (finger mis-read, a hand or the left fist lost): the trajectory survives
        ORBIT_POSE_GRACE_FRAMES consecutive such frames, then it restarts."""
        if not self.orbit_points:
            self.orbit_pose_misses = 0
            return
        self.orbit_pose_misses += 1
        if self.orbit_pose_misses > self.ORBIT_POSE_GRACE_FRAMES:
            self._reset_orbit()

    def _orbit_push(self, right_hand: Dict[str, Any], ctx: Optional[Dict[str, Any]], index_up: bool) -> None:
        side = self._match_pose_wrist(right_hand, ctx)
        pose_z = ctx["wrist_z"][side] if (ctx is not None and side is not None) else None
        self.orbit_points.append(right_hand["palm_center"])
        self.orbit_hand_sizes.append(right_hand["size"])
        self.orbit_pose_z.append(float("nan") if pose_z is None else float(pose_z))
        self.orbit_index_up.append(bool(index_up))
        while len(self.orbit_points) > self.ORBIT_WINDOW_FRAMES:
            self.orbit_points.pop(0)
            self.orbit_hand_sizes.pop(0)
            self.orbit_pose_z.pop(0)
            self.orbit_index_up.pop(0)

    @staticmethod
    def _principal_axes(u: np.ndarray, v: np.ndarray) -> Tuple[float, float, np.ndarray, np.ndarray]:
        """Principal axes of the trajectory (u, v): (std along the major axis, std along the minor axis,
        coordinates along the major axis, coordinates along the minor axis), centered."""
        rel = np.stack([u - u.mean(), v - v.mean()], axis=1)
        cov = np.cov(rel, rowvar=False) if len(rel) >= 2 else np.zeros((2, 2))
        evals, evecs = np.linalg.eigh(cov)          # ascending
        minor_axis, major_axis = evecs[:, 0], evecs[:, 1]
        a = rel @ major_axis
        b = rel @ minor_axis
        return (float(np.sqrt(max(evals[1], 0.0))), float(np.sqrt(max(evals[0], 0.0))), a, b)

    def _image_plane_check(self, x_units: np.ndarray, y_units: np.ndarray, index_up: np.ndarray
                           ) -> Tuple[bool, float, float]:
        """A circle in the frame plane at any viewing angle: the trajectory is aligned to its principal axes and
        the minor axis is stretched to the major one (an ellipse becomes a circle), then the usual circle check.
        The whole window first, then its tails: a real circle is ~1 s, the window is ~3 s, and the frames before
        the circle (the hand moving into place) spoil the roundness of the whole window."""
        rotation, roundness = 0.0, float("inf")
        for k in self._orbit_tail_lengths(len(x_units)):
            if float(np.mean(index_up[-k:])) < self.ORBIT_MIN_INDEX_UP_SHARE:
                continue
            major, minor, a, b = self._principal_axes(x_units[-k:], y_units[-k:])
            if major < 1e-9:
                continue
            ratio = minor / major
            self.orbit_axis_ratio = max(self.orbit_axis_ratio, ratio)
            if (ratio < self.ORBIT_MIN_ELLIPSE_AXIS_RATIO or float(np.ptp(a)) < self.ORBIT_MIN_MAJOR_RANGE_RATIO
                    or float(np.ptp(b)) < self.ORBIT_MIN_MINOR_RANGE_RATIO
                    or self._snr(b) < self.ORBIT_MIN_MINOR_SNR):
                continue
            ok, rotation, roundness = self._circle_check(a / major, b / minor, normalize=False, tangent=True)
            if ok:
                return True, rotation, roundness
        return False, rotation, roundness

    def _snr(self, values: np.ndarray) -> float:
        """Signal-to-noise of a series: std of its moving average / std of the residual (frame-to-frame noise)."""
        values = np.asarray(values, dtype=float)
        smooth = self._smooth(values, self.ORBIT_SNR_SMOOTH_FRAMES)
        noise = float(np.std(values - smooth))
        signal = float(np.std(smooth))
        if noise <= 1e-12:
            return float("inf") if signal > 1e-12 else 0.0
        return signal / noise

    def _detect_orbit(self, left_hand: Dict[str, Any], right_hand: Dict[str, Any], left_ok: bool,
                      ctx: Optional[Dict[str, Any]]) -> bool:
        """ORBIT ("compass"): raised left fist, the right hand with the index finger up draws a circle.

        Main variant: a circle in the horizontal plane: the signed rotation in the plane
        (hand x, depth) after axis normalization; depth comes from the visible hand size
        (dz/S = f*(1/s - 1/s_ref), only if it stands out of the size noise) and/or from the pose wrist z.
        A circle in the frame plane at any viewing angle (an ellipse for a horizontal circle seen from a low or
        high camera, or a "clock face") is also counted.
        """
        if not left_ok or right_hand["size"] <= 0.0:
            self._orbit_miss()
            return False
        index_up = self._is_index_up(right_hand)
        if not index_up:
            self._orbit_miss()
            if self.orbit_points:
                self._orbit_push(right_hand, ctx, index_up=False)   # the hand keeps moving along the circle
            return False
        self.orbit_pose_misses = 0
        self._orbit_push(right_hand, ctx, index_up=True)
        if len(self.orbit_points) < self.ORBIT_MIN_FRAMES:
            return False

        pts = np.array(self.orbit_points)
        sizes = np.array(self.orbit_hand_sizes)
        flags = np.array(self.orbit_index_up, dtype=bool)
        hand = float(np.median(sizes))
        x_units = pts[:, 0] / hand
        y_units = pts[:, 1] / hand

        if float(np.ptp(pts[:, 0])) < self.ORBIT_MIN_X_RANGE_RATIO * hand:
            return False                                   # the hand is almost stationary (only the finger rotates / jitter)
        fist = np.asarray(left_hand["palm_center"], dtype=float)
        if float(np.linalg.norm(pts.mean(axis=0) - fist)) > self.ORBIT_MAX_DIST_TO_FIST * hand:
            return False                                   # the circle is drawn far from the left fist

        # --- depth in hand sizes: from the visible size (if above its noise) and/or from the pose wrist z ---
        # Only sources with a sufficient range are used; if both are, they are averaged.
        raw = {"size": self.ORBIT_FOCAL_NORMALIZED * (1.0 / sizes - 1.0 / hand)}
        pose_z = np.array(self.orbit_pose_z)
        valid = np.isfinite(pose_z)
        if valid.mean() >= self.ORBIT_POSE_Z_MIN_VALID_SHARE:
            z_ref = float(np.nanmedian(pose_z))
            raw["pose"] = (np.where(valid, pose_z, z_ref) - z_ref) / hand
        self.orbit_depth_snr = {k: self._snr(v) for k, v in raw.items()}
        proxies = {k: self._smooth(v, self.ORBIT_DEPTH_SMOOTH_FRAMES) for k, v in raw.items()}
        usable = {k: v for k, v in proxies.items() if float(np.ptp(v)) >= self.ORBIT_MIN_DEPTH_RANGE_RATIO
                  and self.orbit_depth_snr[k] >= self.ORBIT_DEPTH_MIN_SNR}
        if usable:
            depth_s = np.mean(np.stack(list(usable.values())), axis=0)
            depth_source = "+".join(sorted(usable))
        else:
            depth_s, depth_source = proxies["size"], "size"
        x_s = self._smooth(x_units, self.ORBIT_DEPTH_SMOOTH_FRAMES)
        self.orbit_depth_range = float(np.ptp(depth_s))

        plane = None
        rotation, roundness = 0.0, float("inf")
        x_range_units = float(np.ptp(x_s))
        depth_aspect = self.orbit_depth_range / x_range_units if x_range_units > 1e-9 else 0.0
        if (usable and self.orbit_depth_range >= self.ORBIT_MIN_DEPTH_RANGE_RATIO
                and depth_aspect >= self.ORBIT_MIN_DEPTH_ASPECT
                and float(np.mean(flags)) >= self.ORBIT_MIN_INDEX_UP_SHARE):
            ok, rotation, roundness = self._circle_check(x_s, depth_s, normalize=True)
            if ok:
                plane = "horizontal"
        if plane is None:
            self.orbit_axis_ratio = 0.0
            ok, rotation, roundness = self._image_plane_check(x_units, y_units, flags)
            if ok:
                plane = "image"
        # telemetry: rotation in the frame plane over the current window
        rel = pts - pts.mean(axis=0)
        self.orbit_angles = [float(a) for a in np.arctan2(rel[:, 1], rel[:, 0])]
        self.orbit_rotation = self._signed_rotation(self.orbit_angles)
        if plane is None:
            return False
        fired = self._fire({"gesture": Gesture.ORBIT, "plane": plane, "rotation": rotation,
                            "roundness": roundness, "depth_range_hand_units": self.orbit_depth_range,
                            "depth_aspect": depth_aspect, "depth_source": depth_source if usable else None,
                            "depth_snr": dict(self.orbit_depth_snr), "axis_ratio": self.orbit_axis_ratio,
                            "index_up_share": float(np.mean(flags))})
        self._reset_orbit()
        return fired

    # ==================================================================== FOLLOW
    def _reset_follow(self):
        self.follow_frames = 0                 # right-fist frames inside the window
        self.follow_grace = 0                  # consecutive frames without a right fist
        self.follow_window: List[bool] = []    # last FOLLOW_WINDOW_FRAMES flags "right fist seen"

    def _follow_push(self, fist_seen: bool) -> None:
        self.follow_window.append(fist_seen)
        while len(self.follow_window) > self.FOLLOW_WINDOW_FRAMES:
            self.follow_window.pop(0)
        self.follow_frames = int(sum(self.follow_window))

    def _detect_follow(self, left_hand: Optional[Dict[str, Any]], right_hand: Optional[Dict[str, Any]],
                       left_ok: bool, ctx: Optional[Dict[str, Any]] = None) -> bool:
        """FOLLOW: raised left fist + the right fist at the same level on the other side of the body, held ~1 s.

        Counted as FOLLOW_HOLD_FRAMES right-fist frames inside the last FOLLOW_WINDOW_FRAMES frames while the
        left fist stays raised; the right hand may be lost or mis-read for FOLLOW_GRACE_FRAMES in a row.
        "Same level" and "other side" are measured between the two palm centers: in torso lengths with a pose
        (``level_verified: True``), in hand sizes without one.
        """
        if not left_ok or left_hand is None:
            self._reset_follow()
            return False
        fist_seen = False
        level_verified = False
        if right_hand is not None and right_hand["is_fist"]:
            lc = np.asarray(left_hand["palm_center"], dtype=float)
            rc = np.asarray(right_hand["palm_center"], dtype=float)
            dy, dx = abs(float(rc[1] - lc[1])), abs(float(rc[0] - lc[0]))
            if ctx is not None:
                level_verified = True
                unit, tol, sep = ctx["torso"], self.FOLLOW_LEVEL_TOLERANCE_TORSO, self.FOLLOW_MIN_SEPARATION_TORSO
            else:
                unit, tol, sep = right_hand["size"], self.FOLLOW_LEVEL_TOLERANCE_HANDS, self.FOLLOW_MIN_SEPARATION_HANDS
            fist_seen = unit > 0.0 and dy <= tol * unit and dx >= sep * unit
        if fist_seen:
            self.follow_grace = 0
        else:
            if self.follow_frames == 0:
                return False
            self.follow_grace += 1
            if self.follow_grace > self.FOLLOW_GRACE_FRAMES:
                self._reset_follow()
                return False
        self._follow_push(fist_seen)
        if fist_seen and self.follow_frames >= self.FOLLOW_HOLD_FRAMES:
            fired = self._fire({"gesture": Gesture.FOLLOW, "frames": self.follow_frames,
                                "window_frames": len(self.follow_window), "level_verified": level_verified})
            self._reset_follow()
            return fired
        return False

    def detect(self, hands: List[LandmarkData], pose: Any = None) -> str:
        """One frame: hand gestures (21 landmarks per hand), optionally the body pose (33 landmarks).

        pose is an ndarray (33, 3|4) in MediaPipe Pose format or LandmarkData; None means no pose.
        Check details are in ``self.last_info`` (for example, left_fist_raised: True/False/None).
        """
        self.last_info = {}
        self.cooldowns = {g: n - 1 for g, n in self.cooldowns.items() if n > 1}
        if not hands:
            self._command_miss()
            self._reset_windows()
            return Gesture.NONE

        current_hands = [self._hand_record(h) for h in hands]
        left_hand = self._get_hand(current_hands, "left")
        right_hand = self._get_hand(current_hands, "right")
        ctx = self._pose_context(pose)

        fist = bool(left_hand is not None and left_hand["is_fist"])
        raised = self._arm_raised(left_hand, ctx) if fist else None
        left_ok = fist and raised is not False           # without pose: as before (not verified)
        self.last_info.update({"left_fist": fist, "left_fist_raised": raised, "pose_available": ctx is not None})

        if left_hand is not None and right_hand is not None:
            if self._detect_drony(left_hand, right_hand, left_ok):
                return Gesture.DRONY
            if self._detect_orbit(left_hand, right_hand, left_ok, ctx):
                return Gesture.ORBIT
        else:
            self._reset_drony()
            self._orbit_miss()           # a hand lost for a few frames does not restart the circle

        if self._detect_follow(left_hand, right_hand, left_ok, ctx):
            return Gesture.FOLLOW

        if right_hand is not None:
            if self._detect_rocket(right_hand, ctx):
                return Gesture.ROCKET
        else:
            self._reset_rocket()

        if left_hand is not None and left_ok:
            self.command_miss_frames = 0
            if self.command_mode_start_time is None:
                self.command_mode_start_time = time.time()
            elif time.time() - self.command_mode_start_time >= self.COMMAND_HOLD_SECONDS:
                self._fire({"gesture": Gesture.COMMAND_MODE, "arm_raised_verified": raised is True})
                return Gesture.COMMAND_MODE
        else:
            self._command_miss()

        self._update_history(hands)
        return Gesture.NONE
