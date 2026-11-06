import numpy as np
from typing import Optional, Dict, Any, List, Tuple, Union
from vision_engine.gesture_detector import GestureDetector, Gesture
from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.sine_control import SineControl

# Feedback to the person (06.11.2026, clip DJI_20261105095429_0001_D): the author started the right-hand command ~2.5 s
# after raising the fist, before the 3 s window closed, because nothing showed that command mode was on. When command
# mode is entered the drone gets a FEEDBACK command: an indication only (LED blink by default), no new movement. The
# protocol frame is DroneCommandPacket.CMD_FEEDBACK + payloads.FeedbackPayload.
FEEDBACK_COMMAND_READY = "COMMAND_READY"
FEEDBACK_PATTERN_LED_BLINK = "LED_BLINK"


def feedback_command(event: str = FEEDBACK_COMMAND_READY, pattern: str = FEEDBACK_PATTERN_LED_BLINK,
                     count: int = 2, duration_s: float = 0.2) -> Dict[str, Any]:
    """A FEEDBACK command for the drone: ``count`` pulses of ``pattern`` lasting ``duration_s`` each; no motion."""
    return {"type": "FEEDBACK", "event": event, "pattern": pattern, "count": int(count),
            "duration_s": float(duration_s)}


class KalmanFilter1D:
    def __init__(self, process_variance: float, measurement_variance: float):
        self.process_variance = process_variance
        self.measurement_variance = measurement_variance
        self.posteriated_estimate = 0.0
        self.error_covariance = 1.0
        self.is_initialized = False

    def update(self, measurement: float) -> float:
        if not self.is_initialized:
            self.posteriated_estimate = measurement
            self.is_initialized = True
            return self.posteriated_estimate

        priori_estimate = self.posteriated_estimate
        priori_error_covariance = self.error_covariance + self.process_variance
        kalman_gain = priori_error_covariance / (priori_error_covariance + self.measurement_variance)
        self.posteriated_estimate = priori_estimate + kalman_gain * (measurement - priori_estimate)
        self.error_covariance = (1 - kalman_gain) * priori_error_covariance
        return self.posteriated_estimate


class VisionProcessor:
    """
    Extended FSM that handles both target tracking and gesture commands.

    States:
      IDLE                - Default, waiting for target or fist
      PRE_COMMAND         - Target or left fist detected (timer ticking)
      COMMAND_READY       - Left fist held 3s, waiting for command gesture
      ACTIVE_GESTURE      - A gesture command was executed (transient)
      ACTIVE_MODE         - Legacy target-tracking mode

    The body pose (pose_input, 33 MediaPipe Pose landmarks) is used twice:
      * by the hand detector: "left arm raised" for COMMAND (and all gestures with a left fist),
        "above the head" for ROCKET, the wrist z for the horizontal ORBIT circle;
      * by SineControl: a single "sit down" signal (sideways -> arm forward -> arm down, a squat reinforces it),
        which is returned immediately as {'intent_name': 'EXECUTE_SINE_LAND', 'command': 'LAND', ...}.
    If a COMMAND fist is being shown by a clearly visible hand (LandmarkData.confidence >= HAND_CONFIDENCE_THRESHOLD
    or a legacy gesture string), hand gestures take priority: the frame is treated as empty for SineControl
    (the sequence is paused, not reset); an executed hand command resets SineControl. A merely visible hand
    does not pause it: on real MediaPipe output (clip DJI_20261105095429_0001_D) hands hanging at the sides are
    detected with confidence > 0.9 in 92 % of frames, including the whole "sit down" sequence, so the old rule
    "any confident hand pauses the pose" made the pose landing unreachable in flight. Confirmed by the author
    (GESTURES_SPEC.md item 10, 06.11.2026): "sit down" is the long-range EMERGENCY signal for when the drone no longer
    reads the hands, so a visible hand must not block it.
    Results mark what was verified: arm_raised_verified, height_verified, palm_down_verified.

    Entering command mode (COMMAND_MODE_ENTERED) carries ``'feedback': feedback_command()``: the node forwards it to
    the drone (CMD_FEEDBACK, LED blink) so that the person sees that the right-hand command may start now.
    A right-hand command recognized while the fist is still being counted, at most EARLY_COMMAND_BUFFER_SECONDS before
    COMMAND_READY, is not lost: it is kept and executed on the frame after COMMAND_MODE_ENTERED (``'buffered': True``).
    On the clip the author's DRONY sweep finished 0.42 s before the 3 s window closed. Set the constant to 0 to disable.

    Author's decision (chat 01.11.2026): command mode lives while the left fist is shown. If after the 3 s fist
    there was no right-hand signal and the fist is WITHDRAWN (lowered/unclenched) for longer than COMMAND_FIST_RELEASE_SECONDS,
    that is a cancel: COMMAND_READY -> IDLE, and {'intent_name': 'COMMAND_MODE_CANCELLED', ...} is returned.
    """
    DEFAULT_CONFIDENCE_THRESHOLD = 0.7
    HAND_CONFIDENCE_THRESHOLD = 0.6
    PRE_COMMAND_GRACE_SECONDS = 0.15     # PRE_COMMAND: the fist may be mis-read/lost for up to this long without restarting the 3 s
                                         # count (real MediaPipe output flickers for 1-2 frames; see GestureDetector.COMMAND_GRACE_FRAMES)
    COMMAND_HOLD_SECONDS = 3.0           # the left fist is held this long -> COMMAND_READY (author)
    EARLY_COMMAND_BUFFER_SECONDS = 0.7   # a right-hand command recognized <= 0.7 s before COMMAND_READY (the fist still held)
                                         # is executed right after it (the session's proposal; the author decides; 0 = off)
    HAND_COMMANDS = (Gesture.DRONY, Gesture.ROCKET, Gesture.ORBIT, Gesture.FOLLOW)
    COMMAND_FIST_RELEASE_SECONDS = 1.0   # COMMAND_READY: fist not visible/lowered for longer than this without a right-hand command ->
                                         # command mode is cancelled (tolerance for MediaPipe blinking is the session's choice)

    def __init__(self, confidence_threshold: float = DEFAULT_CONFIDENCE_THRESHOLD,
                 sine_control: Optional[SineControl] = None):
        self.confidence_threshold = confidence_threshold
        self.state = "IDLE"
        self.timer = 0.0
        self.kf_confidence = KalmanFilter1D(process_variance=0.05, measurement_variance=0.2)
        self.gesture_detector = GestureDetector()
        self.sine_control = sine_control if sine_control is not None else SineControl()
        self.fist_release_timer = 0.0   # COMMAND_READY: how many consecutive seconds the left fist has been not visible/lowered
        self.fist_gap_timer = 0.0       # PRE_COMMAND: consecutive seconds without the fist inside the 3 s count
        self.last_left_fist = False     # the left fist was counted in the last frame (for cancelling a landing by a "withdrawn fist")
        self.early_command: Optional[Dict[str, Any]] = None  # a right-hand command seen just before COMMAND_READY

    def reset(self):
        self.state = "IDLE"
        self.timer = 0.0
        self.fist_release_timer = 0.0
        self.fist_gap_timer = 0.0
        self.last_left_fist = False
        self.early_command = None
        self.gesture_detector.reset()
        self.sine_control.reset()

    def _hands_confident(self, visual_input: Optional[Union[str, List[LandmarkData]]]) -> bool:
        """The palm is clearly visible -> hand gestures take priority over pose gestures."""
        if isinstance(visual_input, str):
            return bool(visual_input)
        if isinstance(visual_input, list):
            return any(getattr(h, "confidence", 1.0) >= self.HAND_CONFIDENCE_THRESHOLD
                       for h in visual_input)
        return False

    def _process_pose(self,
                      visual_input: Optional[Union[str, List[LandmarkData]]],
                      pose_input: Optional[Any], hand_priority: bool = False) -> Optional[Dict[str, Any]]:
        """SineControl: the "sit down" intent or None.

        hand_priority (a COMMAND fist shown by a clearly visible hand) -> the frame is empty for the pose
        (the sequence is paused and expires by the machine's timeout, but is not reset by a single such frame).
        """
        gesture = self.sine_control.update(None if hand_priority else pose_input)
        if gesture == Gesture.NONE:
            return None
        result = dict(self.sine_control.last_result or {})
        return {"intent_name": f"EXECUTE_{gesture}", "gesture": gesture, "source": "pose",
                "command": SineControl.GESTURE_COMMANDS.get(gesture),
                "confidence": result.get("confidence"), "squat": result.get("squat"),
                "arm": result.get("arm")}

    def _left_fist_state(self,
                         visual_input: Optional[Union[str, List[LandmarkData]]],
                         pose_input: Optional[Any] = None) -> Tuple[bool, Optional[bool]]:
        """(left fist counted, arm raised: True/False/None=no pose).

        By the specification, the COMMAND fist counts only with a raised arm (wrist above the shoulder
        by the pose). Without a pose the previous behavior applies, but the raise is flagged as unverified (None).
        """
        if visual_input is None:
            return False, None
        if isinstance(visual_input, str):
            return visual_input in ("left_fist", "fist"), None
        if isinstance(visual_input, list):
            fist, raised = self.gesture_detector.left_fist_state(visual_input, pose_input)
            return (fist and raised is not False), raised
        return False, None

    def _is_left_fist(self, visual_input: Optional[Union[str, List[LandmarkData]]],
                      pose_input: Optional[Any] = None) -> bool:
        return self._left_fist_state(visual_input, pose_input)[0]

    def _get_command_gesture(self,
                              visual_input: Optional[Union[str, List[LandmarkData]]],
                              pose_input: Optional[Any] = None
                              ) -> str:
        """Returns a Gesture constant, or Gesture.NONE."""
        if visual_input is None:
            return Gesture.NONE
        if isinstance(visual_input, str):
            gesture_map = {
                "fist": Gesture.COMMAND_MODE,
                "left_fist": Gesture.COMMAND_MODE,
                "right_hand_vertical": Gesture.ROCKET,
                "right_hand_circle": Gesture.ORBIT,
                "right_hand_grasp_wrist": Gesture.FOLLOW,   # legacy name; since 05.11.2026 FOLLOW = mirrored right fist
                "right_fist": Gesture.FOLLOW,
                "right_hand_diagonal": Gesture.DRONY,
            }
            return gesture_map.get(visual_input, Gesture.NONE)
        elif isinstance(visual_input, list):
            return self.gesture_detector.detect(visual_input, pose=pose_input)
        return Gesture.NONE

    def _gesture_details(self) -> Dict[str, Any]:
        """Check flags of the last hand gesture (height_verified, palm_down_verified, plane, ...)."""
        return {k: v for k, v in self.gesture_detector.last_gesture_info.items() if k != "gesture"}

    def process(self,
                dt: float,
                sensor_data: dict,
                detections: Optional[List[Dict[str, Any]]] = None,
                visual_input: Optional[Union[str, List[LandmarkData]]] = None,
                pose_input: Optional[Any] = None
                ) -> Optional[Dict[str, Any]]:
        """One frame.

        visual_input: hand gestures: a list of LandmarkData (21 landmarks) or a legacy string;
        pose_input:   body pose for SineControl: ndarray (33, 3|4) in MediaPipe Pose format
                       or LandmarkData; None means there is no pose in the frame.
        """
        if detections is None:
            detections = []

        # Legacy string visual_input without detections → inject fake target
        if isinstance(visual_input, str) and not detections:
            if visual_input in ("left_fist", "right_hand_vertical",
                                "right_hand_circle", "right_hand_grasp_wrist",
                                "right_hand_diagonal"):
                detections = [{"label": "target_drone", "confidence": 0.9}]

        noise_level = sensor_data.get("noise_level", 0.02)
        self.kf_confidence.measurement_variance = 0.1 + (noise_level * 5)

        target_found = any(d.get('label') == 'target_drone' for d in detections)
        max_conf = 0.0
        if target_found:
            target_confs = [d['confidence'] for d in detections if d.get('label') == 'target_drone']
            max_conf = max(target_confs) if target_confs else 0.0
        smoothed_confidence = self.kf_confidence.update(max_conf)

        left_fist, arm_raised = self._left_fist_state(visual_input, pose_input)
        self.last_left_fist = bool(left_fist)
        command = self._get_command_gesture(visual_input, pose_input)

        # ---------- SineControl: body pose (long range) ----------
        pose_intent = self._process_pose(visual_input, pose_input,
                                         hand_priority=bool(left_fist) and self._hands_confident(visual_input))
        if pose_intent is not None:
            return pose_intent

        # ---------- FSM ----------
        if self.state == "IDLE":
            if left_fist or target_found:
                self.state = "PRE_COMMAND"
                self.timer = 0.0
                self.early_command = None   # a buffered command belongs to one fist count only
                return None
            return None

        if self.state == "PRE_COMMAND":
            # If left fist is held for 3s → COMMAND_READY
            if left_fist:
                self.timer += dt
                self.fist_gap_timer = 0.0
                remaining = self.COMMAND_HOLD_SECONDS - self.timer
                if command in self.HAND_COMMANDS and remaining <= self.EARLY_COMMAND_BUFFER_SECONDS:
                    self.early_command = {"gesture": command, "details": self._gesture_details(),
                                          "early_by_s": round(max(remaining, 0.0), 3)}
                if self.timer >= self.COMMAND_HOLD_SECONDS:
                    self.state = "COMMAND_READY"
                    self.timer = 0.0
                    self.fist_release_timer = 0.0
                    return {"intent_name": "COMMAND_MODE_ENTERED", "gesture": Gesture.COMMAND_MODE,
                            "arm_raised_verified": arm_raised is True, "feedback": feedback_command()}
                return None
            # A short gap in the fist (mis-read / lost hand) does not restart the count
            if self.timer > 0.0 and self.fist_gap_timer + dt <= self.PRE_COMMAND_GRACE_SECONDS:
                self.fist_gap_timer += dt
                return None
            self.fist_gap_timer = 0.0
            # If target was detected and timer passed → legacy ACTIVE_MODE
            if target_found:
                self.timer += dt
                if self.timer >= 2.0:
                    self.state = "ACTIVE_MODE"
                    self.timer = 0.0
                    return {"intent_name": "INTENT_ACTIVATE_TRACKING", "target_id": 1, "scan_mode": 2,
                            "confidence": smoothed_confidence}
                return None
            # Nothing detected → IDLE
            self.state = "IDLE"
            self.timer = 0.0
            self.early_command = None
            return None

        if self.state == "COMMAND_READY":
            early, self.early_command = self.early_command, None
            if command in self.HAND_COMMANDS:
                self.state = "IDLE"
                self.sine_control.reset()   # a hand command was given: the unfinished pose sequence is not needed
                result = {"intent_name": f"EXECUTE_{command}", "gesture": command}
                result.update(self._gesture_details())
                return result
            if early is not None:
                # the command was shown just before the window closed: execute it now (the fist was held throughout)
                self.state = "IDLE"
                self.sine_control.reset()
                result = {"intent_name": f"EXECUTE_{early['gesture']}", "gesture": early["gesture"]}
                result.update(early["details"])
                result.update({"buffered": True, "early_by_s": early["early_by_s"]})
                return result
            # Author's decision: the fist is withdrawn and there was no right-hand signal -> cancel command mode
            if left_fist:
                self.fist_release_timer = 0.0
            else:
                self.fist_release_timer += dt
                if self.fist_release_timer > self.COMMAND_FIST_RELEASE_SECONDS:
                    self.state = "IDLE"
                    self.timer = 0.0
                    self.fist_release_timer = 0.0
                    return {"intent_name": "COMMAND_MODE_CANCELLED", "gesture": Gesture.COMMAND_MODE,
                            "reason": "left_fist_withdrawn"}
            if target_found and smoothed_confidence >= self.confidence_threshold:
                return {"intent_name": "INTENT_ACTIVATE_TRACKING", "target_id": 1, "scan_mode": 2,
                        "confidence": smoothed_confidence}
            return None

        if self.state == "ACTIVE_MODE":
            if not target_found:
                self.state = "IDLE"
                return None
            if smoothed_confidence >= self.confidence_threshold:
                return {"intent_name": "INTENT_ACTIVATE_TRACKING", "target_id": 1, "scan_mode": 2,
                        "confidence": smoothed_confidence}
            self.state = "PRE_COMMAND"
            self.timer = 0.0
            return None

        return None

if __name__ == "__main__":
    print("=== Testing VisionProcessor FSM + Gesture Integration ===")

    print("\n--- Scenario 1: Gesture command flow (LandmarkData input) ---")
    proc = VisionProcessor(0.7)
    print(f"State: {proc.state}")

    left_lm = np.zeros((21, 3))
    left_lm[0] = [0, 0, 0]
    h_left = LandmarkData(left_lm, side="left")

    res = proc.process(0.1, {"noise_level": 0.02}, visual_input=[h_left])
    print(f"  Left fist → State: {proc.state}, Result: {res}")

    for i in range(29):
        proc.process(0.1, {"noise_level": 0.02}, visual_input=[h_left])
    res = proc.process(0.1, {"noise_level": 0.02}, visual_input=[h_left])
    print(f"  After ~3s fist → State: {proc.state}, Result: {res}")

    # Hand gestures with motion (DRONY/ORBIT/ROCKET): see tests/test_gestures.py

    print("\n--- Scenario 2: Legacy target tracking ---")
    proc.reset()
    proc.process(0.5, {"noise_level": 0.02}, [{"label": "target_drone", "confidence": 0.9}])
    print(f"  State after first target: {proc.state}")
    for i in range(3):
        proc.process(0.5, {"noise_level": 0.02}, [{"label": "target_drone", "confidence": 0.9}])
    print(f"  State after 4×0.5s timer: {proc.state}")
    res = proc.process(0.5, {"noise_level": 0.02}, [{"label": "target_drone", "confidence": 0.9}])
    print(f"  Should enter ACTIVE_MODE → State: {proc.state}, Result: {res}")

    print("\n--- Scenario 3: Legacy string visual_input ---")
    proc2 = VisionProcessor(0.7)
    res = proc2.process(0.1, {"noise_level": 0.02}, visual_input="left_fist")
    print(f"  State after left_fist string: {proc2.state}")
    for i in range(29):
        proc2.process(0.1, {"noise_level": 0.02}, visual_input="left_fist")
    res = proc2.process(0.1, {"noise_level": 0.02}, visual_input="left_fist")
    print(f"  After ~3s fist: {res}")
    res = proc2.process(0.1, {"noise_level": 0.02}, visual_input="right_hand_diagonal")
    print(f"  right_hand_diagonal → Result: {res}")
