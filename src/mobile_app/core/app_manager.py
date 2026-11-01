import numpy as np
from vision_engine.processor import VisionProcessor
from vision_engine.land_confirm import (LandConfirmation, land_command, CANCEL_HAND_GESTURE,
                                        CANCEL_LEFT_FIST_WITHDRAWN, EVENT_CONFIRMED)


class MobileAppManager:
    """FSM of the mobile app (phone → drone).

    Landing on the "land" signal (SineControl, the author's decision GESTURES_SPEC.md item 7) — only with confirmation:
    ``EXECUTE_SINE_LAND`` → ``LAND_PENDING`` (``LandConfirmation`` timer, the person holds the pose) →
    ``SET_ACTION LAND`` (once, ``keep_recording: True`` — do not interrupt recording) → ``LANDING``.
    Cancellation before the descent starts: the cancel gesture is a LOWERED left fist (the author's decision), as well as leaving the pose /
    losing the pose for longer than the grace period / a hand command gesture (a safeguard). The signal is accepted in any mode
    (including FOLLOW). After the descent starts, gestures and repeated signals are ignored. The phone does not
    control thrust — while waiting, no commands are issued (the drone hovers by itself).
    """

    LAND_CONFIRM_SECONDS = LandConfirmation.CONFIRM_SECONDS        # 3 s of holding the pose after the signal
    LAND_POSE_GRACE_SECONDS = LandConfirmation.POSE_GRACE_SECONDS  # 0.5 s grace for pose "blinking"/loss

    def __init__(self, target_altitude: float = 5.0):
        self.vision = VisionProcessor(confidence_threshold=0.7)
        self.target_altitude = target_altitude
        self.is_running = False
        self.current_state = "IDLE"
        self.state_timer = 0.0
        self.current_action = None
        self.land_confirm = LandConfirmation(confirm_seconds=self.LAND_CONFIRM_SECONDS,
                                             pose_grace_seconds=self.LAND_POSE_GRACE_SECONDS)
        self.land_events = []
        self._state_before_land = None
        self._land_fist_seen = False

    def start(self):
        self.is_running = True
        print("[MobileApp] Engine Started.")

    def stop(self):
        self.is_running = False
        print("[MobileApp] Engine Stopped.")

    @staticmethod
    def _is_hand_intent(intent: str) -> bool:
        if not intent or intent.startswith('EXECUTE_SINE_'):
            return False
        return intent == 'COMMAND_MODE_ENTERED' or intent.startswith('EXECUTE_')

    def _land_event(self, event):
        self.land_events.append(event)
        return event

    def process(self, dt: float, sensor_data: dict, visual_input=None, pose_input=None) -> dict:
        """One frame. visual_input — hand gestures (LandmarkData or a legacy string), pose_input — the body pose
        (33 MediaPipe Pose points) for SineControl."""
        if not self.is_running:
            return None

        command = self.vision.process(dt, sensor_data, visual_input=visual_input, pose_input=pose_input)
        intent = command.get('intent_name', '') if command else ''

        # ---------- landing on the "land" signal (with confirmation, item 7) ----------
        if self.current_state == "LANDING":
            return None                                  # descent started — gestures and repeats are ignored
        if intent == 'EXECUTE_SINE_LAND':
            event = self.land_confirm.request(command)
            if event is None:                            # repeated signal while waiting
                return None
            self._state_before_land = self.current_state
            self.current_state = "LAND_PENDING"
            self.current_action = None                   # ROCKET/ORBIT interrupted, not resumed after cancellation
            self.state_timer = 0.0
            self._land_fist_seen = False
            return self._land_event(event)
        if self.current_state == "LAND_PENDING":
            if self.vision.last_left_fist:               # fist shown — wait to see whether it is lowered (cancel gesture)
                self._land_fist_seen = True
                cancel = None
            elif self._land_fist_seen:
                cancel = CANCEL_LEFT_FIST_WITHDRAWN
            else:
                cancel = CANCEL_HAND_GESTURE if self._is_hand_intent(intent) else None
            event = self.land_confirm.update(dt, self.vision.sine_control.land_pose_held(), cancel=cancel)
            if event is None:
                return None
            self._land_event(event)
            if event['event'] == EVENT_CONFIRMED:
                self.current_state = "LANDING"
                self._state_before_land = None
                return land_command('sine_land', confidence=event.get('confidence'), squat=event.get('squat'),
                                    arm=event.get('arm'), held_seconds=event.get('held_seconds'))
            prev = self._state_before_land
            self.current_state = "COMMAND_MODE" if prev in ("ACTION_MODE", None) else prev
            self._state_before_land = None
            return event

        # VisionProcessor contract (vision_engine/processor.py):
        #   {'intent_name': 'COMMAND_MODE_ENTERED', 'gesture': 'COMMAND_MODE'}  — fist held for 3 s
        #   {'intent_name': 'EXECUTE_<GESTURE>',   'gesture': <GESTURE>}        — command gesture
        #   {'intent_name': 'INTENT_ACTIVATE_TRACKING', ...}                     — legacy target tracking
        # The 3 s fist-hold countdown is done by VisionProcessor itself.
        if intent == 'COMMAND_MODE_ENTERED':
            self.current_state = "COMMAND_MODE"
            self.state_timer = 0.0
            self.current_action = None
            return None

        if intent == 'COMMAND_MODE_CANCELLED':           # fist lowered without a right-hand command — command mode cleared
            if self.current_state == "COMMAND_MODE":
                self.current_state = "IDLE"
            return None

        if intent.startswith('EXECUTE_') and str(command.get('gesture', '')).startswith('SINE_'):
            # Other SineControl signals (except "land", handled above) are not executed by the app.
            return None

        if intent.startswith('EXECUTE_'):
            self.current_state = "ACTION_MODE"
            self.current_action = command.get('gesture')
            self.state_timer = 0.0
            return None

        if self.current_state in ("IDLE", "PRE_COMMAND"):
            # Mirror the VisionProcessor's wait for a fist/target
            self.current_state = "PRE_COMMAND" if self.vision.state == "PRE_COMMAND" else "IDLE"
            return None

        if self.current_state == "COMMAND_MODE":
            # Waiting for a command gesture; its execution is handled above (EXECUTE_*)
            return None

        if self.current_state == "ACTION_MODE":
            if self.current_action == "ROCKET":
                return {"type": "SET_THRUST", "value": 25.0}
            if self.current_action == "ORBIT":
                return {"type": "SET_ACTION", "action": "ORBIT"}
            self.state_timer += dt
            if self.state_timer > 5.0:
                self.current_state = "COMMAND_MODE"
                self.current_action = None
            return None

        return None
