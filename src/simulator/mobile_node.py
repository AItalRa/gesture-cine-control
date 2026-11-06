import numpy as np
from vision_engine.processor import VisionProcessor
from vision_engine.land_confirm import (LandConfirmation, land_command, CANCEL_HAND_GESTURE,
                                        CANCEL_LEFT_FIST_WITHDRAWN, EVENT_CONFIRMED, EVENT_TOUCHDOWN,
                                        LAND_EVENT_TYPE)
from simulator.cinematography import CinematicController
from simulator.physics import MASS, G
from communication_real_world.failsafe import BatteryFailSafe, BatteryLevel


class MobileNode:
    """FSM of the mobile node in the simulator.

    Landing on the "sit down" signal (SineControl, author's decision GESTURES_SPEC.md item 7) only with confirmation:
    the ``EXECUTE_SINE_LAND`` intent -> the ``LAND_PENDING`` state (the drone hovers, the ``LandConfirmation`` timer runs) ->
    when the pose is held for ``LAND_CONFIRM_SECONDS`` (3 s, author's decision) -> ``SET_ACTION LAND`` by the same path as
    the fail-safe (``land_command`` + ``landing_thrust``) -> ``LANDING`` -> touching the ground -> ``LANDED`` (thrust 0).
    Cancel before descent starts: the cancel gesture is a WITHDRAWN left fist (shown and then lowered/unclenched; author's decision),
    as well as: the person left the pose / the pose was lost for longer than the tolerance / a hand command gesture (safeguard).
    The "sit down" signal is accepted in ANY mode (including FOLLOW, when the drone does not read the palm; the author's
    observation): the active mode is interrupted and is not resumed after a cancel. After descent starts, gestures and
    repeated signals are ignored. The command does not interrupt video recording (``keep_recording: True``).
    """

    LAND_CONFIRM_SECONDS = LandConfirmation.CONFIRM_SECONDS      # 3 s of holding the pose after the signal before descent
    LAND_POSE_GRACE_SECONDS = LandConfirmation.POSE_GRACE_SECONDS  # 0.5 s tolerance for pose "blinking"/loss
    LANDED_ALTITUDE_M = 0.05       # below this height (the simulator floor is z = 0) the drone is considered landed -> thrust 0
    HAND_INTENT_PREFIXES = ("EXECUTE_",)   # hand intents that cancel the landing wait (except EXECUTE_SINE_*)

    def __init__(self, target_altitude=5.0, profile=None):
        self.target_altitude = target_altitude

        self.IDLE = "IDLE"
        self.PRE_COMMAND = "PRE_COMMAND"
        self.COMMAND_MODE = "COMMAND_MODE"
        self.ACTION_MODE = "ACTION_MODE"
        self.FILES_MODE = "FILES_MODE"
        self.CINEMATIC_MODE = "CINEMATIC_MODE"
        self.FAILSAFE_LAND = "FAILSAFE_LAND"
        self.LAND_PENDING = "LAND_PENDING"   # the "sit down" signal was received, waiting for confirmation (hovering)
        self.LANDING = "LANDING"             # descent on the signal has started: no cancel
        self.LANDED = "LANDED"               # the drone is on the ground, thrust 0

        self.state = self.IDLE
        self.state_timer = 0.0

        self.vision_processor = VisionProcessor(confidence_threshold=0.7)
        self.current_action = None
        self.cinematic = None

        # Battery fail-safe is active only when a device profile is passed
        # (communication_real_world.device_profile.DeviceProfile). Without a profile
        # the node behaves exactly as before.
        self.profile = profile
        self.failsafe = BatteryFailSafe(profile) if profile is not None else None
        self.failsafe_events = []
        self.landing_thrust = 0.8 * MASS * G   # below hover -> a gentle descent in the simulator
        self.hover_thrust = MASS * G           # hover: while waiting for confirmation the drone does not descend
                                               # and does not continue ROCKET/ORBIT

        # Landing confirmation on the "sit down" signal
        self.land_confirm = LandConfirmation(confirm_seconds=self.LAND_CONFIRM_SECONDS,
                                             pose_grace_seconds=self.LAND_POSE_GRACE_SECONDS)
        self.land_events = []                  # LAND_PENDING / LAND_CANCELLED / LAND_CONFIRMED / LAND_TOUCHDOWN
        self.landing_reason = None             # 'sine_land' | fail-safe reason
        self._state_before_land = None         # where to return on cancel
        self._land_fist_seen = False           # a left fist was shown during the wait -> its withdrawal = cancel
        self.feedback_events = []              # FEEDBACK commands sent to the drone (COMMAND_READY indication)

    def set_simulated_gesture(self, gesture):
        self.detected_gesture = gesture

    def attach_drone(self, drone):
        """Attach a drone for CinematicController to reference."""
        self.cinematic = CinematicController(drone)

    def set_target(self, target_pos: np.ndarray):
        if self.cinematic:
            self.cinematic.set_target(target_pos)

    # ------------------------------------------------------------------ fail-safe
    @staticmethod
    def _battery_from_sensor_data(sensor_data):
        """
        Extracts battery telemetry from sensor_data if present. Supported:
          sensor_data['battery'] = {'percent': .., 'voltage': .., 'cell_voltage': .., 'cell_count': ..}
          sensor_data['battery'] = <percent>
          sensor_data['battery_percent'], sensor_data['battery_voltage']
        Returns kwargs for BatteryFailSafe.update() or None if there is no data.
        """
        if not isinstance(sensor_data, dict):
            return None
        args = {}
        batt = sensor_data.get('battery')
        if isinstance(batt, dict):
            if batt.get('percent') is not None:
                args['percent'] = batt['percent']
            if batt.get('voltage') is not None:
                args['pack_voltage'] = batt['voltage']
            if batt.get('cell_voltage') is not None:
                args['cell_voltage'] = batt['cell_voltage']
            if batt.get('cell_count') is not None:
                args['cell_count'] = batt['cell_count']
        elif isinstance(batt, (int, float, np.floating, np.integer)) and not isinstance(batt, bool):
            args['percent'] = float(batt)
        if sensor_data.get('battery_percent') is not None:
            args['percent'] = sensor_data['battery_percent']
        if sensor_data.get('battery_voltage') is not None:
            args['pack_voltage'] = sensor_data['battery_voltage']
        return args or None

    def _failsafe_event(self, event, mode=None):
        decision = self.failsafe.decision
        record = {
            'type': 'FAILSAFE_EVENT',
            'event': event,              # BLOCK_DANGEROUS | ABORT_DANGEROUS | FAILSAFE_LAND | FAILSAFE_RECOVERED
            'mode': mode,
            'level': decision.level,
            'battery_percent': decision.percent,
            'reason': decision.reason,
        }
        self.failsafe_events.append(record)
        return record

    def _run_failsafe(self, dt, sensor_data):
        """Updates the fail-safe; returns a command that must be issued immediately, or None."""
        batt = self._battery_from_sensor_data(sensor_data)
        decision = self.failsafe.update(dt=dt, **batt) if batt else self.failsafe.tick(dt)

        if not decision.flight_allowed:                 # CRITICAL -> landing
            if self.state != self.FAILSAFE_LAND:
                self.state = self.FAILSAFE_LAND
                self.current_action = None
                self.state_timer = 0.0
                self.land_confirm.reset()               # the wait on the signal (if any) is cleared: landing because of the battery
                self.landing_reason = decision.reason
                self._failsafe_event('FAILSAFE_LAND')
                return land_command(decision.reason)
            return {'type': 'SET_THRUST', 'value': self.landing_thrust}

        if self.state == self.FAILSAFE_LAND:
            if decision.level == BatteryLevel.OK:       # the battery was replaced: return to IDLE
                self.state = self.IDLE
                return self._failsafe_event('FAILSAFE_RECOVERED')
            return {'type': 'SET_THRUST', 'value': self.landing_thrust}

        if (self.state == self.ACTION_MODE and self.current_action
                and not self.failsafe.is_mode_allowed(self.current_action)):
            aborted = self.current_action               # the battery dropped during ORBIT/ROCKET -> abort
            self.current_action = None
            self.state = self.COMMAND_MODE
            self.state_timer = 0.0
            return self._failsafe_event('ABORT_DANGEROUS', aborted)
        return None

    # ------------------------------------------------------------- landing on the signal
    @staticmethod
    def _altitude(sensor_data):
        pos = sensor_data.get('pos') if isinstance(sensor_data, dict) else None
        try:
            return float(pos[2]) if pos is not None else None
        except (TypeError, IndexError, ValueError):
            return None

    def _land_event(self, event):
        self.land_events.append(event)
        return event

    def _is_hand_intent(self, intent):
        """A hand gesture (a command or entering command mode) is an explicit cancel of the landing wait."""
        if not intent or intent.startswith('EXECUTE_SINE_'):
            return False
        return intent == 'COMMAND_MODE_ENTERED' or intent.startswith(self.HAND_INTENT_PREFIXES)

    def _request_landing(self, intent):
        """The "sit down" signal -> LAND_PENDING: the active mode is interrupted, the drone hovers, the confirmation timer runs."""
        event = self.land_confirm.request(intent)
        if event is None:                               # a repeated signal during the wait changes nothing
            return {'type': 'SET_THRUST', 'value': self.hover_thrust}
        self._state_before_land = self.state
        self.state = self.LAND_PENDING
        self.current_action = None                      # ROCKET/ORBIT/... are interrupted; not resumed after a cancel
        self.state_timer = 0.0
        self._land_fist_seen = False
        return self._land_event(event)

    def _cancel_reason(self, intent):
        """Explicit cancel in this frame: a withdrawn left fist (author's decision) or a hand command gesture (safeguard)."""
        if self.vision_processor.last_left_fist:
            self._land_fist_seen = True                 # the fist is shown: wait to see whether it is withdrawn
            return None
        if self._land_fist_seen:
            return CANCEL_LEFT_FIST_WITHDRAWN
        return CANCEL_HAND_GESTURE if self._is_hand_intent(intent) else None

    def _pending_landing(self, dt, intent):
        """A confirmation wait frame: holding the pose, cancel, or the start of descent."""
        cancel = self._cancel_reason(intent)
        pose_held = self.vision_processor.sine_control.land_pose_held()
        event = self.land_confirm.update(dt, pose_held, cancel=cancel)
        if event is None:
            return {'type': 'SET_THRUST', 'value': self.hover_thrust}
        self._land_event(event)
        if event['event'] == EVENT_CONFIRMED:
            return self._begin_landing('sine_land', event)
        # cancelled before descent started: an interrupted ROCKET/ORBIT is not resumed; wait for a new command
        prev = self._state_before_land
        self.state = self.COMMAND_MODE if prev in (self.ACTION_MODE, None) else prev
        self._state_before_land = None
        return event

    def _begin_landing(self, reason, event=None):
        """Start of descent on the signal, by the same path as the fail-safe: SET_ACTION LAND, then thrust below hover."""
        self.state = self.LANDING
        self.current_action = None
        self.state_timer = 0.0
        self.landing_reason = reason
        self._state_before_land = None
        details = {k: (event or {}).get(k) for k in ('confidence', 'squat', 'arm', 'held_seconds')}
        return land_command(reason, **details)

    def _landing_step(self, dt, sensor_data):
        """Descent has started: gestures and repeated signals are ignored; near the ground thrust is 0 (LANDED)."""
        self.state_timer += dt
        altitude = self._altitude(sensor_data)
        if self.state == self.LANDING and altitude is not None and altitude <= self.LANDED_ALTITUDE_M:
            self.state = self.LANDED
            self._land_event({'type': LAND_EVENT_TYPE, 'event': EVENT_TOUCHDOWN, 'reason': self.landing_reason,
                              'altitude': altitude})
        if self.state == self.LANDED:
            return {'type': 'SET_THRUST', 'value': 0.0}
        return {'type': 'SET_THRUST', 'value': self.landing_thrust}

    # ------------------------------------------------------------------ main loop
    def process(self, dt, sensor_data, visual_input=None, pose_input=None):
        """One frame. visual_input are hand gestures (LandmarkData or a legacy string), pose_input is the body pose
        (33 MediaPipe Pose landmarks) for SineControl and the "arm raised"/"above the head" checks."""
        if self.failsafe is not None:
            failsafe_cmd = self._run_failsafe(dt, sensor_data)
            if failsafe_cmd is not None:
                return failsafe_cmd

        command_result = self.vision_processor.process(dt, sensor_data, visual_input=visual_input,
                                                       pose_input=pose_input)
        intent = command_result.get('intent_name', '') if command_result else ''

        # ---------- landing on the "sit down" signal (with confirmation, item 7) ----------
        if self.state in (self.LANDING, self.LANDED):
            return self._landing_step(dt, sensor_data)      # descent has started: no cancel
        if intent == 'EXECUTE_SINE_LAND':
            return self._request_landing(command_result)
        if self.state == self.LAND_PENDING:
            return self._pending_landing(dt, intent)
        if intent == 'COMMAND_MODE_ENTERED' and command_result.get('feedback'):
            # the 3 s fist was accepted: show it to the person (LED blink, no motion), see VisionProcessor
            feedback = dict(command_result['feedback'])
            self.feedback_events.append(feedback)
            return feedback
        if intent == 'COMMAND_MODE_CANCELLED':              # the fist was withdrawn without a right-hand command: command mode cleared
            if self.state == self.COMMAND_MODE:
                self.state = self.IDLE
            return None

        if command_result and command_result.get('type') == 'MODE_CHANGE':
            new_mode = command_result.get('mode')
            if new_mode == "COMMAND_MODE":
                self.state = self.PRE_COMMAND
                self.state_timer = 0.0
            elif new_mode == "FILES_MODE":
                self.state = self.FILES_MODE
                self.current_action = None
            return None

        # Check for cinematic commands from VisionProcessor
        if command_result:
            intent = command_result.get('intent_name', '')
            gesture = command_result.get('gesture', '')

            if intent in ('EXECUTE_DRONY', 'EXECUTE_ROCKET',
                          'EXECUTE_ORBIT', 'EXECUTE_FOLLOW'):
                if self.failsafe is not None:
                    allowed, _reason = self.failsafe.check_mode(gesture)
                    if not allowed:
                        return self._failsafe_event('BLOCK_DANGEROUS', gesture)
                self.state = self.ACTION_MODE
                self.current_action = gesture
                self.state_timer = 0.0
                # Start cinematic movement based on gesture
                if self.cinematic and self.cinematic.target_pos is not None:
                    if gesture == 'DRONY':
                        self.cinematic.start_push_in(end_distance=2.0, duration=3.0)
                    elif gesture == 'ROCKET':
                        self.cinematic.start_pull_out(end_distance=8.0, duration=3.0)
                    elif gesture == 'ORBIT':
                        self.cinematic.start_sweep(duration=5.0)
                    elif gesture == 'FOLLOW':
                        self.cinematic.start_sweep(arc_deg=30, duration=2.0)
                return None

        if self.state == self.IDLE:
            if sensor_data['pos'][2] < self.target_altitude - 0.5:
                return {'type': 'SET_THRUST', 'value': 12.0}
            else:
                return {'type': 'SET_THRUST', 'value': 10.0}

        elif self.state == "COMMAND_MODE":
            if command_result and command_result.get('type') == 'SET_ACTION':
                self.state = self.ACTION_MODE
                self.current_action = command_result.get('action')
            return None

        elif self.state == "ACTION_MODE":
            if self.current_action == "ROCKET":
                return {'type': 'SET_THRUST', 'value': 25.0}
            elif self.current_action == "ORBIT":
                return {'type': 'SET_ACTION', 'action': 'ORBIT'}

            self.state_timer += dt
            if self.state_timer > 5.0:
                self.state = self.COMMAND_MODE
                self.current_action = None
            return None

        elif self.state == self.CINEMATIC_MODE:
            if self.cinematic:
                target_pos = self.cinematic.update(dt)
                if target_pos is not None:
                    # Return a position command
                    return {'type': 'SET_POSITION', 'value': target_pos}
                else:
                    self.state = self.IDLE
                    return None
            self.state = self.IDLE
            return None

        elif self.state == "FILES_MODE":
            return {'type': 'SET_ACTION', 'action': 'BROWSE_FILES'}

        return None

    def get_status(self):
        return self.state

    def get_cinematic_score(self, method="thirds"):
        if self.cinematic:
            return self.cinematic.get_composition_score(method)
        return 0.0
