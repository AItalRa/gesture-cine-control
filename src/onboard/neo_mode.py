"""
Neo mode — controller-free flight like the DJI Neo (author's decision 07.11.2026). EXPERIMENTAL, OFF by default.

The onboard computer is the flight controller's ONLY receiver (Betaflight `feature RX_MSP`): it sends every
channel with MSP_SET_RAW_RC, including ARM. Betaflight's own guide calls this configuration "bench use only /
not for flight" (MSP Companion Computer Control); flying it is the author's decision and the reason this module
is strict, small and fully tested. Read docs/research/neo_mode.md before enabling it.

Sequence:  SAFE --(COMMAND_READY, then TAKEOFF gesture/app within confirm_window_s)--> COUNTDOWN (3 s, any
           precondition failing aborts) --> ARMING (ARM high, throttle low, FC must report ARMED) --> TAKEOFF
           (climb at climb_rate to takeoff_height on the altitude estimate) --> FLYING (gesture manoeuvres,
           attitude-limited) --> LANDING (descend at land_rate) --> LANDED (disarm) --> SAFE.
Ways to stop, independent of each other: LAND gesture / app LAND -> LANDING; app KILL -> motors off at once;
person lost / battery low / telemetry or altitude stale / ceiling -> LANDING; the onboard process dies ->
Betaflight sees RX loss -> its own failsafe (configure failsafe_procedure; see the doc); pilot RC3 present with
the override switch on -> PILOT: every channel, including ARM, is the pilot's SBUS.

Never arms on a timer, on power-up, or without a person at >= d_min in view. Pure logic: no I/O, injected time.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from onboard.sbus import PilotInput

SAFE = "SAFE"
ARM_REQUEST = "ARM_REQUEST"
COUNTDOWN = "COUNTDOWN"
ARMING = "ARMING"
TAKEOFF = "TAKEOFF"
FLYING = "FLYING"
LANDING = "LANDING"
LANDED = "LANDED"
KILLED = "KILLED"
PILOT = "PILOT"
AIRBORNE = (TAKEOFF, FLYING, LANDING)
ARM_HIGH_STATES = (ARMING, TAKEOFF, FLYING, LANDING, LANDED)

US_MIN, US_MID, US_MAX = 1000, 1500, 2000
N_CHANNELS = 8                       # AETR + AUX1..AUX4
CH_ROLL, CH_PITCH, CH_THROTTLE, CH_YAW = 0, 1, 2, 3   # Betaflight default map AETR1234


@dataclass(frozen=True)
class NeoConfig:
    enabled: bool = False                    # must be switched on explicitly in the onboard config
    min_api: Tuple[int, int] = (1, 48)       # Betaflight 2026.6+
    # channels (0-based) driven by the onboard computer
    arm_ch: int = 4                          # AUX1 = ARM
    angle_ch: int = 5                        # AUX2 = ANGLE (always on while armed)
    hold_ch: int = 6                         # AUX3 = ALTHOLD (+POSHOLD), switched on above hold_engage_m
    pilot_override_ch: int = 6               # RC3 SBUS channel the pilot flips to take over (RC3 has 3 AUX)
    pilot_override_us: int = 1700
    # arming
    confirm_window_s: float = 5.0
    countdown_s: float = 3.0
    arm_verify_s: float = 1.5
    spinup_s: float = 1.0
    # heights and rates (author 07.11.2026: 2 m to the person, minimal speeds)
    d_min_m: float = 2.0
    takeoff_height_m: float = 1.2
    max_height_m: float = 1.8
    hold_engage_m: float = 0.5
    climb_rate_mps: float = 0.3
    land_rate_mps: float = 0.3
    height_gain: float = 1.0                 # climb-rate setpoint per metre of height error (1/s)
    hover_throttle_us: int = 1500            # MEASURE on the real craft (Betaflight hover throttle)
    throttle_per_mps: float = 150.0          # us of throttle per m/s of climb — MEASURE / tune on a tether
    throttle_max_us: int = 1700
    takeoff_timeout_s: float = 8.0
    landed_alt_m: float = 0.08
    land_timeout_s: float = 10.0             # altitude unknown while landing: open-loop descent this long
    disarm_after_landed_s: float = 1.0
    max_attitude: float = 0.15               # fraction of half stick travel for roll/pitch/yaw in FLYING
    # health
    person_lost_land_s: float = 5.0
    telemetry_stale_s: float = 0.5
    altitude_stale_s: float = 0.3
    battery_start_cell_v: float = 3.70
    battery_land_cell_v: float = 3.50


@dataclass
class Inputs:
    now: float
    gesture: Optional[str] = None            # "COMMAND_READY", "TAKEOFF", "LAND" from the recogniser
    app: Optional[str] = None                # "TAKEOFF", "LAND", "KILL" from the phone app
    person_distance_m: Optional[float] = None  # None = no person in view
    fc_api: Optional[Tuple[int, int]] = None
    fc_armed: Optional[bool] = None
    telemetry_age_s: Optional[float] = None
    altitude_m: Optional[float] = None
    altitude_age_s: Optional[float] = None
    cell_v: Optional[float] = None
    attitude: Tuple[float, float, float] = (0.0, 0.0, 0.0)   # roll, pitch, yaw fractions from ManeuverController
    pilot: PilotInput = field(default_factory=lambda: PilotInput(None))


@dataclass(frozen=True)
class Output:
    channels_us: List[int]
    state: str
    reason: str


def _clip(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


class NeoSequencer:
    def __init__(self, cfg: NeoConfig):
        self.cfg = cfg
        self.state = SAFE
        self.reason = "start"
        self._t = 0.0                 # time the current state was entered
        self._cmd_ready_t: Optional[float] = None
        self._person_seen_t: Optional[float] = None
        self._landed_t: Optional[float] = None
        self.events: List[Tuple[float, str, str]] = []

    # ---------------------------------------------------------------- helpers
    def _go(self, now: float, state: str, reason: str) -> None:
        if state != self.state:
            self.events.append((now, state, reason))
        self.state, self.reason, self._t = state, reason, now
        if state != LANDED:
            self._landed_t = None

    def _elapsed(self, now: float) -> float:
        return now - self._t

    def preflight(self, i: Inputs) -> Tuple[bool, str]:
        """Everything that must be true to start the countdown and to arm."""
        c = self.cfg
        if not c.enabled:
            return False, "neo mode disabled in config"
        if i.fc_api is None or tuple(i.fc_api) < c.min_api:
            return False, "Betaflight older than 2026.6 (MSP API 1.48) or unknown"
        if i.telemetry_age_s is None or i.telemetry_age_s > c.telemetry_stale_s:
            return False, "flight-controller telemetry stale"
        if i.altitude_m is None or i.altitude_age_s is None or i.altitude_age_s > c.altitude_stale_s:
            return False, "no altitude estimate"
        if i.cell_v is None or i.cell_v < c.battery_start_cell_v:
            return False, "battery too low to take off"
        if i.person_distance_m is None:
            return False, "no person in view"
        if i.person_distance_m < c.d_min_m:
            return False, f"person closer than {c.d_min_m} m"
        if i.pilot.present and i.pilot.channels_us[c.pilot_override_ch] >= c.pilot_override_us:
            return False, "pilot override switch is on"
        return True, "ok"

    def _airborne_hazard(self, i: Inputs) -> Optional[str]:
        c = self.cfg
        if i.telemetry_age_s is None or i.telemetry_age_s > c.telemetry_stale_s:
            return "flight-controller telemetry stale"
        if i.altitude_m is None or i.altitude_age_s is None or i.altitude_age_s > c.altitude_stale_s:
            return "altitude estimate lost"
        if i.cell_v is not None and i.cell_v < c.battery_land_cell_v:
            return "battery low"
        if i.altitude_m > c.max_height_m + 0.3:
            return "above the ceiling"
        if self._person_seen_t is None or i.now - self._person_seen_t > c.person_lost_land_s:
            return "person lost"
        return None

    def _frame(self, throttle: int, armed: bool, hold: bool, att=(0.0, 0.0, 0.0)) -> List[int]:
        c = self.cfg
        ch = [US_MID] * N_CHANNELS
        lim = c.max_attitude
        ch[CH_ROLL] = int(round(US_MID + 500 * _clip(att[0], lim)))
        ch[CH_PITCH] = int(round(US_MID + 500 * _clip(att[1], lim)))
        ch[CH_YAW] = int(round(US_MID + 500 * _clip(att[2], lim)))
        ch[CH_THROTTLE] = int(max(US_MIN, min(c.throttle_max_us, throttle)))
        ch[c.arm_ch] = US_MAX if armed else US_MIN
        ch[c.angle_ch] = US_MAX
        ch[c.hold_ch] = US_MAX if hold else US_MIN
        return ch

    def _throttle_for(self, climb_mps: float) -> int:
        c = self.cfg
        return int(round(c.hover_throttle_us + c.throttle_per_mps * climb_mps))

    def _height_hold(self, alt: float, target: float, max_rate: float) -> int:
        rate = _clip(self.cfg.height_gain * (target - alt), max_rate)
        return self._throttle_for(rate)

    # ---------------------------------------------------------------- main step
    def step(self, i: Inputs) -> Output:
        c, now = self.cfg, i.now
        if i.person_distance_m is not None:
            self._person_seen_t = now

        # 1. pilot override always wins (RC3 present + switch on): pass every channel through, ARM included
        if i.pilot.present and i.pilot.channels_us[c.pilot_override_ch] >= c.pilot_override_us:
            if self.state != PILOT:
                self._go(now, PILOT, "pilot took over")
            return Output(list(i.pilot.channels_us[:N_CHANNELS]), PILOT, self.reason)
        if self.state == PILOT:
            # the pilot released the switch or the RC3 link went away
            self._go(now, LANDING if i.fc_armed else SAFE,
                     "pilot link lost" if not i.pilot.present else "pilot handed back")

        # 2. KILL from the app: motors off now, from any state
        if i.app == "KILL":
            self._go(now, KILLED, "app KILL")
        if self.state == KILLED:
            if i.fc_armed is False and i.app != "KILL":
                self._go(now, SAFE, "disarmed after KILL")
            return Output(self._frame(US_MIN, armed=False, hold=False), self.state, self.reason)

        land_cmd = i.gesture == "LAND" or i.app == "LAND"
        takeoff_cmd = i.gesture == "TAKEOFF" or i.app == "TAKEOFF"

        # 3. ground states
        if self.state == SAFE:
            if not c.enabled:
                return Output(self._frame(US_MIN, False, False), SAFE, "neo mode disabled in config")
            if i.gesture == "COMMAND_READY":
                self._cmd_ready_t = now
                self._go(now, ARM_REQUEST, "COMMAND_READY: show TAKEOFF to confirm")
            elif i.app == "TAKEOFF":
                ok, why = self.preflight(i)
                self._go(now, COUNTDOWN if ok else SAFE, "app TAKEOFF" if ok else why)
            return Output(self._frame(US_MIN, False, False), self.state, self.reason)

        if self.state == ARM_REQUEST:
            if land_cmd or self._cmd_ready_t is None or now - self._cmd_ready_t > c.confirm_window_s:
                self._go(now, SAFE, "takeoff not confirmed")
            elif takeoff_cmd:
                ok, why = self.preflight(i)
                self._go(now, COUNTDOWN if ok else SAFE, "takeoff confirmed" if ok else why)
            return Output(self._frame(US_MIN, False, False), self.state, self.reason)

        if self.state == COUNTDOWN:
            ok, why = self.preflight(i)
            if not ok or land_cmd:
                self._go(now, SAFE, "countdown aborted: " + ("LAND" if land_cmd else why))
            elif self._elapsed(now) >= c.countdown_s:
                self._go(now, ARMING, "countdown done")
            return Output(self._frame(US_MIN, False, False), self.state, self.reason)

        if self.state == ARMING:
            ok, why = self.preflight(i)
            if not ok or land_cmd:
                self._go(now, SAFE, "arming aborted: " + ("LAND" if land_cmd else why))
                return Output(self._frame(US_MIN, False, False), self.state, self.reason)
            if i.fc_armed is not True and self._elapsed(now) > c.arm_verify_s:
                self._go(now, SAFE, "flight controller did not arm")
                return Output(self._frame(US_MIN, False, False), self.state, self.reason)
            if i.fc_armed is True and self._elapsed(now) >= c.spinup_s:
                self._go(now, TAKEOFF, "armed, climbing")
            return Output(self._frame(US_MIN, True, False), self.state, self.reason)

        # 4. airborne states
        if self.state in AIRBORNE:
            if i.fc_armed is False:
                self._go(now, SAFE, "flight controller disarmed")
                return Output(self._frame(US_MIN, False, False), self.state, self.reason)
            hazard = self._airborne_hazard(i)
            if self.state != LANDING and (land_cmd or hazard):
                self._go(now, LANDING, "LAND" if land_cmd else hazard)

        if self.state == TAKEOFF:
            alt = i.altitude_m
            if alt >= c.takeoff_height_m - 0.05:
                self._go(now, FLYING, "at takeoff height")
            elif self._elapsed(now) > c.takeoff_timeout_s:
                self._go(now, LANDING, "takeoff timeout")
            else:
                thr = self._height_hold(alt, c.takeoff_height_m, c.climb_rate_mps)
                return Output(self._frame(thr, True, alt >= c.hold_engage_m), self.state, self.reason)

        if self.state == FLYING:
            thr = self._height_hold(i.altitude_m, min(c.takeoff_height_m, c.max_height_m), c.climb_rate_mps)
            return Output(self._frame(thr, True, True, i.attitude), self.state, self.reason)

        if self.state == LANDING:
            alt = i.altitude_m if (i.altitude_age_s is not None and i.altitude_age_s <= c.altitude_stale_s) else None
            if alt is not None and alt <= c.landed_alt_m:
                self._go(now, LANDED, "on the ground")
            elif alt is None and self._elapsed(now) > c.land_timeout_s:
                self._go(now, LANDED, "open-loop descent finished")
            else:
                thr = self._throttle_for(-c.land_rate_mps)
                return Output(self._frame(thr, True, False), self.state, self.reason)

        if self.state == LANDED:
            if self._landed_t is None:
                self._landed_t = now
            if now - self._landed_t >= c.disarm_after_landed_s or i.fc_armed is False:
                self._go(now, SAFE, "disarmed after landing")
                return Output(self._frame(US_MIN, False, False), self.state, self.reason)
            return Output(self._frame(US_MIN, True, False), self.state, self.reason)

        # unknown state: fail safe
        self._go(now, SAFE, "unknown state")
        return Output(self._frame(US_MIN, False, False), self.state, self.reason)
