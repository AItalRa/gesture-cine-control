"""
OnboardService — camera → recognition → manoeuvre setpoint → msp_bridge → Betaflight, with watchdogs.

Two loops, each step-able with an injected clock (tests drive them by hand, run() drives them with threads):

  msp_step(now)    — the MSP loop (≈200 Hz): connects/handshakes (retry with back-off), feeds the newest
                     vision setpoint into RcOverride, runs MspBridge.run_cycle (telemetry + SET_RAW_RC at
                     msp.rate_hz), keeps the ARMED latch and the manoeuvre gate, logs watchdog transitions.
  vision_step(now, frame) — the vision loop (camera rate): recognition → ManeuverController → publish a
                     setpoint with its timestamp. No frame → after camera_timeout_s the camera is "lost".

The command watchdog is msp_bridge's own: RcOverride switches to neutral when no setpoint was fed for
watchdog.command_timeout_s (camera dead, vision hung, recognizer crashed). Loss policy `auto`:
  MSP API ≥ 1.48 (Betaflight 2026.6+) → STOP: a few neutral frames, then silence → the flight controller
      returns the overridden channels to the transmitter 300 ms later (rx/msp.c RX_MSP_RC_FRAME_FRESH_MS);
  MSP API < 1.48 (4.5.x / 2025.12.x) → NEUTRAL_HOLD: keep sending centred sticks — silence would make the
      flight controller hold the LAST frame forever (official guide), so silence is not a return to the pilot.
The MSP loop itself is watched by LoopWatchdog (process exit → port closed) and systemd WatchdogSec.

Never arms: ArmGuard (msp_bridge) refuses any frame with an ARM value; the mask cannot contain throttle,
ARM or the override switch (config.validate_config + MspBridge.attach_override(verify=True)).
`active` mode needs MSP API ≥ safety.active_requires_api (default 1.48) — see the 2025.12 hold-forever note.

Privacy: status and logs carry no GPS coordinates, craft name, board UID or frames.
"""
from __future__ import annotations

import copy
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

from msp_bridge import messages as M
from msp_bridge.bridge import LinkLost, MspBridge, MspError, MspTimeout
from msp_bridge.control import LOSS_NEUTRAL_HOLD, LOSS_STOP, STATE_STOPPED
from msp_bridge.transport import Transport, TransportError

from onboard import config as C
from onboard.maneuvers import NEUTRAL, ManeuverController, Setpoint
from onboard.recognizer import Recognition
from onboard.watchdog import Heartbeat, LoopWatchdog, sd_notify, systemd_watchdog_interval

log = logging.getLogger("onboard")

LINK_DISCONNECTED = "DISCONNECTED"
LINK_OK = "OK"
LINK_ERROR = "ERROR"

CAMERA_STARTING = "STARTING"
CAMERA_OK = "OK"
CAMERA_LOST = "LOST"
CAMERA_ERROR = "ERROR"

STATUS_FRESH_S = 1.0          # an MSP_STATUS reply older than this does not count for the ARMED latch / gate
RECONNECT_MIN_S = 1.0
RECONNECT_MAX_S = 10.0
EVENT_LOG_SIZE = 100


class SettingsLocked(RuntimeError):
    """Settings cannot be changed now (the flight controller is or was armed)."""


@dataclass
class Link:
    """What the service needs to talk to a flight controller: a transport, plus hooks for simulators."""
    transport: Transport
    idle_hook: Optional[Callable[[], None]] = None     # called while waiting for a reply (simulator service)
    on_cycle: Optional[Callable[[float], None]] = None  # called after each MSP cycle (simulator tick)


def serial_link_factory(cfg: Dict[str, Any]) -> Callable[[], Link]:
    def factory() -> Link:
        from msp_bridge.transport import SerialTransport
        return Link(SerialTransport(cfg["serial"]["port"], int(cfg["serial"]["baud"])))
    return factory


def _api_tuple(api) -> Optional[Tuple[int, int]]:
    return None if api is None else (int(api.major), int(api.minor))


class OnboardService:
    def __init__(self, cfg: Dict[str, Any], link_factory: Callable[[], Link], camera=None, recognizer=None,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
                 config_path: Optional[str] = None, on_stall: Optional[Callable[[str], None]] = None,
                 notify: Callable[[str], bool] = sd_notify):
        self.cfg = C.validate_config(copy.deepcopy(cfg))
        self.link_factory = link_factory
        self.camera = camera
        self.recognizer = recognizer
        self.clock = clock
        self.sleep = sleep
        self.config_path = config_path
        self.notify = notify
        self.controller = ManeuverController(self.cfg)
        self._lock = threading.RLock()

        # flight controller link
        self.link: Optional[Link] = None
        self.bridge: Optional[MspBridge] = None
        self.link_state = LINK_DISCONNECTED
        self.link_error: Optional[str] = None
        self.loss_policy: Optional[str] = None
        self.setup_warnings: List[str] = []
        self._next_connect = 0.0
        self._connect_backoff = RECONNECT_MIN_S
        self.armed: Optional[bool] = None
        self.armed_latched = False
        self.override_active: Optional[bool] = None
        self._gate: Tuple[bool, str] = (False, "not connected")
        self._ov_events_seen = 0
        self._bridge_events_seen = 0

        # vision
        self.camera_state = CAMERA_STARTING
        self.camera_error: Optional[str] = None
        self.last_frame_t: Optional[float] = None
        self.last_recognition: Optional[Recognition] = None
        self.vision_fps = 0.0
        self.vision_ms = 0.0
        self.vision_errors = 0
        self._started_t = self.clock()

        # command bus (vision → MSP)
        self._cmd: Optional[Tuple[Setpoint, float, int]] = None
        self._cmd_seq = 0
        self._fed_seq = 0
        self.setpoint = NEUTRAL

        # watchdogs
        self.msp_heartbeat = Heartbeat(clock)
        self.vision_heartbeat = Heartbeat(clock)
        self.loop_watchdog = LoopWatchdog(self.msp_heartbeat, self.cfg["watchdog"]["loop_stall_s"],
                                          **({"on_stall": on_stall} if on_stall else {}), clock=clock)
        self._sd_interval = systemd_watchdog_interval()
        self._sd_next = 0.0
        self.events: List[Dict[str, Any]] = []
        self._stop = threading.Event()
        self._next_status_log = 0.0

    # ================================================================== events / logging
    def _event(self, now: float, kind: str, detail: str = "", level: int = logging.INFO) -> None:
        with self._lock:
            self.events.append({"t": round(now - self._started_t, 3), "kind": kind, "detail": detail})
            if len(self.events) > EVENT_LOG_SIZE:
                del self.events[:-EVENT_LOG_SIZE]
        log.log(level, "%s %s", kind, detail)

    def _drain_bridge_events(self, now: float) -> None:
        b = self.bridge
        if b is None:
            return
        ov = b.override
        if ov is not None and len(ov.events) > self._ov_events_seen:
            for ev in ov.events[self._ov_events_seen:]:
                self._event(now, f"OVERRIDE_{ev.kind}", ev.detail,
                            logging.WARNING if ev.kind in ("SOURCE_LOST", "STOP", "BLOCKED") else logging.INFO)
            if len(ov.events) > 50:
                del ov.events[:-10]
            self._ov_events_seen = len(ov.events)
        if len(b.events) > self._bridge_events_seen:
            for text in b.events[self._bridge_events_seen:]:
                self._event(now, "MSP", text, logging.WARNING)
            if len(b.events) > 50:
                del b.events[:-10]
            self._bridge_events_seen = len(b.events)

    # ================================================================== flight controller link
    def _loss_policy_for(self, api: Optional[Tuple[int, int]]) -> str:
        policy = self.cfg["watchdog"]["loss_policy"]
        if policy != "auto":
            return policy
        return LOSS_STOP if api is not None and api >= (1, 48) else LOSS_NEUTRAL_HOLD

    def connect(self, now: float) -> bool:
        """Open the port, handshake, attach the override (verify=True). False on failure (retried later)."""
        self.disconnect(now, quiet=True)
        try:
            link = self.link_factory()
            bridge = MspBridge(link.transport, clock=self.clock, sleep=self.sleep)
            bridge.idle_hook = link.idle_hook
            bridge.handshake()
            api = _api_tuple(bridge.snapshot.api)
            policy = self._loss_policy_for(api)
            ov_cfg = C.override_config_from(self.cfg, policy)
            warnings = [p for p in bridge.verify_override_setup(ov_cfg) if not p.startswith("ERROR")]
            bridge.attach_override(ov_cfg, verify=True)
            override_ch = bridge.override.guard.override_channel
            expected = M.NON_AUX_CHANNEL_COUNT + int(self.cfg["msp"]["override_aux_channel"]) - 1
            if override_ch is not None and override_ch != expected:
                warnings.append(f"WARNING: MSP OVERRIDE is on AUX{override_ch - M.NON_AUX_CHANNEL_COUNT + 1} on the "
                                f"flight controller, the config says AUX{self.cfg['msp']['override_aux_channel']}")
            bridge.override.start(now)
        except (TransportError, LinkLost, MspTimeout, MspError, C.ConfigError, OSError) as exc:
            self.link_state = LINK_ERROR
            self.link_error = str(exc)
            self._next_connect = now + self._connect_backoff
            self._connect_backoff = min(self._connect_backoff * 2.0, RECONNECT_MAX_S)
            self._event(now, "LINK_ERROR", str(exc), logging.WARNING)
            try:
                link.transport.close()          # type: ignore[possibly-undefined]
            except Exception:
                pass
            return False
        with self._lock:
            self.link, self.bridge = link, bridge
            self.loss_policy = policy
            self.setup_warnings = warnings
            self.link_state = LINK_OK
            self.link_error = None
            self._connect_backoff = RECONNECT_MIN_S
            self._ov_events_seen = self._bridge_events_seen = 0
            self._fed_seq = self._cmd_seq           # start from neutral, do not replay an old setpoint
        api_text = bridge.snapshot.api.text if bridge.snapshot.api else "?"
        fw = bridge.snapshot.fc_version.text if bridge.snapshot.fc_version else "?"
        self._event(now, "LINK_OK", f"Betaflight {fw}, MSP API {api_text}, loss policy {policy}, "
                                    f"mask {self.cfg['msp']['mask']} ({', '.join(ov_cfg.masked_names)})")
        for w in warnings:
            self._event(now, "SETUP", w, logging.WARNING if w.startswith("WARNING") else logging.INFO)
        return True

    def disconnect(self, now: float, reason: str = "", quiet: bool = False) -> None:
        with self._lock:
            bridge, self.bridge, self.link = self.bridge, None, None
            if bridge is not None:
                self.link_state = LINK_DISCONNECTED
        if bridge is not None:
            try:
                bridge.close()
            except Exception:
                pass
            if not quiet:
                self._event(now, "LINK_LOST", reason, logging.WARNING)
                self._next_connect = now + self._connect_backoff

    # ================================================================== MSP loop
    def msp_step(self, now: Optional[float] = None) -> None:
        now = self.clock() if now is None else float(now)
        self.msp_heartbeat.beat(now)
        self._systemd_ping(now)
        if self.bridge is None:
            if now >= self._next_connect:
                self.connect(now)
            self._update_gate(now)
            return
        bridge = self.bridge
        ov = bridge.override
        cmd = self._cmd
        if ov is not None and cmd is not None and cmd[2] != self._fed_seq:
            sp, t_cmd, seq = cmd
            self._fed_seq = seq
            if now - t_cmd <= self.cfg["watchdog"]["command_timeout_s"]:
                if ov.state == STATE_STOPPED:
                    ov.start(now)                  # fresh commands again after a STOP: neutral first, then follow
                ov.set_sticks(roll=sp.roll, pitch=sp.pitch, yaw=sp.yaw, now=t_cmd)
        try:
            bridge.run_cycle(now)
        except LinkLost as exc:
            self.disconnect(now, f"serial link broken: {exc}")
            self._update_gate(now)
            return
        if self.link is not None and self.link.on_cycle is not None:
            self.link.on_cycle(now)
        self._update_arming(now)
        self._update_gate(now)
        self._drain_bridge_events(now)
        if not bridge.link_ok and bridge.last_rx_time is not None \
                and now - bridge.last_rx_time > 3.0 * bridge.link_timeout_s:
            self.disconnect(now, "flight controller silent")
        self._maybe_log_status(now)

    def _status_fresh(self, now: float) -> bool:
        b = self.bridge
        if b is None:
            return False
        age = b.snapshot.age(M.MSP_STATUS, now)
        return age is not None and age <= STATUS_FRESH_S

    def _update_arming(self, now: float) -> None:
        b = self.bridge
        if b is None or not self._status_fresh(now):
            self.armed = None
            self.override_active = None
            return
        armed = b.snapshot.armed
        if armed is True and not self.armed_latched:
            self._event(now, "ARMED", "settings locked until DISARMED")
        if armed is False and self.armed_latched:
            self._event(now, "DISARMED", "settings unlocked")
        self.armed = armed
        if armed is True:
            self.armed_latched = True
        elif armed is False:
            self.armed_latched = False
        self.override_active = b.snapshot.msp_override_active

    def _update_gate(self, now: float) -> None:
        self._gate = self._compute_gate(now)

    def _compute_gate(self, now: float) -> Tuple[bool, str]:
        cfg = self.cfg
        if cfg["mode"] != C.MODE_ACTIVE:
            return False, "mode is observe"
        b = self.bridge
        if b is None or not b.link_ok or not self._status_fresh(now):
            return False, "no fresh flight controller status"
        api = _api_tuple(b.snapshot.api)
        need = C.required_api(cfg)
        if api is None or api < need:
            return False, (f"MSP API {b.snapshot.api.text if b.snapshot.api else '?'} < {need[0]}.{need[1]}: "
                           "this firmware holds the last MSP frame forever; update Betaflight to 2026.6+")
        if self.camera_state != CAMERA_OK:
            return False, f"camera {self.camera_state}"
        if self.armed is not True:
            return False, "not armed"
        if self.override_active is not True:
            return False, "MSP OVERRIDE switch is off"
        if cfg["safety"]["refuse_on_battery_warning"]:
            batt = b.snapshot.battery
            if batt is not None and batt.state in (1, 2):
                return False, f"battery {batt.state_name}"
        return True, ""

    def gate(self) -> Tuple[bool, str]:
        return self._gate

    def _systemd_ping(self, now: float) -> None:
        if self._sd_interval and now >= self._sd_next:
            self.notify("WATCHDOG=1")
            self._sd_next = now + self._sd_interval

    # ================================================================== vision loop
    def publish(self, sp: Setpoint, now: float) -> None:
        with self._lock:
            self._cmd_seq += 1
            self._cmd = (sp, float(now), self._cmd_seq)
            self.setpoint = sp

    def camera_check(self, now: float) -> None:
        """Called when no frame arrived: marks the camera lost after camera_timeout_s."""
        ref = self.last_frame_t if self.last_frame_t is not None else self._started_t
        if self.camera_state in (CAMERA_OK, CAMERA_STARTING) and now - ref > self.cfg["watchdog"]["camera_timeout_s"]:
            self.camera_state = CAMERA_LOST
            self.controller.stop(now, "camera lost")
            self._event(now, "CAMERA_LOST", f"no frame for > {self.cfg['watchdog']['camera_timeout_s']:g} s; "
                                            "no commands → neutral → stop", logging.WARNING)

    def vision_step(self, now: float, frame=None) -> Optional[Recognition]:
        """One camera read result: frame = (t, rgb) or None. Returns the recognition or None."""
        self.vision_heartbeat.beat(now)
        if frame is None:
            self.camera_check(now)
            return None
        t_frame, rgb = frame
        t0 = self.clock()
        try:
            rec = self.recognizer.process(t_frame, rgb)
        except Exception as exc:                  # a broken recognizer must not publish anything
            self.vision_errors += 1
            self._event(now, "VISION_ERROR", f"{type(exc).__name__}: {exc}", logging.ERROR)
            return None
        self._frame_seen(now, t_frame)
        self.vision_ms = 0.9 * self.vision_ms + 0.1 * (self.clock() - t0) * 1000.0 if self.vision_ms else \
            (self.clock() - t0) * 1000.0
        self.handle_recognition(now, rec)
        return rec

    def _frame_seen(self, now: float, t_frame: float) -> None:
        if self.last_frame_t is not None and t_frame > self.last_frame_t:
            inst = 1.0 / (t_frame - self.last_frame_t)
            self.vision_fps = inst if not self.vision_fps else 0.9 * self.vision_fps + 0.1 * inst
        self.last_frame_t = t_frame
        if self.camera_state != CAMERA_OK:
            if self.camera_state == CAMERA_LOST:
                self._event(now, "CAMERA_OK", "frames again")
            self.camera_state = CAMERA_OK
            self.camera_error = None

    def handle_recognition(self, now: float, rec: Recognition) -> Setpoint:
        """Recognition → controller → published setpoint (also used directly by tests and replays)."""
        if self.last_frame_t is None or rec.t > self.last_frame_t:
            self._frame_seen(now, rec.t)
        self.last_recognition = rec
        ok, reason = self._compute_gate(now)
        for intent in rec.intents():
            self._event(now, "GESTURE", intent)
            self.controller.on_intent(intent, now, ok, reason, rec.person)
        if self.cfg["mode"] == C.MODE_ACTIVE:
            sp = self.controller.setpoint(now, ok, reason, rec.person)
        else:
            self.controller.stop(now, "mode is observe")
            sp = NEUTRAL
        self.publish(sp, now)
        return sp

    # ================================================================== settings
    def locked(self) -> Tuple[bool, str]:
        if self.armed_latched:
            return True, "the flight controller is (or was last seen) ARMED: land and disarm first"
        if self.bridge is None and not self.cfg["safety"]["allow_edit_without_fc"]:
            return True, "no flight controller link (safety.allow_edit_without_fc is false)"
        return False, ""

    def apply_settings(self, patch: Dict[str, Any], now: Optional[float] = None) -> List[str]:
        now = self.clock() if now is None else now
        with self._lock:
            is_locked, why = self.locked()
            if is_locked:
                raise SettingsLocked(why)
            new, changed = C.merge_patch(self.cfg, patch)
            if not changed:
                return []
            if self.config_path:
                C.save_config(new, self.config_path)
            self.cfg = new
            self.controller.update_config(new)
            if new["mode"] != C.MODE_ACTIVE:
                self.controller.stop(now, "mode is observe")
        self._event(now, "SETTINGS", ", ".join(f"{k}={C.get_path(new, k)}" for k in changed))
        return changed

    # ================================================================== status (no private data)
    def status(self, now: Optional[float] = None) -> Dict[str, Any]:
        now = self.clock() if now is None else now
        b = self.bridge
        fc: Dict[str, Any] = {"link": self.link_state, "error": self.link_error, "armed": self.armed,
                              "armed_latched": self.armed_latched, "msp_override_active": self.override_active,
                              "loss_policy": self.loss_policy, "setup_warnings": list(self.setup_warnings)}
        if b is not None:
            s = b.snapshot
            fc.update({
                "firmware": s.fc_version.text if s.fc_version else None,
                "api": s.api.text if s.api else None,
                "board": s.board.board_name if s.board else None,
                "modes": s.active_modes,
                "arming_disable_flags": s.status.arming_disable_names(s.api) if s.status else [],
                "battery_v": round(s.pack_voltage_v, 2) if s.pack_voltage_v is not None else None,
                "battery_state": s.battery.state_name if s.battery else None,
                "gps_fix": bool(s.gps.has_fix) if s.gps else None,      # never coordinates
                "gps_sats": int(s.gps.num_sat) if s.gps else None,
                "attitude_deg": None if s.attitude is None else [round(s.attitude.roll_deg, 1),
                                                                 round(s.attitude.pitch_deg, 1),
                                                                 round(s.attitude.yaw_deg, 1)],
            })
            ov = b.override
            if ov is not None:
                fc["override"] = {"state": ov.state, "frames_sent": ov.frames_sent,
                                  "frames_blocked": ov.frames_blocked, "rate_hz": ov.measured_rate_hz(now=now),
                                  "last_frame": ov.last_frame, "masked": ov.config.masked_names}
        ok, reason = self._gate
        is_locked, lock_reason = self.locked()
        rec = self.last_recognition
        return {
            "uptime_s": round(now - self._started_t, 1),
            "mode": self.cfg["mode"],
            "fc": fc,
            "camera": {"state": self.camera_state, "error": self.camera_error,
                       "last_frame_age_s": None if self.last_frame_t is None else round(now - self.last_frame_t, 2),
                       "fps": round(self.vision_fps, 1), "vision_ms": round(self.vision_ms, 1),
                       "errors": self.vision_errors},
            "recognition": None if rec is None else rec.as_dict(),
            "gate": {"ok": ok, "reason": reason},
            "setpoint": self.setpoint.as_dict(),
            "maneuver": self.controller.status(),
            "settings": {"locked": is_locked, "reason": lock_reason,
                         "values": {k: C.get_path(self.cfg, k) for k in C.EDITABLE_KEYS},
                         "caps": {k: list(v) for k, v in C.HARD_CAPS.items() if k in C.EDITABLE_KEYS}},
            "cpu_temp_c": read_cpu_temp_c(),
            "events": list(self.events[-20:]),
        }

    def _maybe_log_status(self, now: float) -> None:
        every = float(self.cfg["logging"]["status_every_s"])
        if every <= 0 or now < self._next_status_log:
            return
        self._next_status_log = now + every
        st = self.status(now)
        ov = st["fc"].get("override", {})
        log.info("status: link=%s api=%s armed=%s override_sw=%s ov=%s %.0fHz camera=%s %.1ffps %.0fms "
                 "gate=%s setpoint=%s temp=%s", st["fc"]["link"], st["fc"].get("api"), st["fc"]["armed"],
                 st["fc"]["msp_override_active"], ov.get("state"), ov.get("rate_hz", 0.0), st["camera"]["state"],
                 st["camera"]["fps"], st["camera"]["vision_ms"], st["gate"]["ok"] or st["gate"]["reason"],
                 st["setpoint"], st["cpu_temp_c"])

    # ================================================================== threaded run
    def stop(self) -> None:
        self._stop.set()

    def _vision_loop(self) -> None:
        cam = self.camera
        retry = float(self.cfg["watchdog"]["camera_retry_s"])
        opened = False
        while not self._stop.is_set():
            now = self.clock()
            if not opened:
                try:
                    cam.open()
                    opened = True
                except Exception as exc:
                    self.camera_state = CAMERA_ERROR
                    self.camera_error = str(exc)
                    self.vision_step(now, None)
                    self._stop.wait(retry)
                    continue
            try:
                frame = cam.read()
            except Exception as exc:
                self.camera_error = str(exc)
                self._event(now, "CAMERA_ERROR", str(exc), logging.ERROR)
                try:
                    cam.close()
                finally:
                    opened = False
                self.camera_state = CAMERA_ERROR
                self.controller.stop(now, "camera error")
                continue
            self.vision_step(self.clock(), frame)
            if frame is None:
                self._stop.wait(0.01)
        try:
            cam.close()
        except Exception:
            pass

    def run(self, cycle_hz: float = 200.0, web=None, duration_s: Optional[float] = None) -> None:
        """Blocking run: vision thread + web thread + MSP loop in this thread, until stop() or duration_s."""
        period = 1.0 / cycle_hz
        vision = threading.Thread(target=self._vision_loop, name="vision", daemon=True)
        vision.start()
        if web is not None:
            web.start()
        self.loop_watchdog.start()
        self.notify("READY=1")
        end = None if duration_s is None else self.clock() + duration_s
        try:
            while not self._stop.is_set():
                now = self.clock()
                if end is not None and now >= end:
                    break
                self.msp_step(now)
                self.sleep(max(0.0, period - (self.clock() - now)))
        finally:
            self.notify("STOPPING=1")
            self._stop.set()
            self.shutdown()
            self.loop_watchdog.stop()
            if web is not None:
                web.stop()
            vision.join(timeout=2.0)

    def shutdown(self) -> None:
        """Graceful stop: centred sticks for ~0.2 s (so a 2025.12 FC holds neutral), then close the port."""
        b = self.bridge
        if b is not None and b.override is not None and b.override.is_streaming:
            b.override.set_sticks(roll=0.0, pitch=0.0, yaw=0.0)
            end = self.clock() + 0.2
            while self.clock() < end:
                try:
                    b.run_cycle(self.clock())
                    if self.link is not None and self.link.on_cycle is not None:
                        self.link.on_cycle(self.clock())
                except LinkLost:
                    break
                self.sleep(0.005)
        self.disconnect(self.clock(), "shutdown", quiet=True)


def read_cpu_temp_c(path: str = "/sys/class/thermal/thermal_zone0/temp") -> Optional[float]:
    try:
        with open(path, "r", encoding="ascii") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None
