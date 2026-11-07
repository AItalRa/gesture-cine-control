"""
Tests of the path B onboard service (onboard/): config rules, manoeuvres, start-up against the flight
controller simulator (fake serial port = msp_bridge LoopbackTransport + FlightControllerSim), the command
watchdog (camera lost → neutral → stop → the transmitter gets the sticks back on 2026.6), a "process crash"
(silence) on both firmware lines, the MSP loop stall watchdog, the arm lock for settings, the web API,
privacy of status/logs, a short threaded run, recognition through the real vision_engine on synthetic
landmarks, and the idempotent install script.
numpy + standard library only; no camera, MediaPipe, OpenCV or pyserial.
Run: cd src && PYTHONPATH=. python3 tests/test_onboard.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import copy
import io
import json
import logging
import shutil
import subprocess
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

import numpy as np

from msp_bridge import messages as M
from msp_bridge.control import ArmAttemptError, LOSS_NEUTRAL_HOLD, LOSS_STOP, STATE_STOPPED
from msp_bridge.fc_sim import FlightControllerSim, SimConfig
from msp_bridge.transport import LoopbackTransport
from onboard import config as C
from onboard.maneuvers import ManeuverController, Person
from onboard.recognizer import GestureRecognizer, Recognition, person_from_pose
from onboard.service import (CAMERA_LOST, CAMERA_OK, Link, OnboardService, SettingsLocked)
from onboard.watchdog import Heartbeat, LoopWatchdog, sd_notify, systemd_watchdog_interval
from onboard.web import WebServer

ROLL, PITCH, THROTTLE, YAW = 0, 1, 2, 3      # receiver channel indices with AETR
ARM_CH = 7                                   # AUX4
PILOT_ROLL, PILOT_PITCH = 1600, 1580         # the "transmitter" sticks, distinguishable from 1500
STEP = 0.005                                 # 200 Hz MSP loop
FRAME = 1.0 / 15.0                           # a 15 fps camera


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def make_cfg(**over):
    cfg = C.default_config()
    for key, value in over.items():
        C.set_path(cfg, key.replace("__", "."), value)
    return C.validate_config(cfg)


class Rig:
    """Service + fake serial port + flight controller simulator on a fake clock."""

    def __init__(self, firmware="2026.6", cfg=None, fc_mask=11, **sim_over):
        self.clock = FakeClock()
        self.cfg = cfg or make_cfg()
        self.firmware = firmware
        self.fc_mask = fc_mask
        self.sim_over = sim_over
        self.sims = []
        self.stalls = []
        self.alive = True                                   # False = the "process" is dead (no msp_step)
        self.svc = OnboardService(self.cfg, self._factory, recognizer=None, clock=self.clock,
                                  sleep=self.clock.advance, on_stall=self.stalls.append, notify=lambda m: False)
        self._next_frame = self.clock.t

    @property
    def sim(self):
        return self.sims[-1]

    def _factory(self):
        host, fc = LoopbackTransport.pair()
        cfg = SimConfig.for_firmware(self.firmware)
        cfg.msp_override_channels_mask = self.fc_mask
        for key, value in self.sim_over.items():
            setattr(cfg, key, value)
        sim = FlightControllerSim(fc, cfg)
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, 5, 1800, 2100)      # AUX6
        sim.set_receiver(roll=PILOT_ROLL, pitch=PILOT_PITCH, yaw=1500, throttle=1300)
        self.sims.append(sim)
        clock = self.clock
        return Link(host, idle_hook=lambda: (sim.service(), clock.advance(0.001)),
                    on_cycle=lambda now: sim.service())

    def run(self, seconds, recognition=None, camera_alive=True):
        """recognition(t) → Recognition published at 15 fps while camera_alive; else camera reads return None."""
        for _ in range(int(round(seconds / STEP))):
            now = self.clock.t
            if self.alive:
                if now >= self._next_frame:
                    self._next_frame = now + FRAME
                    if camera_alive:
                        rec = recognition(now) if recognition else Recognition(t=now)
                        self.svc.handle_recognition(now, rec)
                    else:
                        self.svc.vision_step(now, None)
                self.svc.msp_step(now)
            for sim in self.sims:
                sim.tick(STEP)
            self.clock.advance(STEP)

    def arm(self, on=True):
        self.sim.set_receiver(aux4=2000 if on else 1000)

    def override_switch(self, on=True):
        self.sim.set_override_switch(on)

    def fc_value(self, ch):
        return self.sim.raw_sample(ch)


def person(t, cx=0.5, scale=0.3):
    return Person(cx=cx, cy=0.5, scale=scale, t=t)


def intent_once(intent, at, with_person=True, cx=0.5, scale=0.3):
    """recognition function: the intent appears once in the first frame at/after `at`."""
    state = {"fired": False}

    def rec(t):
        r = Recognition(t=t, person=person(t, cx, scale) if with_person else None, pose=with_person)
        if t >= at and not state["fired"]:
            state["fired"] = True
            r.intent = intent
        return r
    return rec


# ============================================================================ config
class TestConfig(unittest.TestCase):
    def test_defaults_are_valid_and_safe(self):
        cfg = C.default_config()
        C.validate_config(cfg)
        self.assertEqual(cfg["mode"], C.MODE_OBSERVE)
        self.assertEqual(cfg["msp"]["mask"], 11)
        self.assertEqual(cfg["watchdog"]["loss_policy"], "auto")
        self.assertEqual(cfg["safety"]["active_requires_api"], "1.48")

    def test_throttle_arm_and_override_switch_cannot_be_in_mask(self):
        for mask, word in ((15, "throttle"), (11 | (1 << ARM_CH), "AUX4"), (11 | (1 << 9), "AUX6")):
            with self.assertRaises(C.ConfigError) as ctx:
                make_cfg(msp__mask=mask, msp__channel_count=10)
            self.assertIn(word, str(ctx.exception))

    def test_hard_caps_and_types(self):
        with self.assertRaises(C.ConfigError):
            make_cfg(limits__max_roll=0.5)
        with self.assertRaises(C.ConfigError):
            make_cfg(limits__max_maneuver_s=60.0)
        with self.assertRaises(C.ConfigError):
            make_cfg(mode="fly")
        with self.assertRaises(C.ConfigError):
            make_cfg(serial__baud=12345)
        with self.assertRaises(C.ConfigError):
            make_cfg(maneuvers__enabled=["ROCKET"])
        with self.assertRaises(C.ConfigError):
            make_cfg(web__pin="12ab")

    def test_unknown_key_in_file_is_an_error(self):
        d = tempfile.mkdtemp()
        try:
            path = os.path.join(d, "onboard.json")
            with open(path, "w") as f:
                json.dump({"limits": {"max_rol": 0.1}}, f)
            with self.assertRaises(C.ConfigError):
                C.load_config(path)
        finally:
            shutil.rmtree(d)

    def test_save_load_roundtrip_and_partial_file(self):
        d = tempfile.mkdtemp()
        try:
            path = os.path.join(d, "sub", "onboard.json")
            cfg = make_cfg(limits__max_roll=0.05)
            C.save_config(cfg, path)
            self.assertEqual(C.load_config(path), cfg)
            self.assertEqual([n for n in os.listdir(os.path.dirname(path))], ["onboard.json"])  # no temp left
            with open(path, "w") as f:
                json.dump({"serial": {"port": "/dev/ttyS3"}}, f)
            self.assertEqual(C.load_config(path)["serial"]["port"], "/dev/ttyS3")
            self.assertEqual(C.load_config(os.path.join(d, "missing.json")), C.default_config())
        finally:
            shutil.rmtree(d)

    def test_merge_patch_only_editable_keys(self):
        cfg = make_cfg()
        new, changed = C.merge_patch(cfg, {"mode": "active", "limits.max_yaw": 0.1, "limits.max_roll": 0.1})
        self.assertEqual(changed, ["mode", "limits.max_yaw"])
        self.assertEqual(cfg["mode"], "observe")                    # the original is untouched
        for key in ("serial.port", "msp.mask", "web.pin", "safety.active_requires_api", "watchdog.loss_policy"):
            with self.assertRaises(C.ConfigError):
                C.merge_patch(cfg, {key: C.get_path(cfg, key)})
        with self.assertRaises(C.ConfigError):
            C.merge_patch(cfg, {"limits.max_pitch": 0.9})


# ============================================================================ manoeuvres
class TestManeuvers(unittest.TestCase):
    def setUp(self):
        self.cfg = make_cfg()
        self.mc = ManeuverController(self.cfg)

    def test_drony_backs_off_within_limits_then_stops(self):
        self.mc.on_intent("EXECUTE_DRONY", 0.0, True)
        sp = self.mc.setpoint(1.0, True)
        self.assertEqual((sp.roll, sp.pitch, sp.yaw, sp.maneuver), (0.0, -0.10, 0.0, "DRONY"))
        self.assertTrue(self.mc.setpoint(2.01, True).is_neutral)
        self.assertIsNone(self.mc.running)

    def test_max_maneuver_s_caps_duration(self):
        mc = ManeuverController(make_cfg(maneuvers__follow_s=15.0, limits__max_maneuver_s=3.0))
        mc.on_intent("EXECUTE_FOLLOW", 0.0, True, person=person(0.0))
        mc.setpoint(2.9, True, person=person(2.9))
        self.assertEqual(mc.running.name, "FOLLOW")
        self.assertTrue(mc.setpoint(3.0, True, person=person(3.0)).is_neutral)
        self.assertIsNone(mc.running)

    def test_orbit_needs_person_and_stops_when_lost(self):
        self.mc.on_intent("EXECUTE_ORBIT", 0.0, True, person=None)
        self.assertIsNone(self.mc.running)
        self.mc.on_intent("EXECUTE_ORBIT", 0.0, True, person=person(0.0, cx=0.9))
        sp = self.mc.setpoint(0.1, True, person=person(0.1, cx=0.9))
        self.assertEqual(sp.roll, 0.10)
        self.assertGreater(sp.yaw, 0.0)                              # person on the right → yaw right
        self.assertLessEqual(sp.yaw, 0.20)
        self.assertTrue(self.mc.setpoint(0.85, True, person=None).is_neutral)   # > person_lost_s 0.7
        self.assertIn("person lost", self.mc.events[-1]["detail"])

    def test_follow_pitch_sign_and_clip(self):
        self.mc.on_intent("EXECUTE_FOLLOW", 0.0, True, person=person(0.0, scale=0.30))
        farther = self.mc.setpoint(0.1, True, person=person(0.1, scale=0.25))
        self.assertGreater(farther.pitch, 0.0)                       # smaller → fly forward
        closer = self.mc.setpoint(0.2, True, person=person(0.2, scale=0.60))
        self.assertEqual(closer.pitch, -0.10)                        # clipped to max_pitch
        left = self.mc.setpoint(0.3, True, person=person(0.3, cx=0.0))
        self.assertEqual(left.yaw, -0.20)                            # 1.5 × (−0.5) clipped to max_yaw

    def test_refusals(self):
        self.mc.on_intent("EXECUTE_ROCKET", 0.0, True)
        self.assertIsNone(self.mc.running)
        self.assertIn("throttle", self.mc.events[-1]["detail"])
        self.mc.on_intent("EXECUTE_DRONY", 0.0, False, "not armed")
        self.assertIsNone(self.mc.running)
        self.assertIn("not armed", self.mc.events[-1]["detail"])
        mc = ManeuverController(make_cfg(maneuvers__enabled=["FOLLOW"]))
        mc.on_intent("EXECUTE_DRONY", 0.0, True)
        self.assertIsNone(mc.running)

    def test_stop_intents_and_gate_closing(self):
        for stop in ("COMMAND_MODE_ENTERED", "COMMAND_MODE_CANCELLED", "EXECUTE_SINE_LAND", "LAND_CONFIRMED"):
            self.mc.on_intent("EXECUTE_DRONY", 0.0, True)
            self.mc.on_intent(stop, 0.5, True)
            self.assertIsNone(self.mc.running, stop)
        self.mc.on_intent("EXECUTE_DRONY", 0.0, True)
        self.assertTrue(self.mc.setpoint(0.5, False, "MSP OVERRIDE switch is off").is_neutral)
        self.assertIsNone(self.mc.running)


# ============================================================================ service start-up
class TestServiceStart(unittest.TestCase):
    def test_start_2025_12_neutral_hold(self):
        rig = Rig("2025.12")
        rig.run(1.0)
        svc = rig.svc
        self.assertEqual(svc.link_state, "OK")
        self.assertEqual(svc.loss_policy, LOSS_NEUTRAL_HOLD)
        ov = svc.bridge.override
        self.assertGreaterEqual(ov.measured_rate_hz(now=rig.clock.t), 45.0)
        self.assertEqual(ov.last_frame[:4], [1500, 1500, 1000, 1500])
        self.assertIs(svc.armed, False)
        self.assertNotIn(M.MSP_SET_ARMING_DISABLED, rig.sim.requests_seen)   # never touches arming

    def test_start_2026_6_stop_policy(self):
        rig = Rig("2026.6")
        rig.run(0.5)
        self.assertEqual(rig.svc.loss_policy, LOSS_STOP)
        self.assertEqual(rig.svc.camera_state, CAMERA_OK)

    def test_unsafe_fc_setup_is_refused_and_retried(self):
        rig = Rig("2026.6", rc_map="TAER1234")                      # FC channel order ≠ config
        rig.run(0.5)
        self.assertEqual(rig.svc.link_state, "ERROR")
        self.assertIn("override is unsafe", rig.svc.link_error)
        self.assertIn("TAER1234", rig.svc.link_error)
        self.assertIsNone(rig.svc.bridge)
        self.assertEqual(rig.sim.msp_frames_received, 0)             # not a single stick frame was sent

    def test_no_port_retries_with_backoff(self):
        rig = Rig("2026.6")
        calls = []

        def broken():
            calls.append(rig.clock.t)
            from msp_bridge.transport import TransportError
            raise TransportError("could not open /dev/ttyS4")
        rig.svc.link_factory = broken
        rig.run(8.0)
        self.assertEqual(len(calls), 4)                              # t = 0, 1, 3, 7 s (1, 2, 4 s back-off)
        self.assertFalse(rig.svc.locked()[0])                        # no FC: editable (allow_edit_without_fc)


# ============================================================================ command watchdog
class TestCameraWatchdog(unittest.TestCase):
    def _lose_camera(self, firmware):
        rig = Rig(firmware)
        rig.run(1.0)
        rig.override_switch(True)
        rig.run(0.2)
        self.assertEqual(rig.fc_value(ROLL), 1500)                   # MSP neutral while the switch is on
        rig.run(2.0, camera_alive=False)
        self.assertEqual(rig.svc.camera_state, CAMERA_LOST)
        kinds = [e["kind"] for e in rig.svc.events]
        self.assertIn("CAMERA_LOST", kinds)
        self.assertIn("OVERRIDE_SOURCE_LOST", kinds)
        return rig

    def test_camera_lost_2026_6_stops_sending_and_pilot_gets_sticks_back(self):
        rig = self._lose_camera("2026.6")
        self.assertEqual(rig.svc.bridge.override.state, STATE_STOPPED)
        sent = rig.svc.bridge.override.frames_sent
        rig.run(0.5, camera_alive=False)
        self.assertEqual(rig.svc.bridge.override.frames_sent, sent)  # silence
        self.assertEqual(rig.fc_value(ROLL), PILOT_ROLL)             # the transmitter's roll again
        self.assertEqual(rig.fc_value(PITCH), PILOT_PITCH)
        # camera back → fresh commands → streaming again (neutral first)
        rig.run(0.5)
        self.assertEqual(rig.svc.camera_state, CAMERA_OK)
        self.assertTrue(rig.svc.bridge.override.is_streaming)
        self.assertEqual(rig.fc_value(ROLL), 1500)

    def test_camera_lost_2025_12_keeps_neutral_because_silence_would_hold(self):
        rig = self._lose_camera("2025.12")
        self.assertEqual(rig.svc.bridge.override.state, "SOURCE_LOST")
        sent = rig.svc.bridge.override.frames_sent
        rig.run(0.5, camera_alive=False)
        self.assertGreater(rig.svc.bridge.override.frames_sent, sent)   # NEUTRAL_HOLD keeps sending
        self.assertEqual(rig.fc_value(ROLL), 1500)                   # centred, not the pilot (2025.12 limitation)


# ============================================================================ active manoeuvres
class TestActive(unittest.TestCase):
    def _flying(self, firmware="2026.6", **cfg_over):
        cfg = make_cfg(mode="active", **cfg_over)
        rig = Rig(firmware, cfg=cfg)
        rig.run(0.5)
        rig.arm()
        rig.override_switch(True)
        rig.run(0.3)
        return rig

    def test_drony_moves_pitch_within_limit_and_returns(self):
        rig = self._flying()
        self.assertEqual(rig.svc.gate(), (True, ""))
        seen = []
        rec = intent_once("EXECUTE_DRONY", rig.clock.t + 0.1)
        for _ in range(60):                                          # 3 s
            rig.run(0.05, rec)
            seen.append(rig.fc_value(PITCH))
            self.assertLess(rig.sim.raw_sample(ARM_CH), 2100)
        self.assertEqual(min(seen), 1450)                            # 1500 − 0.10 × 500
        self.assertEqual(seen[-1], 1500)                             # drony_s = 2 s, then hover
        self.assertTrue(rig.sim.armed)                               # the pilot armed it; the service never disarmed
        self.assertEqual(rig.sim.arm_events, ["ARMED"])

    def test_gate_closes_when_switch_off_or_disarmed(self):
        rig = self._flying()
        rig.run(0.5, intent_once("EXECUTE_DRONY", rig.clock.t))
        self.assertEqual(rig.svc.controller.running.name, "DRONY")
        rig.override_switch(False)
        rig.run(0.3)
        self.assertIsNone(rig.svc.controller.running)
        self.assertEqual(rig.svc.gate()[1], "MSP OVERRIDE switch is off")
        self.assertEqual(rig.fc_value(PITCH), PILOT_PITCH)

    def test_active_refused_on_2025_12(self):
        rig = self._flying("2025.12")
        ok, reason = rig.svc.gate()
        self.assertFalse(ok)
        self.assertIn("2026.6", reason)
        rig.run(1.0, intent_once("EXECUTE_DRONY", rig.clock.t))
        self.assertIsNone(rig.svc.controller.running)
        self.assertEqual(rig.fc_value(PITCH), 1500)

    def test_battery_warning_refuses(self):
        rig = self._flying()
        rig.sim.battery.voltage_v = 3.55 * rig.sim.battery.cell_count
        rig.run(1.0)
        self.assertEqual(rig.svc.gate(), (False, "battery WARNING"))

    def test_observe_mode_never_moves_sticks(self):
        rig = Rig("2026.6")
        rig.run(0.5)
        rig.arm()
        rig.override_switch(True)
        rig.run(1.0, intent_once("EXECUTE_DRONY", rig.clock.t))
        self.assertIsNone(rig.svc.controller.running)
        self.assertEqual(rig.fc_value(PITCH), 1500)


# ============================================================================ process crash (silence)
class TestProcessCrash(unittest.TestCase):
    def _crash_during_drony(self, firmware):
        cfg = make_cfg(mode="active", safety__active_requires_api="1.47")   # let 2025.12 move for this test
        rig = Rig(firmware, cfg=cfg)
        rig.run(0.5)
        rig.arm()
        rig.override_switch(True)
        rig.run(0.3)
        rig.run(1.0, intent_once("EXECUTE_DRONY", rig.clock.t))
        self.assertEqual(rig.fc_value(PITCH), 1450)
        rig.alive = False                                            # the process died: nothing is sent
        rig.run(1.0)
        return rig

    def test_crash_2026_6_returns_sticks_to_pilot(self):
        rig = self._crash_during_drony("2026.6")
        self.assertEqual(rig.fc_value(PITCH), PILOT_PITCH)

    def test_crash_2025_12_holds_last_frame_bounded_by_limits(self):
        rig = self._crash_during_drony("2025.12")
        self.assertEqual(rig.fc_value(PITCH), 1450)                  # held forever: why active needs API 1.48
        self.assertLessEqual(abs(rig.fc_value(PITCH) - 1500), 0.10 * 500)


# ============================================================================ loop stall watchdog
class TestLoopWatchdog(unittest.TestCase):
    def test_trips_once_after_stall(self):
        clock = FakeClock()
        hb = Heartbeat(clock)
        trips = []
        wd = LoopWatchdog(hb, 2.0, on_stall=trips.append, clock=clock)
        self.assertTrue(wd.check())                                  # not started yet
        hb.beat()
        clock.advance(1.9)
        self.assertTrue(wd.check())
        clock.advance(0.2)
        self.assertFalse(wd.check())
        self.assertFalse(wd.check())
        self.assertEqual(len(trips), 1)
        self.assertIn("stalled", trips[0])

    def test_service_loop_heartbeat_feeds_watchdog(self):
        rig = Rig("2026.6")
        rig.run(0.5)
        self.assertTrue(rig.svc.loop_watchdog.check(rig.clock.t))
        rig.alive = False
        rig.run(2.5)
        self.assertFalse(rig.svc.loop_watchdog.check(rig.clock.t))
        self.assertEqual(len(rig.stalls), 1)

    def test_thread_mode(self):
        hb = Heartbeat()
        trips = []
        wd = LoopWatchdog(hb, 0.15, on_stall=trips.append, period_s=0.02)
        hb.beat()
        wd.start()
        time.sleep(0.5)
        wd.stop()
        self.assertEqual(len(trips), 1)

    def test_sd_notify(self):
        self.assertFalse(sd_notify("READY=1", env={}))
        import socket
        d = tempfile.mkdtemp()
        try:
            path = os.path.join(d, "notify")
            srv = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            srv.bind(path)
            self.assertTrue(sd_notify("WATCHDOG=1", env={"NOTIFY_SOCKET": path}))
            self.assertEqual(srv.recv(64), b"WATCHDOG=1")
            srv.close()
        finally:
            shutil.rmtree(d)
        self.assertEqual(systemd_watchdog_interval({"WATCHDOG_USEC": "5000000"}), 2.5)
        self.assertIsNone(systemd_watchdog_interval({"WATCHDOG_USEC": "5000000", "WATCHDOG_PID": "1"}))


# ============================================================================ settings lock
class TestSettingsLock(unittest.TestCase):
    def test_locked_while_armed_latched_until_disarmed(self):
        rig = Rig("2026.6")
        rig.run(0.5)
        self.assertEqual(rig.svc.apply_settings({"limits.max_roll": 0.05}), ["limits.max_roll"])
        rig.arm()
        rig.run(0.3)
        with self.assertRaises(SettingsLocked):
            rig.svc.apply_settings({"mode": "active"})
        self.assertEqual(rig.svc.cfg["mode"], "observe")
        # the link dies while armed: still locked (latched)
        rig.svc.disconnect(rig.clock.t, "test")
        rig.svc.link_factory = lambda: (_ for _ in ()).throw(OSError("unplugged"))
        rig.run(0.5)
        self.assertTrue(rig.svc.locked()[0])
        # link back, disarmed → unlocked
        rig.svc.link_factory = rig._factory
        rig.svc._next_connect = 0.0
        rig.run(0.5)
        rig.arm(False)
        rig.run(0.5)
        self.assertFalse(rig.svc.locked()[0])
        self.assertEqual(rig.svc.apply_settings({"mode": "active"}), ["mode"])

    def test_web_handler_returns_423_when_armed(self):
        rig = Rig("2026.6")
        rig.run(0.5)
        web = WebServer(rig.svc, "127.0.0.1", 0, pin="2468", clock=rig.clock)
        try:
            rig.arm()
            rig.run(0.3)
            code, body = web.handle_settings({"pin": "2468", "changes": {"mode": "active"}})
            self.assertEqual(code, 423)
            self.assertIn("ARMED", body["error"])
        finally:
            web.httpd.server_close()

    def test_allow_edit_without_fc_false(self):
        rig = Rig("2026.6", cfg=make_cfg(safety__allow_edit_without_fc=False))
        self.assertTrue(rig.svc.locked()[0])
        rig.run(0.5)
        self.assertFalse(rig.svc.locked()[0])


# ============================================================================ web API over HTTP
class TestWeb(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "onboard.json")
        self.rig = Rig("2026.6")
        self.rig.svc.config_path = self.path
        self.rig.run(0.5)
        self.web = WebServer(self.rig.svc, "127.0.0.1", 0, pin="2468")
        self.web.start()
        self.base = f"http://127.0.0.1:{self.web.port}"

    def tearDown(self):
        self.web.stop()
        shutil.rmtree(self.dir)

    def _post(self, body, ctype="application/json"):
        req = urllib.request.Request(self.base + "/api/settings", data=json.dumps(body).encode(),
                                     headers={"Content-Type": ctype}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_page_and_status(self):
        with urllib.request.urlopen(self.base + "/", timeout=5) as r:
            html = r.read().decode()
            self.assertIn("Content-Security-Policy", str(r.headers))
        self.assertIn("/api/status", html)
        self.assertNotIn("http://", html.replace("http://127", ""))      # no external resources
        with urllib.request.urlopen(self.base + "/api/status", timeout=5) as r:
            st = json.loads(r.read())
        self.assertEqual(st["fc"]["link"], "OK")
        self.assertEqual(st["settings"]["values"]["mode"], "observe")

    def test_settings_flow(self):
        self.assertEqual(self._post({"pin": "1111", "changes": {"mode": "active"}})[0], 403)
        self.assertEqual(self._post({"pin": "2468", "changes": {"mode": "active"}}, "text/plain")[0], 415)
        code, body = self._post({"pin": "2468", "changes": {"serial.port": "/dev/ttyS3"}})
        self.assertEqual(code, 400)
        self.assertIn("cannot be changed", body["error"])
        self.assertEqual(self._post({"pin": "2468", "changes": {"limits.max_roll": 0.9}})[0], 400)
        code, body = self._post({"pin": "2468", "changes": {"mode": "active", "limits.max_roll": 0.08}})
        self.assertEqual((code, body["changed"]), (200, ["mode", "limits.max_roll"]))
        with open(self.path) as f:
            saved = json.load(f)
        self.assertEqual((saved["mode"], saved["limits"]["max_roll"]), ("active", 0.08))

    def test_pin_lockout(self):
        for _ in range(5):
            self.assertEqual(self._post({"pin": "0000", "changes": {"mode": "active"}})[0], 403)
        self.assertEqual(self._post({"pin": "2468", "changes": {"mode": "active"}})[0], 429)


# ============================================================================ privacy
class TestPrivacy(unittest.TestCase):
    def test_status_and_logs_have_no_coordinates_or_identifiers(self):
        stream = io.StringIO()
        handler = logging.StreamHandler(stream)
        logger = logging.getLogger("onboard")
        logger.addHandler(handler)
        logger.setLevel(logging.DEBUG)
        try:
            rig = Rig("2026.6", cfg=make_cfg(logging__status_every_s=0.5))
            rig.run(0.1)
            rig.sim.gps.lat_deg, rig.sim.gps.lon_deg = 12.3456789, 98.7654321
            rig.run(2.0)
            status = json.dumps(rig.svc.status())
        finally:
            logger.removeHandler(handler)
        logs = stream.getvalue()
        self.assertIn("status:", logs)
        for text in (status, logs):
            for secret in ("12.345", "98.765", "Master 3X", "lat_deg", "lon_deg", "\"lat\"", "\"lon\"", "craft"):
                self.assertNotIn(secret, text)
        self.assertNotIn(M.MSP_UID, rig.sim.requests_seen)

    def test_package_never_writes_frames(self):
        root = os.path.join(os.path.dirname(__file__), "..", "onboard")
        for name in os.listdir(root):
            if name.endswith(".py"):
                with open(os.path.join(root, name)) as f:
                    src = f.read()
                for bad in ("imwrite", "VideoWriter(", "np.save", "savez"):
                    self.assertNotIn(bad, src, f"{name}: {bad}")


# ============================================================================ threaded run
class _FailingCamera:
    name = "failing"

    def open(self):
        raise OSError("no /dev/video0")

    def read(self):
        return None

    def close(self):
        pass


class TestThreadedRun(unittest.TestCase):
    def test_run_with_blank_camera_then_clean_stop(self):
        from onboard.__main__ import _NoGestures, _sim_link_factory
        from onboard.camera import BlankCamera
        cfg = make_cfg()
        factory = _sim_link_factory(cfg, "2026.6")
        svc = OnboardService(cfg, factory, camera=BlankCamera(fps=20), recognizer=_NoGestures(),
                             notify=lambda m: False)
        svc.run(duration_s=1.2)
        self.assertEqual(svc.camera_state, CAMERA_OK)
        self.assertGreater(factory.sim.msp_frames_received, 30)
        self.assertEqual(factory.sim.msp_frame[:4], [1500, 1500, 1000, 1500])   # last frame centred
        self.assertIsNone(svc.bridge)                                # port closed on stop

    def test_camera_that_never_opens_leads_to_stop(self):
        from onboard.__main__ import _NoGestures, _sim_link_factory
        cfg = make_cfg(watchdog__camera_retry_s=0.5)
        factory = _sim_link_factory(cfg, "2026.6")
        svc = OnboardService(cfg, factory, camera=_FailingCamera(), recognizer=_NoGestures(),
                             notify=lambda m: False)
        states = []
        t = threading.Thread(target=svc.run, kwargs={"duration_s": 2.0})
        t.start()
        time.sleep(1.6)
        states.append(svc.bridge.override.state if svc.bridge else None)
        t.join()
        self.assertEqual(states, [STATE_STOPPED])
        self.assertIn(svc.camera_state, ("ERROR", CAMERA_LOST))


# ============================================================================ recognition (real vision_engine)
class TestRecognizer(unittest.TestCase):
    def test_raised_left_fist_enters_command_mode(self):
        from tests.synthetic_hands import fist
        from tests.synthetic_pose import attach_hand, make_pose
        hl = fist((0.62, 0.12))
        pose = attach_hand(make_pose(), hl.side, hl.landmarks[0, :2])
        rec = GestureRecognizer(landmarkers=None)
        intents = []
        for i in range(40):
            r = rec.process_engine_inputs(0.1 * (i + 1), [hl], pose)
            intents += r.intents()
        self.assertEqual(intents, ["COMMAND_MODE_ENTERED"])
        self.assertIsNotNone(r.person)
        self.assertTrue(r.pose)

    def test_person_from_pose(self):
        from tests.synthetic_pose import make_pose
        p = person_from_pose(make_pose(), 1.0)
        self.assertTrue(0.0 < p.cx < 1.0 and p.scale > 0.05)
        hidden = make_pose().copy()
        hidden[11, 3] = 0.0
        self.assertIsNone(person_from_pose(hidden, 1.0))
        self.assertIsNone(person_from_pose(None, 1.0))

    def test_service_with_recognizer_and_frames(self):
        class FakeRecognizer:
            def __init__(self):
                self.calls = 0

            def process(self, t, rgb):
                self.calls += 1
                if self.calls == 3:
                    raise RuntimeError("model crashed")
                return Recognition(t=t)
        rig = Rig("2026.6")
        rig.svc.recognizer = FakeRecognizer()
        rig.run(0.3)
        for i in range(5):
            rig.svc.vision_step(rig.clock.t, (rig.clock.t, np.zeros((4, 4, 3), np.uint8)))
            rig.run(0.07)
        self.assertEqual(rig.svc.vision_errors, 1)
        self.assertIn("VISION_ERROR", [e["kind"] for e in rig.svc.events])

    def test_import_is_light(self):
        self.assertNotIn("cv2", sys.modules)
        self.assertNotIn("mediapipe", sys.modules)
        self.assertNotIn("serial", sys.modules)


# ============================================================================ speed measurement tool
class TestMeasure(unittest.TestCase):
    def test_run_measurement_with_fake_models(self):
        from onboard.measure import percentiles, run_measurement
        clock = FakeClock(0.0)

        class FakeLandmarkers:
            def detect_hands(self, rgb, t_ms):
                clock.advance(0.040)
                return ["hand"]

            def detect_pose(self, rgb, t_ms):
                clock.advance(0.020)
                return None

        def frames():
            clock.advance(0.005)
            return np.zeros((4, 4, 3), np.uint8)
        res = run_measurement(frames, FakeLandmarkers(), n=100, warmup=10, clock=clock)
        self.assertEqual(res["frames"], 100)
        self.assertAlmostEqual(res["hands_ms"]["p50"], 40.0, places=3)
        self.assertAlmostEqual(res["pose_ms"]["p95"], 20.0, places=3)
        self.assertAlmostEqual(res["frame_total_ms"]["mean"], 65.0, places=3)
        self.assertAlmostEqual(res["fps"], 1000.0 / 65.0, places=1)
        self.assertEqual(percentiles([])["n"], 0)


# ============================================================================ install script
SCRIPT = os.path.join(os.path.dirname(__file__), "..", "onboard", "deploy", "install.sh")


@unittest.skipUnless(shutil.which("bash"), "bash is needed")
class TestInstallScript(unittest.TestCase):
    def _run(self, root):
        return subprocess.run(["bash", SCRIPT, "--root", root, "--no-apt", "--no-pip", "--no-models",
                               "--no-systemctl", "--no-user", "--pin", "1357"],
                              capture_output=True, text=True, timeout=120)

    def test_idempotent(self):
        root = tempfile.mkdtemp()
        try:
            first = self._run(root)
            self.assertEqual(first.returncode, 0, first.stdout + first.stderr)
            cfg_path = os.path.join(root, "etc/gesture-cine/onboard.json")
            unit = os.path.join(root, "etc/systemd/system/gesture-cine-onboard.service")
            app = os.path.join(root, "opt/gesture-cine/src/onboard/service.py")
            for p in (cfg_path, unit, app):
                self.assertTrue(os.path.isfile(p), p)
            cfg = C.load_config(cfg_path)
            self.assertEqual(cfg["web"]["pin"], "1357")
            with open(unit) as f:
                unit_text = f.read()
            self.assertIn("WatchdogSec=", unit_text)
            self.assertIn("Type=notify", unit_text)
            # the user edits the config; a second run must keep it and leave the same tree
            cfg["limits"]["max_roll"] = 0.05
            C.save_config(cfg, cfg_path)
            listing1 = sorted(os.path.relpath(os.path.join(d, f), root)
                              for d, _, fs in os.walk(root) for f in fs)
            second = self._run(root)
            self.assertEqual(second.returncode, 0, second.stdout + second.stderr)
            self.assertIn("kept", second.stdout)
            self.assertEqual(C.load_config(cfg_path)["limits"]["max_roll"], 0.05)
            listing2 = sorted(os.path.relpath(os.path.join(d, f), root)
                              for d, _, fs in os.walk(root) for f in fs)
            self.assertEqual(listing1, listing2)
            with open(unit) as f:
                self.assertEqual(f.read(), unit_text)
            self.assertFalse(any("__pycache__" in p or p.endswith(".pyc") for p in listing2))
            self.assertFalse(any(p.startswith("opt/gesture-cine/src/tests") for p in listing2))
        finally:
            shutil.rmtree(root)


if __name__ == "__main__":
    unittest.main(verbosity=2)
