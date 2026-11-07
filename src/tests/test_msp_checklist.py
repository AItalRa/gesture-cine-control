"""
Tests of the desk-test checklist (msp_bridge/checklist.py) against the flight controller simulator
on a fake clock: Betaflight 2025.12 (values held when frames stop, short frame → 885 µs) and 2026.6
(300 ms fallback, short frame → receiver), a mask mismatch, ARM in the flight controller's mask,
arming during the run, an operator who does not flip the switch, a reset port setup, the report
without identifiers, the command budget of one MSP port, port-name redaction.
Run: PYTHONPATH=. python3 tests/test_msp_checklist.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import io
import re
import tempfile
import unittest

from msp_bridge import messages as M
from msp_bridge.bridge import DEFAULT_SCHEDULE_HZ, MSP_COMMANDS_PER_SECOND_PER_PORT, MspBridge
from msp_bridge.checklist import (CHECKLIST_SCHEDULE_HZ, FAIL, OVERRIDE_ON, PASS, WARN, ChecklistOptions,
                                  DeskChecklist, SimOperator, firmware_line, receiver_order, redact_port)
from msp_bridge.control import OverrideConfig
from msp_bridge.fc_sim import FlightControllerSim, SimConfig
from msp_bridge.transport import LoopbackTransport
from communication_real_world.device_profile import load_profile


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def make_checklist(firmware="2025.12", fc_mask=15, bridge_mask=15, override_aux=6, operator_kw=None,
                   options=None, sim_setup=None, from_profile=False):
    clock = FakeClock()
    host, fc = LoopbackTransport.pair()
    sim = FlightControllerSim(fc, SimConfig.for_firmware(firmware))
    sim.cfg.msp_override_channels_mask = fc_mask
    if override_aux is not None:
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, override_aux - 1, 1800, 2100)
    if sim_setup is not None:
        sim_setup(sim)
    bridge = MspBridge(host, clock=clock, sleep=clock.advance)
    bridge.idle_hook = lambda: (sim.service(), clock.advance(0.001))
    last = {"t": 0.0}
    arm_values = []

    def service():
        sim.service()
        sim.tick(clock.t - last["t"])
        last["t"] = clock.t
        arm_values.append(sim.msp_frame[7])           # what the bridge ever put on the ARM channel (AUX4)

    kwargs = {"mask": bridge_mask}
    if bridge_mask & 0b0100:
        kwargs["failsafe_throttle_us"] = 1000
    cfg = OverrideConfig(arm_channel_indices=(7,), **kwargs)
    if from_profile:                       # as bench does: the profile + ap_hover_throttle read at handshake
        profile = load_profile("fpv_f405")
        cfg = lambda snap: OverrideConfig.from_profile(profile, hover_throttle_us=snap.hover_throttle_us,
                                                       mask=bridge_mask)
    out = io.StringIO()
    op = SimOperator(sim, **(operator_kw or {}))
    opts = options or ChecklistOptions(wait_s=3.0, telemetry_s=1.0)
    chk = DeskChecklist(bridge, cfg, opts, operator=op, out=out, clock=clock, sleep=clock.advance, service=service)
    return chk, sim, out, arm_values


def statuses(chk):
    return {r.key: r.status for r in chk.results}


class TestChecklist2025(unittest.TestCase):
    def setUp(self):
        self.chk, self.sim, self.out, self.arm_values = make_checklist("2025.12")
        self.chk.run()

    def test_all_steps_and_expected_firmware_behaviour(self):
        st = statuses(self.chk)
        self.assertEqual(st, {"link": PASS, "firmware": WARN, "config": PASS, "telemetry": PASS,
                              "override_off": PASS, "override_on": PASS, "release": PASS,
                              "dead_sender": WARN, "short_frame": PASS, "arm": PASS}, self.out.getvalue())
        self.assertEqual(self.chk.overall, WARN)
        self.assertEqual(self.chk.effective_mask, 15)
        self.assertEqual(self.chk.facts["dead_sender"], "held")
        self.assertEqual(self.chk.facts["short_frame"], "rx_min")

    def test_never_arms_and_never_sends_an_arm_value(self):
        self.assertFalse(self.sim.armed)
        self.assertEqual(self.sim.arm_events, [])
        self.assertTrue(all(not 1800 <= v <= 2100 for v in self.arm_values))
        self.assertIn(1275, self.arm_values)          # the ARM channel carried the marker, not 1000/2000

    def test_streaming_stopped_and_switch_left_off(self):
        self.assertFalse(self.chk.ov.is_streaming)
        self.assertFalse(self.sim.override_active)
        self.assertEqual(self.chk.operator.actions.count(OVERRIDE_ON), 3)

    def test_report_has_no_identifiers(self):
        rep = self.chk.report_markdown()
        self.assertNotIn(M.MSP_UID, self.sim.requests_seen)               # the UID is never even asked for
        for secret in ("0035001a", "3034510b", "33363232", "Master 3X"):
            self.assertNotIn(secret.lower(), rep.lower())
        self.assertIsNone(re.search(r"\b\d{1,2}:\d{2}(:\d{2})?\b", rep))   # no time of day
        self.assertIsNone(re.search(r"\b20\d\d-\d\d-\d\d\b", rep))       # no date
        self.assertIn("SPEEDYBEEF405AIO", rep)
        self.assertIn("**WARN**", rep)

    def test_load_inside_one_port_budget(self):
        self.assertLessEqual(sum(DEFAULT_SCHEDULE_HZ.values()) + 50, MSP_COMMANDS_PER_SECOND_PER_PORT)
        self.assertLessEqual(sum(CHECKLIST_SCHEDULE_HZ.values()) + 50, MSP_COMMANDS_PER_SECOND_PER_PORT)
        self.assertIn("planned load with override: 92 MSP commands/s", self.out.getvalue())


class TestChecklist2026(unittest.TestCase):
    def test_300ms_fallback_and_short_frame_with_receiver(self):
        chk, sim, out, _ = make_checklist("2026.6")
        chk.run()
        st = statuses(chk)
        self.assertEqual(chk.overall, PASS, out.getvalue())
        self.assertEqual(st["firmware"], PASS)
        self.assertEqual(st["dead_sender"], PASS)
        ms = int(re.search(r"returned after (\d+) ms", chk.facts["dead_sender"]).group(1))
        self.assertGreaterEqual(ms, 290)
        self.assertLessEqual(ms, 450)
        self.assertEqual(chk.facts["short_frame"], "receiver")

    def test_sim_freshness_rules(self):
        host, fc = LoopbackTransport.pair()
        sim = FlightControllerSim(fc, SimConfig.for_firmware("2026.6"))
        sim.cfg.msp_override_channels_mask = 15
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, 5, 1800, 2100)
        sim.set_override_switch(True)
        self.assertEqual(sim.raw_sample(0), 1500)                        # nothing ever received → receiver
        sim.handle(M.MSP_SET_RAW_RC, M.encode_set_raw_rc([1600, 1400]))
        self.assertEqual((sim.raw_sample(0), sim.raw_sample(1), sim.raw_sample(2)), (1600, 1400, 1000))
        sim.tick(0.29)
        self.assertEqual(sim.raw_sample(0), 1600)
        sim.tick(0.02)
        self.assertEqual(sim.raw_sample(0), 1500)                        # > 300 ms → back to the receiver
        with self.assertRaises(ValueError):
            SimConfig.for_firmware("2024.1")


class TestChecklistHoverThrottle(unittest.TestCase):
    def test_profile_takes_the_fc_hover_throttle(self):
        def hover(sim):
            sim.cfg.ap_hover_throttle = 1320
        chk, sim, out, _ = make_checklist(from_profile=True, sim_setup=hover)
        chk.run()
        self.assertEqual(chk.overall, WARN, out.getvalue())
        self.assertEqual(chk.cfg.failsafe_throttle_us, 1320)
        self.assertEqual(chk.facts["hover_throttle"], "1320 µs (ap_hover_throttle)")
        self.assertIn("neutral-frame throttle (sent if the command source stops): 1320 µs", out.getvalue())

    def test_no_gps_rescue_build_stops_before_streaming(self):
        def no_rescue(sim):
            sim.cfg.ap_hover_throttle = None
        chk, sim, out, _ = make_checklist(from_profile=True, sim_setup=no_rescue)
        chk.run()
        self.assertEqual(statuses(chk)["config"], FAIL)
        self.assertIn("ap_hover_throttle", out.getvalue())
        self.assertEqual(sim.msp_frames_received, 0)


class TestChecklistFaults(unittest.TestCase):
    def test_mask_mismatch_is_measured_and_stops(self):
        chk, sim, out, _ = make_checklist(fc_mask=15, bridge_mask=11)
        chk.run()
        self.assertEqual(statuses(chk)["override_on"], FAIL)
        self.assertEqual(chk.effective_mask, 15)                         # throttle followed the 1100 µs marker
        self.assertEqual(chk.results[-1].key, "stopped")
        self.assertIn("MISMATCH", out.getvalue())
        self.assertFalse(chk.ov.is_streaming)

    def test_arm_channel_in_fc_mask_is_reported_as_danger(self):
        chk, sim, out, arm_values = make_checklist(fc_mask=15 | (1 << 7), bridge_mask=15)
        chk.run()
        self.assertEqual(chk.overall, FAIL)
        self.assertIn("DANGER: the ARM channel [8] follows MSP", out.getvalue())
        self.assertFalse(sim.armed)
        self.assertTrue(all(not 1800 <= v <= 2100 for v in arm_values))

    def test_armed_during_run_aborts(self):
        def setup(sim):
            orig = sim.tick
            def tick(dt):
                orig(dt)
                if sim.msp_frames_received > 60 and not sim.armed:
                    sim.set_receiver(aux4=1900)                          # the pilot arms with the transmitter
            sim.tick = tick
        chk, sim, out, _ = make_checklist(sim_setup=setup)
        chk.run()
        self.assertEqual(chk.overall, FAIL)
        self.assertIn("ARMED", out.getvalue())
        self.assertFalse(chk.ov.is_streaming)
        self.assertEqual(chk.ov.targets[:4], [1500, 1500, 1000, 1500])  # neutral, throttle low before stopping

    def test_operator_never_flips_the_switch(self):
        chk, sim, out, _ = make_checklist(operator_kw={"refuse": (OVERRIDE_ON,)})
        chk.run()
        self.assertEqual(statuses(chk)["override_on"], FAIL)
        self.assertIn("was not seen ON", out.getvalue())

    def test_reset_port_setup_and_missing_override_mode_stop_before_streaming(self):
        def reset_ports(sim):
            sim.cfg.serial_ports = [p for p in sim.cfg.serial_ports if p.function_mask != 64]
        chk, sim, out, _ = make_checklist(sim_setup=reset_ports)
        chk.run()
        self.assertEqual(statuses(chk)["config"], FAIL)
        self.assertIn("looks reset to defaults", out.getvalue())
        self.assertEqual(sim.msp_frames_received, 0)
        chk, sim, out, _ = make_checklist(override_aux=None)
        chk.run()
        self.assertEqual(statuses(chk)["config"], FAIL)
        self.assertEqual(sim.msp_frames_received, 0)

    def test_receiver_off_stops_before_streaming(self):
        def rx_off(sim):
            sim.arming_disable_flags |= 1 << 2                           # RX_FAILSAFE
        chk, sim, out, _ = make_checklist(sim_setup=rx_off)
        chk.run()
        self.assertEqual(statuses(chk)["telemetry"], FAIL)
        self.assertIn("turn the transmitter on", out.getvalue())
        self.assertEqual(sim.msp_frames_received, 0)


class TestHelpers(unittest.TestCase):
    def test_redact_port(self):
        self.assertEqual(redact_port("/dev/cu.usbmodem3462325A33331"), "/dev/cu.usbmodem…")
        self.assertEqual(redact_port("/dev/tty.usbmodem14101"), "/dev/tty.usbmodem…")
        self.assertEqual(redact_port("/dev/cu.usbserial-A50285BI"), "/dev/cu.usbserial-…")
        self.assertEqual(redact_port("/dev/cu.wchusbserial1420"), "/dev/cu.wchusbserial…")
        self.assertEqual(redact_port("/dev/cu.SLAB_USBtoUART"), "/dev/cu.SLAB_USBtoUART…")
        self.assertEqual(redact_port("/dev/serial/by-id/usb-FTDI_FT232R_A50285BI-if00-port0"), "/dev/serial/by-id/…")
        self.assertEqual(redact_port("/dev/ttyUSB0"), "/dev/ttyUSBN")
        self.assertEqual(redact_port("/dev/ttyAMA0"), "/dev/ttyAMAN")
        self.assertEqual(redact_port("COM7"), "COMN")
        self.assertEqual(redact_port("/dev/some-odd-name-123"), "serial port (name not recorded)")
        self.assertEqual(redact_port(None), "unknown")

    def test_receiver_order_and_firmware_line(self):
        rc = M.RcChannels((1600, 1400, 1550, 1150, 1000, 1001))       # ROLL PITCH YAW THROTTLE AUX1 AUX2
        self.assertEqual(receiver_order(rc, M.rcmap_from_string("AETR1234")), [1600, 1400, 1150, 1550, 1000, 1001])
        self.assertEqual(receiver_order(rc, M.rcmap_from_string("TAER1234")), [1150, 1600, 1400, 1550, 1000, 1001])
        self.assertEqual([firmware_line(M.ApiVersion(0, 1, m)) for m in (45, 46, 47, 48, 49)],
                         ["older", "4.5", "2025.12", "2026.6", "2026.12+"])

    def test_arming_flag_names_2026_6(self):
        st = M.FcStatus(0, 0, 0, 0, 0, 0, arming_disable_flags=(1 << 28) | (1 << 29) | (1 << 16))
        self.assertEqual(st.arming_disable_names(M.ApiVersion(0, 1, 48)), ["MSP", "AUTOPILOT", "ARM_SWITCH"])
        self.assertEqual(st.arming_disable_names(M.ApiVersion(0, 1, 47)), ["MSP", "ARM_SWITCH", "BIT29"])


class TestBenchCli(unittest.TestCase):
    def test_bench_checklist_real_time_writes_report(self):
        from msp_bridge import bench
        out = io.StringIO()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "desk_report.md")
            rc = bench.main(["--sim", "--sim-firmware", "2026.6", "--checklist", "--wait", "3",
                             "--telemetry", "1", "--no-short-frame", "--report", path], out=out)
            with open(path, encoding="utf-8") as fh:
                rep = fh.read()
        text = out.getvalue()
        self.assertEqual(rc, 0, text)
        self.assertIn("OVERALL: PASS", text)
        self.assertIn("| port | simulator |", rep)
        self.assertIn("| hover throttle | 1275 µs (ap_hover_throttle) |", rep)
        self.assertIn("| bridge mask | 15 (channels 1, 2, 3, 4) |", rep)
        self.assertNotIn("Master 3X", rep)


if __name__ == "__main__":
    unittest.main(verbosity=1)
