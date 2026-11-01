"""
Tests of the battery fail-safe: levels and actions on discharge (numpy sweep), a latch with
hysteresis, estimation from voltage, telemetry timeout, integration into MobileNode
(prohibition of ORBIT/ROCKET, interruption of a mode, landing at critical charge).
Run: PYTHONPATH=. python3 tests/test_battery_failsafe.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import copy
import unittest

import numpy as np

from communication_real_world.device_profile import DeviceProfile, load_profile
from communication_real_world.failsafe import BatteryFailSafe, BatteryLevel, FailSafeAction
from simulator.mobile_node import MobileNode
from simulator.physics import MASS, G


class TestBatteryFailSafe(unittest.TestCase):
    def setUp(self):
        self.fpv = load_profile("fpv_f405")     # low 30 / critical 15 / dangerous 35 / hyst 5
        self.neo2 = load_profile("neo2")        # low 30 / critical 15 / dangerous 40 / hyst 5

    def test_unknown_battery_blocks_dangerous_modes(self):
        fs = BatteryFailSafe(self.fpv)
        self.assertEqual(fs.level, BatteryLevel.UNKNOWN)
        self.assertEqual(fs.decision.action, FailSafeAction.BLOCK_DANGEROUS)
        self.assertFalse(fs.is_mode_allowed("ORBIT"))
        self.assertFalse(fs.is_mode_allowed("ROCKET"))
        self.assertTrue(fs.is_mode_allowed("DRONY"))
        self.assertTrue(fs.is_mode_allowed("FOLLOW"))
        ok, reason = fs.check_mode("ORBIT")
        self.assertFalse(ok)
        self.assertIn("prohibited", reason)

    def test_discharge_sweep(self):
        fs = BatteryFailSafe(self.fpv)
        policy = self.fpv.battery
        pcts = np.linspace(100.0, 0.0, 201)          # step 0.5 %
        severity, allowed, actions = [], [], []
        for pct in pcts:
            d = fs.update(percent=float(pct), dt=0.1)
            severity.append(BatteryLevel.SEVERITY[d.level])
            allowed.append(d.dangerous_allowed)
            actions.append(d.action)
        severity, allowed = np.array(severity), np.array(allowed)
        self.assertTrue(np.all(np.diff(severity) >= 0), "the alarm level must not decrease as the battery discharges")
        expected_sev = np.where(pcts <= policy.critical_percent, 2,
                                np.where(pcts <= policy.low_warning_percent, 1, 0))
        np.testing.assert_array_equal(severity, expected_sev)
        np.testing.assert_array_equal(allowed, pcts >= policy.dangerous_mode_min_percent)
        actions = np.array(actions)
        self.assertTrue(np.all(actions[pcts > policy.dangerous_mode_min_percent] == FailSafeAction.NONE))
        band = (pcts < policy.dangerous_mode_min_percent) & (pcts > policy.low_warning_percent)
        self.assertTrue(np.all(actions[band] == FailSafeAction.BLOCK_DANGEROUS))
        low = (pcts <= policy.low_warning_percent) & (pcts > policy.critical_percent)
        self.assertTrue(np.all(actions[low] == FailSafeAction.WARN))
        self.assertTrue(np.all(actions[pcts <= policy.critical_percent] == FailSafeAction.LAND))
        # critical charge: all modes are prohibited, not only the dangerous ones
        self.assertFalse(fs.decision.flight_allowed)
        self.assertFalse(fs.is_mode_allowed("DRONY"))

    def test_hysteresis_prevents_flapping(self):
        fs = BatteryFailSafe(self.fpv)
        thr, hyst = self.fpv.battery.dangerous_mode_min_percent, self.fpv.battery.hysteresis_percent
        self.assertTrue(fs.update(percent=50.0).dangerous_allowed)
        self.assertFalse(fs.update(percent=thr - 1.0).dangerous_allowed)
        self.assertTrue(fs.is_latched)
        noisy = thr + 2.0 * np.sin(np.linspace(0.0, 20.0 * np.pi, 400))   # 33…37 % around the threshold
        results = np.array([fs.update(percent=float(v), dt=0.05).dangerous_allowed for v in noisy])
        self.assertFalse(results.any(), "noise around the threshold must not lift the prohibition")
        self.assertFalse(fs.update(percent=thr + hyst - 0.1).dangerous_allowed)
        self.assertTrue(fs.update(percent=thr + hyst).dangerous_allowed)      # threshold + hysteresis
        self.assertFalse(fs.is_latched)
        self.assertLessEqual(len(fs.events), 5, "chatter produced extra events")

    def test_percent_estimated_from_voltage(self):
        fs = BatteryFailSafe(self.fpv)
        d = fs.update(cell_voltage=3.75)
        self.assertTrue(d.estimated)
        self.assertAlmostEqual(d.percent, 50.0, places=6)
        self.assertEqual(d.level, BatteryLevel.OK)
        self.assertTrue(d.dangerous_allowed)
        d = fs.update(pack_voltage=4 * 3.55, cell_count=4)     # 3.55 V → ~21 % and below vbat_warning
        self.assertEqual(d.level, BatteryLevel.LOW)
        self.assertEqual(d.action, FailSafeAction.WARN)
        self.assertFalse(d.dangerous_allowed)
        d = fs.update(cell_voltage=3.40)                        # vbat_min → critical
        self.assertEqual(d.level, BatteryLevel.CRITICAL)
        self.assertEqual(d.action, FailSafeAction.LAND)
        d = fs.update(pack_voltage=15.0)                        # the cell count is unknown → UNKNOWN
        self.assertEqual(d.level, BatteryLevel.UNKNOWN)

    def test_worst_of_percent_and_voltage(self):
        fs = BatteryFailSafe(self.fpv)
        d = fs.update(percent=80.0, cell_voltage=3.30)
        self.assertEqual(d.level, BatteryLevel.CRITICAL)
        self.assertFalse(d.estimated)
        self.assertEqual(d.action, FailSafeAction.LAND)
        d = fs.update(percent=20.0, cell_voltage=4.0)
        self.assertEqual(d.level, BatteryLevel.LOW)

    def test_telemetry_timeout(self):
        fs = BatteryFailSafe(self.fpv)                          # telemetry_timeout_s = 2.0
        self.assertTrue(fs.update(percent=90.0).dangerous_allowed)
        self.assertEqual(fs.tick(1.0).level, BatteryLevel.OK)
        d = fs.tick(1.5)
        self.assertEqual(d.level, BatteryLevel.UNKNOWN)
        self.assertFalse(d.dangerous_allowed)
        self.assertIn("stale", d.reason)
        d = fs.update(percent=90.0)
        self.assertEqual(d.level, BatteryLevel.OK)
        self.assertTrue(d.dangerous_allowed)                    # the timeout does not arm the latch

    def test_neo2_requires_operator_input(self):
        fs = BatteryFailSafe(self.neo2)
        self.assertFalse(fs.is_mode_allowed("ORBIT"))
        self.assertTrue(fs.update(percent=45.0).dangerous_allowed)
        self.assertFalse(fs.update(percent=39.0).dangerous_allowed)
        self.assertTrue(fs.is_mode_allowed("DRONY") and fs.is_mode_allowed("FOLLOW"))
        self.assertIsNone(fs.update(cell_voltage=4.0).percent)  # the Neo 2 has no voltage curve

    def test_unknown_policy_allow(self):
        data = copy.deepcopy(self.fpv.raw)
        data["failsafe"]["unknown_battery"] = "ALLOW"
        profile = DeviceProfile.from_dict(data, source="test")
        fs = BatteryFailSafe(profile)
        self.assertEqual(fs.level, BatteryLevel.UNKNOWN)
        self.assertTrue(fs.decision.dangerous_allowed)
        self.assertEqual(fs.decision.action, FailSafeAction.NONE)


class TestMobileNodeFailSafe(unittest.TestCase):
    """Integration of the fail-safe into the Mobile Node FSM (string gestures, as in system_integration_test)."""

    def setUp(self):
        self.fpv = load_profile("fpv_f405")

    @staticmethod
    def sensor(percent=None, z=5.0):
        data = {'pos': np.array([0.0, 0.0, z]), 'noise_level': 0.02}
        if percent is not None:
            data['battery'] = {'percent': percent}
        return data

    def enter_command_mode(self, node, percent):
        for _ in range(35):                                     # left fist >= 3 s
            node.process(0.1, self.sensor(percent), visual_input='left_fist')
        self.assertEqual(node.vision_processor.state, "COMMAND_READY")

    def test_orbit_blocked_at_low_battery(self):
        node = MobileNode(target_altitude=5.0, profile=self.fpv)
        self.enter_command_mode(node, 20)
        result = node.process(0.1, self.sensor(20), visual_input='right_hand_circle')
        self.assertEqual(result['type'], 'FAILSAFE_EVENT')
        self.assertEqual((result['event'], result['mode']), ('BLOCK_DANGEROUS', 'ORBIT'))
        self.assertEqual(result['level'], BatteryLevel.LOW)
        self.assertNotEqual(node.state, node.ACTION_MODE)
        self.assertIsNone(node.current_action)
        self.assertEqual(len(node.failsafe_events), 1)

    def test_orbit_allowed_at_high_battery(self):
        node = MobileNode(target_altitude=5.0, profile=self.fpv)
        self.enter_command_mode(node, 80)
        self.assertIsNone(node.process(0.1, self.sensor(80), visual_input='right_hand_circle'))
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'ORBIT'))
        self.assertEqual(node.process(0.1, self.sensor(80)), {'type': 'SET_ACTION', 'action': 'ORBIT'})
        self.assertEqual(node.failsafe_events, [])

    def test_rocket_aborted_when_battery_drops(self):
        node = MobileNode(target_altitude=5.0, profile=self.fpv)
        self.enter_command_mode(node, 80)
        node.process(0.1, self.sensor(80), visual_input='right_hand_vertical')
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'ROCKET'))
        self.assertEqual(node.process(0.1, self.sensor(80)), {'type': 'SET_THRUST', 'value': 25.0})
        result = node.process(0.1, self.sensor(30))
        self.assertEqual((result['type'], result['event'], result['mode']),
                         ('FAILSAFE_EVENT', 'ABORT_DANGEROUS', 'ROCKET'))
        self.assertEqual(node.state, node.COMMAND_MODE)
        self.assertIsNone(node.current_action)

    def test_critical_battery_forces_landing_and_recovers(self):
        node = MobileNode(target_altitude=5.0, profile=self.fpv)
        self.enter_command_mode(node, 80)
        node.process(0.1, self.sensor(80), visual_input='right_hand_vertical')
        result = node.process(0.1, self.sensor(10))
        self.assertEqual((result['type'], result['action']), ('SET_ACTION', 'LAND'))
        self.assertEqual(node.state, node.FAILSAFE_LAND)
        result = node.process(0.1, self.sensor(10), visual_input='left_fist')   # gestures are ignored
        self.assertEqual(result['type'], 'SET_THRUST')
        self.assertLess(result['value'], MASS * G)                               # thrust below hover
        self.assertEqual(node.state, node.FAILSAFE_LAND)
        result = node.process(0.1, self.sensor(16))                              # LOW — continue landing
        self.assertEqual(result['type'], 'SET_THRUST')
        result = node.process(0.1, self.sensor(90))                              # the battery was replaced
        self.assertEqual((result['type'], result['event']), ('FAILSAFE_EVENT', 'FAILSAFE_RECOVERED'))
        self.assertEqual(node.state, node.IDLE)
        events = [e['event'] for e in node.failsafe_events]
        self.assertEqual(events, ['FAILSAFE_LAND', 'FAILSAFE_RECOVERED'])

    def test_no_telemetry_blocks_dangerous_but_not_drony(self):
        node = MobileNode(target_altitude=5.0, profile=self.fpv)
        self.enter_command_mode(node, None)
        result = node.process(0.1, self.sensor(None), visual_input='right_hand_vertical')
        self.assertEqual((result['type'], result['event'], result['level']),
                         ('FAILSAFE_EVENT', 'BLOCK_DANGEROUS', BatteryLevel.UNKNOWN))
        self.enter_command_mode(node, None)
        self.assertIsNone(node.process(0.1, self.sensor(None), visual_input='right_hand_diagonal'))
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'DRONY'))

    def test_without_profile_behaviour_unchanged(self):
        node = MobileNode(target_altitude=5.0)
        self.assertIsNone(node.failsafe)
        self.enter_command_mode(node, 5)
        self.assertIsNone(node.process(0.1, self.sensor(5), visual_input='right_hand_circle'))
        self.assertEqual((node.state, node.current_action), (node.ACTION_MODE, 'ORBIT'))
        self.assertEqual(node.failsafe_events, [])

    def test_battery_field_variants(self):
        self.assertEqual(MobileNode._battery_from_sensor_data({'battery': 55}), {'percent': 55.0})
        self.assertEqual(MobileNode._battery_from_sensor_data({'battery_percent': 55, 'battery_voltage': 15.1}),
                         {'percent': 55, 'pack_voltage': 15.1})
        self.assertEqual(MobileNode._battery_from_sensor_data(
            {'battery': {'voltage': 15.1, 'cell_count': 4, 'cell_voltage': 3.77}}),
            {'pack_voltage': 15.1, 'cell_voltage': 3.77, 'cell_count': 4})
        self.assertIsNone(MobileNode._battery_from_sensor_data({'pos': np.zeros(3)}))
        self.assertIsNone(MobileNode._battery_from_sensor_data(None))


if __name__ == "__main__":
    unittest.main()
