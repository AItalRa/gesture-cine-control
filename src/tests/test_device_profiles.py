"""
Tests of the device profiles profiles/*.json: loading, validation, battery thresholds,
battery estimation from voltage (numpy), consistency with the routing table.
Run: PYTHONPATH=. python3 tests/test_device_profiles.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import copy
import json
import tempfile
import unittest

import numpy as np

from communication_real_world.addressing import Address, DeviceType, RoutingTable
from communication_real_world.device_profile import (
    DeviceProfile, BatteryPolicy, ProfileError, KNOWN_MODES,
    load_profile, load_all_profiles, list_profiles, profiles_dir, validate_profile_dict,
)
from vision_engine.gesture_detector import Gesture


class TestProfilesLoad(unittest.TestCase):
    def test_required_profiles_exist_and_load(self):
        names = list_profiles()
        self.assertTrue({"neo2", "fpv_f405"} <= set(names), names)
        for name in names:
            profile = load_profile(name)
            self.assertEqual(profile.profile_id, name)
            self.assertTrue(profile.display_name)
        self.assertEqual(set(load_all_profiles()), set(names))

    def test_load_by_path(self):
        path = os.path.join(profiles_dir(), "neo2.json")
        self.assertEqual(load_profile(path).profile_id, "neo2")

    def test_known_modes_match_gesture_constants(self):
        self.assertEqual(set(KNOWN_MODES), {Gesture.DRONY, Gesture.ROCKET, Gesture.ORBIT, Gesture.FOLLOW})

    def test_dangerous_modes_and_thresholds(self):
        for name in ("neo2", "fpv_f405"):
            profile = load_profile(name)
            self.assertEqual(set(profile.dangerous_modes), {"ORBIT", "ROCKET"}, name)
            self.assertTrue(profile.is_dangerous("orbit") and profile.is_dangerous("ROCKET"))
            self.assertFalse(profile.is_dangerous("DRONY") or profile.is_dangerous("FOLLOW"))
            policy = profile.battery
            self.assertLess(policy.critical_percent, policy.low_warning_percent)
            self.assertLess(policy.low_warning_percent, policy.dangerous_mode_min_percent)
            self.assertGreater(policy.hysteresis_percent, 0)
            self.assertEqual(profile.failsafe_action("on_critical"), "LAND")
            self.assertEqual(profile.failsafe_action("unknown_battery"), "BLOCK_DANGEROUS")

    def test_neo2_is_closed_platform(self):
        neo2 = load_profile("neo2")
        self.assertEqual(neo2.control_api, "none")
        self.assertEqual(neo2.address, Address(DeviceType.CAMERA_DRONE, 1))
        self.assertEqual(neo2.device_type_name, "camera_drone")
        for cap in ("flight_control_api", "telemetry_api", "battery_telemetry", "mobile_sdk_supported"):
            self.assertFalse(neo2.supports(cap), cap)
        self.assertFalse(neo2.supports("capability_that_does_not_exist"))
        self.assertEqual(neo2.mode_status("ORBIT"), "vendor_app")
        self.assertTrue(neo2.sources and neo2.unverified)       # sources and assumptions are documented

    def test_fpv_f405_is_msp_controlled(self):
        fpv = load_profile("fpv_f405")
        self.assertEqual(fpv.control_api, "msp")
        self.assertEqual(fpv.address, Address(DeviceType.FLIGHT_CONTROLLER, 1))
        self.assertTrue(fpv.supports("flight_control_api") and fpv.supports("battery_telemetry"))
        self.assertTrue(fpv.supports("msp_bridge_implemented"))     # msp_bridge/ is written (2026-11-01)
        self.assertFalse(fpv.supports("msp_bridge_verified_on_hardware"))   # honestly: not verified on the board
        self.assertEqual(fpv.raw["hardware"]["board_name"], "SPEEDYBEEF405AIO")
        # voltages from the Betaflight dump: vbat_min 3.40, vbat_warning 3.60, vbat_full 4.10
        self.assertAlmostEqual(fpv.battery.cell_min_voltage, 3.40)
        self.assertAlmostEqual(fpv.battery.cell_warning_voltage, 3.60)
        self.assertAlmostEqual(fpv.battery.cell_full_voltage, 4.10)

    def test_routes_profiles_consistent(self):
        table = RoutingTable.from_json()
        profiles = load_all_profiles()
        for route in table:
            if route.profile:
                profile = profiles[route.profile]
                dst = Address(route.dst_type, route.dst_number)
                self.assertEqual(profile.address, dst, f"route {route} does not match the profile address")


class TestBatteryPolicyNumpy(unittest.TestCase):
    def setUp(self):
        self.fpv = load_profile("fpv_f405").battery
        self.neo2 = load_profile("neo2").battery

    def test_voltage_curve_monotonic_and_clamped(self):
        volts = np.linspace(3.0, 4.5, 301)
        pct = np.array([self.fpv.percent_from_cell_voltage(v) for v in volts])
        self.assertTrue(np.all(np.diff(pct) >= 0))
        self.assertTrue(np.all(pct[volts <= 3.40] == 0.0))
        self.assertTrue(np.all(pct[volts >= 4.10] == 100.0))
        self.assertTrue(np.all((pct >= 0) & (pct <= 100)))
        self.assertAlmostEqual(self.fpv.percent_from_cell_voltage(3.75), 50.0, places=6)
        self.assertAlmostEqual(self.fpv.percent_from_pack_voltage(4 * 3.75, cell_count=4), 50.0, places=6)
        self.assertIsNone(self.fpv.percent_from_pack_voltage(15.0))   # the cell count is unknown

    def test_voltage_levels_from_betaflight_thresholds(self):
        volts = np.array([3.00, 3.39, 3.40, 3.41, 3.59, 3.60, 3.61, 4.20])
        levels = [self.fpv.level_from_cell_voltage(v) for v in volts]
        self.assertEqual(levels, ["CRITICAL", "CRITICAL", "CRITICAL", "LOW", "LOW", "LOW", "OK", "OK"])

    def test_neo2_has_no_voltage_curve(self):
        self.assertFalse(self.neo2.has_voltage_curve)
        self.assertIsNone(self.neo2.percent_from_cell_voltage(4.0))
        self.assertIsNone(self.neo2.level_from_cell_voltage(4.0))
        self.assertEqual(self.neo2.cell_count, 2)

    def test_policy_validation(self):
        good = BatteryPolicy(low_warning_percent=30, critical_percent=15, dangerous_mode_min_percent=35)
        self.assertEqual(good.validate(), [])
        bad = BatteryPolicy(low_warning_percent=30, critical_percent=40, dangerous_mode_min_percent=35)
        self.assertTrue(any("critical_percent" in e for e in bad.validate()))
        bad_v = BatteryPolicy(30, 15, 35, cell_min_voltage=3.9, cell_warning_voltage=3.6, cell_full_voltage=4.1)
        self.assertTrue(any("increase" in e for e in bad_v.validate()))
        bad_h = BatteryPolicy(30, 15, 98, hysteresis_percent=5)
        self.assertTrue(any("hysteresis" in e for e in bad_h.validate()))


class TestProfileValidation(unittest.TestCase):
    def setUp(self):
        with open(os.path.join(profiles_dir(), "fpv_f405.json"), encoding="utf-8") as fh:
            self.base = json.load(fh)
        self.assertEqual(validate_profile_dict(self.base), [])

    def _mutated(self, **changes):
        data = copy.deepcopy(self.base)
        for dotted, value in changes.items():
            target = data
            keys = dotted.split(".")
            for key in keys[:-1]:
                target = target[key]
            target[keys[-1]] = value
        return data

    def test_rejects_bad_profiles(self):
        cases = {
            "schema_version": self._mutated(schema_version=2),
            "profile_id": self._mutated(profile_id="Bad Name"),
            "thresholds": self._mutated(**{"battery.critical_percent": 50}),
            "unknown mode": self._mutated(dangerous_modes=["ORBIT", "ORBITT"]),
            "capability type": self._mutated(**{"capabilities.gps": "yes"}),
            "address mismatch": self._mutated(address={"type": "camera_drone", "number": 1}),
            "wildcard address": self._mutated(address={"type": "flight_controller", "number": "*"}),
            "control api": self._mutated(control_api="telepathy"),
            "failsafe action": self._mutated(**{"failsafe.on_critical": "PANIC"}),
            "timeout": self._mutated(**{"failsafe.telemetry_timeout_s": -1}),
            "no battery": {k: v for k, v in self.base.items() if k != "battery"},
        }
        for label, data in cases.items():
            errors = validate_profile_dict(data)
            self.assertTrue(errors, f"error not detected: {label}")
            with self.assertRaises(ProfileError, msg=label):
                DeviceProfile.from_dict(data, source=label)
        self.assertTrue(validate_profile_dict("not a dict"))

    def test_from_dict_builds_profile(self):
        profile = DeviceProfile.from_dict(self.base, source="fpv_f405")
        self.assertIsInstance(profile.battery, BatteryPolicy)
        self.assertEqual(profile.dangerous_modes, ("ORBIT", "ROCKET"))
        self.assertEqual(profile.telemetry_timeout_s, 2.0)

    def test_missing_and_mismatched_files(self):
        with self.assertRaises(ProfileError):
            load_profile("no_such_profile")
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "other.json")
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(self.base, fh)                 # profile_id inside = fpv_f405 ≠ file name
            with self.assertRaises(ProfileError):
                load_profile("other", directory=tmp)
            self.assertEqual(load_profile(path).profile_id, "fpv_f405")   # by path — allowed
            with open(os.path.join(tmp, "broken.json"), "w", encoding="utf-8") as fh:
                fh.write("{ not json")
            with self.assertRaises(ProfileError):
                load_profile("broken", directory=tmp)
            self.assertEqual(list_profiles(tmp), ["broken", "other"])
        self.assertEqual(list_profiles(os.path.join(tmp, "missing")), [])


if __name__ == "__main__":
    unittest.main()
