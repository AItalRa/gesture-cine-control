"""
Tests of the CRSF link for path A (crsf/): codec on reference frames (TBS spec, Betaflight unit tests),
Betaflight rate maths, the safety layer (never arm, limits, watchdog, telemetry gates) and the gesture adapter.
Synthetic data only, no hardware. Run: PYTHONPATH=. python3 tests/test_crsf.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import json
import random
import unittest

import numpy as np

from crsf import protocol as P
from crsf import trainer as T
from crsf.rates import AUTHOR_RATES, AxisRates, BetaflightRates
from crsf.link import (CrsfConfigError, CrsfLinkConfig, CrsfRcController, ELRS_ARM_CHANNEL_INDEX,
                       STATE_ACTIVE, STATE_NEUTRAL, STATE_STOPPED, config_from_profile)
from crsf.gesture_rc import (EV_ACCEPTED, EV_DONE, EV_INTERRUPTED, EV_PILOT_LAND, EV_REFUSED, EV_TRACK_LOST,
                             EV_VISION_LOST, GestureRcAdapter, ManeuverParams, limits_from_motion, make_link)
from communication_real_world.device_profile import load_profile
from msp_bridge.control import ArmAttemptError
from msp_bridge.messages import BOX_ARM, ModeRange
from simulator.motion_limits import NEO2_FLIGHT_P95, NEO2_NEAR_PERSON

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
VECTORS_PATH = os.path.join(SRC, "crsf", "test_vectors.json")
ANDROID_VECTORS_PATH = os.path.join(SRC, "..", "android", "app", "src", "test", "resources", "crsf_test_vectors.json")
with open(VECTORS_PATH, encoding="utf-8") as _fh:
    VECTORS = json.load(_fh)


def crc8_bitwise(data: bytes, poly: int) -> int:
    """Independent reference: the bit-by-bit form of Betaflight common/crc.c crc8_calc."""
    crc = 0
    for a in data:
        crc ^= a
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def bf_us_float32(ticks: int) -> float:
    """Betaflight crsfReadRawRC in float32, as the FC computes it."""
    return float(np.float32(P.BETAFLIGHT_SCALE) * np.float32(ticks) + np.float32(881.0))


# Spec table rows copied by hand from crsf.md ("CRC" section), first and last row.
SPEC_CRC_D5_ROW0 = [0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54, 0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D]
SPEC_CRC_D5_ROW15 = [0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0, 0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9]
SPEC_CRC_BA_ROW0 = [0x00, 0xBA, 0xCE, 0x74, 0x26, 0x9C, 0xE8, 0x52, 0x4C, 0xF6, 0x82, 0x38, 0x6A, 0xD0, 0xA4, 0x1E]
SPEC_CRC_BA_ROW15 = [0x5A, 0xE0, 0x94, 0x2E, 0x7C, 0xC6, 0xB2, 0x08, 0x16, 0xAC, 0xD8, 0x62, 0x30, 0x8A, 0xFE, 0x44]


# ============================================================================= codec
class TestCrc(unittest.TestCase):
    def test_tables_match_spec_rows(self):
        self.assertEqual(list(P.CRC8_D5_TABLE[:16]), SPEC_CRC_D5_ROW0)
        self.assertEqual(list(P.CRC8_D5_TABLE[240:]), SPEC_CRC_D5_ROW15)
        self.assertEqual(list(P.CRC8_BA_TABLE[:16]), SPEC_CRC_BA_ROW0)
        self.assertEqual(list(P.CRC8_BA_TABLE[240:]), SPEC_CRC_BA_ROW15)

    def test_table_matches_bitwise(self):
        rng = random.Random(1)
        for _ in range(200):
            data = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 40)))
            self.assertEqual(P.crc8_d5(data), crc8_bitwise(data, 0xD5))
            self.assertEqual(P.crc8_ba(data), crc8_bitwise(data, 0xBA))

    def test_same_crc_as_msp_v2(self):
        from msp_bridge import codec as C
        data = bytes(range(50))
        self.assertEqual(P.crc8_d5(data), C.crc8_dvb_s2_update(0, data))


class TestReferenceFrames(unittest.TestCase):
    def test_command_frames(self):
        for v in VECTORS["command_frames"]:
            raw = bytes.fromhex(v["hex"])
            with self.subTest(v["name"]):
                f = P.parse_frame(raw)
                self.assertEqual((f.type, f.dest, f.origin), (P.FRAMETYPE_COMMAND, v["dest"], v["origin"]))
                self.assertEqual(f.payload[0], v["command_id"])
                self.assertEqual(f.payload[1:-1].hex().upper(), v["command_payload_hex"])
                self.assertEqual(raw[-1], v["frame_crc"])
                self.assertEqual(f.payload[-1], v["command_crc"])
                self.assertTrue(P.command_crc_ok(f))
                built = P.build_command_frame(v["dest"], v["origin"], v["command_id"],
                                              bytes.fromhex(v["command_payload_hex"]))
                self.assertEqual(built, raw)
                self.assertEqual(f.to_bytes(), raw)
                broken = bytearray(raw)
                broken[-2] ^= 0x01                         # command CRC wrong, frame CRC fixed up
                broken[-1] = P.crc8_d5(bytes(broken[2:-1]))
                self.assertFalse(P.command_crc_ok(P.parse_frame(bytes(broken))))

    def test_baud_negotiation_payload(self):
        v = [x for x in VECTORS["command_frames"] if x["name"] == "baud_negotiation_2M"][0]
        payload = bytes.fromhex(v["command_payload_hex"])
        self.assertEqual(int.from_bytes(payload[2:6], "big"), 2_000_000)   # big-endian u32 baud

    def test_betaflight_captured_rc_frames(self):
        for v in VECTORS["rc_frames"]:
            raw = bytes.fromhex(v["hex"])
            with self.subTest(v["name"]):
                f = P.parse_frame(raw)
                self.assertEqual(f.sync, P.ADDRESS_BROADCAST)
                self.assertEqual(raw[1], P.RC_PAYLOAD_SIZE + 2)          # 0x18
                ticks, status = P.decode_rc_channels(f)
                self.assertIsNone(status)
                self.assertEqual(ticks[:4], v["ticks_first4"])
                if "betaflight_us_first4_truncated" in v:
                    got = [int(bf_us_float32(t)) for t in ticks[:4]]
                    self.assertEqual(got, v["betaflight_us_first4_truncated"])
                    self.assertEqual([int(P.ticks_to_us_betaflight(t)) for t in ticks[:4]],
                                     v["betaflight_us_first4_truncated"])
                self.assertEqual(P.build_frame(P.FRAMETYPE_RC_CHANNELS_PACKED, P.pack_channels(ticks),
                                               sync=P.ADDRESS_BROADCAST), raw)

    def test_betaflight_bit_layout(self):
        for v in VECTORS["rc_payloads"]:
            payload = bytes.fromhex(v["payload_hex"])
            self.assertEqual(P.unpack_channels(payload), v["ticks"])
            self.assertEqual(P.pack_channels(v["ticks"]), payload)

    def test_derived_vectors_are_reproducible(self):
        for v in VECTORS["link_statistics"]:
            ls = P.LinkStatistics(**v["fields"])
            raw = bytes.fromhex(v["hex"])
            self.assertEqual(ls.to_frame(), raw)
            self.assertEqual(raw[-1], crc8_bitwise(raw[2:-1], 0xD5))
            self.assertEqual(P.LinkStatistics.from_payload(P.parse_frame(raw).payload), ls)
        for v in VECTORS["us_frames"]:
            raw = bytes.fromhex(v["hex"])
            self.assertEqual(P.build_rc_channels_frame(v["channels_us"]), raw)
            ticks, _ = P.decode_rc_channels(P.parse_frame(raw))
            self.assertEqual(ticks[0], 992)
            self.assertEqual(ticks[2], 192)
        for v in VECTORS["sbus_frames"]:
            raw = bytes.fromhex(v["hex"])
            self.assertEqual(T.decode_sbus(raw), v["ticks"])
            failsafe = bool(v.get("flags", 0) & T.SBUS_FLAG_FAILSAFE)
            self.assertEqual(T.encode_sbus([] if failsafe else v["ticks"][:4], failsafe=failsafe), raw)
            if "edgetx_trainer_values_first4" in v:
                self.assertEqual([T.edgetx_trainer_value(t) for t in v["ticks"][:4]], v["edgetx_trainer_values_first4"])
        for v in VECTORS["backpack_set_ptr"]:
            self.assertEqual(T.encode_set_ptr(v["ticks"]), bytes.fromhex(v["hex"]))

    def test_android_copy_identical(self):
        if not os.path.exists(ANDROID_VECTORS_PATH):
            self.skipTest("no Kotlin copy of the vectors")
        with open(ANDROID_VECTORS_PATH, encoding="utf-8") as fh:
            self.assertEqual(json.load(fh), VECTORS)


class TestChannels(unittest.TestCase):
    def test_pack_roundtrip_random(self):
        rng = random.Random(7)
        for _ in range(300):
            ticks = [rng.randrange(2048) for _ in range(16)]
            payload = P.pack_channels(ticks)
            self.assertEqual(len(payload), 22)
            self.assertEqual(P.unpack_channels(payload), ticks)

    def test_pack_rejects(self):
        with self.assertRaises(P.CrsfError):
            P.pack_channels([992] * 15)
        with self.assertRaises(P.CrsfError):
            P.pack_channels([2048] + [992] * 15)
        with self.assertRaises(P.CrsfError):
            P.unpack_channels(b"\x00" * 21)

    def test_us_ticks_reference_points(self):
        self.assertEqual(P.us_to_ticks(1500), 992)
        # 988 µs → 172.8 → 173: the same value EdgeTX sends at −100 % (992 + (−1024·4)/5 in C = 173)
        self.assertEqual(P.us_to_ticks(988), 173)
        self.assertEqual(P.us_to_ticks(2012), 1811)
        self.assertEqual(P.us_to_ticks(500), 173)        # clamped to 988 µs: never E.Limits values
        self.assertEqual(P.us_to_ticks(2500), 1811)
        self.assertEqual(P.ticks_to_us(992), 1500.0)
        self.assertEqual(P.ticks_to_us(172), 987.5)

    def test_betaflight_reads_what_we_send(self):
        """For every µs in 988..2012, Betaflight's float32 decode of our ticks is within 1.3 µs (its scale/offset
        differ from the spec's 5/8 and 880 by up to ~1 µs, plus ≤ 0.31 µs of tick rounding)."""
        worst = 0.0
        for us in range(988, 2013):
            got = bf_us_float32(P.us_to_ticks(us))
            worst = max(worst, abs(got - us))
            self.assertLess(abs(P.ticks_to_us(P.us_to_ticks(us)) - us), 0.32)
        self.assertLess(worst, 1.3)

    def test_status_byte_frame_like_edgetx(self):
        raw = P.build_rc_channels_frame([1500] * 16, status=0)
        self.assertEqual(raw[1], 25)                     # EdgeTX createCrossfireChannelsFrame: length 25
        ticks, status = P.decode_rc_channels(P.parse_frame(raw))
        self.assertEqual(status, 0)
        self.assertEqual(ticks, [992] * 16)
        self.assertEqual(P.build_rc_channels_frame([1500] * 16)[1], 24)


class TestTelemetryFrames(unittest.TestCase):
    def test_link_statistics_fields(self):
        ls = P.LinkStatistics(87, 92, 99, -3, 1, 5, 4, 70, 100, 6)
        f = P.parse_frame(ls.to_frame())
        back = P.LinkStatistics.from_payload(f.payload)
        self.assertEqual(back, ls)
        self.assertEqual(back.up_snr, -3)
        self.assertEqual(back.up_rssi_dbm, -87)
        self.assertEqual(back.up_rf_power_mw, 500)
        self.assertEqual(P.LinkStatistics(60, 0, 0, 0, 0, 0, 8, 0, 0, 0).up_rf_power_mw, 50)
        self.assertIsNone(P.LinkStatistics(60, 0, 0, 0, 0, 0, 9, 0, 0, 0).up_rf_power_mw)
        with self.assertRaises(P.CrsfError):
            P.LinkStatistics(0, 0, 0, 200, 0, 0, 0, 0, 0, 0).to_payload()

    def test_flight_mode(self):
        f = P.parse_frame(P.build_frame(P.FRAMETYPE_FLIGHT_MODE, b"ANGL*\x00"))
        self.assertEqual(P.decode_flight_mode(f), "ANGL*")

    def test_timing_correction_roundtrip(self):
        raw = P.build_timing_correction(4000.0, -12.3)
        f = P.parse_frame(raw)
        self.assertEqual((f.dest, f.origin), (P.ADDRESS_RADIO, P.ADDRESS_TX_MODULE))
        self.assertEqual(f.payload[0], 0x10)
        self.assertEqual(f.payload[1:5], (40000).to_bytes(4, "big"))   # 100 ns units, big-endian
        tc = P.decode_timing_correction(f)
        self.assertAlmostEqual(tc.interval_us, 4000.0)
        self.assertAlmostEqual(tc.offset_us, -12.3)


class TestStreamParser(unittest.TestCase):
    def frames(self):
        return [P.build_rc_channels_frame([1500 + i] * 16) for i in range(5)] + \
               [P.LinkStatistics(50, 0, 100, 10, 0, 7, 3, 50, 100, 8).to_frame(),
                bytes.fromhex(VECTORS["command_frames"][0]["hex"])]

    def test_split_and_garbage(self):
        frames = self.frames()
        stream = b"\x55\xC8\xFF" + b"".join(frames[:3]) + b"\x00\x01" + b"".join(frames[3:])
        parser = P.StreamParser()
        out = []
        for i in range(0, len(stream), 5):
            out += parser.feed(stream[i:i + 5])
        self.assertEqual([f.to_bytes() for f in out], frames)
        self.assertEqual(parser.frames, len(frames))

    def test_corrupted_frame_does_not_hide_next(self):
        frames = self.frames()
        bad = bytearray(frames[1])
        bad[10] ^= 0x40
        stream = frames[0] + bytes(bad) + frames[2]
        out = P.StreamParser().feed(stream)
        self.assertEqual([f.to_bytes() for f in out], [frames[0], frames[2]])

    def test_random_noise_never_crashes(self):
        rng = random.Random(3)
        parser = P.StreamParser()
        good = self.frames()
        found = 0
        for _ in range(200):
            noise = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 30)))
            frame = rng.choice(good)
            found += sum(1 for f in parser.feed(noise + frame) if f.to_bytes() == frame)
        self.assertGreaterEqual(found, 190)

    def test_accept_sync_and_gap(self):
        frame = P.build_rc_channels_frame([1500] * 16)
        parser = P.StreamParser(accept_sync=[P.SYNC_BYTE], gap_timeout_s=0.002)
        self.assertEqual(parser.feed(frame[:10], now=0.0), [])
        self.assertEqual(parser.feed(frame[10:], now=0.010), [])     # pause > gap: the half frame is dropped
        self.assertEqual(len(parser.feed(frame, now=0.011)), 1)
        bcast = P.build_rc_channels_frame([1500] * 16, sync=0x00)
        self.assertEqual(parser.feed(bcast, now=0.012), [])

    def test_frame_size_limits(self):
        P.build_frame(0x7F, b"\x00" * 60)                 # length 62: max allowed
        with self.assertRaises(P.CrsfError):
            P.build_frame(0x7F, b"\x00" * 61)
        with self.assertRaises(P.CrsfError):
            P.parse_frame(bytes([0xC8, 1, 0x16]) + b"\x00")
        raw = bytearray(P.build_rc_channels_frame([1500] * 16))
        raw[-1] ^= 1
        with self.assertRaises(P.CrsfError):
            P.parse_frame(bytes(raw))

    def test_airtime(self):
        # a 26-byte RC frame at 420 kbaud (Betaflight CRSF_BAUDRATE) ≈ 0.62 ms
        self.assertAlmostEqual(P.frame_airtime_s(26, 420000), 26 * 10 / 420000)


# ============================================================================= rates
class TestRates(unittest.TestCase):
    def test_actual_rates_values(self):
        roll = AUTHOR_RATES.roll
        self.assertEqual(roll.rate_dps(0.0), 0.0)
        self.assertAlmostEqual(roll.rate_dps(1.0), 670.0)
        # hand calculation: 0.5·70 + 600·0.5·(0.5⁵·0.5 + 0.5·0.5) = 114.6875
        self.assertAlmostEqual(roll.rate_dps(0.5), 114.6875)
        self.assertAlmostEqual(roll.rate_dps(-0.5), -114.6875)
        self.assertAlmostEqual(AUTHOR_RATES.yaw.center_dps, 90.0)

    def test_inverse(self):
        for ax in (AUTHOR_RATES.roll, AUTHOR_RATES.yaw, AxisRates(7, 0, 67), AxisRates(10, 100, 10)):
            xs = np.linspace(-1, 1, 41)
            vals = [ax.rate_dps(x) for x in xs]
            self.assertTrue(all(b >= a for a, b in zip(vals, vals[1:])))
            for x in xs:
                self.assertAlmostEqual(ax.deflection_for_rate(ax.rate_dps(x)), x, places=6)

    def test_tilt(self):
        r = AUTHOR_RATES
        self.assertAlmostEqual(r.tilt_deg("roll", 1.0), 75.0)
        x = r.deflection_for_tilt("pitch", 5.8)
        self.assertAlmostEqual(r.tilt_deg("pitch", x), 5.8, places=6)
        self.assertTrue(0.25 < x < 0.4)                  # expo makes small tilts need a sizeable stick
        self.assertEqual(r.deflection_for_tilt("roll", 200), 1.0)
        with self.assertRaises(ValueError):
            r.deflection_for_tilt("yaw", 5)

    def test_deadband(self):
        r = AUTHOR_RATES
        self.assertEqual(r.us_for_deflection("roll", 0.0), 1500)
        self.assertEqual(r.us_for_deflection("roll", 1.0), 2000)
        self.assertEqual(r.deflection_for_us("roll", 1502), 0.0)   # inside deadband 3
        for x in (-1.0, -0.37, 0.01, 0.5, 1.0):
            self.assertAlmostEqual(r.deflection_for_us("yaw", r.us_for_deflection("yaw", x)), x)

    def test_profile_matches_author_rates(self):
        prof = load_profile("fpv_f405")
        self.assertEqual(BetaflightRates.from_profile(prof), AUTHOR_RATES)


# ============================================================================= safety layer
def telemetry(ctrl, now, mode="ANGL", lq=100):
    ctrl.observe(P.parse_frame(P.build_frame(P.FRAMETYPE_FLIGHT_MODE, mode.encode() + b"\x00")), now)
    ctrl.observe(P.parse_frame(P.LinkStatistics(40, 0, lq, 10, 0, 7, 3, 40, 100, 9).to_frame()), now)


def run(ctrl, t0, t1, setpoint=None, tel=True, step=0.005):
    """Loop from t0 to t1, returns the list of (t, frame)."""
    out = []
    t = t0
    while t < t1 - 1e-9:
        if tel:
            telemetry(ctrl, t)
        if setpoint is not None:
            ctrl.set_setpoint(now=t, **setpoint)
        fr = ctrl.next_frame(t)
        if fr is not None:
            out.append((t, fr))
        t += step
    return out


def frame_tilt_deg(frame_bytes: bytes, name: str, rates=AUTHOR_RATES, cm_index=None) -> float:
    """What the FC would make of our bytes: parse → ticks → Betaflight µs → deflection → ANGLE tilt."""
    ticks, _ = P.decode_rc_channels(P.parse_frame(frame_bytes))
    idx = {"roll": 0, "pitch": 1}[name] if cm_index is None else cm_index
    us = bf_us_float32(ticks[idx])
    return rates.tilt_deg(name, rates.deflection_for_us(name, us))


class TestConfig(unittest.TestCase):
    def test_defaults(self):
        cfg = CrsfLinkConfig()
        self.assertEqual(cfg.controlled, ("roll", "pitch", "yaw"))
        self.assertIn(ELRS_ARM_CHANNEL_INDEX, cfg.all_arm_channels)
        self.assertEqual(cfg.require_flight_modes, ("ANGL",))

    def test_profile_arm_channels(self):
        cfg = config_from_profile(load_profile("fpv_f405"))
        self.assertEqual(cfg.all_arm_channels, (4, 7))          # CH5 (ELRS) + AUX4 = channel 8 (author's dump)
        self.assertEqual(cfg.rates, AUTHOR_RATES)

    def test_refusals(self):
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(controlled=("roll", "aux1"))
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(aux_fixed_us={1: 1500})               # AUX1 = CH5 is ARM for ELRS
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(status_byte=P.RC_STATUS_ARMED)
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(controlled=("roll", "pitch", "yaw", "throttle"))   # no hover / fail-safe
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(max_tilt_deg=80)                      # above angle_limit 75
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(rate_hz=10)
        arm = ModeRange(BOX_ARM, 3, 1800, 2100)                  # author's ARM: AUX4 1800–2100
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(arm_ranges=(arm,), aux_fixed_us={4: 1000})
        with self.assertRaises(ArmAttemptError):
            CrsfLinkConfig(arm_ranges=(arm,), disarm_us=1900)    # the disarm value itself would arm
        with self.assertRaises(CrsfConfigError):
            CrsfLinkConfig(controlled=("roll", "pitch", "yaw", "throttle"), hover_throttle_us=1400,
                           failsafe_throttle_us=1450)            # fail-safe above hover


class TestController(unittest.TestCase):
    def make(self, **kw):
        ctrl = CrsfRcController(CrsfLinkConfig(**kw), clock=lambda: 0.0)
        ctrl.start(now=0.0)
        return ctrl

    def test_neutral_until_flight_mode_telemetry(self):
        ctrl = self.make()
        frames = run(ctrl, 0.0, 0.5, setpoint={"roll_deg": 5.0}, tel=False)
        self.assertTrue(all(f[0] == 1500 for _, f in frames))
        self.assertEqual(ctrl.state, STATE_NEUTRAL)
        self.assertEqual(ctrl.status()["gate"], "no flight-mode telemetry")

    def test_active_with_angle_mode_and_rate(self):
        ctrl = self.make()
        frames = run(ctrl, 0.0, 2.0, setpoint={"roll_deg": 5.0, "pitch_deg": -5.0, "yaw_rate_dps": 30.0})
        self.assertEqual(ctrl.state, STATE_ACTIVE)
        self.assertAlmostEqual(len(frames) / 2.0, 50.0, delta=1.0)
        last = frames[-1][1]
        self.assertGreater(last[0], 1500)                       # roll right
        self.assertLess(last[1], 1500)                          # pitch back
        self.assertGreater(last[3], 1500)                       # yaw right
        self.assertEqual(last[2], 1000)                         # throttle not controlled → idle
        self.assertEqual(last[4], 1000)                         # CH5 disarmed

    def test_tilt_limit_end_to_end(self):
        ctrl = self.make()
        run(ctrl, 0.0, 2.0, setpoint={"roll_deg": 40.0, "pitch_deg": -40.0})
        raw = ctrl.next_crsf(2.0) or ctrl.next_crsf(2.02)
        lim = ctrl.config.max_tilt_deg
        self.assertLessEqual(abs(frame_tilt_deg(raw, "roll")), lim + 0.1)
        self.assertGreater(abs(frame_tilt_deg(raw, "roll")), lim - 0.3)
        self.assertLessEqual(abs(frame_tilt_deg(raw, "pitch")), lim + 0.1)

    def test_yaw_limit(self):
        ctrl = self.make()
        frames = run(ctrl, 0.0, 2.0, setpoint={"yaw_rate_dps": -500.0})
        us = frames[-1][1][3]
        r = AUTHOR_RATES
        self.assertAlmostEqual(r.yaw_rate_dps(r.deflection_for_us("yaw", us)), -68.1, delta=0.6)

    def test_slew(self):
        ctrl = self.make()
        frames = run(ctrl, 0.0, 1.0, setpoint={"roll_deg": 5.8})
        rates = [abs(b[1][0] - a[1][0]) / (b[0] - a[0]) for a, b in zip(frames, frames[1:])]
        self.assertLessEqual(max(rates), 1000.0 * 1.05 + 50)    # 1000 µs/s (+ rounding to whole µs)
        self.assertGreater(frames[-1][1][0], 1500)

    def test_watchdog_neutral_hold(self):
        ctrl = self.make()
        run(ctrl, 0.0, 1.0, setpoint={"roll_deg": 5.8})
        frames = run(ctrl, 1.0, 3.0, setpoint=None)             # the source goes silent, telemetry still fine
        self.assertEqual(ctrl.state, STATE_NEUTRAL)
        self.assertIn("command source silent", ctrl.status()["gate"])
        self.assertGreater(len(frames), 90)                     # frames keep coming
        self.assertEqual(frames[-1][1][0], 1500)

    def test_gates(self):
        ctrl = self.make()
        run(ctrl, 0.0, 1.0, setpoint={"roll_deg": 5.8})
        self.assertEqual(ctrl.state, STATE_ACTIVE)
        t = [1.0]

        def frame_with(mode="ANGL", lq=100):
            for _ in range(10):                             # until a frame is due
                telemetry(ctrl, t[0], mode=mode, lq=lq)
                ctrl.set_setpoint(roll_deg=5.8, now=t[0])
                fr = ctrl.next_frame(t[0])
                t[0] += 0.005
                if fr is not None:
                    return fr
            self.fail("no frame")

        for mode in ("ACRO", "HOR", "!FS!", "AIR", "POSH"):
            frame_with(mode)
            self.assertEqual(ctrl.state, STATE_NEUTRAL, mode)
        frame_with("ANGL*")                                 # '*' suffix (disarmed, ready) is accepted
        self.assertEqual(ctrl.state, STATE_ACTIVE)
        frame_with(lq=40)
        self.assertEqual(ctrl.state, STATE_NEUTRAL)
        self.assertIn("LQ", ctrl.status()["gate"])
        # stale telemetry
        ctrl2 = self.make()
        run(ctrl2, 0.0, 0.5, setpoint={"roll_deg": 5.8})
        run(ctrl2, 0.5, 2.0, setpoint={"roll_deg": 5.8}, tel=False)
        self.assertEqual(ctrl2.state, STATE_NEUTRAL)
        self.assertIn("older than", ctrl2.status()["gate"])

    def test_no_telemetry_path_explicit(self):
        ctrl = self.make(require_flight_modes=None, min_link_quality=None)
        run(ctrl, 0.0, 1.0, setpoint={"roll_deg": 5.0}, tel=False)
        self.assertEqual(ctrl.state, STATE_ACTIVE)

    def test_uncontrolled_channel_refused(self):
        ctrl = self.make(controlled=("yaw",))
        with self.assertRaises(CrsfConfigError):
            ctrl.set_setpoint(roll_deg=1.0, now=0.0)
        with self.assertRaises(CrsfConfigError):
            ctrl.set_setpoint(throttle=0.5, now=0.0)

    def test_throttle_window_and_failsafe(self):
        ctrl = self.make(controlled=("roll", "pitch", "yaw", "throttle"), hover_throttle_us=1400,
                         throttle_window_us=80, failsafe_throttle_us=1360)
        frames = run(ctrl, 0.0, 2.0, setpoint={"throttle": 5.0})
        self.assertEqual(frames[-1][1][2], 1480)
        frames = run(ctrl, 2.0, 4.0, setpoint=None)
        self.assertEqual(frames[-1][1][2], 1360)

    def test_never_arms_fuzz(self):
        arm = ModeRange(BOX_ARM, 3, 1800, 2100)
        cfg = CrsfLinkConfig(arm_ranges=(arm,), arm_channel_indices=(7,), aux_fixed_us={2: 1500, 3: 2000},
                             status_byte=0, controlled=("roll", "pitch", "yaw", "throttle"),
                             hover_throttle_us=1450, failsafe_throttle_us=1400)
        ctrl = CrsfRcController(cfg, clock=lambda: 0.0)
        ctrl.start(now=0.0)
        rng = random.Random(11)
        t = 0.0
        n = 0
        for _ in range(3000):
            if rng.random() < 0.9:
                telemetry(ctrl, t, mode=rng.choice(["ANGL", "ANGL", "ACRO"]), lq=rng.randrange(0, 101))
            if rng.random() < 0.8:
                ctrl.set_setpoint(rng.uniform(-90, 90), rng.uniform(-90, 90), rng.uniform(-900, 900),
                                  rng.uniform(-3, 3), now=t)
            raw = ctrl.next_crsf(t)
            if raw is not None:
                n += 1
                ticks, status = P.decode_rc_channels(P.parse_frame(raw))
                self.assertEqual(status & P.RC_STATUS_ARMED, 0)
                for idx in cfg.all_arm_channels:
                    us = P.ticks_to_us(ticks[idx])
                    self.assertLess(us, 1100)
                    self.assertFalse(arm.contains(int(round(bf_us_float32(ticks[idx])))))
                self.assertLessEqual(abs(frame_tilt_deg(raw, "roll")), cfg.max_tilt_deg + 0.1)
                self.assertTrue(1350 <= P.ticks_to_us(ticks[2]) <= 1550)
            t += rng.uniform(0.001, 0.03)
        self.assertGreater(n, 1000)
        self.assertEqual(ctrl.frames_blocked, 0)

    def test_stop(self):
        ctrl = self.make()
        run(ctrl, 0.0, 0.2, setpoint={})
        ctrl.stop(now=0.2)
        self.assertEqual(ctrl.state, STATE_STOPPED)
        self.assertIsNone(ctrl.next_frame(0.5))


# ============================================================================= trainer encoders
class TestTrainer(unittest.TestCase):
    def test_sbus_layout_like_edgetx(self):
        ticks = [172, 992, 1811, 500] + [992] * 12
        fr = T.encode_sbus(ticks)
        self.assertEqual(len(fr), 25)
        self.assertEqual((fr[0], fr[23], fr[24]), (0x0F, 0x00, 0x00))
        self.assertEqual(T.decode_sbus(fr), ticks)
        # EdgeTX sbusProcessFrame: (v − 0x3E0) · 5 / 8, C division
        self.assertEqual([T.edgetx_trainer_value(t) for t in ticks[:4]], [-512, 0, 511, -307])
        self.assertEqual(T.sbus_flags(T.sbus_release_frame()) & T.SBUS_FLAG_FAILSAFE, T.SBUS_FLAG_FAILSAFE)
        self.assertEqual(T.sbus_flags(T.encode_sbus([], frame_lost=True)), T.SBUS_FLAG_FRAME_LOST)
        # 25 bytes × 12 bits (8E2) at 100 kbaud = 3 ms on the wire
        self.assertAlmostEqual(25 * 12 / T.SBUS_BAUD, 0.003)

    def test_sbus_trainer_frame_has_only_sticks(self):
        frame_us = [1600, 1400, 1000, 1550] + [1000] * 12
        fr = T.sbus_trainer_frame(frame_us)
        ticks = T.decode_sbus(fr)
        self.assertEqual(ticks[:4], [P.us_to_ticks(v) for v in frame_us[:4]])
        self.assertEqual(ticks[4:], [992] * 12)            # nothing of the ARM/AUX channels is carried
        self.assertEqual(T.edgetx_trainer_value(ticks[0]), 100)  # +100 µs → trainer +100

    def test_backpack_set_ptr(self):
        from msp_bridge import codec as C
        frame_us = [1600, 1400, 1000, 1550] + [1000] * 12
        raw = T.backpack_trainer_message(frame_us)
        self.assertEqual(raw[:3], b"$X<")
        frames = C.decode_all(raw)
        self.assertEqual(len(frames), 1)
        f = frames[0]
        self.assertEqual(f.cmd, 0x0383)
        self.assertEqual(len(f.payload), 8)                 # 4 sticks × u16, nothing else
        vals = [int.from_bytes(f.payload[i:i + 2], "little") for i in range(0, 8, 2)]
        self.assertEqual(vals, [P.us_to_ticks(v) for v in frame_us[:4]])
        with self.assertRaises(P.CrsfError):
            T.encode_set_ptr([0])                           # E.Limits / garbage values refused
        with self.assertRaises(P.CrsfError):
            T.stick_ticks(frame_us, count=5)

    def test_controller_to_trainer(self):
        ctrl = CrsfRcController(CrsfLinkConfig(require_flight_modes=None, min_link_quality=None), clock=lambda: 0.0)
        ctrl.start(now=0.0)
        frames = run(ctrl, 0.0, 1.0, setpoint={"roll_deg": 5.8, "yaw_rate_dps": -20.0}, tel=False)
        sb = T.decode_sbus(T.sbus_trainer_frame(frames[-1][1]))
        self.assertGreater(T.edgetx_trainer_value(sb[0]), 0)
        self.assertLess(T.edgetx_trainer_value(sb[3]), 0)


# ============================================================================= gesture adapter
class TestGestureAdapter(unittest.TestCase):
    def make(self, **kw):
        cfg_kw = dict(limits_from_motion(NEO2_NEAR_PERSON))
        cfg_kw.update(kw)
        ctrl = CrsfRcController(CrsfLinkConfig(**cfg_kw), clock=lambda: 0.0)
        ctrl.start(now=0.0)
        return GestureRcAdapter(ctrl, clock=lambda: 0.0)

    def loop(self, ad, t0, t1, vision=True, step=0.01):
        frames = []
        t = t0
        while t < t1 - 1e-9:
            telemetry(ad.controller, t)
            if vision:
                ad.note_vision(t)
            raw = ad.tick(t)
            if raw is not None:
                frames.append((t, P.decode_rc_channels(P.parse_frame(raw))[0]))
            t += step
        return frames

    def us(self, ticks, i):
        return P.ticks_to_us(ticks[i])

    def test_limits_from_motion(self):
        self.assertEqual(limits_from_motion(NEO2_NEAR_PERSON), {"max_tilt_deg": 5.8, "max_yaw_rate_dps": 68.1})
        self.assertEqual(limits_from_motion(NEO2_FLIGHT_P95)["max_tilt_deg"], 40.8)

    def test_drony(self):
        ad = self.make()
        self.loop(ad, 0.0, 0.3)
        ev = ad.handle("EXECUTE_DRONY", now=0.3)
        self.assertEqual(ev.kind, EV_ACCEPTED)
        self.assertIn("throttle stays with the pilot", ev.detail)
        frames = self.loop(ad, 0.3, 2.0)
        self.assertLess(self.us(frames[-1][1], 1), 1450)        # pitch back
        self.assertEqual(self.us(frames[-1][1], 0), 1500)
        frames = self.loop(ad, 2.0, 3.5)
        self.assertEqual(ad.events[-1].kind, EV_DONE)
        self.assertEqual(self.us(frames[-1][1], 1), 1500)

    def test_rocket_needs_throttle(self):
        ad = self.make()
        self.assertEqual(ad.handle("EXECUTE_ROCKET", now=0.0).kind, EV_REFUSED)
        ad2 = self.make(controlled=("roll", "pitch", "yaw", "throttle"), hover_throttle_us=1400,
                        failsafe_throttle_us=1380, throttle_window_us=60)
        self.loop(ad2, 0.0, 0.2)
        self.assertEqual(ad2.handle("EXECUTE_ROCKET", now=0.2).kind, EV_ACCEPTED)
        frames = self.loop(ad2, 0.2, 1.5)
        self.assertEqual(self.us(frames[-1][1], 2), 1460)

    def test_orbit(self):
        ad = self.make()
        self.loop(ad, 0.0, 0.2)
        ad.handle("EXECUTE_ORBIT", now=0.2)
        self.assertEqual(ad.active.duration, 20.0)
        frames = self.loop(ad, 0.2, 3.0)
        self.assertGreater(self.us(frames[-1][1], 0), 1500)     # roll right
        self.assertLess(self.us(frames[-1][1], 3), 1500)        # yaw left
        fast = self.make()
        fast.params = ManeuverParams(orbit_period_s=1.0)
        fast.handle("EXECUTE_ORBIT", now=0.0)
        self.assertAlmostEqual(fast.active.yaw, -68.1)          # capped by the turn-rate limit

    def test_follow(self):
        ad = self.make()
        self.loop(ad, 0.0, 0.2)
        ad.handle("EXECUTE_FOLLOW", now=0.2)
        t = 0.2
        last = None
        while t < 1.5:
            telemetry(ad.controller, t)
            ad.note_vision(t)
            ad.update_tracking(dx=0.5, size_error=0.5, now=t)
            raw = ad.tick(t)
            if raw:
                last = P.decode_rc_channels(P.parse_frame(raw))[0]
            t += 0.01
        self.assertGreater(self.us(last, 3), 1500)              # person right of center → yaw right
        self.assertGreater(self.us(last, 1), 1500)              # person too small → forward
        frames = self.loop(ad, 1.5, 3.0)                        # no tracking updates
        self.assertEqual(self.us(frames[-1][1], 3), 1500)
        self.assertIn(EV_TRACK_LOST, [e.kind for e in ad.events])

    def test_land_is_pilot(self):
        ad = self.make()
        self.loop(ad, 0.0, 0.2)
        ad.handle("EXECUTE_DRONY", now=0.2)
        self.loop(ad, 0.2, 0.8)
        ev = ad.handle({"type": "SET_ACTION", "action": "LAND", "keep_recording": True}, now=0.8)
        self.assertEqual(ev.kind, EV_PILOT_LAND)
        self.assertIsNone(ad.active)
        frames = self.loop(ad, 0.8, 2.0)
        self.assertEqual(frames[-1][1][:4], [992, 992, 192, 992])

    def test_interrupt_and_vision_loss(self):
        ad = self.make()
        self.loop(ad, 0.0, 0.2)
        ad.handle("EXECUTE_ORBIT", now=0.2)
        ad.handle("EXECUTE_DRONY", now=0.5)
        self.assertIn(EV_INTERRUPTED, [e.kind for e in ad.events])
        self.loop(ad, 0.5, 1.0)
        frames = self.loop(ad, 1.0, 2.5, vision=False)
        self.assertIn(EV_VISION_LOST, [e.kind for e in ad.events])
        self.assertIsNone(ad.active)
        self.assertEqual(ad.controller.state, STATE_NEUTRAL)
        self.assertEqual(self.us(frames[-1][1], 1), 1500)
        frames = self.loop(ad, 2.5, 3.5)                        # vision back: the manoeuvre is not resumed
        self.assertEqual(self.us(frames[-1][1], 1), 1500)

    def test_every_engine_command_is_known(self):
        import demo_webcam
        ad = self.make()
        for name in demo_webcam.DRONE_COMMANDS:
            ev = ad.handle(name, now=0.0)
            self.assertNotEqual(ev.detail, "unknown command", name)
        self.assertEqual(ad.handle("SOMETHING_ELSE", now=0.0).kind, EV_REFUSED)

    def test_make_link_from_profile(self):
        ad = make_link(load_profile("fpv_f405"), NEO2_NEAR_PERSON)
        self.assertEqual(ad.cfg.all_arm_channels, (4, 7))
        self.assertEqual(ad.cfg.max_tilt_deg, 5.8)


if __name__ == "__main__":
    unittest.main(verbosity=1)
