"""
Tests of the MSP bridge (msp_bridge/): v1/v2 codec on known frames, line breaks and garbage, CRC errors,
Betaflight message formats (2025.12 / 4.5), loopback transport and lazy pyserial,
override controller (mask, rate ≥ 50 Hz, limiters, source watchdog, refusal to arm),
flight controller simulator + bridge (handshake, SI telemetry, timeouts, MSP_RC readback).
Run: PYTHONPATH=. python3 tests/test_msp_bridge.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import json
import random
import struct
import unittest

import numpy as np

from msp_bridge import codec as C
from msp_bridge import messages as M
from msp_bridge.transport import LoopbackTransport, SerialTransport, TransportError, make_bit_flipper, make_byte_dropper
from msp_bridge.control import (ArmAttemptError, ArmGuard, ChannelMap, OverrideConfig, OverrideConfigError,
                                RcOverride, SlewLimiter, LOSS_STOP, STATE_SOURCE_LOST, STATE_STOPPED,
                                STATE_STREAMING)
from msp_bridge.fc_sim import FlightControllerSim, SimConfig, AUTHOR_AUX_LINES
from msp_bridge.bridge import MspBridge, MspError, MspTimeout, LinkLost
from communication_real_world.device_profile import load_profile, profiles_dir
from communication_real_world.failsafe import BatteryFailSafe, BatteryLevel
from communication_real_world.payloads import BatteryStatusPayload


# ----------------------------------------------------------------------------- helpers
def crc8_reference(data: bytes) -> int:
    """A literal translation of crc8_calc(crc, a, 0xD5) from Betaflight common/crc.c (the reference for the test)."""
    crc = 0
    for a in data:
        crc ^= a
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


class FakeClock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def make_rig(mask=0b1011, override_aux=6, api=(1, 47), fc_version=(25, 12, 1), text="2025.12.1", profile=None):
    """Loopback + the author's flight controller simulator + a bridge on a fake clock."""
    clock = FakeClock()
    host, fc = LoopbackTransport.pair()
    cfg = SimConfig(api_version=api, fc_version=fc_version, fc_version_text=text)
    cfg.msp_override_channels_mask = mask
    sim = FlightControllerSim(fc, cfg)
    if override_aux is not None:
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, override_aux - 1, 1800, 2100)
    bridge = MspBridge(host, clock=clock, sleep=lambda s: clock.advance(s), profile=profile)
    bridge.idle_hook = lambda: (sim.service(), clock.advance(0.001))
    return clock, sim, bridge


def run_rig(bridge, sim, clock, seconds, step=0.002, on_step=None):
    for i in range(int(round(seconds / step))):
        if on_step is not None:
            on_step(i, clock.t)
        bridge.run_cycle(clock.t)
        sim.service()
        sim.tick(step)
        clock.advance(step)


# ----------------------------------------------------------------------------- codec
class TestCodecKnownFrames(unittest.TestCase):
    def test_crc8_matches_reference(self):
        rng = random.Random(7)
        for _ in range(200):
            data = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 40)))
            self.assertEqual(C.crc8_dvb_s2_update(0, data), crc8_reference(data))
        # step-by-step and block variants agree
        crc = 0
        for b in b"\x00\x64\x00\x00\x00":
            crc = C.crc8_dvb_s2(crc, b)
        self.assertEqual(crc, C.crc8_dvb_s2_update(0, b"\x00\x64\x00\x00\x00"))

    def test_known_v1_requests(self):
        # '$M<' size cmd xor: xor = size ^ cmd (empty payload). Well-known request frames.
        self.assertEqual(C.encode_v1(M.MSP_API_VERSION).hex(), "244d3c000101")
        self.assertEqual(C.encode_v1(M.MSP_STATUS).hex(), "244d3c006565")
        self.assertEqual(C.encode_v1(M.MSP_ATTITUDE).hex(), "244d3c006c6c")
        self.assertEqual(C.encode_v1(M.MSP_ANALOG).hex(), "244d3c006e6e")
        self.assertEqual(C.encode_v1(M.MSP_RC).hex(), "244d3c006969")

    def test_known_v2_request(self):
        # Example from the MSP V2 description (request cmd 100 without payload): 24 58 3C 00 64 00 00 00 8F
        self.assertEqual(C.encode_v2(100).hex(), "24583c00640000008f")
        self.assertEqual(crc8_reference(b"\x00\x64\x00\x00\x00"), 0x8F)

    def test_set_raw_rc_frame_bytes(self):
        channels = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
        payload = struct.pack("<8H", *channels)
        frame = C.encode_v1(M.MSP_SET_RAW_RC, payload)
        body = bytes((16, 200)) + payload
        xor = 0
        for b in body:
            xor ^= b
        self.assertEqual(frame, b"$M<" + body + bytes((xor,)))
        self.assertEqual(len(frame), 3 + 2 + 16 + 1)
        self.assertEqual(M.encode_set_raw_rc(channels), payload)

    def test_response_and_error_directions(self):
        ok = C.encode_v1(M.MSP_API_VERSION, b"\x00\x01\x2f", C.DIR_RESPONSE)
        bad = C.encode_v1(M.MSP_SET_RAW_RC, b"", C.DIR_ERROR)
        self.assertEqual(ok[:3], b"$M>")
        self.assertEqual(bad[:3], b"$M!")
        frames = C.decode_all(ok + bad)
        self.assertEqual([f.is_error for f in frames], [False, True])
        self.assertEqual(frames[0].payload, b"\x00\x01\x2f")

    def test_v2_over_v1_layout(self):
        frame = C.encode_v2_over_v1(0x1009, b"\xAB")
        # $M< size cmd=255 [flags cmd16 size16] payload crc8 xor
        self.assertEqual(frame[:3], b"$M<")
        self.assertEqual(frame[4], 255)
        self.assertEqual(frame[3], 5 + 1 + 1)
        inner = frame[5:5 + 5 + 1]
        self.assertEqual(frame[11], crc8_reference(inner))
        decoded = C.decode_all(frame)
        self.assertEqual((decoded[0].cmd, decoded[0].payload, decoded[0].version), (0x1009, b"\xAB", C.MSP_V2_OVER_V1))

    def test_encode_limits(self):
        with self.assertRaises(C.MspCodecError):
            C.encode_v1(255)
        with self.assertRaises(C.MspCodecError):
            C.encode_v1(1, bytes(255))
        self.assertTrue(C.encode_v1(1, bytes(255), allow_jumbo=True).startswith(b"$M<\xff\x01\xff\x00"))
        with self.assertRaises(C.MspCodecError):
            C.encode_v2(0x10000)
        with self.assertRaises(C.MspCodecError):
            C.encode_v1(1, b"", ord("?"))


class TestDecoderRobustness(unittest.TestCase):
    def frames_sample(self):
        return [C.encode_v1(1, b"\x00\x01\x2f", C.DIR_RESPONSE),
                C.encode_v2(0x300C, b"\x03\x05hello", C.DIR_RESPONSE),
                C.encode_v2_over_v1(0x1009, bytes(range(20)), C.DIR_RESPONSE),
                C.encode_v1(200, struct.pack("<8H", *[1500] * 8)),
                C.encode_v1(101, bytes(range(30)), C.DIR_RESPONSE)]

    def test_bytewise_equals_bulk(self):
        stream = b"".join(self.frames_sample())
        bulk = C.decode_all(stream)
        d = C.MspDecoder()
        bywise = []
        for b in stream:
            bywise += d.feed(bytes([b]))
        self.assertEqual([(f.cmd, f.payload, f.version, f.direction) for f in bulk],
                         [(f.cmd, f.payload, f.version, f.direction) for f in bywise])
        self.assertEqual(len(bulk), 5)
        self.assertEqual(d.stats.frames, 5)
        self.assertEqual(d.stats.garbage_bytes, 0)

    def test_garbage_between_frames_and_false_sync(self):
        rng = random.Random(3)
        frames = self.frames_sample()
        stream = b""
        for f in frames:
            noise = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 12)))
            stream += noise + b"$M<" + f       # a false header before each frame
        stream += b"$M"                         # a break at the end
        d = C.MspDecoder(partial_timeout_s=0.1)
        got = []
        t = 0.0
        for b in stream:                        # bytes arrive at 1 ms intervals
            got += d.feed(bytes([b]), now=t)
            t += 0.001
        got += d.feed(b"", now=t + 1.0)         # timeout of the false header → the real frame is found
        self.assertEqual([f.cmd for f in got], [f.cmd for f in C.decode_all(b"".join(frames))])
        self.assertGreater(d.stats.garbage_bytes, 0)
        self.assertEqual(d.pending_bytes, 2)    # the '$M' tail — a new incomplete candidate
        self.assertEqual(d.feed(b"", now=t + 2.0), [])
        self.assertEqual(d.pending_bytes, 0)    # …and it is dropped by timeout (a break)
        self.assertEqual(d.stats.truncated, 2)

    def test_crc_error_dropped_next_frame_survives(self):
        good = C.encode_v1(108, struct.pack("<hhh", 100, -200, 359), C.DIR_RESPONSE)
        bad = bytearray(good)
        bad[6] ^= 0x10                              # corrupt the payload, xor will not match
        d = C.MspDecoder()
        got = d.feed(bytes(bad) + good)
        self.assertEqual(len(got), 1)
        self.assertEqual(d.stats.checksum_errors, 1)
        v2 = bytearray(C.encode_v2(0x1F03, b"\x01\x02\x03", C.DIR_RESPONSE))
        v2[-1] ^= 0xFF
        got = d.feed(bytes(v2) + good)
        self.assertEqual(len(got), 1)
        self.assertEqual(d.stats.checksum_errors, 2)

    def test_truncated_frame_timeout_counts(self):
        d = C.MspDecoder(partial_timeout_s=0.2)
        half = C.encode_v1(101, bytes(20), C.DIR_RESPONSE)[:10]
        self.assertEqual(d.feed(half, now=0.0), [])
        self.assertEqual(d.feed(b"", now=0.1), [])
        self.assertEqual(d.stats.truncated, 0)
        got = d.feed(C.encode_v1(1, b"\x00\x01\x2e", C.DIR_RESPONSE), now=0.5)
        self.assertEqual(d.stats.truncated, 1)
        self.assertEqual([f.cmd for f in got], [1])

    def test_jumbo_frame_from_fc(self):
        payload = bytes(i & 0xFF for i in range(1000))
        frame = C.encode_v1(71, payload, C.DIR_RESPONSE, allow_jumbo=True)
        got = C.decode_all(frame)
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0].payload, payload)
        self.assertEqual(frame[3], 255)
        self.assertEqual(struct.unpack_from("<H", frame, 5)[0], 1000)

    def test_oversize_rejected(self):
        d = C.MspDecoder(max_payload=64)
        frame = C.encode_v2(1, bytes(65), C.DIR_RESPONSE)
        self.assertEqual(d.feed(frame), [])
        self.assertEqual(d.stats.oversize, 1)
        self.assertEqual(d.feed(C.encode_v2(1, bytes(64), C.DIR_RESPONSE))[0].payload, bytes(64))

    def test_random_stream_recovers_all_frames(self):
        rng = random.Random(11)
        d = C.MspDecoder()
        expected = []
        stream = b""
        for _ in range(300):
            cmd = rng.randrange(0, 255)
            payload = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 40)))
            ver = rng.choice([C.MSP_V1, C.MSP_V2_NATIVE, C.MSP_V2_OVER_V1])
            if ver == C.MSP_V1:
                frame = C.encode_v1(cmd, payload, C.DIR_RESPONSE)
            elif ver == C.MSP_V2_NATIVE:
                frame = C.encode_v2(cmd, payload, C.DIR_RESPONSE)
            else:
                frame = C.encode_v2_over_v1(cmd, payload, C.DIR_RESPONSE)
            expected.append((cmd, payload))
            stream += bytes(rng.randrange(256) for _ in range(rng.randrange(0, 5))) + frame
        got = []
        pos = 0
        while pos < len(stream):              # random chunks
            n = rng.randrange(1, 17)
            got += d.feed(stream[pos:pos + n])
            pos += n
        self.assertEqual([(f.cmd, f.payload) for f in got], expected)


# ----------------------------------------------------------------------------- messages
class TestMessages(unittest.TestCase):
    def test_message_ids_match_msp_protocol_h(self):
        # msp_protocol.h (2025.12-maintenance and master match on these numbers)
        self.assertEqual((M.MSP_API_VERSION, M.MSP_FC_VARIANT, M.MSP_FC_VERSION, M.MSP_BOARD_INFO), (1, 2, 3, 4))
        self.assertEqual((M.MSP_MODE_RANGES, M.MSP_RX_CONFIG, M.MSP_RX_MAP, M.MSP_SET_ARMING_DISABLED), (34, 44, 64, 99))
        self.assertEqual((M.MSP_STATUS, M.MSP_RC, M.MSP_RAW_GPS, M.MSP_ATTITUDE, M.MSP_ALTITUDE, M.MSP_ANALOG),
                         (101, 105, 106, 108, 109, 110))
        self.assertEqual((M.MSP_BOXIDS, M.MSP_BATTERY_STATE, M.MSP_STATUS_EX, M.MSP_SET_RAW_RC, M.MSP_V2_FRAME),
                         (119, 130, 150, 200, 255))
        self.assertEqual(M.MSP2_COMMON_SERIAL_CONFIG, 0x1009)
        self.assertEqual(M.BOX_NAMES_BY_PERMANENT_ID[50], "MSP OVERRIDE")
        self.assertEqual(M.BOX_NAMES_BY_PERMANENT_ID[0], "ARM")
        self.assertEqual(M.BOX_NAMES_BY_PERMANENT_ID[46], "GPS RESCUE")
        self.assertEqual(M.BOX_NAMES_BY_PERMANENT_ID[3], "ALTHOLD")
        self.assertEqual(M.BOX_NAMES_BY_PERMANENT_ID[11], "POS HOLD")
        self.assertEqual(M.ARMING_DISABLE_FLAG_NAMES[16], "MSP")
        self.assertEqual(M.ARMING_DISABLE_FLAG_NAMES[28], "ARM_SWITCH")
        self.assertEqual(len(M.ARMING_DISABLE_FLAG_NAMES), 29)

    def test_attitude_altitude_signed(self):
        att = M.decode_attitude(struct.pack("<hhh", -123, 456, 270))
        self.assertAlmostEqual(att.roll_deg, -12.3)
        self.assertAlmostEqual(att.pitch_deg, 45.6)
        self.assertAlmostEqual(att.yaw_deg, 270.0)
        self.assertAlmostEqual(att.roll_rad, np.radians(-12.3))
        alt = M.decode_altitude(struct.pack("<ih", -250, -120))
        self.assertAlmostEqual(alt.altitude_m, -2.5)
        self.assertAlmostEqual(alt.vario_mps, -1.2)
        self.assertEqual(M.decode_attitude(M.encode_attitude(-12.3, 45.6, 270)).roll_deg, -12.3)
        with self.assertRaises(M.MspDecodeError):
            M.decode_attitude(b"\x00\x00")

    def test_analog_and_battery_state_si(self):
        analog = M.decode_analog(struct.pack("<BHHhH", 156, 350, 1023, -150, 1562))
        self.assertAlmostEqual(analog.voltage_v, 15.62)
        self.assertAlmostEqual(analog.voltage_legacy_v, 15.6)
        self.assertEqual(analog.mah_drawn, 350)
        self.assertAlmostEqual(analog.rssi_percent, 100.0)
        self.assertAlmostEqual(analog.amperage_a, -1.5)
        # 4.5 style without the trailing u16 → voltage from u8
        short = M.decode_analog(struct.pack("<BHHh", 156, 0, 0, 0))
        self.assertAlmostEqual(short.voltage_v, 15.6)
        bs = M.decode_battery_state(struct.pack("<BHBHhBH", 4, 1300, 148, 900, 2500, 1, 1483))
        self.assertEqual((bs.cell_count, bs.capacity_mah, bs.mah_drawn, bs.state_name), (4, 1300, 900, "WARNING"))
        self.assertAlmostEqual(bs.voltage_v, 14.83)
        self.assertAlmostEqual(bs.amperage_a, 25.0)
        self.assertAlmostEqual(bs.cell_voltage_v, 14.83 / 4)
        self.assertTrue(bs.present)
        absent = M.decode_battery_state(M.encode_battery_state(0, 0, 0.0, 0, 0.0, 3))
        self.assertFalse(absent.present)
        self.assertIsNone(absent.cell_voltage_v)

    def test_raw_gps(self):
        payload = M.encode_raw_gps(1, 12, -33.8688, 151.2093, 58, 12.34, 271.5, 1.23)
        gps = M.decode_raw_gps(payload)
        self.assertEqual((gps.fix, gps.num_sat), (1, 12))
        self.assertAlmostEqual(gps.lat_deg, -33.8688, places=6)
        self.assertAlmostEqual(gps.lon_deg, 151.2093, places=6)
        self.assertAlmostEqual(gps.alt_m, 58.0)
        self.assertAlmostEqual(gps.ground_speed_mps, 12.34)
        self.assertAlmostEqual(gps.ground_course_deg, 271.5)
        self.assertAlmostEqual(gps.pdop, 1.23)
        self.assertIsNone(M.decode_raw_gps(payload[:16]).pdop)      # before API 1.44 there is no pdop

    def test_rc_alias_order_and_rcmap(self):
        rc = M.decode_rc(struct.pack("<8H", 1501, 1502, 1503, 1004, 1005, 1006, 1007, 1008))
        self.assertEqual((rc.roll, rc.pitch, rc.yaw, rc.throttle), (1501, 1502, 1503, 1004))
        self.assertEqual(rc.aux_value(0), 1005)
        self.assertEqual(M.rcmap_from_string("AETR1234"), (0, 1, 3, 2, 4, 5, 6, 7))
        self.assertEqual(M.rcmap_from_string("TAER1234"), (1, 2, 3, 0, 4, 5, 6, 7))
        self.assertEqual(M.rcmap_to_string((0, 1, 3, 2, 4, 5, 6, 7)), "AETR1234")
        with self.assertRaises(M.MspDecodeError):
            M.rcmap_from_string("AETRX234")
        with self.assertRaises(M.MspDecodeError):
            M.encode_rc_channels([1500] * 19)

    def test_mode_ranges_steps(self):
        payload = bytes((0, 3, 36, 48, 50, 5, 36, 48)) + bytes(8)
        ranges = M.decode_mode_ranges(payload)
        arm, ovr = ranges[0], ranges[1]
        self.assertEqual((arm.box_name, arm.channel_index, arm.start_us, arm.end_us), ("ARM", 7, 1800, 2100))
        self.assertEqual((ovr.box_name, ovr.channel_index), ("MSP OVERRIDE", 9))
        self.assertTrue(arm.contains(1900) and not arm.contains(1700))
        self.assertFalse(ranges[2].is_configured)
        self.assertEqual(M.encode_mode_range_steps(1800, 2100), (36, 48))

    def test_status_layouts(self):
        # The full 2025.12 payload (as in the simulator) and a shortened one (MultiWii core without the tail)
        flags = (1 << 0) | (1 << 33)
        payload = struct.pack("<HHHIB", 250, 0, 0b101011, flags & 0xFFFFFFFF, 1) + struct.pack("<H", 20)
        payload += struct.pack("<H", 0) + bytes((2,)) + (flags >> 32).to_bytes(2, "little")
        payload += bytes((29,)) + struct.pack("<I", (1 << 16) | (1 << 28)) + bytes((1,)) + struct.pack("<H", 45) + bytes((4,))
        st = M.decode_status(payload)
        self.assertEqual(st.cycle_time_us, 250)
        self.assertEqual(st.sensor_names, ["ACC", "BARO", "GPS", "GYRO"])
        self.assertEqual(st.pid_profile, 1)
        self.assertEqual(st.cpu_load_percent, 20)
        self.assertEqual(st.flight_mode_flags, flags)
        self.assertEqual(st.arming_disable_names(), ["MSP", "ARM_SWITCH"])
        self.assertTrue(st.arming_disabled_by_msp)
        self.assertEqual(st.core_temperature_c, 45)
        self.assertEqual(st.rate_profile_count, 4)
        box_ids = list(range(40))
        self.assertEqual(st.active_boxes(box_ids), [0, 33])
        self.assertTrue(st.armed(box_ids))
        short = M.decode_status(payload[:11])
        self.assertEqual(short.arming_disable_flags, 0)
        self.assertIsNone(short.core_temperature_c)
        ex = M.decode_status(payload[:13] + bytes((4, 2)) + payload[15:], extended=True)
        self.assertEqual((ex.pid_profile_count, ex.rate_profile), (4, 2))
        # 4.5: 27 flags, bit 26 = ARM_SWITCH
        api45 = M.ApiVersion(0, 1, 46)
        st45 = M.FcStatus(0, 0, 0, 0, 0, 0, arming_disable_flags=1 << 26)
        self.assertEqual(st45.arming_disable_names(api45), ["ARM_SWITCH"])

    def test_versions_board_serial_features(self):
        self.assertEqual(M.decode_api_version(b"\x00\x01\x2f").text, "1.47")
        self.assertTrue(M.decode_api_version(b"\x00\x01\x2e").at_least(1, 46))
        v45 = M.decode_fc_version(bytes((4, 5, 2)))
        self.assertEqual((v45.display, v45.is_calver), ("4.5.2", False))
        v25 = M.decode_fc_version(bytes((25, 12, 1, 9)) + b"2025.12.1")
        self.assertEqual((v25.display, v25.is_calver), ("2025.12.1", True))
        self.assertEqual(M.decode_fc_variant(b"BTFL"), "BTFL")
        ports = M.decode_serial_config_v2(M.encode_serial_config_v2([
            M.SerialPortConfig(3, 0, 5, 4, 0, 5), M.SerialPortConfig(2, 131073, 5, 4, 0, 5)]))
        self.assertEqual((ports[0].name, ports[0].functions), ("UART4", []))
        self.assertEqual((ports[1].name, ports[1].functions), ("UART3", ["MSP", "VTX_MSP"]))
        feats = M.decode_feature_config(struct.pack("<I", (1 << 3) | (1 << 7) | (1 << 14)))
        self.assertEqual(feats, ["RX_SERIAL", "GPS", "RX_MSP"])
        self.assertEqual(M.encode_set_arming_disabled(True), b"\x01\x00")
        self.assertEqual(M.encode_set_arming_disabled(False), b"\x00\x00")


# ----------------------------------------------------------------------------- transport
class TestTransport(unittest.TestCase):
    def test_loopback_pair_chunks_and_faults(self):
        a, b = LoopbackTransport.pair()
        a.write(b"hello world")
        b.chunk_size = 4
        self.assertEqual(b.read(), b"hell")
        self.assertEqual(b.read(100), b"o wo")
        self.assertEqual(b.read(), b"rld")
        self.assertEqual(b.read(timeout=0.01), b"")
        b.set_fault(make_byte_dropper(3))
        b.write(b"abcdef")
        self.assertEqual(a.read(), b"abde")
        b.set_fault(make_bit_flipper(0, 0xFF))
        b.write(b"\x00\x01")
        self.assertEqual(a.read(), b"\xff\x01")
        a.inject(b"$$noise")
        self.assertEqual(a.read(), b"$$noise")
        b.disconnect()
        with self.assertRaises(TransportError):
            a.write(b"x")
        self.assertEqual(b.read(timeout=0.01), b"")

    def test_serial_transport_lazy_import_error(self):
        saved = sys.modules.get("serial")
        sys.modules["serial"] = None            # imitating the absence of pyserial
        try:
            with self.assertRaises(TransportError) as ctx:
                SerialTransport("/dev/null", 115200)
            self.assertIn("pyserial", str(ctx.exception))
        finally:
            if saved is None:
                del sys.modules["serial"]
            else:
                sys.modules["serial"] = saved
        t = SerialTransport("/dev/null", open_now=False)
        self.assertFalse(t.is_open)
        with self.assertRaises(TransportError):
            t.write(b"x")


# ----------------------------------------------------------------------------- override
class TestChannelMapAndConfig(unittest.TestCase):
    def test_aetr_indices_and_default_mask(self):
        cm = ChannelMap("AETR1234")
        self.assertEqual([cm.index(n) for n in ("roll", "pitch", "throttle", "yaw", "aux1", "aux6")], [0, 1, 2, 3, 4, 9])
        self.assertEqual(cm.rcmap, (0, 1, 3, 2, 4, 5, 6, 7))
        cfg = OverrideConfig()
        self.assertEqual(cfg.mask, 0b1011)                 # roll, pitch, yaw; throttle stays with the pilot
        self.assertEqual(cfg.masked_names, ["roll", "pitch", "yaw"])
        self.assertEqual(cm.mask_of("roll", "pitch", "throttle", "yaw"), 15)   # the guide's example
        taer = ChannelMap("TAER1234")
        self.assertEqual(taer.index("throttle"), 0)
        self.assertEqual(OverrideConfig(channel_map=taer).mask, 0b1110)

    def test_validation(self):
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(mask=15)                        # throttle without failsafe_throttle_us
        OverrideConfig(mask=15, failsafe_throttle_us=1150)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(mask=1 << 9, channel_count=8)   # a frame shorter than the mask → 885 µs
        OverrideConfig(mask=0b1011 | (1 << 9), channel_count=10)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(rate_hz=10)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(mask=0b1011 | (1 << 7), arm_channel_indices=(7,))
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(mask=0b1011 | (1 << 9), channel_count=10, override_channel_index=9)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(mask=0)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig(loss_policy="HOPE")

    def test_from_profile(self):
        fpv = load_profile("fpv_f405")
        with self.assertRaises(OverrideConfigError):                    # mask 15 needs the FC's ap_hover_throttle
            OverrideConfig.from_profile(fpv)
        cfg = OverrideConfig.from_profile(fpv, hover_throttle_us=1275)
        self.assertEqual(cfg.mask, fpv.raw["msp"]["override_mask"])
        self.assertEqual(cfg.mask, 15)
        self.assertEqual(cfg.failsafe_throttle_us, 1275)                # the neutral frame hovers (author 07.11.2026)
        self.assertEqual(cfg.arm_channel_indices, (7,))    # AUX4 → index 7 (channel 8)
        self.assertIsNone(cfg.override_channel_index)                   # the switch comes from the FC's mode ranges
        self.assertEqual(cfg.rate_hz, 50)
        self.assertEqual((cfg.rx_min_usec, cfg.rx_max_usec), (885, 2115))
        self.assertIsNone(OverrideConfig.from_profile(fpv, mask=11).failsafe_throttle_us)   # no throttle in the mask
        self.assertEqual(OverrideConfig.from_profile(fpv, failsafe_throttle_us=1300).failsafe_throttle_us, 1300)
        with self.assertRaises(OverrideConfigError):
            OverrideConfig.from_profile(fpv, hover_throttle_us=1275, mask=15 | (1 << 7))
        self.assertTrue(fpv.supports("msp_bridge_implemented"))
        self.assertFalse(fpv.supports("msp_bridge_verified_on_hardware"))


class TestRollPitchLimit(unittest.TestCase):
    """roll_pitch_limit (docs/research/flight_envelope.md): roll/pitch never leave the narrowed range."""

    def test_default_keeps_full_range(self):
        cfg = OverrideConfig()
        self.assertEqual(cfg.roll_pitch_limit, 1.0)
        self.assertEqual(cfg.stick_range_us("roll"), (1000, 2000))

    def test_sticks_and_raw_channels_are_capped(self):
        clock = FakeClock()
        cfg = OverrideConfig(roll_pitch_limit=0.75)
        self.assertEqual(cfg.stick_range_us("roll"), (1125, 1875))
        self.assertEqual(cfg.stick_range_us("pitch"), (1125, 1875))
        self.assertEqual(cfg.stick_range_us("yaw"), (1000, 2000))     # yaw is not a tilt
        ov = RcOverride(cfg, clock=clock)
        ov.start()
        ov.set_sticks(roll=1.0, pitch=-1.0, yaw=1.0)
        self.assertEqual(ov.targets[:4], [1875, 1125, 1000, 2000])
        ov.set_channel_us("roll", 2100)
        ov.set_channel_us(1, 900)                                    # pitch by index
        self.assertEqual(ov.targets[:2], [1875, 1125])
        frames = []
        while clock.t <= 1.5:
            fr = ov.next_frame()
            if fr is not None:
                frames.append(fr)
            ov.set_sticks(roll=1.0, pitch=-1.0)
            clock.advance(0.002)
        self.assertEqual(max(f[0] for f in frames), 1875)
        self.assertEqual(min(f[1] for f in frames), 1125)

    def test_validation_and_profile(self):
        for bad in (0.0, -0.1, 1.2):
            with self.assertRaises(OverrideConfigError):
                OverrideConfig(roll_pitch_limit=bad)
        fpv = load_profile("fpv_f405")
        # since PR #17 the fpv profile takes the neutral-frame throttle from the FC (ap_hover_throttle): pass one
        self.assertEqual(OverrideConfig.from_profile(fpv, hover_throttle_us=1400).roll_pitch_limit, 1.0)   # not set
        raw = json.loads(json.dumps(fpv.raw))
        raw["msp"]["roll_pitch_limit"] = 0.75
        raw["msp"]["source_timeout_s"] = 0.25
        cfg = OverrideConfig.from_profile(raw, hover_throttle_us=1400)
        self.assertEqual((cfg.roll_pitch_limit, cfg.source_timeout_s), (0.75, 0.25))

    def test_envelope_overrides_are_accepted(self):
        from simulator.envelope import INDOOR_A, OUTDOOR_A, bridge_overrides
        for env, frac in ((INDOOR_A, 0.75), (OUTDOOR_A, round(25 / 35, 3))):
            kw = bridge_overrides(env)
            self.assertEqual(kw["roll_pitch_limit"], frac)
            cfg = OverrideConfig(**kw)
            self.assertEqual(cfg.source_timeout_s, env.command_hold_s)


class TestRcOverride(unittest.TestCase):
    def test_rate_at_least_50hz_and_frame_length(self):
        clock = FakeClock()
        ov = RcOverride(OverrideConfig(), clock=clock)
        ov.start()
        sent = []
        while clock.t < 2.0:
            fr = ov.next_frame()
            if fr is not None:
                sent.append(fr)
            clock.advance(0.0005)              # a 2 kHz loop, frames on a 50 Hz schedule
        self.assertGreaterEqual(len(sent), 100)
        self.assertLessEqual(len(sent), 102)
        self.assertTrue(all(len(f) == 8 for f in sent))
        self.assertGreaterEqual(ov.measured_rate_hz(now=clock.t), 50.0)
        # neutral frame: sticks centered, throttle (not in the mask) at minimum, AUX low
        self.assertEqual(sent[0], [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000])

    def test_sticks_mapping_and_slew(self):
        clock = FakeClock()
        cfg = OverrideConfig(mask=15, failsafe_throttle_us=1150)
        ov = RcOverride(cfg, clock=clock)
        ov.start()
        ov.set_sticks(roll=1.0, pitch=-1.0, yaw=0.5, throttle=0.5)
        self.assertEqual(ov.targets[:4], [2000, 1000, 1500, 1750])      # AETR: roll, pitch, throttle, yaw
        frames = []
        while clock.t <= 1.0:
            fr = ov.next_frame()
            if fr is not None:
                frames.append((clock.t, fr))
            ov.set_sticks(roll=1.0, pitch=-1.0, yaw=0.5, throttle=0.5)
            clock.advance(0.001)
        roll = np.array([f[0] for _, f in frames], dtype=float)
        times = np.array([t for t, _ in frames])
        rates = np.abs(np.diff(roll)) / np.diff(times)
        self.assertLessEqual(rates.max(), 1000.0 * 1.01)              # limiter of 1000 µs/s
        self.assertEqual(roll[-1], 2000)                               # but the target is reached (500 µs in 0.5 s)
        thr = np.array([f[2] for _, f in frames], dtype=float)
        self.assertLessEqual((np.abs(np.diff(thr)) / np.diff(times)).max(), 500.0 * 1.01)
        self.assertGreaterEqual(float(times[np.argmax(roll >= 2000)]), 0.49)

    def test_source_lost_neutral_hold_and_restore(self):
        clock = FakeClock()
        cfg = OverrideConfig(mask=15, failsafe_throttle_us=1150, source_timeout_s=0.3)
        ov = RcOverride(cfg, clock=clock)
        ov.start()
        ov.set_sticks(roll=0.8, throttle=0.9)
        frames = []
        while clock.t < 2.0:
            fr = ov.next_frame()
            if fr is not None:
                frames.append(fr)
            clock.advance(0.001)
        self.assertEqual(ov.state, STATE_SOURCE_LOST)
        self.assertEqual(frames[-1][:4], [1500, 1500, 1150, 1500])     # neutral + failsafe throttle
        self.assertGreaterEqual(len(frames), 100)                      # NEUTRAL_HOLD keeps sending
        kinds = [e.kind for e in ov.events]
        self.assertIn("SOURCE_LOST", kinds)
        ov.set_sticks(roll=0.0)
        self.assertEqual(ov.state, STATE_STREAMING)
        self.assertIn("SOURCE_RESTORED", [e.kind for e in ov.events])

    def test_stop_policy_goes_silent_after_neutral_frames(self):
        clock = FakeClock()
        cfg = OverrideConfig(source_timeout_s=0.2, loss_policy=LOSS_STOP, stop_after_neutral_frames=10)
        ov = RcOverride(cfg, clock=clock)
        ov.start()
        ov.set_sticks(roll=1.0)
        n_before_lost = None
        while clock.t < 3.0:
            fr = ov.next_frame()
            if ov.state == STATE_SOURCE_LOST and n_before_lost is None:
                n_before_lost = ov.frames_sent
            clock.advance(0.001)
        self.assertEqual(ov.state, STATE_STOPPED)
        self.assertEqual(ov.frames_sent - (n_before_lost - 1), 10)
        self.assertIsNone(ov.next_frame())
        self.assertIn("STOP", [e.kind for e in ov.events])

    def test_never_arms(self):
        ranges = M.decode_mode_ranges(bytes((0, 3, 36, 48, 50, 5, 36, 48)))
        guard = ArmGuard(ranges)
        self.assertEqual(guard.arm_channels, (7,))
        self.assertEqual(guard.override_channel, 9)
        with self.assertRaises(OverrideConfigError):
            RcOverride(OverrideConfig(mask=0b1011 | (1 << 7)), guard)
        with self.assertRaises(OverrideConfigError):
            RcOverride(OverrideConfig(mask=0b1011 | (1 << 9), channel_count=10), guard)
        ov = RcOverride(OverrideConfig(mask=0b1011 | (1 << 4) | (1 << 5), channel_count=10), guard, FakeClock())
        ov.start()
        with self.assertRaises(ArmAttemptError):
            ov.set_channel_us(7, 1900)                 # ARM channel, value in the ARM range
        with self.assertRaises(ArmAttemptError):
            ov.set_channel_us("aux4", 1000)            # ARM channel — not touched at all
        with self.assertRaises(ArmAttemptError):
            ov.set_aux(4, 2000)
        with self.assertRaises(OverrideConfigError):
            ov.set_aux(3, 2000)                        # AUX3 not in the mask
        ov.set_aux(1, 1500)                            # AUX1 in the mask — allowed
        frame = ov.next_frame()
        self.assertEqual(frame[4], 1000)               # the first frame after start() is neutral
        for _ in range(300):                           # then AUX moves toward the target (4000 µs/s)
            ov.clock.advance(0.001)
            nxt = ov.next_frame()
            frame = nxt if nxt is not None else frame
        self.assertEqual(frame[4], 1500)
        self.assertEqual(frame[7], 1000)               # the ARM channel is always low
        guard.check_frame(frame)
        with self.assertRaises(ArmAttemptError):
            guard.check_frame([1500, 1500, 1000, 1500, 1000, 1000, 1000, 1850])
        self.assertEqual(ov.frames_blocked, 0)


# ----------------------------------------------------------------------------- simulator + bridge
class TestBridgeWithSimulator(unittest.TestCase):
    def test_handshake_identifies_authors_board(self):
        clock, sim, bridge = make_rig()
        snap = bridge.handshake()
        self.assertEqual((snap.api.text, snap.variant, snap.fc_version.display), ("1.47", "BTFL", "2025.12.1"))
        self.assertEqual((snap.board.board_name, snap.board.manufacturer_id), ("SPEEDYBEEF405AIO", "SPBE"))
        self.assertEqual(snap.craft_name, "Master 3X")
        self.assertEqual(M.rcmap_to_string(snap.rcmap), "AETR1234")
        self.assertEqual((snap.rx_config.rx_min_usec, snap.rx_config.rx_max_usec), (885, 2115))
        self.assertEqual(len(snap.box_ids), len(sim.cfg.active_box_ids))
        names = {mr.box_name: mr for mr in snap.mode_ranges if mr.is_configured}
        self.assertEqual((names["ARM"].channel_index, names["ARM"].start_us), (7, 1800))
        self.assertEqual(names["MSP OVERRIDE"].channel_index, 9)
        self.assertEqual([p.name for p in snap.serial_ports if not p.functions], ["UART4", "UART6"])
        self.assertEqual(bridge.verify_override_setup(OverrideConfig()), [])
        self.assertEqual(bridge.stats["timeouts"], 0)

    def test_handshake_rejects_non_betaflight_and_detects_misconfig(self):
        clock, sim, bridge = make_rig(override_aux=None)
        sim.handle_orig = sim.handle
        sim.handle = lambda cmd, p: (b"INAV", True) if cmd == M.MSP_FC_VARIANT else sim.handle_orig(cmd, p)
        with self.assertRaises(MspError):
            bridge.handshake()
        clock, sim, bridge = make_rig(override_aux=None)          # the mask exists, the mode is not assigned
        bridge.handshake()
        problems = bridge.verify_override_setup(OverrideConfig())
        self.assertTrue(any("MSP OVERRIDE" in p for p in problems))
        bad = OverrideConfig(mask=0b1011 | (1 << 7))                # ARM channel in the mask
        problems = bridge.verify_override_setup(bad)
        self.assertTrue(any(p.startswith("ERROR") and "ARM" in p for p in problems))
        with self.assertRaises(MspError):
            bridge.attach_override(bad)
        taer = OverrideConfig(channel_map=ChannelMap("TAER1234"))
        self.assertTrue(any("map" in p for p in bridge.verify_override_setup(taer)))

    def test_telemetry_in_si_and_schedule(self):
        clock, sim, bridge = make_rig(profile=load_profile("fpv_f405"))
        bridge.handshake()
        sim.attitude = M.Attitude(-10.5, 20.0, 275.0)
        sim.altitude_m, sim.vario_mps = 12.34, -0.75
        sim.battery.voltage_v, sim.battery.amperage_a = 14.4, 18.5       # 3.60 V/cell = the vbat_warning threshold
        sim.gps.lat_deg, sim.gps.lon_deg, sim.gps.num_sat = 59.9343, 30.3351, 9
        run_rig(bridge, sim, clock, 2.0)
        s = bridge.snapshot
        self.assertAlmostEqual(s.attitude.roll_deg, -10.5)
        self.assertAlmostEqual(s.attitude.yaw_rad, np.radians(275.0))
        self.assertAlmostEqual(s.altitude.altitude_m, 12.34)
        self.assertAlmostEqual(s.altitude.vario_mps, -0.75)
        self.assertAlmostEqual(s.battery.voltage_v, 14.4)
        self.assertAlmostEqual(s.battery.amperage_a, 18.5)
        self.assertEqual(s.battery.state_name, "WARNING")               # as in battery.c: cell <= vbatwarningcellvoltage
        self.assertAlmostEqual(s.gps.lat_deg, 59.9343, places=6)
        self.assertEqual(s.gps.num_sat, 9)
        self.assertEqual(s.rc.throttle, 1000)
        self.assertFalse(s.armed)
        self.assertFalse(s.msp_override_active)
        # schedule: STATUS 10 Hz, ATTITUDE 10 Hz over 2 s (± one request)
        self.assertGreaterEqual(sim.requests_seen[M.MSP_STATUS], 19)
        self.assertGreaterEqual(sim.requests_seen[M.MSP_ATTITUDE], 19)
        self.assertLessEqual(sim.requests_seen[M.MSP_BATTERY_STATE], 6)
        self.assertEqual(bridge.stats["timeouts"], 0)
        self.assertEqual(bridge.stats["unsolicited"], 0)
        # BatteryStatusPayload: voltage, 4S, percentage — an estimate from the profile (3.60 V/cell → 28.6 %)
        payload = bridge.battery_payload()
        self.assertAlmostEqual(payload.voltage_v, 14.4, places=4)
        self.assertEqual(payload.cell_count, 4)
        self.assertTrue(payload.flags & BatteryStatusPayload.FLAG_ESTIMATED)
        self.assertTrue(payload.flags & BatteryStatusPayload.FLAG_LOW)
        self.assertFalse(payload.flags & BatteryStatusPayload.FLAG_CRITICAL)
        self.assertAlmostEqual(payload.percent, round((3.6 - 3.4) / (4.1 - 3.4) * 100), delta=1)
        self.assertEqual(BatteryStatusPayload.unpack(payload.pack()).cell_count, 4)
        # sensor_data → the project fail-safe: 3.60 V/cell = LOW by the dump thresholds
        fs = BatteryFailSafe(load_profile("fpv_f405"))
        data = bridge.sensor_data(clock.t)
        decision = fs.update(pack_voltage=data["battery"]["voltage"], cell_count=data["battery"]["cell_count"])
        self.assertEqual(decision.level, BatteryLevel.LOW)
        self.assertFalse(fs.is_mode_allowed("ORBIT"))
        sim.battery.voltage_v = 13.4                        # 3.35 V/cell → CRITICAL both for the flight controller and for us
        run_rig(bridge, sim, clock, 1.0)
        self.assertEqual(bridge.snapshot.battery.state_name, "CRITICAL")
        self.assertTrue(bridge.battery_payload().flags & BatteryStatusPayload.FLAG_CRITICAL)

    def test_override_readback_like_betaflight_guide(self):
        clock, sim, bridge = make_rig()
        bridge.handshake()
        ov = bridge.attach_override(OverrideConfig())
        ov.start(clock.t)
        on_step = lambda i, t: ov.set_sticks(roll=0.5, pitch=-0.5, yaw=0.0, now=t) if i % 10 == 0 else None
        run_rig(bridge, sim, clock, 1.0, on_step=on_step)
        self.assertGreaterEqual(sim.msp_frames_received, 50)           # ≥ 50 Hz in the simulator
        # 1. switch OFF: MSP_RC = transmitter values (guide, step 1)
        rc = bridge.snapshot.rc
        self.assertEqual((rc.roll, rc.pitch, rc.yaw, rc.throttle), (1500, 1500, 1500, 1000))
        self.assertFalse(bridge.snapshot.msp_override_active)
        # 2. switch ON: only roll/pitch/yaw are overridden, throttle comes from the transmitter
        sim.set_override_switch(True)
        sim.set_receiver(throttle=1300)
        run_rig(bridge, sim, clock, 0.5, on_step=on_step)
        rc = bridge.snapshot.rc
        self.assertTrue(bridge.snapshot.msp_override_active)
        self.assertEqual((rc.roll, rc.pitch, rc.yaw, rc.throttle), (1750, 1250, 1500, 1300))
        self.assertEqual(sim.last_msp_channel_count, 8)
        # 3. an attempt to change ARM over MSP has no effect and is rejected by the bridge (guide, step 4)
        with self.assertRaises(ArmAttemptError):
            ov.set_channel_us(7, 2000)
        sim.msp_frame[7] = 2000                                         # even if the frame had arrived…
        run_rig(bridge, sim, clock, 0.2, on_step=on_step)
        self.assertFalse(sim.armed)
        self.assertEqual(sim.rc_data()[7], 1000)                        # …the ARM channel is not in the mask
        self.assertEqual(sim.arm_events, [])
        # 4. switch OFF → channels instantly go back to the transmitter
        sim.set_override_switch(False)
        run_rig(bridge, sim, clock, 0.3, on_step=on_step)
        self.assertEqual(bridge.snapshot.rc.roll, 1500)

    def test_short_frame_and_dead_companion_semantics(self):
        """Flight controller behavior 4.5/2025.12 per the guide: a short frame → 885 µs, silence → holds the last one."""
        clock, sim, bridge = make_rig(mask=0b1011 | (1 << 8) | (1 << 9))   # mask up to AUX6 (channel 10)
        bridge.handshake()
        # config.c validateAndFixConfig: the MSP OVERRIDE switch channel (AUX6) bit is cleared on save
        self.assertEqual(sim.cfg.msp_override_channels_mask, 0b1011 | (1 << 8))
        with self.assertRaises(OverrideConfigError):                    # a frame shorter than the mask is forbidden by the bridge
            OverrideConfig(mask=0b1011 | (1 << 8), channel_count=8)
        # manually send a short frame, as an incorrect companion would
        sim.set_override_switch(True)
        bridge.send(M.MSP_SET_RAW_RC, M.encode_set_raw_rc([1600, 1400, 1000, 1500]))
        sim.service()
        self.assertEqual(sim.rc_data()[0], 1600)
        self.assertEqual(sim.raw_sample(8), 885)                        # AUX5 not sent → 0 → clamp to rx_min_usec
        # the companion went silent: the values are held (no timeout)
        run_rig(bridge, sim, clock, 3.0)
        self.assertEqual(sim.rc_data()[0], 1600)
        # the pilot turned override off → the transmitter
        sim.set_override_switch(False)
        self.assertEqual(sim.rc_data()[0], 1500)

    def test_bridge_neutral_hold_when_source_dies(self):
        clock, sim, bridge = make_rig()
        bridge.handshake()
        ov = bridge.attach_override(OverrideConfig(source_timeout_s=0.3))
        ov.start(clock.t)
        sim.set_override_switch(True)
        run_rig(bridge, sim, clock, 0.8, on_step=lambda i, t: ov.set_sticks(roll=1.0, now=t))
        self.assertEqual(sim.rc_data()[0], 2000)                        # 500 µs at 1000 µs/s → 0.5 s
        run_rig(bridge, sim, clock, 2.0)                                # the command source died
        self.assertEqual(ov.state, STATE_SOURCE_LOST)
        self.assertEqual(sim.rc_data()[:3], [1500, 1500, 1500])         # the flight controller received neutral
        self.assertGreater(sim.msp_frames_received, 100)                # and keeps receiving it
        self.assertFalse(sim.armed)

    def test_timeouts_crc_faults_and_link_loss(self):
        clock, sim, bridge = make_rig()
        bridge.handshake()
        sim.respond = False
        bridge.request_timeout_s = 0.05
        with self.assertRaises(MspTimeout):
            bridge.request(M.MSP_STATUS, retries=2)
        self.assertEqual(bridge.stats["timeouts"], 3)
        sim.respond = True
        # corruption of every flight controller reply: frames are dropped by CRC, the request times out
        host = bridge.transport
        fc = sim.transport
        fc.set_fault(make_bit_flipper(5, 0x01))
        with self.assertRaises(MspTimeout):
            bridge.request(M.MSP_ATTITUDE, retries=1)
        self.assertGreaterEqual(bridge.decoder.stats.checksum_errors, 2)
        fc.set_fault(None)
        self.assertEqual(bridge.request(M.MSP_ATTITUDE).cmd, M.MSP_ATTITUDE)
        # flight controller error reply ('!') → MspError
        with self.assertRaises(MspError):
            bridge.request(0xFE)
        # cable break: LinkLost, override stops
        ov = bridge.attach_override(OverrideConfig())
        ov.start(clock.t)
        fc.disconnect()
        with self.assertRaises(LinkLost):
            run_rig(bridge, sim, clock, 0.1)
        self.assertEqual(ov.state, STATE_STOPPED)
        self.assertGreaterEqual(bridge.stats["link_lost"], 1)

    def test_bench_inhibit_arming_refuses_when_armed(self):
        clock, sim, bridge = make_rig()
        bridge.handshake()
        sim.set_receiver(aux4=1900)                                      # the pilot arms from the transmitter
        run_rig(bridge, sim, clock, 0.3)
        self.assertTrue(sim.armed and bridge.snapshot.armed)
        with self.assertRaises(MspError):
            bridge.bench_inhibit_arming(True)
        sim.set_receiver(aux4=1000)
        run_rig(bridge, sim, clock, 0.3)
        self.assertFalse(bridge.snapshot.armed)
        bridge.bench_inhibit_arming(True)
        sim.set_receiver(aux4=1900)
        run_rig(bridge, sim, clock, 0.3)
        self.assertFalse(sim.armed)                                      # ARMING_DISABLED_MSP
        self.assertIn("MSP", bridge.snapshot.status.arming_disable_names(bridge.snapshot.api))
        bridge.bench_inhibit_arming(False)
        sim.set_receiver(aux4=1000)

    def test_v2_native_round_trip_with_sim(self):
        clock, sim, bridge = make_rig()
        bridge.prefer_v2 = True
        snap = bridge.handshake()
        self.assertEqual(snap.variant, "BTFL")
        self.assertTrue(all(v == 0 for v in [bridge.stats["timeouts"], bridge.decoder.stats.checksum_errors]))

    def test_hover_throttle_read_at_handshake(self):
        payload = M.encode_gps_rescue(1310)
        self.assertEqual(M.decode_gps_rescue_hover_throttle(payload), 1310)
        with self.assertRaises(M.MspDecodeError):
            M.decode_gps_rescue_hover_throttle(payload[:13])
        clock, sim, bridge = make_rig(mask=15, profile=load_profile("fpv_f405"))
        snap = bridge.handshake()
        self.assertEqual(snap.hover_throttle_us, 1275)                  # 2025.12.1 default
        cfg = bridge.override_config()
        self.assertEqual((cfg.mask, cfg.failsafe_throttle_us), (15, 1275))
        ov = bridge.attach_override(cfg)
        ov.start(clock.t)
        self.assertEqual(ov.next_frame(clock.t)[:4], [1500, 1500, 1275, 1500])   # neutral = sticks centred, hover
        clock, sim, bridge = make_rig(mask=15, profile=load_profile("fpv_f405"))
        sim.cfg.ap_hover_throttle = None                                # a build without GPS Rescue
        snap = bridge.handshake()
        self.assertIsNone(snap.hover_throttle_us)
        self.assertTrue(any("MSP_GPS_RESCUE" in e for e in bridge.events))
        with self.assertRaises(OverrideConfigError):
            bridge.override_config()

    def test_api_146_board_handshake(self):
        clock, sim, bridge = make_rig(api=(1, 46), fc_version=(4, 5, 2), text=None)
        snap = bridge.handshake()
        self.assertEqual((snap.api.text, snap.fc_version.display), ("1.46", "4.5.2"))
        self.assertEqual(bridge.verify_override_setup(OverrideConfig()), [])


class TestBenchTool(unittest.TestCase):
    def test_bench_runs_against_simulator_in_real_time(self):
        import io
        from msp_bridge import bench
        out = io.StringIO()
        rc = bench.main(["--sim", "--telemetry", "0.3", "--stream", "0.6"], out=out)
        text = out.getvalue()
        self.assertEqual(rc, 0, text)
        self.assertIn("Flight controller: BTFL 2025.12.1, MSP API 1.47, board SPEEDYBEEF405AIO (SPBE)", text)
        self.assertIn("override settings are consistent", text)
        self.assertIn("armed=False", text)
        self.assertRegex(text, r"Sent (2[5-9]|[3-9]\d|\d{3,}) frames")    # ≥ 25 in 0.6 s (≥ 40 Hz in real time)
        self.assertIn("holds the last frame", text)


class TestProfileConsistency(unittest.TestCase):
    def test_profile_msp_section_matches_sim_and_dump(self):
        with open(os.path.join(profiles_dir(), "fpv_f405.json"), encoding="utf-8") as fh:
            raw = json.load(fh)
        msp = raw["msp"]
        self.assertEqual(msp["channel_map"], "AETR1234")
        self.assertEqual(msp["override_mask"], 15)
        self.assertEqual(msp["failsafe_throttle_source"], "fc_ap_hover_throttle")
        self.assertIsNone(msp["msp_override_aux_channel"])
        self.assertEqual(msp["arm_aux_channel"], 4)                     # aux 0 0 3 … → AUX4
        self.assertEqual((msp["rx_min_usec"], msp["rx_max_usec"]), (885, 2115))
        self.assertGreaterEqual(msp["rate_hz"], 50)
        arm_line = [line for line in AUTHOR_AUX_LINES if line[1] == 0][0]
        self.assertEqual(arm_line[2] + 1, msp["arm_aux_channel"])
        self.assertEqual(raw["hardware"]["msp_api_version"], "1.47")
        self.assertTrue(raw["capabilities"]["msp_bridge_implemented"])
        self.assertFalse(raw["capabilities"]["msp_bridge_verified_on_hardware"])


if __name__ == "__main__":
    unittest.main(verbosity=1)
