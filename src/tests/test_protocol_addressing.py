"""
Tests of the binary protocol: backward compatibility of v1 frames (0xAA55),
addressed v2 frames (0xAA56), robustness to data corruption, stream parsing,
"type/number" addressing and a routing table from JSON.
Run: PYTHONPATH=. python3 tests/test_protocol_addressing.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import binascii
import struct
import unittest

import numpy as np

from communication_real_world.protocol import DroneCommandPacket
from communication_real_world.addressing import Address, DeviceType, Route, RoutingTable
from communication_real_world.payloads import BatteryStatusPayload, ControlPayload
from communication_real_world.device_profile import list_profiles
from hardware_interface.mobile_transmitter import MobileTransmitter
from hardware_interface.drone_receiver import DroneReceiver


def legacy_pack(seq, cmd_type, payload):
    """An exact copy of DroneCommandPacket.pack() before this change — the compatibility reference."""
    header = b'\xAA\x55' + struct.pack('BB B', seq, cmd_type, len(payload))
    packet_no_crc = header + payload
    crc = binascii.crc32(packet_no_crc) & 0xFFFF
    return packet_no_crc + struct.pack('H', crc)


def legacy_unpack(data):
    """An exact copy of the former DroneCommandPacket.unpack() — the "old receiver"."""
    if len(data) < 7:
        return None
    if data[0:2] != b'\xAA\x55':
        return None
    seq, cmd_type, length = struct.unpack('BB B', data[2:5])
    payload = data[5:5 + length]
    received_crc = struct.unpack('H', data[5 + length:7 + length])[0]
    calc_crc = binascii.crc32(data[0:5 + length]) & 0xFFFF
    if calc_crc != received_crc:
        return None
    return seq, cmd_type, payload


def random_payload(rng, max_len=255):
    length = int(rng.integers(0, max_len + 1))
    return rng.integers(0, 256, size=length, dtype=np.uint8).tobytes()


def random_address(rng):
    return Address(int(rng.integers(0, 256)), int(rng.integers(0, 256)))


class TestFrameV1Compatibility(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(2026)

    def test_v1_frames_byte_identical_to_legacy(self):
        for _ in range(300):
            payload = random_payload(self.rng)
            seq, cmd = int(self.rng.integers(0, 256)), int(self.rng.integers(0, 256))
            self.assertEqual(DroneCommandPacket(seq, cmd, payload).pack(), legacy_pack(seq, cmd, payload))

    def test_v1_roundtrip_fields(self):
        payload = ControlPayload(0.1, -0.2, 0.3, 9.5).pack()
        packet = DroneCommandPacket(seq=42, cmd_type=DroneCommandPacket.CMD_SET_THRUST, payload=payload)
        decoded = DroneCommandPacket.unpack(packet.pack())
        self.assertIsNotNone(decoded)
        self.assertEqual((decoded.seq, decoded.cmd_type, decoded.payload), (42, 0x10, payload))
        self.assertEqual(decoded.version, 1)
        self.assertFalse(decoded.is_addressed)
        self.assertIsNone(decoded.src)
        self.assertIsNone(decoded.dst)
        self.assertEqual(len(packet.pack()), DroneCommandPacket.V1_OVERHEAD + len(payload))

    def test_legacy_receiver_reads_new_v1_and_ignores_v2(self):
        payload = b'\x01\x02\x03'
        v1 = DroneCommandPacket(5, 0x11, payload).pack()
        self.assertEqual(legacy_unpack(v1), (5, 0x11, payload))
        v2 = DroneCommandPacket(5, 0x11, payload, src=Address(1, 1), dst=Address(2, 1)).pack()
        self.assertIsNone(legacy_unpack(v2))          # old code silently ignores an addressed frame
        self.assertIsNotNone(DroneCommandPacket.unpack(v2))

    def test_header_alias_kept(self):
        self.assertEqual(DroneCommandPacket.HEADER, b'\xAA\x55')
        self.assertEqual(DroneCommandPacket.SYNC_V1, b'\xAA\x55')
        self.assertEqual(DroneCommandPacket.SYNC_V2, b'\xAA\x56')


class TestFrameV2Addressed(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(7)

    def test_v2_roundtrip_random(self):
        for _ in range(300):
            payload = random_payload(self.rng)
            seq, cmd = int(self.rng.integers(0, 256)), int(self.rng.integers(0, 256))
            src, dst = random_address(self.rng), random_address(self.rng)
            raw = DroneCommandPacket(seq, cmd, payload, src=src, dst=dst).pack()
            self.assertEqual(raw[:2], DroneCommandPacket.SYNC_V2)
            self.assertEqual(len(raw), DroneCommandPacket.V2_OVERHEAD + len(payload))
            decoded = DroneCommandPacket.unpack(raw)
            self.assertIsNotNone(decoded)
            self.assertEqual(decoded.version, 2)
            self.assertEqual((decoded.seq, decoded.cmd_type, decoded.payload), (seq, cmd, payload))
            self.assertEqual((decoded.src, decoded.dst), (src, dst))

    def test_v2_header_layout(self):
        raw = DroneCommandPacket(7, 0x11, b'\x02', src=Address(1, 1), dst=Address(2, 1)).pack()
        self.assertEqual(raw[:9], bytes([0xAA, 0x56, 7, 0x11, 1, 1, 2, 1, 1]))
        self.assertEqual(struct.unpack('<H', raw[-2:])[0], binascii.crc32(raw[:-2]) & 0xFFFF)

    def test_single_address_fills_broadcast(self):
        packet = DroneCommandPacket(1, 0x12, b'', dst=Address(2, 1))
        self.assertEqual(packet.version, 2)
        self.assertEqual(packet.src, Address.BROADCAST)
        packet = DroneCommandPacket(1, 0x12, b'', src=Address(1, 1))
        self.assertEqual(packet.dst, Address.BROADCAST)

    def test_payload_too_long_raises(self):
        with self.assertRaises(ValueError):
            DroneCommandPacket(1, 0x10, bytes(256)).pack()
        with self.assertRaises(ValueError):
            DroneCommandPacket(1, 0x10, bytes(256), src=Address(1, 1), dst=Address(2, 1)).pack()

    def test_is_for(self):
        packet = DroneCommandPacket(1, 0x10, b'', src=Address(1, 1), dst=Address(2, Address.ANY_NUMBER))
        self.assertTrue(packet.is_for(Address(2, 1)))
        self.assertTrue(packet.is_for(Address(2, 9)))
        self.assertFalse(packet.is_for(Address(3, 1)))
        self.assertTrue(DroneCommandPacket(1, 0x10, b'').is_for(Address(3, 1)))   # v1 — to everyone


class TestCorruptionAndTruncation(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(11)

    def _frames(self, count):
        frames = []
        for i in range(count):
            payload = random_payload(self.rng, max_len=64)
            if i % 2:
                frames.append(DroneCommandPacket(i % 256, 0x11, payload,
                                                 src=random_address(self.rng), dst=random_address(self.rng)).pack())
            else:
                frames.append(DroneCommandPacket(i % 256, 0x11, payload).pack())
        return frames

    def test_single_bit_flip_detected(self):
        misses = 0
        trials = 0
        for raw in self._frames(400):
            arr = np.frombuffer(raw, dtype=np.uint8).copy()
            for _ in range(5):
                flipped = arr.copy()
                idx = int(self.rng.integers(0, len(flipped)))
                flipped[idx] ^= np.uint8(1 << int(self.rng.integers(0, 8)))
                decoded = DroneCommandPacket.unpack(flipped.tobytes())
                trials += 1
                if decoded is not None:
                    misses += 1          # CRC16 collision (expected probability ~1/65536 per corruption)
        self.assertEqual(trials, 2000)
        self.assertLessEqual(misses, 1, f"corruptions missed: {misses} of {trials}")

    def test_truncated_frames_never_raise(self):
        for raw in self._frames(40):
            for cut in range(len(raw)):
                self.assertIsNone(DroneCommandPacket.unpack(raw[:cut]))

    def test_garbage_returns_none(self):
        for _ in range(200):
            garbage = self.rng.integers(0, 256, size=int(self.rng.integers(0, 300)), dtype=np.uint8).tobytes()
            DroneCommandPacket.unpack(garbage)   # must not raise exceptions
        self.assertIsNone(DroneCommandPacket.unpack(b''))
        self.assertIsNone(DroneCommandPacket.unpack(b'\xAA\x57\x00\x00\x00\x00\x00'))

    def test_split_stream_recovers_frames_from_noisy_stream(self):
        frames = self._frames(60)
        pieces = []
        for raw in frames:
            noise_len = int(self.rng.integers(0, 9))
            pieces.append(self.rng.integers(0, 256, size=noise_len, dtype=np.uint8).tobytes())
            pieces.append(raw)
        stream = b''.join(pieces)
        packets, remainder = DroneCommandPacket.split_stream(stream)
        self.assertEqual([p.pack() for p in packets], frames)
        self.assertEqual(remainder, b'')

        # the same tape, but cut into random pieces with the remainder carried over
        collected = []
        carry = b''
        cursor = 0
        while cursor < len(stream):
            step = int(self.rng.integers(1, 40))
            chunk = stream[cursor:cursor + step]
            cursor += step
            packets, carry = DroneCommandPacket.split_stream(carry + chunk)
            collected.extend(packets)
        self.assertEqual([p.pack() for p in collected], frames)
        self.assertEqual(carry, b'')

    def test_split_stream_keeps_partial_frame_as_remainder(self):
        raw = DroneCommandPacket(7, 0x11, b'\x02', src=Address(1, 1), dst=Address(2, 1)).pack()
        second = DroneCommandPacket(1, 0x10, b'\x00' * 4).pack()
        # garbage, a frame, a false sync word with a large "length", a frame, the start of the next frame
        stream = b'\x00\xAA' + raw + b'\xAA\x55\x01' + second + raw[:5]
        packets, remainder = DroneCommandPacket.split_stream(stream)
        self.assertEqual([p.pack() for p in packets], [raw, second])
        self.assertEqual(remainder, raw[:5])
        packets, remainder = DroneCommandPacket.split_stream(remainder + raw[5:])
        self.assertEqual([p.pack() for p in packets], [raw])
        self.assertEqual(remainder, b'')


class TestAddressing(unittest.TestCase):
    def test_pack_unpack(self):
        addr = Address(DeviceType.FLIGHT_CONTROLLER, 1)
        self.assertEqual(addr.pack(), b'\x02\x01')
        self.assertEqual(Address.unpack(b'\x02\x01\xFF'), addr)
        with self.assertRaises(ValueError):
            Address.unpack(b'\x02')
        with self.assertRaises(ValueError):
            Address(256, 0)
        with self.assertRaises(ValueError):
            Address(-1, 0)

    def test_matching_semantics(self):
        node = Address(2, 1)
        self.assertTrue(Address.BROADCAST.matches(node))
        self.assertTrue(Address(0, 7).matches(node))              # type 0 — to everyone
        self.assertTrue(Address(2, Address.ANY_NUMBER).matches(node))
        self.assertTrue(Address(2, 1).matches(node))
        self.assertFalse(Address(2, 2).matches(node))
        self.assertFalse(Address(3, 1).matches(node))
        self.assertFalse(Address(3, Address.ANY_NUMBER).matches(node))

    def test_parse_variants(self):
        self.assertEqual(Address.parse("2/1"), Address(2, 1))
        self.assertEqual(Address.parse("flight_controller/1"), Address(2, 1))
        self.assertEqual(Address.parse("simulator/*"), Address(4, Address.ANY_NUMBER))
        self.assertEqual(Address.from_json({"type": "camera_drone", "number": 1}), Address(3, 1))
        self.assertEqual(Address.from_json([5, "*"]), Address(5, 0xFF))
        self.assertEqual(Address.from_json("1/1"), Address(1, 1))
        for bad in ("2", "x/1", {"number": 1}, 3.5):
            with self.assertRaises((ValueError, TypeError)):
                Address.from_json(bad)

    def test_device_type_names_roundtrip(self):
        for code, name in DeviceType.NAMES.items():
            self.assertEqual(DeviceType.parse(name), code)
            self.assertEqual(DeviceType.name(code), name)
        self.assertEqual(DeviceType.name(200), "type_200")
        with self.assertRaises(ValueError):
            DeviceType.parse("warp_drive")

    def test_sortable_and_hashable(self):
        addrs = {Address(1, 1), Address(1, 1), Address(2, 0)}
        self.assertEqual(len(addrs), 2)
        self.assertEqual(sorted(addrs), [Address(1, 1), Address(2, 0)])
        self.assertEqual(str(Address(2, 1)), "2/1")


class TestRoutingTable(unittest.TestCase):
    def test_default_json_resolves(self):
        self.assertTrue(os.path.isfile(RoutingTable.default_path()))
        table = RoutingTable.from_json()
        self.assertEqual(table.local_address, Address(DeviceType.MOBILE_NODE, 1))
        self.assertEqual(table.resolve(Address(2, 1)).via, "serial")        # exact address
        self.assertEqual(table.resolve(Address(2, 1)).profile, "fpv_f405")
        self.assertEqual(table.resolve(Address(2, 9)).via, "udp")           # whole type
        self.assertEqual(table.resolve(Address(3, 1)).via, "vendor_app")
        self.assertEqual(table.resolve(Address(3, 1)).profile, "neo2")
        self.assertEqual(table.resolve(Address(4, 3)).via, "local")
        self.assertEqual(table.resolve(Address.BROADCAST).via, "udp")
        self.assertEqual(table.resolve(None).via, "udp")                    # v1 frame without an address
        self.assertEqual(table.resolve(Address(9, 9)).via, "drop")          # default route
        self.assertFalse(table.is_deliverable(Address(9, 9)))
        self.assertTrue(table.is_deliverable(Address(2, 1)))

    def test_routes_reference_existing_profiles(self):
        table = RoutingTable.from_json()
        profiles = set(list_profiles())
        referenced = {route.profile for route in table if route.profile}
        self.assertTrue(referenced, "the routing table has no references to profiles")
        self.assertTrue(referenced <= profiles, f"non-existent profiles: {referenced - profiles}")

    def test_specificity_wins_over_file_order(self):
        table = RoutingTable.from_dict({
            "schema_version": 1,
            "routes": [
                {"dst": "default", "via": "drop"},
                {"dst": {"type": 2, "number": "*"}, "via": "udp", "endpoint": "a"},
                {"dst": {"type": 2, "number": 1}, "via": "serial", "endpoint": "b"},
            ],
        })
        self.assertEqual(table.resolve(Address(2, 1)).endpoint, "b")
        self.assertEqual(table.resolve(Address(2, 2)).endpoint, "a")
        self.assertTrue(table.resolve(Address(7, 7)).is_default)
        self.assertEqual(len(table), 3)

    def test_resolve_packet_and_invalid_route(self):
        table = RoutingTable.from_json()
        packet = DroneCommandPacket(1, 0x10, b'', src=Address(1, 1), dst=Address(2, 1))
        self.assertEqual(table.resolve_packet(packet).via, "serial")
        with self.assertRaises(ValueError):
            Route.from_dict({"dst": "default", "via": "carrier_pigeon"})
        with self.assertRaises(ValueError):
            RoutingTable.from_dict({"schema_version": 2, "routes": []})


class TestTransmitterReceiverAddressing(unittest.TestCase):
    def test_addressed_delivery(self):
        tx = MobileTransmitter(DroneCommandPacket, src=Address(1, 1), dst=Address(2, 1))
        rx_target = DroneReceiver(address=Address(2, 1))
        rx_other = DroneReceiver(address=Address(2, 2))
        rx_legacy = DroneReceiver()
        frame = tx.pack_thrust(3.5)
        self.assertEqual(frame[:2], DroneCommandPacket.SYNC_V2)
        self.assertTrue(rx_target.process_raw_data(frame))
        self.assertFalse(rx_other.process_raw_data(frame))
        self.assertTrue(rx_legacy.process_raw_data(frame))
        self.assertEqual(rx_other.dropped_foreign, 1)
        cmd = rx_target.get_next_command()
        self.assertEqual(cmd.cmd_type, DroneCommandPacket.CMD_SET_THRUST)
        self.assertAlmostEqual(struct.unpack('f', cmd.payload)[0], 3.5, places=5)
        self.assertEqual(cmd.src, Address(1, 1))

    def test_type_wide_and_broadcast(self):
        rx1, rx2 = DroneReceiver(address=Address(2, 1)), DroneReceiver(address=Address(2, 2))
        tx_type = MobileTransmitter(DroneCommandPacket, src=Address(1, 1), dst=Address(2, Address.ANY_NUMBER))
        frame = tx_type.pack_action(1)
        self.assertTrue(rx1.process_raw_data(frame) and rx2.process_raw_data(frame))
        tx_bcast = MobileTransmitter(DroneCommandPacket, src=Address(1, 1), dst=Address.BROADCAST)
        frame = tx_bcast.pack_mode_change(2)
        self.assertTrue(rx1.process_raw_data(frame) and rx2.process_raw_data(frame))

    def test_legacy_transmitter_still_accepted_by_addressed_receiver(self):
        tx = MobileTransmitter(DroneCommandPacket)
        rx = DroneReceiver(address=Address(2, 1))
        frame = tx.pack_thrust(1.0)
        self.assertEqual(frame[:2], DroneCommandPacket.SYNC_V1)
        self.assertTrue(rx.process_raw_data(frame))
        self.assertFalse(rx.process_raw_data(frame[:-1]))
        self.assertEqual(rx.dropped_invalid, 1)


class TestBatteryStatusPayload(unittest.TestCase):
    def test_roundtrip_inside_v2_frame(self):
        payload = BatteryStatusPayload(voltage_v=15.2, percent=63, cell_count=4,
                                       flags=BatteryStatusPayload.FLAG_LOW)
        self.assertEqual(BatteryStatusPayload.SIZE, 7)
        packet = DroneCommandPacket(9, DroneCommandPacket.CMD_BATTERY_STATUS, payload.pack(),
                                    src=Address(2, 1), dst=Address(1, 1))
        decoded = DroneCommandPacket.unpack(packet.pack())
        self.assertEqual(decoded.cmd_type, 0x20)
        status = BatteryStatusPayload.unpack(decoded.payload)
        self.assertAlmostEqual(status.voltage_v, 15.2, places=4)
        self.assertEqual((status.percent, status.cell_count, status.flags), (63, 4, 0x01))
        self.assertAlmostEqual(status.cell_voltage_or_none, 3.8, places=4)

    def test_unknown_percent(self):
        status = BatteryStatusPayload.unpack(BatteryStatusPayload(voltage_v=7.4).pack())
        self.assertIsNone(status.percent_or_none)
        self.assertIsNone(status.cell_voltage_or_none)
        self.assertIsNone(BatteryStatusPayload.unpack(b'\x00\x00'))


if __name__ == "__main__":
    unittest.main()
