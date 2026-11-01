"""Tests of the web visualizer (visualizer/): the WebSocket protocol, the simulator bridge, the server.

Run from the src/ directory:   PYTHONPATH=. python3 tests/test_visualizer.py
Dependencies: standard library + numpy (via simulator/). No browser or npm is needed:
three.js is replaced by a stub in a temporary directory.
"""
import asyncio
import base64
import json
import math
import os
import tempfile
import unittest

import numpy as np

from simulator.cinematography import CompositionAnalyzer, GOLDEN_X, GOLDEN_Y, THIRDS_X, THIRDS_Y
from visualizer import protocol
from visualizer.server import STATIC_DIR, VisualizerServer
from visualizer.sim_bridge import (
    ASPECT,
    DEMO_DURATION,
    DEMO_SCHEDULE,
    FOV_DEG,
    FRAMINGS,
    SimulationBridge,
    look_at_yaw,
    solve_gimbal,
)

TARGET = np.array([3.0, 3.0, 1.8])


# ============================================================ WebSocket protocol
class TestProtocol(unittest.TestCase):
    def test_accept_key_rfc6455_example(self):
        # Example from RFC 6455, section 1.3
        self.assertEqual(protocol.compute_accept("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")

    def test_handshake_response(self):
        resp = protocol.build_handshake_response("dGhlIHNhbXBsZSBub25jZQ==").decode("ascii")
        self.assertTrue(resp.startswith("HTTP/1.1 101 "))
        self.assertIn("Upgrade: websocket\r\n", resp)
        self.assertIn("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n", resp)
        self.assertTrue(resp.endswith("\r\n\r\n"))

    def test_parse_http_request(self):
        raw = b"GET /ws?x=1 HTTP/1.1\r\nHost: localhost\r\nUpgrade: WebSocket\r\nConnection: keep-alive, Upgrade\r\n\r\n"
        method, path, headers = protocol.parse_http_request(raw)
        self.assertEqual(method, "GET")
        self.assertEqual(path, "/ws?x=1")
        self.assertEqual(headers["upgrade"], "WebSocket")
        self.assertFalse(protocol.is_websocket_upgrade(headers))  # no Sec-WebSocket-Key
        headers["sec-websocket-key"] = "abc"
        self.assertTrue(protocol.is_websocket_upgrade(headers))
        with self.assertRaises(protocol.ProtocolError):
            protocol.parse_http_request(b"GARBAGE\r\n\r\n")

    def test_roundtrip_unmasked(self):
        frame = protocol.encode_text("héllo wörld ✓")
        decoded, consumed = protocol.decode_frame(frame)
        self.assertEqual(consumed, len(frame))
        self.assertTrue(decoded.fin)
        self.assertEqual(decoded.opcode, protocol.OP_TEXT)
        self.assertFalse(decoded.masked)
        self.assertEqual(decoded.payload.decode("utf-8"), "héllo wörld ✓")

    def test_roundtrip_masked_all_length_classes(self):
        for n in (0, 1, 125, 126, 127, 65535, 65536, 70000):
            payload = bytes((i * 7) % 256 for i in range(n))
            frame = protocol.encode_frame(payload, protocol.OP_BINARY, mask=True)
            decoded, consumed = protocol.decode_frame(frame)
            self.assertEqual(consumed, len(frame), n)
            self.assertTrue(decoded.masked)
            self.assertEqual(decoded.payload, payload, n)

    def test_partial_frame_waits_for_more_data(self):
        frame = protocol.encode_frame(b"x" * 300, mask=True)
        for cut in (1, 2, 3, 5, 100, len(frame) - 1):
            self.assertEqual(protocol.decode_frame(frame[:cut]), (None, 0), cut)

    def test_fragmented_message_assembled_with_control_frame_inside(self):
        decoder = protocol.MessageDecoder()
        part1 = protocol.encode_frame(b"hello, ", protocol.OP_TEXT, fin=False)
        ping = protocol.encode_ping(b"p")
        part2 = protocol.encode_frame(b"world", protocol.OP_CONTINUATION, fin=True)
        data = part1 + ping + part2
        messages = []
        for i in range(0, len(data), 3):          # feed in small pieces
            messages.extend(decoder.feed(data[i:i + 3]))
        self.assertEqual(messages, [(protocol.OP_PING, b"p"), (protocol.OP_TEXT, b"hello, world")])

    def test_decoder_requires_mask_from_client(self):
        decoder = protocol.MessageDecoder(require_masked=True)
        with self.assertRaises(protocol.ProtocolError):
            decoder.feed(protocol.encode_text("unmasked"))
        self.assertEqual(protocol.MessageDecoder(require_masked=True).feed(protocol.encode_text("ok", mask=True)),
                         [(protocol.OP_TEXT, b"ok")])

    def test_protocol_errors(self):
        with self.assertRaises(protocol.ProtocolError):           # RSV bits
            protocol.decode_frame(bytes([0x80 | 0x40 | 0x1, 0x00]))
        with self.assertRaises(protocol.ProtocolError):           # continuation without a start
            protocol.MessageDecoder().feed(protocol.encode_frame(b"x", protocol.OP_CONTINUATION))
        with self.assertRaises(ValueError):                       # control frame > 125 bytes
            protocol.encode_frame(b"x" * 126, protocol.OP_PING)
        with self.assertRaises(protocol.ProtocolError):           # unknown opcode
            protocol.decode_frame(bytes([0x80 | 0x3, 0x00]))

    def test_close_frame_payload(self):
        frame = protocol.encode_close(protocol.CLOSE_NORMAL, "bye")
        decoded, _ = protocol.decode_frame(frame)
        self.assertEqual(decoded.opcode, protocol.OP_CLOSE)
        self.assertEqual(protocol.parse_close_payload(decoded.payload), (1000, "bye"))
        self.assertEqual(protocol.parse_close_payload(b""), (None, ""))


# ============================================================ gimbal geometry
class TestSolveGimbal(unittest.TestCase):
    POSITIONS = [(0.0, 0.0, 2.0), (-4.0, 1.0, 3.5), (6.0, -2.0, 0.5), (2.9, 3.1, 1.8), (-7.0, 8.0, 4.5)]

    def test_projection_hits_requested_point_for_all_framings(self):
        for framing, (u_d, v_d) in FRAMINGS.items():
            for pos in self.POSITIONS:
                drone = np.array(pos)
                yaw, pitch = solve_gimbal(drone, TARGET, u_d, v_d)
                cam = CompositionAnalyzer._world_to_camera(TARGET, drone, yaw, pitch)
                uv = CompositionAnalyzer._camera_to_image(cam, FOV_DEG, ASPECT)
                self.assertIsNotNone(uv, (framing, pos))
                self.assertAlmostEqual(uv[0], u_d, places=9, msg=(framing, pos))
                self.assertAlmostEqual(uv[1], v_d, places=9, msg=(framing, pos))

    def test_center_framing_is_pure_look_at(self):
        drone = np.array([0.0, 0.0, 2.0])
        yaw, _ = solve_gimbal(drone, TARGET, 0.0, 0.0)
        self.assertAlmostEqual(yaw, look_at_yaw(drone, TARGET), places=12)
        self.assertAlmostEqual(look_at_yaw(np.zeros(3), np.array([0.0, 1.0, 0.0])), 0.0)       # +Y -> yaw 0
        self.assertAlmostEqual(look_at_yaw(np.zeros(3), np.array([1.0, 0.0, 0.0])), math.pi / 2)  # +X -> yaw 90°

    def test_degenerate_directly_above_target(self):
        drone = np.array([3.0, 3.0, 6.0])
        yaw, pitch = solve_gimbal(drone, TARGET, 0.0, 0.0, fallback_yaw=0.7)
        self.assertEqual(yaw, 0.7)
        self.assertAlmostEqual(pitch, math.pi / 2)
        cam = CompositionAnalyzer._world_to_camera(TARGET, drone, yaw, pitch)
        uv = CompositionAnalyzer._camera_to_image(cam, FOV_DEG, ASPECT)
        self.assertAlmostEqual(uv[0], 0.0)
        self.assertAlmostEqual(uv[1], 0.0)


# ============================================================ simulator bridge
class TestSimulationBridge(unittest.TestCase):
    def setUp(self):
        self.bridge = SimulationBridge(dt=0.02)

    def test_snapshot_schema_and_json(self):
        snap = self.bridge.snapshot()
        json.dumps(snap)                       # no numpy types
        json.dumps(self.bridge.hello_message())
        for key in ("type", "t", "epoch", "plan_version", "drone", "camera", "target", "composition", "movement", "sim"):
            self.assertIn(key, snap)
        self.assertEqual(snap["type"], "state")
        self.assertEqual(len(snap["drone"]["pos"]), 3)
        self.assertEqual(snap["camera"]["fov_deg"], FOV_DEG)
        self.assertIsNone(snap["movement"])
        self.assertTrue(snap["target"]["in_frame"])
        self.assertIsInstance(snap["target"]["in_frame"], bool)

    def test_grid_constants_come_from_simulator(self):
        grid = self.bridge.config()["grid"]
        self.assertEqual(grid["thirds_x"], list(THIRDS_X))
        self.assertEqual(grid["thirds_y"], list(THIRDS_Y))
        self.assertEqual(grid["golden_x"], list(GOLDEN_X))
        self.assertEqual(grid["golden_y"], list(GOLDEN_Y))

    def test_framing_scores(self):
        center = SimulationBridge(framing="center").snapshot()["composition"]
        thirds = SimulationBridge(framing="thirds_left").snapshot()["composition"]
        golden = SimulationBridge(framing="golden_right").snapshot()["composition"]
        self.assertAlmostEqual(thirds["thirds"], 1.0, places=4)
        self.assertAlmostEqual(golden["golden"], 1.0, places=4)
        self.assertLess(center["thirds"], 1.0)
        self.assertGreater(center["thirds"], 0.3)
        with self.assertRaises(ValueError):
            SimulationBridge(framing="unknown")

    def test_push_in_reaches_end_distance_and_plan_is_consistent(self):
        ack = self.bridge.handle_command({"cmd": "push_in", "end_distance": 2.0, "duration": 1.0})
        self.assertEqual(ack["type"], "ack")
        self.assertTrue(self.bridge.cinematic.is_active())
        plan = self.bridge.plan_message()
        self.assertEqual(plan["name"], "push_in")
        self.assertGreater(len(plan["path"]), 10)
        np.testing.assert_allclose(plan["path"][0], [0.0, 0.0, 2.0], atol=1e-6)
        self.assertAlmostEqual(np.linalg.norm(np.array(plan["path"][-1]) - TARGET), 2.0, delta=0.01)
        for _ in range(60):                    # 1.2 s > duration
            self.bridge.step()
        snap = self.bridge.snapshot()
        self.assertAlmostEqual(snap["target"]["distance"], 2.0, delta=0.01)
        self.assertIsNone(snap["movement"])
        self.assertAlmostEqual(snap["t"], 1.2, places=6)
        self.assertEqual(self.bridge.plan_message()["path"], [])

    def test_movement_progress_and_velocity_reported(self):
        self.bridge.handle_command({"cmd": "pull_out", "end_distance": 8.0, "duration": 2.0})
        for _ in range(25):
            self.bridge.step()
        snap = self.bridge.snapshot()
        self.assertEqual(snap["movement"]["name"], "pull_out")
        self.assertAlmostEqual(snap["movement"]["progress"], 0.25, places=3)
        self.assertGreater(np.linalg.norm(snap["drone"]["vel"]), 0.0)

    def test_sweep_keeps_radius_and_altitude(self):
        self.bridge.handle_command({"cmd": "sweep", "arc_deg": 180.0, "duration": 1.0})
        radius0 = math.hypot(*(self.bridge.drone.pos[:2] - TARGET[:2]))
        for _ in range(30):
            self.bridge.step()
            r = math.hypot(*(self.bridge.drone.pos[:2] - TARGET[:2]))
            self.assertAlmostEqual(r, radius0, delta=1e-6)
            self.assertAlmostEqual(self.bridge.drone.pos[2], 2.0, delta=1e-9)

    def test_demo_replays_main_schedule(self):
        self.assertEqual([n for _, n, _ in DEMO_SCHEDULE], ["push_in", "sweep", "pull_out", "push_in"])
        ack = self.bridge.handle_command({"cmd": "demo"})
        self.assertTrue(ack["ok"])
        self.assertTrue(self.bridge.demo_running)
        seen = set()
        for _ in range(int((DEMO_DURATION + 0.5) / self.bridge.dt)):
            self.bridge.step()
            if self.bridge.movement_name:
                seen.add(self.bridge.movement_name)
        self.assertEqual(seen, {"push_in", "sweep", "pull_out"})
        self.assertFalse(self.bridge.demo_running)
        # the last push-in in main.py ends at 2.5 m
        self.assertAlmostEqual(self.bridge.snapshot()["target"]["distance"], 2.5, delta=0.01)

    def test_pause_and_resume(self):
        self.bridge.handle_command({"cmd": "pause"})
        for _ in range(10):
            self.bridge.step()
        self.assertEqual(self.bridge.time, 0.0)
        self.assertTrue(self.bridge.snapshot()["sim"]["paused"])
        self.assertEqual(self.bridge.handle_command({"cmd": "toggle_pause"})["paused"], False)
        self.bridge.step()
        self.assertAlmostEqual(self.bridge.time, 0.02)

    def test_reset_restores_initial_state(self):
        self.bridge.handle_command({"cmd": "push_in", "duration": 0.5})
        for _ in range(40):
            self.bridge.step()
        ack = self.bridge.handle_command({"cmd": "reset"})
        self.assertEqual(ack["epoch"], 1)
        snap = self.bridge.snapshot()
        self.assertEqual(snap["t"], 0.0)
        self.assertEqual(snap["drone"]["pos"], [0.0, 0.0, 2.0])
        self.assertIsNone(snap["movement"])
        self.assertEqual(len(self.bridge.trail), 1)

    def test_set_target_moves_human_and_reaims_camera(self):
        ack = self.bridge.handle_command({"cmd": "set_target", "pos": [-2.0, 4.0, 1.6]})
        self.assertTrue(ack["ok"])
        snap = self.bridge.snapshot()
        self.assertEqual(snap["target"]["pos"], [-2.0, 4.0, 1.6])
        self.assertAlmostEqual(snap["target"]["image"][0], 0.0, places=4)   # center framing
        self.assertAlmostEqual(snap["target"]["image"][1], 0.0, places=4)
        self.assertEqual(self.bridge.handle_command({"cmd": "set_framing", "mode": "golden_left"})["framing"], "golden_left")
        self.assertAlmostEqual(self.bridge.snapshot()["composition"]["golden"], 1.0, places=4)

    def test_invalid_commands_are_rejected_without_side_effects(self):
        before = self.bridge.snapshot()
        cases = [
            {"cmd": "sweep", "radius": "x"},
            {"cmd": "push_in", "duration": -1},
            {"cmd": "set_target", "pos": [99, 0, 0]},
            {"cmd": "set_target", "pos": [1, 2]},
            {"cmd": "set_framing", "mode": "diagonal"},
            {"cmd": "nope"},
            {"nocmd": 1},
            "not a dict",
        ]
        for case in cases:
            result = self.bridge.handle_command(case)
            self.assertEqual(result["type"], "error", case)
            self.assertIn("message", result)
        self.assertFalse(self.bridge.cinematic.is_active())
        self.assertEqual(self.bridge.snapshot()["drone"], before["drone"])

    def test_trail_is_capped(self):
        bridge = SimulationBridge(trail_max=50)
        bridge.handle_command({"cmd": "sweep", "arc_deg": 360.0, "duration": 2.0})
        for _ in range(200):
            bridge.step()
        self.assertEqual(len(bridge.trail), 50)
        self.assertEqual(len(bridge.hello_message()["trail"]), 50)

    def test_simulator_drone_physics_untouched(self):
        """The bridge does not call Drone.update(): the control buffers stay in the hover state."""
        from simulator.physics import G, MASS
        self.bridge.handle_command({"cmd": "push_in", "duration": 0.5})
        for _ in range(10):
            self.bridge.step()
        self.assertAlmostEqual(self.bridge.drone.thrust, MASS * G)
        self.assertFalse(self.bridge.drone.is_crashed)


# ============================================================ server (HTTP + WebSocket)
class RawWsClient:
    """A minimal client on raw sockets: we test the server without external libraries."""

    def __init__(self, reader, writer):
        self.reader = reader
        self.writer = writer
        self.decoder = protocol.MessageDecoder()
        self.pending = []

    @classmethod
    async def connect(cls, port, path="/ws"):
        reader, writer = await asyncio.open_connection("127.0.0.1", port)
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        writer.write((f"GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\n"
                      f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        await writer.drain()
        head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 5)
        return cls(reader, writer), key, head.decode("latin-1")

    async def recv(self, timeout=3.0):
        while not self.pending:
            data = await asyncio.wait_for(self.reader.read(65536), timeout)
            if not data:
                raise ConnectionError("server closed connection")
            self.pending.extend(self.decoder.feed(data))
        return self.pending.pop(0)

    async def recv_json(self, predicate=None, timeout=5.0):
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        while True:
            remaining = deadline - loop.time()
            if remaining <= 0:
                raise TimeoutError("no matching message")
            opcode, payload = await self.recv(remaining)
            if opcode != protocol.OP_TEXT:
                continue
            msg = json.loads(payload.decode("utf-8"))
            if predicate is None or predicate(msg):
                return msg

    def send_json(self, obj):
        self.writer.write(protocol.encode_text(json.dumps(obj), mask=True))

    async def close(self):
        self.writer.close()
        try:
            await self.writer.wait_closed()
        except Exception:
            pass


async def http_request(port, path, method="GET"):
    reader, writer = await asyncio.open_connection("127.0.0.1", port)
    writer.write(f"{method} {path} HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n".encode("latin-1"))
    await writer.drain()
    raw = await asyncio.wait_for(reader.read(), 5)
    writer.close()
    try:
        await writer.wait_closed()
    except Exception:
        pass
    head, _, body = raw.partition(b"\r\n\r\n")
    lines = head.decode("latin-1").split("\r\n")
    status = int(lines[0].split(" ")[1])
    headers = {}
    for line in lines[1:]:
        name, _, value = line.partition(":")
        headers[name.strip().lower()] = value.strip()
    return status, headers, body


class TestServer(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        vendor = os.path.join(self.tmp.name, "three")
        os.makedirs(os.path.join(vendor, "build"))
        with open(os.path.join(vendor, "build", "three.module.js"), "w", encoding="utf-8") as fh:
            fh.write("export const REVISION = 'stub';\n")
        self.bridge = SimulationBridge(dt=0.02)
        self.server = VisualizerServer(self.bridge, host="127.0.0.1", port=0, fps=50.0, vendor_dir=vendor)
        await self.server.start()
        self.port = self.server.port

    async def asyncTearDown(self):
        await self.server.stop()
        self.tmp.cleanup()

    async def test_index_and_static_served_with_correct_mime(self):
        status, headers, body = await http_request(self.port, "/")
        self.assertEqual(status, 200)
        self.assertTrue(headers["content-type"].startswith("text/html"))
        self.assertIn(b"importmap", body)
        self.assertIn(b"/vendor/three/build/three.module.js", body)
        status, headers, body = await http_request(self.port, "/static/app.js")
        self.assertEqual(status, 200)
        self.assertTrue(headers["content-type"].startswith("text/javascript"))
        self.assertIn(b"from 'three'", body)
        status, headers, _ = await http_request(self.port, "/static/style.css")
        self.assertEqual(status, 200)
        self.assertTrue(headers["content-type"].startswith("text/css"))

    async def test_vendor_three_served_from_node_modules(self):
        status, headers, body = await http_request(self.port, "/vendor/three/build/three.module.js")
        self.assertEqual(status, 200)
        self.assertTrue(headers["content-type"].startswith("text/javascript"))
        self.assertEqual(body, b"export const REVISION = 'stub';\n")
        self.assertTrue(self.server.three_installed())

    async def test_missing_three_gives_helpful_404(self):
        status, _, body = await http_request(self.port, "/vendor/three/examples/jsm/missing.js")
        self.assertEqual(status, 404)
        self.assertIn("npm install".encode("utf-8"), body)

    async def test_path_traversal_blocked(self):
        for path in ("/static/../server.py", "/static/%2e%2e/server.py", "/vendor/three/../../server.py",
                     "/static//app.js", "/etc/passwd", "/../index.html", "/static/./app.js"):
            status, _, _ = await http_request(self.port, path)
            self.assertEqual(status, 404, path)
        self.assertIsNone(self.server.resolve_static("/static/../server.py"))
        self.assertIsNone(self.server.resolve_static("/static/app.js\x00"))
        self.assertEqual(self.server.resolve_static("/"), os.path.realpath(os.path.join(STATIC_DIR, "index.html")))

    async def test_method_not_allowed_and_head(self):
        status, _, _ = await http_request(self.port, "/", method="POST")
        self.assertEqual(status, 405)
        status, headers, body = await http_request(self.port, "/", method="HEAD")
        self.assertEqual(status, 200)
        self.assertGreater(int(headers["content-length"]), 0)
        self.assertEqual(body, b"")

    async def test_websocket_upgrade_on_wrong_path_is_404(self):
        client, _, head = await RawWsClient.connect(self.port, path="/other")
        self.assertIn(" 404 ", head)
        await client.close()

    async def test_websocket_stream_and_commands(self):
        client, key, head = await RawWsClient.connect(self.port)
        try:
            self.assertIn(" 101 ", head)
            self.assertIn(f"Sec-WebSocket-Accept: {protocol.compute_accept(key)}", head)

            hello = await client.recv_json()
            self.assertEqual(hello["type"], "hello")
            self.assertEqual(hello["config"]["grid"]["thirds_x"], list(THIRDS_X))
            self.assertIn("trail", hello)
            self.assertEqual(hello["plan"]["path"], [])
            self.assertEqual(hello["state"]["type"], "state")

            state = await client.recv_json(lambda m: m["type"] == "state")
            self.assertIn("composition", state)

            client.send_json({"cmd": "push_in", "end_distance": 2.0, "duration": 1.0})
            ack = await client.recv_json(lambda m: m["type"] in ("ack", "error"))
            self.assertEqual(ack["type"], "ack", ack)
            self.assertEqual(ack["cmd"], "push_in")
            plan = await client.recv_json(lambda m: m["type"] == "plan")
            self.assertEqual(plan["name"], "push_in")
            self.assertGreater(len(plan["path"]), 10)
            moving = await client.recv_json(lambda m: m["type"] == "state" and m["movement"] is not None)
            self.assertEqual(moving["movement"]["name"], "push_in")

            client.send_json({"cmd": "set_framing", "mode": "thirds_right"})
            ack = await client.recv_json(lambda m: m["type"] in ("ack", "error"))
            self.assertEqual(ack.get("framing"), "thirds_right")
            framed = await client.recv_json(lambda m: m["type"] == "state" and m["composition"]["framing"] == "thirds_right")
            self.assertAlmostEqual(framed["composition"]["thirds"], 1.0, places=3)

            client.send_json({"cmd": "sweep", "radius": "bad"})
            err = await client.recv_json(lambda m: m["type"] in ("ack", "error"))
            self.assertEqual(err["type"], "error")

            client.writer.write(protocol.encode_text("not json", mask=True))
            err = await client.recv_json(lambda m: m["type"] == "error")
            self.assertIn("JSON", err["message"])

            client.writer.write(protocol.encode_ping(b"ping!", mask=True))
            while True:
                opcode, payload = await client.recv()
                if opcode == protocol.OP_PONG:
                    self.assertEqual(payload, b"ping!")
                    break

            client.writer.write(protocol.encode_close(protocol.CLOSE_NORMAL, "done", mask=True))
            while True:
                opcode, payload = await client.recv()
                if opcode == protocol.OP_CLOSE:
                    self.assertEqual(protocol.parse_close_payload(payload)[0], protocol.CLOSE_NORMAL)
                    break
            await asyncio.sleep(0.05)
            self.assertEqual(len(self.server.clients), 0)
        finally:
            await client.close()

    async def test_second_client_gets_trail_history(self):
        first, _, _ = await RawWsClient.connect(self.port)
        await first.recv_json()
        first.send_json({"cmd": "push_in", "duration": 0.3})
        await first.recv_json(lambda m: m["type"] == "state" and m["movement"] is None and m["t"] > 0.4)
        second, _, _ = await RawWsClient.connect(self.port)
        hello = await second.recv_json()
        self.assertGreater(len(hello["trail"]), 10)
        self.assertEqual(len(self.server.clients), 2)
        await first.close()
        await second.close()


if __name__ == "__main__":
    unittest.main()
