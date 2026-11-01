"""Web visualizer for the simulator: HTTP static files + a WebSocket state stream.

Run (from the src/ directory):
    PYTHONPATH=. python3 -m visualizer.server                 # http://127.0.0.1:8765
    PYTHONPATH=. python3 -m visualizer.server --demo          # the main.py demo starts on the first connection
    PYTHONPATH=. python3 -m visualizer.server --framing thirds_left --target 3 3 1.8 --fps 30

Before the first run, once:  cd visualizer && npm install   (three.js, MIT license)

Protocol (JSON text over WebSocket, path /ws):
  server -> client: hello  {config, trail, plan, state}   -- once on connection
                    state  {t, drone, camera, target, composition, movement, sim, ...} -- every frame
                    plan   {version, name, path}         -- when a movement starts/finishes
                    ack / error                          -- a reply to a command
  client -> server: {"cmd": "push_in" | "pull_out" | "sweep" | "demo" | "stop" | "pause" | "resume" |
                     "toggle_pause" | "reset" | "set_framing" | "set_target" | "set_drone", ...parameters}

Dependencies: standard library + numpy only (via simulator/).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import sys
import time
from typing import Any, Dict, Optional, Set
from urllib.parse import unquote, urlsplit

from visualizer import protocol
from visualizer.sim_bridge import FRAMINGS, SimulationBridge

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(HERE, "static")
VENDOR_THREE_DIR = os.path.join(HERE, "node_modules", "three")
THREE_ENTRY = os.path.join("build", "three.module.js")

CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".map": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
    ".wasm": "application/wasm",
    ".txt": "text/plain; charset=utf-8",
    ".md": "text/markdown; charset=utf-8",
}

MAX_WRITE_BUFFER = 1 << 20   # bytes in a client's outgoing buffer, beyond which state frames are skipped
REQUEST_LIMIT = 64 * 1024    # maximum size of HTTP headers
HANDSHAKE_TIMEOUT = 10.0

log = logging.getLogger("visualizer")


def _json_bytes(obj: Any) -> bytes:
    return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


class Client:
    """A single WebSocket connection with a browser."""

    def __init__(self, writer: asyncio.StreamWriter, peer: Any):
        self.writer = writer
        self.peer = peer
        self.dropped = 0

    def send_frame(self, frame: bytes, important: bool = True) -> bool:
        transport = self.writer.transport
        if transport is None or transport.is_closing():
            return False
        if not important and transport.get_write_buffer_size() > MAX_WRITE_BUFFER:
            self.dropped += 1   # the client cannot keep up -- a state frame can be skipped
            return False
        self.writer.write(frame)
        return True

    def send_json(self, obj: Any, important: bool = True) -> bool:
        return self.send_frame(protocol.encode_frame(_json_bytes(obj), protocol.OP_TEXT), important)


class VisualizerServer:
    """An asyncio server: static files (/, /static/*, /vendor/three/*) and WebSocket (/ws)."""

    def __init__(self,
                 bridge: SimulationBridge,
                 host: str = "127.0.0.1",
                 port: int = 8765,
                 fps: float = 50.0,
                 static_dir: str = STATIC_DIR,
                 vendor_dir: str = VENDOR_THREE_DIR,
                 demo_on_connect: bool = False):
        self.bridge = bridge
        self.host = host
        self.port = port
        self.fps = max(1.0, float(fps))
        self.static_dir = static_dir
        self.vendor_dir = vendor_dir
        self.demo_on_connect = demo_on_connect
        self.clients: Set[Client] = set()
        self._server: Optional[asyncio.base_events.Server] = None
        self._sim_task: Optional[asyncio.Task] = None
        self._demo_started = False
        self.frames_sent = 0

    # ------------------------------------------------------------------ lifecycle
    async def start(self) -> None:
        self._server = await asyncio.start_server(
            self._handle_connection, self.host, self.port, limit=REQUEST_LIMIT)
        sock = self._server.sockets[0]
        self.port = sock.getsockname()[1]
        self._sim_task = asyncio.create_task(self._sim_loop(), name="visualizer-sim-loop")

    async def stop(self) -> None:
        if self._sim_task is not None:
            self._sim_task.cancel()
            try:
                await self._sim_task
            except (asyncio.CancelledError, Exception):
                pass
            self._sim_task = None
        for client in list(self.clients):
            try:
                client.writer.write(protocol.encode_close(protocol.CLOSE_GOING_AWAY, "server shutdown"))
                client.writer.close()
            except Exception:
                pass
        self.clients.clear()
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
            self._server = None

    async def serve_forever(self) -> None:
        if self._server is None:
            await self.start()
        try:
            await self._server.serve_forever()
        except asyncio.CancelledError:
            pass

    @property
    def url(self) -> str:
        return f"http://{self.host}:{self.port}/"

    def three_installed(self) -> bool:
        return os.path.isfile(os.path.join(self.vendor_dir, THREE_ENTRY))

    # ------------------------------------------------------------------ simulation loop
    async def _sim_loop(self) -> None:
        dt = self.bridge.dt
        broadcast_interval = 1.0 / self.fps
        next_step = time.perf_counter()
        last_broadcast = 0.0
        last_plan_version = self.bridge.plan_version
        while True:
            now = time.perf_counter()
            steps = 0
            while next_step <= now and steps < 10:   # catch up with real time, but at most 10 steps
                self.bridge.step()
                next_step += dt
                steps += 1
            if next_step < now:
                next_step = now                     # fell too far behind -- do not accumulate debt
            if self.bridge.plan_version != last_plan_version:
                last_plan_version = self.bridge.plan_version
                self.broadcast(self.bridge.plan_message(), important=True)
            if self.clients and now - last_broadcast >= broadcast_interval:
                last_broadcast = now
                self.broadcast(self.bridge.snapshot(), important=False)
            await asyncio.sleep(max(0.0, next_step - time.perf_counter()))

    def broadcast(self, obj: Any, important: bool) -> int:
        if not self.clients:
            return 0
        frame = protocol.encode_frame(_json_bytes(obj), protocol.OP_TEXT)
        sent = 0
        for client in list(self.clients):
            if client.send_frame(frame, important):
                sent += 1
        self.frames_sent += sent
        return sent

    # ------------------------------------------------------------------ connections
    async def _handle_connection(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        peer = writer.get_extra_info("peername")
        try:
            try:
                raw = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=HANDSHAKE_TIMEOUT)
            except (asyncio.IncompleteReadError, ConnectionError, asyncio.TimeoutError):
                return
            except asyncio.LimitOverrunError:
                self._respond(writer, 431, b"Request Header Fields Too Large")
                return
            try:
                method, target, headers = protocol.parse_http_request(raw)
            except (protocol.ProtocolError, UnicodeDecodeError):
                self._respond(writer, 400, b"Bad Request")
                return
            path = urlsplit(target).path
            if protocol.is_websocket_upgrade(headers):
                if path != "/ws":
                    self._respond(writer, 404, b"WebSocket endpoint is /ws")
                    return
                writer.write(protocol.build_handshake_response(headers["sec-websocket-key"]))
                await writer.drain()
                await self._serve_websocket(reader, writer, peer)
            else:
                self._serve_http(method, path, writer)
                await writer.drain()
        except (ConnectionError, asyncio.CancelledError):
            pass
        except Exception:  # noqa: BLE001 -- do not bring the server down because of one client
            log.exception("error while serving %s", peer)
        finally:
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass

    # ------------------------------------------------------------------ HTTP
    @staticmethod
    def _respond(writer: asyncio.StreamWriter, status: int, body: bytes,
                 content_type: str = "text/plain; charset=utf-8", head_only: bool = False) -> None:
        reasons = {200: "OK", 400: "Bad Request", 404: "Not Found", 405: "Method Not Allowed",
                   431: "Request Header Fields Too Large", 500: "Internal Server Error"}
        head = (f"HTTP/1.1 {status} {reasons.get(status, 'Unknown')}\r\n"
                f"Content-Type: {content_type}\r\n"
                f"Content-Length: {len(body)}\r\n"
                "Cache-Control: no-cache\r\n"
                "Connection: close\r\n\r\n").encode("ascii")
        writer.write(head if head_only else head + body)

    def resolve_static(self, path: str) -> Optional[str]:
        """URL -> file path; None if the file does not exist or the path leaves the allowed directories."""
        path = unquote(path)
        if "\x00" in path:
            return None
        if path == "/":
            path = "/index.html"
        if path.startswith("/vendor/three/"):
            root, rel = self.vendor_dir, path[len("/vendor/three/"):]
        elif path.startswith("/static/"):
            root, rel = self.static_dir, path[len("/static/"):]
        elif path in ("/index.html", "/favicon.ico"):
            root, rel = self.static_dir, path[1:]
        else:
            return None
        parts = rel.split("/")
        if any(part in ("", ".", "..") for part in parts):
            return None
        root_real = os.path.realpath(root)
        full = os.path.realpath(os.path.join(root_real, *parts))
        if full != root_real and not full.startswith(root_real + os.sep):
            return None
        if not os.path.isfile(full):
            return None
        return full

    def _serve_http(self, method: str, path: str, writer: asyncio.StreamWriter) -> None:
        if method not in ("GET", "HEAD"):
            self._respond(writer, 405, b"Method Not Allowed")
            return
        file_path = self.resolve_static(path)
        if file_path is None:
            if path.startswith("/vendor/three/"):
                body = ("three.js not found. Run `npm install` in the visualizer/ folder "
                        "and restart the server.").encode("utf-8")
            else:
                body = b"Not Found"
            self._respond(writer, 404, body, head_only=(method == "HEAD"))
            return
        ext = os.path.splitext(file_path)[1].lower()
        content_type = CONTENT_TYPES.get(ext, "application/octet-stream")
        with open(file_path, "rb") as fh:
            body = fh.read()
        self._respond(writer, 200, body, content_type, head_only=(method == "HEAD"))

    # ------------------------------------------------------------------ WebSocket
    async def _serve_websocket(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter, peer: Any) -> None:
        client = Client(writer, peer)
        self.clients.add(client)
        log.info("WebSocket connected %s (clients: %d)", peer, len(self.clients))
        try:
            client.send_json(self.bridge.hello_message())
            if self.demo_on_connect and not self._demo_started:
                self._demo_started = True
                self.bridge.handle_command({"cmd": "demo"})
            decoder = protocol.MessageDecoder(require_masked=True)
            while True:
                data = await reader.read(65536)
                if not data:
                    break
                try:
                    messages = decoder.feed(data)
                except protocol.ProtocolError as exc:
                    log.warning("protocol violation from %s: %s", peer, exc)
                    writer.write(protocol.encode_close(protocol.CLOSE_PROTOCOL_ERROR, str(exc)))
                    break
                closing = False
                for opcode, payload in messages:
                    if opcode == protocol.OP_CLOSE:
                        code, _ = protocol.parse_close_payload(payload)
                        writer.write(protocol.encode_close(code or protocol.CLOSE_NORMAL))
                        closing = True
                        break
                    if opcode == protocol.OP_PING:
                        writer.write(protocol.encode_pong(payload))
                    elif opcode == protocol.OP_PONG:
                        continue
                    elif opcode == protocol.OP_TEXT:
                        client.send_json(self._handle_text(payload))
                    else:
                        client.send_json({"type": "error", "message": "binary messages are not supported"})
                await writer.drain()
                if closing:
                    break
        except (ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            self.clients.discard(client)
            log.info("WebSocket disconnected %s (clients: %d, frames dropped: %d)",
                     peer, len(self.clients), client.dropped)

    def _handle_text(self, payload: bytes) -> Dict[str, Any]:
        try:
            message = json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return {"type": "error", "message": "invalid JSON"}
        return self.bridge.handle_command(message)


# ---------------------------------------------------------------------- CLI
def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python3 -m visualizer.server",
        description="Web visualizer for the NEO Gesture AI simulator (three.js + WebSocket).")
    parser.add_argument("--host", default="127.0.0.1", help="listen address (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765, help="port (default 8765; 0 -- any free one)")
    parser.add_argument("--fps", type=float, default=50.0, help="state send rate, Hz (default 50)")
    parser.add_argument("--dt", type=float, default=0.02, help="simulation step, s (default 0.02)")
    parser.add_argument("--target", type=float, nargs=3, default=[3.0, 3.0, 1.8], metavar=("X", "Y", "Z"),
                        help="target (person) position, m")
    parser.add_argument("--start", type=float, nargs=3, default=[0.0, 0.0, 2.0], metavar=("X", "Y", "Z"),
                        help="drone start position, m")
    parser.add_argument("--framing", default="center", choices=sorted(FRAMINGS),
                        help="where to place the target in the frame (default center)")
    parser.add_argument("--demo", action="store_true", help="start the main.py demo schedule on the first connection")
    parser.add_argument("--trail-max", type=int, default=6000, help="points of the flown trajectory kept in server memory")
    parser.add_argument("--log-level", default="INFO", help="logging level (DEBUG, INFO, WARNING)")
    return parser


def _parse_args(argv):
    args = build_arg_parser().parse_args(argv)
    if args.dt <= 0 or args.dt > 1.0:
        raise SystemExit("--dt must be in (0, 1]")
    return args


async def _run(args) -> None:
    bridge = SimulationBridge(dt=args.dt, target=tuple(args.target), start_pos=tuple(args.start),
                              framing=args.framing, trail_max=max(10, args.trail_max))
    server = VisualizerServer(bridge, host=args.host, port=args.port, fps=args.fps, demo_on_connect=args.demo)
    await server.start()
    print(f"Visualizer: {server.url}   (WebSocket: ws://{server.host}:{server.port}/ws)")
    print(f"Target {list(args.target)} m, drone start {list(args.start)} m, framing {args.framing}, "
          f"dt={args.dt} s, {args.fps:g} frames/s")
    if server.three_installed():
        print("three.js found in visualizer/node_modules/three")
    else:
        print("WARNING: three.js not found. Run `npm install` in the visualizer/ folder -- "
              "the page will open but the scene will not render.", file=sys.stderr)
    print("Stop: Ctrl+C")
    try:
        await server.serve_forever()
    finally:
        await server.stop()


def main(argv=None) -> int:
    args = _parse_args(argv)
    logging.basicConfig(level=getattr(logging, args.log_level.upper(), logging.INFO),
                        format="%(asctime)s %(levelname)s %(message)s")
    try:
        asyncio.run(_run(args))
    except KeyboardInterrupt:
        print("\nStopped.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
