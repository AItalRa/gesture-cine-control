"""Live receiver for path A: phone landmarks over UDP -> ``vision_engine`` on the laptop -> state back to the phone.

    cd src && PYTHONPATH=. python3 -m bench.receive                       # listen on UDP 0.0.0.0:5005
    cd src && PYTHONPATH=. python3 -m bench.receive --port 6000 --window  # cv2 window with the points (optional)
    cd src && PYTHONPATH=. python3 -m bench.receive --record out.landmarks.jsonl
    cd src && PYTHONPATH=. python3 -m bench.receive --emulate-phone clip.landmarks.jsonl --to 127.0.0.1:5005

The Android app in ``android/`` captures the screen of its own phone (DJI Fly showing the live view shared by
DJI Goggles 3, or the phone's own camera for a test without a drone), runs MediaPipe HandLandmarker +
PoseLandmarker on the phone and sends the landmarks of every processed frame here. The laptop runs the existing
gesture logic unchanged: ``demo_webcam.GestureDemo`` (``VisionProcessor`` + ``LandConfirmation``, side matching
as in ``bench.replay``) and prints the FSM state and what the drone WOULD receive. Nothing is sent to a drone.

Wire protocol ``gcc.link/1``: one UTF-8 JSON object per UDP datagram.

Phone -> laptop

* ``header``: the bench header (``bench.landmarks``, see ``bench.landmarks``) plus ``"link": "gcc.link/1"`` and
  ``"session"`` (random id per capture run). Sent at the start and repeated every few seconds (UDP may lose it).
* ``frame``: the bench frame record (``frame``, ``t_s``, ``hands``, ``pose``; coordinates normalized to the
  captured frame) plus ``session``, ``seq`` (+1 per datagram), ``sent_ms`` (phone monotonic clock, ms) and
  optional ``metrics`` (capture/processing fps, inference ms, black-frame flag, last RTT).
* ``ping``: ``session``, ``seq``, ``sent_ms``: connectivity check without frames.

Laptop -> phone (to the address the datagram came from)

* ``state`` for every accepted frame: ``session``, ``seq``, ``echo_sent_ms`` (the phone's ``sent_ms``, so the
  phone measures the round trip on its own clock: no clock sync needed), ``laptop_ms`` (time spent here),
  ``fsm_state``, ``sine_state``, ``land_state``, ``intent``, ``last_gesture``, ``last_command``.
* ``pong`` for a ``ping``: ``session``, ``seq``, ``echo_sent_ms``.
* ``drop`` for a frame that was not processed (late / duplicate / bad): ``seq``, ``reason``, ``echo_sent_ms``.

Time: the gesture FSM runs on the PHONE frame time ``t_s`` (``bench.replay.FrameClock``), so network jitter does
not stretch the 3 s COMMAND hold. Frames that arrive out of order (``seq`` or ``t_s`` not increasing) are dropped,
a new ``session`` resets the FSM. The detector windows are counted in frames for ~30 fps: at a lower phone frame
rate they last longer in seconds (a warning is printed, as in the bench).

``--record`` writes what was received as a normal bench ``*.landmarks.jsonl`` (the phone header plus frames,
without the link fields), so a session can be replayed later with ``python3 -m bench replay``. When the phone
changes what the coordinates refer to (image size or the crop to the video area, ``extract.crop`` in the
header), a new file is started, so one file never mixes two normalizations.

Security: the receiver has no authentication. Run it only on a trusted local network; it only prints.
Only numpy and the standard library are needed; ``--window`` imports cv2 lazily.
"""
from __future__ import annotations

import argparse
import json
import socket
import statistics
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from bench.camera import fps_warning
from bench.landmarks import ClipHeader, FrameRecord, JsonlWriter, LandmarksFormatError, read_jsonl
from demo_webcam import GestureDemo, DemoState, overlay_lines
from bench.replay import SIDE_SOURCES

LINK_VERSION = "gcc.link/1"
DEFAULT_PORT = 5005
MAX_DATAGRAM = 65507
FPS_WINDOW_S = 3.0

Addr = Tuple[str, int]


# ------------------------------------------------------------------ helpers
def encode(msg: Dict[str, Any]) -> bytes:
    return json.dumps(msg, ensure_ascii=False, separators=(",", ":")).encode("utf-8")


def decode(data: bytes) -> Dict[str, Any]:
    """Datagram -> JSON object. ``ValueError`` if it is not a JSON object."""
    try:
        msg = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"not UTF-8 JSON: {exc}") from exc
    if not isinstance(msg, dict):
        raise ValueError("datagram is not a JSON object")
    return msg


def _age_pair(now: float, item: Optional[Tuple[float, str]], key: str) -> Optional[Dict[str, Any]]:
    if item is None:
        return None
    t, text = item
    return {key: text, "t_s": round(t, 3), "age_s": round(max(now - t, 0.0), 3)}


def state_message(st: DemoState, session: str, seq: int, echo_sent_ms: Any, laptop_ms: float) -> Dict[str, Any]:
    """``DemoState`` -> the ``state`` reply for the phone (small: no landmarks)."""
    return {"type": "state", "link": LINK_VERSION, "session": session, "seq": seq, "echo_sent_ms": echo_sent_ms,
            "laptop_ms": round(laptop_ms, 3), "t_s": round(st.t_s, 4),
            "fsm_state": st.fsm_state, "fsm_timer": round(st.fsm_timer, 3), "sine_state": st.sine_state,
            "land_state": st.land_state, "intent": st.intent, "pose_present": st.pose_present,
            "hands": [h.get("side", "unknown") for h in st.hands if h.get("used", True)],
            "left_fist": st.left_fist,
            "last_gesture": _age_pair(st.t_s, st.last_gesture, "name"),
            "last_command": _age_pair(st.t_s, st.last_command, "text")}


@dataclass
class ReceiverStats:
    """Counters for the status line and the final summary."""
    frames: int = 0
    lost: int = 0               # gaps in seq (datagrams that never arrived)
    late: int = 0               # seq or t_s not increasing (reordered / duplicated)
    bad: int = 0                # not JSON / not the schema
    pings: int = 0
    headers: int = 0
    sessions: int = 0
    laptop_ms: Deque[float] = field(default_factory=lambda: deque(maxlen=300))
    arrivals: Deque[float] = field(default_factory=lambda: deque(maxlen=600))
    phone_t: Deque[float] = field(default_factory=lambda: deque(maxlen=600))
    last_metrics: Dict[str, Any] = field(default_factory=dict)

    def rx_fps(self, now: float) -> Optional[float]:
        recent = [t for t in self.arrivals if now - t <= FPS_WINDOW_S]
        if len(recent) < 2 or recent[-1] <= recent[0]:
            return None
        return (len(recent) - 1) / (recent[-1] - recent[0])

    def phone_fps(self) -> Optional[float]:
        """Frame rate by the phone's own frame times (what the FSM sees)."""
        ts = list(self.phone_t)[-90:]
        if len(ts) < 2 or ts[-1] <= ts[0]:
            return None
        return (len(ts) - 1) / (ts[-1] - ts[0])

    def as_dict(self) -> Dict[str, Any]:
        lm = sorted(self.laptop_ms)
        return {"frames": self.frames, "lost": self.lost, "late": self.late, "bad": self.bad, "pings": self.pings,
                "headers": self.headers, "sessions": self.sessions,
                "laptop_ms_median": round(statistics.median(lm), 3) if lm else None,
                "laptop_ms_max": round(lm[-1], 3) if lm else None,
                "phone_fps": None if self.phone_fps() is None else round(self.phone_fps(), 2)}


# ------------------------------------------------------------------ recorder
def _session_path(path: str, n: int) -> str:
    if n <= 1:
        return path
    for suffix in (".landmarks.jsonl", ".jsonl"):
        if path.endswith(suffix):
            return f"{path[:-len(suffix)]}.s{n}{suffix}"
    return f"{path}.s{n}"


class Recorder:
    """Writes each phone session as a bench ``*.landmarks.jsonl`` (one file per session)."""

    def __init__(self, path: str):
        self.path = path
        self.n = 0
        self.writer: Optional[JsonlWriter] = None
        self.paths: List[str] = []

    def start(self, header: ClipHeader) -> str:
        self.close()
        self.n += 1
        out = _session_path(self.path, self.n)
        self.writer = JsonlWriter(out, header)
        self.paths.append(out)
        return out

    def write(self, rec: FrameRecord) -> None:
        if self.writer is not None:
            self.writer.write(rec)

    def close(self) -> None:
        if self.writer is not None:
            self.writer.close()
            self.writer = None


def default_header(session: str) -> ClipHeader:
    """When frames arrive before any header (the header datagram was lost)."""
    return ClipHeader(source={"name": f"phone-{session}", "fps": None, "width": None, "height": None},
                      extract={"backend": "unknown (no header received)", "link": LINK_VERSION}, camera={})


# ------------------------------------------------------------------ receiver core
class Receiver:
    """Datagram in -> optional reply out. No sockets here, so it is tested with plain bytes."""

    def __init__(self, side_source: str = "pose", recorder: Optional[Recorder] = None,
                 clock: Callable[[], float] = time.monotonic, log: Optional[Callable[[str], None]] = None):
        if side_source not in SIDE_SOURCES:
            raise ValueError(f"side_source: expected one of {SIDE_SOURCES}")
        self.demo = GestureDemo(side_source=side_source)
        self.recorder = recorder
        self.clock = clock
        self.log = log or (lambda s: None)
        self.stats = ReceiverStats()
        self.session: Optional[str] = None
        self.header: Optional[ClipHeader] = None
        self.last_seq: Optional[int] = None
        self.last_t: Optional[float] = None
        self.last_state: Optional[DemoState] = None
        self.last_frame: Optional[FrameRecord] = None
        self._recording_started = False
        self._fps_warned = False

    # ---------------------------------------------------------- session
    def _new_session(self, session: str) -> None:
        if self.session is not None:
            self.log(f"new phone session {session} (was {self.session}): FSM reset")
        else:
            self.log(f"phone session {session}")
        self.session = session
        self.header = None
        self.last_seq = None
        self.last_t = None
        self.last_state = None
        self.last_frame = None
        self._recording_started = False
        self._fps_warned = False
        self.demo.reset()
        self.stats.sessions += 1
        self.stats.phone_t.clear()

    def _ensure_session(self, msg: Dict[str, Any]) -> str:
        session = str(msg.get("session") or "default")
        if session != self.session:
            self._new_session(session)
        return session

    def _start_recording(self) -> None:
        if self.recorder is None or self._recording_started:
            return
        header = self.header or default_header(self.session or "default")
        out = self.recorder.start(header)
        self._recording_started = True
        self.log(f"recording this session to {out}")

    # ---------------------------------------------------------- handlers
    def handle(self, data: bytes) -> Optional[bytes]:
        """One datagram. Returns the reply datagram (or None)."""
        try:
            msg = decode(data)
            kind = msg.get("type")
            if kind == "frame":
                return encode(self._on_frame(msg))
            if kind == "header":
                self._on_header(msg)
                return None
            if kind == "ping":
                session = self._ensure_session(msg)
                self.stats.pings += 1
                return encode({"type": "pong", "link": LINK_VERSION, "session": session, "seq": msg.get("seq"),
                               "echo_sent_ms": msg.get("sent_ms")})
            raise ValueError(f"unknown message type {kind!r}")
        except (ValueError, KeyError, TypeError, LandmarksFormatError) as exc:
            self.stats.bad += 1
            self.log(f"bad datagram: {exc}")
            return None

    @staticmethod
    def geometry(header: ClipHeader) -> Tuple[Any, Any, str]:
        """What the normalized coordinates refer to: image size and the phone-side crop."""
        crop = header.extract.get("crop")
        return (header.source.get("width"), header.source.get("height"),
                json.dumps(crop, sort_keys=True) if crop is not None else "")

    @staticmethod
    def describe_crop(header: ClipHeader) -> str:
        crop = header.extract.get("crop")
        if not isinstance(crop, dict) or crop.get("mode", "off") == "off":
            return "crop off"
        edges = " ".join(f"{k[0].upper()} {100 * float(crop.get(k) or 0):.1f}%" for k in ("left", "top", "right", "bottom"))
        full = f" of {header.extract.get('captured_width')}x{header.extract.get('captured_height')}"
        return f"crop {crop.get('mode')}: {edges}{full if header.extract.get('captured_width') else ''}"

    def _on_header(self, msg: Dict[str, Any]) -> None:
        self._ensure_session(msg)
        header = ClipHeader.from_json(msg)
        self.stats.headers += 1
        changed = self.header is not None and self.geometry(header) != self.geometry(self.header)
        if self.header is None or changed:
            src = header.source
            self.log(f"header{' changed' if changed else ''}: {src.get('name')} {src.get('width')}x{src.get('height')} "
                     f"{self.describe_crop(header)} backend={header.extract.get('backend')}")
        self.header = header
        if changed and self._recording_started:
            # the coordinates now refer to another image: one bench file must not mix the two
            self._recording_started = False
        self._start_recording()

    def _drop(self, msg: Dict[str, Any], reason: str) -> Dict[str, Any]:
        return {"type": "drop", "link": LINK_VERSION, "session": self.session, "seq": msg.get("seq"),
                "reason": reason, "echo_sent_ms": msg.get("sent_ms")}

    def _on_frame(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        t0 = self.clock()
        session = self._ensure_session(msg)
        rec = FrameRecord.from_json(msg)
        seq = int(msg.get("seq", rec.frame))
        if self.last_seq is not None and seq <= self.last_seq:
            self.stats.late += 1
            return self._drop(msg, "late_or_duplicate_seq")
        if self.last_t is not None and rec.t_s <= self.last_t:
            self.stats.late += 1
            return self._drop(msg, "non_increasing_t_s")
        if self.last_seq is not None and seq > self.last_seq + 1:
            self.stats.lost += seq - self.last_seq - 1
        self.last_seq = seq
        self.last_t = rec.t_s
        if isinstance(msg.get("metrics"), dict):
            self.stats.last_metrics = dict(msg["metrics"])
        self._start_recording()
        if self.recorder is not None:
            self.recorder.write(rec)
        st, _lds, _pose = self.demo.step_observations(rec.t_s, rec.hands, rec.pose, frame=rec.frame)
        self.last_state = st
        self.last_frame = rec
        self.stats.frames += 1
        self.stats.phone_t.append(rec.t_s)
        now = self.clock()
        self.stats.arrivals.append(now)
        laptop_ms = (now - t0) * 1000.0
        self.stats.laptop_ms.append(laptop_ms)
        self._maybe_warn_fps()
        return state_message(st, session, seq, msg.get("sent_ms"), laptop_ms)

    def _maybe_warn_fps(self) -> None:
        if self._fps_warned or len(self.stats.phone_t) < 60:
            return
        w = fps_warning(self.stats.phone_fps())
        if w:
            self.log(f"WARNING: phone {w}")
        self._fps_warned = True

    # ---------------------------------------------------------- text
    def status_line(self) -> str:
        now = self.clock()
        rx = self.stats.rx_fps(now)
        lm = list(self.stats.laptop_ms)[-60:]
        m = self.stats.last_metrics
        parts = [f"rx {rx:5.1f} fps" if rx else "rx   -  fps",
                 f"lost {self.stats.lost}", f"late {self.stats.late}", f"bad {self.stats.bad}",
                 f"laptop {statistics.median(lm):.1f} ms" if lm else "laptop - ms"]
        for key, label, fmt in (("capture_fps", "phone capture", "{:.1f} fps"), ("proc_fps", "processed", "{:.1f} fps"),
                                ("infer_ms", "inference", "{:.0f} ms"), ("rtt_ms", "rtt", "{:.0f} ms")):
            if isinstance(m.get(key), (int, float)):
                parts.append(f"{label} {fmt.format(m[key])}")
        if m.get("black"):
            parts.append("PHONE REPORTS BLACK FRAMES (capture blocked?)")
        return "  ".join(parts)

    def close(self) -> None:
        if self.recorder is not None:
            self.recorder.close()


# ------------------------------------------------------------------ server
def _stderr(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


def local_addresses() -> List[str]:
    """Best-effort list of this machine's LAN addresses (to type into the phone). No packets are sent."""
    out: List[str] = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.0.2.1", 9))  # TEST-NET-1: connect() on UDP only picks the outgoing interface
            out.append(s.getsockname()[0])
        finally:
            s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in out and not ip.startswith("127."):
                out.append(ip)
    except OSError:
        pass
    return out


class Window:
    """Optional cv2 window: hand/pose points on a black canvas + the demo overlay (``demo_webcam.draw_frame``)."""

    def __init__(self):
        from demo_webcam import _import_cv2
        self.cv2 = _import_cv2()
        self.name = "gesture-cine-control receiver  (q/Esc quit, r reset)"

    def show(self, receiver: Receiver) -> bool:
        import numpy as np
        from demo_webcam import draw_frame
        st, rec = receiver.last_state, receiver.last_frame
        if st is None or rec is None:
            return True
        src = receiver.header.source if receiver.header else {}
        w0, h0 = int(src.get("width") or 1280), int(src.get("height") or 720)
        scale = 960.0 / max(w0, 1)
        canvas = np.zeros((max(int(h0 * scale), 120), 960, 3), dtype=np.uint8)
        self.cv2.imshow(self.name, draw_frame(canvas, st, rec.hands, rec.pose))
        key = self.cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            return False
        if key == ord("r"):
            receiver.demo.reset()
        return True

    def close(self) -> None:
        self.cv2.destroyAllWindows()


def serve(args: argparse.Namespace) -> int:
    recorder = Recorder(args.record) if args.record else None
    receiver = Receiver(side_source=args.side_source, recorder=recorder, log=_stderr)
    window = Window() if args.window else None
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.bind, args.port))
    sock.settimeout(0.2)
    port = sock.getsockname()[1]
    ips = ", ".join(local_addresses()) or "unknown (see your network settings)"
    _stderr(f"listening on UDP {args.bind}:{port}; type one of these addresses into the phone app: {ips}")
    _stderr("no drone is connected: commands are only printed")
    last_status = time.monotonic()
    last_command: Optional[Tuple[float, str]] = None
    try:
        while True:
            try:
                data, addr = sock.recvfrom(MAX_DATAGRAM)
            except socket.timeout:
                data, addr = b"", None
            if data and addr is not None:
                reply = receiver.handle(data)
                if reply is not None:
                    try:
                        sock.sendto(reply, addr)
                    except OSError as exc:
                        _stderr(f"reply to {addr} failed: {exc}")
                st = receiver.last_state
                if st is not None and (st.intent or st.last_command != last_command):
                    last_command = st.last_command
                    for line in overlay_lines(st)[:4]:
                        _stderr(line)
                if window is not None and not window.show(receiver):
                    break
            now = time.monotonic()
            if args.status_every > 0 and now - last_status >= args.status_every:
                last_status = now
                if receiver.stats.frames or receiver.stats.pings:
                    _stderr(receiver.status_line())
            if args.max_frames and receiver.stats.frames >= args.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        receiver.close()
        if window is not None:
            window.close()
    _stderr(f"summary: {json.dumps(receiver.stats.as_dict())}")
    if recorder is not None and recorder.paths:
        _stderr(f"recorded: {', '.join(recorder.paths)}")
    return 0


# ------------------------------------------------------------------ phone emulator
def parse_host_port(text: str) -> Addr:
    host, sep, port = text.rpartition(":")
    if not sep or not host:
        raise ValueError(f"expected HOST:PORT, got {text!r}")
    return host, int(port)


def frame_message(rec: FrameRecord, session: str, seq: int, sent_ms: float) -> Dict[str, Any]:
    """A bench frame as the phone sends it (without world coordinates, like the app)."""
    d = rec.to_json()
    for h in d["hands"]:
        h.pop("world", None)
    if d.get("pose"):
        d["pose"].pop("world", None)
    d.update({"session": session, "seq": seq, "sent_ms": round(sent_ms, 3)})
    return d


def emulate_phone(path: str, to: Addr, realtime: bool = True, session: str = "emulated",
                  timeout_s: float = 1.0, log: Callable[[str], None] = _stderr) -> Dict[str, Any]:
    """Sends a bench landmarks file to the receiver the way the phone does; collects the replies.

    ``realtime``: frames are paced by their ``t_s`` (like a live phone). Otherwise lock-step: the next frame
    goes out only after the reply to the previous one (or ``timeout_s``), so nothing is lost in the socket
    buffers and the result is deterministic. Returns a summary: sent, replies, round-trip times on this machine,
    the commands the drone would receive (in order) and the drops.
    """
    header, frames = read_jsonl(path)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.0)
    hdr = header.to_json()
    hdr.update({"link": LINK_VERSION, "session": session})
    t_start = time.monotonic()
    rtts: List[float] = []
    commands: List[str] = []
    seen_commands = set()
    drops: List[str] = []
    replies = 0

    def now_ms() -> float:
        return (time.monotonic() - t_start) * 1000.0

    def drain(block_s: float = 0.0, until_replies: Optional[int] = None) -> None:
        nonlocal replies
        deadline = time.monotonic() + block_s
        while until_replies is None or replies < until_replies:
            try:
                data, _ = sock.recvfrom(MAX_DATAGRAM)
            except (BlockingIOError, socket.timeout):
                if time.monotonic() >= deadline:
                    return
                time.sleep(0.0005)
                continue
            msg = decode(data)
            replies += 1
            if isinstance(msg.get("echo_sent_ms"), (int, float)):
                rtts.append(now_ms() - float(msg["echo_sent_ms"]))
            if msg.get("type") == "drop":
                drops.append(str(msg.get("reason")))
            cmd = msg.get("last_command") if msg.get("type") == "state" else None
            if cmd and (cmd.get("t_s"), cmd.get("text")) not in seen_commands:
                seen_commands.add((cmd.get("t_s"), cmd.get("text")))
                commands.append(str(cmd.get("text")))

    try:
        sock.sendto(encode(hdr), to)
        t0 = frames[0].t_s if frames else 0.0
        for seq, rec in enumerate(frames, 1):
            if realtime:
                wait = (rec.t_s - t0) - (time.monotonic() - t_start)
                if wait > 0:
                    drain(wait)
            sock.sendto(encode(frame_message(rec, session, seq, now_ms())), to)
            if realtime:
                drain()
            else:
                drain(timeout_s, until_replies=seq)
        drain(timeout_s, until_replies=len(frames))
    finally:
        sock.close()
    rs = sorted(rtts)
    summary = {"sent": len(frames), "replies": replies, "drops": drops, "commands": commands,
               "rtt_ms_median": round(statistics.median(rs), 3) if rs else None,
               "rtt_ms_max": round(rs[-1], 3) if rs else None}
    log(f"emulated phone: {json.dumps(summary)}")
    return summary


# ------------------------------------------------------------------ CLI
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python3 -m bench.receive", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bind", default="0.0.0.0", help="address to listen on (default all interfaces)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"UDP port (default {DEFAULT_PORT})")
    p.add_argument("--side-source", choices=SIDE_SOURCES, default="pose", help="how to determine the person's left/right hand")
    p.add_argument("--record", help="write the received frames as a bench *.landmarks.jsonl (one file per phone session)")
    p.add_argument("--window", action="store_true", help="show a cv2 window with the points (needs opencv-python)")
    p.add_argument("--status-every", type=float, default=2.0, help="status line period in seconds (0 = off)")
    p.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 means no limit)")
    p.add_argument("--emulate-phone", metavar="LANDMARKS", help="instead of listening: send a bench landmarks file like the phone does")
    p.add_argument("--to", default=f"127.0.0.1:{DEFAULT_PORT}", help="receiver HOST:PORT for --emulate-phone")
    p.add_argument("--fast", action="store_true", help="--emulate-phone: lock-step (next frame after the reply), not paced by t_s")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.emulate_phone:
            emulate_phone(args.emulate_phone, parse_host_port(args.to), realtime=not args.fast)
            return 0
        return serve(args)
    except (ImportError, OSError, ValueError, LandmarksFormatError) as exc:
        _stderr(f"bench.receive: {exc}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
