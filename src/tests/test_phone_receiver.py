"""Path A laptop receiver (``bench.receive``): phone landmarks over UDP -> GestureDemo -> state back to the phone.

numpy and synthetic data only; cv2 and mediapipe must not be imported. Checked: the reply to a frame carries the
FSM state, the command the drone would receive and the phone's own send time (for the round trip); raised fist ->
COMMAND mode over the wire gives the same result as GestureDemo directly; reordered / duplicated / non-increasing
frames are dropped and reported; seq gaps are counted as lost; bad datagrams do not crash the receiver; ping/pong;
a new phone session resets the FSM; recording writes plain bench landmarks files (one per session); the phone
emulator and the real UDP loop on 127.0.0.1.
Run: PYTHONPATH=. python3 tests/test_phone_receiver.py
"""
import json
import os
import re
import socket
import sys
import tempfile
import threading
import unittest

import numpy as np

import bench.receive as rx
from bench.models import MODELS
from bench.landmarks import ClipHeader, FrameRecord, HandObs, PoseObs, read_jsonl, write_jsonl
from demo_webcam import DRONE_COMMANDS, GestureDemo
from tests.synthetic_hands import fist
from tests.synthetic_pose import attach_hand, make_pose

DT = 0.1
FIST_XY = (0.62, 0.12)          # as in test_demo_webcam: the left fist raised above the shoulder
COMMAND_FRAMES = 35             # > 3 s hold at 10 fps

# Written by the Android app's own serializer (android/.../SampleWriterTest.kt -> LinkProtocol.frameJson/headerJson).
ANDROID_HEADER = '{"schema":"bench.landmarks/1","extract":{"captured_height":432,"backend":"mediapipe-android","captured_width":960,"crop":{"mode":"auto","top":0,"left":0.1,"bottom":0,"right":0.1}},"session":"a1b2c3d4","link":"gcc.link/1","source":{"frame_count":null,"name":"android-screen","fps":null,"width":768,"height":432,"duration_s":null},"type":"header","camera":{}}'
ANDROID_FRAME = ('{"type":"frame","session":"a1b2c3d4","seq":1,"frame":0,"t_s":0.033000,"sent_ms":40.000,"hands":[{"la'
    'bel":"Left","score":0.9700,"lm":[[0.3000,0.3100,0.3200],[0.3020,0.3120,0.3220],[0.3040,0.3140,0.3240'
    '],[0.3060,0.3160,0.3260],[0.3080,0.3180,0.3280],[0.3100,0.3200,0.3300],[0.3120,0.3220,0.3320],[0.314'
    '0,0.3240,0.3340],[0.3160,0.3260,0.3360],[0.3180,0.3280,0.3380],[0.3200,0.3300,0.3400],[0.3220,0.3320'
    ',0.3420],[0.3240,0.3340,0.3440],[0.3260,0.3360,0.3460],[0.3280,0.3380,0.3480],[0.3300,0.3400,0.3500]'
    ',[0.3320,0.3420,0.3520],[0.3340,0.3440,0.3540],[0.3360,0.3460,0.3560],[0.3380,0.3480,0.3580],[0.3400'
    ',0.3500,0.3600]]}],"pose":{"lm":[[0.4000,0.4000,0.4000,0.9800,0.9800],[0.4050,0.4050,0.4050,0.9800,0'
    '.9800],[0.4100,0.4100,0.4100,0.9800,0.9800],[0.4150,0.4150,0.4150,0.9800,0.9800],[0.4200,0.4200,0.42'
    '00,0.9800,0.9800],[0.4250,0.4250,0.4250,0.9800,0.9800],[0.4300,0.4300,0.4300,0.9800,0.9800],[0.4350,'
    '0.4350,0.4350,0.9800,0.9800],[0.4400,0.4400,0.4400,0.9800,0.9800],[0.4450,0.4450,0.4450,0.9800,0.980'
    '0],[0.4500,0.4500,0.4500,0.9800,0.9800],[0.4550,0.4550,0.4550,0.9800,0.9800],[0.4600,0.4600,0.4600,0'
    '.9800,0.9800],[0.4650,0.4650,0.4650,0.9800,0.9800],[0.4700,0.4700,0.4700,0.9800,0.9800],[0.4750,0.47'
    '50,0.4750,0.9800,0.9800],[0.4800,0.4800,0.4800,0.9800,0.9800],[0.4850,0.4850,0.4850,0.9800,0.9800],['
    '0.4900,0.4900,0.4900,0.9800,0.9800],[0.4950,0.4950,0.4950,0.9800,0.9800],[0.5000,0.5000,0.5000,0.980'
    '0,0.9800],[0.5050,0.5050,0.5050,0.9800,0.9800],[0.5100,0.5100,0.5100,0.9800,0.9800],[0.5150,0.5150,0'
    '.5150,0.9800,0.9800],[0.5200,0.5200,0.5200,0.9800,0.9800],[0.5250,0.5250,0.5250,0.9800,0.9800],[0.53'
    '00,0.5300,0.5300,0.9800,0.9800],[0.5350,0.5350,0.5350,0.9800,0.9800],[0.5400,0.5400,0.5400,0.9800,0.'
    '9800],[0.5450,0.5450,0.5450,0.9800,0.9800],[0.5500,0.5500,0.5500,0.9800,0.9800],[0.5550,0.5550,0.555'
    '0,0.9800,0.9800],[0.5600,0.5600,0.5600,0.9800,0.9800]]},"metrics":{"black":false,"dropped":3,"captur'
    'e_fps":29.90,"proc_fps":25.10,"infer_ms":31.00,"hand_ms":14.00,"pose_ms":17.00,"rtt_ms":9.50}}')


def fist_frame(i):
    """The person's left fist raised, with a matching pose (as MediaPipe would report it from a phone frame)."""
    hl = fist(FIST_XY)
    pose = attach_hand(make_pose(), "left", hl.landmarks[0, :2])
    return FrameRecord(frame=i, t_s=round(i * DT, 6), hands=[HandObs("Left", 0.95, np.array(hl.landmarks))],
                       pose=PoseObs(np.hstack([pose, np.ones((33, 1))])))


def empty_frame(i):
    return FrameRecord(frame=i, t_s=round(i * DT, 6))


def header_msg(session="s1", name="android-screen"):
    h = ClipHeader(source={"name": name, "fps": 30.0, "width": 960, "height": 432},
                   extract={"backend": "mediapipe-android"}, camera={})
    d = h.to_json()
    d.update({"link": rx.LINK_VERSION, "session": session})
    return rx.encode(d)


def frame_msg(rec, seq, session="s1", sent_ms=None, metrics=None):
    d = rx.frame_message(rec, session, seq, 1000.0 + seq if sent_ms is None else sent_ms)
    if metrics is not None:
        d["metrics"] = metrics
    return rx.encode(d)


class TestImportIsLight(unittest.TestCase):
    def test_no_cv2_or_mediapipe(self):
        self.assertNotIn("cv2", sys.modules)
        self.assertNotIn("mediapipe", sys.modules)


class TestFrames(unittest.TestCase):
    def setUp(self):
        self.r = rx.Receiver()

    def send(self, rec, seq, **kw):
        out = self.r.handle(frame_msg(rec, seq, **kw))
        return None if out is None else json.loads(out)

    def test_reply_echoes_send_time_and_state(self):
        reply = self.send(empty_frame(1), 1, sent_ms=1234.5)
        self.assertEqual(reply["type"], "state")
        self.assertEqual((reply["seq"], reply["echo_sent_ms"], reply["session"]), (1, 1234.5, "s1"))
        self.assertEqual(reply["fsm_state"], "IDLE")
        self.assertIsNone(reply["last_command"])
        self.assertGreaterEqual(reply["laptop_ms"], 0.0)
        self.assertLess(len(rx.encode(reply)), 1400, "the reply must fit in one Ethernet frame")

    def test_raised_fist_enters_command_mode_over_the_wire(self):
        replies = [self.send(fist_frame(i), i) for i in range(1, COMMAND_FRAMES + 1)]
        last = replies[-1]
        self.assertEqual(last["fsm_state"], "COMMAND_READY")
        self.assertEqual(last["last_command"]["text"], DRONE_COMMANDS["COMMAND_MODE_ENTERED"])
        self.assertEqual(last["last_gesture"]["name"], "COMMAND_MODE")
        self.assertEqual(last["hands"], ["left"])
        self.assertTrue(last["left_fist"])
        self.assertEqual([r["intent"] for r in replies if r["intent"]], ["COMMAND_MODE_ENTERED"])

    def test_same_result_as_gesture_demo_directly(self):
        demo = GestureDemo()
        frames = [fist_frame(i) for i in range(1, COMMAND_FRAMES + 1)] + [empty_frame(i) for i in range(36, 60)]
        for seq, rec in enumerate(frames, 1):
            reply = self.send(rec, seq)
            st, _, _ = demo.step_observations(rec.t_s, rec.hands, rec.pose, frame=rec.frame)
            self.assertEqual((reply["fsm_state"], reply["intent"]), (st.fsm_state, st.intent), rec.frame)
        self.assertIn("leave COMMAND mode", reply["last_command"]["text"])

    def test_accepts_the_android_app_format(self):
        self.assertIsNone(self.r.handle(ANDROID_HEADER.encode()))
        self.assertEqual(self.r.header.source["name"], "android-screen")
        self.assertEqual(self.r.describe_crop(self.r.header), "crop auto: L 10.0% T 0.0% R 10.0% B 0.0% of 960x432")
        reply = json.loads(self.r.handle(ANDROID_FRAME.encode()))
        self.assertEqual((reply["type"], reply["session"], reply["seq"], reply["echo_sent_ms"]),
                         ("state", "a1b2c3d4", 1, 40.0))
        self.assertTrue(reply["pose_present"])
        self.assertEqual(len(self.r.last_frame.hands), 1)
        self.assertEqual(self.r.last_frame.pose.lm.shape, (33, 5))
        self.assertEqual(self.r.stats.last_metrics["capture_fps"], 29.9)
        self.assertEqual(self.r.stats.bad, 0)

    def test_reordered_and_duplicate_frames_are_dropped(self):
        self.send(empty_frame(1), 1)
        self.send(empty_frame(3), 3)
        late = self.send(empty_frame(2), 2)
        self.assertEqual((late["type"], late["reason"], late["seq"]), ("drop", "late_or_duplicate_seq", 2))
        dup = self.send(empty_frame(3), 3)
        self.assertEqual(dup["type"], "drop")
        back_in_time = self.send(empty_frame(1), 4)
        self.assertEqual(back_in_time["reason"], "non_increasing_t_s")
        self.assertEqual((self.r.stats.frames, self.r.stats.late, self.r.stats.lost), (2, 3, 1))

    def test_lost_frames_are_counted(self):
        for seq in (1, 2, 5, 6, 10):
            self.send(empty_frame(seq), seq)
        self.assertEqual(self.r.stats.lost, 2 + 3)

    def test_bad_datagrams_do_not_crash(self):
        bad = [b"\xff\xfe", b"not json", b"[1, 2]", rx.encode({"type": "selfie"}),
               rx.encode({"type": "frame", "frame": 1, "t_s": 0.1, "hands": [{"lm": [[0, 0, 0]] * 5}]}),
               rx.encode({"type": "frame", "t_s": 0.1}),
               rx.encode({"type": "header", "schema": "something/9"})]
        for data in bad:
            self.assertIsNone(self.r.handle(data))
        self.assertEqual(self.r.stats.bad, len(bad))
        self.assertEqual(self.send(empty_frame(1), 1)["type"], "state")   # still alive

    def test_ping_pong(self):
        out = json.loads(self.r.handle(rx.encode({"type": "ping", "session": "s1", "seq": 7, "sent_ms": 99.0})))
        self.assertEqual((out["type"], out["seq"], out["echo_sent_ms"]), ("pong", 7, 99.0))
        self.assertEqual(self.r.stats.pings, 1)

    def test_new_session_resets_fsm(self):
        for i in range(1, COMMAND_FRAMES + 1):
            reply = self.send(fist_frame(i), i)
        self.assertEqual(reply["fsm_state"], "COMMAND_READY")
        reply = self.send(empty_frame(1), 1, session="s2")       # the phone restarted capture: seq and t_s start over
        self.assertEqual((reply["type"], reply["session"], reply["fsm_state"]), ("state", "s2", "IDLE"))
        self.assertIsNone(reply["last_command"])
        self.assertEqual(self.r.stats.sessions, 2)

    def test_status_line_shows_phone_metrics_and_black_frames(self):
        self.send(empty_frame(1), 1, metrics={"capture_fps": 29.5, "proc_fps": 24.0, "infer_ms": 31.2,
                                               "rtt_ms": 12.0, "black": True})
        line = self.r.status_line()
        for part in ("phone capture 29.5 fps", "processed 24.0 fps", "inference 31 ms", "rtt 12 ms",
                     "BLACK FRAMES"):
            self.assertIn(part, line)

    def test_bad_side_source_rejected(self):
        with self.assertRaises(ValueError):
            rx.Receiver(side_source="guess")


class TestRecording(unittest.TestCase):
    def test_sessions_are_written_as_bench_files(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "phone.landmarks.jsonl")
            r = rx.Receiver(recorder=rx.Recorder(path))
            r.handle(header_msg("s1"))
            for i in range(1, 6):
                r.handle(frame_msg(fist_frame(i), i, session="s1"))
            for i in range(1, 4):                       # second session without a header
                r.handle(frame_msg(empty_frame(i), i, session="s2"))
            r.close()
            self.assertEqual(r.recorder.paths, [path, os.path.join(d, "phone.s2.landmarks.jsonl")])
            h1, f1 = read_jsonl(r.recorder.paths[0])
            self.assertEqual((h1.name, h1.source["width"], len(f1)), ("android-screen", 960, 5))
            np.testing.assert_allclose(f1[0].hands[0].lm, fist_frame(1).hands[0].lm, atol=1e-5)
            with open(r.recorder.paths[0], encoding="utf-8") as fh:
                second = json.loads(fh.readlines()[1])
            self.assertNotIn("seq", second)            # link fields are not part of the bench format
            self.assertNotIn("sent_ms", second)
            h2, f2 = read_jsonl(r.recorder.paths[1])
            self.assertEqual((h2.name, len(f2)), ("phone-s2", 3))

    def test_crop_change_starts_a_new_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "phone.landmarks.jsonl")
            logs = []
            r = rx.Receiver(recorder=rx.Recorder(path), log=logs.append)
            r.handle(header_msg("s1"))
            r.handle(frame_msg(fist_frame(1), 1))
            r.handle(header_msg("s1"))                     # the periodic repeat: same geometry, same file
            r.handle(frame_msg(fist_frame(2), 2))
            cropped = json.loads(header_msg("s1"))
            cropped["source"]["width"] = 768
            cropped["extract"].update({"crop": {"mode": "manual", "left": 0.1, "top": 0.0, "right": 0.1, "bottom": 0.0},
                                       "captured_width": 960, "captured_height": 432})
            r.handle(rx.encode(cropped))
            r.handle(frame_msg(fist_frame(3), 3))
            r.close()
            self.assertEqual(len(r.recorder.paths), 2)
            self.assertEqual([len(read_jsonl(p)[1]) for p in r.recorder.paths], [2, 1])
            h2, _ = read_jsonl(r.recorder.paths[1])
            self.assertEqual(h2.extract["crop"]["left"], 0.1)
            self.assertTrue(any("header changed" in m and "crop manual: L 10.0% T 0.0% R 10.0% B 0.0% of 960x432" in m
                                for m in logs), logs)
            self.assertEqual(r.stats.sessions, 1)          # same session: the FSM is not reset

    def test_frame_message_strips_world_and_adds_link_fields(self):
        rec = fist_frame(1)
        rec.hands[0].world = np.zeros((21, 3))
        rec.pose.world = np.zeros((33, 3))
        d = rx.frame_message(rec, "s", 4, 12.5)
        self.assertNotIn("world", d["hands"][0])
        self.assertNotIn("world", d["pose"])
        self.assertEqual((d["type"], d["session"], d["seq"], d["sent_ms"]), ("frame", "s", 4, 12.5))
        self.assertEqual(FrameRecord.from_json(d).frame, 1)


def _free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _wait_for_pong(port, attempts=50):
    """Pings the server until it answers (it binds its socket in another thread)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.1)
    try:
        for i in range(attempts):
            s.sendto(rx.encode({"type": "ping", "session": "probe", "seq": i, "sent_ms": 0.0}), ("127.0.0.1", port))
            try:
                data, _ = s.recvfrom(rx.MAX_DATAGRAM)
            except (socket.timeout, ConnectionError):
                continue
            if json.loads(data).get("type") == "pong":
                return True
    finally:
        s.close()
    return False


class TestUdp(unittest.TestCase):
    """Real sockets on the loopback interface: the server loop and the phone emulator."""

    def test_emulated_phone_against_server_loop(self):
        n = COMMAND_FRAMES + 5
        with tempfile.TemporaryDirectory() as d:
            clip = os.path.join(d, "synthetic.landmarks.jsonl")
            write_jsonl(clip, ClipHeader(source={"name": "synthetic", "fps": 10.0, "width": 640, "height": 480}),
                        [fist_frame(i) for i in range(1, n + 1)])
            rec_path = os.path.join(d, "rx.landmarks.jsonl")
            port = _free_port()
            args = rx.build_parser().parse_args(["--bind", "127.0.0.1", "--port", str(port), "--max-frames", str(n),
                                                 "--status-every", "0", "--record", rec_path])
            server = threading.Thread(target=rx.serve, args=(args,), daemon=True)
            server.start()
            self.assertTrue(_wait_for_pong(port), "server did not answer a ping")
            summary = rx.emulate_phone(clip, ("127.0.0.1", port), realtime=False, timeout_s=2.0, log=lambda s: None)
            server.join(10.0)
            self.assertFalse(server.is_alive(), "server did not stop after --max-frames")
            self.assertEqual((summary["sent"], summary["replies"], summary["drops"]), (n, n, []))
            self.assertEqual(summary["commands"], [DRONE_COMMANDS["COMMAND_MODE_ENTERED"]])
            self.assertIsNotNone(summary["rtt_ms_median"])
            _, frames = read_jsonl(rec_path)
            self.assertEqual(len(frames), n)

    def test_parse_host_port(self):
        self.assertEqual(rx.parse_host_port("192.168.1.5:5005"), ("192.168.1.5", 5005))
        with self.assertRaises(ValueError):
            rx.parse_host_port("5005")


ANDROID_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                           "android", "app", "src", "main", "java", "io", "github", "aitalra", "gesturecine")


class TestAndroidAppConstants(unittest.TestCase):
    """The Android app repeats a few constants; they must not drift from the Python side."""

    def _read(self, name):
        path = os.path.join(ANDROID_SRC, name)
        if not os.path.isfile(path):
            self.skipTest(f"no Android sources at {path}")
        with open(path, encoding="utf-8") as f:
            return f.read()

    def test_model_pins_match_bench_models(self):
        src = self._read("ModelStore.kt")
        found = re.findall(r'ModelSpec\(\s*"(\w+)",\s*"[^"]*",\s*(\d+)L,\s*"([0-9a-f]{64})"', src)
        self.assertEqual({n for n, _, _ in found}, {"hand_landmarker", "pose_landmarker_lite", "pose_landmarker_full"})
        for name, size, sha in found:
            self.assertEqual((int(size), sha), (MODELS[name].size, MODELS[name].sha256), name)
            self.assertIn(MODELS[name].url.split("mediapipe-models", 1)[1], src)

    def test_link_version_matches(self):
        self.assertIn(f'const val LINK_VERSION = "{rx.LINK_VERSION}"', self._read("LinkProtocol.kt"))


if __name__ == "__main__":
    unittest.main(verbosity=1)
