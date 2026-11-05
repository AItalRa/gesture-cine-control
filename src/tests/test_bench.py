"""Tests of the ``bench`` package WITHOUT MediaPipe and without video: synthetic landmarks (tests/synthetic_*), mocks
of the frame source and detectors, a fake model downloader. Only numpy + the standard library
(matplotlib is optional, the plot test is skipped without it).

Run: ``cd src && PYTHONPATH=. python3 tests/test_bench.py``
"""
from __future__ import annotations

import importlib.util
import io
import json
import os
import tempfile
import unittest
import zipfile
from types import SimpleNamespace

import numpy as np

import vision_engine.gesture_detector as gd_module
from vision_engine.gesture_detector import GestureDetector
from vision_engine.sine_control import SineControlConfig

from bench import camera, labels as L, metrics as M, models, replay as R, telemetry as T
from bench.landmarks import (ClipHeader, FrameRecord, HandObs, LandmarksFormatError, PoseObs, read_jsonl,
                             write_csv, write_jsonl)
from bench.synthetic_clip import build_clip, mediapipe_label_for_side
from bench.tune import DatasetClip, Grid, Tuner, count_changed, suggestions_markdown

# The synthetic clip is built once (≈ 0.3 s), replay over it takes ≈ 0.6 s.
CLIP = build_clip()
INTERVALS = L.parse_labels(CLIP.labels_text())
DURATION = float(CLIP.header.source["duration_s"])


def events_of(result, engine):
    return [(e.gesture, round(e.t_s, 2)) for e in result.events if e.engine == engine]


def seg(name):
    return next((a, b) for n, a, b in CLIP.segments if n == name)


# ====================================================================== landmarks
class TestLandmarksIO(unittest.TestCase):
    def test_jsonl_roundtrip_and_rounding(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "clip.landmarks.jsonl")
            n = write_jsonl(path, CLIP.header, CLIP.frames[:50])
            self.assertEqual(n, 50)
            header, frames = read_jsonl(path)
            self.assertEqual(header.name, "synthetic_clip")
            self.assertEqual(header.fps, 30.0)
            self.assertEqual(len(frames), 50)
            src = next(f for f in CLIP.frames[:50] if f.hands)
            dst = next(f for f in frames if f.frame == src.frame)
            self.assertEqual(len(dst.hands), len(src.hands))
            np.testing.assert_allclose(dst.hands[0].lm, src.hands[0].lm, atol=1e-5)
            self.assertEqual(dst.hands[0].label, src.hands[0].label)
            self.assertEqual(dst.pose.lm.shape, (33, 5))
            np.testing.assert_allclose(dst.pose.engine_array(), src.pose.lm[:, :4], atol=1e-5)

    def test_csv_long_format(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "clip.csv")
            frames = CLIP.frames[30:33]   # fist + pose
            n = write_csv(path, frames)
            expected = sum(21 * len(f.hands) + (33 if f.pose is not None else 0) for f in frames)
            self.assertEqual(n, expected)
            with open(path, encoding="utf-8") as f:
                head = f.readline().strip().split(",")
            self.assertEqual(head[:4], ["frame", "t_s", "kind", "inst"])

    def test_format_errors(self):
        with self.assertRaises(LandmarksFormatError):
            HandObs.from_json({"label": "Left", "score": 1, "lm": [[0, 0, 0]] * 20})
        with self.assertRaises(LandmarksFormatError):
            PoseObs.from_json({"lm": [[0, 0]] * 33})
        with self.assertRaises(LandmarksFormatError):
            ClipHeader.from_json({"schema": "something/else"})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "bad.jsonl")
            with open(path, "w") as f:
                f.write('{"type": "frame", "frame": 0, "t_s": 0, "hands": [], "pose": null}\n')
            with self.assertRaises(LandmarksFormatError):   # no header
                read_jsonl(path)

    def test_pose_without_visibility_is_padded(self):
        p = PoseObs.from_json({"lm": np.zeros((33, 3)).tolist()})
        self.assertEqual(p.lm.shape, (33, 5))
        self.assertTrue(np.all(p.lm[:, 3] == 1.0))


# ======================================================================== camera
class TestCamera(unittest.TestCase):
    def test_focal_hfov_math(self):
        self.assertAlmostEqual(camera.focal_normalized_from_hfov(64.0), 0.8, places=2)
        self.assertAlmostEqual(camera.hfov_from_focal_normalized(0.8), 64.0, places=0)
        self.assertAlmostEqual(camera.hfov_from_focal_px(2052.4, 3840), 86.18, places=1)
        with self.assertRaises(camera.CameraError):
            camera.focal_normalized_from_hfov(0.0)

    def test_make_camera_priorities_and_assumption(self):
        c = camera.make_camera(3840, 2160, 29.97, hfov_deg=90.0)
        self.assertEqual(c.source, "param:hfov")
        self.assertAlmostEqual(c.focal_normalized, 0.5, places=6)
        c = camera.make_camera(3840, 2160, 29.97, focal_px=1920.0)
        self.assertEqual(c.source, "param:focal_px")
        self.assertAlmostEqual(c.detector_overrides()["ORBIT_FOCAL_NORMALIZED"], 0.5)
        c = camera.make_camera(3840, 2160, 29.97, assume_neo2=True)
        self.assertEqual(c.source, "assumption:.3.2.15")
        self.assertTrue(any("NOT confirmed" in n for n in c.notes))
        self.assertTrue(any("not 4:3" in n for n in c.notes))
        c = camera.make_camera(1920, 1080, 30.0)
        self.assertEqual(c.source, "engine-default")
        self.assertAlmostEqual(c.focal_normalized, 0.8, places=3)
        back = camera.CameraModel.from_json(c.to_json())
        self.assertAlmostEqual(back.focal_normalized, 0.8, places=3)

    def test_fps_helpers(self):
        self.assertEqual(camera.effective_fps(29.97, 3), 9.99)
        self.assertIsNone(camera.fps_warning(30.0))
        self.assertIsNotNone(camera.fps_warning(10.0))
        self.assertIsNotNone(camera.fps_warning(None))


# ======================================================================== models
def _fake_task_bytes(payload: bytes = b"tflite-bytes") -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        z.writestr("hand_detector.tflite", payload)
    return buf.getvalue()


class TestModels(unittest.TestCase):
    def test_registry_is_official_and_pinned(self):
        for name, spec in models.MODELS.items():
            self.assertTrue(spec.url.startswith("https://storage.googleapis.com/mediapipe-models/"), name)
            self.assertEqual(len(spec.sha256), 64)
            self.assertEqual(len(spec.md5), 32)
            self.assertGreater(spec.size, 1_000_000)
            self.assertTrue(spec.filename.endswith(".task"))
        self.assertEqual(models.POSE_VARIANTS["full"], "pose_landmarker_full")

    def test_download_verification_rejects_mismatch_and_cleans_up(self):
        calls = []

        def fake_dl(url, dest):
            calls.append(url)
            with open(dest, "wb") as f:
                f.write(_fake_task_bytes())

        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(models.ModelVerificationError):
                models.ensure_model("hand_landmarker", model_dir=d, downloader=fake_dl)
            self.assertEqual(calls, [models.MODELS["hand_landmarker"].url])
            self.assertEqual(os.listdir(d), [])           # neither a broken file nor .part

    def test_allow_unpinned_accepts_valid_archive_and_caches(self):
        calls = []

        def fake_dl(url, dest):
            calls.append(url)
            with open(dest, "wb") as f:
                f.write(_fake_task_bytes())

        with tempfile.TemporaryDirectory() as d:
            path = models.ensure_model("lite", model_dir=d, downloader=fake_dl, allow_unpinned=True)
            self.assertTrue(path.endswith("pose_landmarker_lite.task"))
            self.assertTrue(os.path.isfile(path))
            path2 = models.ensure_model("lite", model_dir=d, downloader=fake_dl, allow_unpinned=True)
            self.assertEqual(path, path2)
            self.assertEqual(len(calls), 1)                # not downloaded the second time
            info = models.verify_model_file(path, models.MODELS["pose_landmarker_lite"], strict=False)
            self.assertFalse(info["matches_pin"])
            self.assertTrue(info["is_task_archive"])

    def test_non_archive_is_rejected_even_unpinned(self):
        def fake_dl(url, dest):
            with open(dest, "wb") as f:
                f.write(b"<html>not a model</html>")

        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(models.ModelVerificationError):
                models.ensure_model("hand_landmarker", model_dir=d, downloader=fake_dl, allow_unpinned=True)
            self.assertEqual(os.listdir(d), [])

    def test_unknown_model_name(self):
        with self.assertRaises(models.ModelError):
            models.ensure_model("face_landmarker", model_dir=tempfile.gettempdir(), downloader=lambda u, d: None)


# ======================================================================= extract
def _mp_landmark(x, y, z, vis=None, pres=None):
    ns = SimpleNamespace(x=x, y=y, z=z)
    if vis is not None:
        ns.visibility = vis
        ns.presence = pres if pres is not None else 1.0
    return ns


def _fake_hand_result(frame: FrameRecord):
    """Imitates MediaPipe's HandLandmarkerResult (duck typing) for a frame of the synthetic clip."""
    return SimpleNamespace(
        hand_landmarks=[[_mp_landmark(*p) for p in h.lm] for h in frame.hands],
        handedness=[[SimpleNamespace(category_name=h.label, score=h.score, display_name=h.label)] for h in frame.hands],
        hand_world_landmarks=[[_mp_landmark(*(p * 0.1)) for p in h.lm] for h in frame.hands])


def _fake_pose_result(frame: FrameRecord):
    if frame.pose is None:
        return SimpleNamespace(pose_landmarks=[], pose_world_landmarks=[], segmentation_masks=None)
    return SimpleNamespace(pose_landmarks=[[_mp_landmark(r[0], r[1], r[2], r[3], r[4]) for r in frame.pose.lm]],
                           pose_world_landmarks=[[_mp_landmark(r[0], r[1], r[2]) for r in frame.pose.lm]],
                           segmentation_masks=None)


class FakeFrameSource:
    def __init__(self, frames, width=1920, height=1080, fps=30.0, name="fake.mp4"):
        self._frames = frames
        self.width, self.height, self.fps, self.name = width, height, fps, name
        self.frame_count = len(frames)

    def frames(self, step=1, start_s=0.0, end_s=None):
        for rec in self._frames:
            if rec.t_s < start_s or (end_s is not None and rec.t_s > end_s):
                continue
            if rec.frame % step == 0:
                yield rec.frame, rec.t_s, np.zeros((self.height, self.width, 3), dtype=np.uint8)


class FakeLandmarkers:
    """Returns the landmarks of the synthetic clip by frame time (as if MediaPipe had found them)."""

    def __init__(self, frames):
        from bench.extract import hands_from_result, pose_from_result
        self._by_ms = {int(round(f.t_s * 1000)): f for f in frames}
        self._h, self._p = hands_from_result, pose_from_result
        self.hand_calls = []

    def detect_hands(self, rgb, t_ms):
        self.hand_calls.append(rgb.shape)
        return self._h(_fake_hand_result(self._by_ms[t_ms]), with_world=True)

    def detect_pose(self, rgb, t_ms):
        return self._p(_fake_pose_result(self._by_ms[t_ms]), with_world=False)

    def describe(self):
        return {"backend": "fake"}

    def close(self):
        pass


class TestExtract(unittest.TestCase):
    def test_result_conversion_duck_typing(self):
        from bench.extract import hands_from_result, pose_from_result
        frame = next(f for f in CLIP.frames if len(f.hands) == 2)
        hands = hands_from_result(_fake_hand_result(frame), with_world=True)
        self.assertEqual(len(hands), 2)
        self.assertEqual(hands[0].label, frame.hands[0].label)
        self.assertAlmostEqual(hands[0].score, frame.hands[0].score)
        np.testing.assert_allclose(hands[0].lm, frame.hands[0].lm)
        self.assertEqual(hands[0].world.shape, (21, 3))
        pose = pose_from_result(_fake_pose_result(frame))
        self.assertEqual(pose.lm.shape, (33, 5))
        np.testing.assert_allclose(pose.lm, frame.pose.lm)
        self.assertIsNone(pose_from_result(_fake_pose_result(FrameRecord(0, 0.0))))
        self.assertEqual(hands_from_result(None), [])

    def test_run_extract_with_mocks_roundtrip(self):
        from bench.extract import ExtractOptions, run_extract
        frames = CLIP.frames[120:180]   # COMMAND → ORBIT, two hands and a pose
        source = FakeFrameSource(frames)
        lms = FakeLandmarkers(frames)
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "fake.landmarks.jsonl")
            csv_path = os.path.join(d, "fake.csv")
            stats = run_extract(source, lms, out, ExtractOptions(step=2, max_side=640, progress_every=0), csv_path=csv_path)
            self.assertEqual(stats.frames, 30)
            self.assertEqual(stats.frames_with_pose, 30)
            self.assertGreater(stats.frames_with_hands, 0)
            self.assertTrue(all(shape[1] == 640 for shape in lms.hand_calls))   # the frame was downscaled to max_side
            header, got = read_jsonl(out)
            self.assertEqual(header.step, 2)
            self.assertEqual(header.source["name"], "fake.mp4")
            self.assertEqual(header.extract["backend"], "fake")
            self.assertEqual(header.camera["source"], "engine-default")   # 1920 — the Neo 2 assumption is not applied
            self.assertEqual([g.frame for g in got], [f.frame for f in frames if f.frame % 2 == 0])
            src = frames[0]
            self.assertEqual(len(got[0].hands), len(src.hands))
            np.testing.assert_allclose(got[0].hands[0].lm, src.hands[0].lm, atol=1e-5)
            self.assertEqual(got[0].hands[0].world.shape, (21, 3))
            self.assertTrue(os.path.getsize(csv_path) > 0)
            # the extracted data is read by replay and gives the same gestures as the original
            res = R.Replayer(R.ReplayConfig(engines=("detector",))).run(header, got)
            self.assertIn("ORBIT", [e.gesture for e in res.events])

    def test_time_window(self):
        from bench.extract import ExtractOptions, run_extract
        frames = CLIP.frames[:90]
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "w.jsonl")
            stats = run_extract(FakeFrameSource(frames), FakeLandmarkers(frames), out,
                                ExtractOptions(start_s=1.0, end_s=2.0, progress_every=0))
            self.assertEqual(stats.frames, 31)

    def test_resize_and_crop_geometry(self):
        from bench.extract import crop_box_from_pose, map_crop_hands, resize_max_side
        rgb = np.zeros((1080, 1920, 3), dtype=np.uint8)
        small, scale = resize_max_side(rgb, 640)
        self.assertEqual(small.shape[1], 640)
        self.assertAlmostEqual(scale, 1 / 3, places=5)
        same, s1 = resize_max_side(rgb, 0)
        self.assertIs(same, rgb)
        self.assertEqual(s1, 1.0)
        frame = next(f for f in CLIP.frames if f.pose is not None and f.hands)
        box = crop_box_from_pose(frame.pose, 1920, 1080, margin=0.1)
        self.assertIsNotNone(box)
        x0, y0, x1, y1 = box
        self.assertTrue(0 <= x0 < x1 <= 1920 and 0 <= y0 < y1 <= 1080)
        # a hand found in the crop, after remapping, matches the hand in the full frame
        h = frame.hands[0]
        lm_crop = h.lm.copy()
        lm_crop[:, 0] = (h.lm[:, 0] * 1920 - x0) / (x1 - x0)
        lm_crop[:, 1] = (h.lm[:, 1] * 1080 - y0) / (y1 - y0)
        lm_crop[:, 2] = h.lm[:, 2] * 1920 / (x1 - x0)
        mapped = map_crop_hands([HandObs(h.label, h.score, lm_crop)], box, 1920, 1080)[0]
        np.testing.assert_allclose(mapped.lm, h.lm, atol=1e-9)
        # invisible pose → no crop
        invisible = PoseObs(lm=np.hstack([frame.pose.lm[:, :3], np.zeros((33, 2))]))
        self.assertIsNone(crop_box_from_pose(invisible, 1920, 1080))

    def test_mediapipe_missing_gives_clear_error(self):
        from bench.extract import MediaPipeLandmarkers
        import builtins
        real_import = builtins.__import__

        def fake_import(name, *a, **k):
            if name.startswith("mediapipe"):
                raise ImportError("no mediapipe")
            return real_import(name, *a, **k)

        builtins.__import__ = fake_import
        try:
            with self.assertRaises(ImportError) as ctx:
                MediaPipeLandmarkers("hand.task", None)
        finally:
            builtins.__import__ = real_import
        self.assertIn("mediapipe", str(ctx.exception))


# ===================================================================== telemetry
class TestTelemetry(unittest.TestCase):
    CSV = ("t_s,frame,iso,height_above_takeoff_m,v_north_ms,v_east_ms,v_down_ms,camatt_pitch_deg,north_m,east_m\n"
           "0.0,0,350,0.9,0.3,0.4,0.0,-18.7,0.0,0.0\n"
           "0.033366,1,350,1.0,0.0,0.0,0.0,-18.5,3.0,4.0\n"
           "0.066733,2,,1.1,0.1,0.0,0.0,-18.2,0.0,0.0\n")

    def test_join_by_frame_and_time(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "DJI_20260405101000_0098_D_meta_anon.csv")
            with open(path, "w") as f:
                f.write(self.CSV)
            tele = T.Telemetry.load(path)
            self.assertEqual(len(tele), 3)
            j = tele.join(1, 0.0334)
            self.assertTrue(j["tele_matched"])
            self.assertEqual(j["tele_height_above_takeoff_m"], 1.0)
            self.assertAlmostEqual(j["tele_dist_from_start_m"], 5.0)
            j0 = tele.join(0, 0.0)
            self.assertAlmostEqual(j0["tele_speed_ms"], 0.5)
            self.assertNotIn("tele_iso", tele.join(2, 0.0667))        # an empty cell is not carried over
            self.assertTrue(tele.join(None, 0.07)["tele_matched"])     # by nearest time
            self.assertFalse(tele.join(None, 5.0)["tele_matched"])     # too far
            self.assertFalse(tele.join(99, 99.0)["tele_matched"])
            self.assertEqual(T.find_telemetry("DJI_20260405101000_0098_D.landmarks.jsonl", d), path)
            self.assertIsNone(T.find_telemetry("my_video.mp4", d))

    def test_srt_frame_cnt_is_one_based(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x_srt_anon.csv")
            with open(path, "w") as f:
                f.write("t_s,frame_cnt,rel_alt_m,eis\n0.0,1,0.9,normal\n0.034,2,1.0,normal\n")
            tele = T.Telemetry.load(path)
            self.assertEqual(tele.at_frame(0)["rel_alt_m"], 0.9)
            self.assertEqual(tele.join(1, 0.034)["tele_eis"], "normal")

    def test_repo_data_dir_has_neo2_csv(self):
        data_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "data", "neo2")
        if not os.path.isdir(data_dir):
            self.skipTest("no data/neo2")
        path = T.find_telemetry("DJI_20260405101000_0098_D.MP4", data_dir)
        self.assertIsNotNone(path)
        tele = T.Telemetry.load(path)
        self.assertGreater(len(tele), 300)
        j = tele.join(12, 0.4004)
        self.assertTrue(j["tele_matched"])
        self.assertIn("tele_height_above_takeoff_m", j)
        # anonymized: no coordinates in the columns
        self.assertFalse(any(c in ("latitude", "longitude", "lat", "lon", "abs_alt_m") for c in tele.columns))


# ======================================================================== replay
class TestReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = R.Replayer(R.ReplayConfig()).run(CLIP.header, CLIP.frames)

    def test_all_engines_detect_scenario_without_false_positives(self):
        det = events_of(self.result, "detector")
        self.assertEqual([g for g, _ in det], ["COMMAND_MODE", "ORBIT", "COMMAND_MODE", "DRONY", "COMMAND_MODE",
                                                "ROCKET", "COMMAND_MODE", "FOLLOW"])
        self.assertEqual([g for g, _ in events_of(self.result, "sine")], ["SINE_LAND"])
        proc = [g for g, _ in events_of(self.result, "processor")]
        self.assertEqual(proc, ["COMMAND_MODE", "ORBIT", "COMMAND_MODE", "DRONY", "COMMAND_MODE", "ROCKET",
                                "COMMAND_MODE", "FOLLOW", "SINE_LAND"])
        # events fall into their segments (the detector fires at the end of the gesture)
        for name, gesture in (("orbit", "ORBIT"), ("drony", "DRONY"), ("rocket", "ROCKET"), ("follow", "FOLLOW")):
            a, b = seg(name)
            t = next(t for g, t in det if g == gesture)
            self.assertTrue(a <= t <= b + 0.1, (name, t, a, b))
        a, b = seg("sine_land")
        t_land = events_of(self.result, "sine")[0][1]
        self.assertTrue(a <= t_land <= b)
        # negatives (walking, waving, standing sideways) — nothing
        neg_start = seg("walking")[0]
        self.assertFalse([e for e in self.result.events if e.t_s >= neg_start])

    def test_command_latency_is_three_seconds_by_frame_clock(self):
        a, _ = seg("command")
        t = events_of(self.result, "detector")[0][1]
        self.assertAlmostEqual(t - a, 3.0, delta=0.05)
        self.assertIs(gd_module.time.__class__.__name__ != "FrameClock", True)   # the clock is restored

    def test_rows_carry_features_and_details(self):
        rows = self.result.rows
        self.assertEqual(len(rows), len(CLIP.frames))
        orbit_rows = [r for r in rows if seg("orbit")[0] <= r["t_s"] <= seg("orbit")[1]]
        self.assertTrue(any(r["orbit_n"] > 10 for r in orbit_rows))
        # the circle is horizontal: in the image plane it is seen as a swing (≈ ±0.5 turn), depth — from the hand size
        self.assertTrue(any(abs(r["orbit_rotation_image_turns"]) > 0.3 for r in orbit_rows))
        self.assertTrue(any(r["orbit_depth_range_hand"] > 1.0 for r in orbit_rows))
        self.assertTrue(all(r["r_index_up"] for r in orbit_rows if r.get("r_present")))
        self.assertTrue(all(r["l_fist"] and r["left_fist_raised"] for r in orbit_rows if r.get("l_present")))
        drony_rows = [r for r in rows if seg("drony")[0] <= r["t_s"] <= seg("drony")[1]]
        self.assertTrue(any(r.get("drony_disp_hand") and r["drony_disp_hand"] > 1.0 for r in drony_rows))
        rocket_rows = [r for r in rows if seg("rocket")[0] <= r["t_s"] <= seg("rocket")[1]]
        self.assertTrue(any(r.get("rocket_rise") and r["rocket_rise"] > 0.1 for r in rocket_rows))
        self.assertTrue(any(r.get("r_palm_up") is True or r.get("r_palm_down") is True for r in rocket_rows))
        land_rows = [r for r in rows if seg("sine_land")[0] <= r["t_s"] <= seg("sine_land")[1]]
        self.assertTrue(any(r["sine_state"] == "ARM_FORWARD" for r in land_rows))
        self.assertTrue(any(r["sine_squat"] for r in land_rows))
        self.assertIn("COMMAND_READY", {r["fsm_state"] for r in rows})
        ev = next(e for e in self.result.events if e.gesture == "ROCKET" and e.engine == "detector")
        self.assertTrue(ev.details["height_verified"])
        self.assertTrue(ev.details.get("palm_up_verified") or ev.details.get("palm_down_verified"))
        self.assertEqual({r["hands_meta"][0]["side_source"] for r in rows if r["hands_meta"]}, {"pose"})

    def test_side_sources(self):
        # labels as on a real drone camera facing the person: "label" as is gives the same events as the pose
        as_is = R.Replayer(R.ReplayConfig(side_source="label", engines=("detector",))).run(CLIP.header, CLIP.frames)
        self.assertEqual([g for g, _ in events_of(as_is, "detector")], [g for g, _ in events_of(self.result, "detector")])
        wrong = R.Replayer(R.ReplayConfig(side_source="label-swapped", engines=("detector",))).run(CLIP.header, CLIP.frames)
        # swapping the labels of a non-mirroring camera gives the wrong sides: nothing fires except FOLLOW, which is
        # symmetric by design since 05.11.2026 (two mirrored fists at one level)
        self.assertEqual([g for g, _ in events_of(wrong, "detector") if g != "FOLLOW"], [])
        mirrored = build_clip(scenario=("silence", "command", "orbit"), mirrored_labels=True)
        ok = R.Replayer(R.ReplayConfig(side_source="label-swapped", engines=("detector",))).run(mirrored.header, mirrored.frames)
        self.assertIn("ORBIT", [g for g, _ in events_of(ok, "detector")])
        # without a pose the side is taken from the label as is
        no_pose = [FrameRecord(f.frame, f.t_s, f.hands, None) for f in CLIP.frames]
        res = R.Replayer(R.ReplayConfig(side_source="pose", engines=("detector",))).run(CLIP.header, no_pose)
        srcs = {r["hands_meta"][0]["side_source"] for r in res.rows if r["hands_meta"]}
        self.assertEqual(srcs, {"label"})

    def test_overrides_apply_to_instance_only(self):
        res = R.Replayer(R.ReplayConfig(engines=("detector",), detector_overrides={"ORBIT_MAX_ROUNDNESS": 0.01})).run(
            CLIP.header, CLIP.frames)
        self.assertNotIn("ORBIT", [g for g, _ in events_of(res, "detector")])
        self.assertEqual(GestureDetector.ORBIT_MAX_ROUNDNESS, 0.45)       # the class is untouched
        self.assertEqual(res.config["detector_overrides"]["ORBIT_MAX_ROUNDNESS"], 0.01)
        with self.assertRaises(R.OverrideError):
            R.Replayer(R.ReplayConfig(detector_overrides={"NO_SUCH": 1})).run(CLIP.header, CLIP.frames[:5])
        with self.assertRaises(R.OverrideError):
            R.make_sine_config({"nope": 1})
        cfg = R.make_sine_config({"arm_forward_min_reach": 0.9})
        self.assertEqual(cfg.arm_forward_min_reach, 0.9)
        self.assertEqual(SineControlConfig().arm_forward_min_reach, SineControlConfig.arm_forward_min_reach)
        self.assertNotEqual(SineControlConfig().arm_forward_min_reach, 0.9)   # the default is untouched

    def test_camera_sets_focal_and_fps_scale(self):
        cam = camera.make_camera(1920, 1080, 30.0, hfov_deg=90.0)
        res = R.Replayer(R.ReplayConfig(engines=("detector",), camera=cam)).run(CLIP.header, CLIP.frames[:5])
        self.assertAlmostEqual(res.config["detector_overrides"]["ORBIT_FOCAL_NORMALIZED"], 0.5)
        det_s, sine_s = R.frame_scale_overrides(0.5)
        self.assertEqual(det_s["ORBIT_WINDOW_FRAMES"], 45)
        self.assertEqual(sine_s["sideways_hold_frames"], 4)
        hdr = ClipHeader(source=dict(CLIP.header.source), extract={"step": 3}, camera={})
        res = R.Replayer(R.ReplayConfig(engines=("detector",), fps_scale=True)).run(hdr, CLIP.frames[::3][:20])
        self.assertAlmostEqual(res.eff_fps, 10.0)
        self.assertTrue(res.warnings)
        self.assertEqual(res.config["detector_overrides"]["ORBIT_WINDOW_FRAMES"], 30)

    def test_patched_clock_restores(self):
        original = gd_module.time
        with R.patched_clock(R.FrameClock(5.0)):
            self.assertEqual(gd_module.time.time(), 5.0)
        self.assertIs(gd_module.time, original)

    def test_parse_overrides(self):
        self.assertEqual(R.parse_overrides(["A=1", "B=0.5", "C=true", "D=text"]), {"A": 1, "B": 0.5, "C": True, "D": "text"})
        with self.assertRaises(R.OverrideError):
            R.parse_overrides(["novalue"])

    def test_write_outputs(self):
        with tempfile.TemporaryDirectory() as d:
            R.write_replay_jsonl(self.result, os.path.join(d, "r.jsonl"))
            R.write_replay_csv(self.result, os.path.join(d, "r.csv"))
            with open(os.path.join(d, "r.jsonl"), encoding="utf-8") as f:
                first = json.loads(f.readline())
            self.assertEqual(first["type"], "replay_header")
            self.assertIn("events", first["summary"])
            with open(os.path.join(d, "r.csv"), encoding="utf-8") as f:
                self.assertIn("det_gesture", f.readline())


# ======================================================================== labels
class TestLabels(unittest.TestCase):
    def test_parse_variants(self):
        text = ("# comment\n"
                "ORBIT 12.3-15.1  # circle\n"
                "orbit 20 21.5 slow\n"
                "DRONY 0:41.5-0:43.0\n"
                "sit_down 1:02-1:08\n"   # alias (ALIASES in bench/labels.py)
                "gesture,start,end,note\n"
                "ROCKET,5,6.5,up\n"
                "negative\n")
        ivs = L.parse_labels(text)
        self.assertEqual([(i.gesture, i.start_s, i.end_s) for i in ivs],
                         [("ROCKET", 5.0, 6.5), ("ORBIT", 12.3, 15.1), ("ORBIT", 20.0, 21.5), ("DRONY", 41.5, 43.0),
                          ("SINE_LAND", 62.0, 68.0)])
        self.assertEqual(ivs[1].note, "circle")
        self.assertEqual(ivs[2].note, "slow")
        self.assertEqual(ivs[0].note, "up")
        self.assertEqual(L.parse_labels("negative\n"), [])
        back = L.parse_labels(L.format_labels(ivs))
        self.assertEqual(len(back), len(ivs))

    def test_errors(self):
        with self.assertRaises(L.LabelError):
            L.parse_labels("WAVE 1-2")
        with self.assertRaises(L.LabelError):
            L.parse_labels("ORBIT 5-2")
        with self.assertRaises(L.LabelError):
            L.parse_labels("ORBIT abc-2")
        with self.assertRaises(L.LabelError):
            L.parse_labels("ORBIT")


# ======================================================================= metrics
def ev(t, gesture, engine="detector"):
    return R.Event(t_s=t, frame=int(t * 30), engine=engine, gesture=gesture)


class TestMetrics(unittest.TestCase):
    def test_precision_recall_latency_duplicates_confusion(self):
        intervals = [L.Interval("ORBIT", 10.0, 12.0), L.Interval("ORBIT", 20.0, 22.0), L.Interval("DRONY", 30.0, 31.0),
                     L.Interval("SINE_LAND", 40.0, 44.0)]
        events = [ev(11.5, "ORBIT"), ev(11.8, "ORBIT"),      # TP + duplicate
                  ev(22.5, "ORBIT"),                          # within tolerance after the end → TP
                  ev(30.5, "ORBIT"),                          # ORBIT during DRONY → FP, confusion
                  ev(50.0, "ROCKET"),                         # ROCKET on the background → FP
                  ev(5.0, "SINE_LAND", "sine"),               # false landing
                  ev(43.0, "SINE_LAND", "sine")]              # landing found
        cm = M.evaluate(events, intervals, engine="raw", tol_after=1.0, duration_s=60.0, clip_name="c")
        orbit = cm.per_gesture["ORBIT"]
        self.assertEqual((orbit.n_intervals, orbit.n_recalled, orbit.tp, orbit.fp, orbit.duplicates), (2, 2, 2, 1, 1))
        self.assertAlmostEqual(orbit.precision, 2 / 3)
        self.assertEqual(orbit.recall, 1.0)
        self.assertEqual(sorted(round(v, 1) for v in orbit.latencies), [1.5, 2.5])
        self.assertEqual(cm.per_gesture["DRONY"].recall, 0.0)
        self.assertEqual(len(cm.per_gesture["DRONY"].missed), 1)
        self.assertEqual(cm.per_gesture["ROCKET"].fp, 1)
        self.assertIsNone(cm.per_gesture["ROCKET"].recall)
        self.assertEqual(cm.landing_fp, 1)
        self.assertEqual(cm.per_gesture["SINE_LAND"].recall, 1.0)
        self.assertEqual(cm.confusion[("ORBIT", "DRONY")], 1)
        self.assertEqual(cm.confusion[("ROCKET", "background")], 1)
        self.assertEqual(cm.total_fp, 3)
        self.assertAlmostEqual(cm.fp_per_minute, 3.0)
        self.assertAlmostEqual(cm.micro_recall, 3 / 4)
        md = M.report_markdown([("raw", cm)], config={"x": 1})
        self.assertIn("False landings (SINE_LAND outside labels): 1", md)
        self.assertIn("| ORBIT | 2 | 2 |", md)
        self.assertIn("ROCKET", md)
        d = cm.as_dict()
        self.assertEqual(d["landing_fp"], 1)

    def test_duplicates_counted_separately(self):
        cm = M.evaluate([ev(11.0, "ORBIT"), ev(11.2, "ORBIT"), ev(11.4, "ORBIT")], [L.Interval("ORBIT", 10, 12)], engine="detector")
        m = cm.per_gesture["ORBIT"]
        self.assertEqual((m.tp, m.duplicates, m.fp, m.precision), (1, 2, 0, 1.0))

    def test_engine_scope_and_aggregate(self):
        intervals = [L.Interval("ORBIT", 10, 12), L.Interval("SINE_LAND", 40, 44)]
        det = M.evaluate([ev(11, "ORBIT")], intervals, engine="detector")
        self.assertEqual(det.total_intervals, 1)             # landing is not attributed to the detector
        sine = M.evaluate([], intervals, engine="sine")
        self.assertEqual(list(sine.per_gesture), ["SINE_LAND"])
        proc = M.evaluate([ev(11, "ORBIT", "processor"), ev(1, "TRACKING", "processor")], intervals, engine="processor")
        self.assertEqual(proc.total_intervals, 2)
        self.assertNotIn("TRACKING", proc.per_gesture)
        agg = M.aggregate([det, M.evaluate([ev(50, "ORBIT")], [], engine="detector", clip_name="neg")])
        self.assertEqual((agg.per_gesture["ORBIT"].tp, agg.per_gesture["ORBIT"].fp), (1, 1))
        self.assertEqual(agg.clips, ["neg"])
        self.assertEqual(M.evaluate([], [], engine="raw").macro_recall, None)

    def test_synthetic_clip_is_perfect_under_default_thresholds(self):
        res = R.Replayer(R.ReplayConfig()).run(CLIP.header, CLIP.frames)
        for engine in ("raw", "processor"):
            cm = M.evaluate(res.events, INTERVALS, engine=engine, duration_s=DURATION)
            self.assertEqual(cm.landing_fp, 0, engine)
            self.assertEqual(cm.total_fp, 0, engine)
            self.assertEqual(cm.micro_recall, 1.0, engine)
            self.assertEqual(cm.total_intervals, len(INTERVALS))


# ========================================================================== tune
class TestTune(unittest.TestCase):
    REACH = SineControlConfig.arm_forward_min_reach      # the current default (0.6 after the O4 Pro clip)
    GRID = {"sine": {"arm_forward_max_vertical": [0.3, 5.0], "arm_forward_min_reach": [REACH, 0.0]}}

    def test_grid_prefers_zero_landing_fp_then_fewest_changes(self):
        grid = Grid.from_dict(self.GRID)
        self.assertEqual(grid.size, 4)
        tuner = Tuner([DatasetClip("synthetic", CLIP.header, CLIP.frames, INTERVALS)])
        results = tuner.grid(grid)
        self.assertEqual(len(results), 4)
        best = results[0]
        self.assertEqual(best.metrics.landing_fp, 0)
        self.assertEqual(best.sine, {"arm_forward_max_vertical": 0.3, "arm_forward_min_reach": self.REACH})
        self.assertEqual(count_changed(best.detector, best.sine), 0)
        loose = results[-1]
        self.assertEqual(loose.sine, {"arm_forward_max_vertical": 5.0, "arm_forward_min_reach": 0.0})
        self.assertGreaterEqual(loose.metrics.landing_fp, 1)
        self.assertEqual(SineControlConfig().arm_forward_max_vertical, 0.3)   # the code is not changed
        md = suggestions_markdown(results, grid, dataset_names=["synthetic"])
        self.assertIn("arm_forward_max_vertical = 0.3", md)
        self.assertIn("NOT changed", md)

    def test_coordinate_strategy_and_cache(self):
        grid = Grid.from_dict({"detector": {"ORBIT_MAX_ROUNDNESS": [0.45, 0.01]}})
        tuner = Tuner([DatasetClip("synthetic", CLIP.header, CLIP.frames, INTERVALS)])
        results = tuner.coordinate(grid, rounds=2)
        self.assertEqual(results[0].detector["ORBIT_MAX_ROUNDNESS"], 0.45)
        self.assertEqual(results[-1].metrics.per_gesture["ORBIT"].recall, 0.0)
        self.assertEqual(tuner.evaluations, 2)       # cache: repeating the same point is not recomputed

    def test_grid_validation(self):
        with self.assertRaises(R.OverrideError):
            Grid.from_dict({"detector": {"NOPE": [1]}})
        with self.assertRaises(R.OverrideError):
            Grid.from_dict({"sine": {"arm_forward_min_reach": []}})
        with self.assertRaises(ValueError):
            Tuner([])


# ============================================================================ CLI
class TestCLI(unittest.TestCase):
    def test_demo_runs_whole_pipeline(self):
        from bench.__main__ import main
        with tempfile.TemporaryDirectory() as d:
            rc = main(["demo", "--out-dir", d, "--no-plots"])
            self.assertEqual(rc, 0)
            for name in ("synthetic_clip.landmarks.jsonl", "synthetic_clip.labels.txt", "synthetic_clip.replay.jsonl",
                         "synthetic_clip.replay.csv", "report.md", "tune.md", "tune.json", "grid.json"):
                self.assertTrue(os.path.isfile(os.path.join(d, name)), name)
            with open(os.path.join(d, "report.md"), encoding="utf-8") as f:
                report = f.read()
            self.assertIn("False landings (SINE_LAND outside labels): 0", report)
            with open(os.path.join(d, "tune.json"), encoding="utf-8") as f:
                tune = json.load(f)
            self.assertEqual(tune["candidates"][0]["objective"]["landing_fp"], 0)

    def test_replay_and_metrics_commands(self):
        from bench.__main__ import main
        with tempfile.TemporaryDirectory() as d:
            lm = os.path.join(d, "DJI_20260405101000_0098_D.landmarks.jsonl")
            write_jsonl(lm, CLIP.header, CLIP.frames)
            with open(os.path.join(d, "DJI_20260405101000_0098_D.labels.txt"), "w", encoding="utf-8") as f:
                f.write(CLIP.labels_text())
            rc = main(["replay", lm, "--report", os.path.join(d, "r.md"), "--set", "ORBIT_MAX_ROUNDNESS=0.45",
                       "--labels-template", os.path.join(d, "draft.txt"), "--data-dir", d])
            self.assertEqual(rc, 0)
            self.assertTrue(os.path.isfile(os.path.join(d, "DJI_20260405101000_0098_D.replay.jsonl")))
            self.assertTrue(os.path.isfile(os.path.join(d, "draft.txt")))
            rc = main(["metrics", "--clip", lm, "--out-dir", os.path.join(d, "out"), "--data-dir", d])
            self.assertEqual(rc, 0)
            self.assertTrue(os.path.isfile(os.path.join(d, "out", "metrics.json")))
            self.assertEqual(main(["replay", lm, "--set", "BAD=1"]), 2)
            self.assertEqual(main(["models", "--list"]), 0)

    def test_labels_template_is_commented(self):
        from bench.__main__ import labels_template
        res = R.Replayer(R.ReplayConfig()).run(CLIP.header, CLIP.frames)
        text = labels_template(res)
        self.assertTrue(all(line.startswith("#") for line in text.strip().splitlines()))
        self.assertIn("ORBIT", text)


@unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
class TestPlots(unittest.TestCase):
    def test_plot_clip_and_metrics(self):
        from bench.plots import plot_clip, plot_metrics
        res = R.Replayer(R.ReplayConfig()).run(CLIP.header, CLIP.frames[:300])
        cm = M.evaluate(res.events, INTERVALS, engine="raw", duration_s=10.0)
        with tempfile.TemporaryDirectory() as d:
            p1 = plot_clip(res, INTERVALS, os.path.join(d, "clip.png"))
            p2 = plot_metrics(cm.as_dict()["per_gesture"], os.path.join(d, "m.png"))
            self.assertGreater(os.path.getsize(p1), 10_000)
            self.assertGreater(os.path.getsize(p2), 5_000)


class TestSyntheticClip(unittest.TestCase):
    def test_labels_and_handedness_convention(self):
        self.assertEqual(mediapipe_label_for_side("left"), "Left")               # as on the real drone camera
        self.assertEqual(mediapipe_label_for_side("left", mirrored=True), "Right")
        self.assertEqual({i.gesture for i in INTERVALS}, {"COMMAND_MODE", "ORBIT", "DRONY", "ROCKET", "FOLLOW", "SINE_LAND"})
        self.assertEqual(sum(1 for i in INTERVALS if i.gesture == "COMMAND_MODE"), 4)
        self.assertTrue(all(f.pose is not None for f in CLIP.frames))
        two = next(f for f in CLIP.frames if len(f.hands) == 2)
        self.assertEqual({h.label for h in two.hands}, {"Left", "Right"})


if __name__ == "__main__":
    unittest.main(verbosity=1)
