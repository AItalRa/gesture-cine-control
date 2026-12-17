"""
Measure the recognition speed on the board itself (there are no published MediaPipe numbers for RK3566).

    cd /opt/gesture-cine/src && ../venv/bin/python -m onboard.measure --frames 500
    ... --source blank --size 640x480              # no camera: inference on a black frame (hands absent!)
    ... --source camera --config /etc/gesture-cine/onboard.json   # the configured camera, person in view
    ... --pose full --num-hands 1                  # model variants

Stop the service first (sudo systemctl stop gesture-cine-onboard): it holds the camera.
Prints one JSON object: per-frame latency p50/p95/p99 (ms) of hands, pose and both, achieved FPS, camera read
time, CPU temperature min/max, CPU frequency, and the versions. Warm-up frames are excluded. A black frame
measures the empty-scene path only (the hand detector finds nothing, no landmark model runs), so report
camera runs with a person showing both hands as the real figure.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Sequence

import numpy as np


def percentiles(values_ms: Sequence[float]) -> Dict[str, Optional[float]]:
    if not values_ms:
        return {"n": 0, "p50": None, "p95": None, "p99": None, "mean": None}
    a = np.asarray(values_ms, dtype=float)
    return {"n": int(a.size), "p50": round(float(np.percentile(a, 50)), 2),
            "p95": round(float(np.percentile(a, 95)), 2), "p99": round(float(np.percentile(a, 99)), 2),
            "mean": round(float(a.mean()), 2)}


def _read_int(path: str) -> Optional[int]:
    try:
        with open(path, "r", encoding="ascii") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


def cpu_info() -> Dict[str, Any]:
    freqs = [_read_int(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq") for i in range(8)]
    gov = None
    try:
        with open("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor", "r", encoding="ascii") as f:
            gov = f.read().strip()
    except OSError:
        pass
    return {"cur_freq_mhz": [f // 1000 for f in freqs if f is not None], "governor": gov,
            "temp_c": (lambda t: None if t is None else t / 1000.0)(_read_int("/sys/class/thermal/thermal_zone0/temp"))}


def run_measurement(frames: Callable[[], Optional[np.ndarray]], landmarkers, n: int, warmup: int,
                    clock: Callable[[], float] = time.perf_counter) -> Dict[str, Any]:
    """frames() → rgb or None; landmarkers: detect_hands/detect_pose (bench.extract.Landmarkers)."""
    hand_ms: List[float] = []
    pose_ms: List[float] = []
    total_ms: List[float] = []
    read_ms: List[float] = []
    temps: List[float] = []
    hands_seen = 0
    t_start = None
    done = 0
    for i in range(n + warmup):
        t0 = clock()
        rgb = frames()
        t1 = clock()
        if rgb is None:
            continue
        t_ms = int(round(t1 * 1000.0))
        hands = landmarkers.detect_hands(rgb, t_ms)
        t2 = clock()
        landmarkers.detect_pose(rgb, t_ms)
        t3 = clock()
        if i < warmup:
            continue
        if t_start is None:
            t_start = t0
        done += 1
        hands_seen += 1 if hands else 0
        read_ms.append((t1 - t0) * 1000.0)
        hand_ms.append((t2 - t1) * 1000.0)
        pose_ms.append((t3 - t2) * 1000.0)
        total_ms.append((t3 - t0) * 1000.0)
        if done % 25 == 0:
            t = cpu_info()["temp_c"]
            if t is not None:
                temps.append(t)
    elapsed = (clock() - t_start) if t_start is not None else 0.0
    return {"frames": done, "fps": round(done / elapsed, 2) if elapsed > 0 else None,
            "frames_with_hands": hands_seen, "camera_read_ms": percentiles(read_ms),
            "hands_ms": percentiles(hand_ms), "pose_ms": percentiles(pose_ms), "frame_total_ms": percentiles(total_ms),
            "temp_c": {"min": min(temps) if temps else None, "max": max(temps) if temps else None}}


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(prog="python -m onboard.measure", description=__doc__.split("\n\n")[0])
    p.add_argument("--source", choices=("blank", "camera"), default="camera")
    p.add_argument("--config", default="/etc/gesture-cine/onboard.json")
    p.add_argument("--size", default="640x480", help="blank frame size WxH")
    p.add_argument("--frames", type=int, default=500)
    p.add_argument("--warmup", type=int, default=50)
    p.add_argument("--pose", choices=("lite", "full", "heavy"), default=None, help="default: from the config")
    p.add_argument("--num-hands", type=int, default=None)
    args = p.parse_args(argv)

    from onboard import config as C
    from onboard.recognizer import create_mediapipe_landmarkers
    cfg = C.load_config(args.config)
    vision = dict(cfg["vision"])
    if args.pose:
        vision["pose_model"] = args.pose
    if args.num_hands:
        vision["num_hands"] = args.num_hands
    lm = create_mediapipe_landmarkers(vision)
    cam = None
    if args.source == "blank":
        w, h = (int(v) for v in args.size.lower().split("x"))
        blank = np.zeros((h, w, 3), dtype=np.uint8)
        frames = lambda: blank
        size = [w, h]
    else:
        from onboard.camera import make_camera
        cam = make_camera(cfg)
        cam.open()

        def frames():
            fr = cam.read()
            return None if fr is None else fr[1]
        size = [cfg["camera"]["width"], cfg["camera"]["height"]]
    before = cpu_info()
    try:
        result = run_measurement(frames, lm, args.frames, args.warmup)
    finally:
        if cam is not None:
            cam.close()
        lm.close()
    import mediapipe  # already imported by the landmarkers
    out = {"source": args.source, "size": size, "pose_model": vision["pose_model"], "num_hands": vision["num_hands"],
           "mediapipe": getattr(mediapipe, "__version__", "?"), "python": platform.python_version(),
           "kernel": platform.release(), "machine": platform.machine(), "cpu_before": before, "cpu_after": cpu_info(),
           "result": result}
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
