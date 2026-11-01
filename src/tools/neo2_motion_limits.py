#!/usr/bin/env python3
"""Real motion limits of the DJI Neo 2 from anonymized video telemetry (data/neo2/*_meta_anon.csv).

Why: the simulator's micro-movements (push-in, pull-out, sweep, orbit, portrait approach) must not
require speeds, accelerations, tilts and camera rotations from the drone that it does not show in real
flights. The script computes per-frame distributions and prints p50/p95/p99/max, as well as
a ready block of constants for simulator/motion_limits.py.

Data source: CSV from src/tools/dji_meta_extract.py --anonymize (the fields were verified against SRT and calculations,
see data/DJI_METADATA_FIELDS.md). They contain no coordinates, altitude above sea level or time of day.

Clip groups (the rule is printed in the report):
  near_person: range from the start point <= NEAR_MAX_RANGE_M and height <= NEAR_MAX_HEIGHT_M
                (shooting near a person, EIS on); this is the mode of our micro-movements;
  flight:      everything else (long fast flight); the upper bound of the drone's capabilities.

Method:
  * horizontal speed = hypot(v_north, v_east), vertical = |v_down| (NED, m/s, step 0.1 m/s);
  * accelerations come from the speed smoothed by the ACCEL_SMOOTH_S moving average (the speed is quantized
    at 0.1 m/s, a per-frame difference gives noise up to 25 m/s^2);
  * body angles: |pitch|, |roll|; yaw rate = unwrap(body_yaw) / dt;
  * camera pitch (camatt_pitch_deg, the camera orientation in space): min/max and rate;
    "gimbal" = camatt_pitch - body_pitch (the interpretation is unproven, see the field map);
  * camera rotation rate from the cam_q* quaternions (present only with EIS off):
    the angle between adjacent frames / dt.

Usage:
  cd src && python3 tools/neo2_motion_limits.py [--data ../data/neo2] [--python] [--json]
Standard library + numpy only.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys
from typing import Dict, List, Optional

import numpy as np

NEAR_MAX_RANGE_M = 20.0     # range from the start point, m
NEAR_MAX_HEIGHT_M = 5.0     # height above the takeoff point, m
ACCEL_SMOOTH_S = 0.5        # speed smoothing window before differentiation, s
PERCENTILES = (50, 95, 99)

DEFAULT_DATA_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "neo2"))

COLUMNS = ("t_s", "v_north_ms", "v_east_ms", "v_down_ms", "body_pitch_deg", "body_roll_deg", "body_yaw_deg",
           "camatt_pitch_deg", "north_m", "east_m", "height_above_takeoff_m", "cam_qw", "cam_qx", "cam_qy", "cam_qz")


def _f(value: Optional[str]) -> float:
    return float(value) if value not in (None, "") else math.nan


def load_clip(path: str) -> Dict[str, np.ndarray]:
    """Reads an anonymized `djmd` CSV into a dict of numpy arrays (no value -> nan)."""
    with open(path, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise ValueError(f"{path}: empty CSV")
    missing = [c for c in COLUMNS if c not in rows[0]]
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    clip = {c: np.array([_f(r[c]) for r in rows], dtype=float) for c in COLUMNS}
    clip["name"] = os.path.basename(path)
    return clip


def classify(clip: Dict[str, np.ndarray]) -> str:
    rng = np.nanmax(np.hypot(clip["north_m"], clip["east_m"]))
    height = np.nanmax(clip["height_above_takeoff_m"])
    return "near_person" if rng <= NEAR_MAX_RANGE_M and height <= NEAR_MAX_HEIGHT_M else "flight"


def _smooth(x: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return x
    return np.convolve(x, np.ones(window) / window, mode="valid")


def _rate(x: np.ndarray, t: np.ndarray) -> np.ndarray:
    dt = np.diff(t)
    ok = dt > 1e-6
    return np.diff(x)[ok] / dt[ok]


def derive_samples(clip: Dict[str, np.ndarray]) -> Dict[str, np.ndarray]:
    """Per-frame derived quantities of a single clip (without nan)."""
    t = clip["t_s"]
    vn, ve, vd = clip["v_north_ms"], clip["v_east_ms"], clip["v_down_ms"]
    dt_med = float(np.median(np.diff(t)))
    window = max(1, int(round(ACCEL_SMOOTH_S / dt_med)))
    vn_s, ve_s, vd_s = _smooth(vn, window), _smooth(ve, window), _smooth(vd, window)
    t_s = t[window // 2: window // 2 + len(vn_s)]
    out = {
        "v_horizontal": np.hypot(vn, ve),
        "v_vertical": np.abs(vd),
        "a_horizontal": np.hypot(_rate(vn_s, t_s), _rate(ve_s, t_s)),
        "a_vertical": np.abs(_rate(vd_s, t_s)),
        "body_pitch": np.abs(clip["body_pitch_deg"]),
        "body_roll": np.abs(clip["body_roll_deg"]),
        "yaw_rate": np.abs(np.rad2deg(_rate(np.unwrap(np.deg2rad(clip["body_yaw_deg"])), t))),
        "camera_pitch": clip["camatt_pitch_deg"],
        "gimbal_pitch": clip["camatt_pitch_deg"] - clip["body_pitch_deg"],
        "camera_pitch_rate": np.abs(_rate(clip["camatt_pitch_deg"], t)),
    }
    q = np.stack([clip["cam_qw"], clip["cam_qx"], clip["cam_qy"], clip["cam_qz"]], axis=1)
    if np.isfinite(q).all(axis=1).sum() > 2:
        good = np.isfinite(q).all(axis=1)
        qg, tg = q[good], t[good]
        dots = np.clip(np.abs(np.sum(qg[1:] * qg[:-1], axis=1)), 0.0, 1.0)
        angle = np.rad2deg(2.0 * np.arccos(dots))
        dt = np.diff(tg)
        out["camera_rotation_rate"] = angle[dt > 1e-6] / dt[dt > 1e-6]
    else:
        out["camera_rotation_rate"] = np.array([], dtype=float)
    return {k: v[np.isfinite(v)] for k, v in out.items()}


def summarize(samples: np.ndarray) -> Dict[str, float]:
    if samples.size == 0:
        return {"n": 0}
    stats = {"n": int(samples.size), "min": float(np.min(samples)), "max": float(np.max(samples))}
    for p in PERCENTILES:
        stats[f"p{p}"] = float(np.percentile(samples, p))
    return stats


def compute(data_dir: str = DEFAULT_DATA_DIR) -> Dict[str, object]:
    """Statistics per clip and per group. Returns a JSON-compatible dict."""
    paths = sorted(glob.glob(os.path.join(data_dir, "*_meta_anon.csv")))
    if not paths:
        raise FileNotFoundError(f"no *_meta_anon.csv in {data_dir}")
    clips = [load_clip(p) for p in paths]
    per_clip, groups = {}, {"near_person": [], "flight": [], "all": []}
    for clip in clips:
        group = classify(clip)
        samples = derive_samples(clip)
        per_clip[clip["name"]] = {
            "group": group,
            "frames": int(len(clip["t_s"])),
            "duration_s": float(clip["t_s"][-1] - clip["t_s"][0]),
            "stats": {k: summarize(v) for k, v in samples.items()},
        }
        groups[group].append(samples)
        groups["all"].append(samples)
    group_stats = {}
    for name, members in groups.items():
        if not members:
            continue
        merged = {k: np.concatenate([m[k] for m in members]) for k in members[0]}
        group_stats[name] = {
            "clips": [c["name"] for c in clips if classify(c) == name or name == "all"],
            "frames": int(sum(len(m["v_horizontal"]) for m in members)),
            "stats": {k: summarize(v) for k, v in merged.items()},
        }
    return {
        "data_dir": os.path.abspath(data_dir),
        "rule": {"near_max_range_m": NEAR_MAX_RANGE_M, "near_max_height_m": NEAR_MAX_HEIGHT_M,
                 "accel_smooth_s": ACCEL_SMOOTH_S},
        "clips": per_clip,
        "groups": group_stats,
    }


ROWS = (
    ("v_horizontal", "horizontal speed, m/s"),
    ("v_vertical", "vertical speed, m/s"),
    ("a_horizontal", f"horizontal acceleration (smoothed {ACCEL_SMOOTH_S} s), m/s^2"),
    ("a_vertical", f"vertical acceleration (smoothed {ACCEL_SMOOTH_S} s), m/s^2"),
    ("body_pitch", "|body pitch|, deg"),
    ("body_roll", "|body roll|, deg"),
    ("yaw_rate", "body yaw rate, deg/s"),
    ("camera_pitch", "camera pitch (in space), deg"),
    ("gimbal_pitch", "camera pitch - body pitch, deg"),
    ("camera_pitch_rate", "camera tilt rate, deg/s"),
    ("camera_rotation_rate", "camera rotation rate (quaternions), deg/s"),
)


def format_table(report: Dict[str, object]) -> str:
    lines = []
    for gname, g in report["groups"].items():
        lines.append(f"\n### Group `{gname}`: {g['frames']} frames, clips: {', '.join(g['clips'])}")
        lines.append("| Quantity | min | p50 | p95 | p99 | max | n |")
        lines.append("|---|---|---|---|---|---|---|")
        for key, label in ROWS:
            s = g["stats"][key]
            if s["n"] == 0:
                lines.append(f"| {label} | — | — | — | — | — | 0 |")
                continue
            lines.append(f"| {label} | {s['min']:.1f} | {s['p50']:.1f} | {s['p95']:.1f} | {s['p99']:.1f} | {s['max']:.1f} | {s['n']} |")
    return "\n".join(lines)


# Constant selection policy (the same in simulator/motion_limits.py):
#  * near_person -> p95 for speeds, accelerations and body tilts: the mode of micro-movements near a person;
#  * yaw, camera tilt rate and rotation rate barely changed in the near clips (the drone was hovering and
#    did not turn: p95 ~ 3 deg/s and 6 deg/s); such "limits" would forbid any orbit, so
#    flight/p95 is used for them (the upper bound of what the drone really does);
#  * the camera tilt range relative to the body (camatt_pitch - body_pitch): min/max over all clips:
#    when hovering (the body is ~horizontal) this is the available camera tilt in space.
LIMIT_FIELDS = ("v_horizontal", "v_vertical", "a_horizontal", "a_vertical", "yaw_rate_dps", "body_tilt_deg",
                "camera_pitch_down_deg", "camera_pitch_up_deg", "camera_pitch_rate_dps", "camera_rotation_rate_dps")


def build_limits(report: Dict[str, object]) -> Dict[str, Dict[str, object]]:
    """MotionLimits constants from the compute() report: {name: {field: value}}."""
    groups = report["groups"]

    def pick(group: str, key: str, stat: str) -> float:
        return round(groups[group]["stats"][key][stat], 1)

    def rot(group: str, stat: str) -> Optional[float]:
        s = groups[group]["stats"]["camera_rotation_rate"]
        return round(s[stat], 1) if s["n"] else None

    gimbal = groups["all"]["stats"]["gimbal_pitch"]
    pitch_down, pitch_up = round(-gimbal["min"], 1), round(gimbal["max"], 1)

    def entry(name: str, motion_group: str, motion_stat: str, turn_group: str, turn_stat: str) -> Dict[str, object]:
        g_m, g_t = groups[motion_group], groups[turn_group]
        return {
            "name": name.lower(),
            "v_horizontal": pick(motion_group, "v_horizontal", motion_stat),
            "v_vertical": pick(motion_group, "v_vertical", motion_stat),
            "a_horizontal": pick(motion_group, "a_horizontal", motion_stat),
            "a_vertical": pick(motion_group, "a_vertical", motion_stat),
            "yaw_rate_dps": pick(turn_group, "yaw_rate", turn_stat),
            "body_tilt_deg": max(pick(motion_group, "body_pitch", motion_stat), pick(motion_group, "body_roll", motion_stat)),
            "camera_pitch_down_deg": pitch_down,
            "camera_pitch_up_deg": pitch_up,
            "camera_pitch_rate_dps": pick(turn_group, "camera_pitch_rate", turn_stat),
            "camera_rotation_rate_dps": rot(turn_group, turn_stat),
            "source": (f"{motion_group}/{motion_stat} ({g_m['frames']} frames: {', '.join(g_m['clips'])}); "
                       f"rotations: {turn_group}/{turn_stat} ({g_t['frames']} frames); "
                       f"camera tilt: all/min-max"),
        }

    out = {}
    if "near_person" in groups and "flight" in groups:
        out["NEO2_NEAR_PERSON"] = entry("NEO2_NEAR_PERSON", "near_person", "p95", "flight", "p95")
    if "flight" in groups:
        out["NEO2_FLIGHT_P95"] = entry("NEO2_FLIGHT_P95", "flight", "p95", "flight", "p95")
        out["NEO2_FLIGHT_P99"] = entry("NEO2_FLIGHT_P99", "flight", "p99", "flight", "p99")
    return out


def limits_block(report: Dict[str, object]) -> str:
    """Ready-made constants text for simulator/motion_limits.py."""
    parts = []
    for name, fields in build_limits(report).items():
        body = ",\n".join(f"    {k}={v!r}" for k, v in fields.items())
        parts.append(f"{name} = MotionLimits(\n{body},\n)")
    return "\n\n".join(parts)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--data", default=DEFAULT_DATA_DIR, help="folder with *_meta_anon.csv")
    ap.add_argument("--json", action="store_true", help="print the full JSON report")
    ap.add_argument("--python", action="store_true", help="print only the MotionLimits constants block")
    args = ap.parse_args(argv)
    report = compute(args.data)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=1))
        return 0
    if args.python:
        print(limits_block(report))
        return 0
    print(f"Data: {report['data_dir']}")
    print(f"near_person rule: range <= {NEAR_MAX_RANGE_M} m and height <= {NEAR_MAX_HEIGHT_M} m; "
          f"acceleration smoothing {ACCEL_SMOOTH_S} s")
    for name, c in report["clips"].items():
        print(f"  {name}: {c['group']}, {c['frames']} frames, {c['duration_s']:.1f} s")
    print(format_table(report))
    print("\n### Constants (p95 for near_person; p95/p99 for flight)\n")
    print(limits_block(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
