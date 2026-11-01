"""Bench CLI: ``cd src && PYTHONPATH=. python3 -m bench <command> …``

  models   — download/verify the MediaPipe models (official Google URLs, SHA-256)
  extract  — video → landmarks JSONL (+CSV)            [requires opencv-python and mediapipe]
  replay   — landmarks → per-frame log of decisions and features (+labels → metrics, plot)
  metrics  — report over several clips (precision / recall / latency, false landings)
  tune     — grid search over thresholds; prints proposed constants, does not change the code
  demo     — synthetic clip → the whole pipeline (self-check without MediaPipe and video)

Naming convention: ``<clip>.landmarks.jsonl`` + ``<clip>.labels.txt`` side by side; telemetry is looked up in
``--data-dir`` by the DJI identifier (``DJI_YYYYMMDDhhmmss_NNNN_D``) in the clip name.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

from bench.camera import CameraModel, make_camera
from bench.labels import Interval, LabelError, load_labels
from bench.landmarks import ClipHeader, read_jsonl
from bench.metrics import DEFAULT_REPORT_ENGINES, ClipMetrics, aggregate, evaluate, report_markdown
from bench.models import MODELS, POSE_VARIANTS, ModelError, default_model_dir, ensure_model
from bench.replay import (ENGINES, SIDE_SOURCES, OverrideError, ReplayConfig, ReplayResult, Replayer,
                          parse_overrides, write_replay_csv, write_replay_jsonl)
from bench.telemetry import Telemetry, find_telemetry

DEFAULT_DATA_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "data", "neo2")


def log(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


# ------------------------------------------------------------------ helpers
def stem_of(landmarks_path: str) -> str:
    base = landmarks_path
    for suffix in (".landmarks.jsonl", ".landmarks.json", ".jsonl", ".json"):
        if base.endswith(suffix):
            return base[: -len(suffix)]
    return os.path.splitext(base)[0]


def default_labels_path(landmarks_path: str) -> Optional[str]:
    for cand in (stem_of(landmarks_path) + ".labels.txt", stem_of(landmarks_path) + ".labels.csv"):
        if os.path.isfile(cand):
            return cand
    return None


def load_telemetry_for(header: ClipHeader, landmarks_path: str, explicit: Optional[str], data_dir: Optional[str]) -> Optional[Telemetry]:
    path = explicit
    if path is None and data_dir:
        path = find_telemetry(header.name, data_dir) or find_telemetry(os.path.basename(landmarks_path), data_dir)
    if not path:
        return None
    tele = Telemetry.load(path)
    log(f"telemetry: {os.path.basename(path)} ({len(tele)} rows)")
    return tele


def camera_from_args(args: argparse.Namespace, header: Optional[ClipHeader] = None) -> Optional[CameraModel]:
    hfov = getattr(args, "hfov", None)
    focal = getattr(args, "focal_px", None)
    if hfov is None and focal is None:
        if header is not None and header.camera.get("source") not in (None, "unknown", "engine-default"):
            return CameraModel.from_json(header.camera)   # as recorded by extract
        return None
    w = int(header.source.get("width", 0)) if header else 0
    h = int(header.source.get("height", 0)) if header else 0
    fps = float(header.source.get("fps", 0.0) or 0.0) if header else 0.0
    return make_camera(w, h, fps, hfov_deg=hfov, focal_px=focal)


def replay_config_from_args(args: argparse.Namespace, header: Optional[ClipHeader]) -> ReplayConfig:
    engines = tuple(ENGINES) if getattr(args, "engine", "all") == "all" else (args.engine,)
    return ReplayConfig(engines=engines, side_source=args.side_source,
                        detector_overrides=parse_overrides(getattr(args, "set", None) or []),
                        sine_overrides=parse_overrides(getattr(args, "sine_set", None) or []),
                        camera=camera_from_args(args, header), fps=getattr(args, "fps", None),
                        fps_scale=bool(getattr(args, "fps_scale", False)),
                        aspect_correct=bool(getattr(args, "aspect_correct", False)),
                        min_hand_score=float(getattr(args, "min_hand_score", 0.0)),
                        merge_gap_s=float(getattr(args, "merge_gap", 0.5)))


def add_replay_options(p: argparse.ArgumentParser) -> None:
    p.add_argument("--engine", choices=("all",) + tuple(ENGINES), default="all", help="which engines to run")
    p.add_argument("--side-source", choices=SIDE_SOURCES, default="pose",
                   help="hand side: from pose (default), MediaPipe label as is, label with swap (drone camera without pose)")
    p.add_argument("--set", action="append", metavar="NAME=VALUE", help="GestureDetector constant on the instance (may be repeated)")
    p.add_argument("--sine-set", action="append", metavar="name=value", help="SineControlConfig field (may be repeated)")
    p.add_argument("--hfov", type=float, help="camera HFOV, ° → ORBIT_FOCAL_NORMALIZED")
    p.add_argument("--focal-px", type=float, help="camera focal length in pixels (alternative to --hfov)")
    p.add_argument("--fps", type=float, help="override the header fps")
    p.add_argument("--fps-scale", action="store_true", help="scale the in-frames constants to the effective fps")
    p.add_argument("--aspect-correct", action="store_true", help="y → y·h/w (isotropic units; NOT done in flight)")
    p.add_argument("--min-hand-score", type=float, default=0.0, help="drop hands with a handedness score below this")
    p.add_argument("--merge-gap", type=float, default=0.5, help="a repeat of the same gesture closer than this window (s) counts as one event")
    p.add_argument("--tol-before", type=float, default=0.0, help="tolerance before the start of a label interval, s")
    p.add_argument("--tol-after", type=float, default=1.0, help="tolerance after the end of a label interval, s")
    p.add_argument("--data-dir", default=DEFAULT_DATA_DIR, help="directory with anonymized DJI telemetry (data/neo2)")


def labels_template(result: ReplayResult) -> str:
    lines = ["# Draft labels from bench events — VERIFY against the video and fix the boundaries.",
             "# Format: GESTURE start-end [# comment]; time in seconds or mm:ss.s"]
    for e in result.events:
        if e.engine == "processor" and e.gesture != "TRACKING":
            lines.append(f"# {e.gesture} {max(0.0, e.t_s - 1.5):.2f}-{e.t_s:.2f}  # processor event at {e.t_s:.2f} s")
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------ commands
def cmd_models(args: argparse.Namespace) -> int:
    names = ["hand_landmarker"]
    if args.pose == "all":
        names += list(POSE_VARIANTS.values())
    else:
        names.append(POSE_VARIANTS[args.pose])
    model_dir = args.model_dir or default_model_dir()
    log(f"model directory: {model_dir}")
    for name in names:
        spec = MODELS[name]
        if args.list:
            print(f"{name:22s} {spec.size:>10d} bytes  sha256 {spec.sha256}  {spec.url}")
            continue
        try:
            path = ensure_model(name, model_dir=model_dir, force=args.force, allow_unpinned=args.allow_unpinned, log=log)
            print(f"OK  {name}: {path}")
        except ModelError as exc:
            log(f"ERROR {name}: {exc}")
            return 2
    return 0


def cmd_extract(args: argparse.Namespace) -> int:
    from bench.extract import ExtractOptions, VideoFrameSource, create_landmarkers, run_extract
    out = args.out or (stem_of(os.path.basename(args.video)) + ".landmarks.jsonl")
    source = VideoFrameSource(args.video)
    log(f"video: {source.name} {source.width}x{source.height} @ {source.fps:.3f} fps, frames {source.frame_count}")
    camera = make_camera(source.width, source.height, source.fps, hfov_deg=args.hfov, focal_px=args.focal_px,
                         assume_neo2=not args.no_neo2_assumption)
    for n in camera.notes:
        log(f"camera: {n}")
    pose = None if args.pose == "none" else args.pose
    landmarkers = create_landmarkers(pose=pose, model_dir=args.model_dir, num_hands=args.num_hands, mode=args.mode,
                                     hand_crop=args.hand_crop, log=log, with_world=args.world,
                                     min_hand_detection_confidence=args.min_hand_detection,
                                     min_hand_presence_confidence=args.min_hand_presence,
                                     min_tracking_confidence=args.min_tracking,
                                     min_pose_detection_confidence=args.min_pose_detection,
                                     min_pose_presence_confidence=args.min_pose_presence)
    opts = ExtractOptions(step=args.step, max_side=args.max_side, start_s=args.start, end_s=args.end,
                          hand_crop=args.hand_crop, crop_margin=args.crop_margin, crop_max_side=args.crop_max_side,
                          progress_every=args.progress_every)
    try:
        stats = run_extract(source, landmarkers, out, opts, camera=camera, csv_path=args.csv, log=log)
    finally:
        landmarkers.close()
        source.close()
    print(json.dumps({"out": out, "csv": args.csv, **stats.as_dict()}, ensure_ascii=False, indent=2))
    return 0


def _run_replay_one(landmarks_path: str, args: argparse.Namespace, labels_path: Optional[str] = None,
                    telemetry_path: Optional[str] = None) -> Tuple[ReplayResult, List[Interval]]:
    header, frames = read_jsonl(landmarks_path)
    log(f"landmarks: {os.path.basename(landmarks_path)} — {len(frames)} frames, clip {header.name}, "
        f"fps {header.fps}, step {header.step}")
    cfg = replay_config_from_args(args, header)
    tele = load_telemetry_for(header, landmarks_path, telemetry_path, getattr(args, "data_dir", None))
    result = Replayer(cfg).run(header, frames, tele)
    for w in result.warnings:
        log(f"warning: {w}")
    lp = labels_path or default_labels_path(landmarks_path)
    intervals: List[Interval] = load_labels(lp) if lp else []
    if lp:
        log(f"labels: {os.path.basename(lp)} — {len(intervals)} intervals")
    return result, intervals


def cmd_replay(args: argparse.Namespace) -> int:
    result, intervals = _run_replay_one(args.landmarks, args, args.labels, args.telemetry)
    out = args.out or (stem_of(args.landmarks) + ".replay.jsonl")
    write_replay_jsonl(result, out)
    log(f"log: {out}")
    if args.csv:
        write_replay_csv(result, args.csv)
        log(f"csv: {args.csv}")
    print(json.dumps(result.summary(), ensure_ascii=False, indent=2))
    for e in result.events:
        print(f"  {e.engine:9s} {e.gesture:13s} t={e.t_s:8.2f} s  frame {e.frame}")
    if args.labels_template:
        with open(args.labels_template, "w", encoding="utf-8") as f:
            f.write(labels_template(result))
        log(f"labels draft: {args.labels_template}")
    duration = float(result.header.source.get("duration_s") or (result.rows[-1]["t_s"] if result.rows else 0.0))
    parts: List[Tuple[str, ClipMetrics]] = []
    if intervals:
        for eng in DEFAULT_REPORT_ENGINES:
            parts.append((eng, evaluate(result.events, intervals, engine=eng, tol_before=args.tol_before,
                                        tol_after=args.tol_after, duration_s=duration, clip_name=result.header.name)))
        for eng, cm in parts:
            print(f"[{eng}] false landings {cm.landing_fp}, total false {cm.total_fp}, recall micro "
                  f"{'—' if cm.micro_recall is None else f'{cm.micro_recall:.2f}'}")
    if args.report:
        notes = [f"Clip: {result.header.name}; frames {len(result.rows)}; effective fps "
                 f"{'—' if result.eff_fps is None else f'{result.eff_fps:.2f}'}"] + [f"⚠ {w}" for w in result.warnings]
        if not intervals:
            notes.append("No labels — event log only (metrics were not computed).")
        with open(args.report, "w", encoding="utf-8") as f:
            f.write(report_markdown(parts, title=f"Gesture bench — {result.header.name}", notes=notes, config=result.config))
        log(f"report: {args.report}")
    if args.plot:
        try:
            from bench.plots import plot_clip
            plot_clip(result, intervals, args.plot)
            log(f"plot: {args.plot}")
        except ImportError as exc:
            log(str(exc))
    return 0


def _resolve_dataset(args: argparse.Namespace) -> List[Tuple[str, Optional[str], Optional[str]]]:
    items: List[Tuple[str, Optional[str], Optional[str]]] = []
    if getattr(args, "dataset", None):
        with open(args.dataset, "r", encoding="utf-8") as f:
            for entry in json.load(f):
                items.append((entry["landmarks"], entry.get("labels"), entry.get("telemetry")))
    clips = list(getattr(args, "clip", None) or [])
    labels = list(getattr(args, "labels", None) or [])
    teles = list(getattr(args, "telemetry", None) or [])
    for i, c in enumerate(clips):
        items.append((c, labels[i] if i < len(labels) else None, teles[i] if i < len(teles) else None))
    if not items:
        raise SystemExit("specify --clip LANDMARKS.jsonl (may be repeated) or --dataset manifest.json")
    return items


def cmd_metrics(args: argparse.Namespace) -> int:
    items = _resolve_dataset(args)
    per_engine: Dict[str, List[ClipMetrics]] = {eng: [] for eng in DEFAULT_REPORT_ENGINES}
    rows_by_clip: Dict[str, List[Dict[str, Any]]] = {}
    notes: List[str] = []
    os.makedirs(args.out_dir, exist_ok=True)
    for lm_path, lb_path, te_path in items:
        result, intervals = _run_replay_one(lm_path, args, lb_path, te_path)
        name = result.header.name
        rows_by_clip[name] = result.rows
        duration = float(result.header.source.get("duration_s") or (result.rows[-1]["t_s"] if result.rows else 0.0))
        if not intervals:
            notes.append(f"{name}: no labels → treated as a negative clip (all events are false)")
        for eng in DEFAULT_REPORT_ENGINES:
            cm = evaluate(result.events, intervals, engine=eng, tol_before=args.tol_before, tol_after=args.tol_after,
                          duration_s=duration, clip_name=name)
            for m in cm.per_gesture.values():
                for e in m.fp_events:
                    e.details["_clip"] = name
            per_engine[eng].append(cm)
        if args.plots:
            try:
                from bench.plots import plot_clip
                png = os.path.join(args.out_dir, f"{stem_of(os.path.basename(lm_path))}.png")
                plot_clip(result, intervals, png)
                log(f"plot: {png}")
            except ImportError as exc:
                log(str(exc))
    parts = [(eng, aggregate(per_engine[eng])) for eng in DEFAULT_REPORT_ENGINES]
    report_path = os.path.join(args.out_dir, args.report)
    with open(report_path, "w", encoding="utf-8") as f:
        f.write(report_markdown(parts, title="Gesture bench — summary report", notes=notes, rows_by_clip=rows_by_clip))
    log(f"report: {report_path}")
    with open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump({eng: cm.as_dict() for eng, cm in parts}, f, ensure_ascii=False, indent=2)
    if args.plots:
        try:
            from bench.plots import plot_metrics
            for eng, cm in parts:
                plot_metrics(cm.as_dict()["per_gesture"], os.path.join(args.out_dir, f"metrics_{eng}.png"),
                             title=f"Precision / recall — {eng}")
        except ImportError as exc:
            log(str(exc))
    for eng, cm in parts:
        print(f"[{eng}] clips {len(cm.clips)}, false landings {cm.landing_fp}, total false {cm.total_fp}, "
              f"recall micro {'—' if cm.micro_recall is None else f'{cm.micro_recall:.2f}'}")
    return 0


def cmd_tune(args: argparse.Namespace) -> int:
    from bench.tune import DatasetClip, Grid, Tuner, results_json, suggestions_markdown
    grid = Grid.load(args.grid)
    items = _resolve_dataset(args)
    dataset: List[DatasetClip] = []
    base_cfg: Optional[ReplayConfig] = None
    for lm_path, lb_path, te_path in items:
        header, frames = read_jsonl(lm_path)
        lp = lb_path or default_labels_path(lm_path)
        intervals = load_labels(lp) if lp else []
        tele = load_telemetry_for(header, lm_path, te_path, args.data_dir)
        dataset.append(DatasetClip(header.name, header, frames, intervals, tele))
        if base_cfg is None:
            base_cfg = replay_config_from_args(args, header)
        log(f"{header.name}: {len(frames)} frames, {len(intervals)} intervals")
    tuner = Tuner(dataset, base=base_cfg, engine=args.eval_engine, tol_before=args.tol_before, tol_after=args.tol_after, log=log)
    if args.strategy == "grid":
        results = tuner.grid(grid, max_combos=args.max_combos, seed=args.seed)
    else:
        results = tuner.coordinate(grid, rounds=args.rounds)
    md = suggestions_markdown(results, grid, top=args.top, engine=args.eval_engine, dataset_names=[d.name for d in dataset])
    print(md)
    if args.report:
        with open(args.report, "w", encoding="utf-8") as f:
            f.write(md)
        log(f"report: {args.report}")
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(results_json(results, grid, args.eval_engine), f, ensure_ascii=False, indent=2, default=str)
        log(f"json: {args.out}")
    return 0


def cmd_demo(args: argparse.Namespace) -> int:
    from bench.landmarks import write_jsonl
    from bench.synthetic_clip import build_clip
    os.makedirs(args.out_dir, exist_ok=True)
    clip = build_clip()
    lm_path = os.path.join(args.out_dir, "synthetic_clip.landmarks.jsonl")
    lb_path = os.path.join(args.out_dir, "synthetic_clip.labels.txt")
    write_jsonl(lm_path, clip.header, clip.frames)
    with open(lb_path, "w", encoding="utf-8") as f:
        f.write(clip.labels_text())
    log(f"synthetic clip: {lm_path} ({len(clip.frames)} frames), labels {lb_path}")
    ns = argparse.Namespace(landmarks=lm_path, labels=lb_path, telemetry=None, out=os.path.join(args.out_dir, "synthetic_clip.replay.jsonl"),
                            csv=os.path.join(args.out_dir, "synthetic_clip.replay.csv"), report=os.path.join(args.out_dir, "report.md"),
                            plot=os.path.join(args.out_dir, "synthetic_clip.png") if not args.no_plots else None,
                            labels_template=None, engine="all", side_source="pose", set=None, sine_set=None, hfov=None,
                            focal_px=None, fps=None, fps_scale=False, aspect_correct=False, min_hand_score=0.0,
                            merge_gap=0.5, tol_before=0.0, tol_after=1.0, data_dir=None)
    cmd_replay(ns)
    grid_path = os.path.join(args.out_dir, "grid.json")
    with open(grid_path, "w", encoding="utf-8") as f:
        json.dump({"detector": {"ORBIT_MAX_ROUNDNESS": [0.35, 0.45]},
                   "sine": {"arm_forward_min_reach": [0.8, 0.0], "arm_forward_max_vertical": [0.3, 5.0]}}, f, indent=2)
    nt = argparse.Namespace(grid=grid_path, clip=[lm_path], labels=[lb_path], telemetry=None, dataset=None,
                            eval_engine="raw", strategy="grid", max_combos=50, seed=0, rounds=1, top=10,
                            report=os.path.join(args.out_dir, "tune.md"), out=os.path.join(args.out_dir, "tune.json"),
                            engine="all", side_source="pose", set=None, sine_set=None, hfov=None, focal_px=None, fps=None,
                            fps_scale=False, aspect_correct=False, min_hand_score=0.0, merge_gap=0.5, tol_before=0.0,
                            tol_after=1.0, data_dir=None)
    cmd_tune(nt)
    log(f"done: {args.out_dir}")
    return 0


# ------------------------------------------------------------------- parser
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python3 -m bench", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    m = sub.add_parser("models", help="download and verify the MediaPipe models")
    m.add_argument("--pose", choices=("lite", "full", "heavy", "all"), default="full")
    m.add_argument("--model-dir", help="models directory (default ~/.cache/gesture-cine-control/mediapipe or $BENCH_MODEL_DIR)")
    m.add_argument("--force", action="store_true", help="download again")
    m.add_argument("--allow-unpinned", action="store_true", help="accept a file that does not match the pinned checksum")
    m.add_argument("--list", action="store_true", help="only show URLs and checksums")
    m.set_defaults(func=cmd_models)

    e = sub.add_parser("extract", help="video → landmarks JSONL")
    e.add_argument("video", help="path to a LOCAL video (does not go into the repository)")
    e.add_argument("--out", help="JSONL file (default <name>.landmarks.jsonl in the current directory)")
    e.add_argument("--csv", help="additionally a long-format CSV")
    e.add_argument("--step", type=int, default=1, help="every Nth frame (1 — all)")
    e.add_argument("--max-side", type=int, default=1920, help="longer side of the frame before detection; 0 — original size")
    e.add_argument("--start", type=float, default=0.0, help="start at this second")
    e.add_argument("--end", type=float, help="finish at this second")
    e.add_argument("--pose", choices=("lite", "full", "heavy", "none"), default="full", help="pose model")
    e.add_argument("--num-hands", type=int, default=2)
    e.add_argument("--mode", choices=("video", "image"), default="video", help="VIDEO — with tracking between frames")
    e.add_argument("--hand-crop", action="store_true", help="look for hands in a crop around the person (from pose) at the original resolution")
    e.add_argument("--crop-margin", type=float, default=0.35)
    e.add_argument("--crop-max-side", type=int, default=1280)
    e.add_argument("--world", action="store_true", help="also write the metric world-landmarks")
    e.add_argument("--min-hand-detection", type=float, default=0.5)
    e.add_argument("--min-hand-presence", type=float, default=0.5)
    e.add_argument("--min-tracking", type=float, default=0.5)
    e.add_argument("--min-pose-detection", type=float, default=0.5)
    e.add_argument("--min-pose-presence", type=float, default=0.5)
    e.add_argument("--hfov", type=float, help="camera HFOV, ° (written to the header)")
    e.add_argument("--focal-px", type=float, help="camera focal length in pixels")
    e.add_argument("--no-neo2-assumption", action="store_true", help="do not apply the Neo 2 focal length assumption (.3.2.15)")
    e.add_argument("--model-dir")
    e.add_argument("--progress-every", type=int, default=30)
    e.set_defaults(func=cmd_extract)

    r = sub.add_parser("replay", help="landmarks → log of decisions and features")
    r.add_argument("landmarks")
    r.add_argument("--labels", help="labels file (default <clip>.labels.txt next to it)")
    r.add_argument("--telemetry", help="telemetry CSV (by default looked up in --data-dir by the clip id)")
    r.add_argument("--out", help="JSONL log (default <clip>.replay.jsonl)")
    r.add_argument("--csv", help="flat CSV of the log")
    r.add_argument("--report", help="markdown report")
    r.add_argument("--plot", help="feature plot PNG")
    r.add_argument("--labels-template", help="write a draft of labels from the processor events")
    add_replay_options(r)
    r.set_defaults(func=cmd_replay)

    t = sub.add_parser("metrics", help="summary report over several clips")
    t.add_argument("--clip", action="append", help="landmarks JSONL (repeatable)")
    t.add_argument("--labels", action="append", help="labels for the corresponding --clip (in order)")
    t.add_argument("--telemetry", action="append", help="telemetry for the corresponding --clip (in order)")
    t.add_argument("--dataset", help="manifest JSON: [{\"landmarks\":…, \"labels\":…, \"telemetry\":…}]")
    t.add_argument("--out-dir", default="bench_out")
    t.add_argument("--report", default="report.md")
    t.add_argument("--plots", action="store_true", help="feature plots per clip and precision/recall")
    add_replay_options(t)
    t.set_defaults(func=cmd_metrics)

    u = sub.add_parser("tune", help="grid search over thresholds")
    u.add_argument("--grid", required=True, help="grid JSON: {\"detector\": {...}, \"sine\": {...}}")
    u.add_argument("--clip", action="append")
    u.add_argument("--labels", action="append")
    u.add_argument("--telemetry", action="append")
    u.add_argument("--dataset")
    u.add_argument("--eval-engine", choices=("raw", "processor"), default="raw", help="what to evaluate on")
    u.add_argument("--strategy", choices=("grid", "coordinate"), default="grid")
    u.add_argument("--max-combos", type=int, default=500)
    u.add_argument("--seed", type=int, default=0)
    u.add_argument("--rounds", type=int, default=2, help="coordinate descent rounds")
    u.add_argument("--top", type=int, default=10)
    u.add_argument("--report", help="markdown with the proposed constants")
    u.add_argument("--out", help="all candidates as JSON")
    add_replay_options(u)
    u.set_defaults(func=cmd_tune)

    d = sub.add_parser("demo", help="synthetic clip through the whole pipeline")
    d.add_argument("--out-dir", default="bench_out/demo")
    d.add_argument("--no-plots", action="store_true")
    d.set_defaults(func=cmd_demo)
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return int(args.func(args))
    except (LabelError, OverrideError, ModelError, FileNotFoundError) as exc:
        log(f"error: {exc}")
        return 2
    except ImportError as exc:
        log(f"import error: {exc}")
        return 3


if __name__ == "__main__":
    sys.exit(main())
