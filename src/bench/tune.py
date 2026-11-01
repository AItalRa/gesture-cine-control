"""Grid search over thresholds on labeled data. The ``vision_engine`` code is NOT changed — the bench only
prints the proposed constants ("was → now").

The grid is JSON::

    {"detector": {"ORBIT_MAX_ROUNDNESS": [0.35, 0.45, 0.55], "DRONY_MIN_PATH_RATIO": [1.0, 1.5, 2.0]},
     "sine": {"arm_forward_min_reach": [0.7, 0.8, 0.9]}}

Names: ``GestureDetector`` class constants (upper case) and ``SineControlConfig`` fields.

Objective function (lexicographic, smaller is better)::

    (false landings, −recall (macro over labeled gestures), all false positives, median latency, number of changed constants)

i.e. first "false landing firings ≈ 0", then maximum recall, then fewer other false positives,
then faster. Strategies: ``grid`` — full enumeration (limited by ``max_combos``, random sampling
with a seed), ``coordinate`` — one parameter at a time from the current best, several rounds (fast with
a large grid). Evaluation is on the ``raw`` engine (detector + SineControl without the FSM) or on ``processor``.
"""
from __future__ import annotations

import itertools
import json
import random
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from vision_engine.gesture_detector import GestureDetector
from vision_engine.sine_control import SineControlConfig

from bench.labels import Interval
from bench.landmarks import ClipHeader, FrameRecord
from bench.metrics import ClipMetrics, aggregate, evaluate
from bench.replay import OverrideError, ReplayConfig, Replayer, detector_param_names, sine_param_names
from bench.telemetry import Telemetry

Objective = Tuple[float, float, float, float, float]  # + number of changed constants (on a tie — fewer edits)


@dataclass
class DatasetClip:
    name: str
    header: ClipHeader
    frames: List[FrameRecord]
    intervals: List[Interval]
    telemetry: Optional[Telemetry] = None

    @property
    def duration_s(self) -> float:
        d = self.header.source.get("duration_s")
        if d:
            return float(d)
        return float(self.frames[-1].t_s - self.frames[0].t_s) if len(self.frames) > 1 else 0.0


@dataclass
class Grid:
    detector: Dict[str, List[Any]] = field(default_factory=dict)
    sine: Dict[str, List[Any]] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Grid":
        g = cls(detector={k: list(v) for k, v in (d.get("detector") or {}).items()},
                sine={k: list(v) for k, v in (d.get("sine") or {}).items()})
        g.validate()
        return g

    @classmethod
    def load(cls, path: str) -> "Grid":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def validate(self) -> None:
        bad = [k for k in self.detector if k not in detector_param_names()]
        if bad:
            raise OverrideError(f"grid: unknown GestureDetector constants: {bad}")
        bad = [k for k in self.sine if k not in sine_param_names()]
        if bad:
            raise OverrideError(f"grid: unknown SineControlConfig parameters: {bad}")
        for k, v in list(self.detector.items()) + list(self.sine.items()):
            if not v:
                raise OverrideError(f"grid: empty list of values for {k}")

    @property
    def size(self) -> int:
        n = 1
        for v in list(self.detector.values()) + list(self.sine.values()):
            n *= len(v)
        return n

    def axes(self) -> List[Tuple[str, str, List[Any]]]:
        return [("detector", k, v) for k, v in self.detector.items()] + [("sine", k, v) for k, v in self.sine.items()]


def defaults() -> Tuple[Dict[str, Any], Dict[str, Any]]:
    det = {k: getattr(GestureDetector, k) for k in detector_param_names()}
    cfg = SineControlConfig()
    sine = {k: getattr(cfg, k) for k in sine_param_names()}
    return det, sine


def objective(cm: ClipMetrics, n_changed: int = 0) -> Objective:
    recall = cm.macro_recall
    lat = cm.latency_median()
    return (float(cm.landing_fp), -(recall if recall is not None else 0.0), float(cm.total_fp),
            float(lat) if lat is not None else float("inf"), float(n_changed))


def count_changed(det: Dict[str, Any], sine: Dict[str, Any]) -> int:
    det_def, sine_def = defaults()
    return sum(1 for k, v in det.items() if det_def.get(k) != v) + sum(1 for k, v in sine.items() if sine_def.get(k) != v)


@dataclass
class Candidate:
    detector: Dict[str, Any]
    sine: Dict[str, Any]
    objective: Objective
    metrics: ClipMetrics
    seconds: float = 0.0

    def key(self) -> str:
        return json.dumps({"detector": self.detector, "sine": self.sine}, sort_keys=True, default=str)

    def as_dict(self) -> Dict[str, Any]:
        return {"detector": self.detector, "sine": self.sine,
                "objective": {"landing_fp": self.objective[0], "macro_recall": -self.objective[1],
                              "total_fp": self.objective[2], "latency_median_s": self.objective[3],
                              "n_changed": int(self.objective[4])},
                "summary": {"landing_fp": self.metrics.landing_fp, "total_fp": self.metrics.total_fp,
                            "micro_recall": self.metrics.micro_recall, "macro_recall": self.metrics.macro_recall,
                            "fp_per_minute": self.metrics.fp_per_minute},
                "per_gesture": {g: {"recall": m.recall, "fp": m.fp, "intervals": m.n_intervals}
                                for g, m in sorted(self.metrics.per_gesture.items())},
                "seconds": round(self.seconds, 2)}


class Tuner:
    def __init__(self, dataset: Sequence[DatasetClip], base: Optional[ReplayConfig] = None, engine: str = "raw",
                 tol_before: float = 0.0, tol_after: float = 1.0, log: Optional[Callable[[str], None]] = None):
        if not dataset:
            raise ValueError("empty dataset")
        self.dataset = list(dataset)
        self.base = base or ReplayConfig()
        self.engine = engine
        self.tol_before, self.tol_after = tol_before, tol_after
        self.log = log or (lambda s: None)
        self._cache: Dict[str, Candidate] = {}
        self.evaluations = 0

    def evaluate(self, det: Dict[str, Any], sine: Dict[str, Any]) -> Candidate:
        key = json.dumps({"detector": det, "sine": sine}, sort_keys=True, default=str)
        if key in self._cache:
            return self._cache[key]
        t0 = time.time()
        engines = ("detector", "sine") if self.engine == "raw" else ("processor",)
        cfg = ReplayConfig(engines=engines, side_source=self.base.side_source,
                           detector_overrides={**self.base.detector_overrides, **det},
                           sine_overrides={**self.base.sine_overrides, **sine}, camera=self.base.camera,
                           fps=self.base.fps, fps_scale=self.base.fps_scale, aspect_correct=self.base.aspect_correct,
                           min_hand_score=self.base.min_hand_score, merge_gap_s=self.base.merge_gap_s)
        parts = []
        for clip in self.dataset:
            res = Replayer(cfg).run(clip.header, clip.frames, clip.telemetry, keep_rows=False)
            parts.append(evaluate(res.events, clip.intervals, engine=self.engine, tol_before=self.tol_before,
                                  tol_after=self.tol_after, duration_s=clip.duration_s, clip_name=clip.name))
        cm = aggregate(parts)
        cand = Candidate(dict(det), dict(sine), objective(cm, count_changed(det, sine)), cm, time.time() - t0)
        self._cache[key] = cand
        self.evaluations += 1
        return cand

    # ------------------------------------------------------------ strategies
    def grid(self, grid: Grid, max_combos: int = 500, seed: int = 0) -> List[Candidate]:
        axes = grid.axes()
        combos = list(itertools.product(*[v for _, _, v in axes])) if axes else [()]
        if len(combos) > max_combos:
            rng = random.Random(seed)
            combos = rng.sample(combos, max_combos)
            self.log(f"grid {grid.size} combinations → random sample {max_combos} (seed {seed})")
        results: List[Candidate] = []
        for i, combo in enumerate(combos, 1):
            det = {k: v for (kind, k, _), v in zip(axes, combo) if kind == "detector"}
            sine = {k: v for (kind, k, _), v in zip(axes, combo) if kind == "sine"}
            cand = self.evaluate(det, sine)
            results.append(cand)
            if i % 10 == 0 or i == len(combos):
                self.log(f"{i}/{len(combos)}: best so far {min(results, key=lambda c: c.objective).objective}")
        return sorted(results, key=lambda c: c.objective)

    def coordinate(self, grid: Grid, rounds: int = 2, start: Optional[Tuple[Dict[str, Any], Dict[str, Any]]] = None
                   ) -> List[Candidate]:
        """Coordinate descent: from the current constants (or ``start``), one parameter at a time."""
        det_def, sine_def = defaults()
        cur_det = {k: det_def[k] for k in grid.detector}
        cur_sine = {k: sine_def[k] for k in grid.sine}
        if start:
            cur_det.update({k: v for k, v in start[0].items() if k in grid.detector})
            cur_sine.update({k: v for k, v in start[1].items() if k in grid.sine})
        best = self.evaluate(cur_det, cur_sine)
        seen: List[Candidate] = [best]
        for r in range(rounds):
            improved = False
            for kind, name, values in grid.axes():
                for v in values:
                    det, sine = dict(best.detector), dict(best.sine)
                    (det if kind == "detector" else sine)[name] = v
                    cand = self.evaluate(det, sine)
                    seen.append(cand)
                    if cand.objective < best.objective:
                        best, improved = cand, True
                self.log(f"round {r + 1}: {kind}.{name} → best {best.objective}")
            if not improved:
                break
        uniq: Dict[str, Candidate] = {c.key(): c for c in seen}
        return sorted(uniq.values(), key=lambda c: c.objective)


# --------------------------------------------------------------------- output
def _fmt_obj(o: Objective) -> str:
    lat = "—" if o[3] == float("inf") else f"{o[3]:.2f}"
    return f"false landings {int(o[0])}, recall {-o[1]:.3f}, total false {int(o[2])}, latency {lat} s, changed constants {int(o[4])}"


def suggestions_markdown(results: Sequence[Candidate], grid: Grid, top: int = 10, engine: str = "raw",
                         dataset_names: Sequence[str] = ()) -> str:
    det_def, sine_def = defaults()
    out = ["# Threshold tuning (bench.tune)", "",
           f"- Evaluation engine: `{engine}`; clips: {len(dataset_names)} ({', '.join(dataset_names)})",
           f"- Grid: {grid.size} combinations; candidates evaluated: {len(results)}",
           "- Objective: false landings → 0, then maximum recall (macro), then fewer false positives, then latency",
           "- **The constants in the code were NOT changed.** Below is a proposal; the decision is up to the author.", ""]
    if not results:
        return "\n".join(out)
    best = results[0]
    base = next((c for c in results if all(c.detector.get(k) == det_def[k] for k in grid.detector)
                 and all(c.sine.get(k) == sine_def[k] for k in grid.sine)), None)
    out += ["## Best candidate", "", f"- {_fmt_obj(best.objective)}"]
    if base is not None:
        out += [f"- Current constants: {_fmt_obj(base.objective)}"]
    out += ["", "```python", "# GestureDetector (vision_engine/gesture_detector.py)"]
    for k in grid.detector:
        new, old = best.detector.get(k), det_def[k]
        mark = "" if new == old else f"   # was {old!r}"
        out.append(f"{k} = {new!r}{mark}")
    out += ["# SineControlConfig (vision_engine/sine_control.py)"]
    for k in grid.sine:
        new, old = best.sine.get(k), sine_def[k]
        mark = "" if new == old else f"   # was {old!r}"
        out.append(f"{k} = {new!r}{mark}")
    out += ["```", "", "### Recall / FP per gesture for the best", "", "| Gesture | Intervals | Recall | FP |", "|---|---|---|---|"]
    for g, m in sorted(best.metrics.per_gesture.items()):
        rec = "—" if m.recall is None else f"{m.recall:.2f}"
        out.append(f"| {g} | {m.n_intervals} | {rec} | {m.fp} |")
    out += ["", f"## Top {min(top, len(results))}", "",
            "| # | False landings | Recall macro | Total false | Latency, s | Parameters |", "|---|---|---|---|---|---|"]
    for i, c in enumerate(results[:top], 1):
        params = ", ".join(f"{k}={v!r}" for k, v in list(c.detector.items()) + list(c.sine.items()))
        lat = "—" if c.objective[3] == float("inf") else f"{c.objective[3]:.2f}"
        out.append(f"| {i} | {int(c.objective[0])} | {-c.objective[1]:.3f} | {int(c.objective[2])} | {lat} | {params} |")
    out += ["", "## How to read", "",
            "- Candidates with false landings > 0 rank below any with 0, regardless of recall.",
            "- If the best candidate matches the current constants, there is nothing to change; if recall grew thanks to a single",
            "  clip, check on others (overfitting to one clip).",
            "- Thresholds in frames (`*_FRAMES`, `*_frames`) are tied to fps: recompute them for a different frame rate.", ""]
    return "\n".join(out)


def results_json(results: Sequence[Candidate], grid: Grid, engine: str) -> Dict[str, Any]:
    return {"engine": engine, "grid": {"detector": grid.detector, "sine": grid.sine},
            "candidates": [c.as_dict() for c in results]}
