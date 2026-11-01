"""Metrics against labels: precision / recall / latency per gesture, false landings, a markdown report.

An event is the moment of firing (``bench.replay.Event``). A label interval is "counted" (recall) if
inside it (with tolerances ``tol_before`` before the start and ``tol_after`` after the end) there is at least one event
of the same gesture. The first such event is a TP, the rest inside the same interval are "duplicates" (counted
separately, not included in precision). An event outside all intervals of its gesture is an FP; for it
we record which OTHER gesture's interval it fell into (confusion matrix) or "background".

Latency = time of the first TP minus the interval start (how much time passed from the start of the gesture to the decision);
``latency_to_end`` = minus the interval end (negative — fired before the gesture was completed).

Landing is a special case: a false landing is more dangerous than a miss, so ``landing_fp`` (FPs of the gestures from
``LANDING_GESTURES``) is reported separately and comes first in the ``bench.tune`` objective function.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from bench.labels import GESTURES, Interval
from bench.replay import Event

LANDING_GESTURES = ("SINE_LAND",)
HAND_GESTURES = ("COMMAND_MODE", "DRONY", "ROCKET", "ORBIT", "FOLLOW")
IGNORED_EVENT_GESTURES = ("TRACKING",)   # legacy target-tracking intent — not a gesture
# Metrics "engine" → which replay events it combines and which gestures it can output at all
ENGINE_GROUPS: Dict[str, Tuple[str, ...]] = {
    "raw": ("detector", "sine"),          # hand detector + SineControl without the FSM — raw decisions
    "detector": ("detector",),
    "sine": ("sine",),
    "processor": ("processor",),          # the production VisionProcessor FSM
}
ENGINE_SCOPE: Dict[str, Optional[Tuple[str, ...]]] = {
    "raw": None, "processor": None, "detector": HAND_GESTURES, "sine": LANDING_GESTURES,
}
DEFAULT_REPORT_ENGINES = ("raw", "processor")


@dataclass
class GestureMetrics:
    gesture: str
    n_intervals: int = 0
    n_recalled: int = 0
    tp: int = 0
    fp: int = 0
    duplicates: int = 0
    latencies: List[float] = field(default_factory=list)          # t_first_TP − interval start
    latencies_to_end: List[float] = field(default_factory=list)   # t_first_TP − interval end
    missed: List[Interval] = field(default_factory=list)
    fp_events: List[Event] = field(default_factory=list)
    tp_events: List[Event] = field(default_factory=list)

    @property
    def recall(self) -> Optional[float]:
        return None if self.n_intervals == 0 else self.n_recalled / self.n_intervals

    @property
    def precision(self) -> Optional[float]:
        denom = self.tp + self.fp
        return None if denom == 0 else self.tp / denom

    def latency_stats(self) -> Dict[str, Optional[float]]:
        return _stats(self.latencies)

    def merge(self, other: "GestureMetrics") -> "GestureMetrics":
        return GestureMetrics(self.gesture, self.n_intervals + other.n_intervals, self.n_recalled + other.n_recalled,
                              self.tp + other.tp, self.fp + other.fp, self.duplicates + other.duplicates,
                              self.latencies + other.latencies, self.latencies_to_end + other.latencies_to_end,
                              self.missed + other.missed, self.fp_events + other.fp_events,
                              self.tp_events + other.tp_events)

    def as_dict(self) -> Dict[str, Any]:
        return {"gesture": self.gesture, "intervals": self.n_intervals, "recalled": self.n_recalled, "tp": self.tp,
                "fp": self.fp, "duplicates": self.duplicates, "recall": _r(self.recall), "precision": _r(self.precision),
                "latency": {k: _r(v) for k, v in self.latency_stats().items()},
                "missed": [[i.gesture, i.start_s, i.end_s] for i in self.missed],
                "fp_events": [[e.engine, e.gesture, round(e.t_s, 3)] for e in self.fp_events]}


def _stats(values: Sequence[float]) -> Dict[str, Optional[float]]:
    if not values:
        return {"n": 0, "median": None, "mean": None, "p90": None, "max": None}
    v = sorted(values)
    n = len(v)
    return {"n": n, "median": v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2]),
            "mean": sum(v) / n, "p90": v[min(n - 1, int(math.ceil(0.9 * n)) - 1)], "max": v[-1]}


def _r(v: Optional[float], nd: int = 3) -> Optional[float]:
    return None if v is None else round(float(v), nd)


@dataclass
class ClipMetrics:
    engine: str
    per_gesture: Dict[str, GestureMetrics] = field(default_factory=dict)
    confusion: Dict[Tuple[str, str], int] = field(default_factory=dict)   # (event gesture, label gesture | 'background') → n
    n_events: int = 0
    duration_s: float = 0.0
    clips: List[str] = field(default_factory=list)

    @property
    def landing_fp(self) -> int:
        return sum(self.per_gesture[g].fp for g in LANDING_GESTURES if g in self.per_gesture)

    @property
    def total_fp(self) -> int:
        return sum(m.fp for m in self.per_gesture.values())

    @property
    def total_intervals(self) -> int:
        return sum(m.n_intervals for m in self.per_gesture.values())

    @property
    def total_recalled(self) -> int:
        return sum(m.n_recalled for m in self.per_gesture.values())

    @property
    def micro_recall(self) -> Optional[float]:
        return None if self.total_intervals == 0 else self.total_recalled / self.total_intervals

    @property
    def macro_recall(self) -> Optional[float]:
        vals = [m.recall for m in self.per_gesture.values() if m.recall is not None]
        return None if not vals else sum(vals) / len(vals)

    @property
    def fp_per_minute(self) -> Optional[float]:
        return None if self.duration_s <= 0 else self.total_fp / (self.duration_s / 60.0)

    def latency_median(self) -> Optional[float]:
        lat = [v for m in self.per_gesture.values() for v in m.latencies]
        return _stats(lat)["median"] if lat else None

    def merge(self, other: "ClipMetrics") -> "ClipMetrics":
        out = ClipMetrics(self.engine, dict(self.per_gesture), dict(self.confusion), self.n_events + other.n_events,
                          self.duration_s + other.duration_s, self.clips + other.clips)
        for g, m in other.per_gesture.items():
            out.per_gesture[g] = out.per_gesture[g].merge(m) if g in out.per_gesture else m
        for k, v in other.confusion.items():
            out.confusion[k] = out.confusion.get(k, 0) + v
        return out

    def as_dict(self) -> Dict[str, Any]:
        return {"engine": self.engine, "clips": self.clips, "duration_s": round(self.duration_s, 2),
                "events": self.n_events, "landing_fp": self.landing_fp, "total_fp": self.total_fp,
                "micro_recall": _r(self.micro_recall), "macro_recall": _r(self.macro_recall),
                "fp_per_minute": _r(self.fp_per_minute), "latency_median_s": _r(self.latency_median()),
                "per_gesture": {g: m.as_dict() for g, m in sorted(self.per_gesture.items())},
                "confusion": [[a, b, n] for (a, b), n in sorted(self.confusion.items())]}


def evaluate(events: Sequence[Event], intervals: Sequence[Interval], engine: str = "detector",
             tol_before: float = 0.0, tol_after: float = 1.0, duration_s: float = 0.0,
             clip_name: str = "", gestures: Optional[Iterable[str]] = None) -> ClipMetrics:
    """Matches the engine events (``raw`` | ``detector`` | ``sine`` | ``processor``) against the labels.

    For ``detector`` only hand gestures are evaluated, for ``sine`` only landing (the other intervals
    are unavailable to these engines and do not count toward recall)."""
    sources = ENGINE_GROUPS.get(engine, (engine,))
    scope = ENGINE_SCOPE.get(engine)
    events = [e for e in events if e.engine in sources and e.gesture not in IGNORED_EVENT_GESTURES]
    if scope is not None:
        intervals = [i for i in intervals if i.gesture in scope]
    names = set(gestures or ()) | {i.gesture for i in intervals} | {e.gesture for e in events}
    result = ClipMetrics(engine=engine, n_events=len(events), duration_s=duration_s,
                         clips=[clip_name] if clip_name else [])
    by_gesture = {g: sorted((i for i in intervals if i.gesture == g), key=lambda i: i.start_s) for g in names}
    for g in sorted(names):
        gm = GestureMetrics(g, n_intervals=len(by_gesture[g]))
        matched_first: Dict[int, Event] = {}
        for e in sorted((e for e in events if e.gesture == g), key=lambda e: e.t_s):
            hit = None
            for k, iv in enumerate(by_gesture[g]):
                if iv.contains(e.t_s, tol_before, tol_after):
                    hit = k
                    break
            if hit is None:
                gm.fp += 1
                gm.fp_events.append(e)
                other = next((iv.gesture for iv in intervals if iv.gesture != g and iv.contains(e.t_s, tol_before, tol_after)), "background")
                result.confusion[(g, other)] = result.confusion.get((g, other), 0) + 1
            elif hit in matched_first:
                gm.duplicates += 1
            else:
                matched_first[hit] = e
                gm.tp += 1
                gm.tp_events.append(e)
        gm.n_recalled = len(matched_first)
        for k, iv in enumerate(by_gesture[g]):
            if k in matched_first:
                gm.latencies.append(matched_first[k].t_s - iv.start_s)
                gm.latencies_to_end.append(matched_first[k].t_s - iv.end_s)
            else:
                gm.missed.append(iv)
        result.per_gesture[g] = gm
    return result


def aggregate(parts: Sequence[ClipMetrics]) -> ClipMetrics:
    if not parts:
        return ClipMetrics(engine="")
    out = parts[0]
    for p in parts[1:]:
        out = out.merge(p)
    return out


# ------------------------------------------------------------------ report
def _fmt(v: Optional[float], nd: int = 2, suffix: str = "") -> str:
    return "—" if v is None else f"{v:.{nd}f}{suffix}"


def gesture_table(cm: ClipMetrics) -> str:
    lines = ["| Gesture | Intervals | Found | Recall | TP | FP | Duplicates | Precision | Latency median, s | Latency max, s |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for g in sorted(cm.per_gesture, key=lambda x: (x not in GESTURES, x)):
        m = cm.per_gesture[g]
        st = m.latency_stats()
        lines.append(f"| {g} | {m.n_intervals} | {m.n_recalled} | {_fmt(m.recall)} | {m.tp} | {m.fp} | {m.duplicates} | "
                     f"{_fmt(m.precision)} | {_fmt(st['median'])} | {_fmt(st['max'])} |")
    return "\n".join(lines)


def confusion_table(cm: ClipMetrics) -> str:
    if not cm.confusion:
        return "_No false positives._"
    lines = ["| Gesture fired | During label | Count |", "|---|---|---|"]
    for (a, b), n in sorted(cm.confusion.items(), key=lambda kv: -kv[1]):
        lines.append(f"| {a} | {b} | {n} |")
    return "\n".join(lines)


def fp_list(cm: ClipMetrics, rows_by_clip: Optional[Dict[str, List[Dict[str, Any]]]] = None, limit: int = 50) -> str:
    """List of false positives with time (and telemetry, if available) — to locate them in the video."""
    items: List[str] = []
    for g, m in sorted(cm.per_gesture.items()):
        for e in m.fp_events:
            ctx = ""
            clip = e.details.get("_clip") if isinstance(e.details, dict) else None
            if rows_by_clip and clip in rows_by_clip:
                row = next((r for r in rows_by_clip[clip] if r.get("frame") == e.frame), None)
                if row:
                    bits = [f"{k[5:]}={row[k]}" for k in ("tele_height_above_takeoff_m", "tele_speed_ms", "tele_camatt_pitch_deg")
                            if row.get(k) is not None]
                    ctx = f" ({', '.join(bits)})" if bits else ""
            where = f"{clip}: " if clip else ""
            items.append(f"- **{g}** {where}t = {e.t_s:.2f} s (frame {e.frame}){ctx}")
    if not items:
        return "_none_"
    extra = f"\n- … {len(items) - limit} more" if len(items) > limit else ""
    return "\n".join(items[:limit]) + extra


def missed_list(cm: ClipMetrics, limit: int = 50) -> str:
    items = [f"- **{g}** {iv.start_s:.2f}–{iv.end_s:.2f} s" + (f" ({iv.note})" if iv.note else "")
             for g, m in sorted(cm.per_gesture.items()) for iv in m.missed]
    if not items:
        return "_none_"
    extra = f"\n- … {len(items) - limit} more" if len(items) > limit else ""
    return "\n".join(items[:limit]) + extra


def report_markdown(results: Sequence[Tuple[str, ClipMetrics]], title: str = "Gesture bench report",
                    notes: Optional[Sequence[str]] = None, config: Optional[Dict[str, Any]] = None,
                    rows_by_clip: Optional[Dict[str, List[Dict[str, Any]]]] = None) -> str:
    """results — [(label, metrics)], e.g. per engine: detector / sine / processor (aggregated over clips)."""
    out: List[str] = [f"# {title}", ""]
    if notes:
        out += [f"- {n}" for n in notes] + [""]
    for label, cm in results:
        out += [f"## {label}", ""]
        out += [f"- Clips: {len(cm.clips)}; duration {cm.duration_s:.1f} s; events {cm.n_events}",
                f"- **False landings (SINE_LAND outside labels): {cm.landing_fp}**",
                f"- Total false: {cm.total_fp} ({_fmt(cm.fp_per_minute)} per minute); "
                f"recall micro {_fmt(cm.micro_recall)} / macro {_fmt(cm.macro_recall)}; "
                f"median latency {_fmt(cm.latency_median())} s", ""]
        out += [gesture_table(cm), "", "**Confusion (false positives by label time):**", "",
                confusion_table(cm), "", "**False positives:**", "", fp_list(cm, rows_by_clip), "",
                "**Missed intervals:**", "", missed_list(cm), ""]
    if config:
        out += ["## Run parameters", "", "```json", _json(config), "```", ""]
    return "\n".join(out)


def _json(obj: Any) -> str:
    import json
    return json.dumps(obj, ensure_ascii=False, indent=2, default=str)
