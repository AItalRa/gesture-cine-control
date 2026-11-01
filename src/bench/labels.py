"""Labeling of gesture intervals for real video — a simple text format.

File ``<clip>.labels.txt``, one line per interval (time in seconds from the start of the clip,
or ``mm:ss.s``)::

    # comments — after "#"
    ORBIT 12.3-15.1            # "ORBIT here from 12.3 to 15.1 s"
    ORBIT 12.3 15.1  slow circle
    DRONY 0:41.5-0:43.0
    SINE_LAND 1:02-1:08        # "land": sideways → arm forward → down
    negative                   # explicit mark "no commands in the clip" (may be omitted — empty labels = negative)

CSV ``gesture,start,end[,note]`` is accepted too. Gesture names: COMMAND_MODE, DRONY, ROCKET, ORBIT,
FOLLOW, SINE_LAND; Russian and short synonyms are in ``ALIASES`` (Russian words for command/fist, drony/plane, rocket, compass/circle,
follow, land/landing, plus English land).

What counts as the start and end of an interval: the start is the moment the gesture begins (fist raised / hand
started along its trajectory / person turned sideways), the end is when the gesture is complete (circle closed, arm reached
the top, arm lowered). The detector fires at the end or slightly later, so the metrics have a tolerance
``tol_after`` (1 s by default).
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Dict, Iterable, List

GESTURES = ("COMMAND_MODE", "DRONY", "ROCKET", "ORBIT", "FOLLOW", "SINE_LAND")
ALIASES: Dict[str, str] = {
    "COMMAND": "COMMAND_MODE", "CMD": "COMMAND_MODE", "FIST": "COMMAND_MODE",
    "DRONE": "DRONY", "DRONIE": "DRONY", "AIRPLANE": "DRONY",
    "RISE": "ROCKET",
    "CIRCLE": "ORBIT", "COMPASS": "ORBIT",
    "GRAB": "FOLLOW",
    "LAND": "SINE_LAND", "SINE": "SINE_LAND", "SINECONTROL": "SINE_LAND", "SIT_DOWN": "SINE_LAND",
    "SITDOWN": "SINE_LAND", "EXECUTE_SINE_LAND": "SINE_LAND",
}
NEGATIVE_MARKERS = ("NEGATIVE", "NONE", "NO")
_RANGE_RE = re.compile(r"^(?P<a>[\d:.,]+)\s*[-–—]\s*(?P<b>[\d:.,]+)$")


class LabelError(ValueError):
    pass


@dataclass
class Interval:
    gesture: str
    start_s: float
    end_s: float
    note: str = ""

    @property
    def duration(self) -> float:
        return self.end_s - self.start_s

    def contains(self, t: float, before: float = 0.0, after: float = 0.0) -> bool:
        return (self.start_s - before) <= t <= (self.end_s + after)


def normalize_gesture(name: str) -> str:
    key = name.strip().upper().replace("-", "_")
    if key in GESTURES:
        return key
    if key in ALIASES:
        return ALIASES[key]
    raise LabelError(f"unknown gesture {name!r}; allowed: {', '.join(GESTURES)} (and synonyms: "
                     f"{', '.join(sorted(ALIASES))})")


def parse_time(text: str) -> float:
    """``12.3`` | ``1:02.5`` | ``0:01:02.5`` → seconds."""
    t = text.strip().replace(",", ".")
    if not t:
        raise LabelError("empty time")
    parts = t.split(":")
    try:
        values = [float(p) for p in parts]
    except ValueError as exc:
        raise LabelError(f"not a time: {text!r}") from exc
    if len(values) > 3:
        raise LabelError(f"not a time: {text!r}")
    total = 0.0
    for v in values:
        total = total * 60.0 + v
    if total < 0:
        raise LabelError(f"negative time: {text!r}")
    return total


def parse_labels(text: str, source: str = "<labels>") -> List[Interval]:
    intervals: List[Interval] = []
    for line_no, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        note = raw.split("#", 1)[1].strip() if "#" in raw else ""
        if not line:
            continue
        if line.upper() in NEGATIVE_MARKERS:
            continue
        where = f"{source}:{line_no}"
        if "," in line:                       # CSV: gesture,start,end[,note]
            cells = [c.strip() for c in line.split(",")]
            if len(cells) < 3:
                raise LabelError(f"{where}: expected gesture,start,end[,note]")
            if cells[0].lower() == "gesture":  # CSV header
                continue
            g, a, b = cells[0], cells[1], cells[2]
            if len(cells) > 3 and not note:
                note = ",".join(cells[3:]).strip()
        else:
            tokens = line.split()
            if len(tokens) < 2:
                raise LabelError(f"{where}: expected \"GESTURE start-end\" or \"GESTURE start end\"")
            g = tokens[0]
            m = _RANGE_RE.match(tokens[1])
            if m:
                a, b = m.group("a"), m.group("b")
                rest = tokens[2:]
            elif len(tokens) >= 3:
                a, b = tokens[1], tokens[2]
                rest = tokens[3:]
            else:
                raise LabelError(f"{where}: could not parse interval {tokens[1]!r}")
            if rest and not note:
                note = " ".join(rest)
        try:
            gesture = normalize_gesture(g)
            start, end = parse_time(a), parse_time(b)
        except LabelError as exc:
            raise LabelError(f"{where}: {exc}") from exc
        if end < start:
            raise LabelError(f"{where}: end before start ({start} > {end})")
        intervals.append(Interval(gesture, start, end, note))
    intervals.sort(key=lambda i: (i.start_s, i.gesture))
    return intervals


def load_labels(path: str) -> List[Interval]:
    with open(path, "r", encoding="utf-8") as f:
        return parse_labels(f.read(), source=path)


def format_labels(intervals: Iterable[Interval]) -> str:
    lines = []
    for i in intervals:
        note = f"  # {i.note}" if i.note else ""
        lines.append(f"{i.gesture} {i.start_s:.3f}-{i.end_s:.3f}{note}")
    return "\n".join(lines) + ("\n" if lines else "")


def gestures_in(intervals: Iterable[Interval]) -> List[str]:
    return sorted({i.gesture for i in intervals})
