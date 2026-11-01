"""Feature plots over time (matplotlib, lazy import, Agg backend).

``plot_clip`` — several axes with a shared time axis: hand presence and size, palm center position,
accumulated ORBIT rotation and depth, SineControl predicates, FSM state; label intervals are gray
shading with a caption, events are vertical lines with a caption. A color is tied to an entity
(left hand, right hand, pose, detector, FSM), not to the series order; each axis has one scale.
``plot_metrics`` — precision / recall per gesture.
"""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

from bench.labels import Interval
from bench.replay import Event, ReplayResult

COLORS = {
    "left": "#2a78d6",      # left hand — blue
    "right": "#eb6834",     # right hand — orange
    "pose": "#1baf7a",      # pose / SineControl — aqua
    "detector": "#6250d6",  # detector features — purple
    "fsm": "#eda100",       # FSM state — yellow
    "event": "#e34948",     # events — red
    "label": "#8a8a85",     # label intervals — gray
    "text": "#0b0b0b",
    "muted": "#52514e",
}
FSM_STATES = ["IDLE", "PRE_COMMAND", "COMMAND_READY", "ACTIVE_GESTURE", "ACTIVE_MODE"]
SINE_STATES = ["IDLE", "SIDEWAYS", "ARM_FORWARD", "ARM_DOWN", "CONFIRMING", "COOLDOWN"]


def _plt():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise ImportError("bench.plots: matplotlib is required (pip install matplotlib); without it the report is built without plots") from exc
    return plt


def _series(rows: Sequence[Dict[str, Any]], key: str, default: Any = None) -> List[Any]:
    return [r.get(key, default) for r in rows]


def _nan_if_none(values: Sequence[Any]) -> List[float]:
    return [float("nan") if v is None or v is False else (1.0 if v is True else float(v)) for v in values]


def _style(ax, ylabel: str) -> None:
    ax.set_ylabel(ylabel, fontsize=9, color=COLORS["muted"])
    ax.grid(True, axis="y", color="#e3e2dc", linewidth=0.6)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.spines["left"].set_color("#c3c2b7")
    ax.spines["bottom"].set_color("#c3c2b7")
    ax.tick_params(labelsize=8, colors=COLORS["muted"])


def _shade_labels(ax, intervals: Sequence[Interval], with_text: bool) -> None:
    for iv in intervals:
        ax.axvspan(iv.start_s, iv.end_s, color=COLORS["label"], alpha=0.15, linewidth=0)
        if with_text:
            ax.text(iv.start_s, 0.98, iv.gesture, transform=ax.get_xaxis_transform(), fontsize=7,
                    color=COLORS["muted"], va="top", ha="left")


def _mark_events(ax, events: Sequence[Event], with_text: bool) -> None:
    for e in events:
        ax.axvline(e.t_s, color=COLORS["event"], linewidth=1.0, alpha=0.8)
        if with_text:
            ax.text(e.t_s, 0.02, f"{e.gesture}\n{e.engine[:4]}", transform=ax.get_xaxis_transform(), fontsize=6.5,
                    color=COLORS["event"], va="bottom", ha="left", rotation=90)


def plot_clip(result: ReplayResult, intervals: Sequence[Interval], out_png: str, title: Optional[str] = None,
              engines: Sequence[str] = ("detector", "sine", "processor"), dpi: int = 110) -> str:
    plt = _plt()
    rows = result.rows
    if not rows:
        raise ValueError("no log rows — nothing to draw")
    t = [float(r["t_s"]) for r in rows]
    events = [e for e in result.events if e.engine in engines]
    fig, axes = plt.subplots(6, 1, figsize=(14, 13), sharex=True, constrained_layout=True)
    fig.patch.set_facecolor("#fcfcfb")
    for ax in axes:
        ax.set_facecolor("#fcfcfb")

    # 1. hands: size (as a fraction of the frame width); pose — mean visibility
    ax = axes[0]
    ax.plot(t, _nan_if_none(_series(rows, "l_size")), color=COLORS["left"], linewidth=1.5, label="left hand: size")
    ax.plot(t, _nan_if_none(_series(rows, "r_size")), color=COLORS["right"], linewidth=1.5, label="right hand: size")
    ax.plot(t, _nan_if_none(_series(rows, "pose_vis_mean")), color=COLORS["pose"], linewidth=1.0, linestyle="--",
            label="pose: mean visibility")
    _style(ax, "hand size / visibility")
    ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=3)
    _shade_labels(ax, intervals, with_text=True)
    _mark_events(ax, events, with_text=True)
    ax.set_title(title or result.header.name, fontsize=11, color=COLORS["text"], loc="left")

    # 2. palm center: x (solid) and y (dashed), color by hand
    ax = axes[1]
    ax.plot(t, _nan_if_none(_series(rows, "l_palm_x")), color=COLORS["left"], linewidth=1.5, label="left x")
    ax.plot(t, _nan_if_none(_series(rows, "l_palm_y")), color=COLORS["left"], linewidth=1.2, linestyle="--", label="left y")
    ax.plot(t, _nan_if_none(_series(rows, "r_palm_x")), color=COLORS["right"], linewidth=1.5, label="right x")
    ax.plot(t, _nan_if_none(_series(rows, "r_palm_y")), color=COLORS["right"], linewidth=1.2, linestyle="--", label="right y")
    ax.invert_yaxis()
    _style(ax, "palm center (fractions of the frame)")
    ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=4)
    _shade_labels(ax, intervals, False)
    _mark_events(ax, events, False)

    # 3. detector features: ORBIT rotation (turns), depth (hand sizes), DRONY path, ROCKET lift
    ax = axes[2]
    ax.plot(t, _nan_if_none(_series(rows, "orbit_rotation_image_turns")), color=COLORS["detector"], linewidth=1.5, label="ORBIT: in-image-plane rotation, turns")
    ax.plot(t, _nan_if_none(_series(rows, "orbit_depth_range_hand")), color=COLORS["detector"], linewidth=1.2, linestyle="--",
            label="ORBIT: depth swing, hand sizes")
    ax.plot(t, _nan_if_none(_series(rows, "drony_disp_hand")), color=COLORS["detector"], linewidth=1.2, linestyle=":",
            label="DRONY: displacement, hand sizes")
    ax.plot(t, _nan_if_none([None if v is None else v * 10 for v in _series(rows, "rocket_rise")]), color=COLORS["detector"],
            linewidth=1.0, linestyle="-.", label="ROCKET: lift ×10, fractions of the frame")
    _style(ax, "detector features")
    ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=4)
    _shade_labels(ax, intervals, False)
    _mark_events(ax, events, False)

    # 4. SineControl: pose features (arm reach, lowering), silhouette width
    ax = axes[3]
    ax.plot(t, _nan_if_none(_series(rows, "sine_width_ratio")), color=COLORS["pose"], linewidth=1.5, label="shoulder/hip width, torso")
    reach = [max(a or 0.0, b or 0.0) if (a is not None or b is not None) else None
             for a, b in zip(_series(rows, "sine_reach_l"), _series(rows, "sine_reach_r"))]
    ax.plot(t, _nan_if_none(reach), color=COLORS["pose"], linewidth=1.2, linestyle="--", label="wrist reach (max), torso")
    knee = [None if v is None else v / 180.0 for v in _series(rows, "sine_knee_deg")]
    ax.plot(t, _nan_if_none(knee), color=COLORS["pose"], linewidth=1.0, linestyle=":", label="knee angle / 180°")
    _style(ax, "SineControl: features")
    ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=3)
    _shade_labels(ax, intervals, False)
    _mark_events(ax, events, False)

    # 5. SineControl state (raw state machine) — steps
    ax = axes[4]
    st = _series(rows, "sine_state")
    ax.step(t, [SINE_STATES.index(s) if s in SINE_STATES else float("nan") for s in st], where="post",
            color=COLORS["pose"], linewidth=1.5, label="SineControl (no FSM)")
    st2 = _series(rows, "fsm_sine_state")
    if any(s is not None for s in st2):
        ax.step(t, [SINE_STATES.index(s) if s in SINE_STATES else float("nan") for s in st2], where="post",
                color=COLORS["fsm"], linewidth=1.0, linestyle="--", label="SineControl inside VisionProcessor")
        ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=2)
    ax.set_yticks(range(len(SINE_STATES)))
    ax.set_yticklabels(SINE_STATES, fontsize=7)
    _style(ax, "\"land\" state")
    _shade_labels(ax, intervals, False)
    _mark_events(ax, events, False)

    # 6. VisionProcessor FSM state
    ax = axes[5]
    fsm = _series(rows, "fsm_state")
    ax.step(t, [FSM_STATES.index(s) if s in FSM_STATES else float("nan") for s in fsm], where="post",
            color=COLORS["fsm"], linewidth=1.5)
    ax.set_yticks(range(len(FSM_STATES)))
    ax.set_yticklabels(FSM_STATES, fontsize=7)
    _style(ax, "FSM VisionProcessor")
    ax.set_xlabel("time, s", fontsize=9, color=COLORS["muted"])
    _shade_labels(ax, intervals, False)
    _mark_events(ax, events, False)

    fig.savefig(out_png, dpi=dpi)
    plt.close(fig)
    return out_png


def plot_metrics(per_gesture: Dict[str, Dict[str, Any]], out_png: str, title: str = "Precision / recall per gesture",
                 dpi: int = 110) -> str:
    """per_gesture — ``ClipMetrics.as_dict()['per_gesture']``."""
    plt = _plt()
    names = sorted(per_gesture)
    prec = [per_gesture[g].get("precision") for g in names]
    rec = [per_gesture[g].get("recall") for g in names]
    fig, ax = plt.subplots(figsize=(max(6, 1.3 * len(names) + 2), 3.6), constrained_layout=True)
    fig.patch.set_facecolor("#fcfcfb")
    ax.set_facecolor("#fcfcfb")
    width = 0.38
    xs = list(range(len(names)))
    bars_p = ax.bar([x - width / 2 for x in xs], [0 if v is None else v for v in prec], width=width - 0.02,
                    color="#2a78d6", label="precision", linewidth=0)
    bars_r = ax.bar([x + width / 2 for x in xs], [0 if v is None else v for v in rec], width=width - 0.02,
                    color="#eb6834", label="recall", linewidth=0)
    for bars, vals in ((bars_p, prec), (bars_r, rec)):
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, (b.get_height() if v is not None else 0) + 0.02,
                    "—" if v is None else f"{v:.2f}", ha="center", va="bottom", fontsize=7, color=COLORS["text"])
    ax.set_xticks(xs)
    ax.set_xticklabels(names, fontsize=8)
    ax.set_ylim(0, 1.12)
    _style(ax, "fraction")
    ax.set_title(title, fontsize=11, color=COLORS["text"], loc="left")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), fontsize=8, frameon=False, ncol=2)
    fig.savefig(out_png, dpi=dpi)
    plt.close(fig)
    return out_png
