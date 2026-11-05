#!/usr/bin/env python3
"""Live gesture demo from a webcam, without a drone.

    cd src && PYTHONPATH=. python3 demo_webcam.py                 # camera 0
    cd src && PYTHONPATH=. python3 demo_webcam.py --camera 1 --mirror
    cd src && PYTHONPATH=. python3 demo_webcam.py --video clip.mp4
    cd src && PYTHONPATH=. python3 demo_webcam.py --landmarks clip.landmarks.jsonl   # without a camera and MediaPipe

Pipeline: frame -> MediaPipe Hands + Pose (``bench.extract``, models are downloaded on first run) ->
``VisionProcessor`` (gesture detector + COMMAND FSM) -> ``LandConfirmation`` (landing with confirmation, as in
``simulator/mobile_node.py``) -> a window with hand/pose landmarks, the FSM state, the last gesture and the command
the drone would receive. There is no connection to a drone: commands are only printed.

The camera-free logic (``make_inputs`` -> ``GestureDemo.step`` -> ``overlay_lines``) does not import cv2/mediapipe
and is covered by ``tests/test_demo_webcam.py`` on synthetic landmarks. What is known and not verified:

* The hand side (the PERSON's left/right hand) is taken from the pose by default (``--side-source pose``, as in
  the bench); without a pose the MediaPipe label is used as is (verified on a drone camera facing the person:
  the label matched the pose side in 93 % of hands; ``--side-source label-swapped`` exists for mirrored
  cameras). ``--mirror`` mirrors ONLY the picture in the window, detection runs on the raw frame.
* Time for the 3-second COMMAND hold comes from the frame time (``bench.replay.FrameClock``), so
  ``--video`` runs at the clip's pace, not at the processing pace.
* Detector windows are set in frames for 30 fps; at a lower camera fps they stretch in time.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np

from bench.landmarks import FrameRecord, HandObs, PoseObs
from bench.replay import SIDE_SOURCES, FrameClock, ReplayConfig, frame_inputs, patched_clock
from vision_engine.gesture_detector import Gesture
from vision_engine.land_confirm import (CANCEL_HAND_GESTURE, CANCEL_LEFT_FIST_WITHDRAWN, EVENT_CANCELLED,
                                        EVENT_CONFIRMED, EVENT_PENDING, LandConfirmation, land_command)
from vision_engine.mediapipe_engine import LandmarkData
from vision_engine.processor import VisionProcessor

# What the drone would receive for an intent, as in simulator/mobile_node.py (a hand gesture starts an action,
# the "sit down" signal only starts waiting for confirmation; the landing itself is land_command()).
DRONE_COMMANDS: Dict[str, str] = {
    "COMMAND_MODE_ENTERED": "enter COMMAND mode (wait for a right-hand gesture)",
    "COMMAND_MODE_CANCELLED": "leave COMMAND mode (left fist withdrawn)",
    "EXECUTE_DRONY": "start DRONY: fly back and up",
    "EXECUTE_ROCKET": "start ROCKET: climb straight up",
    "EXECUTE_ORBIT": "start ORBIT: circle around the person",
    "EXECUTE_FOLLOW": "start FOLLOW: follow the person",
    "EXECUTE_SINE_LAND": "hover, LAND_PENDING: hold the pose 3 s to confirm, left fist cancels",
}
HAND_INTENTS = ("COMMAND_MODE_ENTERED", "EXECUTE_DRONY", "EXECUTE_ROCKET", "EXECUTE_ORBIT", "EXECUTE_FOLLOW")
EVENT_LOG_SIZE = 6


# ------------------------------------------------------------------ frame inputs
def make_inputs(hands: Sequence[HandObs], pose: Optional[PoseObs], side_source: str = "pose",
                frame: int = 0, t_s: float = 0.0
                ) -> Tuple[List[LandmarkData], Optional[np.ndarray], List[Dict[str, Any]]]:
    """MediaPipe observations -> ``VisionProcessor`` inputs (hands with the person's side, pose (33, 4), hand description).

    The same logic as in the offline bench (``bench.replay.frame_inputs``): the side comes from the nearest pose wrist,
    without a pose, from the MediaPipe label as is.
    """
    cfg = ReplayConfig(side_source=side_source, engines=("processor",))
    rec = FrameRecord(frame=frame, t_s=t_s, hands=list(hands), pose=pose)
    return frame_inputs(rec, cfg)


# ------------------------------------------------------------------ state
@dataclass
class DemoState:
    """Snapshot of one frame for the overlay (plain data, no cv2)."""
    t_s: float
    fsm_state: str
    fsm_timer: float
    sine_state: str
    land_state: str
    land_held_s: float
    land_confirm_s: float
    hands: List[Dict[str, Any]]                 # [{side, side_source, score, used}]
    pose_present: bool
    left_fist: bool
    left_fist_raised: Optional[bool]            # None means the pose was not verified
    last_gesture: Optional[Tuple[float, str]]   # (t_s of firing, detector gesture)
    last_command: Optional[Tuple[float, str]]   # (t_s, what the drone would receive)
    intent: Optional[str] = None                # the intent in exactly this frame
    events: List[str] = field(default_factory=list)


class GestureDemo:
    """Landmarks frame -> state: ``VisionProcessor`` + ``LandConfirmation`` (like ``MobileNode``, without flying)."""

    def __init__(self, side_source: str = "pose"):
        if side_source not in SIDE_SOURCES:
            raise ValueError(f"side_source: expected one of {SIDE_SOURCES}")
        self.side_source = side_source
        self.processor = VisionProcessor()
        self.land = LandConfirmation()
        self.clock = FrameClock()
        self.events: Deque[str] = deque(maxlen=EVENT_LOG_SIZE)
        self.last_gesture: Optional[Tuple[float, str]] = None
        self.last_command: Optional[Tuple[float, str]] = None
        self._prev_t: Optional[float] = None
        self._prev_gesture_info: Optional[Dict[str, Any]] = None
        self._land_fist_seen = False

    def reset(self) -> None:
        self.processor.reset()
        self.land.reset()
        self.events.clear()
        self.last_gesture = None
        self.last_command = None
        self._prev_t = None
        self._prev_gesture_info = None
        self._land_fist_seen = False

    # ------------------------------------------------------------ internals
    def _log(self, t_s: float, text: str) -> None:
        self.events.append(f"{t_s:7.2f}s  {text}")

    def _command(self, t_s: float, text: str) -> None:
        self.last_command = (t_s, text)
        self._log(t_s, "DRONE <- " + text)

    def _cancel_reason(self, intent: str) -> Optional[str]:
        """Like ``MobileNode._cancel_reason``: a withdrawn left fist (author's decision) or a hand gesture (safeguard)."""
        if self.processor.last_left_fist:
            self._land_fist_seen = True
            return None
        if self._land_fist_seen:
            return CANCEL_LEFT_FIST_WITHDRAWN
        return CANCEL_HAND_GESTURE if intent in HAND_INTENTS else None

    def _note_gesture(self, t_s: float) -> None:
        det = self.processor.gesture_detector
        info = det.last_gesture_info
        if info and info is not self._prev_gesture_info:
            self._prev_gesture_info = info
            self.last_gesture = (t_s, str(info.get("gesture", det.last_gesture)))

    # ------------------------------------------------------------------ step
    def step(self, t_s: float, hands: Sequence[LandmarkData], pose: Optional[np.ndarray],
             hands_meta: Optional[List[Dict[str, Any]]] = None) -> DemoState:
        """One frame. ``hands`` are hands with the person's side, ``pose`` is (33, 3|4) or None."""
        dt = 1.0 / 30.0 if self._prev_t is None else max(float(t_s - self._prev_t), 1e-6)
        self._prev_t = t_s
        self.clock.t = t_s
        with patched_clock(self.clock):
            result = self.processor.process(dt, {"noise_level": 0.0}, visual_input=list(hands), pose_input=pose)
        intent = str(result.get("intent_name")) if result else None
        self._note_gesture(t_s)

        if intent == "EXECUTE_SINE_LAND":
            event = self.land.request(result)
            if event is not None:
                self._land_fist_seen = False
                self._log(t_s, f"{EVENT_PENDING} (confidence {result.get('confidence')}, arm {result.get('arm')})")
                self._command(t_s, DRONE_COMMANDS[intent])
        elif self.land.pending:
            cancel = self._cancel_reason(intent or "")
            event = self.land.update(dt, self.processor.sine_control.land_pose_held(), cancel=cancel)
            if event is not None and event["event"] == EVENT_CONFIRMED:
                cmd = land_command("sine_land", held_seconds=event.get("held_seconds"))
                self._command(t_s, f"{cmd['type']} {cmd['action']} (keep_recording={cmd['keep_recording']})")
            elif event is not None and event["event"] == EVENT_CANCELLED:
                self._log(t_s, f"{EVENT_CANCELLED}: {event.get('reason')}")
                self._command(t_s, "keep hovering, landing cancelled")
        elif intent in DRONE_COMMANDS:
            self._command(t_s, DRONE_COMMANDS[intent])
        elif intent:
            self._log(t_s, intent)

        info = self.processor.gesture_detector.last_info
        return DemoState(
            t_s=t_s, fsm_state=self.processor.state, fsm_timer=float(self.processor.timer),
            sine_state=self.processor.sine_control.state,
            land_state=self.land.state, land_held_s=self.land.held_seconds, land_confirm_s=self.land.confirm_seconds,
            hands=list(hands_meta or [{"side": h.side, "side_source": "given", "score": h.confidence, "used": True}
                                      for h in hands]),
            pose_present=pose is not None,
            left_fist=bool(self.processor.last_left_fist), left_fist_raised=info.get("left_fist_raised"),
            last_gesture=self.last_gesture, last_command=self.last_command, intent=intent, events=list(self.events))

    def step_observations(self, t_s: float, hands: Sequence[HandObs], pose: Optional[PoseObs], frame: int = 0
                          ) -> Tuple[DemoState, List[LandmarkData], Optional[np.ndarray]]:
        """MediaPipe observations (``HandObs``/``PoseObs``) -> state + the inputs that went into the engine."""
        lds, pose_arr, meta = make_inputs(hands, pose, self.side_source, frame=frame, t_s=t_s)
        return self.step(t_s, lds, pose_arr, hands_meta=meta), lds, pose_arr


# ------------------------------------------------------------------ overlay
def _age(now: float, item: Optional[Tuple[float, str]]) -> str:
    if item is None:
        return "-"
    t, text = item
    return f"{text}   ({now - t:.1f}s ago)"


def overlay_lines(state: DemoState) -> List[str]:
    """Overlay text: FSM state, hands, pose, last gesture, command to the drone, event log."""
    hands = ", ".join(f"{h['side']}({h.get('side_source', '?')})" for h in state.hands if h.get("used", True)) or "none"
    raised = {True: "raised", False: "NOT raised", None: "raise unverified (no pose)"}[state.left_fist_raised]
    fist = f"left fist: {'yes, ' + raised if state.left_fist else 'no'}"
    fsm = f"FSM: {state.fsm_state}"
    if state.fsm_state == "PRE_COMMAND":
        fsm += f"  hold {state.fsm_timer:.1f}/3.0 s"
    land = f"LAND: {state.land_state}"
    if state.land_state == LandConfirmation.PENDING:
        land += f"  held {state.land_held_s:.1f}/{state.land_confirm_s:.0f} s (left fist to cancel)"
    lines = [
        f"t={state.t_s:7.2f}s   {fsm}   SineControl: {state.sine_state}   {land}",
        f"hands: {hands}   pose: {'yes' if state.pose_present else 'no'}   {fist}",
        f"last gesture: {_age(state.t_s, state.last_gesture)}",
        f"DRONE WOULD RECEIVE: {_age(state.t_s, state.last_command)}",
    ]
    lines.extend(state.events[-EVENT_LOG_SIZE:])
    return lines


# ---------------------------------------------------------------- sources
def _import_cv2():
    try:
        import cv2  # type: ignore
    except ImportError as exc:
        raise ImportError("demo_webcam: OpenCV is required (pip install -r requirements-optional.txt)") from exc
    return cv2


class CameraFrameSource:
    """Webcam as a ``bench.extract.FrameSource``: frames (index, seconds since start, RGB)."""

    def __init__(self, index: int):
        cv2 = _import_cv2()
        self._cv2 = cv2
        self._cap = cv2.VideoCapture(index)
        if not self._cap.isOpened():
            raise RuntimeError(f"camera {index} did not open (check --camera N and camera access)")
        self.name = f"camera{index}"
        self.width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or 640
        self.height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or 480
        self.fps = float(self._cap.get(cv2.CAP_PROP_FPS)) or 0.0
        self.frame_count = 0

    def frames(self, step: int = 1, start_s: float = 0.0, end_s: Optional[float] = None) -> Iterator[Tuple[int, float, np.ndarray]]:
        t0 = time.monotonic()
        idx = 0
        while True:
            ok, bgr = self._cap.read()
            if not ok:
                return
            if idx % step == 0:
                yield idx, time.monotonic() - t0, self._cv2.cvtColor(bgr, self._cv2.COLOR_BGR2RGB)
            idx += 1

    def close(self) -> None:
        self._cap.release()


def _landmark_frames(path: str) -> Tuple[Iterator[Tuple[int, float, Optional[np.ndarray], List[HandObs], Optional[PoseObs]]], int, int]:
    """Bench landmarks file -> (frames without images, canvas width, height)."""
    from bench.landmarks import read_jsonl
    header, frames = read_jsonl(path)
    width = int(header.source.get("width") or 1280)
    height = int(header.source.get("height") or 720)
    scale = 960.0 / width
    w, h = int(width * scale), int(height * scale)

    def gen():
        for rec in frames:
            yield rec.frame, rec.t_s, None, rec.hands, rec.pose
    return gen(), w, h


# --------------------------------------------------------------------- window
HAND_COLORS = {"left": (255, 160, 40), "right": (40, 220, 40), "unknown": (160, 160, 160)}  # BGR


def draw_frame(bgr: np.ndarray, state: DemoState, hands: Sequence[HandObs], pose: Optional[PoseObs],
               mirror: bool = False) -> np.ndarray:
    """Hand points (color = the person's side) and pose, then the mirror (if needed), then the text."""
    cv2 = _import_cv2()
    h, w = bgr.shape[:2]
    if pose is not None:
        for x, y, _z, vis in pose.lm[:, :4]:
            if vis >= 0.5:
                cv2.circle(bgr, (int(x * w), int(y * h)), 3, (255, 255, 255), -1)
    for obs, meta in zip(hands, state.hands):
        color = HAND_COLORS.get(meta.get("side", "unknown"), HAND_COLORS["unknown"])
        for x, y, _z in obs.lm:
            cv2.circle(bgr, (int(x * w), int(y * h)), 4, color, -1)
        wx, wy = obs.lm[0, :2]
        cv2.putText(bgr, meta.get("side", "?"), (int(wx * w) + 6, int(wy * h) + 6), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, color, 1, cv2.LINE_AA)
    if mirror:
        bgr = cv2.flip(bgr, 1)
    lines = overlay_lines(state)
    pad, lh = 8, 20
    cv2.rectangle(bgr, (0, 0), (w, pad * 2 + lh * len(lines)), (0, 0, 0), -1)
    for i, line in enumerate(lines):
        color = (80, 80, 255) if line.startswith("DRONE WOULD RECEIVE") else (230, 230, 230)
        cv2.putText(bgr, line, (pad, pad + lh * (i + 1) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return bgr


def _stderr(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


def run(args: argparse.Namespace) -> int:
    demo = GestureDemo(side_source=args.side_source)
    landmarkers = None
    source = None
    close = []
    if args.landmarks:
        frames, w, h = _landmark_frames(args.landmarks)
        canvas = (w, h)
    else:
        from bench.extract import ExtractOptions, VideoFrameSource, create_landmarkers, extract_frame
        source = VideoFrameSource(args.video) if args.video else CameraFrameSource(args.camera)
        close.append(source)
        _stderr(f"source: {source.name} {source.width}x{source.height} fps={source.fps:.1f}")
        landmarkers = create_landmarkers(pose=None if args.pose == "none" else args.pose, mode="video", log=_stderr)
        close.append(landmarkers)
        opts = ExtractOptions(max_side=args.max_side)
        canvas = None

        def gen():
            for idx, t_s, rgb in source.frames():
                hands, pose = extract_frame(rgb, int(round(t_s * 1000.0)), landmarkers, opts, source.width, source.height)
                yield idx, t_s, rgb, hands, pose
        frames = gen()

    cv2 = None if args.headless else _import_cv2()
    window = "gesture-cine-control demo  (q/Esc quit, r reset)"
    n = 0
    last_printed: Optional[Tuple[float, str]] = None
    try:
        for idx, t_s, rgb, hands, pose in frames:
            state, _lds, _pose_arr = demo.step_observations(t_s, hands, pose, frame=idx)
            n += 1
            if state.intent or state.last_command != last_printed:
                last_printed = state.last_command
                for line in overlay_lines(state)[:4]:
                    _stderr(line)
            if cv2 is not None:
                if rgb is None:
                    bgr = np.zeros((canvas[1], canvas[0], 3), dtype=np.uint8)
                else:
                    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                    if bgr.shape[1] > 1280:
                        s = 1280.0 / bgr.shape[1]
                        bgr = cv2.resize(bgr, (1280, int(bgr.shape[0] * s)))
                cv2.imshow(window, draw_frame(bgr, state, hands, pose, mirror=args.mirror))
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("r"):
                    demo.reset()
            if args.max_frames and n >= args.max_frames:
                break
    finally:
        for obj in close:
            obj.close()
        if cv2 is not None:
            cv2.destroyAllWindows()
    _stderr(f"frames processed: {n}; last command to the drone: {_age(demo.clock.t, demo.last_command)}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = p.add_mutually_exclusive_group()
    src.add_argument("--camera", type=int, default=0, help="webcam index (default 0)")
    src.add_argument("--video", help="path to a video file instead of the camera")
    src.add_argument("--landmarks", help="bench landmarks file (bench extract) instead of the camera: no cv2 detection or MediaPipe")
    p.add_argument("--mirror", action="store_true", help="mirror the picture in the window (like a mirror); detection runs on the raw frame")
    p.add_argument("--pose", choices=("lite", "full", "heavy", "none"), default="lite", help="pose model (lite is faster)")
    p.add_argument("--side-source", choices=SIDE_SOURCES, default="pose", help="how to determine the person's left/right hand")
    p.add_argument("--max-side", type=int, default=640, help="longer frame side before detection (smaller is faster)")
    p.add_argument("--headless", action="store_true", help="no window: events are printed to stderr")
    p.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 means no limit)")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except (ImportError, RuntimeError, OSError, ValueError) as exc:
        _stderr(f"demo_webcam: {exc}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
