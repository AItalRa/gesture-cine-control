"""Gesture test bench for REAL video (MediaPipe Hands + Pose) -- the ``bench`` package.

Purpose: all ``vision_engine`` thresholds were tuned on synthetic data. The bench lets you run
real clips (DJI Neo 2 and any others) through the same logic offline and tune the thresholds:

* ``bench.extract``  -- video -> per-frame landmarks (21 points per hand with handedness, 33 pose points
  with visibility) as JSONL/CSV. The MediaPipe Tasks API (HandLandmarker, PoseLandmarker) is imported
  LAZILY; models are downloaded from the official Google URLs with size and SHA-256 checks (``bench.models``).
* ``bench.replay``   -- landmarks -> ``GestureDetector`` / ``SineControl`` / ``VisionProcessor`` offline
  with a per-frame log of decisions and intermediate features, tied to frame time and (if available)
  to anonymized DJI telemetry (``bench.telemetry``).
* ``bench.labels`` + ``bench.metrics`` -- interval labeling ("ORBIT 12.3-15.1") -> precision /
  recall / latency per gesture, a markdown report, feature plots (``bench.plots``, matplotlib is lazy).
* ``bench.tune``     -- grid search over thresholds on labeled data; objective: false
  landings ~ 0, then maximum recall. Prints PROPOSED constants and does not change the code.
* ``bench.camera``   -- the drone camera: fps and HFOV (from a parameter or from an assumption about the ``.3.2.15`` field of
  the DJI metadata -- see ``data/DJI_METADATA_FIELDS.md``).

Run: ``cd src && PYTHONPATH=. python3 -m bench --help``.
Core dependencies are only numpy and the standard library; ``cv2``, ``mediapipe`` and ``matplotlib``
are imported lazily with a clear error. ``vision_engine`` is only imported, never modified.

Privacy: the bench takes a path to a LOCAL video; only JSONL
landmarks and reports go into the repository (they contain no frames, GPS coordinates, date or time of day, or full file path).
"""

__all__ = ["SCHEMA_VERSION"]

SCHEMA_VERSION = "bench.landmarks/1"
