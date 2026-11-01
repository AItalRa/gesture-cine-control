"""Anonymized DJI telemetry (``data/neo2/*_meta_anon.csv``, ``*_srt_anon.csv``) → binding to frames.

The CSVs are produced by ``src/tools/dji_meta_extract.py --anonymize`` / ``dji_srt_extract.py --anonymize``:
a ``frame`` column (video frame index; ``djmd`` has one record per frame) and ``t_s`` (step 1/fps).
The bench joins the bench log with the telemetry by ``frame`` (exactly), and if it is missing — by the nearest ``t_s``.
Only the selected columns with the ``tele_`` prefix go into the log; the anonymized CSVs contain no coordinates.
"""
from __future__ import annotations

import bisect
import csv
import glob
import math
import os
import re
from typing import Any, Dict, List, Optional

# what to carry into the bench log (if the column exists in the CSV)
TELE_COLUMNS = (
    "height_above_takeoff_m", "rel_alt_m",
    "v_north_ms", "v_east_ms", "v_down_ms",
    "body_pitch_deg", "body_roll_deg", "body_yaw_deg",
    "camatt_pitch_deg", "camatt_roll_deg", "camatt_yaw_deg",
    "cam_pitch_deg", "cam_roll_deg", "cam_yaw_deg",
    "north_m", "east_m", "iso", "shutter_den", "eis",
)
CLIP_ID_RE = re.compile(r"(DJI_\d{14}_\d{4}_D)")


def clip_id_from_name(name: str) -> Optional[str]:
    """``DJI_20260405101000_0098_D`` from the video / landmarks / CSV name."""
    m = CLIP_ID_RE.search(os.path.basename(name))
    return m.group(1) if m else None


def _to_float(v: str) -> Optional[float]:
    v = (v or "").strip()
    if v == "":
        return None
    try:
        return float(v)
    except ValueError:
        return None


class Telemetry:
    def __init__(self, rows: List[Dict[str, Any]], source: str = ""):
        self.rows = sorted(rows, key=lambda r: (r.get("t_s") if r.get("t_s") is not None else 0.0))
        self.source = os.path.basename(source)
        self._by_frame = {int(r["frame"]): r for r in self.rows if r.get("frame") is not None}
        self._times = [r["t_s"] for r in self.rows if r.get("t_s") is not None]
        self.columns = sorted({k for r in self.rows for k in r.keys()})

    def __len__(self) -> int:
        return len(self.rows)

    @classmethod
    def load(cls, path: str) -> "Telemetry":
        rows: List[Dict[str, Any]] = []
        with open(path, "r", encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            if reader.fieldnames is None or "t_s" not in reader.fieldnames:
                raise ValueError(f"{path}: no t_s column — this is not a bench telemetry CSV")
            frame_col = "frame" if "frame" in reader.fieldnames else ("frame_cnt" if "frame_cnt" in reader.fieldnames else None)
            for raw in reader:
                row: Dict[str, Any] = {}
                for k, v in raw.items():
                    if k is None:
                        continue
                    if k in ("eis", "color_md"):
                        row[k] = (v or "").strip() or None
                    else:
                        row[k] = _to_float(v)
                if frame_col and raw.get(frame_col) not in (None, ""):
                    fv = _to_float(raw[frame_col])
                    # SRT is numbered from 1 (frame_cnt), djmd from 0 (frame)
                    row["frame"] = None if fv is None else int(fv) - (1 if frame_col == "frame_cnt" else 0)
                else:
                    row["frame"] = None
                rows.append(row)
        return cls(rows, source=path)

    def at_frame(self, frame: int) -> Optional[Dict[str, Any]]:
        return self._by_frame.get(int(frame))

    def at_time(self, t_s: float, max_dt: float = 0.05) -> Optional[Dict[str, Any]]:
        if not self._times:
            return None
        i = bisect.bisect_left(self._times, t_s)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self._times):
                dt = abs(self._times[j] - t_s)
                if best is None or dt < best[0]:
                    best = (dt, j)
        if best is None or best[0] > max_dt:
            return None
        return self.rows[best[1]]

    def lookup(self, frame: Optional[int], t_s: float, max_dt: float = 0.05) -> Optional[Dict[str, Any]]:
        row = self.at_frame(frame) if frame is not None else None
        return row if row is not None else self.at_time(t_s, max_dt)

    def join(self, frame: Optional[int], t_s: float, max_dt: float = 0.05,
             columns: Optional[List[str]] = None) -> Dict[str, Any]:
        """Dict ``tele_<col>`` for a frame + derived values: ``tele_speed_ms``, ``tele_dist_from_start_m``."""
        row = self.lookup(frame, t_s, max_dt)
        out: Dict[str, Any] = {"tele_matched": row is not None}
        if row is None:
            return out
        for col in (columns or TELE_COLUMNS):
            if col in row and row[col] is not None:
                out[f"tele_{col}"] = row[col]
        vn, ve, vd = row.get("v_north_ms"), row.get("v_east_ms"), row.get("v_down_ms")
        if vn is not None and ve is not None:
            out["tele_speed_ms"] = round(math.sqrt(vn * vn + ve * ve + (vd or 0.0) ** 2), 3)
        n, e = row.get("north_m"), row.get("east_m")
        if n is not None and e is not None:
            out["tele_dist_from_start_m"] = round(math.hypot(n, e), 3)
        return out


def find_telemetry(clip_name: str, data_dir: str, prefer: str = "meta") -> Optional[str]:
    """Looks for the telemetry CSV for a clip by its DJI identifier in the ``data_dir`` directory."""
    cid = clip_id_from_name(clip_name)
    if not cid or not os.path.isdir(data_dir):
        return None
    order = ("_meta_anon.csv", "_srt_anon.csv") if prefer == "meta" else ("_srt_anon.csv", "_meta_anon.csv")
    for suffix in order:
        hits = sorted(glob.glob(os.path.join(data_dir, f"{cid}{suffix}")))
        if hits:
            return hits[0]
    return None
