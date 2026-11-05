# Threshold tuning (bench.tune)

- Evaluation engine: `raw`; clips: 1 (DJI_20261105095429_0001_D.MP4)
- Grid: 31104 combinations; candidates evaluated: 24
- Objective: false landings → 0, then maximum recall (macro), then fewer false positives, then latency
- **The constants in the code were NOT changed.** Below is a proposal; the decision is up to the author.

## Best candidate

- false landings 0, recall 0.308, total false 0, latency 3.48 s, changed constants 1
- Current constants: false landings 0, recall 0.225, total false 0, latency 2.32 s, changed constants 0

```python
# GestureDetector (vision_engine/gesture_detector.py)
# SineControlConfig (vision_engine/sine_control.py)
step_timeout_frames = 60
max_hip_motion = 0.25
max_ankle_sep_variation = 0.3
arm_forward_min_reach = 0.6   # was 0.8
arm_forward_max_vertical = 0.3
arm_down_min_drop = 0.7
max_gap_frames = 3
sideways_hold_frames = 8
arm_forward_hold_frames = 8
arm_down_hold_frames = 8
sideways_max_width_ratio = 0.35
sideways_keep_max_width_ratio = 0.5
```

### Recall / FP per gesture for the best

| Gesture | Intervals | Recall | FP |
|---|---|---|---|
| COMMAND_MODE | 5 | 0.60 | 0 |
| DRONY | 4 | 0.75 | 0 |
| FOLLOW | 1 | 0.00 | 0 |
| ORBIT | 1 | 0.00 | 0 |
| ROCKET | 1 | 0.00 | 0 |
| SINE_LAND | 2 | 0.50 | 0 |

## Top 10

| # | False landings | Recall macro | Total false | Latency, s | Parameters |
|---|---|---|---|---|---|
| 1 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 2 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.5, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 3 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.5, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 4 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.5, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 5 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=8, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 6 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=15, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 7 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=4, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 8 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=4, arm_down_hold_frames=8, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 9 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=4, sideways_max_width_ratio=0.35, sideways_keep_max_width_ratio=0.5 |
| 10 | 0 | 0.308 | 0 | 3.48 | step_timeout_frames=60, max_hip_motion=0.25, max_ankle_sep_variation=0.3, arm_forward_min_reach=0.6, arm_forward_max_vertical=0.3, arm_down_min_drop=0.7, max_gap_frames=3, sideways_hold_frames=8, arm_forward_hold_frames=8, arm_down_hold_frames=8, sideways_max_width_ratio=0.45, sideways_keep_max_width_ratio=0.5 |

## How to read

- Candidates with false landings > 0 rank below any with 0, regardless of recall.
- If the best candidate matches the current constants, there is nothing to change; if recall grew thanks to a single
  clip, check on others (overfitting to one clip).
- Thresholds in frames (`*_FRAMES`, `*_frames`) are tied to fps: recompute them for a different frame rate.
