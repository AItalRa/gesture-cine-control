# Gesture bench — DJI_20261105095429_0001_D.MP4

- Clip: DJI_20261105095429_0001_D.MP4; frames 2515; effective fps 33.33

## raw

- Clips: 1; duration 75.5 s; events 14
- **False landings (SINE_LAND outside labels): 0**
- Total false: 0 (0.00 per minute); recall micro 0.85 / macro 0.91; median latency 2.80 s

| Gesture | Intervals | Found | Recall | TP | FP | Duplicates | Precision | Latency median, s | Latency max, s |
|---|---|---|---|---|---|---|---|---|---|
| COMMAND_MODE | 5 | 4 | 0.80 | 4 | 0 | 0 | 1.00 | 3.24 | 5.54 |
| DRONY | 4 | 3 | 0.75 | 3 | 0 | 1 | 1.00 | 0.99 | 1.16 |
| ORBIT | 1 | 1 | 1.00 | 1 | 0 | 2 | 1.00 | 2.72 | 2.72 |
| ROCKET | 1 | 1 | 1.00 | 1 | 0 | 0 | 1.00 | 0.67 | 0.67 |
| SINE_LAND | 2 | 2 | 1.00 | 2 | 0 | 0 | 1.00 | 4.96 | 5.77 |

**Confusion (false positives by label time):**

_No false positives._

**False positives:**

_none_

**Missed intervals:**

- **COMMAND_MODE** 41.00–43.50 s (left fist raised)
- **DRONY** 32.70–33.70 s (fourth sweep)

## processor

- Clips: 1; duration 75.5 s; events 11
- **False landings (SINE_LAND outside labels): 0**
- Total false: 0 (0.00 per minute); recall micro 0.62 / macro 0.62; median latency 2.97 s

| Gesture | Intervals | Found | Recall | TP | FP | Duplicates | Precision | Latency median, s | Latency max, s |
|---|---|---|---|---|---|---|---|---|---|
| COMMAND_MODE | 5 | 3 | 0.60 | 3 | 0 | 2 | 1.00 | 3.06 | 3.48 |
| DRONY | 4 | 2 | 0.50 | 2 | 0 | 0 | 1.00 | 1.30 | 1.61 |
| ORBIT | 1 | 1 | 1.00 | 1 | 0 | 1 | 1.00 | 2.72 | 2.72 |
| ROCKET | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| SINE_LAND | 2 | 2 | 1.00 | 2 | 0 | 0 | 1.00 | 4.96 | 5.77 |

**Confusion (false positives by label time):**

_No false positives._

**False positives:**

_none_

**Missed intervals:**

- **COMMAND_MODE** 28.00–34.50 s (left fist raised (the fist relaxes briefly at 29-30 s))
- **COMMAND_MODE** 41.00–43.50 s (left fist raised)
- **DRONY** 24.90–25.90 s (second sweep, same hand position)
- **DRONY** 32.70–33.70 s (fourth sweep)
- **ROCKET** 36.50–38.20 s (right open palm rises vertically from the chest to above the head, palm toward the camera (allowed since item 9, 05.11.2026))

## Run parameters

```json
{
  "engines": [
    "detector",
    "sine",
    "processor"
  ],
  "side_source": "pose",
  "detector_overrides": {},
  "sine_overrides": {},
  "fps": 100.0,
  "step": 3,
  "eff_fps": 33.333333333333336,
  "fps_scale": false,
  "aspect_correct": false,
  "min_hand_score": 0.0,
  "merge_gap_s": 0.5,
  "camera": null
}
```
