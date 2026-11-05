# Gesture bench — DJI_20261105095429_0001_D.MP4

- Clip: DJI_20261105095429_0001_D.MP4; frames 2515; effective fps 33.33

## raw

- Clips: 1; duration 75.5 s; events 7
- **False landings (SINE_LAND outside labels): 0**
- Total false: 0 (0.00 per minute); recall micro 0.43 / macro 0.23; median latency 2.32 s

| Gesture | Intervals | Found | Recall | TP | FP | Duplicates | Precision | Latency median, s | Latency max, s |
|---|---|---|---|---|---|---|---|---|---|
| COMMAND_MODE | 5 | 3 | 0.60 | 3 | 0 | 0 | 1.00 | 5.54 | 6.36 |
| DRONY | 4 | 3 | 0.75 | 3 | 0 | 1 | 1.00 | 0.99 | 1.16 |
| FOLLOW | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| ORBIT | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| ROCKET | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| SINE_LAND | 2 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |

**Confusion (false positives by label time):**

_No false positives._

**False positives:**

_none_

**Missed intervals:**

- **COMMAND_MODE** 36.20–38.50 s (left fist raised)
- **COMMAND_MODE** 41.00–43.50 s (left fist raised)
- **DRONY** 32.70–33.70 s (fourth sweep)
- **FOLLOW** 41.80–43.50 s (right hand grabs the left wrist (MediaPipe sees one hand during the grab))
- **ORBIT** 11.20–18.00 s (right index finger up, horizontal circle next to the fist ("stirring a pot"))
- **ROCKET** 36.50–38.20 s (right open palm rises vertically from the chest to above the head; palm faced the CAMERA (not down))
- **SINE_LAND** 52.00–59.00 s (turn sideways (52-53), right arm forward (54-56), arm down (57), squat (58))
- **SINE_LAND** 62.00–68.00 s (second "sit down": arm forward (63), down (64), forward again (65-66), squat (67))

## processor

- Clips: 1; duration 75.5 s; events 4
- **False landings (SINE_LAND outside labels): 0**
- Total false: 0 (0.00 per minute); recall micro 0.29 / macro 0.14; median latency 4.51 s

| Gesture | Intervals | Found | Recall | TP | FP | Duplicates | Precision | Latency median, s | Latency max, s |
|---|---|---|---|---|---|---|---|---|---|
| COMMAND_MODE | 5 | 3 | 0.60 | 3 | 0 | 0 | 1.00 | 5.54 | 6.36 |
| DRONY | 4 | 1 | 0.25 | 1 | 0 | 0 | 1.00 | 0.63 | 0.63 |
| FOLLOW | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| ORBIT | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| ROCKET | 1 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |
| SINE_LAND | 2 | 0 | 0.00 | 0 | 0 | 0 | — | — | — |

**Confusion (false positives by label time):**

_No false positives._

**False positives:**

_none_

**Missed intervals:**

- **COMMAND_MODE** 36.20–38.50 s (left fist raised)
- **COMMAND_MODE** 41.00–43.50 s (left fist raised)
- **DRONY** 22.30–23.60 s (right flat palm (fingers together, palm down) sweeps diagonally up toward the fist)
- **DRONY** 31.20–32.50 s (third sweep)
- **DRONY** 32.70–33.70 s (fourth sweep)
- **FOLLOW** 41.80–43.50 s (right hand grabs the left wrist (MediaPipe sees one hand during the grab))
- **ORBIT** 11.20–18.00 s (right index finger up, horizontal circle next to the fist ("stirring a pot"))
- **ROCKET** 36.50–38.20 s (right open palm rises vertically from the chest to above the head; palm faced the CAMERA (not down))
- **SINE_LAND** 52.00–59.00 s (turn sideways (52-53), right arm forward (54-56), arm down (57), squat (58))
- **SINE_LAND** 62.00–68.00 s (second "sit down": arm forward (63), down (64), forward again (65-66), squat (67))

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
