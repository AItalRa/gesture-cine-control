# Bench clip DJI_20261105095429_0001_D — the author's gesture series (O4 Air Unit Pro)

First real clip for the gesture bench (issues #2 and #5). The video itself is not in the repository; only
the MediaPipe landmarks, the labels and the bench reports are.

| What | Value |
|---|---|
| Camera | DJI O4 Air Unit Pro on the ground, pointing up at the author from ~3-4 m; the author wears DJI Goggles 3 |
| Video | 1440x1080, 100 fps, HEVC, 75.45 s (7545 frames); bright sunlight, sky and trees behind the person |
| Extraction | `bench extract --step 3 --hand-crop --max-side 0 --world` (every 3rd frame = 33.3 fps effective), mediapipe 1.2.2 on CPU, `hand_landmarker` + `pose_landmarker_full` (official models, SHA-256 verified); 2515 frames, hands in 2315, pose in 2505 |
| Without `--hand-crop` | **0 hands** in the first 27 s (the hand is ~40 px on the full frame); the crop around the person from the pose is mandatory at this distance |
| Labels | `DJI_20261105095429_0001_D.labels.txt` — set from a frame-by-frame review, the gesture intent confirmed by the author (05.11.2026) |

## Sequence

COMMAND + ORBIT (9-18 s) → COMMAND + DRONY ×2 (20-27 s) → COMMAND + DRONY ×2 (28-34 s) →
COMMAND + ROCKET with the palm toward the camera (36-38 s; allowed since item 9) →
COMMAND + FOLLOW (41-43 s) → "sit down" ×2 (52-59 s, 62-68 s). Negatives: handling the controller and the
goggles (0-9 s, 44-52 s, 69-75 s).

## Results (`bench replay`, 0 false positives, 0 false landings in every run)

| Engine | `main` before PR #12 (`report_before.md`) | after PR #12 (05.11.2026) | after the clip fixes (06.11.2026, `report_after.md`) |
|---|---|---|---|
| raw (detector + SineControl) | recall 0.43: COMMAND 3/5, DRONY 3/4; ORBIT, FOLLOW, ROCKET, SINE_LAND 0 | recall 0.77: COMMAND 4/5, DRONY 3/4, ORBIT 1/1, ROCKET 1/1, SINE_LAND 1/2 | recall 0.85: COMMAND 4/5, DRONY 3/4, ORBIT 1/1, ROCKET 1/1, **SINE_LAND 2/2** |
| processor (production FSM) | recall 0.29: COMMAND 3/5, DRONY 1/4 | recall 0.54: COMMAND 4/5, ORBIT 1/1, DRONY 1/4, SINE_LAND 1/2 (ROCKET came before the 3 s window closed) | recall 0.62: COMMAND 3/5, **DRONY 2/4** (one from the early-command buffer), ORBIT 1/1, **SINE_LAND 2/2**; ROCKET 0/1 (1.9 s before the window, outside the 0.7 s buffer) |
| ORBIT latency (interval start → event) | — | 5.06 s (third circle) | **2.72 s** (second circle, 13.92 s) |
| COMMAND latency (fist up → event) | 3.9-6.4 s | 3.0 s for a cleanly held fist | 3.0 s |
| false positives / false landings | 0 / 0 | 0 / 0 | 0 / 0 |

The report of PR #12 is in the git history (`report_after.md` at commit 587f1f8); `report_after.md` and
`features_after.png` are now the 06.11.2026 run. With the early-command buffer switched off
(`VisionProcessor.EARLY_COMMAND_BUFFER_SECONDS = 0`) the processor gets COMMAND 4/5, DRONY 1/4 (recall 0.62 as well):
the buffer recovers the first DRONY sweep (23.46 s, 0.42 s before COMMAND_READY → executed at 23.91 s), but the FSM
returns to IDLE after every command, the fist is still up, so a new 3 s count starts and the later COMMAND events
shift (one becomes a duplicate inside 20.4-27.0 s, the 28.0-34.5 s interval gets no COMMAND of its own).
`tests/test_bench_clip.py` replays the whole clip in the test suite.

### Fixes of 06.11.2026 (measured on this clip)

- **Second "sit down" lost → found (67.77 s).** Cause: the camera stood on the ground and the feet were below the
  frame in every frame (ankle visibility < 0.5 in 100 % of the frames, median 0.07 in 62-68 s). MediaPipe
  extrapolates such ankles; when the author squatted while lowering the arm (64.0 s and 67.1 s), their distance jumped
  by 0.6-1.1 torso (threshold 0.30) and the walking filter reset the sequence. The ankle term of the filter now counts
  only visible ankles; walking with the feet out of frame is caught by the pelvis shift. The squat itself is still not
  recognized when the ankles are invisible (the signal fires with the base confidence 0.75).
- **COMMAND_READY feedback.** Entering command mode now sends a FEEDBACK command to the drone (LED blink, no motion;
  `CMD_FEEDBACK` in the protocol). A right-hand command recognized ≤ 0.7 s before COMMAND_READY with the fist held is
  executed right after it.
- **ORBIT.** The circle is a flat ellipse in the frame: minor/major 0.08-0.14 per turn, the minor-axis motion in
  quadrature with the major one (0.6-0.84); the hand-size depth SNR is 1.8 (noise). The finger was mis-read for 1-4
  frames at the turning points (index-up in 75-85 % of the frames) and the right hand vanished for 1-3 frames, which
  restarted the window during the first two circles. The detector now aligns the trajectory to its principal axes,
  tolerates short losses, and uses a depth source only when its SNR is ≥ 2.

What the clip showed (details in `docs/MEMORY.md`, session 05.11.2026):

- **Handedness:** the MediaPipe label matched the person's side from the pose in 93 % of hands — no "selfie
  mirror" swap for a drone camera facing the person.
- **Palm normal sign** was inverted on real hands (a flat right palm facing down read as "up" in 106 frames vs
  3) — fixed in `GestureDetector._palm_normal`, the synthetic hand generator now has the real chirality.
- **COMMAND:** the fist is mis-read for 1-2 frames at a time; without a grace period the 3 s count restarted.
- **ORBIT:** the circle is drawn ~5.7 hand sizes from the fist (limit was 4); the horizontal circle is visible in the
  image plane from a low camera; the depth proxy from the hand size is pure noise at this distance (quadrature 0.02-0.05).
- **FOLLOW (wrist grab)** could not be seen: during the grab MediaPipe returns one hand (the two hands merge).
  The author changed the gesture (GESTURES_SPEC.md item 8): the right fist mirrors the raised left one (same level, other side), held ~1 s. The
  interval 41.8–43.5 s is therefore unlabeled (a negative for the new rule); the new FOLLOW needs its own clip.
- **ROCKET** was shown with the palm toward the camera; the author confirmed this is allowed (item 9: the hand goes
  toward the drone and up, the angle decides). With that rule the real ROCKET fires at 37.17 s — and the first,
  near-vertical half of each DRONY sweep fired a false ROCKET, which is why ROCKET now also requires the hand
  axis to be steep (fingers up / at the drone) at the top, not an "airplane wing".
- **SINE_LAND:** the arm reach measured 0.65-0.8 torso (threshold was 0.8 → 0.6); the second attempt was lost
  because the squat tripped the walking filter (fixed 06.11.2026, see above); the production FSM additionally never saw
  the pose because a visible hand paused SineControl (hands are visible in 92 % of frames) — changed to "a COMMAND fist
  pauses", confirmed by the author (GESTURES_SPEC.md item 10: "sit down" is the long-range emergency signal).
- **Timing of the author's gestures:** the right-hand command often starts 2.5 s after the fist goes up, before
  the 3 s COMMAND window closes (DRONY at 23.46 s vs COMMAND at 23.88 s); since 06.11.2026 such a sweep (≤ 0.7 s early)
  is buffered and the drone gets a COMMAND_READY indication.

`tune_sine.md` — the `bench tune` proposal that led to `arm_forward_min_reach = 0.6`. `features_after.png` — the
feature plot after the 06.11.2026 changes.

Reproduce (the video stays local):

```
cd src
PYTHONPATH=. python3 -m bench replay ../data/bench/DJI_20261105095429_0001_D/DJI_20261105095429_0001_D.landmarks.jsonl \
    --report /tmp/report.md --plot /tmp/features.png
```
