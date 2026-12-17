# PROJECT CONTEXT: gesture-cine-control

## ⚠️ INTELLECTUAL PROPERTY
**Author of all ideas, concepts and project architecture:** Aital_Ra (@aital_ra).
Any model (including this one) is solely an execution tool. The ideas recorded in this project may not be used, copied or distributed outside this device without the author's explicit written permission. A violation entails legal liability.

## IMPORTANT INSTRUCTION
Talk to the author in Russian. Everything committed to the repository (code, comments, docs, commit messages, PRs, issues) is in English.

## MISSION
Development of an "Embodied AI" architecture that combines an LLM with the DJI Neo 2 drone through a mobile node (Xiaomi 14T Pro). The goal is custom gesture control + cinematic auto-shooting (frame composition). Voice control is excluded from the project by the author's decision (01.11.2026): DJI already has it.

---

## HARDWARE STACK
- **The Body:** DJI Neo 2 (Sensors: Camera, Gyroscope, IMU, LiDAR, IR-ToF, Omnidirectional Vision).
- **The Brain (Mobile Node):** Xiaomi 14T Pro (16GB RAM, NPU). Local execution of SLM, OpenCV, MediaPipe.
- **The Developer Environment:** OpenCode (IDE/Agent/Simulation).

## SOFTWARE & MATH STACK
- **Flight Control:** DJI proprietary (O4 OcuSync). No Betaflight on Neo 2.
- **Communication:** DJI Mobile SDK (D-Link/Wi-Fi), Python (as a bridge), RTSP/UDP streams.
- **Our binary protocol:** `communication_real_world/protocol.py` — frames v1 `0xAA55` (no addresses) and v2 `0xAA56` (sender/receiver addresses "type/number", `addressing.py`); routes — `profiles/routes.json`; device profiles — `profiles/neo2.json`, `profiles/fpv_f405.json` (`device_profile.py`); battery fail-safe — `failsafe.py` (+ integration in `simulator/mobile_node.py`). The numbering and format are our own, DJI code is not used.
- **Processing:** Python (OpenCV for CV, MediaPipe for landmarks, llama.cpp for local LLM, scipy/numpy for DSP/FFT).
- **Mathematical Focus:** Digital Signal Processing (DSP), Fourier Transform (FFT), PID-tuning, Cinematic Composition (Rule of Thirds, Golden Ratio).

---

## USER-DEFINED GESTURE SYSTEM (Priority #1)

> ⚠️ The primary source is `GESTURES_SPEC.md` (the author's verbatim text). The table below is a brief retelling; if they disagree, the primary source is correct.
| Gesture | Command |
|------|---------|
| Left fist RAISED (wrist above the shoulder by pose), 3 s | Command Mode (command-waiting mode) |
| Right flat palm "flat like an airplane wing" (fingers together) MOVES diagonally (only 15–75°) toward the left fist | DRONY |
| Right flat palm "flat like an airplane wing" (fingers together), from the chest toward the drone and vertically ABOVE THE HEAD; palm down or toward the camera, not to the sky (items 5, 9) | ROCKET |
| Left fist raised + right hand (index finger up) draws a circle in the HORIZONTAL plane next to the fist ("stirring a pot") | ORBIT ("compass") |
| Left fist raised + right fist at the same level on the other side of the body (mirrored fists), held ~1 s (item 8, 05.11.2026; the wrist grab was dropped) | FOLLOW |
| Long distance, EMERGENCY (SineControl; item 10, 06.11.2026: for when the Neo 2 no longer reads the hands far away): sideways to the drone → arm forward → arm down palm down while squatting (a squat reinforces). Not to be confused with the Neo 2's own landing on a palm held up (built-in, not in our set) | "sit down" — EXECUTE_SINE_LAND → landing only with confirmation: LAND_PENDING (the pose is held for 3 s; cancel — withdrawn left fist) → SET_ACTION LAND. Works in any mode, including FOLLOW |

**Important:** video recording is NOT interrupted when modes change (unlike the current DJI SDK).

---

## FEATURE REQUESTS (Priority #2)
1. **SineControl** — gestures readable at a distance: turning the torso sideways, arm down, a squat as a "sit down" signal. A solution to DJI's loss of the palm as the drone moves away.
2. **Streaming and content** — portrait shooting, tours, streams.

---

## REAL STATUS (Current Phase: Stage 5 started; PR #1–#5 merged into `main` on 01.11.2026, the repository is public, Apache-2.0)

### Honest state of the codebase (13.06.2026 — consolidation done)
The codebase is **WORKING (at a basic level)**. Stage 1 is complete:
- ✅ Duplication of `simulator/` vs `simulation/` eliminated — base classes are in `simulator/`
- ✅ Created `__init__.py` for all packages (simulator, vision_engine, hardware_interface, communication_real_world, drone_firmware, mobile_app)
- ✅ Imports and `sys.path` fixed — all packages import without errors
- ✅ `main.py` — SyntaxError and `osos` fixed, it runs
- ✅ `mediapipe_engine.py` — inverted heuristics fixed
- ✅ `mobile_node.py` — `VisionProcessor()` without an argument fixed
- ✅ `mobile_transmitter.py` — `CMD_SET_THRUST` added to the protocol
- ✅ `app_manager.py` — `VisionProcessor(0.7)` and `self.state` → `self.current_state`
- ✅ `protocol.py` — added `CMD_SET_THRUST`, `CMD_SET_ACTION`, `CMD_MODE_CHANGE`
- ✅ `simulator/drone.py` — consolidated + `Obstacle` + `step()` + `get_sensor_data()` + `apply_control()`

### Tests: 42/42 files green (17.12.2026, branch `sync/local-work-2026-11`: GitHub `main` with PR #16 and PR #17 + the local work of 07–09.11.2026: `test_crsf.py`, `test_flight_envelope.py`, `test_onboard.py`, `test_neo_mode.py`). Earlier: 38/38 after PR #17 (`feat/desk-test-guide`), 37/37 on 06.11.2026 (493 unit tests). Per-file history below is from 01.11.2026.
### Tests: 34/34 files green (run of 01.11.2026, branch `merge/2026-11-01` — main after merging PR #1–#5)
Run: `cd src && PYTHONPATH=. python3 <file>.py`.
Unit (13 files, 418 tests): `tests/test_gestures.py` 76, `tests/test_land_confirm.py` 45, `tests/test_msp_bridge.py` 44, `tests/test_bench.py` 43, `tests/test_cinematography.py` 38, `tests/test_sine_control.py` 34, `tests/test_visualizer.py` 34, `tests/test_framing.py` 33, `tests/test_protocol_addressing.py` 28, `tests/test_battery_failsafe.py` 15, `tests/test_device_profiles.py` 14, `tests/test_motion_limits.py` 12, `tests/test_communication_robustness.py` 2.
Scenarios (21 files, rc=0, some with asserts): `main.py`, `test_ekf_dynamic.py`, `test_simple.py`, `system_integration_test.py`, `tests/autonomous_demo.py`, `tests/closed_loop_simulation.py`, `tests/dynamic_environment_test.py`, `tests/full_system_integration.py`, `tests/full_system_loop_test.py`, `tests/integration_test.py`, `tests/mobile_app_integration_test.py`, `tests/real_world_protocol_test.py`, `tests/robustness_test.py`, `tests/test_noise_resilience.py`, `tests/test_simulated_drone.py`, `tests/vision_logic_test.py`, `tests/synthetic_hands.py`, `tests/synthetic_pose.py`, `tests/__init__.py`, `simulation/test_filters.py`, `simulation/test_scenario.py`.
Before the merge (main d81a2ca) there were 29/29 files green; the five PRs added 5 unit files, no reds.
**Desk-test branch (06.11.2026, `feat/desk-test-guide`): 34/34 → 35/35 files on its own, 37/37 after merging `main`** (`python3 src/run_tests.py`); new `tests/test_msp_checklist.py` (17 tests: desk-test checklist against the simulator on 2025.12 and 2026.6, faults, report privacy); `tests/test_msp_bridge.py` still 44.

### Gesture system — ALIGNED WITH GESTURES_SPEC.md, including the second round of decisions (items 5–7, 01.11.2026, synthetic). Composition — IMPLEMENTED. SineControl — "sit down" state machine + landing with confirmation in MobileNode/MobileAppManager (synthetic). NOTHING has been verified on a camera.

### Frame and composition (01.11.2026, branch `feat/framing-portrait`) — how it works
- **Heading convention** (unified, docstring of `simulator/cinematography.py`): world +X right/east, +Y forward/north, +Z up; camera heading ψ: forward = (sin ψ, cos ψ), ψ = 0 — along +Y, positive — clockwise (compass heading, like DJI's `body_yaw`). "Look at the target" — `look_at_yaw(drone, target) = atan2(dx, dy)`. The mathematical angle `atan2(dy, dx)` is NOT a heading (`yaw_from_math_angle`); `Drone.angles[2]` of the physical model is also a different convention (`drone_psi_to_camera_yaw`). The bug in main.py (yaw measured from +X) is fixed; `visualizer/sim_bridge.look_at_yaw` uses the same formula. Decision (the author left it to the engineer): the "forward" of the physical `Drone` body = the body's +X axis → `drone_psi_to_camera_yaw(psi) = π/2 − psi`.
- **Golden ratio**: `GOLDEN_X/Y = ±(2/φ − 1) = ±0.236` → 38.2 % / 61.8 % of the frame (`GOLDEN_FRACTIONS`, `frame_fraction`). It used to be ±1/φ = ±0.618 (19 %/81 %, near the edges) — fixed; the visualizer takes the constants from the simulator, so the grid got fixed without edits to `visualizer/`.
- **Portrait** (`simulator/framing.py`): `SHOTS` presets — `close_up` "face + shoulders" (face ≈ 42 % of the frame height, bottom — mid-chest) and `medium` "waist up" (≈ 29 %); the proportions are derived from anthropometry (`HEAD_HEIGHT_M` 0.23, etc.). `PortraitPlanner.plan()` → `PortraitPlan`: distance = max(ideal, limit), where the limit is `PORTRAIT_MIN_DISTANCE_M` = 0.5 m with `prefer_close=True` (author's decision of 01.11.2026: for the sake of the portrait the drone may fly closer; 0.5 is an engineering value, selfie distance) or the general safe `MIN_SAFE_DISTANCE_M` = 1.2 m (confirmed by the author) with `prefer_close=False`; the plan is flagged `below_safe_distance`. The Neo 2 camera is 4:3 only (author), `NEO2_CAMERA_4_3` (FOV ≈ 72.3°, not confirmed), `PortraitPlanner.for_neo2()`. The camera at the current azimuth is +0.10 m above the eyes, heading `look_at_yaw`, tilt such that the face center lies at the plan's `face_v`; if the downward tilt exceeds the observed camera travel (21.2°, `motion_limits`), the camera descends to eye level. The plan report: achieved shot size, required crop `zoom_required`, `feasible` (≤ `MAX_DIGITAL_ZOOM` = 2×: 4K → 1080p). **Fact**: at FOV 70° and 1.2 m the face takes ~14 % of the frame height; "face + shoulders" requires 0.39 m (0.38 in 4:3), "waist up" — 0.57 m (0.55); with the 0.5 m limit "waist up" needs no crop, "face + shoulders" — a ~1.3× crop. The approach is `PortraitApproach` (straight line, smoothstep), `CinematicController.start_portrait()`.
- **"The hand does not cover the face"** (`FaceOcclusionGuard`, face/hand bboxes in [0, 1]): if ≥ 25 % of the face area is covered for 15 consecutive frames → `occluded` (`frame_ok=False`, action `hold` — we do not continue the portrait move, recording is NOT interrupted); clearing < 10 % for 10 frames (hysteresis). A persistent occlusion of 45 frames outside a gesture → a single `reposition` (camera to the left if the hand is to the right of the face center, otherwise to the right), then a cooldown of 90 frames. During a gesture (`gesture_active`) and for 15 frames after it we do not touch the camera. On `reposition`, `CinematicController.observe_frame()` starts `start_sweep(from_current=True, radius=None, arc=±20°)` (no jump), only if the drone is free. Helpers: `face_bbox_from_pose` (pose points 0–10 + margins), `hand_bbox_from_landmarks`.
- **Real limits** (`simulator/motion_limits.py`, recomputed by `tools/neo2_motion_limits.py --python` from `data/neo2`): `NEO2_NEAR_PERSON` (p95 of clips near a person: v_h 1.5 m/s, v_v 0.5, a_h 1.0 m/s², a_v 0.4, body tilt 5.8°; rotations from flight/p95: yaw 116.9 °/s, camera 68.1 °/s, camera tilt −30.7…+21.2° downward), `NEO2_FLIGHT_P95`, `NEO2_FLIGHT_P99`. `MotionLimits.min_duration_line/arc` stretch the move duration to the profile peaks (smoothstep: 1.5·L/T, 6·L/T²; centripetal v²/r; camera angular velocity). `CinematicController(drone, limits=...)`; without `limits` the behavior is as before (MobileNode, visualizer). `tests/test_motion_limits.py` checks the constants against the CSVs.
- ⚠️ Everything is on synthetics/geometry; not verified on a camera. The real Neo 2 FOV is not confirmed (≈72° from `.3.2.15.1`?). `MobileNode`/`visualizer` do not use the portrait and the guard (parallel edits).

### Hand gestures per GESTURES_SPEC.md (01.11.2026) — how it works
- Module `vision_engine/gesture_detector.py`: `GestureDetector.detect(hands, pose=None)`; all thresholds are class constants with comments; the check flags of the triggered gesture are in `last_gesture_info`, and `VisionProcessor` adds them to the result.
- Body pose (33 points, `vision_engine/pose_landmarks.py`) is needed for: "left hand raised" (COMMAND and all gestures with the left fist; without pose — as before + `arm_raised_verified: False`), "above the head" for ROCKET (without pose — a rise of ≥ 0.2 of the frame), the wrist z for ORBIT depth (optional).
- DRONY — a flat palm (fingers extended and together, axis ≤ 60° from the horizontal) + movement toward the fist ONLY diagonally at 15–75° over a 20-frame window (a horizontal/vertical sweep does not count, author's decision item 6). ROCKET — a flat palm "flat like an airplane wing" (fingers together, the spread is computed in 3D when z is available), palm down or toward the camera (05.11.2026, item 9; palm to the sky is the old mistake, not ROCKET, item 5), a vertical path from the chest above the nose, and at the top the hand axis ≥ 60° from the horizontal (fingers up / at the drone; an "airplane wing" at the top is a DRONY sweep — it fired ROCKET twice on the real clip); flags `palm_down_verified`, `palm_orientation`, `height_verified`. ORBIT — a circle in the horizontal plane by (x, depth); depth by hand size (f = 0.8) and/or pose z, each only with SNR ≥ 2; since 06.11.2026 the image-plane check works at any viewing angle (the trajectory is aligned to its principal axes, so the flat ellipse of a horizontal circle seen from a low camera counts; figure-eights and random loops are rejected by the tangent-turn and steady-angle checks), and a hand lost / finger mis-read for ≤ 10 frames does not restart it. Command mode: COMMAND_MODE_ENTERED carries a `feedback` (LED blink) for the drone; a command recognized ≤ 0.7 s before COMMAND_READY is executed right after it (`EARLY_COMMAND_BUFFER_SECONDS`, the author decides). FOLLOW (05.11.2026, item 8) — the raised left fist + the right fist at the same level (|Δy| ≤ 0.3 torso with pose / 2 hand sizes without) and on the other side (|Δx| ≥ 0.4 torso / 3 hand sizes) for ≥ 30 fist frames inside the last 40, with a tolerance of 10 consecutive frames for the hand disappearing / mis-read (a flickering fist does not accumulate); symmetric by design, so it also fires with swapped hand sides. Cooldown of 15 frames for repeats. Detailed thresholds and false-positive statistics are in `MEMORY.md`.

### SineControl (Stage 4, redone on 01.11.2026 by the author's decision) — how it works
- Module `vision_engine/sine_control.py` (numpy only). Input — 33 MediaPipe Pose points: ndarray (33, 3|4) (x right, y down, z depth, visibility) or `LandmarkData`.
- ONE "sit down" signal: a state machine IDLE → SIDEWAYS (sideways, 8 frames) → ARM_FORWARD (arm forward at shoulder level, 8 frames) → ARM_DOWN (the same arm down, 8 frames) → CONFIRMING (up to 15 frames we wait for a squat: present → confidence 0.95, absent → 0.75) → COOLDOWN 90 frames. Timeout between steps 60 frames + hold; walking resets; a squat/turn/lowered arm alone is not a command.
- Integration: `VisionProcessor.process(..., pose_input=...)` → `{'intent_name': 'EXECUTE_SINE_LAND', 'gesture': 'SINE_LAND', 'source': 'pose', 'command': 'LAND', 'confidence', 'squat', 'arm'}`. A COMMAND fist shown by a confident hand (`LandmarkData.confidence >= 0.6` or a legacy string) pauses the state machine (a frame without pose) — since 05.11.2026 a merely visible hand does not (hands are visible in 92 % of real frames), confirmed by the author 06.11.2026 (item 10: "sit down" is the long-range emergency signal, a visible hand must not block it); a command executed by the hand resets it. Walking filter: the ankle term counts only visible ankles (06.11.2026: with the camera on the ground the feet were out of frame and the extrapolated ankles jumped in the squat, losing the second signal on the clip).
- Landing with confirmation (author's decisions item 7 and the chat of 01.11.2026): `vision_engine/land_confirm.py` — `LandConfirmation` (a shared state machine for `MobileNode` and `MobileAppManager`): `EXECUTE_SINE_LAND` is accepted in ANY mode (including FOLLOW — by the author's observation the drone does not read the palm there) → `LAND_PENDING` (the drone hovers; an active ROCKET/ORBIT/FOLLOW is interrupted and is not resumed after cancellation) → the person holds the final pose (`SineControl.land_pose_held()`: sideways + the same arm lowered; a squat does not interfere) for `CONFIRM_SECONDS = 3.0` s (author) → `SET_ACTION LAND` (with `keep_recording: True` — do not interrupt recording) by the same path as the fail-safe (`land_command`, thrust `landing_thrust`) → `LANDING` → near the ground (`z ≤ 0.05`) `LANDED` (thrust 0). Cancellation before descent: the cancel gesture is a WITHDRAWN left fist (shown and then lowered/unclenched, `left_fist_withdrawn`, author); as a safety net — leaving the pose / pose lost for longer than `POSE_GRACE_SECONDS = 0.5` s (`pose_left`/`pose_lost`), a hand command gesture (`hand_gesture`), a wait limit of 6 s (`timeout`). After the descent starts, gestures and repeated signals are ignored; a repeated signal during the wait does not touch the timer. Events are in `node.land_events` / `app.land_events`.
- Command mode (author's decision, chat of 01.11.2026): after the 3 s fist, if there was no signal from the right hand and the fist has been withdrawn for longer than `VisionProcessor.COMMAND_FIST_RELEASE_SECONDS = 1.0` s — cancellation: `COMMAND_READY → IDLE`, intent `COMMAND_MODE_CANCELLED`; `MobileAppManager`/`MobileNode` exit COMMAND_MODE.
- Not done: verification on real MediaPipe (the adapter `pose_array_from_mediapipe` and the lazy `create_pose_landmarker` are written, never run on a camera); the real Neo 2 landing command (SDK unavailable — `SET_ACTION LAND` remains a command of our protocol).

### Session of 01.11.2026 — protocol, profiles, fail-safe (branch `feat/protocol-profiles`)
- ✅ `protocol.py`: v2 frame (`0xAA56`) with src/dst "type/number" addresses; the v1 frame (`0xAA55`) is byte-for-byte the same; `unpack()` accepts both and does not crash on truncated data; `split_stream()` parses a stream with garbage
- ✅ `addressing.py`: `Address`, `DeviceType` (own numbering: 1 phone, 2 flight controller, 3 Neo 2, 4 simulator, 5 PC…), `RoutingTable.from_json()` (`profiles/routes.json`: exact address → whole type → default)
- ✅ `device_profile.py` + `profiles/neo2.json`, `profiles/fpv_f405.json`: capability flags, address, charge thresholds, sources and a list of unverified items; strict validation (`ProfileError`)
- ✅ `failsafe.py`: `BatteryFailSafe` — ORBIT/ROCKET forbidden below `dangerous_mode_min_percent` (latch + hysteresis), LOW → WARN, CRITICAL → LAND, missing/stale telemetry → UNKNOWN and dangerous modes forbidden; % estimate from cell voltage
- ✅ `MobileNode(profile=...)`: blocks EXECUTE_ORBIT/ROCKET, interrupts an active dangerous mode when the charge drops, state `FAILSAFE_LAND` at critical; without a profile the behavior is as before
- ✅ `MobileTransmitter`/`DroneReceiver`/`NetworkController` — optional addresses; the receiver drops foreign frames
- ✅ `payloads.BatteryStatusPayload` + `CMD_BATTERY_STATUS = 0x20`
- ✅ (06.11.2026) `payloads.FeedbackPayload` + `CMD_FEEDBACK = 0x13`: an indication for the person (COMMAND_READY → LED blink by default), no motion; `MobileTransmitter.pack_feedback()`, `MobileNode` forwards `VisionProcessor`'s `feedback` on COMMAND_MODE_ENTERED. Synthetic only; `MobileAppManager` does not forward it yet; how the Neo 2 would show it is unknown (no SDK)
- ✅ The MSP bridge to Betaflight was implemented on 01.11.2026 in `msp_bridge/` (see the MSP BRIDGE section): battery telemetry MSP_BATTERY_STATE/MSP_ANALOG → `BatteryStatusPayload` / `sensor_data()`; **not verified** on a real board (`msp_bridge_verified_on_hardware: false`)
- ⚠️ Neo 2 data comes from stores/reviews (www.dji.com is unreachable from the environment); the thresholds in % are project policy, not DJI data



### Simulator web visualizer — IMPLEMENTED (01.11.2026, `visualizer/`, see the VISUALIZER section below)

---

## ROADMAP (UPDATED 13.06.2026)

### ✅ Stage 1: Simulator consolidation (DONE)
- [x] Duplication of `simulator/` vs `simulation/` eliminated
- [x] Imports and `sys.path` fixed
- [x] 11/16 tests green
- [x] Inverted heuristics in mediapipe_engine.py fixed
- [x] All import bugs fixed (TypeError, AttributeError, ModuleNotFoundError)

### ✅ Stage 2: Gesture system in the simulator (DONE)
- [x] Implement the custom gesture pipeline — the user's 5 gestures
- [x] Integrate with the FSM (MobileNode / VisionProcessor)
- [x] Write unit tests for each gesture (tests/test_gestures.py — 12 tests)

### ✅ Stage 3: Cinematic composition (DONE)
- [x] Framing algorithm by the rule of thirds + golden ratio (simulator/cinematography.py — CompositionAnalyzer)
- [x] Micro-moves (push-in, pull-out, sweep) — PushIn/PullOut/Sweep classes
- [x] Integration with drone control in the simulator — CinematicController, MobileNode.CINEMATIC_MODE
- [x] Tests (tests/test_cinematography.py — 24 tests, green)
- [x] Demo mode in main.py
- [x] Simulator web visualizer — `visualizer/` (three.js + WebSocket), 01.11.2026
- [x] Fixed the golden ratio (±0.236) and the heading convention in main.py; portrait shots "face + shoulders"/"waist up" with a safe distance and crop; the "hand does not cover the face" rule with hysteresis; trajectory limits from Neo 2 telemetry (`feat/framing-portrait`, 01.11.2026)
- [ ] Portrait and guard in `MobileNode` (CINEMATIC mode) and in the visualizer; verification of FOV and distances on a real Neo 2

### ✅ Stage 4: SineControl (in simulation, 01.11.2026; redone for a single signal by the author's decision)
- [x] "Sit down" state machine: sideways → arm forward → arm down (+squat) → `EXECUTE_SINE_LAND` (`vision_engine/sine_control.py`)
- [x] Step holds, timeouts, reset on walking, cooldown; hand priority (pause) in `VisionProcessor`
- [x] 34 tests on synthetic landmarks (`tests/test_sine_control.py`), generator `tests/synthetic_pose.py`
- [x] Hand gestures aligned with `GESTURES_SPEC.md` (COMMAND by pose, DRONY with motion, ROCKET above the head, ORBIT horizontal, FOLLOW with tolerance) — 69 tests `tests/test_gestures.py`
- [~] Verification on real MediaPipe (Hands + Pose) — **PARTLY VERIFIED 05.11.2026** on one clip of the author (O4 Air Unit Pro, 3-4 m, `data/bench/DJI_20261105095429_0001_D/`): COMMAND, ORBIT, DRONY and the "sit down" signal fire on real landmarks (0 false positives); 06.11.2026: both "sit down" signals found (2/2), ORBIT on the second circle (latency 2.7 s), `tests/test_bench_clip.py` replays the clip in the suite; FOLLOW does not (one hand during the grab), ROCKET was shown with the palm toward the camera. Palm-normal sign and handedness fixed from this clip (issue #5). Still not verified: a second clip, other distances, a phone camera.
- [x] Execution of `EXECUTE_SINE_LAND` in MobileNode/MobileAppManager — landing with confirmation (`vision_engine/land_confirm.py`, 45 tests `tests/test_land_confirm.py`, 01.11.2026, synthetic; the 3 s and cancellation by a withdrawn fist are the author's decisions)
- [x] Second round of the author's decisions (items 5–7): ROCKET palm down "flat like an airplane wing", DRONY diagonal only — `tests/test_gestures.py` 76

- [x] Test bench on real video `bench/` (extract → replay → metrics → tune), 01.11.2026 — see the BENCH section
- [~] Verification on real MediaPipe (Hands + Pose) — first clip run on the author's Mac 05.11.2026 (`data/bench/DJI_20261105095429_0001_D/`, see Stage 4 and the BENCH section); more clips are needed (issue #2)
- [ ] Execution of `EXECUTE_SINE_LAND` in MobileNode/MobileAppManager (waiting for the author's decision)

### 🟡 Stage 5: Hardware bridge (started 01.11.2026)
- [x] Addressed protocol v2 + JSON routing table (`communication_real_world/addressing.py`, `profiles/routes.json`)
- [x] Device profiles `profiles/neo2.json`, `profiles/fpv_f405.json` + battery fail-safe (`failsafe.py`)
- [x] MSP bridge to SpeedyBee F405 AIO / Betaflight 2025.12.1 (MSP API 1.47; compatible with 4.5.2 / 1.46) — `msp_bridge/`: v1/v2 codec, telemetry in SI, MSP_SET_RAW_RC at 50 Hz in MSP OVERRIDE mode, flight controller simulator, 44 tests (01.11.2026, in simulation)
- [x] Flight envelope for the whoop: calculation + one config + simulator + tests (`docs/research/flight_envelope.md`, `simulator/envelope.py`, 07.11.2026; simulation only); bridge got the optional `roll_pitch_limit`
- [x] Desk-test guide `docs/betaflight/desk_test.md` + the checklist mode `python3 -m msp_bridge.bench --port … --checklist --report …` (06.11.2026; run only against the simulator, incl. pyserial over a pseudo-terminal)
- [ ] Verification of the bridge on a real board on a bench without propellers (issue #1) — the author runs the guide: USB quick check, then a USB-UART adapter on UART4/UART6 with the Configurator open
- [~] Path B onboard service `src/onboard/` (07.11.2026): camera → MediaPipe → `GestureDemo` → bounded roll/pitch/yaw manoeuvres → `msp_bridge`; watchdogs (command, camera, MSP-loop stall, systemd), arm-locked ground web page, systemd unit, idempotent `install.sh`; guide `docs/path_b_setup.md`, facts `docs/research/onboard_computer.md`. Tested only against the flight controller simulator and fake cameras — **not verified on a board**
- [ ] Connection to a real Neo 2 via the DJI Mobile SDK — **blocker**: Neo/Neo 2 are not supported in SDK V5 (see MEMORY.md)
- [~] Path A command link phone → ELRS → Betaflight (07.11.2026): research `docs/research/phone_to_drone_link.md` + `src/crsf/` + Kotlin codec, synthetic tests only; next: ESP32-S3 bridge firmware, props-off trainer takeover test (see the CRSF section below)
- [~] Port the gesture pipeline to the phone (MediaPipe) — path A prototype 06.11.2026: MediaPipe runs ON THE PHONE (`android/`), the gesture logic stays in Python on the laptop (`bench.receive`); builds and passes unit tests, **not verified on a device**. Porting the gesture logic itself to Kotlin is a separate task.

---

## ANDROID (`android/`) — path A prototype (06.11.2026, issues #8/#9)
- **What it is:** a Kotlin app that captures the phone's OWN screen (DJI Fly showing the live view shared by Goggles 3) with MediaProjection, or the phone camera, runs MediaPipe HandLandmarker + PoseLandmarker on the phone and sends the landmarks over UDP to `python3 -m bench.receive` on the laptop, which runs the unchanged `vision_engine` and answers with the FSM state and "DRONE WOULD RECEIVE". Measures capture/processing fps, inference time, round trip; has a stopwatch screen for the glass-to-glass method of #8; detects black frames (FLAG_SECURE) and reports them without bypassing.
- **Rules:** no DJI code, no interaction with DJI Fly beyond what is on the screen, no commands to a drone. Wire protocol `gcc.link/1` is documented in `src/bench/receive.py`; constants shared with Python (model pins, link version) are checked by `tests/test_phone_receiver.py`.
- **Build:** `cd android && ./gradlew :app:assembleDebug` (needs Google Maven); CI artifact from `.github/workflows/android.yml`. Install steps for a non-developer: `android/README.md`.
- **Crop to the video area (07.11.2026):** off / manual (percent per edge) / auto (uniform dark bars, about once a second); applied on the phone before MediaPipe, changeable while running; the header carries the cropped size, `extract.crop` and `captured_width/height`; `bench.receive` logs a geometry change and starts a new `--record` file. Preview = last full DJI Fly frame with the crop box (frozen while the app itself is in front).
- **Status:** builds, JVM unit tests and lint pass; NOT verified on a phone, with DJI Fly or with Goggles 3 (see MEMORY.md, sessions 06–07.11.2026).

## CRSF / ELRS LINK (`crsf/`) — path A commands (07.11.2026)
- **What it is:** stdlib-only. `protocol.py` CRSF codec (CRC8 0xD5 + command CRC 0xBA, 0x16 RC channels, µs↔ticks with 1500 → 992 and 988 → 173 like EdgeTX, Betaflight decode `0.62477120195241·t + 881`, 0x14 link stats, 0x21 flight mode, 0x32 commands, 0x3A.0x10 timing correction, resynchronising stream parser). `rates.py` Betaflight ACTUAL rates + ANGLE tilt inverted (author's rates in `profiles/fpv_f405.json` → `betaflight_rates`). `link.py` `CrsfRcController` (setpoints in degrees / deg/s → 16-channel frames). `gesture_rc.py` `GestureRcAdapter` (gesture intents → stick programs, `make_link(profile, limits)`). `trainer.py` SBUS + ELRS Backpack 0x0383 encoders (4 sticks only). `test_vectors.json` shared with `android/app/src/test/resources/crsf_test_vectors.json` (a test checks they are identical).
- **Safety (same scheme as msp_bridge):** CH5/AUX1 (ELRS arm channel) and the profile's ARM channel are pinned at `disarm_us` 1000 in every frame and can never be configured; a status byte may not carry ARMED; tilt/yaw limits physical (default `NEO2_NEAR_PERSON` 5.8° / 68.1 deg/s); throttle not controlled unless hover/window/fail-safe are given; slew limits; watchdog 0.5 s → neutral frames keep coming; sticks move only while 0x21 says `ANGL` (fresh < 1 s) and uplink LQ ≥ 70 % (explicit `require_flight_modes=None, min_link_quality=None` for a path without telemetry). LAND on path A = sticks neutral, the pilot lands.
- **Recommended hardware route:** EdgeTX trainer input on a pilot switch (stick mode / TRx mixes, never "Chans"), via the ELRS Backpack trainer input or SBUS into an AUX port; an ESP32-S3 bridge between phone and radio side (firmware not written). Details and sources: `docs/research/phone_to_drone_link.md`.
- **Run:** `cd src && PYTHONPATH=. python3 tests/test_crsf.py` (56). Kotlin: `CrsfTest` (13) in `android/` (CI).
- **Not verified:** anything on a radio, module, receiver or FC; the adapter's manoeuvres are open loop.

## ONBOARD (`onboard/`) — path B service on the Radxa ZERO 3W (07.11.2026)
- **Run:** on the board `systemctl status gesture-cine-onboard` (installed by `src/onboard/deploy/install.sh`, guide `docs/path_b_setup.md`); on a PC without hardware `cd src && PYTHONPATH=. python3 -m onboard --config /nonexistent --sim 2026.6` → http://127.0.0.1:8080/. Speed: `python -m onboard.measure`.
- **Flow:** camera thread (`camera.py`: GStreamer CSI or V4L2 USB, cv2 lazily) → `recognizer.py` (`bench.extract.MediaPipeLandmarkers` from pre-installed models, no download on board → `demo_webcam.GestureDemo`) → `maneuvers.py` (intent → setpoint, roll/pitch/yaw only, clipped, time-limited) → `service.py` MSP loop at 200 Hz (`MspBridge.run_cycle`, `RcOverride` at 50 Hz).
- **Config:** one JSON file `/etc/gesture-cine/onboard.json` (`config.py`: defaults, unknown keys are errors, `HARD_CAPS`, mask may not contain throttle/ARM/override switch, `EDITABLE_KEYS` for the web page). Default mode `observe` (centred sticks).
- **Safety:** loss policy `auto` (STOP on MSP API ≥ 1.48, NEUTRAL_HOLD below); `active` needs API ≥ 1.48, armed, MSP OVERRIDE on, fresh telemetry, camera OK, battery OK; settings locked while armed (latched until a fresh DISARMED); `LoopWatchdog` exits the process after a 2 s MSP-loop stall; systemd `Type=notify`, `WatchdogSec=5`, `Restart=always`. Never sends `MSP_SET_ARMING_DISABLED`; no frames or GPS coordinates on disk or in status.
- **Tests:** `tests/test_onboard.py` (45) — fake serial port = `LoopbackTransport` + `FlightControllerSim` (2025.12 and 2026.6), fake cameras/recognizers, fake clock. Status: **not verified on hardware**.

## VISUALIZER (`visualizer/`) — simulator web visualizer
- **What it is:** a three.js page (0.187.0, MIT, installed from npm) draws the drone, the trajectory flown, the plan of the active move, the human target, the camera field of view and the composition grid (thirds + golden ratio), plus an inset "drone camera view" with the same grid and a target marker. The state is streamed by a Python server over WebSocket.
- **Contents:** `visualizer/server.py` (asyncio: HTTP static files + WebSocket `/ws`, CLI), `visualizer/sim_bridge.py` (a wrapper over `Drone`, `CinematicController`, `CompositionAnalyzer`; state snapshots; commands), `visualizer/protocol.py` (RFC 6455 on stdlib), `visualizer/static/` (index.html, app.js, style.css), `visualizer/package.json` + lock (`node_modules/` is in .gitignore).
- **Run:** once `cd visualizer && npm install`; then from `src/`: `PYTHONPATH=. python3 -m visualizer.server` → http://127.0.0.1:8765. Flags: `--demo` (the main.py schedule on first connection), `--framing thirds_left|golden_right|...`, `--target X Y Z`, `--start X Y Z`, `--fps`, `--port`, `--host`.
- **Commands from the browser** (JSON `{"cmd": ...}` over WebSocket): `push_in`, `pull_out`, `sweep`, `demo`, `stop`, `pause` / `resume` / `toggle_pause`, `reset`, `set_framing`, `set_target`, `set_drone`. The server sends `hello` (config + trail + plan + state), then `state` every frame, `plan` when the move changes, `ack`/`error` for commands.
- **Motion model:** kinematic, along the `CinematicController` trajectories (like the demo in `main.py`); the `Drone.update()` physics is NOT used. The heading (yaw) and gimbal tilt (pitch) are computed analytically so that the target falls in the center or at a thirds/golden intersection; the projection and scores go through `CompositionAnalyzer`, so with "thirds" framing the thirds score = 1.0.
- **Composition grid** is taken from the simulator constants (`THIRDS_*`, `GOLDEN_*`), nothing is duplicated. The golden constants were fixed on 01.11.2026 (`feat/framing-portrait`): ±0.236 = 38.2 %/61.8 % of the frame — the grid and the `golden_*` framing in the browser became correct without edits to `visualizer/`. The `DEMO_SCHEDULE` no longer matches `main.py` (there the moves go sequentially with Neo 2 limits) — the visualizer was not touched (parallel edits).
- **Dependencies:** Python — stdlib + numpy only; browser — three.js from npm via an import map (no bundler).
- **Tests:** `PYTHONPATH=. python3 tests/test_visualizer.py` — 34 unit tests (protocol, gimbal geometry, bridge, HTTP/WS server on raw sockets; neither a browser nor npm is needed).

## BENCH (`bench/`) — a test bench for gestures on REAL video (01.11.2026)

**Why.** All thresholds of `GestureDetector` and `SineControlConfig` were chosen on synthetics. The bench runs real clips (DJI Neo 2 and any others) through the same logic offline, compares with the author's labels and tunes the thresholds. `vision_engine/` is only imported by the bench (constants are set on instances, the code is not changed). Video does not go into the repository — only landmarks, labels and reports.

**Contents** (`src/bench/`, core — numpy + stdlib; `cv2`, `mediapipe`, `matplotlib` — lazily, with a clear error):
- `models.py` — a registry of MediaPipe Tasks models: official Google URLs (`storage.googleapis.com/mediapipe-models/…`), size and SHA-256 recorded from the actual download on 01.11.2026 (matched the MD5 from the GCS headers); download to a temporary file → verification → rename; a broken file is deleted.
- `extract.py` — video → `*.landmarks.jsonl` (+ a long CSV): HandLandmarker (21 points, handedness + score, up to 2 hands) and PoseLandmarker (33 points, visibility, presence), VIDEO mode (with tracking) or IMAGE, frame step `--step`, frame downscaling `--max-side`, option `--hand-crop` (hands are searched in a crop around the person by pose at the source resolution — for long distances), window `--start/--end`. Frame time = index/fps (like `t_s` in the telemetry CSV).
- `landmarks.py` — the file schema (`bench.landmarks/1`): a header (file name without path, fps, size, parameters, models with sha256, camera) + a line per frame.
- `camera.py` — HFOV ↔ focal length in px ↔ `ORBIT_FOCAL_NORMALIZED` (= 1/(2·tan(HFOV/2)); 0.8 in the code ≈ 64°). For Neo 2 at width 3840 an **assumption** is applied: the metadata field `.3.2.15.1` = 2052.4 px (clip 0094, 4:3) → HFOV ≈ 86°; the meaning of the field is not confirmed, and it is unknown for 16:9 — everything is marked in the header (`source: assumption:.3.2.15`), overridable by `--hfov`/`--focal-px`.
- `telemetry.py` — anonymized CSVs `data/neo2` (`frame`, `t_s`, altitude, NED velocity, body/camera angles, ISO…) → matching to a frame (exactly by `frame`, otherwise the nearest `t_s`); the clip is found by the id `DJI_YYYYMMDDhhmmss_NNNN_D` in the name.
- `replay.py` — landmarks → three engines on the same input: `detector` (raw `GestureDetector.detect`), `sine` (raw `SineControl.update`), `processor` (the production FSM `VisionProcessor`). A per-frame log: presence/size/palm center/hand flags, `left_fist_raised`, the DRONY window (displacement, angle, straightness, approach to the fist), ORBIT (points, rotation in the image plane, depth range, smoothness), ROCKET (rise, frames), FOLLOW (frames, grace), COMMAND hold, SineControl predicates and state, FSM state, telemetry `tele_*`. Events are grouped by start (`--merge-gap`).
  Two important tricks: (1) `GestureDetector` counts the 3 s of COMMAND by `time.time()` — the bench replaces `time` inside the module with the frame clock (`FrameClock`); (2) hand side: by default from the nearest pose wrist (`--side-source pose`), without pose — the MediaPipe label AS IS. **Verified 05.11.2026** on the O4 Pro clip: the label agreed with the pose side in 93 % of hands (3551/3812), i.e. the "mirrored selfie" swap from the MediaPipe docs is NOT needed for a drone camera facing the person; `--side-source label-swapped` is kept for cameras that mirror.
- `labels.py` — labels: `ORBIT 12.3-15.1  # comment`, `SINE_LAND 1:02-1:08`, CSV; English synonyms (fist/airplane/rise/compass/grab/sit_down). `metrics.py` — recall by intervals, precision by events (duplicates separately), latency (first trigger − interval start), confusion matrix, **false landings as a separate row**; markdown report. `plots.py` — feature plots with interval shading and event marks, precision/recall.
- `tune.py` — a JSON grid `{"detector": {…}, "sine": {…}}`, strategies `grid` (full enumeration, random sampling for a large grid) and `coordinate` (one parameter at a time); the objective function is lexicographic: false landings → 0, then max recall (macro), then fewer other false triggers, then latency, then fewer changed constants. It prints a suggestion "constant = new  # was old". **It does not change the code.**
- `synthetic_clip.py` + `python3 -m bench demo` — a synthetic clip (all gestures + "sit down" + negatives: walking, waving, standing sideways) through the whole pipeline — a self-check without MediaPipe.

**Verified (cloud, 01.11.2026):** 43 tests `tests/test_bench.py` without MediaPipe (mocks of the frame source and detectors, a fake model loader, synthetics: all 9 intervals found by all engines, 0 false, tune sets "loose" SineControl thresholds with a false landing lower than the current ones); end-to-end with real `mediapipe 1.2.0` on CPU: the models downloaded and passed SHA-256, a synthetic video without people → 0 detections, 26 frames/s at 640×360; a photo of a person (grace_hopper.jpg from matplotlib) → pose (33, 5) found in all frames, no hands (there are none in the frame). **Verified 05.11.2026 on the author's Mac (Cowork VM, aarch64 Ubuntu 22.04, Python 3.10, mediapipe 1.2.2 from PyPI):** `extract` on a real 1440x1080 100 fps O4 Pro clip at 16-18 frames/s with `--step 3 --hand-crop --max-side 0`; without `--hand-crop` zero hands at 3-4 m. Models: `storage.googleapis.com` was unreachable from both the Mac VM and the cloud (proxy 403) — the files were taken from a public GitHub mirror (Git LFS) and matched the pinned SHA-256; put them in a directory and pass `--model-dir`. The VM lacked `libEGL.so.1`/`libGLESv2.so.2` (apt blocked): empty stub libraries built with gcc from the undefined symbols of `libmediapipe.so` and `LD_LIBRARY_PATH` were enough for CPU inference. Background processes die at the end of each `device_bash` call, so the clip was extracted in three `--start/--end` segments and the JSONL files concatenated (frame indices are absolute). **Not verified:** a native macOS install, speed at 4K.

### Instructions for the author: running your own clips on the Mac
1. Environment (once), Python 3.11/3.12 (wheels of mediapipe may be missing for the very latest Python versions — not verified on the Mac):
   ```
   cd src && python3 -m venv .venv && source .venv/bin/activate
   pip install numpy mediapipe opencv-python matplotlib
   PYTHONPATH=. python3 -m bench models --pose full      # will download hand_landmarker + pose_landmarker_full to ~/.cache/gesture-cine-control/mediapipe and verify SHA-256
   PYTHONPATH=. python3 -m bench demo --out-dir bench_out/demo   # self-check without video: report.md, plots, tune.md
   ```
2. Extracting landmarks (the video stays on disk, we do not put it in the repository):
   ```
   PYTHONPATH=. python3 -m bench extract "/path/Drone/DJI_20260405101000_0098_D.MP4" --out bench_out/DJI_20260405101000_0098_D.landmarks.jsonl
   ```
   Useful flags: `--max-side 1280 --step 2` — a quick draft pass; `--max-side 0 --hand-crop` — for long distances (a hand on 4K at 10 m takes tens of pixels, frame downscaling "eats" it); `--pose lite|heavy`; `--start/--end` seconds; `--hfov` if the field of view is known. Neo 2 camera: by default the assumption of a 2052.4 px focal length is applied (see above) — better to measure the HFOV and pass it explicitly.
3. Labeling: next to it create `bench_out/DJI_20260405101000_0098_D.labels.txt`, one line per gesture, time from the start of the clip (from the player): `ORBIT 12.3-15.1`, `DRONY 0:41.5-0:43.0`, `SINE_LAND 1:02-1:08`. The start is when the gesture begins, the end is when it is finished. A clip without commands — an empty file (or the line `negative`). A draft from events: `python3 -m bench replay … --labels-template draft.txt` (all lines are commented out — check against the video).
4. Running a single clip with a plot and a report (telemetry from `data/neo2` is picked up by the clip id):
   ```
   PYTHONPATH=. python3 -m bench replay bench_out/DJI_20260405101000_0098_D.landmarks.jsonl --report bench_out/0098.md --plot bench_out/0098.png --csv bench_out/0098.csv
   ```
   Summary over several clips: `python3 -m bench metrics --clip a.landmarks.jsonl --clip b.landmarks.jsonl --out-dir bench_out/report --plots`.
5. Threshold tuning — a grid in JSON (constant names are from `GestureDetector` and `SineControlConfig`), for example `{"detector": {"ORBIT_MAX_ROUNDNESS": [0.35, 0.45, 0.6], "DRONY_MIN_PATH_RATIO": [1.0, 1.5]}, "sine": {"arm_forward_min_reach": [0.6, 0.8]}}`:
   ```
   PYTHONPATH=. python3 -m bench tune --grid grid.json --clip … --clip … --report bench_out/tune.md
   ```
   The result is a suggestion of constants; transfer them into the code manually (and run `tests/test_gestures.py`, `tests/test_sine_control.py`).
6. What to send (a commit into `data/bench/<clip id>/` or a PR): `*.landmarks.jsonl`, `*.labels.txt`, `report.md`/`tune.md`, PNG plots. **Do not send** video, SRT, full telemetry CSVs. The landmarks contain no frames and no GPS coordinates; the file name contains the shooting date (as with the CSV) — rename it if you wish.

### Test clip shooting scenario
- Each gesture 5–10 repetitions: COMMAND (left fist raised, 3 s) separately and as the entry into each command; DRONY (a flat palm "flat like an airplane wing" diagonally toward the fist); ROCKET (fingers toward the drone, from the chest vertically above the head — palm down or toward the camera); ORBIT ("stirring a pot" next to the fist, 1–2 turns, in both directions); FOLLOW (the right fist raised to the level of the left one, mirrored, hold for 1 s; since 05.11.2026 — no wrist grab). Lower your hands for 2–3 s between repetitions — otherwise adjacent repetitions merge.
- "Sit down" (SineControl): turn sideways → **a pause of ~1 s** (the turn itself changes the visible distance between the ankles and counts as "walking" — the state machine resets until the 10-frame window clears) → arm forward at shoulder level → arm down → squat (and a variant without a squat). Repeat with the left and right arm, with both sides toward the drone.
- Distances: 2–3 m, 5 m, 8–10 m (at 10 m the hands may not be readable — that is exactly what needs to be measured); drone height 1.5–3 m, camera on the person. Background: a plain wall, bushes/trees, backlight; lighting: day, overcast, twilight. Clothing with long and short sleeves.
- Negative clips (mandatory, for false triggers): walking toward and away from the drone, waving arms (greeting), talking on the phone, stretching, squatting without turning, turning sideways without the arm, a raised open palm (the DJI "stop" gesture), two people in the frame.
- Shoot 4K 30 fps; turn EIS off for gyro data (with EIS normal there are no quaternions in `djmd`); turn SRT on — then the telemetry is more accurate. One clip = one series (easier to label). Name the files like DJI — the bench will find the telemetry by id.

## MSP BRIDGE (`msp_bridge/`) — a bridge to the SpeedyBee F405 AIO flight controller (Betaflight)
- **What it is:** a stdlib-only package (pyserial is imported lazily and is needed only for a real port). `codec.py` — MSP v1 frames (`$M`, xor) and v2 (`$X`, crc8 DVB-S2 0xD5), v2-over-v1, jumbo from the flight controller, a byte-by-byte stream decoder with resynchronization on garbage/a false `$M<` and a reset of an unfinished frame by timeout. `messages.py` — message numbers and formats with conversion to SI (V, A, m, m/s, degrees/radians). `transport.py` — `SerialTransport`, `LoopbackTransport` (a pair, noise injection, disconnect). `control.py` — `RcOverride`: MSP_SET_RAW_RC 50 Hz, a mask like `msp_override_channels_mask`, stick rate limiters (1000 µs/s roll/pitch/yaw, 500 throttle), a command source watchdog, `ArmGuard`. `fc_sim.py` — the author's flight controller simulator that answers MSP. `bridge.py` — `MspBridge`: handshake, scheduled telemetry, `verify_override_setup()`, `battery_payload()` → `BatteryStatusPayload`, `sensor_data()` → a dictionary for `MobileNode`. `bench.py` — bench check.
- **Run:** tests `PYTHONPATH=. python3 tests/test_msp_bridge.py` (44); bench without hardware `PYTHONPATH=. python3 -m msp_bridge.bench --sim --stream 2`; with a board `… --port /dev/ttyUSB0 [--stream 5]`. The override configuration is from `profiles/fpv_f405.json` → `msp` (`OverrideConfig.from_profile`).
- **Checked against the Betaflight sources** (github.com/betaflight/betaflight, branch `2025.12-maintenance` — the author's firmware 2025.12.1 / MSP API 1.47; the differences of `4.5-maintenance` / 1.46 are accounted for): `src/main/msp/msp_protocol.h` (numbers), `msp.c` (formats of STATUS/STATUS_EX, ATTITUDE, ALTITUDE, ANALOG, BATTERY_STATE, RAW_GPS, RC, RX_CONFIG, RX_MAP, MODE_RANGES, BOXIDS, SET_RAW_RC, SET_ARMING_DISABLED, MSP2_COMMON_SERIAL_CONFIG), `msp_serial.c` (frame state machine, jumbo), `msp_box.c` (permanentId, pages of 32, packFlightModeFlags), `common/crc.c|h` (crc8 0xD5), `rx/msp.c`, `rx/msp_override.c`, `rx/rx.c` (parseRcChannels, readRxChannelsApplyRanges), `fc/rc_controls.h`, `fc/runtime_config.h`, `fc/rc_modes.h`, `config/config.c` (validateAndFixConfig), `fc/tasks.c` (SERIAL 100 Hz, RX 33 Hz), `io/serial.h`, `config/feature.h`; the board config `github.com/betaflight/config` branch `2025.12-config` `configs/SPEEDYBEEF405AIO/config.h`; the official guide `docs/wiki/guides/current/MSP-Companion-Computer-Control.md` from the repository `betaflight/betaflight.com` (the betaflight.com site is unreachable from the environment — the page source on GitHub was read).
- **Facts on which safety depends (by sources):**
  1. The SET_RAW_RC frame is N × u16 µs in the order of the **receiver** channels (`map`, for the author AETR1234: roll, pitch, throttle, yaw, AUX1…), up to 18 channels; in override the values are clamped to `rx_min_usec..rx_max_usec` (885..2115 in the dump). **MSP_RC returns a different order** — rcData: ROLL, PITCH, YAW, THROTTLE, AUX… (`rc_controls.h`).
  2. Only the channels in the mask are overridden, and only while the MSP OVERRIDE mode (permanentId 50) is active; on `save` the flight controller strips the bit of the switch's own channel from the mask, and with mask 0 it removes the mode (`config.c`).
  3. Channels not passed in the frame are zeroed → after clamping 885 µs (`rx/msp.c` + `msp_override.c`). Therefore the frame always contains all channels up to the highest mask bit (`OverrideConfig` checks this), and the bridge must stream **before** the switch is turned on.
  4. **When sending stops, the 4.5.x / 2025.12.x flight controller holds the last MSP values indefinitely** (guide: "held indefinitely… Verified on 4.5.2"); the channels are returned to the transmitter only by the pilot's MSP OVERRIDE switch. Since 2026.6 — returned after 300 ms (`RX_MSP_RC_FRAME_FRESH_MS`). Therefore on loss of the command source `RcOverride` sends a **neutral frame and keeps sending it** (`NEUTRAL_HOLD`, the default); the `STOP` policy (a few neutral frames and silence) exists but is not the default.
  5. `msp_override_failsafe = OFF` (as in the dump): loss of the RC link → the standard failsafe even with override active. Do not enable it. The procedure becomes `failsafe_procedure = DROP` (author's decision 07.11.2026: the drone flies close to the subject; the 2025.12.1 backups still say GPS-RESCUE until the guide is applied).
  6. `msp_override_channels_mask` is **not read** over MSP (it is not in MSP_RX_CONFIG, checked against `msp.c`) — verify in the CLI with `get msp_override_channels_mask`.
  7. In MSP_STATUS the mode bits are indices of the **active** boxes in MSP_BOXIDS order; without the BOXIDS list they cannot be decoded (`msp_box.c`).
  8. MSP_SET_ARMING_DISABLED(1) sets ARMING_DISABLED_MSP and **disarms** (`msp.c`) — in the code there is only `bench_inhibit_arming()` for the bench, which refuses when ARMED. The flag is kept **per MSP port** (`mspArmingDisableByDescriptor`): arming is allowed again only when every port lifted it. The Configurator sets it on connect; its Motors-tab switch ("enable motor control and arming") lifts it.
  9. **At most 3 MSP ports** (`MAX_MSP_PORT_COUNT 3`, `msp/msp_serial.h`, 2025.12.1 and 2026.6.2). A 4th MSP port makes `isSerialConfigValid()` fail and `validateAndFixConfig()` runs `PG_RESET(serialConfig)` on save — **all port settings return to defaults** (receiver, DJI, GPS lost). The author's board already has MSP on USB, UART1 (default, BT module) and UART3 (DJI) → free a slot (MSP off on UART1) before enabling MSP on UART4/UART6, or build with the custom define `MAX_MSP_PORT_COUNT=4` (Serial.md, since 2025.12). The Ports tab of Betaflight App 2025.12.2 does not enforce the limit.
  10. **One MSP command per port per SERIAL-task run** (`mspProcessPacket`: "process one command at a time"), task at `serial_update_rate_hz` = 100 Hz → ≤ 100 commands/s per port. `DEFAULT_SCHEDULE_HZ` was lowered on 06.11.2026 (ATTITUDE 20 → 10, ALTITUDE 10 → 5 Hz): 44 requests/s + 50 frames/s = 94/s (before: 109/s, over the budget). `MspBridge.planned_command_rate_hz()`.
  11. MSP ports are independent (own parser state each); `MSP_SET_RAW_RC` from **any** port overwrites the same `mspFrame[]` — no priority, the last sender wins. A CLI open on USB does not stop MSP on the UART; `save`/`exit` reboot. A lone `R` (reboot_character) or `#` outside a frame + 100 ms silence on a disarmed board → bootloader / CLI on that port (`mspProcessPendingRequest`).
  12. On RC link loss all channels, the MSP-overridden ones included, get Stage 1 failsafe values 300 ms after the last good packet (`rx/rx.c` `detectAndApplySignalLossBehaviour`, with `msp_override_failsafe = OFF`).
  13. 2026.6.2 vs 2025.12.1 (compared case by case in `msp.c`): the replies the bridge reads are compatible — MSP_STATUS_EX gained 2 trailing bytes (battery profiles), MSP_FC_VERSION omits the string only on the VTX port, `ARMING_DISABLED_AUTOPILOT` = bit 28 and ARM_SWITCH moved to bit 29 (handled: `ARMING_DISABLE_FLAG_NAMES_2026_6`). 2026.6: a channel is taken from MSP only if a frame containing it arrived within 300 ms (`rxMspIsRcChannelFresh`) — dead sender → receiver after 300 ms, short frame → receiver.
- **Arming from code is impossible by construction:** `ArmGuard` takes the ARM channel from MSP_MODE_RANGES (for the author AUX4 = channel 8, 1800–2100), rejects a mask containing this channel and any value from the ARM range; `set_aux()` for the ARM channel is an error; the profile mask is 15 (channels 1–4, author's choice 06.11.2026; `OverrideConfig()` without arguments still defaults to 11); the neutral frame on command-source loss has sticks centred and throttle = the flight controller's `ap_hover_throttle` (author's decision 07.11.2026), read at handshake from MSP_GPS_RESCUE (u16 at offset 12, msp.c @2025.12.1 and @2026.6.2; default 1275, `pg/autopilot_multirotor.c`) — `profiles/fpv_f405.json` → `failsafe_throttle_source = fc_ap_hover_throttle`, `MspBridge.override_config()`; without that reply (a build without GPS Rescue) `from_profile` refuses a throttle mask unless `failsafe_throttle_us` is given; the first frame after `start()` is neutral; `verify_override_setup()` checks `map`, `rx_min/max_usec`, the presence of mode 50, `feature RX_MSP` (bench only), ARM on a transmitter channel.
- **Connecting to the author's SpeedyBee F405 AIO** (dumps in `betaflight-dumps/`, target config, ArduPilot wiki):

  | UART | MCU pins | In the author's dump | For the companion |
  |------|----------|----------------|----------------|
  | USB VCP | — | MSP (Configurator) | bench, debugging |
  | UART1 | PA9/PA10 | MSP by default (`serial 0 1 …`) | per the ArduPilot wiki inside the board, wired to the BT module — the pads may be absent (not verified) |
  | UART2 | RX PD6 | RX_SERIAL SBUS (64), RX only | taken |
  | UART3 | PD8/PD9 | MSP + VTX_MSP (131073), digital VTX/OSD | taken |
  | **UART4** | **PC10/PC11, pads T4/R4** | **free (0)** | **recommended** |
  | UART5 | PC12/PD2 | GPS (2) | taken |
  | UART6 | PC6/PC7 | free (0); standard RC-in per the target config | spare |

  Wires: T4 → computer RX, R4 ← computer TX, common GND, 3.3 V TTL levels, the adapter's VCC not connected; 115200 8N1 (from `serial … 115200`). CLI (2025.12.1 and 2026.6.2 `cliSerial` accept the port name or the legacy number, `serial 3` = UART4):
  ```
  serial UART1 0 115200 57600 0 115200     # FIRST free an MSP slot (max 3 MSP ports, see fact 9)
  serial UART4 1 115200 57600 0 115200
  set msp_override_channels_mask = 15       # channels 1–4 (the author's choice, 06.11.2026) = the profile
  set msp_override_failsafe = OFF           # already OFF in the dump
  set failsafe_procedure = DROP             # author's decision 07.11.2026
  aux <free slot> 50 <AUX−1> 1800 2100 0 0  # MSP OVERRIDE on ANY free switch (author 07.11.2026); a free slot prints as "aux N 0 0 900 900 0 0"; Master 3X example: aux 8 50 5 … (AUX6)
  save                                      # one save is enough: validateAndFixConfig runs with the mask already set
  get msp_override_channels_mask            # read it back: the flight controller strips the switch channel's bit itself
  ```
  The mask in `profiles/fpv_f405.json` → `msp.override_mask` (15) must match the CLI. `msp.msp_override_aux_channel` stays null: the switch is not fixed, the bridge reads it from MSP_MODE_RANGES. The Master 3X build has the UART pads (author, 07.11.2026). Full step-by-step guide: `docs/betaflight/desk_test.md`.
- **Desk-test checklist** (06.11.2026, `msp_bridge/checklist.py`, `bench --checklist [--report file.md]`): link → firmware line (2025.12 WARN "held forever", 2026.6 PASS) → configuration (ARM on a switch, MSP OVERRIDE assigned, map, rx range, MSP ports ≤ 3, receiver port still set) → telemetry (replies per message, planned command load) → override OFF / ON / release → dead sender (HELD vs RETURNED in ms) → short frame (885 vs receiver) → ARM refusal. The operator only flips the switch; it is detected via MSP_STATUS. The probe frame puts distinct values on every channel (sticks 1600/1400/1550, throttle 1150 if masked else 1100, AUX marker outside every mode range — never an ARM value), which **measures the flight controller's effective mask** and fails on a mismatch with the bridge's mask or if ARM follows MSP. The configuration step reports `ap_hover_throttle` and the neutral-frame throttle. The checklist polls 42 requests/s (92 commands/s with frames). Report: no UID (MSP_UID never requested), no signature, craft name, date/time or port serial suffix (`redact_port`). The simulator has `SimConfig.for_firmware("2026.6")` (300 ms freshness). Verified: simulator only, incl. pyserial over a pty.
- **Older manual bench check without propellers** (Betaflight guide + our bench): 1) `python3 -m msp_bridge.bench --port /dev/ttyUSB0` — handshake (BTFL 2025.12.1, API 1.47, SPBE), `map AETR1234`, 885/2115, the list of ports and modes, "override settings are consistent"; 2) `--stream 5` with MSP OVERRIDE **off** → MSP_RC shows the transmitter; 3) turn the switch on → roll/pitch/yaw show 1600/1400/1500, throttle and AUX — from the transmitter; 4) turn off → the transmitter instantly; 5) turn the switch on **without** the bench running → the mask channels at 885 (a short/missing frame) — this is as it should be, it is the reason to stream beforehand; 6) with override on, kill the process → the flight controller holds the last frame (4.5/2025.12), only the switch will return it; 7) ARM from the transmitter while the bench is running — the bridge does not interfere and never arms by itself.
- **Not verified:** everything on a real board; the presence of the T4/R4 (and T6/R6) pads on the author's board revision; whether UART1 really goes to the BT module; whether the BT module or the DJI unit send MSP_SET_RAW_RC; the `MAX_MSP_PORT_COUNT=4` custom build; 2026.12+ (API ≥ 1.49, per-feature serial settings); the link of `FlightControllerSim.update_from_drone()` to the `simulator/` physics. Checked since 01.11: the numeric form `serial 3 …` is accepted by the 2025.12.1 CLI (`cliSerial`); the 2026.6.2 reply formats (fact 13).

## FLIGHT ENVELOPE (`simulator/envelope.py`, `simulator/envelope_sim.py`) — limits for the FPV whoop (07.11.2026)
- **What it is:** the single config of the "gesture → manoeuvre" limits for a 150–200 g ducted 2.2" quad (indoor 4 × 5 m / outdoor, recognition path A / B), its derivation `docs/research/flight_envelope.md`, a `SafetyFilter` (walls, ceiling, floor, minimum distance to the person with delay and braking; walls first) and a point-mass simulator with the mode logic (`Supervisor`: admission, battery and person-lost policy, cornered → land) and 17 scenarios. Tests: `tests/test_flight_envelope.py` (39); the table in the document is generated by `cd src && python3 -m simulator.envelope` and compared by a test.
- **Key numbers (calculation):** indoor d_min 1.1 m, portrait 1.6 m, 1.0 m/s, 15°, ORBIT R 1.6 m at 0.25 m/s (person in the middle only), ROCKET ≤ 2.0 m, FOLLOW 1.6 m at ≤ 0.5 m/s; outdoor d_min 2.0 m, portrait 3.6 m, 5 m/s, 25°, ORBIT R 3.6–15 m, ROCKET 30 m, DRONY 10 m, FOLLOW 5.6 m at 3 m/s; battery 3.70 (start dangerous modes) / 3.50 (warning) / 3.30 V/cell (land); 2S cannot power the O4 Pro.
- **Requirements it puts on the aircraft:** Betaflight 2026.6 position hold indoors (in Angle mode a neutral stick = coast), `angle_limit` 20/35, bridge `roll_pitch_limit` 0.75/0.714 (`bridge_overrides()`), source watchdog 0.25 s (proposal; bridge default still 0.5 s).
- **Rules for other sessions:** existing names/defaults in `src/simulator/` are untouched (`motion_limits.py`, `framing.py`, `mobile_node.py` …); `as_motion_limits(env)` gives a `MotionLimits` never looser than `NEO2_NEAR_PERSON` nor the envelope. `framing.py` keeps the author's Neo 2 values (1.2 m, portrait 0.5 m) — for the whoop use the envelope's standoff.
- **Status:** simulation only. Not measured: latency A/B, tilt ramp, braking, coast drag, masses/thrust, battery sag, "sit down" detection range, ceiling height, 2026.6 position hold with the MTF-02P.

## ARCHITECTURAL LAYERS
1. **Edge Layer (Drone):** DJI Neo 2 — closed firmware, control only through the DJI SDK.
2. **Vision-Language Layer (Phone):** MediaPipe (gestures) + framing + a local LLM.
3. **Reasoning Layer (LLM/OpenCode):** Goal-setting, strategy, debugging.

---

## Open tasks for contributors (issues, 01.11.2026; numbers checked against GitHub 06.11.2026)
The repository is public; tasks for external contributors are moved to GitHub Issues with the labels `good first issue` / `help wanted`:
1. (#1) Verification of `msp_bridge` on a real SpeedyBee F405 AIO on a bench without propellers (hardware needed). — **guide and checklist ready 06.11.2026**: `docs/betaflight/desk_test.md`, `bench --checklist`; waiting for the author's run.
2. (#2) A dataset of clips with gestures for the `bench/` bench (shooting per the scenario above, labeling `*.labels.txt`, landmarks without video).
3. (#3) Running `bench extract` / MediaPipe Hands+Pose on a lightweight onboard computer (Radxa ZERO 3W, Pi Zero 2 W): measure FPS — `research/companion_computer.md` does not have these numbers. — **tool ready 07.11.2026**: `python -m onboard.measure` (p50/p95/p99, FPS, temperature, CPU frequency), method in `research/onboard_computer.md` §6; still no number.
4. (#4) Indoor position hold: optical flow + ToF (MTF-02P) with Betaflight 2026.6 — link it to the `profiles/fpv_f405.json` profile and the bridge.
5. (#5) Verification of the gesture heuristics (`_is_flat_palm`, the sign of the palm normal for ROCKET, handedness) on real MediaPipe output. — **done on one clip 05.11.2026** (issue #5): the normal sign was inverted and is fixed, the handedness label is used as is; `_is_flat_palm` worked on the author's flat palm (r_flat = 1 in all sweep frames).
6. (no issue) GitHub Actions: running the test suite on every PR. — **done 01.11.2026**: `.github/workflows/tests.yml` (Python 3.10 and 3.12, numpy only) runs `python3 src/run_tests.py` (all 33 files) and `scripts/check_privacy.py` (video/SRT/raw CSV/coordinates/photos in betaflight-dumps/) on every PR and push to `main`. The issue and PR templates are in `.github/`.
Rules for contributors — `CONTRIBUTING.md` in the root (English).


## NEO MODE (`onboard/neo_mode.py`, `onboard/sbus.py`) — controller-free flight (07.11.2026, EXPERIMENTAL)
- The ONLY place in the project allowed to command ARM, and only with `NeoConfig.enabled = True` and the full sequence (COMMAND_READY → TAKEOFF → preflight → 3 s countdown → FC must confirm ARMED). Never on a timer. Do not weaken without the author.
- Design, stop paths, Betaflight warnings and open questions: `docs/research/neo_mode.md`. Tests: `tests/test_neo_mode.py` (29).
