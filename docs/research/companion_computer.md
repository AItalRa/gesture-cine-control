# Companion computer and DIY drone build for gesture control — research (November 2026)

Author of the project's ideas and architecture: **Aital_Ra**. This document was prepared on his assignment as a study of the market and documentation; purchasing and build decisions rest with the author.

Date: 01.11.2026. Branch `research/companion-computer`. The project code was not changed.

## 0. Summary (short)

> Detailed justifications, tables and links are in the sections below. Every figure is marked: **✅** — the primary source was opened and cited; **⚠** — the figure comes only from search results (the manufacturer's/shop's page was not opened — see 1.1) and needs re-checking; **🧮** — estimate (calculation) from the data given, not a measurement; **no data** — not found.

1. **A mass of 150–200 g with battery is achievable only in the 2.2" class (propeller ≈55 mm) with 1104 motors and a 3S/4S 450–680 mAh battery.** All the 2.5" frames found (77–110 g) together with the DJI O4 Pro give ready-built aircraft of 170–219 g even **without** a battery (⚠, §9). Reference among ready-built ones: BetaFPV Pavo20 Pro II with O4 Pro — 107.7 g without battery (⚠), Pavo20 Pro II 4S — 113.3 g (⚠, Oscar Liang measurement).
2. **Companion computer ≤ 15–20 g.** Of the boards with a camera and an NPU in this mass class, the documented ones are: Radxa ZERO 3W (RK3566, 65×30 mm, 4-lane CSI, 5 UART 3.3 V, official RKNN model zoo with YOLOv8-pose — 23.7 FPS NPU only ✅), Luckfox Pico (RV1106, 1 TOPS per the 2026 datasheet ✅, but the RKNN model zoo has no pose/hand model for RV1106 at all ✅), Sipeed LicheeRV Nano / MaixCAM (SG2002, vendor port of hand landmarks from MediaPipe ✅, FPS not published). Raspberry Pi Zero 2 W — CPU only, 512 MB, the only MediaPipe figure is a forum "~4 FPS" without conditions (⚠). **For no board ≤ 20 g are there MediaPipe Hands/Pose measurements with stated conditions** (§4).
3. **Gesture recognition on the ground (phone) is documented incomparably better:** MediaPipe Hand Landmarker (full) — 17.12 ms CPU / 12.27 ms GPU on Pixel 6 (⚠, the Google page did not open), BlazePose Lite ≈ 44 FPS CPU on Pixel 3 (✅ model card). Commands to the drone go over ELRS via CRSF from a computer into the TX module (documented module architecture ✅; the ready-made project is experimental ✅) or via the EdgeTX trainer input (SBUS/PPM ✅). There are no numerical measurements of end-to-end "camera → motor" latency for any path in open sources.
4. **Flight controller and firmware.** Betaflight 2026.6 (stable tags 2026.6.1 of 03.08.2026 and 2026.6.2 of 17.09.2026 ✅) for the first time provides **position hold without GPS using optical flow + a rangefinder** and a 3D position estimator (✅ release notes); in 2025.12 the MTF-01/02 sensors are read but **do not feed** position hold (✅ source of tag 2025.12.5). 2026.6 also adds MSP-override protection: when frames from the computer stop, the channels return to the receiver after 300 ms (✅ `RX_MSP_RC_FRAME_FRESH_MS`); in 4.5.x and 2025.12.x the last values are held **indefinitely** (✅ official document). For 5 UARTs (ELRS, O4 Pro, computer, optical flow, GPS) and the flash for a build with GPS + MAG + OPTICALFLOW + RANGEFINDER + POSITION_HOLD, a sensible minimum is an F405 with 6 UARTs or an F745/H743 (list of targets, UARTs and BEC — §6.3).
5. **Sensor for indoors:** MicoAir MTF-02P (⚠ 1.5–1.8 g, ToF 6 m, UART/MSP) or MTF-01 (✅ 4.5 g, ToF 0.02–8 m, 100 Hz, >60 lx, >80 mm) — both are in the Betaflight driver since 2025.12 (✅). The Matek 3901-L0X is **not supported** in Betaflight (✅ no driver; INAV/ArduPilot only). For outdoors — a GPS M10 with a QMC5883L/QMC5883P compass (✅ Betaflight recommendation; but "In most 5" or smaller drones, Mag is too noisy to be useful" ✅).
6. **On board, the camera for filming and the camera for gestures are two different cameras.** Neither DJI O4/O4 Pro, nor Walksnail, nor HDZero documents an onboard video output for a computer (§8); the only documented live output is from the DJI Goggles 3 to a phone (⚠). The author's decision (01.11.2026): develop both paths — recognition on the ground from the Goggles 3 live view with one camera (configuration C) and an onboard computer with its own camera (configuration A). For gestures — Raspberry Pi Camera Module 3 Wide (✅ 4 g, H 102°, 1536×864@120) on a Pi/Radxa-compatible CSI.
7. **Recommendation (§11):** main configuration A — a 2.2" ducted quad based on the Pavo20 Pro II frame + 4 × LAVA 1104 + an AIO flight controller with 6 UARTs (Flywoo GOKU GN405 Nano) + DJI O4 Pro + Radxa ZERO 3W + Camera Module 3 Wide + MTF-02P + ELRS EP2; 🧮 ≈ 193 g with a 3S 550 battery (with 4S 580 and O4 Pro — ≈ 205 g, over the limit; mass table — §11.1). Backup B — the same frame with the DJI O4 (not Pro) and a Pi Zero 2 W (🧮 ≈ 161 g on 3S / 173 g on 4S). Option C — no onboard computer, gestures on a phone (≈ 171 g): the fastest and safest first step. Variant of C chosen by the author: the phone recognizes gestures from the O4 Pro live view shared by the DJI Goggles 3 through DJI Fly (official feature), so one camera does both; the end-to-end delay is not measured yet. Flight time 🧮 ≈ 4–5 min for A on 3S 550 and 7–9 min for B on 4S 580 (formula and anchors — §11.4) against measured reference values of 4–6.5 min for the Pavo20 Pro II 3S with O4 Pro (⚠).
8. **Indoor safety (§13):** physical ARM and kill on the receiver, MSP override only on channels 1–4 (✅ official recommendation), `failsafe_procedure = DROP` (✅ Landing Mode is officially "hazardous"), `angle_limit`, `throttle_limit`, `motor_output_limit`, propeller protection by a full duct, a short-MSP-frame test with "props off" before the first flight (✅ Betaflight checklist).
9. **What could not be confirmed** (§15): the masses of most boards and modules (vendor sites blocked by the network policy), any MediaPipe FPS on boards ≤ 20 g, GPS-free Position Hold specifically with MTF-0x (the Betaflight document names only the Upixel UP-T1), BEC/UARTs of the Bee25/Pavo20 flight controllers from official pages, the thrust of a 1404 on a ducted 63 mm propeller, the measured hover current of any 2–2.5" cinewhoop.

## 1. How to read this document and where the data comes from

### 1.1 Environment limitation
The session's cloud environment **blocks direct opening of external sites** (betaflight.com, speedybee.com, betafpv.com, dji.com, raspberrypi.com, micoair.com, oscarliang.com and all other hosts were refused by the proxy). Only server-side web search (which returns fragments of page text) and GitHub worked. Therefore:

- I read the official documentation of Betaflight, ExpressLRS, ArduPilot, INAV, PX4, Raspberry Pi, Radxa, Hailo, Rockchip (RKNN), Sipeed, MicoAir and the Betaflight source code **from their official repositories on GitHub** (these are the same files the sites are built from). Such facts are marked ✅ and accompanied by a link to the file in the repository; in parentheses — the address on the site, if known.
- The pages of manufacturers of frames, motors, batteries, DJI and of shops **were not opened**: their figures are taken from search-result fragments and marked ⚠. This does not satisfy the requirement "the URL was actually opened" — before buying, they must be checked against the link.
- Everything I calculated myself (mass sums, thrust-to-weight, flight time) is marked 🧮 and accompanied by a formula.
- Where there is no source, it says **no data**. Nothing was estimated from memory.

To continue the research with direct page checks, the following domains must be allowed in the environment's network settings: betaflight.com, speedybee.com, betafpv.com, geprc.com, dji.com, dl.djicdn.com, micoair.com, mateksys.com, expresslrs.org, raspberrypi.com, docs.radxa.com, wiki.luckfox.com, wiki.sipeed.com, oscarliang.com, getfpv.com.

### 1.2 What is taken from the project repository
- `betaflight-dumps/BTFL_cli_MASTER_3X_20260126_154216_SPEEDYBEEF405AIOdump.txt` — a "dump all" of the author's board: `board_name SPEEDYBEEF405AIO`, Betaflight **4.5.2** (MSP API 1.46), SBUS receiver on UART2, DJI on UART3, GPS on UART5, `msp_override_channels_mask = 0`.
- Backups `betaflight-dumps/BTFL_cli_backup_MASTER_3X_2026012*.txt` and `…20260207_081315…`: the board was already running **Betaflight 2025.12.1** (MSP API 1.47) with the same ports; in the backup of 07.02.2026 — a second board unit (different `mcu_id`). The assignment mentions 4.5.1 — according to the dumps it is 4.5.2 and 2025.12.1.
- `src/profiles/fpv_f405.json` — the board profile in the project code (it also holds the list of "unverified" items: the correspondence of port numbers and function bits). Both items have now been verified against the Betaflight sources — see §6.8.
- `docs/GESTURES_SPEC.md`, `AGENTS.md`, `MEMORY.md` — gestures, code status (simulation; nothing verified on a camera).

### 1.3 Notation
- **AUW** — all-up weight (takeoff mass with battery). **T/W** — thrust-to-weight ratio (total maximum thrust / AUW).
- **MSP override** — a Betaflight mode in which the computer replaces selected RC channels over MSP while the `MSP OVERRIDE` switch is on.
- Betaflight versions: 4.5.x → 2025.12.x → 2026.6.x (calendar numbering since December 2025, releases every six months ✅ [S6]).

## 2. Requirements for the aircraft (from the author's assignment)

| Requirement | Value | Consequence for the choice |
|---|---|---|
| Mass with battery | 150–200 g | 2.2" class, 1104 motors, 3S/4S 450–680 mAh battery (§9) |
| Propeller protection | full duct (whoop) | Pavo20 Pro II / DarkStar22 frames (§9.1) |
| Environment | indoors, near people | position hold without GPS (optical flow + ToF, §7), failsafe DROP, limiters (§13) |
| Functions | gestures + autonomous cinematography (frame, portrait, ORBIT/ROCKET/DRONY) | companion computer (or ground-based), filming camera, MSP override to Betaflight |
| Firmware | Betaflight 2025.12+ (project code — MSP) | position hold without GPS requires 2026.6+ (§6.5) |
| Outdoors (optional) | position hold by GPS | GPS M10 + compass (§7.2) |
| Test bench | author's SpeedyBee F405 AIO | MSP bridge debugging, not a constraint (§12.2) |

## 3. Companion computer: board comparison

### 3.1 What exactly the companion computer must do
According to the project code (`vision_engine/`): MediaPipe Hands (21 points per hand) and MediaPipe Pose (33 points) → geometric gesture rules → commands. So the board must either run MediaPipe (TFLite/LiteRT on CPU — official aarch64 wheels exist ✅ [M5]) or equivalent models on an NPU (hand landmark + palm detector + pose). In addition: receiving the video stream from the camera, MSP over UART to the flight controller, recording/streaming for debugging.

### 3.2 Summary table (priority — boards ≤ 20 g)

Board masses: **none of the listed manufacturers publishes the board mass in its documentation** (the documentation repositories of Raspberry Pi, Radxa, Luckfox, Sipeed were checked ✅); the grams given come from shop listings ⚠.

| Board | Mass, g | Size, mm | CPU / RAM | NPU (vendor claim) | Runtimes | Camera (CSI) | UART (3.3 V) | Power | Price | Status/source |
|---|---|---|---|---|---|---|---|---|---|---|
| **Raspberry Pi Zero 2 W** | ≈10 ⚠ (retail) | 65×30 ✅ | 4×A53 @1 GHz, 512 MB LPDDR2 ✅ | none | MediaPipe/TFLite CPU (official hand_landmarker example for Pi ✅ [M36]) | 1× 2-lane, 22-pin ✅ | PL011 + mini-UART; PL011 is taken by Bluetooth, mini-UART "more prone to losing characters at higher baud rates" ✅ [B3] | 5.1 V, 2 A PSU, typically 350 mA ✅ [B2] | £14.40 ⚠; "$15" not confirmed | 64-bit image: "only 100 MB of free RAM for your applications left" ✅ [M33]; production until ≥ Jan. 2028 ⚠ |
| **Radxa ZERO 3W** | no data | 65×30 ✅ | 4×A55 up to 1.6 GHz, 1/2/4/8 GB LPDDR4, eMMC 0–64 GB ✅ | the Radxa documentation has **no NPU line**; "0.8 TOPS" — only third parties ⚠ | RKNN-Toolkit2 v2.5.0 (RK3566 ✅), rknn_model_zoo (all models, incl. yolov8_pose ✅) | 1× 4-lane, 22-pin ✅; officially OV5647, IMX219, Radxa 8M ✅ (IMX708 not mentioned) | UART2 debug + UART3/4/5/9 on the 40-pin → 4 free; GPIO 3.3 V ✅ [B10] | USB-C, 5 V only, "5V/2A or higher" ✅ | from $15 (2023) ⚠, now $42–46 ⚠ | Debian 11/12 ✅ |
| **Luckfox Pico Pro/Max/Ultra W** (RV1106) | no data (retail 9–22 g, packaging?) ⚠ | Mini B ≈21×28 ⚠; others — no data | 1×Cortex-A7 32-bit; 128 MB (G2) / 256 MB (G3) SIP ✅ [B7] | "up to 1 TOPS" (datasheet Rev 2.2, 2026: "Correct NPU performance as 1 TOPS") ✅ | RKNN-Toolkit2 v2.5.0 (RV1106 ✅), zoo — "Limited support"; **not a single pose/hand model for RV1106** ✅ [M16] | 2× MIPI CSI 2-lane ✅; in practice only SC3336 (all official examples) | 6 UARTs up to 4 Mbit/s ✅ | 4.6–5.2 V, peak 467 mA (≈2.4 W) ✅ [B8] | Mini $12–19, Plus $10–11 ⚠; Ultra W ≈CA$50 ⚠ | Buildroot ✅; Wi-Fi only on Ultra W/Pi W ✅ |
| **Sipeed LicheeRV Nano / MaixCAM** (SG2002) | no data | LicheeRV Nano 22.86×35.56 ✅ | RISC-V C906 1 GHz (+A53 optional), 256 MB ✅ | 1 TOPS INT8, BF16 ✅ | MaixPy: `nn.HandLandmarks` — "ported from MediaPipe", 21 3D points, firmware ≥ 4.9.3 ✅ [M29]; YOLOv8/11-pose 320×224 ✅ | 4-lane 22-pin; GC4653 4 MP, OS04A10 ✅ | present (count — no data) | USB-C 5 V | MaixCAM ≈$42 ⚠ | hand landmarks FPS **not published** ✅ |
| **Milk-V Duo S** (SG2000) | no data | 43×43 ⚠ | C906 1 GHz + A53, 512 MB ✅ [B13] | ≈0.5 TOPS INT8 ✅ | TDL SDK: hand keypoints for cv181x not listed ✅ [M30] | 2-lane+2-lane ✅ | 7 UARTs ✅ | 5 V | $11–14 ⚠ | — |
| **Kendryte CanMV-K230** | no data | — | 2×C908 (1.6 GHz + 0.8 GHz), LPDDR4 up to 2 GB ✅ [B14] | TOPS not in the datasheet ("YoloV5S ≥ 38fps @INT8") ✅ | nncase; hand keypoints demo exists, no FPS | up to 3× 2-lane ✅ | 5 UARTs ✅ | — | $49.99 ⚠ | — |
| Raspberry Pi **AI Camera (IMX500)** — as an accelerator for the Zero 2 W | 6 ✅ | 25×24×11.9 ✅ | the model runs on the sensor | — | PoseNet/MobileNet SSD built in ✅; YOLOv8n-pose 58.8 ms/frame ✅ [M26] | it is itself the camera | — | — | no data | works with the Zero as well ✅ [B5] |
| Raspberry Pi 5 + AI HAT+ / AI HAT+ 2 | Pi 5 45–64 ⚠ + HAT ≈34 ⚠ | 85×56 ✅ | 4×A76, 1–16 GB ✅ | Hailo-8L 13 / Hailo-8 26 TOPS; HAT+ 2: Hailo-10H 40 TOPS INT4 (20 INT8), 8 GB ✅ [B5] | HailoRT, Hailo Model Zoo (hand_landmark_lite is present ✅) | 2× 4-lane ✅ | 5× PL011 ✅ | 5 V / 5 A (bare 800 mA) ✅ | Pi 5 2 GB $55 ⚠; HAT+ $70/$110 ⚠; HAT+ 2 $130 ⚠ | **outside the mass budget** |
| Orange Pi 5 Pro (RK3588S) | ≈65 ⚠ | 89×56 ⚠ | 4×A76+4×A55 ⚠ | 6 TOPS (not cited) | RKNN (RK3588 ✅) | — | — | — | $60–109 ⚠ | outside the budget |
| NVIDIA Jetson Orin Nano Super Dev Kit | module ≈50 ⚠, kit — no data | module 69.6×45 ⚠ | 6×A78AE, 8 GB ⚠ | 67 TOPS, 7/15/25 W ⚠ | TensorRT 11.4 ✅, JetPack 6.2/7 ✅ | — | — | 7–25 W ⚠ | $249 ⚠ | outside the budget |
| Radxa Dragon Q6A (QCS6490) | no data | 85×56 ✅ | Kryo ×8 ✅ | 12 TOPS ✅ [B11] | Qualcomm AI Hub: **MediaPipe-Hand-Detection, -Hand-Gesture-Recognition, -Pose-Estimation for QCS6490** ✅ [M35] | 1×4-lane + 2×2-lane ✅ | — | 12 V ✅ | $59.50 ⚠ | outside the budget; interesting as a "big" test platform |
| Radxa ROCK 4D (RK3576) | no data | — | 4×A72+4×A53, LPDDR5 ✅ | 6 TOPS INT8 ✅ | RKNN (RK3576 ✅) | 1×4-lane + 1×2-lane ✅ | — | — | no data | outside the budget |

Boards without a camera connector (Orange Pi Zero 2W, Banana Pi BPI-M4 Zero, Radxa Zero S905Y2) and microcontrollers (XIAO ESP32S3 Sense, Grove Vision AI V2 — no hand landmark example ✅ [B15]) are excluded.

**FC + NPU on one board.** Specialized combined boards (ModalAI VOXL 2 and the like) work with PX4, not Betaflight; data on them was collected by a separate search — see §6.4.

### 3.3 Conclusions on boards for 150–200 g
1. **Radxa ZERO 3W** — the only 65×30 mm board with 4-lane CSI, four free UARTs and full support of the official RKNN model zoo (including YOLOv8-pose). Drawbacks: mass not published, the NPU figure not confirmed by the vendor, no MediaPipe models in the RKNN zoo (conversion is by the community, see §4), the official camera list without IMX708.
2. **Raspberry Pi Zero 2 W** — the simplest software path (official MediaPipe example for Pi, Picamera2, Camera Module 3 Wide), but CPU only and 512 MB; the only MediaPipe performance figure found comes from a forum.
3. **Luckfox Pico** — light and cheap, but a single Cortex-A7, 128–256 MB and the absence of pose/hand models in the RKNN zoo for RV1106 make it unusable without porting on your own.
4. **LicheeRV Nano (SG2002)** — the only vendor that **itself** ported MediaPipe hand landmarks to its NPU; but FPS is not published, and the ecosystem (MaixPy) is its own rather than Python/Debian.

## 4. Real performance of MediaPipe Hands/Pose and analogues

Only the measurements found; conditions as in the source. **Reliability:** H — official table/document, opened; M — GitHub repository with a measurement, or a vendor without conditions; L — forum/blog/snippet.

| Platform | Model | Result | Conditions | Reliability / source |
|---|---|---|---|---|
| **Pi Zero 2 W** | MediaPipe (which task — unclear) | "~4 FPS (not all 3 at the same time)" | CPU, no conditions | L — forums.raspberrypi.com t=395237 ⚠ [M32] |
| Pi Zero 2 W | ncnn blazeface (face, not hand) | 23.10 ms (Pi 4: 13.82 ms); mobilenet_v2 147 ms | 4 threads, CPU | M — ncnn issue #3485 ✅ [M21] |
| Pi Zero 2 W | MediaPipe Hands/Pose with conditions | **no data** | — | — |
| **Luckfox RV1106** | any hand/pose | **no data**; the RKNN zoo for RV1106 has no pose models | — | H ✅ [M16][M17] |
| Luckfox Pico Ultra | YOLOv8n int8 800×448 | 16–17 Hz; "models from newer toolkits (2.x) won't load" (runtime 1.6.0) | RKNN 1.6.0 | M ✅ [M28] |
| **RK3566** (Radxa ZERO 3W) | yolov8n-pose INT8 640×640 | **23.7 FPS** (NPU only, without pre/post-processing, max NPU freq) | RK3566/RK3568 column | H ✅ [M16] |
| RK3566/68 | MediaPipe hand (detector + landmark) → RKNN | "推理单图耗时：121ms" (≈8 FPS) | RK3568, toolkit 2.3.2; whether both models are included — unclear | L–M ✅ [M20] |
| RK3566 | MediaPipe on CPU | **no data** | — | — |
| **SG2002** (MaixCAM) | `nn.HandLandmarks` (MediaPipe port), YOLOv8-pose 320×224 | **no data** (documentation without FPS) | — | H (fact of the port) ✅ [M29] |
| **IMX500** (Pi AI Camera) | YOLOv8n-pose / YOLO11n-pose imx | 58.79 / 62.50 ms/frame | 640, Pi 5, Bookworm (Ultralytics) | H ✅ [M26]; HigherHRNet — FPS not published ✅ [M27] |
| Pi 4 | MediaPipe Hands | "~14fps max_num_hands=1 (~8fps for 2)" | Raspberry Pi OS 2021 | M ✅ [M23] |
| Pi 4 | ncnn NanoDet-hand + handpose | 7 FPS | — | M ✅ [M24] |
| Pi 5 | MediaPipe Pose complexity 1 / 0 / heavy | 6.1 / ≈12 / ≈3.2 FPS | MediaPipe 0.10.18, ROS 2 | L–M ⚠ [M25] |
| Pi 5 | MediaPipe Hands | **no data** | — | — |
| **Hailo-8L / Hailo-8 / Hailo-10H** | hand_landmark_lite 224×224 (from MediaPipe) | 1652 / 3091 / 1580 FPS | **x86 host i5-9400, PCIe Gen3 x4** — not a Pi 5 | H ✅ [M10] |
| Hailo-8L | yolov8s_pose 640 / centerpose_regnetx_800mf / mspn_regnetx_800mf 256×192 | 107 / 85 / 795 FPS | same | H ✅ [M11][M12] |
| Pi 5 + AI Kit (8L) | MediaPipe hands end-to-end (community) | ≈30 FPS with no hands, 26–28 with one, 22–25 with two | HEF palm+hand; the pose detector stayed TFLite | L–M ⚠ [M15]; HEF facts ✅ [M14] |
| RK3588 | yolov8n-pose INT8 640 | 58.3 FPS (one NPU core) | NPU only | H ✅ [M16] |
| Jetson Orin Nano | MediaPipe hands (CPU) | "around 5 FPS" | NVIDIA forum | L ⚠ [M31]; no GPU measurements |
| **Pixel 6 (phone)** | Hand Landmarker (full), whole pipeline | 17.12 ms CPU / 12.27 ms GPU | ai.google.dev (page did not open) | M ⚠ [M8] |
| Pixel 3 | BlazePose Lite / Full / Heavy | ≈44 / 18 / 4 FPS CPU; ≈49 / 40 / 19 FPS GPU | model card | H ✅ [M3] |
| Pixel 3 GPU / MacBook Pro 2017 | BlazePose Lite / Full / Heavy | 20 / 25 / 53 ms · 25 / 27 / 38 ms | pose.md | H ✅ [M1] |
| Snapdragon 8 Gen 3 (Galaxy S24) | HandLandmarkDetector (inference only, NPU) | 0.757 ms | Qualcomm AI Hub | M ⚠ [M34] |
| Xiaomi 14T Pro | MediaPipe | **no data** | — | — |

**Software facts (✅):**
- PyPI `mediapipe`: aarch64 wheels exist for 0.10.5–0.10.9, 0.10.13–0.10.18 and for **1.0.0 (27.07.2026), 1.0.1, 1.1.0, 1.1.1, 1.2.0 (27.10.2026)** (`py3-none-manylinux_2_28_aarch64`); absent for 0.10.10/11/20/21 and 0.10.30–0.10.35 [M5]. Whether the Tasks API is preserved unchanged in 1.x — not verified.
- The MediaPipe Tasks GPU delegate in Python: "GPU support is currently limited to Ubuntu platforms" [M6]; there are no measurements on Linux-aarch64.
- The Hand Tracking model card: "The model has not been tested in "in-the-wild" smartphone camera conditions, including low-end devices, low light, motion blur etc." [M4]; BlazePose — out of scope: "People too far away from the camera (e.g. further than 14 feet/4 meters)" [M3].
- Converting MediaPipe → NPU: Hailo — officially only `hand_landmark_lite` (palm detection and BlazePose are not in the zoo [M13]); RKNN — no MediaPipe models in the zoo, community only [M20]; MaixCAM — vendor port [M29].

**Conclusion for the project.** On boards ≤ 20 g there is no documented MediaPipe Hands/Pose performance at all; the only official NPU figures in this class are YOLOv8n-pose on RK3566 (23.7 FPS, NPU only, 17 body points without fingers). The project's gestures need 21 hand points: on RK356x that means converting two TFLite models yourself (community: ≈121 ms per frame on RK3568). On a phone the same pipeline officially fits within 12–17 ms.

## 5. Two approaches: recognition onboard or on the ground

### 5.1 What is being compared
- **A. Onboard:** camera → board ≤ 20 g → gestures → `MSP_SET_RAW_RC` over UART to the flight controller (MSP OVERRIDE mode).
- **B. On the ground:** phone/laptop (own camera or a video stream) → gestures → commands into the ELRS radio link (through a TX module or a transmitter) → receiver → flight controller; or MSP over a wireless bridge.

### 5.2 Latency — components by source
| Stage | A (onboard) | B (ground) | Source |
|---|---|---|---|
| Inference | no measurements for boards ≤ 20 g; RK3568 MediaPipe hand ≈121 ms ⚠; yolov8n-pose RK3566 42 ms NPU only ✅ | Hand Landmarker full 17 ms CPU / 12 ms GPU (Pixel 6) ⚠; BlazePose Lite 20–25 ms ✅ | §4 |
| Command → flight controller | MSP v1 frame of 16 channels = 38 bytes ≈ 3.3 ms @115200 🧮; Betaflight processes MSP in the SERIAL task at 100 Hz (`serial_update_rate_hz`, 100–2000) ✅ [S43]; recommendation "25 to 50 Hz" ✅ [S2] | PC→TX module over CRSF: frame period 0.5–4 ms depending on port speed ✅ [E14][E17]; ELRS over the air: packet interval 1–20 ms + TOA 0.39–10.8 ms depending on mode ✅ [E11]; RX→FC CRSF 420 kbaud, a frame every 4 ms ✅ [S44] | — |
| Numerical ms latency of ELRS in the documentation | — | **none** (only "higher rates… lower latency") ✅ [E1] | — |
| "Camera → motor" measurements | **no data** | **no data** | — |

### 5.3 How to feed computer commands into the radio link (option B)
1. **CRSF from the computer straight into an external ELRS TX module** — the module architecture allows it (class `CRSFHandset`/`PPMHandset` ✅ [E14]); constraints: 250 Hz at 115200, 500 Hz at 400k ✅ [E14]; frame synchronization with the air is needed (the module sends a sync packet every 200 ms ✅). The ready-made project kaack/elrs-joystick-control: "pretends to be an RC radio", **"THIS APPLICATION IS EXPERIMENTAL (WORK IN PROGRESS)"**, and with USB power the module's output is limited to ≈100 mW ✅ [E17].
2. **EdgeTX transmitter trainer input** — Master/Jack (PPM), Master/SBUS Module, Master/Serial (SBUS over the AUX port), Master/CRSF, Master/Bluetooth ✅ [E18]. Input timeout 1 s, after which the transmitter returns **its own** sticks (Replace mode) ✅ — the pilot stays in the loop, which is convenient for a room with people. A USB-HID joystick as an input — not found.
3. **ELRS Backpack trainer-input** (ESP-NOW, ELRS V4 + Backpack 1.5.2 + EdgeTX 2.11): channels from an external backpack → override; goes stale after 1 s ✅ [E8][E16]. Requires your own ESP "backpack".
4. **MSP_SET_RAW_RC through ELRS telemetry** — technically a common handler, but the uplink bandwidth is small (downlink at 500 Hz and 1:128 is 78 bit/s ✅ [E9]) → unusable for 25–50 Hz.
5. **MSP over a Wi-Fi/BLE bridge:** the official Betaflight Bridge (ESP32-S3, USB host → Wi-Fi TCP, "transparent byte bridge", experimental, 2026.6 ✅ [S5]); DroneBridge/ESP32 ("Weight: <8 g", MSP/MAVLink ✅); the SpeedyBee board's BLE module — MSP over an internal UART (on the F405 V4 — UART4, on the old F4 AIO — UART5 ✅ [S42]; for SPEEDYBEEF405AIO per config `MSP_UART = USART1` ✅ [S35]), GATT UUIDs are known from the Betaflight Configurator source ✅. **But:** Betaflight allows using MSP as the sole receiver (`feature RX_MSP`) only for the bench: "Nobody can catch the aircraft, because there are no other sticks… not for flight" ✅ [S2]; `feature RX_MSP` by name does not work in the CLI of 2025.12.x (fixed in 2026.6 ✅ [S5 changelog]).
6. **Video from the aircraft to a phone for option B:** the DJI O4 has no onboard output (§8); live view only from the Goggles 3 to a phone over USB-C OTG or Wi-Fi via DJI Fly ⚠, latency not published. More practical — **a separate camera on the ground** (the phone/laptop camera looks at the person).

### 5.4 Reliability
- **ELRS indoors with 2.4 GHz Wi-Fi:** "Interference… is seen as a drop in LQI well before the sensitivity limit… each doubling in output power only might only add 10% to the usable range", while "2.4GHz LoRa can also handle WiFi noise very well" ✅ [E2]. AUX1 is sent in every packet — "PUT YOUR ARM ON THIS CHANNEL / AUX 1" ✅ [E5].
- **MSP override (onboard) when frames stop:** 4.5.x/2025.12.x — the last values are held indefinitely; 2026.6+ — channels return to the receiver after 300 ms ✅ [S2][S24]. A short frame in 4.5.x/2025.12.x drops the unfilled channels (including throttle) to `rx_min_usec` ✅ [S2].
- **Loss of the RC link:** the Betaflight failsafe by default — Stage 1 for 1.5 s, then DROP ✅ [S7]; `msp_override_failsafe = OFF` keeps this behavior while override is active ✅ [S2].
- **Phone/laptop as a node:** NNAPI on Android is declared deprecated (Android 15) ✅ [M9] — rely on the CPU/GPU delegate.

### 5.5 Onboard mass
| | A (onboard) | B (ground) |
|---|---|---|
| Computer + camera + cable | ≈10–20 + 4 + 1.5 g (Pi Zero 2 W ⚠ / Radxa — no data; CM3 Wide 4 g ✅) | 0 |
| 5 V BEC | 1–2.3 g ⚠ | 0 |
| ELRS receiver | 0.4–0.7 g ⚠ | 0.4–0.7 g ⚠ |
| Total | ≈17–28 g | ≈0.5 g |

### 5.6 Conclusion on the approaches
- **Real-time hand gestures (21 points) on a board ≤ 20 g are today not confirmed by a single measurement**; on a phone they are confirmed officially (12–17 ms). If the goal is to get working gestures quickly, option B (the phone looks at the person, commands go through CRSF into the TX module or the transmitter's trainer input) gives a measurable result and keeps the pilot in the loop.
- **Position hold and safety do not depend on the choice of A/B** — Betaflight 2026.6 does them by optical flow (§6–7).
- **An onboard board is justified for what cannot be done from the ground:** estimating pose/framing from the drone's own camera (yolov8n-pose on RK3566 — 23.7 FPS NPU only ✅), an MSP watchdog timer, recording debug video. Hence the §11 recommendation: a hybrid — onboard (Radxa ZERO 3W) for pose/framing and MSP, hand gestures first on the phone, then — after measuring FPS — moved onboard.

## 6. AIO flight controller and firmware

### 6.1 What the flight controller must be able to do for this task
UART consumers: (1) ELRS receiver (CRSF), (2) DJI O4 Pro (MSP DisplayPort, 115200), (3) companion computer (MSP, 115200), (4) optical flow + rangefinder MTF-0x/UP-T1 (one UART for both, 115200), (5) GPS for outdoors (UBLOX). In total **5 full UARTs** (TX+RX). Plus I2C for the compass in the GPS module, a barometer, blackbox, a 5 V BEC ≥ 2 A for the computer and sensors, 9 V for the O4 Pro (DJI requires a BEC ≥ 13.5 W, e.g. 9 V/1.5 A ⚠ [F12]).

### 6.2 Betaflight requirements for the MCU (✅ official documents)
- **Hardware Policy (28.09.2026):** preferred are "STM32H7 (H743) for high IO and more than four motors. STM32G4, AT32F435 or RP2350 for small and budget boards"; for new designs **not accepted** are "STM32F411: limited IO and flash" and "STM32F4 or F7 with more than four motor outputs". Existing boards are not removed: "boards already in the cloud build keep their current status" [S47].
- **Flash:** F411 — 512 KB, F405 — 1 MB, F722 — 512 KB ("512 KB is the practical floor. The F722 and G474 targets are already compiled at reduced optimisation to fit 512 KB"), F745 — 1 MB, G474 — 512 KB, AT32F435G — 1 MB / F435M — 4 MB, H743 — 2 MB (linker scripts and Design Guidelines) [S48][S49].
- **Feature build:** "Flash memory on a flight controller is limited… Each option uses flash memory. If the firmware is too large, the build fails." Our combination needs `GPS`, `MAG`, `ALTITUDE_HOLD`, `POSITION_HOLD`, `OPTICALFLOW`, `RANGEFINDER`, `OSD_HD` (by default the cloud build enables only GPS, Optical Flow, Range Finder) [S3]. No reports of an F405 overflowing with this set were found — neither confirmation nor refutation (**no data**).
- **The F411 is unsuitable for the task in any case:** on the F411 platform only UART1, UART2, UART6 are available (✅ [S50]); all F411 AIOs in the targets repository have 2 UARTs (✅ [S36]).
- **AT32F435:** preferred for "small and budget boards"; the platform lacks `USE_TRANSPONDER`, `USE_DSHOT_DMAR`, PPM/PWM receivers — not critical for the task (✅ [S51]).
- **G4 (G473/G474):** all G4 AIOs found have 3–4 UARTs (✅ [S36]) — the bottleneck.

### 6.3 AIO candidates (UART/I2C/baro — from `config.h` in the Betaflight targets repository ✅; mass/BEC — ArduPilot hwdef README ✅ or ⚠ snippets)

| Board | MCU (flash) | UART | I2C | 5 V BEC | Baro | Mass | Mounting | Price | Target |
|---|---|---|---|---|---|---|---|---|---|
| **Flywoo GOKU GN405 Nano 20A AIO** | F405 (1 MB) | **6** ✅ | I2C1 ✅ | 2 A ⚠ | BMP280/DPS310 ✅ | 8.5 g ⚠ (versions differ) | 25.5 ⚠ | no data | `FLYWOOF405NANO` [S36] |
| **BetaFPV F4 2-3S 20A AIO V1** (stock for Pavo20 Pro/Pro II) | F405 (1 MB) | 5: UART1,3,4,5,6; **UART5 — RX only** (SBUS), UART3 — internal ELRS in the ELRS version ✅ [S52] | I2C1 PB8/PB9 ✅ (on the board — a modification ⚠) | "5V, 2A@4V" ✅ [S52]; ⚠ retail "5V 3A + 9V 2A" | BMP280/DPS310 (SPI) ✅ | 5.92 g ⚠ | stock in Pavo20 | no data | `BETAFPVF405` [S36] — binding to the board ⚠ |
| GEPRC Taker F405 AIO | F405 | 6 ✅ | I2C1 + I2C2 ✅ | no data | DPS310 ✅ | no data | no data | no data | `GEPRC_TAKER_F405AIO` |
| **SpeedyBee F405 AIO 40A / V2** (the author's board) | F405 | 6: UART1 — Bluetooth, UART2 — RX only ✅ [S35][S53] | I2C1 ✅ | "5V Power Out: 2.0A max" ✅ [S53] | DPS310/SPA06 ✅ | 13.6 g ✅ [S53] | 25.5, 33×33 ✅ | no data | `SPEEDYBEEF405AIO` — **test bench**, too heavy for 150–200 g |
| HGLRC Zeus F722 AIO | F722 (512 KB) | 5 ✅ | I2C1 | no data | SPI | 8.2 g ⚠ | 25×25 ⚠ | no data | `ZEUSF722_AIO` |
| Flywoo GOKU F745 Nano AIO | F745 (1 MB) | **7** ✅ | I2C1 + I2C2 ✅ | no data | BMP280 ✅ | no data | no data | no data | `FLYWOOF745NANO` |
| iFlight BLITZ F7 AIO (55 A) | F745 | 8 ✅ | I2C1 + I2C4 ✅ | 2.5 A ✅ [S54] | DPS310 ✅ | no data (Defender 25 F7: 12.8 g ⚠) | — | no data | `IFLIGHT_BLITZ_F7_AIO` |
| GEPRC Taker G4 35A AIO | G474 (512 KB) | **4** ✅ | I2C1 | 3 A ⚠ | drivers are in the config, "NO" in the manual ⚠ — contradiction | 7.7 g ⚠ | 25.5–26.5 ⚠ | no data | `TAKERG4AIO` — too few UARTs |
| NeutronRC F435 Mini AIO | AT32F435G (1 MB) | 5 ✅ | I2C2 | no data | DPS310 ✅ | no data | no data | no data | `NEUTRONRCF435MINI` |
| iFlight BLITZ F435 | AT32F435G | 6 ✅ | I2C1 + I2C2 | no data | ✅ | no data | — | no data | `IFLIGHT_BLITZ_F435` |
| iFlight H743 AIO V2 / Axisflying H7 AIO / NeutronRC H743 AIO | H743 (2 MB) | 7 ✅ | I2C1 + I2C2 ✅ | no data | ✅ | no data | 25.5 ⚠ | no data | `IFLIGHT_H743_AIO_V2`, `AXISFLYINGH7AIO`, `NEUTRONRCH743AIO` |
| Flywoo GOKU H743 Pro (20×20 stack, not AIO) | H743 | 7 ✅ | 2 ✅ | "BEC 5V 3A", "10V 3A" ✅ [S55] | ✅ | no data | 20×20 | no data | `FLYWOOH743PRO` |

**Choice for the 2.2" build.** By UART count, the F405 with 6 UARTs (Flywoo GN405 Nano, GEPRC Taker F405), the F745 and the H743 AIO qualify; the stock BetaFPV F4 2-3S 20A AIO provides 4 full UARTs + RX-only — a fifth consumer (the MTF sensor, which only *transmits* MSP frames) could theoretically be hung on the RX-only UART5, but this is **not confirmed** (no data). The masses of F745/H743 AIOs were not found — for a 150–200 g budget this is a risk. Therefore in the §11 configurations: main — Flywoo GOKU GN405 Nano 20A (6 UARTs, 8.5 g ⚠), backup — BetaFPV F4 2-3S 20A AIO (stock, 5.9 g ⚠); before buying, check the 25.5 mm mounting and the BEC current on the manufacturers' pages.

### 6.4 "Flight controller + Linux/NPU" boards
According to open official sources, **no board with built-in Linux/NPU runs Betaflight**: ModalAI VOXL 2 (QRB5165, 15 TOPS, 16 g, PX4; ArduPilot ≥ 4.6) ✅ [S56]; Bitcraze Crazyflie + AI deck (GAP8, "For the camera and the GAP8 no out-of-the-box functionality") ✅ [S57]; Holybro Pixhawk Jetson Baseboard — 190 g ✅ [S58]. Betaflight itself describes the companion as an external computer "such as a Raspberry Pi or NVIDIA Jetson connected over USB or UART" ✅ [S2]. The Betaflight 2026.6 autopilot is "experimental and only tested in simulation (SITL)… not flight-ready" ✅ [S5]. The announced "AI flight controllers" of 2025–2026 (Bluemag Pi, MULTIROTOR CoPilot, IVCAN) — snippets only, not verified.

### 6.5 Betaflight: what each version provides (✅ tags and documents)
| Version (tag date) | Altitude/position hold | Optical flow | MSP override |
|---|---|---|---|
| 4.5.5 (28/29.06.2026) | no | no MTF drivers | present; when frames stop, values are held indefinitely |
| 2025.12.1 (25/26.12.2025) … 2025.12.5 (28/29.06.2026) | Altitude Hold + Position Hold **by GPS only** ("A GPS is essential") [S1]; `pos_hold_without_mag` | MTF-01/02/01P/02P drivers (MSP), `opticalflow_hardware = MT`, but **do not feed position hold** (in the source `altitude_source` is only DEFAULT/BARO_ONLY/GPS_ONLY) [S26 @2025.12.5]; `feature RX_MSP` by name does not work [S5] | without timeout |
| **2026.6.1 (02/03.08.2026), 2026.6.2 (16/17.09.2026)** | 3D position estimator (GPS + accelerometer + flow + rangefinder); **Position Hold without GPS** (`poshold_position_source = AUTO/GPS_ONLY/OPTICALFLOW_ONLY`, `poshold_opticalflow_quality_min` = 30, `poshold_opticalflow_max_range` = 400 cm by default) [S5][S31]; `trust_mag` (OFF by default), `poshold_without_mag` removed; "Optical flow position hold is heading-agnostic" [S30] | officially only the **Upixel UP-T1-001-Plus** is named ("Range: 2.5 cm to 12 m", UART 115200); the estimator code is sensor-agnostic (`sensors(SENSOR_OPTICALFLOW) && sensors(SENSOR_RANGEFINDER)…`) — MTF-0x formally go through the same path [S29] | timeout 300 ms (`RX_MSP_RC_FRAME_FRESH_MS`) [S24] |
| 2026.12 (not released as of 01.11.2026) | — | PR #15832: the MT and PB04 drivers open their own UART with the native protocol, "MSP can no longer share a UART with a rangefinder or optical flow sensor", "I've just tested with an MTF01 and it flew perfectly" (opened 13.10.2026) [S59]; PR #15670 — fix for flow-only hold [S60] | `serial` becomes read-only, ports are set by `msp_uart_1…`, `gps_uart` [S19] |

Dates: the date of the tag's commit in the repository (time zone +10/+11) — hence "28/29" and the like.

**Field reports on MTF in Betaflight (✅ opened, but this is a forum):** issue #14883 (opened, Jan. 2026): MTF-02 "not really getting a "lock"", MTF-02P "not detected", `FEATURE_RANGEFINDER/OPTICALFLOW` not enabled by default [S61]; a comment on PR #14922 (17.08.2026, 2026.6.1, MTF02, `BETAFPVF405`): "the performance of both ALTHOLD and POSHOLD has not been as stable or consistent as I had hoped" — unanswered by the maintainers [S62]. Conclusion: **as of November 2026, indoor position hold on Betaflight + MTF works "in code" but is confirmed neither by documentation nor by successful reports**; confirmation exists only for the UP-T1 (by the PR author, on a Caddx Protos) and for the MTF01 in the not yet released 2026.12.

### 6.6 Control from the computer over MSP (✅ [S2])
- Two schemes: `feature RX_MSP` (the computer is the only receiver: **"bench use only"**) and **MSP override** (a real receiver + channel replacement by mask while the pilot holds the `MSP OVERRIDE` switch). For flight — override only: `set msp_override_channels_mask = 15` (channels 1–4), ARM and kill stay on the receiver: "**ARM must not sit on an MSP-driven channel.** Nothing in the firmware prevents this".
- Rate: "Send continuously at a steady rate (25 to 50 Hz works well)"; up to 18 channels; values outside 885–2115 µs are "silently clamped"; **every frame must contain all channels up to the highest in the mask**, otherwise the missing ones are reset to 0 → `rx_min_usec` (in 4.5.x/2025.12.x this drops the throttle).
- Betaflight processes MSP in the SERIAL task at the `serial_update_rate_hz` rate (default 100, range 100–2000) ✅ [S43]; an `MSP_SET_RAW_RC` frame of 16 channels = 38 bytes ≈ 3.3 ms at 115200 🧮.
- Pre-flight checklist (props off): read `MSP_RC` after sending a template; check behavior with a "dead" sender; check a short frame; make sure ARM over MSP does not change.
- Python libraries: YAMSPy 0.3.3 (2021, GPL, no automated tests) ✅ [S63]; pymsp 0.1.0 (03.2026, MIT, framing only) ✅ [S64]; "Any MSP implementation works… or raw struct packing over a serial library" [S2]. For the project it is simpler to write your own minimal client in `communication_real_world/` (v1 frame: `$M<`, size, cmd, payload, XOR), relying on the IDs from `msp_protocol.h` ✅ [S37]: `MSP_STATUS 101`, `MSP_RC 105`, `MSP_RAW_GPS 106`, `MSP_ATTITUDE 108`, `MSP_ALTITUDE 109`, `MSP_ANALOG 110`, `MSP_BATTERY_STATE 130`, `MSP_SET_RAW_RC 200`; sensor bits in `MSP_STATUS`: RANGEFINDER << 4, OPTICALFLOW << 6 (2026.6.2) [S65].

### 6.7 ArduPilot and INAV for indoor position hold — brief, without deciding for the author (✅)
| | Betaflight 2026.6 | INAV 8/9 | ArduPilot 4.6/4.7 |
|---|---|---|---|
| Flow + rangefinder indoors | Position Hold without GPS, new estimator; confirmed only for the UP-T1 (PR author) [S5][S62] | `opflow_hardware = MSP`, rangefinders VL53L0X/L1X (I2C), MSP, Benewake; "GPS-free position hold… (multirotor only)", flow "Works best 10cm-3m above ground" [S66][S67] | EKF3 + Loiter (`EK3_SRC1_VELXY = 5`), FlowHold ("With many vehicles this mode results in wobbling"), MTF-01 over MAVLink, 3901-L0X over MSP [S68][S69][S70] |
| Commands from the computer | MSP override, channel mask, 300 ms timeout (2026.6) [S2] | "MSP_SET_RAW_RC at 5Hz or faster", `msp_override_channels` + "MSP RC Override" mode [S71] | MSP-RC **absent** (telemetry/OSD/sensors only); control — MAVLink `RC_CHANNELS_OVERRIDE`, timeout `RC_OVERRIDE_TIME` (3 s) [S72][S73] |
| Hardware | F405 1 MB: feature set "If the firmware is too large, the build fails" (not verified) | F411 dropped ("General support for STM-F411 processors ended in 7.1.2"), F405/F722/AT32/H743 supported [S74] | on a 1 MB F405/F745-AIO the standard builds include `minimize_fpv_osd.inc`, where `AP_OPTICALFLOW_ENABLED 0` → a custom build or an H743 is needed [S75] |
| For our code | the MSP protocol is already in place (`profiles/fpv_f405.json`) | MSP compatible, a different set of commands/settings | switching the stack to MAVLink |

### 6.8 Pinout of the author's board — verified against the sources (✅)
`serial.h` (identical in 2025.12.5 and 2026.6.2): `FUNCTION_MSP = 1`, `FUNCTION_GPS = 2`, `FUNCTION_RX_SERIAL = 64`, `FUNCTION_VTX_MSP = 131072` → in the dump `serial 2 131073` = MSP | VTX_MSP (DJI on UART3) ✅ [S23]. `SERIAL_PORT_USB_VCP = 20`, `serial 0` = UART1 (legacy numbering) ✅ [S23][S19]. Both items from "unverified" in `profiles/fpv_f405.json` are confirmed.

## 7. Position sensors

### 7.1 Indoors: optical flow + ToF
Support in Betaflight (✅ [S4][S45]): `rangefinder_hardware`: 2025.12 — HCSR04, TFMINI, TF02, MTF01, MTF02, MTF01P, MTF02P, TFNOVA; 2026.6 — + Nooploop TOFSense (F/FP/F2/F2P/F2PH/F2MINI), UPT1. `opticalflow_hardware`: MT (2025.12), UPT1 (2026.6). **No drivers for**: Matek 3901-L0X, a standalone PMW3901, VL53L0X/L1X (I2C), TF-Luna, HereFlow (CAN). MTF sensors over MSP "need an MSP port on the UART… The firmware opens one automatically" (2025.12/2026.6) ✅ [S19]; from 2026.12 — their own UART and native protocol [S59].

| Sensor | Mass | Interface | Range/conditions | Betaflight | Price | Source |
|---|---|---|---|---|---|---|
| **MicoAir MTF-02P** | 1.5 g ⚠ (1.8 g weighed ⚠) | UART 115200 LVTTL 3.3 V, MSP/MAVLink/Micolink, 50 Hz ⚠ | ToF 6 m @ 90 % reflectance / 1 klx, 4 m @ 70 klx; dead zone 2 cm; flow: FOV 42°, > 60 lx, > 8 cm, up to 7 m/s @ 1 m ⚠ | `MTF02P`: maxRange 600 cm, delay 20 ms ✅ [S27] | no data | ⚠ micoair.com/robofusion; MSP2 0x1F01/0x1F02 ~50 Hz ✅ [F16] |
| **MicoAir MTF-01** | 4.5 g ✅ | UART 115200, 100 Hz, protocols Micolink / MSP / Mavlink_APM / Mavlink_PX4 ✅ | ToF 0.02–8 m, accuracy 2 %, up to 70 klx; flow FOV 42°, > 60 lx, > 80 mm; 500 mW, 4.0–5.5 V ✅ | `MTF01`: maxRange 800 cm, delay 10 ms ✅ | no data | ✅ MicoAir manual [F16] |
| MicoAir MTF-01P | ≈8 g ⚠ | UART 115200, 100 Hz ⚠ | laser 12 m @ 600 lx / 8 m @ 60 klx ⚠ | `MTF01P`: 1200 cm ✅ | no data | ⚠ |
| MicoAir MTF-02 | no data | UART/MSP | — | `MTF02`: 250 cm ✅ | no data | — |
| Upixel UP-T1-001-Plus | no data | UART 115200 ✅ | 2.5 cm – 12 m ✅ | `UPT1` (2026.6) — **the only sensor named in the release notes for GPS-free hold** ✅ [S5][S28] | no data | — |
| Matek 3901-L0X | 2 g ⚠ | UART MSP | 8–200 cm ⚠; "The lidar… is very short range" (ArduPilot) ✅ | **no driver** ✅ (INAV/ArduPilot — yes) | £24–25 ⚠; retailer: discontinued ⚠ | [S70] |
| Benewake TFmini-S (rangefinder only) | ≈5 g ✅ (ArduPilot: TFmini 5 g) | UART/I2C | 0.1–12 m ⚠ | `TFMINI` 40–1200 cm, 100 Hz ✅ (S version not confirmed) | $44–60 ⚠ | [S76] |

General flow limitations (✅): texture and light are needed ("Find a location with a textured surface and good lighting" — ArduPilot [S69]); the PMW3901 works "between 80 mm and infinity", an external rangefinder is "required" (PX4 [S77]); ArduPilot does not allow climbing above `RNGFNDx_MAX` with flow-only [S69]; Betaflight cuts off flow at a quality threshold of 30 and a height of `poshold_opticalflow_max_range` 400 cm [S31]. ToF behavior over glass/mirror — **no data**.

### 7.2 Outdoors: GPS + compass
- Betaflight: "UBlox M6 through M10 modules are supported", recommended rate 10 Hz, 20 Hz — M10 only at 115200 ✅ [S10]; compass — QMC5883L "We recommend using this mag… Discontinued in 2025 and replaced by the QMC5883P", the IST8310 requires custom alignment ✅ [S9][S4]; "In most 5" or smaller drones, Mag is too noisy to be useful… A magnetometer is useful only if the GPS unit can be mounted well away from any other electronics and wiring" ✅ [S10]. In 2026.6 the compass is **untrusted** by default (`trust_mag = OFF`): without it, straight-line flight is needed to calibrate the heading from GPS ✅ [S5].
- Candidates (all masses ⚠, manufacturers' pages not opened):

| Module | Mass | Size | Compass | Price | Note |
|---|---|---|---|---|---|
| Flywoo GOKU GM10 Nano V3 (with compass) | 2.2–2.8 g ⚠ | 12×17×5 mm ⚠ | QMC5883L ⚠ | no data | "1.5 g" is not confirmed |
| NewBeeDrone M10Q | 2.16 g ⚠ | 17×12×5 ⚠ | QMC5883 ⚠ | no data | |
| Walksnail WS-M181 | ≈4.3 g (3 g in a review) ⚠ | 18×18×4.6 ⚠ | QMC5883 or IST8310 — sources disagree ⚠ | $16.99 ⚠ | |
| HGLRC M100-5883 | 7.73 g ⚠ | 21×21×8 ⚠ | QMC5883 ⚠ | no data | |
| Matek M10Q-5883 | 8 g ⚠ | 20×20×12.4 ⚠ | QMC5883L ⚠ | no data | |

For a 150–200 g aircraft the GPS module is an option for outdoors only; indoors it is not needed, and together with the compass it is 2–5 g that are better given to the battery.

## 8. Cameras

### 8.1 Filming camera and video link
| System | Mass | Camera | Recording | Latency | Onboard video output for a computer | Price |
|---|---|---|---|---|---|---|
| **DJI O4 Air Unit Pro** | 15.6 g unit / 32 g with camera; antenna 2.1 g × 2 ⚠ | 1/1.3", FOV 155°, 12 mm equiv., f/2.8 ⚠ | 4K/120, 130 Mbit/s, microSD ⚠ | 15 ms (Goggles 3, Racing) ⚠ | **not documented** (USB-C — activation/firmware/storage) | $289–349 retail ⚠; camera module $109 (DJI Store) ⚠ |
| DJI O4 Air Unit | 5.1 g / 8.2 g with camera; antenna 0.75 g ⚠ | 1/2", 4K/60 ⚠ | 100 Mbit/s, 23 GB built-in, no SD ⚠ | 20 ms (Goggles 3), 24 ms (N3) ⚠ | no | ≈$109 ⚠ |
| Walksnail Avatar HD Mini 1S Lite | camera 1.8 g, VTX 5.1–6.8 g ⚠ | 1/2.7", 170° ⚠ | DVR 1080p60 to built-in memory 8/32 GB ⚠ | ≈22 ms ⚠ | no (USB — download recordings) | no data |
| Walksnail Moonlight (4K) | 38.5–43 g ⚠ | 1/1.8" ⚠ | 4K/60, 150 Mbit/s, EIS ⚠ | — | no | no data |
| HDZero Nano V3 + Whoop Lite VTX | camera 2.2 g ✅, VTX ⚠ 4.5 g | 1/2", D 155° ✅ | **the VTX does not record video** (no onboard DVR in the documentation) ✅ | — | no ✅ | no data |
| Analog (Caddx Ant Lite 1.7 g + BetaFPV M03 VTX 1.1 g ⚠) | ≈2.8 g ⚠ | — | no | — | CVBS exists, but digitizing on a Pi: ADV728x-M bridge — "There are no known commercially available boards using these chips" ✅ [B20] | — |

**One camera for both filming and recognition is impossible according to the sources.** Neither DJI, nor Walksnail, nor HDZero documents a way to get a live stream from the onboard unit; the DJI webcam mode exists only on DJI action cameras ⚠. The only documented live output is from the DJI Goggles 3 to a phone (USB-C OTG or Wi-Fi via DJI Fly) ⚠ — latency not published. OSD over MSP DisplayPort in digital systems is rendered in the goggles and is not "burned into" the onboard recording (Betaflight: "OSD data is sent via a UART from the FC to the VTX… a separate OSD data feed is sent alongside the video stream to the goggles") ✅ [S41].

O4 Pro power: input 7.4–26.4 V, BEC ≥ 13.5 W (9 V/1.5 A) ⚠ [F12]; measured by Oscar Liang ≈10.5 W at 1200 mW and ≈7.4 W at 25 mW ⚠ [F13]. O4 (not Pro): 3.7–13.2 V, BEC ≥ 10 W (5 V/2 A) ⚠.

### 8.2 Camera for gestures (for the companion computer)
| Camera | Sensor | FOV | Shutter | Modes | Mass | Price | Compatibility |
|---|---|---|---|---|---|---|---|
| **Raspberry Pi Camera Module 3 Wide** | IMX708 12 MP | H 102° / V 67° ✅ | rolling | 2304×1296p56, **1536×864p120** ✅ | 4 g ✅ | $35 ⚠ | Pi (libcamera IMX708 ✅); Radxa Zero 3W — **not in the official list** (which has OV5647/IMX219/Radxa 8M) ✅ |
| Raspberry Pi Camera Module 3 | IMX708 | H 66° / V 41° ✅ | rolling | same | 4 g ✅ | ≈$25 ⚠ | same |
| Raspberry Pi Camera Module 2 / Radxa Camera 8M 219 | IMX219 8 MP | H 62° / V 49° ✅ | rolling | 640×480p206 ✅ (Radxa: 30 fps ✅) | 3 g ✅ / no data | no data | Pi, Radxa Zero 3W ✅ |
| Arducam OV9281 (B0162) | 1 MP mono | 166° diag. ⚠ | **global** | 1280×800@60/120 ⚠ | no data | 32.70 € ⚠ | OV9281 is in the libcamera list ✅ |
| Raspberry Pi Global Shutter Camera | IMX296 1.6 MP | depends on lens (C/CS) | **global**, exposure down to 30 µs ✅ | 1456×1088p60 ✅ | **34 g** ✅ | $50 ⚠ | too heavy |
| Luckfox SC3336 | 3 MP | D 98.3° / H 84° ⚠ | rolling | 30 fps ⚠ | 10–13 g ⚠ | $8.99 ⚠ | Luckfox only |
| Sipeed GC4653 (MaixCAM) | 4 MP | D 90° / H 81° ✅ | rolling | 720p60 ✅ | no data | — | MaixCAM; there is an SC035HGS global VGA 180 fps ✅ |

**Rolling vs global shutter:** no studies of the effect of rolling shutter specifically on hand/pose landmarks were found (**no data**); the model cards warn about **motion blur**: "The difficulty generally increases with more blurriness, more occlusions, and more image noise" ✅ [M4]. Conclusion: for gestures a short exposure (light!) and 60–120 fps matter more than a global shutter; the Raspberry Pi GS camera (34 g) does not fit the budget.

**Field of view (🧮 from the official FOVs):** frame width = 2·d·tan(FOV/2). CM3 Wide (V 67°): frame height 1.32·d → a 1.75 m person with a 25 % margin fits entirely from d ≳ 1.7 m; CM3 standard (V 41°) — from d ≳ 2.9 m. A palm of ≈0.1 m on the Wide at 1536×864: ≈62 px at 1 m, ≈16 px at 4 m; the MediaPipe palm detector works on a 192×192 frame ✅ [M4] → at 3–4 m the palm is ≈2–3 px — **detecting hands over the whole frame at distance is unrealistic**, an ROI for the hands from the pose is needed (as in MediaPipe Holistic ✅ [M2]). BlazePose is out of scope beyond 4 m ✅ [M3]. This is consistent with the author's SineControl idea (body signals at distance).

### 8.3 Codecs for recording/streaming debug video
Pi Zero 2 W — hardware H.264 (rpicam-vid "uses hardware H.264 encoding" ✅ [B20]; 1080p30 ⚠); RK3566 — H.264/H.265 up to 1080p60 ⚠; SG2002 — 2K@30 ✅; RV1106 — 5M@30 ⚠.

## 9. Frame, motors, propellers, battery

> All masses and prices in this section are ⚠ from search results (manufacturers' and shops' pages were not opened). Thrust — manufacturers' tables as retold by retailers; **not a single thrust table for the 1404 on a ducted 63 mm propeller was found**.

### 9.1 2–2.5" ducted frames
| Frame | Mass | Wheelbase / propeller | FC mounting | Motors | Price | Ready-built aircraft as a reference |
|---|---|---|---|---|---|---|
| **BetaFPV Pavo20 Pro II frame** | 35.7 g (with O4 Pro bracket) + duct 17.8 g = **53.5 g** ⚠ | 93.9 mm / 2.2" (Gemfan 2218) | "26×26 mm" ⚠ (whoop pattern) | 11xx, M1.4 | $15.99 (+ duct $5.99) ⚠ | Pavo20 Pro II 3S + O4 Pro: 107.7 g without battery ⚠; 4S: 113.3 g ⚠ (Oscar Liang) |
| **GEPRC DarkStar22 (GEP-DS22)** | 50.4 ± 5 g ⚠ | 100 mm / 2.2" (Gemfan 2219) | no data | 1104 (SPEEDX2 7500KV) | $38.99 ⚠ | BNF O4 Pro ELRS 126.8 g ⚠ |
| GEPRC DarkStar25 (GEP-DS25) | 77.2 g ⚠ | 115 mm / 2.5" | 25.5×25.5 ⚠ | 1404, 9×9 | up to $39.99 ⚠ | BNF O4 Pro 180 g ⚠ |
| iFlight Defender 25 O4 frame | 90 g ⚠ | 112 mm / 2.5" | 25.5×25.5, stack ≤ 25 mm ⚠ | 9×9 | €50 / $39.99 ⚠ | BNF 170 ± 5 g; **MTOW ≤ 249 g** (the only frame with a stated MTOW) ⚠ |
| SpeedyBee Bee25 frame | 68 ± 2 g ⚠ | 120 mm / 2.5" | 25.5×25.5, stack 18 mm ⚠ | 9×9 (1404) | $34.99 ⚠ | guard protection, not a full duct; BNF without video 122–124 g ⚠ |
| GEPRC Cinebot25 V2 | 110 ± 5 g ⚠ | 123 mm / 2.5" | — | 1404 | €53 ⚠ | BNF O4 Pro 219 g ⚠ — outside the budget |
| GEPRC DarkStar20 / Flywoo FlyLens 85 / Happymodel Mobula8 | 26 / 27 / 11.5 g ⚠ | 85–90 mm / 2" (51 mm) | 25.5×25.5 | 1102/1003 (2S) | $5–25 ⚠ | 2S class: < 50 g thrust per motor — cannot lift the O4 Pro + computer (🧮 §9.2) |

**Conclusion:** only 2.2" frames (Pavo20 Pro II, DarkStar22) fit within 150–200 g with an O4 Pro and a computer. No manufacturer states room for a 65×30 mm board (**no data**) — a 3D-printed bracket is needed (the Bee25 has a stack height of 18 mm, the Defender 25 — 25 mm ⚠).

### 9.2 Motors (3S/4S, 1104–1404) and thrust calculation
Requirement 🧮: by Oscar Liang's rule for slow cinematic flying, "aim for a thrust-to-weight ratio higher than 3:1 or even 4:1" ⚠ [F2] → for an AUW of 200 g, 600–800 g of total thrust is needed (150–200 g per motor).

| Motor | Mass | KV / S | Thrust (source conditions) | Price | Source |
|---|---|---|---|---|---|
| **BetaFPV LAVA 1104 7200KV (3S) / 5500KV (4S)** | 5.3 g ⚠ | 3S / 4S | table (a copy of BetaFPV data): GF 2.2" 3-blade, **12 V**: 50 % — 82 g @ 2.29 A; 80 % — 163 g @ 5.91 A; 100 % — **234 g @ 10.2 A**, 122.5 W; manufacturer: "max thrust… more than 230g", efficiency "4.7g/w… at low throttle… 1.9g/w" at full ⚠ | $12.99 ⚠ | [F1][F6] |
| GEPRC SPEEDX2 1104 7500KV | 5.2 g ⚠ | 3S | bench test on **2S** (7.4 V), GF 2219-3: 100 % — 148.8 g @ 57 W; on 3S — no data ⚠ | no data (USD) | [F6] |
| SpeedyBee 1404 V2 4600KV | 9.12 g ⚠ | 4S | GF3016R (3", not ducted): 100 % — 431.5 g @ 12.85 A; 30 % — 64.9 g @ 0.96 A, 4.18 g/W ⚠ | ≈$19 ⚠ | [F6] |
| T-Motor F1404 3800KV | 9.34 g ⚠ | 3–4S | GF3016 ≈324 g (LIGPOWER, ~15.8 V) ⚠ | $18–21 ⚠ | [F7] |
| iFlight XING2 1404 4600KV | 8.5–9.3 g ⚠ | 2–4S | tables for 2.5": no data | $16–21 ⚠ | [F8] |
| Emax ECO 1404 3700KV | 8.6 g ⚠ | 2–4S | "355 g on 4S" (propeller not named) ⚠ | $13–14 ⚠ | [F8] |

Calculation 🧮 for 2.2"/1104 7200KV on 3S: 4 × 234 g = 936 g → T/W ≈ 4.9:1 at 190 g (manufacturer data at 12 V, not an independent bench). Hovering 190 g ≈ 47.5 g/motor → per the table between 30 and 50 % throttle (≈1.3 A/motor) — consistent with the measured hover of the Pavo20 Pro II 4S "around 28% throttle" ⚠ and a review "about 39% with an O4 Pro… 680mAh" on 3S ⚠ [F2][F1].

### 9.3 Propellers
| Propeller | Mass each | For | Price |
|---|---|---|---|
| **Gemfan 2218-3** (stock for Pavo20 Pro/Pro II) | 0.58 g ⚠ (sources differ: 2.32 g/set) | Pavo20 Pro II duct | no data |
| Gemfan 2219-3 (stock for DarkStar22) | no data | DarkStar22 | — |
| HQProp 51MMX3 | 0.47 g ⚠ | 85–90 mm whoop | $1.89/4 ⚠ |
| Gemfan D63-3 / HQ DT63MMX3 V2 | 1.4 / 1.13 g ⚠ | 2.5" ducts | $2.49–5.49/4 ⚠ |

### 9.4 Batteries
| Battery | Mass | Energy 🧮 | Price | Note |
|---|---|---|---|---|
| **BetaFPV LAVA 3S 550 mAh 75C (LiHV)** | 43.2 g ⚠ | 6.27 Wh (manufacturer) ⚠ | $19.99 for 2 ⚠ | recommended for the Pavo20 Pro II ⚠ |
| BetaFPV LAVA 3S 450 75C | 37.8 g ⚠ | 5.1 Wh 🧮 | $19.99 for 2 ⚠ | |
| GNB 3S 550 100C HV | 43 g ⚠ | 6.3 Wh 🧮 | — | |
| GNB 3S 650 120C HV | 53 g ⚠ | 7.4 Wh 🧮 | $12–18 ⚠ | |
| **BetaFPV LAVA II 4S 580 / 680** | 55 / 64.2 g ⚠ | 8.8 / 10.3 Wh 🧮 (3.8 V/cell) | from $29.99 ⚠ | recommended for the Pavo20 Pro II 4S ⚠ |
| GNB 4S 450 HV 80C / 550 90C / 650 HV 120C | 51–52 / 57 / 70 g ⚠ | 6.8 / 8.1 / 9.9 Wh 🧮 | $13–25 ⚠ | |
| Li-ion 18650 3S1P (Molicel P30B ≈47 g/cell) | ≥ 141 g cells only 🧮 | — | — | unrealistic for 150–200 g |

Measured reference values (⚠ reviews): Pavo20 Pro II 3S + O4 Pro — 4–6.5 min on a 3S 550; Pavo20 Pro II 4S — ≈6 min of mixed flying on a 4S 580, claimed 8:30; Pavo20 Pro + O4 Pro: 450 → 4–5 min, 550 → 5–6 min, 650 → a little over 6 min ("a bigger battery doesn't seem to offer significant longer flight time but makes it fly worse") [F2]. The measured hover current of any 2–2.5" cinewhoop with an O4 Pro — **no data**.

## 10. ELRS receiver and power

### 10.1 Receiver
ExpressLRS on micro aircraft: "Whoops / Toothpicks / Light aircraft: Size is probably the most important feature, with a light small receiver and an onboard antenna being the best choice"; antenna range: "Ceramic antenna < Mini Dipole… < Half-wave Dipole"; "tucking a tiny receiver's ceramic antenna deep inside a stack behind carbon reduces its performance" ✅ [E6]. ARM — on AUX1 (sent in every packet) ✅ [E5].

| Receiver | Mass ⚠ | Antenna | Price |
|---|---|---|---|
| **HappyModel EP2** | 0.44 g | SMD ceramic | no data |
| HappyModel EP1 | 0.42 g (without antenna) | IPEX → dipole (better range) | no data |
| BetaFPV ELRS Lite V1.2 flat | 0.46 g | flat ceramic | no data |
| RadioMaster RP2 | 0.55 g | ceramic | no data |
| RadioMaster RP1 | 2.2 g with a 65 mm antenna | dipole | no data |

Indoors with Wi-Fi: interference shows up as a drop in LQ "well before the sensitivity limit"; doubling the power gives ≈ +10 % range ✅ [E2] — for an apartment/hall 25–100 mW is enough, more important is the antenna sticking out of the duct.

### 10.2 Power for the companion computer
- Consumers: Pi Zero 2 W — "Typical bare-board active current consumption" 350 mA, 2 A PSU, "All models require a 5.1V supply" ✅ [B2]; measured 280 mA idle / 580 mA stress ⚠ [B19]; Radxa ZERO 3W — 5 V only, "5V/2A or higher" ✅ [B10], 0.9 W idle / 2.6 W under load ⚠; Luckfox Core1106 — peak 467 mA ✅ [B8]; MTF-02P 40 mA ⚠; MTF-01 500 mW ✅.
- Flight controller BEC: BetaFPV F4 2-3S 20A AIO "5V, 2A@4V" ✅ [S52]; Flywoo GN405 Nano 5 V 2 A ⚠; SpeedyBee F405 AIO "5V Power Out: 2.0A max" ✅ [S53]. Betaflight Design Guidelines: 5 V "at least 1A, preferably 1.5A to 2A" ✅ [S49]. **For the computer I recommend a separate regulator from the battery** (isolation from ESC sags; neither Betaflight nor Raspberry Pi has official recommendations on an LC filter for a companion — **no data**; PX4 advises separating power and signal wires and using twisted pairs ✅ [F21]).

| Regulator | Input → output | Mass | Price |
|---|---|---|---|
| **Pololu D24V22F5** | 5.3–36 V → 5 V 2.5 A ⚠ | 2.3 g ⚠ | $18.95 ⚠ |
| Pololu D36V28F5 | up to 50 V → 5 V 3.2 A ⚠ | 3.3 g ⚠ | $20.45 ⚠ |
| Matek Micro BEC 6–30 V → 5/9 V | 1.5 A continuous (2.5 A for 5 s) ⚠ — **not 2 A** | 1 g ⚠ | no data |

Example 🧮: 3S 550 mAh (6.27 Wh) at a total consumption of 60–78 W (§11.4) → the computer's share is 2–3 W ≈ 4 %; the main consumer after the motors is the O4 Pro (7.4–10.5 W ⚠).

## 11. Configurations: main and backup

> All masses below come from §3–10 with the same markers (✅/⚠/🧮). Sums are 🧮. Two items without a source are set as **assumptions** and highlighted: the mass of the Radxa ZERO 3W (not published) and the mass of wires/fasteners/3D printing.

### 11.1 Configuration A (main): 2.2" duct, O4 Pro, Radxa ZERO 3W companion computer
| # | Item | Candidate (backup) | Mass, g | Price ⚠ | Section reference |
|---|---|---|---|---|---|
| 1 | Frame + duct | BetaFPV Pavo20 Pro II frame kit + duct (GEPRC DarkStar22 50.4 g) | 53.5 ⚠ | $15.99 + $5.99 | §9.1 |
| 2 | Motors ×4 | BetaFPV LAVA 1104 7200KV (3S) (GEPRC SPEEDX2 1104 7500KV) | 21.2 ⚠ | 4 × $12.99 | §9.2 |
| 3 | Propellers ×4 | Gemfan 2218-3 | 2.3 ⚠ | no data | §9.3 |
| 4 | AIO flight controller | Flywoo GOKU GN405 Nano 20A (6 UART) (BetaFPV F4 2-3S 20A AIO V1, 5 UART, 5.9 g) | 8.5 ⚠ | no data | §6.3 |
| 5 | Video link | DJI O4 Air Unit Pro + 2 antennas | 36.2 ⚠ | $289–349 | §8.1 |
| 6 | Companion computer | Radxa ZERO 3W 2–4 GB (Raspberry Pi Zero 2 W — 10 g ⚠) | **12 — assumption** (mass not published; a board of the same 65×30 mm format as the Zero 2 W = 10 g ⚠) | $42–46 | §3 |
| 7 | Camera for gestures + 22→15 pin ribbon cable | Raspberry Pi Camera Module 3 Wide (for Radxa, check IMX708 support — not in the list; backup Radxa Camera 8M 219 / CM2 3 g) | 4 ✅ + 1.5 ⚠ | $35 | §8.2 |
| 8 | Flow + ToF | MicoAir MTF-02P (MTF-01 4.5 g ✅) | 1.8 ⚠ | no data | §7.1 |
| 9 | Receiver | HappyModel EP2 (EP1 with a dipole) | 0.44 ⚠ | no data | §10.1 |
| 10 | BEC for the computer | Pololu D24V22F5 5 V 2.5 A | 2.3 ⚠ | $18.95 | §10.2 |
| 11 | Wires, standoffs, bracket for the 65×30 board (3D-printed) | — | **6 — assumption** | — | — |
| | **Dry mass** | | **≈149.7** 🧮 | | |
| 12a | Battery (indoors) | BetaFPV LAVA 3S 550 75C | 43.2 ⚠ | $19.99/2 | §9.4 |
| 12b | Battery (4S option, 1104 5500KV motors) | BetaFPV LAVA II 4S 580 | 55 ⚠ | from $29.99 | §9.4 |
| 13 | GPS + compass (outdoors only, optional) | Flywoo GM10 Nano V3 with compass | +2.2–2.8 ⚠ | no data | §7.2 |
| | **AUW 3S** | | **≈193** 🧮 (≈196 with GPS) | | |
| | **AUW 4S** | | **≈205** 🧮 — **exceeds 200 g**; fits only with the O4 (not Pro) or without a separate BEC | | |

Check 🧮: the reference ready-built Pavo20 Pro II 3S with O4 Pro — 107.7 g without battery ⚠; our dry mass of 149.7 g = +42 g (computer 12 + camera 5.5 + MTF 1.8 + BEC 2.3 + fasteners 6 + FC/receiver difference ≈ 14). Reasonable: the discrepancy is explained by the added payload.

**Thrust-to-weight ratio 🧮 (A, 3S):** 4 × 234 g = 936 g / 193 g = **4.8:1** per the manufacturer's table (12 V). For 4S/5500KV there is no table (**no data**); the manufacturer claims 6.2:1 for the BNF with O4 Pro ⚠.

### 11.2 Configuration B (backup): the same frame, DJI O4 (not Pro), Raspberry Pi Zero 2 W
| Changes relative to A | Mass, g |
|---|---|
| DJI O4 Air Unit + antenna instead of O4 Pro | 8.95 ⚠ (−27.2) |
| Raspberry Pi Zero 2 W instead of Radxa | 10 ⚠ (−2) |
| BetaFPV F4 2-3S 20A AIO V1 instead of Flywoo | 5.9 ⚠ (−2.6) |
| **Dry mass** | **≈118** 🧮 |
| **AUW with LAVA 3S 550** | **≈161** 🧮 |
| **AUW with LAVA II 4S 580** | **≈173** 🧮 |

Pros of B: mass margin → 4S and longer flight; the O4 camera is 4K/60, 1/2" ⚠ (worse in the dark than the Pro's 1/1.3"). Cons: the Pi Zero 2 W is CPU only (§4), 512 MB; on the BetaFPV board the fifth UART is RX only.

### 11.3 Configuration C (no companion computer — the "ground" option)
Like A, but without items 6, 7, 10 and part of 11 → dry ≈128 g 🧮, AUW 3S ≈171 g, 4S ≈183 g. Gestures are recognized by the phone — either by the phone's own camera looking at the person, or (the author's chosen variant) from the O4 Pro live view that the DJI Goggles 3 share to DJI Fly over Wi-Fi or USB-C (official feature ⚠; delay not measured), commands go over ELRS through CRSF into the TX module or the transmitter's trainer input (§5.3). Position hold — Betaflight 2026.6 with the MTF-02P. This is the fastest path to working gestures and the safest (a pilot with a transmitter in the loop); it can be built first and the companion computer added later (A/B already provide UARTs and power for it).

### 11.4 Flight time estimate 🧮 (formula and anchors)
- Formula: t = 0.8 · E_batt / P_total, where 0.8 is the usable capacity fraction (assumption), P_total = P_motors + P_load.
- P_motors: for 190 g, with the LAVA 1104 efficiency of "4.7 g/W at low throttle … 1.9 g/W at full" ⚠, 3.0–4.0 g/W at hover is assumed → **48–63 W**.
- P_load: O4 Pro 7.4–10.5 W ⚠ [F13]; computer 2–3 W (Radxa 2.6 W under load ⚠ / Pi Zero 2 W 1.75–3 W ⚠); MTF-02P 0.2 W ⚠; receiver, FC — < 1 W → **≈10–15 W**.
- A, 3S 550 (6.27 Wh ⚠): 5.0 Wh / (58–78 W) = **3.9–5.2 min**. Anchor: Pavo20 Pro II 3S + O4 Pro (151 g) — 4–6.5 min in reviews ⚠; our aircraft is 42 g heavier → closer to the lower bound.
- B, 4S 580 (8.8 Wh 🧮): 7.05 Wh / (45–60 W, O4 instead of Pro ≈ −3 W) = **7–9 min**. Anchor: Pavo20 Pro II 4S + O4 Pro (168 g) — ≈6 min of mixed flying, claimed 8:30 ⚠.
- The main reserve of time is not the computer (≈4 % of the energy) but the O4 Pro (≈15 %) and mass.

### 11.5 Shopping list (A; prices ⚠ — reference values from search results, in Russia they will be different)
1. BetaFPV Pavo20 Pro II frame kit + whoop duct — $16 + $6.
2. BetaFPV LAVA 1104 7200KV ×4 — $52.
3. Gemfan 2218-3 (set) — price: no data.
4. Flywoo GOKU GN405 Nano 20A AIO (or BetaFPV F4 2-3S 20A AIO V1) — price: no data.
5. DJI O4 Air Unit Pro — $289–349.
6. Radxa ZERO 3W 2–4 GB (+ microSD, if without eMMC) — $42–46.
7. Raspberry Pi Camera Module 3 Wide + 22→15 pin ribbon cable — $35 + ≈$2.
8. MicoAir MTF-02P — price: no data.
9. HappyModel EP2 — price: no data.
10. Pololu D24V22F5 — $19.
11. BetaFPV LAVA 3S 550 75C ×2 — $20.
12. Outdoor option: Flywoo GOKU GM10 Nano V3 with compass — price: no data.
13. For option B: DJI O4 Air Unit (≈$109), Raspberry Pi Zero 2 W (£14.40), LAVA II 4S 580 (from $30).
Total for A without the items with "no data": ≈$500–560 🧮.

### 11.6 Risks
- **Mass on the edge:** A/3S ≈193 g with two assumptions (12 + 6 g); if exceeded — switch to the O4 (not Pro) (−27 g) or remove the separate BEC.
- **Onboard gestures are not confirmed for speed** (§4): build in a stage of measuring FPS on the Radxa (RKNN YOLOv8n-pose; hand landmark conversion) before control depends on onboard recognition.
- **Position hold via MTF in Betaflight 2026.6 is not confirmed by reports** (§6.5): fallback — the UP-T1-001-Plus (the only one named in the release notes) or wait for 2026.12 (native MT driver, "flew perfectly" according to the PR author).
- **Compatibility of the CM3 Wide with the Radxa ZERO 3W** is not in the official list → if it does not work, the Radxa Camera 8M 219 (IMX219, 30 fps, FOV 62°) or a Pi Zero 2 W with the CM3 Wide.
- **UARTs of the stock BetaFPV flight controller:** a fifth consumer on the RX-only UART5 — not confirmed.
- **Supply/prices in Russia** — not checked.

## 12. Wiring diagram

### 12.1 New aircraft (configuration A, FC with 6 UARTs)
Port assignment is by function; the specific pads of the Flywoo GN405 Nano were not checked (**no data**), for the BetaFPV F4 2-3S 20A AIO it is known from the ArduPilot README ✅ [S52]: UART1 — GPS, UART3 — ELRS (internal in the ELRS version), UART4 — MSP DisplayPort, UART5 — SBUS (RX only), UART6 — free.

```
LiPo 3S (XT30) ──► AIO FC (4-in-1 ESC, 5 V 2 A BEC, 9 V BEC) ──► 4 × 1104
                     │
                     ├─ UART a  ◄─► ELRS EP2 (CRSF, 420 kbaud; ARM and MSP OVERRIDE — on the receiver's AUX)
                     ├─ UART b  ◄─► DJI O4 Pro: FC TX → AU RX (white), FC RX ← AU TX (gray), 0–3.3 V;
                     │               serial: MSP | VTX_MSP (131073), 115200; osd_displayport_device = MSP; 9 V ≥ 1.5 A
                     ├─ UART c  ◄─► Radxa ZERO 3W UARTx (3.3 V TTL): MSP 115200, 25–50 Hz MSP_SET_RAW_RC,
                     │               msp_override_channels_mask = 15, msp_override_failsafe = OFF
                     ├─ UART d  ◄─  MicoAir MTF-02P (3.3 V TTL, 115200): 2025.12/2026.6 — port with the MSP function;
                     │               feature RANGEFINDER + OPTICALFLOW; rangefinder_hardware = MTF02P; opticalflow_hardware = MT
                     ├─ UART e  ◄─► GPS M10 (UBLOX, 115200 for 20 Hz / 57600) — outdoors only
                     ├─ I2C1 (SDA/SCL, 3.3 V, 4.7 kΩ) ◄─► QMC5883L/P in the GPS module (trust_mag = OFF until verified)
                     └─ CAM/9 V ─► O4 Pro power
LiPo ──► Pololu D24V22F5 (5 V 2.5 A) ──► Radxa ZERO 3W (USB-C or 5 V on the 40-pin) ──► CSI: Camera Module 3 Wide
A common GND between the FC, the Radxa and the sensors is mandatory; signal lines are 3.3 V (the Radxa GPIO tolerates up to 3.63 V ✅).
```

Betaflight 2026.6.x settings (CLI, port names — since 2025.12 ✅ [S19]):
```
feature RANGEFINDER
feature OPTICALFLOW
set rangefinder_hardware = MTF02P
set opticalflow_hardware = MT
set poshold_position_source = OPTICALFLOW_ONLY      # indoors; AUTO — with GPS outdoors
set altitude_source = RANGEFINDER_PREFER            # options: DEFAULT/BARO_ONLY/GPS_ONLY/RANGEFINDER_PREFER/RANGEFINDER_ONLY
set msp_override_channels_mask = 15
set msp_override_failsafe = OFF
set failsafe_procedure = DROP
set serialrx_provider = CRSF
```
Modes: ARM — receiver AUX1; ANGLE; ALTHOLD + POS HOLD on one switch; MSP OVERRIDE — a separate switch (held by the pilot); FAILSAFE — a "kill" switch (`failsafe_switch_mode = STAGE2` + DROP) ✅ [S7]. Build: cloud, with the options GPS, MAG, ALTITUDE_HOLD, POSITION_HOLD, OPTICALFLOW, RANGEFINDER, OSD_HD ✅ [S3].

### 12.2 Test bench on the author's board (SpeedyBee F405 AIO, dump of 26.01.2026)
Per the dump ✅ [P1]: UART1 — MSP (internal Bluetooth per a snippet ⚠), UART2 — SBUS receiver (RX-only), UART3 — DJI (131073), UART4 — free, UART5 — GPS, UART6 — free. Proposal:
- **UART4 (pads T4/R4, PC10/PC11 ✅)** → companion computer, MSP 115200: in 4.5.x `serial 3 1 115200 57600 0 115200`; in 2025.12+ `serial UART4 1 115200 57600 0 115200`.
- **UART6 (PC6/PC7 ✅)** → MTF-02P (MSP function on the port in 2025.12/2026.6).
- 5 V 2 A "max" ✅ [S53] — it is better to power the computer from a separate regulator.
- For debugging the MSP bridge without propellers, USB VCP (`serial 20`) is enough.
- The board runs 2025.12.1 (backups) — position hold by flow needs 2026.6.1+; `msp_override_channels_mask` is currently 0 ✅ [P1].

### 12.3 Ground option (C)
Phone/laptop → CRSF over a USB-UART into an external ELRS TX module (RadioMaster Ranger/Bandit and the like; the kaack/elrs-joystick-control project is experimental ✅ [E17]) **or** SBUS/PPM into the trainer input of an EdgeTX transmitter (Master/Serial, Master/Jack ✅ [E18]; when the signal drops out after 1 s the transmitter returns its own sticks). Onboard — only the EP2 → FC; MSP OVERRIDE is not needed.

## 13. Indoor safety near people

### 13.1 Physical
- **A full duct** (Pavo20 Pro II / DarkStar22), not open guards; DJI on the Neo: "fully enclosed propeller guards" ⚠ [L13]. No official norms on distance to people and eye protection for micro drones were found (**no data**); for flow tests ArduPilot requires "at least 15m of clear space around the vehicle… the copter may lean to its maximum lean angle very quickly" ✅ [S69].
- Hazard thresholds from regulation (for reference, not a conclusion): EASA class C1 — head impact energy < 80 J or MTOM < 900 g ⚠ [L10]; FAA Category 1 — ≤ 0.55 pounds (250 g) and "Does not contain any exposed rotating parts that would lacerate human skin" ⚠ [L11]; FAA Micro UAS ARC: serious injury threshold 12 J/cm² ⚠ [L12].

### 13.2 Control loop (✅ Betaflight)
1. **The pilot with a transmitter is always in the loop.** ARM and kill — only on the receiver (ELRS AUX1 in every packet ✅ [E5]); the computer — only channels 1–4 through MSP OVERRIDE: "**ARM must not sit on an MSP-driven channel**" [S2].
2. **Behavior when the computer hangs:** 2026.6+ — channels return to the receiver after 300 ms [S24]; 2025.12 and below — **the last values are held indefinitely** → fly with onboard control only on 2026.6+. On any internal error the computer must keep sending neutral with reduced throttle rather than go silent [S2].
3. **A short frame / enabling override before the sender starts** in 4.5.x/2025.12.x drops the throttle to `rx_min_usec` [S2] — check on the bench without propellers.
4. **Failsafe:** `failsafe_procedure = DROP` (default) — Landing Mode is officially "hazardous… the quad could land on top of people with throttle on and fully active PIDs" [S7]; `msp_override_failsafe = OFF` (RC loss → the standard failsafe even during override) [S2]. Default timeline: 100 ms validation → 300 ms hold → Stage 1 up to 1.5 s (`failsafe_delay = 15`) → DROP [S7][S17]. Kill switch: `failsafe_switch_mode = STAGE2` + DROP (safer than `KILL`, which reacts to a single channel glitch) [S7].
5. **Limiters:** `angle_limit` (default 60°, 10–80) [S17]; `throttle_limit_type = SCALE` + `throttle_limit_percent` (25–100); `motor_output_limit` (1–100 %) [S17][S46]; in Position Hold the pilot can command no more than half of `autopilot_max_angle` (50° by default) [S1]; for autonomous maneuvers (ORBIT/DRONY) the computer must limit the channel amplitude itself — Betaflight does not do this.
6. **Betaflight protections:** Runaway Takeoff Prevention is enabled by default ("WE DO NOT RECOMMEND DISABLING THE FEATURE") [S14]; `crash_recovery = DISARM` — "designed for whoops and smaller craft" [S15]; PARALYZE — a "sticky" arming lockout until reboot [S16]; `small_angle` 25° — arming only on a level surface [S13]; `pwr_on_arm_grace` 5 s [S13].
7. **Position hold:** "The aircraft cannot be armed in Position Hold or Altitude Hold"; engages at a height of ≈1 m; sanity check 10 m [S1]; with flow — quality threshold 30 and `poshold_opticalflow_max_range` 400 cm [S31]; flow requires texture and > 60 lx (MTF) [F16] — on a plain floor and in the dark the hold will fail; the plan for this case: switch to ANGLE and land manually.
8. **Compass indoors:** ArduPilot: distorted by "Steel framed or reinforced concrete buildings… electric motors…" [S78]; Betaflight: do not enable the mag until orientation, calibration and data cleanliness are confirmed [S9]; in 2026.6 `trust_mag` is OFF by default, and flow hold is "heading-agnostic" [S30] — a compass is not needed indoors.
9. **Procedure:** props off for any firmware/setup work [S8]; the MSP checklist from [S2] (readback of `MSP_RC`, dead-sender test, short-frame test, ARM-over-MSP test → no effect); first flights — with no people in the room, with the MSP OVERRIDE switch in the pilot's hand; the "land" gesture and kill are independent paths.

### 13.3 Actions on loss of gesture/link (proposal for the project FSM)
| Event | Flight controller (Betaflight) | Computer (our code) |
|---|---|---|
| Gesture lost / person out of frame | position hold keeps the aircraft (if flow is valid) | neutral on channels 1–4, timer → `EXECUTE_SINE_LAND` with confirmation (author's decision No. 7 in GESTURES_SPEC) |
| Flow invalid (dark/floor without texture) | `POSHOLD` will not engage / will disengage — OSD "POS HOLD FAIL" [S1] | by the `MSP_STATUS` OPTICALFLOW bit; ORBIT/ROCKET forbidden (like `BatteryFailSafe`) |
| Computer hangs | 2026.6: return to the receiver after 300 ms | process watchdog timer |
| RC loss | Stage 1 → DROP (1.5 s) | — |
| Low battery | `MSP_BATTERY_STATE` | `failsafe.py` → WARN/LAND |

## 14. Legality (links to official sources only, no conclusions)

> The pages of state bodies, EASA and FAA were not opened in the session — the texts below were obtained as search-result fragments (⚠) and need to be checked against the links. There are no legal conclusions. This is not a substitute for legal advice.

### 14.1 Russia
- **UAS registration:** Government Decree No. 658 of 25.05.2019 — rules for registering UAS "with a maximum takeoff mass from 0.15 kilograms to 30 kilograms" ⚠ [L1]; editions before 02.02.2026 (No. 83) ⚠. Whether the rules apply to a self-built aircraft of 150–200 g — the text of the clauses was not opened (**no data**). Rosaviatsia (Federal Air Transport Agency): registration of UAS of 150–249 g — a separate news item on the filing procedure ⚠ [L2]; the registration portal and Gosuslugi (state services portal) ⚠.
- **Rules for the use of airspace (Government Decree No. 138 of 11.03.2010):** clause 52 does not apply "in the case of visual flights of unmanned aircraft with a maximum takeoff mass of up to 30 kg… within direct line of sight in daylight at altitudes below 150 meters" outside restricted zones ⚠ [L3]; from 01.03.2024 — amendments on flights over settlements up to 150 m ⚠ [L5]; edition "of 29.03.2024" ⚠ [L4]; later ones — **no data**.
- **Flights inside buildings:** no official clarifications from Rosaviatsia/the Ministry of Transport were found (**no data**); there are only secondary publications ⚠ [L6].
- **Regional bans since 2022:** introduced in many regions (Moscow, Moscow Oblast, St. Petersburg, Irkutsk Oblast and others) ⚠ [L7] — check for the author's region on the official legal information portal.
- **Changes in 2025–2026:** Federal Law No. 360-FZ of 29.09.2025 (from 01.03.2026), Federal Law No. 141-FZ of 25.05.2026 (from 01.09.2026; "mandatory certification of ground control equipment for UAS" ⚠), Government Decree No. 83 of 02.02.2026 ⚠ [L8]. Applicability to a UAS of 150–200 g — **no data**.

### 14.2 EU (EASA) and USA (FAA) — for comparison
- EASA: "the term 'operation of unmanned aircraft systems' does not include indoor UAS operations" (GM1 to Art. 1 of Regulation (EU) 2019/947) ⚠ [L10]; subcategory A1 / home-built < 250 g: "may overfly uninvolved persons, but shall never overfly assemblies of people" ⚠; "autonomous operation… without the remote pilot being able to intervene" — "autonomous drones are not allowed in the 'open' category" ⚠ [L10].
- FAA: "Part 107 would not apply to operations conducted indoors" ⚠ [L11]; 14 CFR 107.110 Category 1: ≤ 0.55 pounds, no exposed rotating parts ⚠.

General conclusion from the sources (not legal): in all three jurisdictions the key differences for this project are flight inside a building or outside, mass < 250 g / ≥ 150 g, and the presence of a pilot able to intervene. The §13 project decisions (pilot in the loop, kill on the transmitter, duct, < 200 g) correspond to what these documents call essential.

## 15. What could not be confirmed, and questions for the author

### 15.1 Not confirmed (pages not opened or no data)
1. Masses: Radxa ZERO 3W, Luckfox Pico (all), LicheeRV Nano/MaixCAM, Pi Zero 2 W (retail 10 g only), of all AIOs except the SpeedyBee (13.6 g ✅), frames/motors/batteries (all ⚠).
2. MediaPipe Hands/Pose FPS on any board ≤ 20 g; hand landmarks FPS on the MaixCAM; MediaPipe on the Xiaomi 14T Pro.
3. Betaflight 2026.6 position hold specifically with the MTF-01/02P (the document names the UP-T1; forum reports are negative or unanswered).
4. Thrust of the 1104/1404 on a 2.2–2.5" ducted propeller; thrust of the LAVA 1104 5500KV on 4S; the measured hover current of any 2–2.5" cinewhoop with an O4 Pro.
5. BEC and UART assignment on the SpeedyBee/BetaFPV/Flywoo pages (only the ArduPilot README ✅ and ⚠); compatibility of the Camera Module 3 Wide with the Radxa ZERO 3W; operation of the MTF sensor on an RX-only UART.
6. Prices: all are reference values from search results, Russia was not checked.
7. Legal texts — not a single official document was opened.
8. A numerical ELRS latency (ms) is absent from the documentation; there are no "camera → motor" measurements.

### 15.2 Questions for the author
1. **Budget** for the build (reference for A ≈ $500–560 without the "no data" items) and willingness to wait for 2026.12 for the native MTF driver.
2. **Where it flies:** region (regional bans), indoors only or outdoors too (GPS/compass +2–5 g), typical distance to the person (1–4 m affects the lens choice, 102° versus 66°).
3. **What matters more at the first stage:** gestures (faster on a phone — option C) or onboard autonomy (Radxa, option A)? I recommend building C → then adding the onboard part.
4. **O4 Pro or O4:** the Pro gives 1/1.3" and 4K/120, but eats 27 g and ≈3 W; with 4S and the Pro the mass goes beyond 200 g.
5. **The second SpeedyBee F405 AIO unit** (backup of 07.02.2026, different mcu_id) — use it as an MSP bridge test bench in parallel with the build?
6. **Readiness to convert models yourself** (TFLite → RKNN) or a preference for ready-made paths (phone; MaixCAM with the vendor port of hand landmarks)?
7. **Network access of the environment:** allow the domains from §1.1 to re-check the ⚠ figures against primary sources.

## 16. Sources

Notation: ✅ — file/page opened (GitHub repositories of official documentation and sources, PyPI); ⚠ — only a search-result fragment, page not opened. The access date for all sources is 01.11.2026. The addresses of GitHub files of the Betaflight documentation correspond to the pages betaflight.com/docs/… with the same name.

### Project
- [P1] `betaflight-dumps/BTFL_cli_MASTER_3X_20260126_154216_SPEEDYBEEF405AIOdump.txt` (Betaflight 4.5.2, serial/features/msp_override) and backups `betaflight-dumps/BTFL_cli_backup_*` (2025.12.1).
- [P3] `src/profiles/fpv_f405.json`.

### Betaflight — documentation (✅, repository betaflight/betaflight.com, master, commit 9e383e8 of 31.10.2026)
- [S1] docs/wiki/guides/current/Position-Hold-2025-12.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Position-Hold-2025-12.md
- [S2] docs/wiki/guides/current/MSP-Companion-Computer-Control.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/MSP-Companion-Computer-Control.md
- [S3] docs/wiki/guides/current/Build-Options.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Build-Options.md
- [S4] docs/wiki/guides/current/Supported-Sensors.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Supported-Sensors.md
- [S5] docs/wiki/release/Betaflight-2026-6-Release-Notes.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/release/Betaflight-2026-6-Release-Notes.md ; release changelog https://github.com/betaflight/betaflight/releases/tag/2026.6.1
- [S6] docs/wiki/release/Betaflight-2025-12-Release-Notes.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/release/Betaflight-2025-12-Release-Notes.md
- [S7] docs/wiki/guides/current/Failsafe.md — https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Failsafe.md
- [S8] docs/wiki/guides/current/Safety.md
- [S9] docs/wiki/guides/current/Magnetometer.md
- [S10] docs/wiki/guides/current/GPS-Rescue.md
- [S11] docs/wiki/guides/current/Gps.md
- [S12] docs/wiki/guides/current/Modes.md
- [S13] docs/wiki/guides/current/Arming-Sequence-And-Safety.md
- [S14] docs/wiki/guides/current/Runaway-Takeoff-Prevention.md
- [S15] docs/wiki/guides/current/Crash-Recovery.md
- [S16] docs/wiki/guides/current/Paralyze-for-Team-Races.md
- [S17] docs/wiki/guides/current/Betaflight-2025.12-CLI-commands.md
- [S18] docs/wiki/guides/current/Cli.md
- [S19] docs/wiki/guides/current/Serial.md
- [S20] docs/wiki/guides/current/Rx.md
- [S21] docs/wiki/guides/current/Acro-Trainer.md
- [S22] docs/wiki/guides/current/Hardware-Reference.md
- [S41] docs/wiki/getting-started/hardware/vtx.md
- [S42] docs/wiki/boards/archive/SPEEDYBEEF4AIO.md ; docs/wiki/boards/current/SPEEDYBEEF405V4/SPEEDYBEEF405V4.mdx
- [S47] docs/development/manufacturer/hardware-policy.md ; blog/2026/09/28/who-supports-what-betaflights-hardware-policy.md
- [S49] docs/development/manufacturer/manufacturer-design-guidelines.md ; docs/development/manufacturer/config-target-guidance.mdx
- [S38] docs/development/MSP-Protocol-Reference-Dev.md
(all in https://github.com/betaflight/betaflight.com/tree/master/docs)

### Betaflight — source code (✅, repository betaflight/betaflight; tags 4.5.5, 2025.12.1, 2025.12.5, 2026.6.1, 2026.6.2 and master 5fbd061 of 31.10.2026)
- [S23] src/main/io/serial.h — https://github.com/betaflight/betaflight/blob/master/src/main/io/serial.h
- [S24] src/main/rx/msp.c (RX_MSP_RC_FRAME_FRESH_MS 300; absent in 2025.12.5) — https://github.com/betaflight/betaflight/blob/2026.6.2/src/main/rx/msp.c
- [S25] src/main/rx/rx.c
- [S26] src/main/cli/settings.c (tags 2025.12.5 and 2026.6.2)
- [S27] src/main/drivers/rangefinder/rangefinder_lidarmt.c
- [S28] src/main/drivers/rangefinder/rangefinder_upt1.c
- [S29] src/main/flight/position_estimator.c @2026.6.2
- [S30] src/main/flight/pos_hold_multirotor.c @2026.6.2
- [S31] src/main/pg/pos_hold_multirotor.c @2026.6.2
- [S32] src/main/pg/autopilot.c @2026.6.2
- [S33] src/main/build/version.h (master: 2026.12.0)
- [S34] tags and commit dates — https://github.com/betaflight/betaflight/tags
- [S37] src/main/msp/msp_protocol.h ; src/main/msp/msp_protocol_v2_common.h
- [S39] src/main/target/common_pre.h (USE_RX_MSP_OVERRIDE; auto-enabling of holds when TARGET_FLASH_SIZE >= 1024)
- [S40] src/main/flight/failsafe.c ; src/main/pg/rx.h ; src/main/rx/msp_override.c
- [S43] src/main/fc/tasks.c ; src/main/io/serial.c (serial_update_rate_hz)
- [S44] src/main/rx/crsf.c
- [S45] src/main/sensors/rangefinder.h ; src/main/sensors/opticalflow.h (tags 4.5.2, 2025.12.1, 2026.6.1)
- [S46] src/main/flight/mixer.c ; mixer_init.c ; pid.c ; fc/core.c
- [S48] linker scripts src/platform/STM32/link/stm32_flash_{f411,f405,f722,h743_2m,g474}.ld ; src/platform/AT32/link/at32_flash_f43x{g,m}.ld
- [S50] src/platform/STM32/target/STM32F411/target.h
- [S51] src/platform/AT32/target/AT32F435G/target.h
- [S59] PR #15832 — https://github.com/betaflight/betaflight/pull/15832
- [S60] PR #15670 — https://github.com/betaflight/betaflight/pull/15670
- [S61] issue #14883 — https://github.com/betaflight/betaflight/issues/14883
- [S62] PR #14922 — https://github.com/betaflight/betaflight/pull/14922 ; PR #14038 — https://github.com/betaflight/betaflight/pull/14038 ; PR #13980 — https://github.com/betaflight/betaflight/pull/13980 ; PR #15217 ; PR #14861
- [S65] src/main/msp/msp.c @2026.6.2 (MSP_STATUS sensor bits)
- [S63] https://pypi.org/pypi/yamspy/json ; https://github.com/thecognifly/YAMSPy
- [S64] https://pypi.org/pypi/pymsp/json ; https://github.com/HumpbackLab/pymsp

### Betaflight — target configurations (✅, repository betaflight/config, master 73217cd of 30.10.2026)
- [S35] configs/SPBE/SPEEDYBEEF405AIO/config.h — https://github.com/betaflight/config/blob/master/configs/SPBE/SPEEDYBEEF405AIO/config.h
- [S36] configs/*/… : BEFH/BETAFPVF405, BETAFPVF411, BETAFPVF435, BETAFPVG473_V3, BETAFPVH743; FLWO/FLYWOOF405NANO, FLYWOOF405S_AIO, FLYWOOF745NANO, FLYWOOF745AIOV2, FLYWOOH743PRO; GEPR/GEPRC_TAKER_F405AIO, TAKERG4AIO, GEPRC_TAKER_H743MINI, GEPRCF411_AIO; HGLR/ZEUSF722_AIO, HGLRCF435AIO; IFRC/IFLIGHT_BLITZ_F7_AIO, IFLIGHT_BLITZ_F435, IFLIGHT_H743_AIO_V2, IFLIGHT_DEFENDER_F411; AXFL/AXISFLYINGF745AIO, AXISFLYINGH7AIO; NERC/NEUTRONRCF435MINI, NEUTRONRCH743AIO; HBRO/KAKUTEG4AIO, KAKUTEH7MINI; DIAT/MAMBAG4; HAMO/CRAZYBEEF405, CRAZYBEE473 — https://github.com/betaflight/config/tree/master/configs

### ArduPilot / INAV / PX4 (✅)
- [S52] ArduPilot hwdef BETAFPV-F405/README.md — https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/BETAFPV-F405/README.md
- [S53] ArduPilot hwdef SpeedyBeeF405AIO/README.md — https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/SpeedyBeeF405AIO/README.md
- [S54] ArduPilot hwdef BlitzF745AIO/README.md
- [S55] ArduPilot hwdef FlywooH743Pro/README.md ; KakuteH7Mini/README.md ; BlitzH743Pro/README.md
- [S56] PX4 user guide: en/flight_controller/modalai_voxl_2.md ; ArduPilot wiki common-modalai-voxl2.rst
- [S57] Bitcraze website: src/products/ai-deck.md ; crazyflie-2-1-plus.md ; flow-deck-v2.md
- [S58] PX4 user guide: en/companion_computer/holybro_pixhawk_jetson_baseboard.md ; ark_jetson_pab_carrier.md
- [S66] INAV src/main/fc/settings.yaml ; docs/Rangefinder.md
- [S67] INAV wiki Optic-Flow-and-Rangefinder — https://github.com/iNavFlight/inav/wiki/Optic-Flow-and-Rangefinder
- [S68] ArduPilot wiki common/source/docs/common-mtf-01.rst
- [S69] ArduPilot wiki common-optical-flow-sensor-setup.rst ; copter flowhold-mode.rst ; loiter-mode.rst
- [S70] ArduPilot wiki common-mateksys-optflow-3901L0X.rst
- [S71] INAV docs/Rx.md (MSP RX) ; docs/Settings.md (msp_override_channels)
- [S72] ArduPilot wiki common-msp-overview.rst ; libraries/AP_MSP/AP_MSP_Telem_Backend.cpp
- [S73] ArduPilot libraries/GCS_MAVLink/GCS_Common.cpp ; libraries/RC_Channel/RC_Channels_VarInfo.h
- [S74] INAV wiki Home (MCU table) — https://github.com/iNavFlight/inav/wiki ; docs/Boards.md
- [S75] ArduPilot hwdef include/minimize_fpv_osd.inc ; common-limited-firmware.rst
- [S76] ArduPilot wiki common-benewake-tfmini-lidar.rst ; common-benewake-tf02-lidar.rst ; common-vl53l0x-lidar.rst
- [S77] PX4 user guide en/sensor/pmw3901.md ; en/sensor/optical_flow.md ; en/sensor/rangefinders.md
- [S78] ArduPilot wiki common-magnetic-interference.rst

### ExpressLRS / EdgeTX (✅, repositories ExpressLRS/Docs — sources of expresslrs.org, ExpressLRS/ExpressLRS, ExpressLRS/Backpack, EdgeTX/edgetx, EdgeTX/edgetx-user-manual)
- [E1] docs/quick-start/transmitters/lua-howto.md
- [E2] docs/info/signal-health.md
- [E3] docs/faq.md
- [E4] docs/quick-start/transmitters/tx-prep.md
- [E5] docs/software/switch-config.md ; docs/quick-start/pre-1stflight.md
- [E6] docs/hardware/hardware-selection.md ; docs/hardware/smd-antenna.md
- [E7] docs/hardware/pwm-receivers.md
- [E8] docs/software/trainer-input.md
- [E9] docs/info/telem-bandwidth.md ; docs/software/mavlink.md
- [E11] ExpressLRS src/src/common.cpp ; src/include/common.h
- [E12] ExpressLRS src/src/rx_main.cpp
- [E13] ExpressLRS src/src/rx-serial/SerialCRSF.cpp ; devSerialIO.cpp
- [E14] ExpressLRS src/lib/Handset/handset.h ; CRSFHandset.cpp
- [E16] ExpressLRS src/lib/Backpack/devBackpack.cpp ; Backpack lib/MSP/msptypes.h
- [E17] https://github.com/kaack/elrs-joystick-control (README, pkg/crossfire/util.go, constants.go)
- [E18] EdgeTX user manual (branch 2.12): color-radios/model-settings/model-setup/trainer.md ; radio-settings/trainer.md ; radio-settings/hardware.md ; edgetx radio/src/trainer.cpp ; telemetry/crossfire.h ; crossfire.cpp
- Betaflight Bridge — https://github.com/betaflight/bridge ; DroneBridge/ESP32 — https://github.com/DroneBridge/ESP32 ; Betaflight Configurator devices.ts (BLE UUID SpeedyBee) — https://github.com/betaflight/betaflight-configurator/blob/master/src/js/protocols/devices.ts

### MediaPipe and benchmarks
- [M1] ✅ https://github.com/google-ai-edge/mediapipe/blob/master/docs/solutions/pose.md
- [M2] ✅ https://github.com/google-ai-edge/mediapipe/blob/master/docs/solutions/hands.md ; holistic.md
- [M3] ✅ Model Card BlazePose GHUM 3D (PDF) — https://storage.googleapis.com/mediapipe-assets/Model%20Card%20BlazePose%20GHUM%203D.pdf
- [M4] ✅ Model Card Hand Tracking (Lite/Full) with Fairness, Oct 2021 (PDF) — https://storage.googleapis.com/mediapipe-assets/Model%20Card%20Hand%20Tracking%20(Lite_Full)%20with%20Fairness%20Oct%202021.pdf
- [M5] ✅ https://pypi.org/pypi/mediapipe/json
- [M6] ✅ mediapipe/tasks/python/core/base_options.py
- [M8] ⚠ https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker
- [M9] ✅ https://developer.android.com/ndk/guides/neuralnetworks
- [M10] ✅ hailo_model_zoo docs/public_models/HAILO8L/HAILO8L_hand_landmark_detection.rst ; HAILO8/… ; HAILO10H/…
- [M11] ✅ HAILO8L_pose_estimation.rst ; HAILO8_pose_estimation.rst
- [M12] ✅ HAILO8L_single_person_pose_estimation.rst
- [M13] ✅ hailo_model_zoo docs/PUBLIC_MODELS.rst
- [M14] ✅ https://github.com/AlbertaBeef/blaze_app_python
- [M15] ⚠ https://www.hackster.io/AlbertaBeef/accelerating-the-mediapipe-models-on-raspberry-pi-5-ai-kit-1698fe
- [M16] ✅ https://github.com/airockchip/rknn_model_zoo (README, FPS table)
- [M17] ✅ rknn_model_zoo examples/yolov8_pose/README.md
- [M18] ✅ https://github.com/airockchip/rknn-toolkit2 (README, CHANGELOG)
- [M19] ✅ https://github.com/Qengineering/Radxa-Zero-3-NPU-Ubuntu22 ; https://github.com/Qengineering/YoloV5-NPU
- [M20] ✅ https://github.com/w13364/rknn-mediapipe
- [M21] ✅ https://github.com/Tencent/ncnn/issues/3485
- [M23] ✅ https://github.com/Physicslibrary/Raspberry-Pi-MediaPipe-Experiment
- [M24] ✅ https://github.com/Qengineering/Hand-Pose-ncnn-Raspberry-Pi-4 ; ncnn_pose_rpi_64-bits ; TensorFlow_Lite_Pose_RPi_64-bits
- [M25] ⚠ https://hackaday.io/project/203704-gesturebot-ros2-computer-vision-mobile-platform/log/242569-mediapipe-pose-detection-real-time-performance-analysis
- [M26] ✅ https://github.com/ultralytics/ultralytics/blob/main/docs/en/integrations/sony-imx500.md
- [M27] ✅ https://github.com/raspberrypi/imx500-models
- [M28] ✅ https://github.com/1697-20747/luckfox_buildroot_yolo ; https://github.com/thanospaz/luckfox_UAV_detection
- [M29] ✅ https://github.com/sipeed/MaixPy/blob/main/docs/doc/en/vision/hand_landmarks.md ; body_key_points.md
- [M30] ✅ https://github.com/sophgo/tdl_models
- [M31] ✅ https://github.com/NVIDIA-AI-IOT/trt_pose ; jetson_benchmarks ; ⚠ forums.developer.nvidia.com/t/hand-tracking-on-jetson-orin-nano/297754
- [M32] ⚠ https://forums.raspberrypi.com/viewtopic.php?t=395237
- [M33] ✅ https://github.com/Qengineering/RPi_64-bit_Zero-2-image
- [M34] ⚠ https://huggingface.co/qualcomm/MediaPipe-Hand-Detection
- [M35] ✅ https://github.com/quic/ai-hub-models
- [M36] ✅ https://github.com/google-ai-edge/mediapipe-samples/tree/main/examples/hand_landmarker/raspberry_pi ; https://github.com/google-ai-edge/LiteRT ; https://github.com/hailo-ai/hailort ; https://github.com/hailo-ai/hailo-apps

### Boards and cameras
- [B1] ✅ raspberrypi/documentation: computers/zero/zero-models.adoc ; processors/rp3a0.adoc
- [B2] ✅ computers/raspberry-pi/power-supplies.adoc
- [B3] ✅ computers/configuration/interfaces.adoc
- [B4] ✅ accessories/camera/hardware-specification.adoc
- [B5] ✅ accessories/ai-hat-plus/about.adoc ; computers/ai/getting-started.adoc ; accessories/camera/ai-camera.adoc
- [B6] ✅ computers/sbcs/sbc-models.adoc ; computers/compute-module/introduction.adoc
- [B7] ✅ Rockchip RV1106 Datasheet V2.2 (20260602) — https://github.com/LuckfoxTECH/Luckfox-Pico-docs/blob/main/Docs/datasheets/Rockchip_RV1106_Datasheet_V2.2-20260602.pdf
- [B8] ✅ Core1106_Power_Consumption_Reference_V1.0.xlsx — https://github.com/LuckfoxTECH/Luckfox-Pico-docs/tree/main/Hardware/Schematic
- [B9] ✅ https://github.com/LuckfoxTECH/luckfox-pico ; luckfox_pico_rkmpi_example ; luckfox_pico_rknn_example
- [B10] ✅ radxa-docs: zero/zero3/README.md ; zero/zero3/hardware-design/hardware-interface.md ; zero/zero3/accessories/camera.md ; software-support-matrix/rockchip.md — https://github.com/radxa-docs/docs
- [B11] ✅ radxa-docs: dragon/q6a/README.md ; rock4/rock4d/README.md
- [B12] ✅ sipeed_wiki: docs/hardware/en/maixcam/maixcam.md ; cameras.md ; lichee/RV_Nano/1_intro.md
- [B13] ✅ SG2000 Preliminary Datasheet (milkv-duo/duo-files) ; https://github.com/milkv-duo/cvitek-tdl-sdk-sg200x
- [B14] ✅ https://github.com/kendryte/k230_docs/blob/main/en/00_hardware/K230_datasheet.md
- [B15] ✅ Seeed wiki-documents: Grove-vision-ai-v2.md ; XIAO_ESP32S3_Getting_Started.md ; https://github.com/HimaxWiseEyePlus/Seeed_Grove_Vision_AI_Module_V2
- [B16] ⚠ waveshare.com (Luckfox Pico, SC3336, OV9281 USB), spotpear.com, hackerboards.com
- [B17] ⚠ cnx-software.com (Pi 5 prices 2025-12; Orange Pi 5 Pro; Dragon Q6A; Orange Pi Zero 2W), tomshardware.com (AI HAT+), heise.de and switch-science.com (AI HAT+ 2), dronebotworkshop/roboticscenter (Jetson), uk.farnell.com (Orin Nano module)
- [B18] ⚠ thinkrobotics.com, littlebirdelectronics.com.au (Zero 2 W mass), thepihut.com (price), digikey.co.uk (production until 2028)
- [B19] ⚠ tomshardware.com/uk/reviews/raspberry-pi-zero-2-w-review ; cnx-software.com/2021/12/09/raspberry-pi-zero-2-w-power-consumption ; jeffgeerling.com (disabling cores) ; sbc.compare/radxa-zero-3w
- [B20] ✅ raspberrypi/documentation accessories/camera: csi-2-usage.adoc ; install.adoc ; rpicam-apps-intro.adoc ; global-shutter-camera.adoc ; rpicam-vid.adoc ; https://github.com/raspberrypi/picamera2
- [B21] ✅ radxa-docs accessories/camera/camera-4k.md ; camera-8m-219.md
- [B22] ⚠ arducam.com (OV9281 B0162), welectron.com, wiki.luckfox.com/SC3336-3MP-Camera, tme.com (CM3 Wide, GS prices)

### Frames, motors, batteries, video, sensors (⚠ unless marked otherwise)
- [F1] betafpv.com: pavo20-pro-ii-brushless-whoop-frame ; pavo20-pro-ii-brushless-whoop-quadcopter ; lava-series-1104-brushless-motors ; lava-2s-3s-4s-550mah-75c-battery-2pcs ; lava-ii-4s-battery (rcdrone.top) ; gemfan-2218-3-blade-propellers ; pyrodrone.com (frame kit, duct, LAVA 1104)
- [F2] oscarliang.com: betafpv-pavo20-pro-ii-4s ; betafpv-pavo20-pro-dji-o4-pro ; betafpv-pavo20-pro-v2 ; speedybee-bee25-cinewhoop ; geprc-darkstar22 ; motors (T/W rules) ; dji-o4-air-unit-pro ; how-to-setup-dji-o4-pro
- [F3] geprc.com: gep-ds25-frame-partsdarkstar25 ; geprc-darkstar25-o4-pro-cinewhoop-quadcopter ; rotorvillage.ca/geprc-darkstar22-gep-ds22-2-2-frame-kit ; dronexl.co/2025/12/16/geprc-darkstar22-review-127g-quad ; rcdrone.top (SPEEDX2 1104)
- [F4] iflight-rc.eu/en/products/defender-25-o4-frame-kit ; defender-25-o4-4s-4k ; defiancerc.com ; rcbuying.com
- [F5] getfpv.com (Bee25 frame, DarkStar20, FlyLens 85, Mobula8, T-Motor F1404, Emax ECO 1404), racedayquads.com (Bee25 frame, XING2 1404)
- [F6] rcdrone.top: speedybee-1404-v2-4600kv-brushless-motor ; lava-series-1104-brushless-motors ; geprc-speedx2-1104-7500kv-motor ; manuals.plus/asin/B0FBX6XFDZ
- [F7] ligpower.com/product/f1404-kv3800-fpv-motor ; store.tmotor.com/goods-1121-F1404.html ; wrekd.com
- [F8] pyrodrone.com / racedayquads.com / progressiverc.com (motor prices)
- [F9] propellers: rotorama.com/product/gemfan-2218 ; tinywhoop.com (HQ 51MMX3) ; getfpv.com (D63, D51) ; racedayquads.com (HQ Duct-T63) ; lumenier.com (DT63 V2)
- [F10] batteries: gaoneng.shop ; pyrodrone.com ; racedayquads.com ; myfpvstore.com ; rotorvillage.ca ; rotorama.com ; epicfpv.ca ; genstattu.com/gensace.de ; chinahobbyline.com ; unmannedtechshop.co.uk (Auline) ; getfpv.com (Molicel, Auline Li-ion)
- [F11] unmannedtechshop.co.uk (Pavo20 Pro II guide) ; blog.unmanned.tech ; firstquadcopter.com ; dronetrest.com ; rotorvillage.ca/betafpv-pavo-20-pro-ii-brushless-elrs ; fpv24.com
- [F12] dji.com/o4-air-unit/specs ; dji.com/support/product/o4-air-unit ; dji.com/o4-air-unit/faq ; dji.com/media-center/announcements/dji-o4-air-unit ; store.dji.com (O4 Pro, camera module) ; dl.djicdn.com DJI_O4_Air_Unit_Series_User_Manual_v1.0_en.pdf ; …Product_Information_v1.0.pdf ; cliftoncameras.co.uk (PDF of O4 Pro, O3 specifications) ; dji.com/goggles-3/faq ; support.dji.com (webcam mode)
- [F13] oscarliang.com/dji-o4-air-unit-pro (power consumption measurements)
- [F14] ✅ https://github.com/hd-zero/hdzero-docs (camera-nano-v3.md, camera-nano90-v2.md, camera-eco.md, eco-bundle.md, whoop-lite.md, vtx-summary.md, vtx-faq.md) ; ⚠ caddxfpv.com (Avatar HD Mini 1S Lite, HD Kit V2) ; getfpv.com (Moonlight) ; firstquadcopter.com (Caddx Ant Lite) ; fpvfaster.com.au (Runcam Nano 4) ; betafpv.com (M03 VTX)
- [F15] insta360.com/specs/go3s ; progressiverc.com/products/caddx-peanut ; gopro.com (HERO10 Bones)
- [F16] ✅ https://github.com/micoair/MTF-01_USER_MANUAL ; ✅ https://github.com/Idorobots/MTF02P-tester (unofficial) ; ✅ https://github.com/GlassOnTin/mtf01-protocol (unofficial) ; ⚠ micoair.com/optical_range_sensor_mtf-02p ; micoair.com/optical_range_sensor_mtf-01p ; micoair.com/?p=2191 ; pyrodrone.com (MTF-01P) ; unmannedtechshop.co.uk (MTF-02P) ; rotorvillage.ca (MTF-02P)
- [F17] ⚠ flyingtech.co.uk ; racedayquads.com (Matek 3901-L0X)
- [F18] ⚠ flywoo.net/products/goku-gm10-nano-v3-gps ; readymaderc.com (NewBeeDrone M10Q) ; caddxfpv.com/products/walksnail-ws-m181gps ; rotorama.com (HGLRC M100-5883) ; openelab.io / mateksys.com/?p=10491 (Matek M10) ; unmannedtechshop.co.uk (GEPRC M10)
- [F19] ⚠ getfpv.com (HappyModel EP1/EP2) ; racedayquads.com (BetaFPV ELRS Lite) ; openelab.io (RP1/RP2) ; radiomasterrc.com (XR1 Nano) ; rotorama.com (iFlight Nano T) ; myfpvstore.com (GEPRC Nano)
- [F20] ⚠ racedayquads.com / hobbyrc.co.uk (Matek Micro BEC) ; pololu.com/product/2858/specs (D24V22F5) ; robotshop.com (D36V28F5)
- [F21] ✅ PX4 user guide en/assembly/cable_wiring.md

### Legality and safety (all ⚠ — pages not opened; except those marked ✅)
- [L1] base.garant.ru/72255560 (Government Decree No. 658) ; alta.ru/tamdoc/19ps0658 ; rulaws.ru
- [L2] special.favt.gov.ru/novosti-novosti/?id=9077
- [L3] atc.spb.ru/TOVD/pOVD.pdf ; habr.com/ru/post/487008 ; centrvolga.ru/bws.html ; uralrc.ru/article/14.html
- [L4] consultant.ru/law/podborki/pravila_poleta_bespilotnogo
- [L5] беспилотник.рф (news item on the changes from 01.03.2024) ; garant.ru/news/1327074
- [L6] eg-online.ru/article/401784 ; pravo.ru/review/view/114058 ; dron.news/6675
- [L7] zona.media/news/2023/05/03/no_dron ; rtvi.com ; mel.fm ; ogirk.ru (decrees of the Governor of Irkutsk Oblast 138-ug, 218-ug, 270-ug, 183-ug) ; habr.com/ru/articles/735522 ; novayagazeta.ru ; garant.ru/hotlaw/saratov/1945431
- [L8] garant.ru/products/ipo/prime/doc/412658457 (360-FZ) ; council.gov.ru/events/news/174792 and favt.gov.ru/novosti-novosti/?id=18638 (141-FZ) ; alta.ru/tamdoc/26ps0083 (Government Decree No. 83)
- [L9] mintrans.gov.ru/file/404532
- [L10] caa.si (Easy Access Rules UAS, GM1 Art.1) ; luftfartstilsynet.no (indoor FAQ) ; regulatorylibrary.caa.co.uk (UAS.OPEN.020) ; legislation.gov.uk/eur/2019/947/annex ; easa.europa.eu/en/faq/116448 ; easa.europa.eu/en/node/116513 ; seguridadaerea.gob.es/en/node/1524 ; transportstyrelsen.se ; easa.europa.eu/en/easy-access-rules/d0593e/ERULES-1963177438-15499 (C0/C1) ; data.consilium.europa.eu ST-7586-2019-ADD-1
- [L11] faa.gov/faq/do-faa-rules-and-regulations-apply-commercial-uas-or-drone-operations-conducted-indoors-only ; law.cornell.edu/cfr/text/14/107.110 ; federalregister.gov/documents/2021/01/15/2020-28947
- [L12] thompsoncoburn.com and wiley.law (Micro UAS ARC 2016) ; faa.gov (UAS-Research-Whos-Doing-What PDF, ASSURE) ; rosap.ntl.bts.gov/view/dot/32208 ; traficom.fi (JARUS SORA)
- [L13] dji.com/au/neo/faq ; store.dji.com/product/dji-neo-propeller-guard
- [L14] static.chipdip.ru PMW3901 datasheet (PDF)
