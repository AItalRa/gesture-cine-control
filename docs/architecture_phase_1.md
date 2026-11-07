# Phase 1: Hardware-Interface & CV-Pipeline Design

## 1. Computer Vision Pipeline (Edge-Side: Xiaomi 14T Pro)

The objective is to transform raw RTSP/UDP video frames into semantic gesture commands with minimal latency (<50ms).

### A. Framework & Model Selection
*   **Primary Framework:** **MediaPipe (Google)** for hand tracking and gesture recognition. 
    *   *Reasoning:* Extremely optimized for mobile CPUs/NPUs. Provides high-fidelity landmarks (21 points per hand) which allows us to define custom gestures using geometric relationships rather than just raw classification.
*   **Secondary Model:** **YOLOv8-Nano** for person/object detection and tracking (to maintain subject context).
*   **Hardware Acceleration:** Utilizing **TFLite** with **NNAPI/GPU Delegate** to offload inference to the Xiaomi NPU.

### B. Gesture Definition (Geometric Logic)
Instead of a simple black-box classifier, we use **Landmark Geometry**:
*   **Fist:** Distance between thumb tip and pinky base < threshold.
*   **Vertical Sweep:** Rapid change in Y-coordinate of the palm center + hand orientation.
*   **Circle:** Rapid circular motion of the centroid of hand landmarks.
*   **Grasp Wrist:** Detection of one hand's bounding box overlapping with the wrist landmark of the other hand.

### C. Pipeline Layers
1.  **Capture Layer:** OpenCV / Android Camera2 API (fetching stream from DJI SDK).
2.  **Pre-processing Layer:** Resizing, normalization, and frame skipping (to maintain real-time performance).
3.  **Inference Layer:** MediaPipe Landmarks $\rightarrow$ Geometric Feature Extraction.
4.  **Semantic Layer:** State Machine (FSM) to validate the sequence of gestures (as designed in Phase 0).

## 2. Communication Bridge (Drone $\leftrightarrow$ Mobile)

The bridge must handle the transition from "Mobile Logic" to "Flight Controller Commands".

### A. Protocol Stack
*   **Physical/Link:** Wi-Fi (2.4/5.8 GHz) via DJI SDK.
*   **Transport Layer:** **UDP** (for sensor/video) and **TCP** (for critical commands/configuration).
*   **Application Layer:** Custom Binary Protocol (to minimize payload size).

### B. Packet Structure (Binary) — as implemented in `communication_real_world/protocol.py` (updated 01.11.2026)

**Frame v1 (no addresses), sync `0xAA 0x55`:**
| Field | Size (bytes) | Description |
| :--- | :--- | :--- |
| Sync | 2 | `0xAA 0x55` |
| Seq | 1 | Packet counter (0..255) |
| Cmd Type | 1 | `CMD_SET_THRUST 0x10`, `CMD_SET_ACTION 0x11`, `CMD_MODE_CHANGE 0x12`, `CMD_BATTERY_STATUS 0x20`, `0xF0–0xF2` (telemetry/tracker/files) |
| Payload Len| 1 | Data length (0..255) |
| Payload | N | `payloads.py`: Position/Control/Status/BatteryStatus |
| Checksum | 2 | `crc32(...) & 0xFFFF`, little-endian |

**Frame v2 (addressed), sync `0xAA 0x56`** — the same fields, plus after Cmd Type: `src_type, src_num, dst_type, dst_num` (1 byte each).
The "type/number" address is `addressing.Address`; node types are `addressing.DeviceType` (1 phone, 2 flight controller, 3 Neo 2, 4 simulator, 5 PC, 6 LLM; 0 — all, number 0xFF — all nodes of the type).
Routes (where to send a frame for `dst`) — `profiles/routes.json` → `addressing.RoutingTable`.
Compatibility: the v1 frame is unchanged; an old receiver silently ignores v2 frames; a new receiver accepts both.

## 3. Safety & Fail-safe Mechanisms

| Trigger Event | Drone Action (Immediate) | Mobile Node Action |
| :---0 | :--- | :--- |
| **Connection Lost (Timeout)** | Auto-Hover $\rightarrow$ Return to Home (RTH) | Log connection error, notify user |
| **Visual Target Lost** | Slow descent + Search pattern | Re-initiate tracking search |
| **Gesture Conflict** | Pause current action $\rightarrow$ Wait | Reset FSM to `IDLE` |
| **Battery below `dangerous_mode_min_percent` (profile)** | — | `BatteryFailSafe`: ORBIT/ROCKET are forbidden (latch + hysteresis), an active dangerous mode is aborted (`ABORT_DANGEROUS`) |
| **Battery ≤ `low_warning_percent`** | — | `WARN` (`FAILSAFE_EVENT` event) |
| **Low Battery (Drone) — ≤ `critical_percent`** | Immediate Landing (`SET_ACTION LAND`, state `FAILSAFE_LAND`) | Notify user |
| **No / stale battery telemetry** | — | `UNKNOWN`: dangerous modes forbidden (`unknown_battery: BLOCK_DANGEROUS`) |
