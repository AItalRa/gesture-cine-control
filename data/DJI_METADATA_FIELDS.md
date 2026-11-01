# Metadata in DJI video: field map (verified 01.11.2026)

DJI writes a separate `djmd` track ("DJI meta" / "CAM meta") into the MP4: one protobuf record per frame. For the DJI Neo 2, a `.SRT` subtitle file may sit next to the video — telemetry in which DJI itself labels every field. There is no published `djmd` schema.

**Scope.** Everything here comes from video files the author recorded with his own devices. The track is read with a generic MP4 and protobuf reader; no DJI app, firmware, SDK, key or encryption is involved, and no DJI software was decompiled or analyzed. The meaning of each field was established in three ways:

- **SRT** — exact match with a named SRT field in all frames (the strongest confirmation);
- **calculation** — checked with physics and statistics (for example, speed against GPS displacement);
- **analogy** — the same schema on another device, but there is no SRT for it.

Tools (Python standard library only):
- `src/tools/dji_meta_extract.py VIDEO.MP4 OUT.csv [--anonymize] [--all-quats Q.csv]` — `djmd` → CSV;
- `src/tools/dji_srt_extract.py CLIP.SRT OUT.csv [--anonymize]` — SRT → CSV.

`--anonymize` replaces latitude and longitude with an offset in meters from the first frame (`north_m`, `east_m`) and removes absolute altitude and time of day. **All CSVs in the repository were made with `--anonymize`.**

## Verified files

| File | Device | Video | EIS | Duration | Frames | SRT |
|---|---|---|---|---|---|---|
| `DJI_20260405033643_0094_D` | **DJI Neo 2** (FC9470, Sony IMX581) | 3840×2880 29.97p | off | 203.9 s | 6113 | no |
| `DJI_20260405101000_0098_D` | DJI Neo 2 | 3840×2160 29.97p | normal | 11.0 s | 332 | **yes** |
| `DJI_20260405102241_0139_D` | DJI Neo 2 | 3840×2160 29.97p | normal | 10.2 s | 308 | **yes** |
| `DJI_20260405034634_0001_D` | **DJI O4 Air Unit Pro** (FC8885, OmniVision OV48C40) | 1440×1080 100p | off | 263.1 s | 26310 | no |
| `DJI_20261027113250_0001_D` | DJI O4 Air Unit Pro, another unit | 1440×1080 59.94p | off | 344.9 s | 20675 | no |

## MP4 structure

- Tracks: `hvc1` (video), `djmd` (per-frame metadata), `dbgi` (image-processing debug: sensor mode, for example `IMX581_BIN2_4000_3000_2997P`, and binary statistics — useless for the project). Clips with EIS also have a 960×540 video preview. No audio.
- `udta`: model, `EIS:…;FOV:…;` mode, JPEG cover, "beauty" filter settings (all 0), file path on the device.

## `djmd` fields

`.1`/`.2` — header (first frame only). `.3` — frame data. The proto3 format **does not write zero values**: if a field is missing, its value is 0. This matters for speed and angles.

### Header
| Path | Meaning | How established |
|---|---|---|
| `.1.1.1` | schema name (`dvtm_NEO2.proto` / `dvtm_O4P.proto`) | string |
| `.1.1.10` | model (`DJI NEO2` / `DJI O4P`) | string |
| `.1.1.5`, `.2.2.3.1` | serial numbers of the drone and camera | string — **personal data, not output to the CSV** |
| `.1.10.1` | 2000 — quaternion rate, Hz | calculation |
| `.1.11.1`, `.2.3.1–3` | fps, frame width, height | matches the video |

### Camera (`.3.2`)
| Path | Meaning | How established |
|---|---|---|
| `.3.1.1` | frame counter (= SRT `vsync` minus a constant) | **SRT**, exact |
| `.3.1.2` | frame timestamp, µs | calculation: step = 1/fps |
| `.3.2.3.1` | **ISO** | **SRT**, exact in all frames; O4P — analogy |
| `.3.2.4.1` | **shutter speed**: byte `0x01` + varint = denominator of 1/x | **SRT**: SRT rounds this value to the nearest 1/3-stop step (1/1600 ← 1557–1777, 1/2000 ← 1820–2204, 1/2500 ← 2273–2446). O4P — analogy |
| `.3.2.6.1` | **color temperature, K** (`ct` in SRT) | **SRT**, exact |
| `.3.2.9.1` | second white-balance value, K | correlates with `ct` (0.91–0.97); meaning unclear |
| `.3.2.8.1` | exposure compensation EV | constant (−0.3 in clip 0094) |
| `.3.2.2.1` | O4P: always 100; empty on Neo 2 | **unknown** (previously mistaken for ISO) |
| `.3.2.15.1` | 2052.4 (Neo 2 4:3) / 546.4 (O4P) — possibly focal length in pixels | **not confirmed** |
| `.3.2.12.1` | Neo 2: 42–50, O4P: 34–39; fluctuates up and down, so not battery charge | **unknown** |
| `.3.2.16` | opaque binary block per frame | not analyzed |

### Camera orientation (`.3.3`)
| Path | Meaning | How established |
|---|---|---|
| `.3.3.2.3` (repeated) | quaternions (w, x, y, z), ~2000 Hz: Neo 2 ≈ 67/frame, O4P@60 ≈ 33, O4P@100 = 6–20 | calculation: norm = 1.0000 in all files |
| — | **with EIS on (`eis: normal`) the Neo 2 does not write quaternions to `djmd`** (0 of 332 and 0 of 308 frames) | calculation. Camera orientation stays in `.3.5.2`, and the stabilization quaternions are in the SRT (`pp_target`, `pp_current`) |
| `.3.3.2.4` | Neo 2 22–23, O4P 11–13 / 0.03–0.97 | **unknown** |

### Drone state (`.3.4`) — filled on Neo 2, empty on O4 Pro
| Path | Meaning | How established |
|---|---|---|
| `.3.4.4.1.2`, `.3.4.4.1.3` | **latitude, longitude** (double, degrees) | **SRT** (`latitude`, `longitude`): discrepancy < 6·10⁻⁷° — only SRT rounding |
| `.3.4.4.2` | **absolute altitude, mm** (`abs_alt`) | **SRT**, exact |
| `.3.4.5.1` | **height above takeoff point, mm** (`rel_alt`) | **SRT**, exact |
| `.3.4.4.4` | 1 — probably a GPS-fix flag | constant |
| `.3.4.2.1/2/3` | **velocity v_north, v_east, v_down, m/s (NED)** | calculation: against GPS speed — correlation 0.988 / 0.986; v_down against −dh/dt — −0.983 |
| `.3.4.3.1/2/3` | **body angles**: pitch, roll, yaw ×0.1° | calculation: \|pitch\| grows with speed (0.55), pitch down to −62.6° |
| `.3.4.9.1` | −130…−212 | **unknown** |

### Camera orientation (`.3.5.2`, Neo 2)
| Path | Meaning | How established |
|---|---|---|
| `.3.5.2.1/2/3` | orientation of the **camera** in space: pitch, roll, yaw ×0.1° | calculation: matches the camera quaternion (0.993/0.997, yaw ±2.6°); camera pitch does not depend on speed (0.03) — stabilized by the gimbal. Roll changes almost like the body's, so "gimbal angles" is an unproven interpretation |

## SRT fields (Neo 2) that are not explicitly in `djmd`

`fnum` (aperture 2.2), `ev`, `color_md`, `ae_meter_md`, `eis`, `shift x/y`, `pp_target_0..3` and `pp_current_0..3` — target and current quaternions of electronic stabilization (the order w, x, y, z is not confirmed), `pp_limit_ratio`, `pp_over_image_border`, `pp_warp_status`, `pp_imu_td`, `pp_vsync`. The date and time of day are in every SRT frame; in the anonymized CSV only `t_s` from the start of the clip remains.

## Summary by clip

| Clip | ISO | Shutter speed | White balance, K | Quaternions/frame | Flight |
|---|---|---|---|---|---|
| Neo 2 0094 | 150–500 | 1/2122–1/7753 | 5003–6474 | 66–67 | 204 s, up to 14.5 m/s (average 8.7), height above takeoff 1.4–57.6 m, distance up to 356 m |
| Neo 2 0098 | 330–460 | 1/1557–1/2063 | 5449–5500 | 0 (EIS) | 11 s, up to 1.5 m/s, 0.9–3.5 m, distance up to 10 m |
| Neo 2 0139 | 240–280 | 1/2058–1/2446 | 5411–5473 | 0 (EIS) | 10 s, up to 1.3 m/s, 0.2–1.8 m, distance up to 5 m |
| O4P 100p | 190–830* | 1/200* (constant) | 5990–7891 | 6–20 | no flight data |
| O4P 60p | 100–290* | 1/861–1/5341* | 5148–6096 | 33–34 | no flight data |

\* For the O4 Pro, ISO and shutter speed were interpreted by analogy with the Neo 2 schema; there is no SRT for the O4 Pro.

Camera rotation rate, °/s (median / p95 / p99 / max): Neo 2 0094 — 11.5 / 68 / 78 / 569; O4P 60p — 7.2 / 39 / 89 / 954; O4P 100p — 7.0 / 43 / 78 / 139.

## What this gives the project

1. **The Neo 2 is the reference for "what the camera sees and how the drone flies"** frame by frame: trajectory, NED velocity, body and camera angles, exposure. From it come real follow-me and orbit trajectories for the simulator, tilt and acceleration profiles, and gimbal response delay.
2. **The short clips 0098 and 0139** were shot at close range (up to 10 m, up to 3.5 m height) — material for testing gestures, SineControl and portrait composition on real video.
3. **Frame and motion synchronization**: timestamp + 2 kHz quaternions (with EIS off) → video labeling for composition and stabilization (Gyroflow uses the same data). For gyro data, shoot **with EIS off**.
4. **The O4 Air Unit Pro does not know the flight controller state**: the `.3.4` block is empty. For an FPV drone on Betaflight, take position and velocity from the blackbox (`.bbl`) or over MSP and synchronize with the video by time.

## Privacy

- The repository contains only anonymized CSVs: they contain no latitude, longitude, absolute altitude, date and time of day, or serial numbers. Checked automatically: there are no columns with this data, and there are 0 full-precision coordinate values (pattern matches turn up only speeds and timestamps).
- Full CSVs and the original videos/SRTs are stored only locally by the author (the "Drone" folder).
- The public repository was built on 01.11.2026 from a cleaned history: it has no commits containing coordinates.
- File names contain the shooting date (`DJI_YYYYMMDDhhmmss_…`). This is not coordinates, but they can be renamed before publication.
- The correspondence in `evidence/` contains the author's e-mail and name. This is a deliberate decision: the e-mails are evidence of the authorship of the idea.
