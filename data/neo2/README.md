# DJI Neo 2 — telemetry from video (anonymized)

| File | Clip | Contents |
|---|---|---|
| `DJI_20260405033643_0094_D_meta_anon.csv` | 204 s, 4:3, EIS off | per frame: ISO, shutter speed, white balance, camera quaternion, north/east offset (m), height above takeoff, NED velocity, body and camera angles |
| `DJI_20260405101000_0098_D_meta_anon.csv` / `_srt_anon.csv` | 11 s, 16:9, EIS normal | the same from `djmd` (without quaternions, since there are none with EIS) + labeled SRT telemetry (aperture, stabilization quaternions `pp_*`) |
| `DJI_20260405102241_0139_D_meta_anon.csv` / `_srt_anon.csv` | 10 s, 16:9, EIS normal | the same |

Coordinates, absolute altitude, date and time of day, and serial numbers are **removed** (`--anonymize`). The trajectory is in meters from the first frame.
Field descriptions and how they were verified: [`../DJI_METADATA_FIELDS.md`](../DJI_METADATA_FIELDS.md).
