## What changed and why

## How it was verified

Paste the last line of `python3 src/run_tests.py` before and after your change. If a step needs a camera, a video or a board, describe the manual procedure here instead of adding it to `tests/`.

## Checklist

- [ ] `python3 src/run_tests.py` passes (CI runs it on Python 3.10 and 3.12 with numpy only).
- [ ] No video (`*.MP4`, `*.MOV`), subtitle telemetry (`*.SRT`, `*.LRF`) or raw telemetry CSV (`*_meta.csv`, `*_srt.csv`). Telemetry only as `*_anon.csv` from `--anonymize`.
- [ ] No coordinates, absolute altitude, dates or times of day, serial or account numbers, names of people other than the author.
- [ ] No photos, scans or screenshots of documents.
- [ ] `evidence/`, `betaflight-dumps/` and `docs/GESTURES_SPEC.md` are untouched.
- [ ] If this touches a flight controller: tested on a desk, propellers removed, and the PR says so.
- [ ] If `docs/AGENTS.md` or `docs/MEMORY.md` changed: it says what was verified and what was not.
