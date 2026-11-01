# gesture-cine-control — rules for Claude cloud sessions

Ideas and architecture: **Aital_Ra**. Talk to the author in Russian. Everything that goes into the repository (code, comments, docs, commit messages, PRs, issues) is written **in English**.

## Read before you start
1. `docs/GESTURES_SPEC.md` is the **primary source** for gestures (the author's own words plus his decisions). It overrides any summary.
2. `docs/UNIVERSAL_PROMPT.md`: working rules. Do not claim anything you have not checked, do not invent APIs, keep the memory files up to date.
3. `docs/AGENTS.md` (context, stack, status) and `docs/MEMORY.md` (log, known issues).
4. Depending on the task: `data/DJI_METADATA_FIELDS.md` (telemetry from your own DJI video files), `docs/research/companion_computer.md` (hardware).

## Running the tests
```
python3 src/run_tests.py
```
A single file: `cd src && PYTHONPATH=. python3 tests/<file>.py`. Run the whole suite before and after your changes and report both ("before/after"). Tests use only numpy and synthetic data. Import `mediapipe`, `cv2` and `scipy` lazily, with a clear error message.

## Branches
- Work in your own branch and open the PR against `main` (or the branch named in the task). Never push to `main` directly. Branches are deleted automatically after merging.
- Keep commits small and meaningful.

## Do not
- **Privacy:** do not commit video (`*.MP4`), subtitles (`*.SRT`) or full telemetry CSVs. Only CSVs produced with `--anonymize` (`src/tools/dji_meta_extract.py`, `src/tools/dji_srt_extract.py`) go in: no coordinates, absolute altitude, date or time of day, serial numbers. No photos, scans or screenshots of documents (including in `betaflight-dumps/`), no names, serial or registration numbers. The repository is public: anything committed is visible to everyone. CI runs `scripts/check_privacy.py` on every PR.
- Do not change the `.eml` files in `evidence/` (the author's evidence) or the dumps in `betaflight-dumps/`.
- Do not change the meaning of `docs/GESTURES_SPEC.md`; put questions for the author in your report.
- Do not add DJI code, resources or binaries. Do not decompile, disassemble or analyze DJI apps, firmware, SDKs or network/USB protocols, and do not work around DJI restrictions (activation, Fly Safe, firmware signing, encryption). The project builds only on its own ideas, public specifications and open tools. The only DJI-related data allowed is telemetry from video files the author recorded himself.
- Do not create new documentation unless asked. Update `docs/MEMORY.md` and `docs/AGENTS.md` honestly: "verified / not verified on a camera / broken".
- Voice control is out of scope.

## Layout
- `src/`: code. `vision_engine/` (gestures, SineControl, state machine), `simulator/` (framing, cinematography), `msp_bridge/` (Betaflight MSP), `bench/` (real-video test bench), `communication_real_world/` (protocol v2, addresses, profiles, fail-safe), `visualizer/` (three.js), `tools/` (DJI video parsing), `tests/`, `demo_webcam.py`.
- `docs/`: specification, notes, logs, hardware research.
- `data/`: anonymized telemetry from DJI Neo 2 and O4 Air Unit Pro footage plus the field map.
- `evidence/`: correspondence with DJI (ticket #8786801, 17 Jan 2025).
- `betaflight-dumps/`: Betaflight CLI backups (SpeedyBee F405 AIO).
