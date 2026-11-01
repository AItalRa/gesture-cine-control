# Contributing

Thank you for looking at this project. It is a research prototype, so the most useful contributions are measurements, tests and small verified changes rather than large rewrites.

## Before you start

- Read `README.md` for what exists and what does not.
- Read `docs/GESTURES_SPEC.md`. It is the author's own description of the gestures and the single source of truth when code and notes disagree. Do not edit it; if you think it is wrong, open an issue.
- Working notes in `docs/AGENTS.md` and `docs/MEMORY.md` record what was checked, what was not, and what is broken. Issues and pull requests may be written in English or Russian.

## Setup

Python 3.10 or newer and numpy are required (`pip install -r requirements.txt`). Everything else is optional (`requirements-optional.txt`):

| Package | Needed for |
|---|---|
| `mediapipe` | `bench extract` on real video |
| `opencv-python` | reading video in the bench |
| `matplotlib` | bench plots |
| `pyserial` | `msp_bridge` with a real serial port |

These are imported lazily and raise a readable error when missing. Tests do not need any of them.

## Run the tests

One command runs every test file (33 files) the same way CI does:

```bash
python3 src/run_tests.py
```

`-v` prints each file's output, `-k gestures` runs only files whose path contains `gestures`, `--list` shows the files. One file by hand:

```bash
cd src
PYTHONPATH=. python3 tests/test_gestures.py
```

Run the full set before you change anything and again after, and put both results in the pull request. Unit tests use `unittest`, numpy and synthetic landmarks only. If a test needs a camera, a video or a board, it does not belong in `tests/`; describe the manual procedure in the pull request instead.

CI (`.github/workflows/tests.yml`) runs the same script on Python 3.10 and 3.12 with numpy only, plus a privacy check on the files you added or changed. You can run that check locally:

```bash
python3 scripts/check_privacy.py --base origin/main
```

## Where things are

| Path | Contents |
|---|---|
| `src/vision_engine/` | gesture detector, state machine, SineControl, landing confirmation |
| `src/simulator/` | drone model, cinematography, framing, motion limits |
| `src/msp_bridge/` | MSP codec, Betaflight messages, RC override, flight-controller simulator |
| `src/bench/` | real-video bench: extract, replay, labels, metrics, tune |
| `src/communication_real_world/`, `src/profiles/` | protocol v2, addressing, device profiles, fail-safe |
| `src/visualizer/` | three.js visualizer and its WebSocket bridge |
| `src/tests/` | unit tests (`test_*.py`) and scenario scripts |
| `src/tools/` | DJI telemetry extractors |
| `data/` | anonymised telemetry only |

Constants that came from the author's decisions carry a comment pointing to the spec. Keep that habit: when a number comes from a document, a datasheet or a measurement, say where.

## Pull requests

- Work in your own branch and open a pull request against `main`. Nobody pushes to `main` directly.
- Keep commits small and name what changed and why.
- Do not add DJI code, firmware, resources or binaries, and do not submit work based on decompiling or analyzing DJI apps, firmware, SDKs or protocols, or on working around DJI restrictions. DJI-related data is limited to telemetry from video files you recorded yourself.
- Do not change `evidence/` (the author's correspondence with DJI) or `betaflight-dumps/` (Betaflight configuration dumps).
- If a change touches `docs/AGENTS.md` or `docs/MEMORY.md`, write what was verified and what was not. "Not tested on hardware" is a normal thing to write here.

## Data and privacy

The repository is public. Never commit:

- video (`*.MP4`), subtitle telemetry (`*.SRT`) or full telemetry CSV files;
- coordinates, absolute altitude, dates and times of day, serial numbers, account numbers;
- photos, scans or screenshots of documents;
- names of people other than the author.

Telemetry goes in only through `src/tools/dji_meta_extract.py` or `src/tools/dji_srt_extract.py` with `--anonymize`. Bench outputs that are safe to commit are landmark files (`*.landmarks.jsonl`), label files (`*.labels.txt`) and reports: they contain no frames and no location. `.gitignore` already blocks the usual offenders, but check `git status` before you commit.

## Good places to help

Open issues labelled `good first issue` and `help wanted` describe what is needed, what is already in the code and how to verify the result. If you have a Betaflight board, a small camera board or time to record and label a few short clips, there is something concrete to do.
