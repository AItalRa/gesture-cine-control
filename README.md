# gesture-cine-control

[![tests](https://github.com/AItalRa/gesture-cine-control/actions/workflows/tests.yml/badge.svg)](https://github.com/AItalRa/gesture-cine-control/actions/workflows/tests.yml)

![Concept: a reporter at a festival, a small ducted drone films him hands-free](docs/concept.jpg)

*Concept illustration.*

## What this is

A small drone that films you and takes orders from your hands. You raise a fist, show a gesture, and the drone circles around you, flies up, pulls back for a wide shot or follows you. It keeps you in a good spot in the frame on its own. When you want it to land, you give one clear body signal and confirm it. Nobody holds a remote and nobody looks at a phone.

Today selfie drones mostly follow a person. This project adds a gesture language for camera moves and automatic framing, so one person can shoot a cinematic clip of themselves: on a kite, at a festival, on a hike.

The project is open source and at the research-prototype stage. The gesture logic, framing and the link to a flight controller are written and tested in simulation. Nothing has flown yet.

## Two tracks

The same features are developed in two directions.

### Track 1. DJI Neo 2

It started with one idea: control the drone with your hand, so it can be flown without a remote. The author sent this proposal to DJI on 17 January 2025 (subject "Suggestion for Improving DJI NEO 2", support ticket #8786801, see [Authorship](#authorship)). The gestures for camera moves (ORBIT, ROCKET, DRONY, FOLLOW) and the long-range SineControl signal came later, after the author tested the Neo 2; they are written down in the gesture specification (the author's text of 9 June 2026). This track holds the gesture specification, an analysis of how the Neo 2 actually moves, based on anonymized telemetry from its own videos, and a reference implementation of the gesture logic.

This code cannot control a Neo 2: the DJI Mobile SDK V5 does not support the Neo family. Anything that runs on the Neo 2 itself is up to DJI. The project does not modify, decompile or work around DJI apps, firmware or protocols. Its Neo 2 data comes only from video files the author recorded himself and from public specifications.

### Track 2. Open FPV drone

The same features on an ordinary FPV drone that anyone can build: a small ducted quad (cinewhoop) on Betaflight, filming with a DJI O4 Air Unit Pro. Gestures are recognized in one of two ways, and both are being developed:

- **Path A: one camera, recognition on the ground.** The O4 Pro camera films, the DJI Goggles 3 share the live view to a phone through the DJI Fly app (an official feature, over Wi-Fi or a USB-C cable), the phone recognizes the gestures, and commands go to the flight controller over the ELRS radio link. Nothing extra on board, about 171 g with a 3S battery (estimate). The command link keeps the pilot in charge: the phone's sticks enter the pilot's EdgeTX radio as a trainer input that the pilot hands over with a switch and takes back by releasing it, while ARM stays on the radio ([`docs/research/phone_to_drone_link.md`](docs/research/phone_to_drone_link.md)). Not yet measured: the delay from a gesture to the frame on the phone, and how to get frames from DJI Fly for recognition in a legitimate way.
- **Path B: onboard computer with its own small camera.** A board such as the Radxa ZERO 3W with a 4 g camera recognizes gestures on the drone and controls the flight controller over MSP, while the O4 Pro films. About 193 g with a 3S battery (estimate). It works without goggles or a phone and lets the drone keep the person in frame by itself.

A small camera soldered to the flight controller would not work: an AIO flight controller is a microcontroller that cannot run gesture recognition, and its camera pads only pass analog video through. The O4 Pro does not offer its live video to an onboard computer, so path B needs its own camera. The hardware choice for path B stays open: if a lighter board that combines a flight controller and a neural accelerator appears for Betaflight, the project can move to it.

The end result of this track:

1. **Phone app** for testing the features: gestures, framing, landing.
2. **Hardware list**: frame, motors, flight controller, onboard computer, camera, sensors, chosen for a 150–200 g drone that is safe to fly indoors and near people.
3. **Software for gesture recognition**: on the phone (path A) or on the onboard computer (path B), with control of the flight controller over ELRS or MSP.
4. **Betaflight configuration** for this setup.

| Deliverable | Where it stands |
|---|---|
| Phone app | Path A prototype in `android/`: screen capture of DJI Fly or the phone camera, MediaPipe on the phone, landmarks to the laptop (`src/bench/receive.py`), plus a Kotlin CRSF codec. Builds and passes unit tests; not tried on a phone with DJI Fly. Application logic also exists in Python (`src/mobile_app/`). |
| Hardware list | Study done: [`docs/research/companion_computer.md`](docs/research/companion_computer.md) (path A — configuration C, path B — configuration A). Not yet built or flown. |
| Recognition software | Gesture engine, MSP bridge (path B) and the ELRS/CRSF command link (path A, `src/crsf/`) written and tested in simulation. Path B: the onboard service for the Radxa ZERO 3W is written ([`src/onboard/`](src/onboard/), setup guide [`docs/path_b_setup.md`](docs/path_b_setup.md)) and tested against a flight-controller simulator only. Not yet run on a phone with the Goggles 3 live view (path A) or on a real onboard computer (path B). |
| Betaflight setup | The bridge uses the MSP OVERRIDE mode; the reference flight controller dumps are in `betaflight-dumps/`. Step-by-step desk test: [`docs/betaflight/desk_test.md`](docs/betaflight/desk_test.md). Not yet checked on a board. |

## Gestures

Full spec: [`docs/GESTURES_SPEC.md`](docs/GESTURES_SPEC.md).

| Gesture | How | Drone action |
|---|---|---|
| COMMAND | left fist raised above the shoulder, held 3 s | enter command mode |
| ORBIT | left fist held; right index finger up, hand draws a horizontal circle ("stirring a pot") | orbit around the person |
| ROCKET | right palm flat, fingers together, moves from the chest toward the drone and up to above the head (palm down or toward the drone, not to the sky) | "Rocket" shot: climb straight up |
| DRONY | right flat palm moves diagonally (15–75°) toward the left fist | "Dronie" shot: fly back and up |
| FOLLOW | right fist raised to the same level as the left one, on the other side (mirrored fists), held about 1 s | follow the person |
| Land | turn sideways, stretch the arm forward, lower it | landing after confirmation, can be cancelled |

## What works today

Each item is implemented in `src/` and has unit tests that run without a camera, a drone or MediaPipe. Nothing has been flown yet, and nothing has been checked against a real camera or a real flight controller.

- **Hand gestures.** A MediaPipe Hands/Pose based detector and a state machine recognize COMMAND, ORBIT, ROCKET, DRONY and FOLLOW as the author specified them. 76 tests on synthetic hand landmarks.
- **Long-range "land" signal.** SineControl reads one body-pose signal: turn sideways, stretch the arm forward, lower it. 34 tests.
- **Landing with confirmation.** The land signal never lands the drone by itself. The pose has to be held for 3 s, the person can cancel by dropping the left fist, and the request times out. 45 tests.
- **Framing and composition.** Golden-ratio placement at 38.2 % / 61.8 % of the frame, one heading convention shared by the simulator and the visualizer, two portrait shots (face and shoulders, waist up), a guard that keeps a hand from covering the face, and motion limits derived from anonymized DJI Neo 2 telemetry. The default minimum distance to a person is 1.2 m; a portrait may go down to 0.5 m when the planner is told so. 38 + 33 + 12 tests.
- **MSP bridge to Betaflight.** A pure-stdlib codec for MSP v1 and v2, the Betaflight message table, telemetry in SI units, and RC override at 50 Hz through the MSP OVERRIDE mode, with an optional roll/pitch cap that keeps the tilt inside the flight envelope. The code cannot arm the drone by design: the ARM channel is read from the flight controller and refused. A flight-controller simulator (Betaflight 2025.12 and 2026.6 behaviour) and a bench CLI with a desk-test checklist are included. 65 tests. Checked against Betaflight source code (2025.12.1 and 2026.6.2), not against a board.
- **ELRS command link for path A.** `src/crsf/`: a pure-Python CRSF codec (CRC8, RC channels, link statistics, flight mode; reference frames from the TBS specification and Betaflight's unit tests), the same safety scheme as the MSP bridge (never arms, tilt and yaw-rate limits converted through the author's Betaflight rates, a watchdog, sticks move only while the flight controller reports ANGLE mode), gesture commands turned into stick programs, and the encoders for the EdgeTX trainer input (SBUS on an AUX port, or the ELRS Backpack trainer message). The codec has a Kotlin twin in `android/` with the same test vectors. 56 + 13 tests. Not run on a radio, module, receiver or flight controller.
- **Test bench on real video.** `src/bench/` extracts hand and pose landmarks from a video with MediaPipe Tasks, replays them through the same gesture code offline, compares the result with a label file, reports recall, precision, latency and false landings, and searches thresholds. Videos never enter the repository, only landmarks and labels. 43 tests plus a synthetic clip that exercises the whole pipeline.
- **Simulator, protocol, visualizer.** A drone simulator with a cinematic controller, a command protocol with device addressing and profiles, a battery fail-safe, and a three.js web visualizer fed over WebSocket.
- **Flight envelope.** The limits for each gesture-triggered manoeuvre on a 150–200 g ducted quad, indoors (4 × 5 m room) and outdoors: minimum distance to the person, speed and tilt caps, ORBIT radius and speed, ROCKET and DRONY heights and distances, FOLLOW distance, and what happens when the person leaves the frame, commands stop or the battery runs low. Derived with formulas and sources in [`docs/research/flight_envelope.md`](docs/research/flight_envelope.md), kept in one config (`src/simulator/envelope.py`) and checked in a point-mass simulator with the recognition delay. 39 tests. A calculation: nothing measured or flown.
- **Path B onboard service.** `src/onboard/` runs on the onboard computer: camera, MediaPipe, the same gesture code, short manoeuvres with small stick limits (roll, pitch and yaw only; throttle and arming stay with the pilot), and MSP to Betaflight. Watchdogs return to centred sticks when the camera or recognition stops, and on Betaflight 2026.6 or newer the service then goes silent so the flight controller hands the sticks back to the transmitter; manoeuvres are refused on older firmware. A local web page over the board's Wi-Fi shows the status and changes the mode and limits on the ground only. Installed as a systemd service by one script. 45 tests against the flight-controller simulator; OS, wiring and hardware facts in [`docs/research/onboard_computer.md`](docs/research/onboard_computer.md).
- **Hardware study.** Compares onboard computers, flight controllers, sensors and firmware versions for this task. Its conclusion: a self-built 2.2-inch ducted quad of 150–200 g with battery for indoor use, an onboard computer under 20 g, and Betaflight 2026.6 for position hold without GPS. Each figure is marked as read from a primary source, taken from search results only, or computed.

## What is not done yet

- The MSP bridge has not been connected to a real flight controller. The next step is a desk test on a SpeedyBee F405 AIO without propellers: follow [`docs/betaflight/desk_test.md`](docs/betaflight/desk_test.md), which runs a checklist and writes a report without identifiers.
- No real gesture videos have been run through the bench. Every threshold was tuned on synthetic data.
- Nothing has run on an onboard computer. The path B service exists but has not been installed on a Radxa ZERO 3W yet. There are no measured frame rates for MediaPipe Hands or Pose on boards under 20 g; `python -m onboard.measure` is ready to measure them.
- Indoor position hold (optical flow plus a ToF rangefinder) is studied, not implemented.
- The phone app has no user interface.
- Path A (recognition from the Goggles 3 live view on a phone) has not been tried: the delay and the way to get frames from DJI Fly are unknown. The command link needs a small ESP32-S3 bridge between the phone and the radio (SBUS into the AUX port, or ESP-NOW to the ELRS backpack); its firmware is not written, and the trainer takeover has not been tried on a radio.

## Roadmap

1. Path A: measure the delay from a gesture to the frame on the phone with the O4 Pro and Goggles 3, and find a legitimate way to feed DJI Fly frames to the recognizer. Then the ESP32-S3 bridge firmware and a props-off test of the EdgeTX trainer takeover.
2. Desk test of the MSP bridge on real hardware, then a tethered hover test.
3. Record and label gesture clips, run them through the bench, adjust thresholds from measurements instead of synthetic data.
4. Path B: install the onboard service on a Radxa ZERO 3W ([`docs/path_b_setup.md`](docs/path_b_setup.md)), measure the recognition frame rate, power and heat, then latency end to end.
5. Indoor position hold with optical flow and a rangefinder on Betaflight 2026.6.
6. Phone app for testing the features, and a written Betaflight setup guide for the reference build.

## Try it with a webcam

No drone is needed. The demo runs the same gesture code against your webcam and shows what the drone would receive. Nothing is sent anywhere.

Install the optional packages (MediaPipe and OpenCV) on top of numpy:

```bash
pip install -r requirements.txt -r requirements-optional.txt
```

Start the demo. On the first run it downloads two MediaPipe models (hand and pose, about 14 MB) into `~/.cache/gesture-cine-control/mediapipe` and checks their SHA-256:

```bash
cd src
PYTHONPATH=. python3 demo_webcam.py --mirror
```

The window shows hand and pose landmarks, the state machine (`IDLE`, `PRE_COMMAND` with the 3 s hold timer, `COMMAND_READY`), the landing confirmation timer, the last recognized gesture and the line `DRONE WOULD RECEIVE`. Press `r` to reset, `q` to quit. Options: `--camera N` picks another camera, `--video file.mp4` replays a recording in its own time scale, `--landmarks clip.landmarks.jsonl` replays a landmark file from the bench without a camera or MediaPipe, `--pose full` uses the more accurate pose model, `--headless` prints events instead of opening a window.

Stand so the camera sees you from the head to the hips. The pose tells the detector that the left arm is raised and which hand is left. Without a pose the fist still counts, but the overlay marks the raise as unverified.

| To trigger | Do this |
|---|---|
| COMMAND | Raise the left fist above the shoulder and hold it for 3 s. The state machine shows `COMMAND_READY`. Every gesture below is read only in this state, and dropping the fist for more than 1 s leaves it. |
| ORBIT | Keep the fist up. Point the right index finger up and draw a horizontal circle next to the fist, as if stirring a pot. |
| ROCKET | Keep the fist up. Right palm flat, fingers together, fingers toward the drone. Move it from the chest straight up to above the head within about 2 s (palm down or toward the camera; not to the sky). |
| DRONY | Keep the fist up. Right palm flat and horizontal, move it diagonally (15–75°) toward the left fist. |
| FOLLOW | Keep the fist up. Raise the right fist to the same level on the other side of your body, mirroring the left one, and hold both for about 1 s. |
| Land | Hands out of view. Turn sideways to the camera, stretch one arm forward, lower it. `LAND_PENDING` appears; hold the final pose for 3 s to get `SET_ACTION LAND`. |
| Cancel landing | While `LAND_PENDING` is shown, raise the left fist and drop it. |

The thresholds were tuned on synthetic landmarks only. If a gesture does not fire for you, that is useful information: issue [#5](https://github.com/AItalRa/gesture-cine-control/issues/5) collects such reports. Detection runs on the raw camera frame; `--mirror` only flips the picture you see.

## Run the tests

Python 3.10+ and numpy. MediaPipe, OpenCV, matplotlib and pyserial are optional and imported lazily.

```bash
python3 src/run_tests.py
```

A single file:

```bash
cd src
PYTHONPATH=. python3 tests/test_gestures.py
```

The bench and the bridge also run without any hardware:

```bash
cd src
PYTHONPATH=. python3 -m bench demo
PYTHONPATH=. python3 -m msp_bridge.bench --sim --stream 2
PYTHONPATH=. python3 -m msp_bridge.bench --sim --mask 15 --checklist
```

On a real board, follow the [desk-test guide](docs/betaflight/desk_test.md).

## Repository layout

| Path | What is inside |
|---|---|
| `src/vision_engine/` | gesture detector, state machine, SineControl, landing confirmation |
| `src/simulator/`, `src/simulation/`, `src/visualizer/` | drone simulation, framing and cinematography, flight envelope and safety filter (`envelope.py`), three.js web visualizer |
| `src/msp_bridge/` | MSP codec, Betaflight messages, RC override, flight-controller simulator, bench CLI |
| `src/bench/` | real-video test bench: extract, replay, labels, metrics, plots, tune |
| `src/mobile_app/` | phone app logic (no user interface yet) |
| `src/communication*/`, `src/hardware_interface/`, `src/profiles/` | command protocol, device addressing and profiles, fail-safe |
| `src/tools/` | stdlib-only extractors for DJI video telemetry (`--anonymize` drops location) |
| `src/tests/` | unit tests and scenario scripts |
| `docs/` | gesture spec, hardware study, flight envelope (`research/flight_envelope.md`), Betaflight desk-test guide (`betaflight/desk_test.md`), engineering log (`MEMORY.md`), task notes (`AGENTS.md`) |
| `data/` | anonymized telemetry from DJI Neo 2 and O4 Air Unit Pro footage, field map |
| `betaflight-dumps/` | Betaflight CLI dumps of the test flight controller (SpeedyBee F405 AIO) |
| `evidence/` | original correspondence with DJI, kept unchanged |

## Get involved

Open issues labelled `good first issue` and `help wanted` list concrete tasks: a desk test of the MSP bridge on a real board, a labelled set of gesture clips for the bench, frame-rate measurements on onboard computers, and indoor position hold. [`CONTRIBUTING.md`](CONTRIBUTING.md) explains how to set up, where things are, how tests are written here and which data must never be committed. Issues and pull requests in English or Russian are both welcome.

## Authorship

The idea of controlling a drone with gestures was sent to DJI on 17 January 2025 (support ticket #8786801). On 25 January 2025 DJI Technical Support replied that the suggestion had been passed to DJI's engineers for review. The original e-mails, with DKIM signatures and SHA-256 checksums, are in [`evidence/`](evidence/).

## Independence and trademarks

This is an independent open-source project. It is not affiliated with, sponsored or endorsed by DJI. DJI, Neo and O4 are trademarks of SZ DJI Technology Co., Ltd.; they are used here only to name the products the project refers to.

## License

Code: [Apache License 2.0](LICENSE). The files in `evidence/` are not covered by the license (see [NOTICE](NOTICE)).

Author: Rafail Aital ([Aital_Ra](https://www.youtube.com/@Aital_Ra)).
