# Path A prototype: Android app (screen capture → landmarks → laptop)

Path A (issues [#8](https://github.com/AItalRa/gesture-cine-control/issues/8) and
[#9](https://github.com/AItalRa/gesture-cine-control/issues/9)): the O4 Air Unit Pro films, DJI Goggles 3 share the
live view with DJI Fly on the phone (the official feature), and this app captures the screen of **its own phone**
with the standard Android screen-capture API (MediaProjection). MediaPipe finds the hands and the pose on the phone.
The landmarks go over Wi-Fi to the laptop, where the existing Python `vision_engine` recognizes the gestures
unchanged. The laptop prints the FSM state and what the drone **would** receive, and sends that back to the phone.

```
O4 Pro ─► Goggles 3 ─(official live-view sharing)─► DJI Fly on the phone
                                                   │ screen capture (Android API, user consent)
                                                   ▼
                              this app: MediaPipe Hands + Pose ─UDP JSON─► laptop: python3 -m bench.receive
                              overlay, measurements ◄─── FSM state, last gesture, "DRONE WOULD RECEIVE" ───┘
```

The app does **not** touch DJI Fly, its files, its network traffic or any DJI protocol. It only sees what is drawn on
the screen, the same as a screenshot. **No command is sent to a drone.** There is no drone link in this app.

A second source, the **phone's own camera**, runs the same pipeline without a drone, so you can test everything at
home first.

## 1. Get the APK

### Easiest: download the one built by GitHub

1. Sign in to GitHub. Downloading build artifacts needs an account.
2. Open the repository, then **Actions**, then the **android** workflow, then the latest green run.
3. At the bottom, under **Artifacts**, download `gesture-cine-path-a-debug-apk`. It is a `.zip` with `app-debug.apk` inside. Unzip it.

### Or build it yourself with Android Studio

1. Install [Android Studio](https://developer.android.com/studio) (free). On first start, accept the defaults: it
   downloads the Android SDK.
2. **File → Open…** and choose the `android/` folder of this repository (not the repository root).
3. Wait until "Gradle sync" finishes. The first time it downloads several hundred MB.
4. **Build → Build App Bundle(s) / APK(s) → Build APK(s)**. When it is done, click **locate**. The file is
   `android/app/build/outputs/apk/debug/app-debug.apk`.

From a terminal it is the same build:

```bash
cd android && ./gradlew :app:assembleDebug
```

Versions: Android Gradle Plugin 8.13.2, Gradle 8.14.3 (wrapper), Kotlin 2.2.21, JDK 17 or newer, compileSdk 36,
minSdk 29 (Android 10). The APK is about 41 MB. It contains the MediaPipe native libraries for 64-bit and 32-bit ARM
phones only. To run it on an x86_64 emulator, remove the `abiFilters` line in `app/build.gradle.kts`.

## 2. Install it on the phone

1. Copy `app-debug.apk` to the phone (USB cable, Google Drive, Telegram "Saved messages", anything).
2. Tap the file. Android asks to allow installing unknown apps for the app you opened it with (Files, Chrome,
   Telegram…). Allow it, go back, tap **Install**.
3. Google Play Protect may warn about an unknown developer. This is a debug build signed with a test key, so the
   warning is expected. Choose "Install anyway" if you trust this repository.

With a cable and developer mode enabled, this also works:

```bash
adb install -r app-debug.apk
```

## 3. Start the receiver on the laptop

Python 3.10+ and numpy are enough (`pip install numpy`).

```bash
cd src && PYTHONPATH=. python3 -m bench.receive
```

It prints the laptop address to type into the phone, for example
`listening on UDP 0.0.0.0:5005; type one of these addresses into the phone app: 192.168.1.20`.

- The phone and the laptop must be on the **same network** (see "Network" below).
- The first time, the operating system may ask whether Python may accept incoming connections. Allow it, on private
  networks. Without that, the phone shows "no answer from the laptop".
- `--window` opens a window with the points (needs `opencv-python`).
- `--record session.landmarks.jsonl` saves what was received as a normal bench file, so it can be replayed later with
  `python3 -m bench replay`.
- Without a phone, `--emulate-phone <file>.landmarks.jsonl --to 127.0.0.1:5005` sends a recorded clip the way the
  phone does, in a second terminal.

## 4. Use the app

1. **Download models** (once, needs internet). These are the official Google MediaPipe models, the same as
   `src/bench/models.py`. Each file is checked by size and SHA-256 and rejected if it differs.
2. Type the laptop IP and the port (default 5005).
3. Choose the source:
   - **Phone camera, front/back**: a test without a drone. Put the phone 2–4 m away so it sees you from head to
     knees. The frame is not mirrored, like a drone camera facing you.
   - **Screen (DJI Fly live view)**: press **Start**, and Android shows its screen-sharing dialog. Choose
     **Entire screen**, or on Android 14+ **A single app → DJI Fly**. Then open DJI Fly with the live view from the
     goggles.
4. **Pose lite** is faster, **Pose full** is the bench default and more accurate. **640/960 px** is the longer side of
   the frame MediaPipe sees: smaller is faster, but a far-away person gets fewer pixels.
5. **Crop to the video area.** The capture contains the whole screen, with the DJI Fly interface and, when
   the video's aspect differs from the screen's, black bars. MediaPipe gets only the part inside the crop, so the
   coordinates sent to the laptop refer to the video area, not to the whole screen.
   - **No crop**: the whole screen, as before.
   - **Manual**: type the percent to remove from each edge (L, T, R, B; up to 45 % each), press **Apply**.
   - **Auto: trim black bars**: about once a second the app looks for uniform dark bars at the edges and removes
     them. It does not remove interface elements drawn over the video, so use Manual for those.

   The crop can be changed while capturing. The preview shows the last frame of DJI Fly with a yellow box: what is
   outside the box is shaded and not seen by MediaPipe. While this app is in front the preview stays frozen on
   the last DJI Fly frame (a capture of this app's own screen would be useless), so switch to the app, adjust the
   numbers against that frame, press Apply, and switch back. The laptop prints `header changed … crop …` and,
   with `--record`, starts a new file, because the coordinates now refer to a different image.
6. **Status badge over other apps** (optional) shows the FSM state and the last gesture on top of DJI Fly. It needs
   the "Display over other apps" permission, which the app opens for you. The badge cannot be touched. Like
   everything on the screen, it is also in the captured frames, as a small corner area.

While the screen is captured, the notification shows the frame rate and the laptop's last answer. Its **Stop** button
ends the capture, and so does the system's "stop sharing" control.

## 5. Measurements for issue #8

The main screen shows these values. The laptop status line repeats the phone's numbers every 2 s.

| Line | What it is |
|---|---|
| capture fps | frames delivered by the screen capture or the camera. A screen capture only produces a frame when the screen changes, so with the live view running it approximates the live-view frame rate on the phone; repeated identical frames cannot be told apart |
| processed fps | frames MediaPipe actually processed. The rest are dropped: only the newest frame is kept |
| inference | MediaPipe time per frame on the phone, hand + pose, median and p90 |
| round trip | phone → laptop → phone, measured on the phone clock (the laptop echoes the phone's send time, so no clock sync is needed) |
| network | round trip minus the laptop's processing time |
| capture → laptop answer | from the moment the frame was captured to the laptop's answer back on the phone |

The **glass-to-glass** delay, from the real world to the image on the phone, cannot be measured from inside the phone.
Use the **Stopwatch** button, following the method in issue #8:

1. Run the app's stopwatch on a **second** device: another phone or a tablet. Put it in front of the O4 Pro camera.
2. The first phone shows the live view in DJI Fly.
3. Take a photo with a third camera that shows both the stopwatch and the DJI Fly screen.
4. Delay = time on the stopwatch screen − time shown in the live view. Repeat about 10 times for Wi-Fi sharing and
   10 times for the USB-C cable, and report the median and the max.

The stopwatch is redrawn on every display refresh. It also shows the hundreds of milliseconds as a lit cell of a
10-cell bar, readable when the digits are blurred, and a square that flips every frame. Its resolution is about one
display refresh (8–17 ms) plus the camera exposure. Total delay to a recognized gesture is roughly
glass-to-glass + "capture → laptop answer" + the gesture's own hold time.

## 6. Limitations (read before testing)

- **DJI Fly may block screen capture.** If an app protects its window with `FLAG_SECURE`, Android gives the capture
  black frames instead. The app detects that and shows a red warning ("Captured frames are black…"). The laptop
  status line shows "PHONE REPORTS BLACK FRAMES". The app does **not** try to get around it, and it must not. Whether
  DJI Fly does this with the shared live view is **not verified**. It is the first thing to check (issue #9). A very
  dark scene also gives near-black frames. The warning appears only after 1.5 s of uniformly black frames.
- **Network: not verified.** If the goggles share the live view over their own Wi-Fi, the phone may not be able to
  reach the laptop at the same time. Options to try: the USB-C cable for goggles → phone, keeping the phone's Wi-Fi
  for the laptop; or the laptop joining the same network. The app needs only UDP between phone and laptop, on port
  5005 by default.
- **Coordinates are relative to the crop** (section 4), or to the whole screen with "No crop". Even with a good
  crop the live view on the phone is a downscaled copy of the camera picture: the person has fewer pixels than in
  the drone's own recording. The auto crop only finds uniform dark bars; it is not verified with DJI Fly.
- **Frame rate.** The gesture windows are counted in frames for about 30 fps. At a lower phone frame rate they last
  longer in seconds. The laptop prints a warning, as the bench does.
- **Hand side.** The phone sends MediaPipe's raw "Left"/"Right" label. The laptop decides the person's side from the
  pose wrists, as in the bench. The colours of the points on the phone follow the raw label.
- **Camera mode** runs only while the app's screen is open. Screen capture keeps running in the background, which is
  the point.
- **No authentication** between phone and laptop. Use a trusted local network.
- **No commands to a drone.** This is a measurement and recognition prototype.

## 7. What was checked and what was not

- Built from a clean checkout with `./gradlew :app:testDebugUnitTest :app:assembleDebug`: compiles, 25 JVM unit
  tests pass (protocol JSON, black-frame detector, crop and bar detection, frame-rate and latency statistics,
  model verification).
  Android Lint finds no errors.
- The JSON written by the app's serializer is fed to the Python receiver in `src/tests/test_phone_receiver.py`, and
  a real reply from the receiver is parsed in the Kotlin tests.
- The laptop receiver was run end to end over UDP on one machine with the real clip
  `data/bench/DJI_20261105095429_0001_D`. It gives the same command sequence as running `GestureDemo` on the file
  directly.
- **Not checked on a real phone:** screen capture, the camera mode, MediaPipe on the device, the measurements, the
  badge, the stopwatch, the crop. Nor with DJI Fly or Goggles 3. These are for the author to try. See `docs/MEMORY.md`.

## Wire protocol

`gcc.link/1`: one JSON object per UDP datagram. The frame is the bench `*.landmarks.jsonl` record (`src/bench/landmarks.py`)
plus `session`, `seq`, `sent_ms` and `metrics`. The laptop answers each frame with `state`, echoing `sent_ms`. The full
description is in the docstring of `src/bench/receive.py`.

## Layout

- `app/src/main/java/io/github/aitalra/gesturecine/`
  - `MainActivity.kt`: the screen.
  - `ScreenCaptureService.kt`: MediaProjection in a foreground service.
  - `CameraCapture.kt`: CameraX.
  - `FramePipeline.kt`: newest-frame-only worker, black-frame check, MediaPipe, UDP, measurements.
  - `Landmarkers.kt`: MediaPipe Tasks, VIDEO mode.
  - `ModelStore.kt`: download and SHA-256 check.
  - `LinkProtocol.kt`, `UdpLink.kt`: protocol and socket.
  - `Measurements.kt`: fps, quantiles, black-frame detector.
  - `Crop.kt`: crop fractions and the dark-bar detector for the auto crop.
  - `LandmarkPreview.kt`, `FloatingBadge.kt`, `StopwatchActivity.kt`: display.
- `app/src/test/`: JVM unit tests.
