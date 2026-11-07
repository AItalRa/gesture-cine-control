# Path B onboard computer: Radxa ZERO 3W — OS, UART, power, camera, recognition speed

Session of 07.11.2026, written together with the code in `src/onboard/`. It extends `companion_computer.md`
(which chose the board) with what is needed to install and run it.

**Markers.** ✅ read in a primary source (the file is linked; the docs.radxa.com, armbian.com, ai.google.dev and
betaflight.com sites are blocked in this environment, so their source files were read from the official GitHub
repositories, the same files the sites are built from). ⚠ a search result or a third-party measurement, not
cross-checked. 🧮 arithmetic in this document. ❓ not verified anywhere; needs a check on the board.

Short links used below:
- **[RD]** Radxa documentation sources, ZERO 3 section, English, commit 1737342 (6 Nov 2026):
  `https://raw.githubusercontent.com/radxa-docs/docs/main/i18n/en/docusaurus-plugin-content-docs/current/zero/zero3/` + file
- **[RO]** Radxa overlays: `https://raw.githubusercontent.com/radxa-pkg/radxa-overlays/main/arch/arm64/boot/dts/rockchip/overlays/` + file
- **[AB]** Armbian build: `https://raw.githubusercontent.com/armbian/build/main/` + file
- **[LX]** Linux mainline: `https://raw.githubusercontent.com/torvalds/linux/master/` + file

## 1. Summary

| Question | Answer | Status |
|---|---|---|
| OS | **Radxa OS, Debian 12 "bookworm", vendor kernel 6.1** (image `radxa-zero3_bookworm_kde_b1`, release `rsdk-b1`) — the only officially tested image with kernel 6.1 | ✅ |
| UART for MSP | **UART4-M1: pin 18 = TX, pin 16 = RX**, overlay `rk3568-uart4-m1`; device node expected `/dev/ttyS4` | ✅ pins/overlay, ❓ node |
| Power | 5 V only; Radxa: "5V/2A or higher" (spec) vs "≥15W" (FAQ); no official consumption, heat or boot-time data | ✅ / no data |
| Camera | **CSI: Raspberry Pi Camera V2 (IMX219, 3 g) or Radxa Camera 8M (IMX219)** — on Radxa's supported list; USB UVC as a fallback | ✅ list, ❓ on our image |
| MediaPipe speed | **No measurement exists for RK3566 / Cortex-A55.** Method and tool: `python -m onboard.measure` (§6) | no data |
| NPU | Needs the vendor kernel driver; no MediaPipe models in the Rockchip model zoo; not used in v1 | ✅ |
| Firmware | `active` mode needs **Betaflight 2026.6+ (MSP API 1.48)**: 2025.12.x holds the last MSP frame forever | ✅ |

## 2. Operating system

- Radxa OS is "an operating system customized by Radxa based on Debian OS" ✅ [RD `README.md`].
- Officially tested images ✅ [RD `download.md`]: "6.1 Kernel: radxa-zero3_bookworm_kde_b1" (tag `rsdk-b1`) and
  "5.10 Kernel: radxa-zero3_debian_bullseye_xfce_b6" (tag `b6`); "other images have not been rigorously tested".
  The newest tags in `radxa-build/radxa-zero3` (`rsdk-b1`, `rsdk-t2`, `rsdk-t3`) are commits of 18.04.2025 (commit
  dates read with `git ls-remote`; release dates: ❓, api.github.com is blocked).
- Third-party images listed by Radxa: Armbian, DietPi, Android 11, OpenIPC, OpenWrt ✅ [RD `download.md`].
- Armbian ✅ [AB `config/boards/radxa-zero3.conf`]: a `.conf` board (not `.csc`), `KERNEL_TARGET="vendor,current,edge"`;
  vendor = 6.1 (`rk-6.1-rkr7.2`) [AB `config/sources/families/include/rockchip_vendor_common.inc`],
  current = 6.18, edge = 7.3 [AB `config/sources/families/include/rockchip64_common.inc`].

**Choice: Radxa OS bookworm, kernel 6.1.** Reasons: (1) it is the image Radxa tests; (2) the camera overlays and
the camera guide are written for it (`rsetup`, `/boot/extlinux/extlinux.conf`) ✅ [RD `accessories/camera.md`];
(3) the mainline device tree for the board has no CSI/ISP nodes ✅ [LX `arch/arm64/boot/dts/rockchip/rk3566-radxa-zero-3.dtsi`],
so on Armbian current/edge the CSI camera most likely does not work (inference, ❓); (4) the NPU driver exists only
in the vendor kernel (§7). Python on bookworm is 3.11 (Debian 12 default ❓ not read in this session).
The image is a KDE desktop: switch to text mode to save RAM and boot time (`sudo systemctl set-default multi-user.target`, ❓ effect not measured).

## 3. UARTs on the 40-pin header

✅ [RD `hardware-design/hardware-interface.md`], overlay descriptions ✅ [RO]:

| UART | TX pin | RX pin | Overlay | Note |
|---|---|---|---|---|
| UART2-M0 | 8 | 10 | `rk3568-uart2-m0` | **debug console**, "1500000n8"; "not recommended for use as a normal UART… input on the serial port will interrupt the boot process" |
| UART3-M0 | 5 | 3 | `rk3568-uart3-m0` | pins 3/5 have extra I2C pull-ups ("work abnormally when used as GPIOs") — avoid |
| **UART4-M1** | **18** | **16** | `rk3568-uart4-m1` | "On Radxa ZERO 3 this is RX pin 16 & TX pin 18" — **chosen for MSP** |
| UART5-M1 | 32 | 33 | `rk3568-uart5-m1` | spare |
| UART9-M1 | 21 | 24 | `rk3568-uart9-m1` | spare |

- Logic level: "All GPIOs | 3.3V | 3.63V" (maximum) ✅ — the same as the flight controller's UART (3.3 V), no level shifter.
  **Never connect a 5 V UART.**
- Enable on Radxa OS: `sudo rsetup` → Overlays → Manage overlays → tick "Enable UART4-M1" → reboot; the overlay
  appears in `/boot/extlinux/extlinux.conf` as `fdtoverlays /boot/dtbo/…dtbo` ✅ [RD `accessories/camera.md`,
  `common/config/rsetup/_enable-uart2-m0.mdx`]. Overlay compatibility `radxa,zero3` ✅ [RO `rk3568-uart4-m1.dts`].
- Device node: mainline aliases `serial4 = &uart4` ✅ [LX `arch/arm64/boot/dts/rockchip/rk356x-base.dtsi`] → `/dev/ttyS4`
  expected; on the vendor kernel ❓ — check with `ls /dev/ttyS*` after the reboot and put the result into
  `serial.port` of the config.
- Armbian (if used): the boot script loads `${overlay_prefix}-${overlay_file}.dtbo` for each name in `overlays=` of
  `armbianEnv.txt` ✅ [AB `config/bootscripts/boot-rk35xx.cmd`]; the vendor kernel builds `rk3568-uart4-m1.dtbo` ✅
  (armbian/linux-rockchip `rk-6.1-rkr7.2`, `arch/arm64/boot/dts/rockchip/overlay/Makefile`); so `overlays=uart4-m1`
  should work (inference ❓).

**Flight controller side** (from `docs/betaflight/desk_test.md`, checked there against Betaflight 2025.12.1/2026.6.2 and
the SpeedyBee F405 AIO target config): UART4 = PC10 (TX) / PC11 (RX), UART6 = PC6 / PC7; both are free in the
author's backups; MSP at 115200: `serial UART4 1 115200 57600 0 115200`. Which pads (T4/R4, T6/R6) exist on the
board revision is still ❓ (desk_test.md §6).

## 4. Power from the flight controller's 5 V BEC

| Fact | Source |
|---|---|
| "powered via the USB-C 1 port (USB 2.0 OTG) and only supports 5V input. A 5V/2A or higher power adapter is recommended" | ✅ [RD `hardware-design/hardware-interface.md`] |
| "Recommended Power: ≥15W" (contradicts the line above) | ✅ [RD `faq.md`] |
| +5.0V on header pins 2 and 4; powering the board through them is **not described** by Radxa | ✅ pinout / ❓ back-powering |
| No official power consumption, heat, heatsink, maximum temperature or throttling information in the ZERO 3 docs | ✅ (searched) |
| Third-party: 0.9 W idle / 2.6 W load | ⚠ sbc.compare (from `companion_computer.md` [B19]) |
| SpeedyBee F405 AIO: "5V Power Out: 2.0A max"; Betaflight design guideline: 5 V "at least 1A, preferably 1.5A to 2A" | ✅ (`companion_computer.md` [S53], [S49]) |

🧮 2.6 W ⚠ / 5 V ≈ 0.52 A for the board under load, camera not included (IMX219 module consumption: no data).
That leaves room on a 2 A BEC that also feeds the receiver and GPS, **on paper**. Unknowns: the start-up peak,
the camera, Wi-Fi transmit peaks, BEC sag on a full-throttle punch. Plan:
1. On the desk: power the board from a USB-C supply through a USB power meter; read idle, `onboard.measure` load,
   and boot peak. 2. If peak > ~1.2 A or the BEC feeds other 5 V loads, use a separate 5 V regulator from the
   battery (`companion_computer.md` §10 lists the Pololu D24V22F5, 5 V 2.5 A ⚠).
3. Wiring: the lightest way is the 5 V and GND pads of the flight controller to header pins 2 (5 V) and 6 (GND)
   — common practice but not documented by Radxa (❓); the documented way is USB-C 1 (a short soldered pigtail).
4. Heat: no data. On the desk without props there is no airflow; watch `cpu_temp_c` on the web page and the
   `temp_c` of `onboard.measure`; a small stick-on heatsink is cheap insurance (❓ need not proven).

## 5. Camera: CSI chosen, USB as a fallback

- CSI: "one 4-lane MIPI CSI interface with a 22-Pin, 0.5mm pitch FPC connector" ✅ [RD `hardware-interface.md`].
- "Currently supported cameras are: Raspberry Pi Camera V1.3 (OV5647), Raspberry Pi Camera V2 (IMX219), Radxa Camera
  8M (IMX219)", enabled by an `rsetup` overlay ✅ [RD `accessories/camera.md`]; overlays `radxa-zero3-rpi-camera-v2`,
  `radxa-zero3-radxa-camera-8m` ✅ [RO].
- Radxa's capture example: `gst-launch-1.0 v4l2src device=/dev/video0 io-mode=4 ! videoconvert ! video/x-raw,format=NV12,width=1920,height=1080 ! …` ✅ [RD `accessories/camera.md`].
- USB: "USB-C 1 (USB 2.0 OTG, supports power and OTG) and USB-C 2 (USB 3.0 HOST)" ✅ [RD `hardware-interface.md`].
- Masses: Raspberry Pi Camera Module 2 — 3 g ✅ (`companion_computer.md` §8.2); Radxa Camera 8M — no data; the
  Pi camera has a 15-pin connector, so a 22→15-pin 0.5 mm ribbon is needed (≈1.5 g ⚠). Field of view of the IMX219
  module H 62° ✅ (§8.2) → 🧮 at 3 m it sees 2 × 3 × tan 31° ≈ 3.6 m across: enough for a person with raised arms.

**Choice: CSI IMX219 (Raspberry Pi Camera V2 or Radxa Camera 8M).** It is the only camera type Radxa lists as
supported, the lightest (≈3 g + ribbon, inside the ~4 g budget), and it leaves both USB-C ports free (one is the
power input). A USB UVC camera would be read through the generic Linux UVC driver (works with any kernel, no ISP),
which is simpler for software, but Radxa does not document any USB camera, the module plus a USB-C plug and cable is
heavier (no data on a ≤4 g UVC module), and it occupies the only USB 3.0 host port. The code supports both:
`camera.backend = "gstreamer"` (CSI, pipeline after Radxa's example, ending in an appsink with `drop=true max-buffers=1`)
or `"v4l2"` (USB, MJPG). ❓ Neither is verified on the board: the exact `/dev/videoN` of the rkisp main path, the NV12
640×480@30 mode of the IMX219 driver, and OpenCV's GStreamer support in Debian's `python3-opencv` are to be checked.
The Camera Module 3 Wide (IMX708) from `companion_computer.md` is **not** on Radxa's list.

## 6. MediaPipe Hands + Pose speed on RK3566

What is known:
- MediaPipe 1.2.2 (03.11.2026) ships `mediapipe-1.2.2-py3-none-manylinux_2_28_aarch64.whl` for CPython 3.9–3.14 ✅
  [`https://pypi.org/pypi/mediapipe/json`]; the author's bench clips were extracted with 1.2.2
  (`data/bench/…` headers). Its dependencies include `opencv-contrib-python` and `matplotlib`; `import mediapipe`
  imports `cv2` and `matplotlib.pyplot` (`mediapipe/tasks/python/vision/drawing_utils.py` in the wheel) ✅ (wheel
  inspected); `libmediapipe.so` links `libEGL.so.1` and `libGLESv2.so.2` ✅ (`readelf -d`). Hence `install.sh`
  installs Debian's `python3-opencv` (GStreamer) + `python3-matplotlib` + `libegl1 libgles2`, and MediaPipe with
  `--no-deps` so that pip's OpenCV (no GStreamer) does not shadow Debian's (❓ whether everything imports on the board).
- GPU: "GPU support is currently limited to Ubuntu platforms" ✅ (`mediapipe/tasks/python/core/base_options.py` in 1.2.2)
  → CPU on Radxa OS. CPU inference goes through TFLite with XNNPACK by default ✅
  (`tensorflow/lite/BUILD` `tflite_with_xnnpack_default`; the wheel contains the "Created TensorFlow Lite XNNPACK
  delegate for CPU." log line). The Python Tasks API has no thread-count option ✅ (1.2.2 sources).
- Model cards: hand detector input 192×192, landmarks 224×224, **no latency figures** ✅ (Hand Tracking Lite/Full
  model card, Oct 2021); BlazePose GHUM: "Lite model runs ~44 FPS on a CPU via XNNPack TFLite… on a Pixel 3. Full model
  runs ~18 FPS on a CPU… Heavy ~4 FPS" ✅ (BlazePose GHUM 3D model card, storage.googleapis.com/mediapipe-assets).
- Community, ARM boards: Raspberry Pi 4 "Hand tracking and Pose detection… frame rate of 1.12", no conditions ⚠
  (github.com/Firos333/Hand_tracking-Pose_detection-In-RPI); Pi 5 pose 6.1 / ≈12 / ≈3.2 FPS (full/lite/heavy) ⚠
  (`companion_computer.md` [M25]).
- **For RK3566 / Cortex-A55 there is no published MediaPipe measurement at all.** The Pixel 3 and Pi figures cannot be
  transferred to a 4×A55 at 1.6 GHz ✅ [RD `README.md`: "Quad-core Cortex-A55, up to 1.6GHz"].

Why it matters: the detector windows of `vision_engine` are set in frames for 30 fps (`demo_webcam.py` docstring);
at a lower rate gestures stretch in time. Expect to tune (author's decision) if the board gives, say, 5–10 fps.

**How to measure** (tool written in this session, `src/onboard/measure.py`, tested with fake models only):
```
sudo systemctl stop gesture-cine-onboard
cd /opt/gesture-cine/src && ../venv/bin/python -m onboard.measure --source camera --frames 500
../venv/bin/python -m onboard.measure --source camera --pose full
../venv/bin/python -m onboard.measure --source camera --num-hands 1
```
It prints p50/p95/p99 per frame for hands, pose and the whole frame, the achieved FPS, the camera read time, the CPU
frequency and governor before/after and the temperature range. Run it with a person 2–4 m away showing both hands,
after 50 warm-up frames, ≥ 500 frames, with the governor noted; repeat after 10 minutes to see throttling. The
web page shows the same live numbers (`camera.fps`, `camera.vision_ms`).

## 7. NPU

- rknn-toolkit2 "Latest version: v2.5.0", platforms include "RK3566/RK3568 Series"; "RKNPU kernel driver… can be
  found in the Rockchip kernel code" ✅ (`airockchip/rknn-toolkit2` README).
- Rockchip kernel develop-6.1: `drivers/rknpu` version 0.9.8, matches `rockchip,rk3568-rknpu`; `rk356x.dtsi` has
  `rknpu: npu@fde40000` ✅ (`rockchip-linux/kernel` develop-6.1).
- Mainline "rocket" accel driver: first in v6.18; "Hardware currently supported: RK3588" ✅
  [LX `Documentation/accel/rocket/index.rst`]; mainline `rk356x-base.dtsi` has no NPU node ✅. An RK3568 RFC exists ⚠.
- Model zoo, RK3566/RK3568 column: yolov8n-pose 640×640 INT8 **23.7 FPS** ("maximum NPU frequency", "does not include…
  pre-processing and post-processing") ✅ (`airockchip/rknn_model_zoo` README). No MediaPipe hand or pose models there;
  community conversions exist without published timings ⚠.
- Vendor TOPS figure for RK3566: not found in a primary source (0.8 / 1 TOPS only from third parties ⚠).

**Conclusion:** v1 runs MediaPipe on the CPU (the same models as the bench and path A). The NPU is a later step:
converting the palm detector + hand landmark + pose models to RKNN and comparing with §6 on the same clip.

## 8. Wi-Fi access point for the ground page

- Spec: "Wi-Fi 6 (802.11 a/b/g/n/ac/ax) BT 5.4" ✅ [RD `README.md`]; FAQ: "Early versions (e.g. the AP6212 module) only
  support 2.4GHz… the current shipping version (V1.12I) uses a dual-band Wi-Fi 6 module" ✅ [RD `faq.md`];
  the schematic is "v1.12 … (AIC8800 version)" ✅ [RD `download.md`]. **Check the board revision**: an early one
  is 2.4 GHz only.
- Radxa's hotspot guides use NetworkManager: `nmtui` → Wi-Fi, mode Access Point ✅ [RD `radxa-os/ap.md`], or
  `sudo nmcli device wifi hotspot ifname <if> con-name MyHotspot ssid MyHotspotSSID password 12345678` ✅
  (radxa-docs `common/radxa-os/_ap-and-sta.mdx`). `install.sh --wifi-ap` runs that command with `band a|bg`
  (an nmcli option, not in Radxa's text) ❓ not run on the board. Default login of Radxa OS: `radxa` / `radxa` ✅
  [RD `radxa-os/uart.md`] — change it.
- Band: 5 GHz by default in `install.sh`, because a 2.4 GHz radio link (ELRS 2.4) suffers from Wi-Fi noise
  ("Interference… is seen as a drop in LQI" ✅ `companion_computer.md` [E2]). The author's current receiver is SBUS on
  UART2 (radio band unknown, ❓).
- The page is for the ground: settings lock while armed (§9); turning the access point off in flight is not
  automated (it needs root) — ❓ whether it interferes at all is to be checked with the radio's LQI telemetry.

## 9. Safety design (what the code does, and why)

1. **Never arms.** `msp_bridge.ArmGuard` refuses any frame with an ARM-range value on the ARM channel; the config
   refuses a mask containing ARM (AUX4), the MSP OVERRIDE switch (AUX6) or **throttle**. The service never sends
   `MSP_SET_ARMING_DISABLED` (tested).
2. **Pilot in charge.** The flight controller applies MSP values only while the pilot holds MSP OVERRIDE
   (`rx/msp_override.c`, `desk_test.md`). Manoeuvres also require: mode `active`, ARMED, the switch on, fresh
   telemetry, camera OK, battery not WARNING/CRITICAL, MSP API ≥ 1.48. Any of these failing ends the manoeuvre (hover).
3. **Watchdogs.** No fresh vision command for 0.5 s → `RcOverride` sends centred sticks. On MSP API ≥ 1.48 it then
   stops sending, and Betaflight returns the channels to the transmitter after 300 ms (`RX_MSP_RC_FRAME_FRESH_MS`,
   `rx/msp.c` @2026.6.2 ✅, in `desk_test.md`). The MSP loop is watched by a thread (exit after 2 s stall → port closed)
   and by systemd `WatchdogSec=5` + `Restart=always`.
4. **The 2025.12 limitation.** On 4.5.x/2025.12.x "the last received MSP values are held indefinitely" (official
   guide, `MSP-Companion-Computer-Control.md` ✅). So "stop sending → the pilot gets the sticks back" is true **only on
   2026.6+**. On 2025.12 the service keeps sending centred sticks instead (NEUTRAL_HOLD); a crashed process leaves
   the last frame held (bounded by `limits`, tested) until the pilot turns MSP OVERRIDE off. Therefore `active` is
   refused below API 1.48 (`safety.active_requires_api`). The author's board runs 2025.12.1: update before any flight
   with `active`.
5. **Mask must match.** The flight controller's `msp_override_channels_mask` must be **11** (roll, pitch, yaw) for
   path B. If it were 15 (the desk-test value), Betaflight would take the throttle from MSP, and the service sends
   1000 µs there — motors to idle in flight. Run the bench checklist with `--mask 11`: it measures the real mask.
6. **Settings.** Changeable only on the ground: locked while ARMED, latched until a fresh DISARMED status (a lost link
   in flight keeps the lock). Only mode, limits and manoeuvre parameters; all within hard caps
   (roll/pitch ≤ 0.30, yaw ≤ 0.50 of half the stick travel, manoeuvre ≤ 20 s). PIN, 5 tries then 30 s lock-out.
7. **Privacy.** No frames are written anywhere (no code path; tested), the status and logs carry no GPS coordinates,
   craft name or board UID (tested); logs go to journald.

## 10. Boot time

No official or measured boot time for the ZERO 3W was found (Radxa docs: none ✅ searched). The service needs
boot + model loading (MediaPipe init time on RK3566: no data) + the MSP handshake. Measure on the board:
`systemd-analyze`, `systemd-analyze blame`, and the time of the first `LINK_OK` and `CAMERA_OK` in
`journalctl -u gesture-cine-onboard -o short-monotonic`. The drone can be armed before the service is up — the
service is optional for flight (observe mode, MSP OVERRIDE off).

## 11. Shopping list

| # | Item | Why | Note |
|---|---|---|---|
| 1 | Radxa ZERO 3W, 2 GB or 4 GB RAM, with eMMC (8 GB or more) | the board | eMMC avoids a microSD in a vibrating frame; otherwise a 16–32 GB A1/A2 microSD. $42–46 ⚠ |
| 2 | Raspberry Pi Camera Module 2 (IMX219) **or** Radxa Camera 8M (IMX219) | gesture camera | both on Radxa's list ✅; 3 g (CM2) ✅ |
| 3 | 22-pin → 15-pin, 0.5 mm FPC camera ribbon, 5–10 cm | Pi camera to the ZERO 3W | not needed if the Radxa camera comes with a 22-pin cable (❓ check the listing) |
| 4 | USB-UART adapter, **3.3 V logic** (CP2102/CH340/FT232) | serial console UART2 at 1 500 000 baud for first boot; desk test | probably already bought for `desk_test.md` |
| 5 | USB-C power supply 5 V ≥ 3 A + USB-C power meter | bench power and the consumption measurement (§4) | |
| 6 | Silicone wire 28–30 AWG (3 colours), heat-shrink, optionally JST-SH 1.0 mm 4-pin pigtails | TX, RX, GND, 5 V to the flight controller | |
| 7 | Small stick-on heatsink + thermal pad | §4 heat (no data) | optional |
| 8 | Optional: 5 V 2.5 A step-down regulator (e.g. Pololu D24V22F5 ⚠) | if the BEC margin is not enough | |
| 9 | M2 nylon standoffs / foam tape | mounting with vibration damping | |

## 12. Not verified — needs the board

- Everything in `src/onboard/` on real hardware (`onboard_verified_on_hardware: false`): only the flight controller
  simulator and fake cameras were used.
- `/dev/ttyS4` for UART4-M1 on the vendor kernel; the CSI `/dev/videoN`, the NV12 640×480 mode, GStreamer in
  `python3-opencv`; MediaPipe 1.2.2 importing with `--no-deps` on Radxa OS; `nmcli` access point; back-powering
  through header pin 2/4.
- Power draw, heat, throttling, boot time, MediaPipe FPS (§4, §6, §10).
- Whether the board's Wi-Fi disturbs the radio link.
- The manoeuvre trajectories (DRONY/ORBIT/FOLLOW) are this session's simple first version; signs and gains are not
  flight-tested. Questions for the author are in `docs/MEMORY.md`.
