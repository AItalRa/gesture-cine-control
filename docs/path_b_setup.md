# Path B: setting up the onboard computer (Radxa ZERO 3W) — a beginner's guide

This guide takes you from a new Radxa ZERO 3W to the gesture service running on it and talking to your
Betaflight flight controller on the desk. **No propellers at any point of this guide.**

What you get: a small computer on the drone with its own camera. It recognises the gestures from
`docs/GESTURES_SPEC.md` and sends stick commands to Betaflight over a serial wire (MSP). You can watch
and set it up from a phone over the board's own Wi-Fi.

Background and sources: `docs/research/onboard_computer.md`. Betaflight side in detail: `docs/betaflight/desk_test.md`.

> **Status (07.11.2026): nothing in this guide has been done on real hardware yet.** The software was tested only
> against a flight controller simulator. Steps marked ❓ are the ones most likely to need a correction; tell us
> what you saw.

## The rules that keep you safe

1. **Your transmitter is always in charge.** The computer can move the sticks only while you hold the
   **MSP OVERRIDE** switch on. Switch it off, and every stick is yours again, at once.
2. The computer **never arms** the drone and **never touches throttle**. You arm, you control height.
3. Out of the box the service is in **observe** mode: it recognises gestures and shows them, but holds the
   sticks centred. **active** mode (gestures start short, limited moves) can only be switched on the ground,
   and only works with **Betaflight 2026.6 or newer**. Your board has 2025.12.1 today: on that version, if the
   computer dies, Betaflight keeps its last stick values until you flip MSP OVERRIDE off. Update first.
4. Settings are locked while the drone is armed.

## 0. Parts

See the shopping list in `docs/research/onboard_computer.md` §11. In short: Radxa ZERO 3W (with eMMC, or a
microSD card), a Raspberry Pi Camera V2 or Radxa Camera 8M (IMX219) with a 22-pin cable, a 3.3 V USB-UART
adapter, thin silicone wire, a USB-C 5 V supply, a soldering iron.

## 1. Put the operating system on the board

1. On your computer, open Radxa's download page for the ZERO 3 (docs.radxa.com → ZERO 3 → Download) and take the
   image **radxa-zero3_bookworm_kde_b1** (Debian 12, kernel 6.1). This is the image Radxa tests and the one the camera
   guide is written for.
2. Write it to the microSD card with **balenaEtcher** (Radxa's guide uses it): choose the downloaded file, the card,
   "Flash". For a board with eMMC, follow Radxa's page "Install OS on eMMC" instead.
3. Put the card in the board. Plug a USB-C supply into **USB-C 1** (the power port; the board takes 5 V only).
4. First login. Either a micro-HDMI screen and a USB keyboard, or the serial console:
   adapter **RX ← pin 8**, adapter **TX → pin 10**, adapter **GND → pin 6**, speed **1 500 000** baud, 8N1
   (do not connect the adapter's 5 V or 3.3 V pin). User `radxa`, password `radxa` — **change it now** with `passwd`.
5. Connect the board to your home Wi-Fi for the installation (needs internet once):
   ```bash
   sudo nmtui
   ```
   "Activate a connection" → your network → password.
6. Optional, saves memory and boot time: start without the desktop.
   ```bash
   sudo systemctl set-default multi-user.target
   ```

## 2. Turn on the serial port (UART4) and the camera

```bash
sudo rsetup
```
Overlays → Manage overlays → tick **Enable UART4-M1** and your camera's overlay
(**radxa-zero3-rpi-camera-v2** for a Raspberry Pi Camera V2, **radxa-zero3-radxa-camera-8m** for the Radxa
camera) → OK → reboot. Then check:
```bash
ls /dev/ttyS*
```
```bash
ls /dev/video*
```
You expect `/dev/ttyS4` (❓ the exact name on this kernel is not confirmed; if it is different, write it into
`serial.port` in step 5) and at least `/dev/video0`. If `/dev/video0` is missing, Radxa's guide says the camera
overlay did not apply: check that `/boot/extlinux/extlinux.conf` has a `fdtoverlays` line with your camera.

Connect the camera ribbon with the board **off** (mind the direction of the contacts, see Radxa's camera page).
Quick camera test (Radxa's guide command, shortened to one frame — ❓ not run; it writes one picture to your home
folder, delete it afterwards):
```bash
gst-launch-1.0 v4l2src device=/dev/video0 io-mode=4 num-buffers=1 ! videoconvert ! video/x-raw,format=NV12,width=1920,height=1080 ! jpegenc ! filesink location=$HOME/test.jpg
```

## 3. Solder the board to the flight controller

Unplug the battery and USB from everything first.

```
 Radxa ZERO 3W 40-pin                      Flight controller (SpeedyBee F405 AIO)
 ─────────────────────                     ──────────────────────────────────────
 pin 18  UART4 TX  ─────────────────────►  R4  (UART4 RX)      or R6 for UART6
 pin 16  UART4 RX  ◄─────────────────────  T4  (UART4 TX)      or T6 for UART6
 pin 14  GND       ──────────────────────  GND
 pin 2   +5 V      ◄─────────────────────  5V  (BEC out)       see the power note
```

- **TX goes to RX, RX goes to TX.** This is the most common mistake: if nothing works, swap the two.
- Both sides are **3.3 V logic**: connect them directly, no level shifter. Never connect a 5 V signal to pins 16/18.
- **Power note.** Radxa documents power only through USB-C 1 ("5V/2A or higher"); feeding 5 V into header pin 2
  is common but not described by Radxa (❓). The SpeedyBee's 5 V output is rated "2.0A max" and also feeds your
  receiver and GPS. Measure the board's current on the desk with a USB power meter first (see
  `onboard_computer.md` §4); if it is close to the limit, use a separate 5 V regulator from the battery.
  For all desk steps below you may simply power the board from its USB-C supply and connect only TX, RX and GND.
- Which pads exist on your board revision (T4/R4 or T6/R6) is still to be checked by eye (desk_test.md §6).
- Keep the wires short and twisted together (TX, RX, GND).

## 4. Set the port and MSP OVERRIDE in Betaflight

Connect the flight controller to the Betaflight App over USB. In the **Ports** tab, row **UART4** (or UART6):
switch **Configuration/MSP** on, speed **115200**, Save. Or in the CLI:
```
serial UART4 1 115200 57600 0 115200
```
Then the MSP OVERRIDE switch. **For path B the mask is 11** (roll, pitch, yaw — not throttle):
```
set msp_override_channels_mask = 11
set msp_override_failsafe = OFF
aux 8 50 5 1800 2100 0 0
save
```
(the same lines as `desk_test.md` §4, only the mask differs). `aux 8 50 5 …` puts MSP OVERRIDE on **AUX6**
(channel 10), high position; `save` reboots the flight controller. Give MSP OVERRIDE a switch on your transmitter
that you can reach without looking. If you choose another AUX, change `msp.override_aux_channel` in the
onboard config too.

> ⚠️ If you did the desk test before, your mask is **15**. Change it to **11**. With 15 Betaflight would take
> throttle from the computer, which always sends low throttle — the motors would go to idle in flight.

Check: `get msp_override_channels_mask` shows 11, `serial` shows UART4 with function 1, `aux` shows line 8.

## 5. Install the gesture service

On the board (with internet):
```bash
git clone https://github.com/AItalRa/gesture-cine-control.git
```
```bash
cd gesture-cine-control
```
```bash
sudo bash src/onboard/deploy/install.sh --wifi-ap gesture-cine --wifi-pass 'choose-a-long-passphrase'
```
The script installs the packages, a service user, the code in `/opt/gesture-cine`, MediaPipe, the models, the
config `/etc/gesture-cine/onboard.json`, the systemd service, and a Wi-Fi access point called `gesture-cine`
(5 GHz by default; `--wifi-band bg` for 2.4 GHz if your board revision has no 5 GHz). It prints a **web PIN —
write it down.** You can run the script again at any time (after `git pull`) — it updates the code and keeps
your config.

If your serial port is not `/dev/ttyS4`, edit the config and restart:
```bash
sudo nano /etc/gesture-cine/onboard.json
```
```bash
sudo systemctl restart gesture-cine-onboard
```
Useful commands:
```bash
systemctl status gesture-cine-onboard
```
```bash
journalctl -u gesture-cine-onboard -f
```

## 6. The web page

Join the Wi-Fi `gesture-cine` with your phone and open **http://10.42.0.1:8080/** (❓ NetworkManager's usual
address for a shared connection; if it does not open, look up the address with `nmcli device show`).

You see: the flight controller link, firmware, armed or not, the MSP OVERRIDE switch, the MSP send rate, battery,
camera state and frame rate, how many hands are seen, the gesture state, the current manoeuvre and the sticks the
computer holds, the CPU temperature, and the last events. Below: the mode (observe / active), the stick limits and
the manoeuvre settings. Changes need the PIN and are refused while the drone is armed.

## 7. Desk check — props off, battery on

Do these in order. Each must pass before the next.

| # | Do | Expect on the page |
|---|---|---|
| 1 | Power the flight controller (battery, **no props**), board running | flight controller **OK**, firmware and API shown, armed **no**, MSP sending **STREAMING 50 Hz** |
| 2 | Betaflight App on USB → **Receiver** tab; flip MSP OVERRIDE on | roll, pitch, yaw bars jump to **1500** and stay; throttle follows your stick; off → all follow your sticks |
| 3 | Stand 2–3 m in front of the camera | camera **OK**, frame rate shown, pose **yes**, hands 1–2 |
| 4 | Raise the left fist for 3 s | gesture state **COMMAND_READY**, event `GESTURE COMMAND_MODE_ENTERED` |
| 5 | Board off, disconnect the camera ribbon, board on (never unplug the ribbon while powered) | camera **ERROR**, event `OVERRIDE_SOURCE_LOST`; with MSP OVERRIDE on the Receiver bars stay at 1500 (2025.12) or return to your sticks after ~0.3 s (2026.6) |
| 6 | `sudo systemctl kill -s KILL gesture-cine-onboard` | on 2026.6 the bars return to your sticks after ~0.3 s; on 2025.12 they stay at the last values until you flip MSP OVERRIDE off. The service restarts by itself within a few seconds |
| 7 | Arm on the desk (props off!) | armed **yes**, the settings show **locked**; Save is refused. Disarm → unlocked |
| 8 | Optional, measure speed (stop the service first) | see `onboard_computer.md` §6: `python -m onboard.measure` |

The bench checklist from the desk test also works through the onboard UART (stop the service, it holds the port):
```bash
sudo systemctl stop gesture-cine-onboard
```
```bash
cd /opt/gesture-cine/src && sudo -u gesture-cine ../venv/bin/python -m msp_bridge.bench --port /dev/ttyS4 --checklist --mask 11
```

Only after all of this, Betaflight 2026.6+, and a successful hover with MSP OVERRIDE on in observe mode, consider
`active`, with the default small limits (±10 % roll/pitch, ±20 % yaw, at most 6 s per move), in a large empty
space, switch in your hand.

## 8. When something does not work

| Symptom | Check |
|---|---|
| flight controller **ERROR: could not open /dev/ttyS4** | the overlay (step 2), the port name (`ls /dev/ttyS*`), the config |
| **ERROR: no reply** (timeouts) | TX/RX swapped; Ports tab MSP on the right UART; same speed 115200 on both sides; GND connected |
| **override is unsafe: … map** | the flight controller's channel map differs from `msp.channel_map` in the config |
| setup warning **MSP OVERRIDE is not assigned** | step 4: `aux 8 50 5 …` was not saved |
| camera **ERROR** | the camera overlay, the ribbon direction, `ls /dev/video*`; `camera.device` in the config |
| a model file missing | run `install.sh` again with internet |
| manoeuvres not allowed: "… < 1.48" | update Betaflight to 2026.6 or newer |

Nothing writes camera frames or GPS positions to disk; logs are in the system journal.
