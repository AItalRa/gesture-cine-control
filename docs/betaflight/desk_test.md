# Desk test of the MSP bridge on the SpeedyBee F405 AIO (propellers off)

This guide is for someone who has never programmed. Follow it top to bottom. Every Betaflight command
below was checked against the Betaflight source code of the version named next to it (links at the end).
Anything that could not be checked is marked **⚠ not verified**.

**What you will do:**

1. Make a backup of the flight controller settings, so you can undo everything.
2. Install Python and the project on the Mac.
3. Tell Betaflight which channels the computer may control and which switch hands them over.
4. **Quick check over USB:** the Mac talks to the flight controller through its own USB cable.
   The Betaflight Configurator must be closed for this step.
5. **Main test over a USB-UART adapter soldered to UART4 or UART6**, exactly as the onboard computer will be
   connected on the drone. The flight controller's USB stays free for the Configurator, so you can watch the
   Receiver tab while the bridge runs.

The bridge never arms the drone. The test program checks this too.

**Time:** about one hour for the first run. **You need:** the drone or the bare flight controller, the
transmitter (radio) bound to its receiver, a USB cable, a 3.3 V USB-UART adapter (CP2102, FT232 or CH340
type), three thin wires and a soldering iron for step 5.

---

## 1. Safety first

- **Remove all propellers.** Betaflight's own rule: "Always remove your propellers if you are setting up for
  the first time, flashing firmware, or if in any doubt."
- **Do the whole test on USB power, with no flight battery connected.** The motors take their power from the
  battery, so without it they cannot spin. Keep the propellers off anyway.
- **Never arm during this test.** Keep the ARM switch on the transmitter in the disarmed position. If the
  flight controller arms, the test program stops by itself.
- **The emergency stop is the MSP OVERRIDE switch.** Flipping it OFF gives the sticks back to the transmitter
  at once. Next, press `Ctrl+C` in the Terminal window, then unplug the USB cable.

### 1.1 Make a backup before you change anything

1. Connect the flight controller to the Mac with the USB cable and open the **Betaflight Configurator**.
   Since version 2025.12 it is called **Betaflight App**; the steps are the same. Click **Connect**.
2. Open the **CLI** tab and type:
   ```
   diff all
   ```
3. Click **Save to File** and save it, for example as `backup_before_desk_test.txt`.

Keep this file **only on your Mac**. A `diff all` contains the `mcu_id` line, which is the unique serial number
of the processor, and your craft name. Do not post it on GitHub.

### 1.2 How to undo everything

Open the **CLI** tab, click **Load from file**, choose `backup_before_desk_test.txt`, and confirm.
The backup starts with `batch start` and `defaults nosave` and ends with `save`. So it first resets the board
to factory settings, then applies your settings, then saves and reboots.

**Only restore a backup into the same firmware version it came from.** Betaflight's CLI guide says: "Never
paste a `diff` or `dump` from one firmware version into a different version". If you update the firmware
(section 2), set it up again by hand and use the old file only as a reference.

---

## 2. Which firmware to use

What happens when the onboard computer stops sending (it crashes, the cable falls off) depends on the
Betaflight version. The MSP OVERRIDE switch must still be ON for this to matter.

| Firmware | When MSP frames stop | Short frame, or switch ON before the computer sends |
|---|---|---|
| **2025.12.x** (your board now: 2025.12.1) and 4.5.x | The last values are **held forever** until you flip MSP OVERRIDE off | The missing channels drop to `rx_min_usec` = 885 µs, **throttle included** |
| **2026.6.x** (latest checked: 2026.6.2) | The channels **return to the transmitter after 300 ms** | The missing channels stay with the transmitter |

Both rows come from the Betaflight source code (`rx/msp.c`, `RX_MSP_RC_FRAME_FRESH_MS = 300` exists in
2026.6.2 and not in 2025.12.1) and from the official guide.

**Recommendation:**

- **Do this desk test on the 2025.12.1 you have now.** It shows the "held forever" behaviour on your own
  board, and the test program expects exactly that on 2025.12.
- **Before any flight where the computer controls the sticks, update to 2026.6.2 and run the checklist again.**
  The test program then expects the 300 ms return and fails if it does not happen. Update with the
  **Firmware Flasher** tab of the Betaflight App, target `SPEEDYBEEF405AIO`. The update erases the settings,
  so make a new backup afterwards.
- Do not go to 2026.12 or later yet. There the `serial` command no longer changes ports; ports are set by
  per-feature settings (`msp_uart_1` …). This project has not checked that version.

---

## 3. Install Python and the project on the Mac

Open the **Terminal** app: Finder → Applications → Utilities → Terminal. Type each command and press Enter.

1. **Check Python.** Version 3.10 or newer is needed. The project's tests run on 3.10 and 3.12.
   ```bash
   python3 --version
   ```
   If the Mac says the command is missing, or offers to install the "command line developer tools", accept.
   Otherwise install Python from python.org (Downloads → macOS) and open a new Terminal window.

2. **Download the project.** This creates a folder `gesture-cine-control` in your home folder.
   ```bash
   cd ~ && git clone https://github.com/AItalRa/gesture-cine-control.git
   ```

3. **Create a private Python environment and install the two libraries.** `pyserial` talks to serial ports;
   `numpy` is used by other parts of the project that the bridge imports.
   ```bash
   python3 -m venv ~/gcc-venv
   ```
   ```bash
   source ~/gcc-venv/bin/activate
   ```
   ```bash
   pip install pyserial numpy
   ```
   Every time you open a new Terminal window, run `source ~/gcc-venv/bin/activate` again.

4. **Try it without any hardware.** The project contains a simulator of your flight controller.
   ```bash
   cd ~/gesture-cine-control/src && python3 -m msp_bridge.bench --sim --checklist
   ```
   After about 10 seconds the last lines must say `OVERALL: WARN`. The WARN is expected: the simulator behaves
   like 2025.12, which holds values forever. With `--sim-firmware 2026.6` it says `OVERALL: PASS`.

---

## 4. Configure the flight controller

### 4.1 Pick the MSP OVERRIDE switch and a free mode slot

Any free two-position switch works. It does not have to be a particular one, and nothing in the bridge is
tied to it: at start the bridge reads which channel carries MSP OVERRIDE from the flight controller's mode
settings. It only must **not** be the ARM switch, and should not be used by another mode.

1. In the Betaflight App, open the **Receiver** tab.
2. Flip the switch you want and watch which **AUX** bar jumps. Write down its number: AUX*n*.
3. Open the **CLI** tab and type `aux`. Every line is one mode slot:
   `aux <slot> <mode> <AUX number − 1> <from µs> <to µs> 0 0`. A line ending in `0 0 900 900 0 0` is a
   free slot. Take the first one and write down its slot number.
   Also check that no used line has your AUX number: your ARM is `aux 0 0 3 …`, which means AUX4.

Example for the author's Master 3X with the 2025.12.1 backup: slots 0 to 7 are used, so slot 8 is free.
ARM is AUX4, and AUX1, AUX2, AUX3 and AUX5 carry other modes. If the free switch is AUX6, the line is
`aux 8 50 5 1800 2100 0 0`: slot 8, mode 50 (MSP OVERRIDE), AUX6 written as 5.

### 4.2 CLI commands

In the **CLI** tab, first look at what is set now:

```
get msp_override_channels_mask
get msp_override_failsafe
get failsafe_procedure
get ap_hover_throttle
aux
```

Your 2025.12.1 backups show `msp_override_channels_mask = 0`, `msp_override_failsafe = OFF` and
`failsafe_procedure = GPS-RESCUE`. `ap_hover_throttle` is not listed in them, so it has the default 1275.

Now type these lines. They were checked for 2025.12.1 and 2026.6.2. Put your own slot and AUX number into
the `aux` line:

```
set msp_override_channels_mask = 15
set msp_override_failsafe = OFF
set failsafe_procedure = DROP
aux <free slot> 50 <AUX number − 1> 1800 2100 0 0
save
```

What they do:

- **`msp_override_channels_mask = 15`** lets the computer control **channels 1 to 4 only**: roll, pitch,
  throttle, yaw. 15 is binary 1111. All AUX channels, including ARM, stay with the transmitter. The project's
  profile uses the same 15, so the bridge needs no `--mask`.
- **`msp_override_failsafe = OFF`** keeps the normal failsafe when the radio link is lost, even while
  MSP OVERRIDE is on. This is already the default; the line only makes sure.
- **`failsafe_procedure = DROP`** is your decision of 07.11.2026. The drone flies close to the person, so it
  should not fly off on GPS Rescue. On radio-link loss the motors stop. DROP is also Betaflight's default,
  and its Failsafe guide calls Landing Mode hazardous. This setting does not affect the desk test.
- **The `aux` line** switches mode 50, MSP OVERRIDE, on your AUX between 1800 and 2100 µs. That is the
  "switch up" position on most radios. If your switch sends lower values, look at its bar in the Receiver tab
  and use a range around that value.
- **`save`** writes everything and reboots the flight controller. The Configurator reconnects.

After the reboot, open the CLI again and read the values back:

```
get msp_override_channels_mask
aux
```

The mask must say 15. On save, Betaflight removes the switch's own channel from the mask and removes the
MSP OVERRIDE mode completely if the mask becomes 0. That is why you read it back.

Check in the **Modes** tab that "MSP OVERRIDE" now lights up when you flip your switch.

### 4.3 Hover throttle: what the bridge sends when commands stop

If the gesture recognizer or the planner stops giving commands, the bridge keeps sending a neutral frame:
sticks centred and **throttle equal to your hover-throttle setting**. This is your decision of 07.11.2026.
The bridge reads the value from the flight controller at every start, so you set it in one place only.

- **The setting is `ap_hover_throttle`,** in µs. Altitude hold, position hold and GPS Rescue use it too.
  The default is 1275. Allowed range: 1100–1700 on 2025.12, 0–1700 on 2026.6.
- **To change it,** type `set ap_hover_throttle = <value>`, then `save`. The right value is the throttle at
  which your drone hovers. For the desk test it does not matter, because the propellers are off.
- **Do not confuse it with `thr_hover`.** That is a point of the throttle curve, in percent. The bridge sends
  a stick value, and Betaflight passes stick throttle through that curve (`thr_mid`, `thr_hover`). With the
  default curve (50/50, no expo) stick and output are equal. With another curve, the neutral frame gives a
  slightly different throttle than `ap_hover_throttle`.
- **If the flight controller cannot report it,** the checklist stops before sending anything. This happens
  with a build without GPS Rescue, where `MSP_GPS_RESCUE` is missing. Then give the value by hand:
  `--failsafe-throttle 1275`.

---

## 5. Quick check over USB (Configurator closed)

This step checks the bridge with the least wiring: the Mac talks MSP to the flight controller over its own
USB port.

1. In the Betaflight App, click **Disconnect** and **close the app**. Only one program can use the USB port
   at a time.
2. Turn the transmitter on. Keep ARM disarmed and the MSP OVERRIDE switch **OFF**.
3. Find the port name. Run this with the flight controller unplugged, then plugged in, and look for the new line:
   ```bash
   ls /dev/cu.*
   ```
   The flight controller usually appears as `/dev/cu.usbmodem…` followed by digits and letters.
   ⚠ not verified on your Mac. `python3 -m serial.tools.list_ports -v` shows the same list with descriptions.
4. Run the checklist. Replace the port name with yours:
   ```bash
   cd ~/gesture-cine-control/src && python3 -m msp_bridge.bench --port /dev/cu.usbmodemXXXX --checklist --report ~/desk_report_usb.md
   ```
5. When the program prints `>>> ACTION: flip the MSP OVERRIDE switch ON` or `OFF`, flip the switch.
   Do not touch the sticks. It waits up to 30 seconds each time; `--wait 60` gives you more time.

What it does and what you should see on 2025.12.1 is described in section 7.

---

## 6. Main test: USB-UART adapter on UART4 or UART6 (as on the drone)

On the drone, the onboard computer is soldered to a free UART and the flight controller's USB stays free for
the Configurator. Here the Mac with a USB-UART adapter plays the onboard computer.

### 6.1 First free an MSP slot

**Betaflight allows at most 3 ports with MSP.** Source: `MAX_MSP_PORT_COUNT 3` in `msp/msp_serial.h`, the
same in 2025.12.1 and 2026.6.2. Your board already uses all three:

| Port | Function now | Why |
|---|---|---|
| USB | MSP | Configurator. Betaflight requires MSP on USB. |
| UART1 | MSP | Factory default of this board (`MSP_UART = USART1`). Wired inside the board to the Bluetooth module of the SpeedyBee app (ArduPilot wiki, ⚠ not checked on the board). |
| UART3 | MSP + VTX (DJI) | The DJI O4 OSD needs MSP on this port. |

**If you add MSP on a fourth port, the flight controller resets ALL port settings to factory defaults on save.**
Your receiver on UART2, the DJI unit on UART3 and the GPS on UART5 would stop working. Source: `isSerialConfigValid()` in `io/serial.c`
fails with more than 3 MSP ports, and `validateAndFixConfig()` in `config/config.c` then runs
`PG_RESET(serialConfig)`. Betaflight's Serial guide says the same. The Ports tab of Betaflight App 2025.12.2 does **not** stop you; it only
shows the note "not all combinations are valid".

Two ways out. Choose one:

- **A (recommended, no firmware change):** turn MSP off on UART1. You lose the Bluetooth connection to the
  SpeedyBee phone app. USB and DJI are not affected.
- **B:** build firmware with more MSP ports. Since 2025.12, in the Firmware Flasher's build options add the
  custom define `MAX_MSP_PORT_COUNT=4` (at most 6). Source: Betaflight's Serial guide. ⚠ not tried.

### 6.2 Wiring

**On the author's Master 3X build the UART pads are there** (the author confirmed this on 07.11.2026).
On another board, check the manual or the silkscreen before you solder. The board config (`config.h` of
SPEEDYBEEF405AIO) gives the pins: UART4 = PC10 (TX) / PC11 (RX), UART6 = PC6 (TX) / PC7 (RX). The small pinout
picture in the ArduPilot wiki shows pads labelled R4, T5, R5 and T6 along the edges.

Pick UART4 if it has both pads (T4 and R4), otherwise UART6 (T6 and R6). The receiver of the author's board is
on UART2, so UART6 is free (your backup sets it to 0).

```
   USB-UART adapter                      SpeedyBee F405 AIO
  ┌────────────────┐                   ┌──────────────────────┐
  │ TXD ───────────┼───────────────────┼──► R4  (UART4 RX)    │
  │ RXD ◄──────────┼───────────────────┼─── T4  (UART4 TX)    │
  │ GND ───────────┼───────────────────┼──── G  (any ground)  │
  │ VCC / 3V3 / 5V │  NOT CONNECTED    │                      │
  │ jumper → 3.3 V │                   │ USB-C ─► Mac (Configurator)
  └──────┬─────────┘                   └──────────────────────┘
         └─ USB ─► Mac (the bridge)
```

- **TX goes to RX, RX goes to TX.** The two data wires cross.
- **GND must be connected.** Without a common ground the signal has no reference.
- **Do not connect the adapter's VCC, 3V3 or 5V pin to the flight controller.** The flight controller is
  powered by its own USB cable. Two power sources fighting each other can damage the board.
- **Use 3.3 V logic.** STM32F405 UART pins work at 3.3 V. If the adapter has a voltage jumper, set it to 3.3 V.
  Whether these pins tolerate 5 V was not checked, so do not rely on it. The onboard computers the project
  considers, such as the Radxa ZERO 3W, also use 3.3 V.

### 6.3 Set the ports (Ports tab)

1. Connect the Betaflight App over USB and open the **Ports** tab.
2. Row **UART1**: switch **Configuration/MSP** OFF. This applies to option A only. The tab warns "Do NOT
   disable MSP on the first serial port". On this board the first port is USB, whose MSP switch cannot be
   turned off; the firmware itself only requires MSP on USB (`isSerialConfigValid()`).
3. Row **UART4**, or **UART6**: switch **Configuration/MSP** ON and set the speed to **115200**.
4. Click **Save and Reboot**.

The same in the CLI (2025.12.1 and 2026.6.2 accept the port name; the old number form `serial 3 …` also works):

```
serial UART1 0 115200 57600 0 115200
serial UART4 1 115200 57600 0 115200
save
```

Use `UART6` instead of `UART4` if you wired UART6. Then check with `serial` in the CLI. These lines must be
there, and the receiver and DJI lines must be unchanged:

```
serial UART2 64 115200 57600 0 115200
serial UART3 131073 115200 57600 0 115200
serial UART4 1 115200 57600 0 115200
```

If `UART2 64` is gone, the port setup was reset: restore your backup (section 1.2) and check the MSP count.

### 6.4 Run the main test with the Configurator open

1. Keep the Betaflight App connected over USB and open the **Receiver** tab.
2. Plug the USB-UART adapter into the Mac and find its name with `ls /dev/cu.*`, before and after plugging.
   Typical names: `/dev/cu.usbserial-…` (FTDI, CP210x) or `/dev/cu.wchusbserial…` (CH340).
   ⚠ not verified on your Mac.
3. Transmitter on, ARM disarmed, MSP OVERRIDE **OFF**. Run:
   ```bash
   cd ~/gesture-cine-control/src && python3 -m msp_bridge.bench --port /dev/cu.usbserial-XXXX --checklist --report ~/desk_report_uart.md
   ```
4. Flip the switch when asked, and watch the **Receiver** tab at the same time:
   - **MSP OVERRIDE OFF:** the bars show your sticks.
   - **MSP OVERRIDE ON:** Roll jumps to 1600, Pitch to 1400, Throttle to 1150 and Yaw to 1550, whatever your
     sticks do. The AUX bars still follow your switches.
   - **The program stops sending, switch still ON:** on 2025.12 the four bars stay frozen at those values.
     On 2026.6 they jump back to your sticks after about 0.3 s.
   - **MSP OVERRIDE OFF again:** the bars follow your sticks at once.

The Betaflight App disables arming while it is connected. The checklist therefore shows "arming disabled by:
MSP"; that is expected.

---

## 7. What the checklist checks

| # | Step | What you do | Expected on 2025.12.1 | Expected on 2026.6.2 |
|---|---|---|---|---|
| 1 | Link | nothing | BTFL 2025.12.1, API 1.47, SPEEDYBEEF405AIO | BTFL 2026.6.2, API 1.48 |
| 2 | Firmware | nothing | **WARN**: values held forever when frames stop | PASS |
| 3 | Configuration | nothing | ARM on AUX4, MSP OVERRIDE on your switch, map AETR1234, 885/2115, ports with MSP, receiver port present, hover throttle read (1275 by default) | same |
| 4 | Telemetry | tilt the board by hand: the angles must follow | replies to every request, 0 timeouts; battery "none" on USB power | same |
| 5 | Override OFF | switch OFF | the masked channels show the transmitter | same |
| 6 | Override ON | switch ON | channels 1–4 show the bridge's values; the measured mask equals 15 | same |
| 7 | Release | switch OFF | back to the transmitter at once | same |
| 8 | Dead sender | switch ON; the program stops sending | **WARN "HELD"**: values still applied after 2 s | **PASS "RETURNED"** after about 300–450 ms |
| 9 | Short frame | switch ON, then OFF | channels 2–4 at 885 µs | channels stay with the transmitter |
| 10 | ARM | nothing | PASS: the bridge refuses the ARM channel; the flight controller ignored MSP on it; never armed | same |

How step 6 works. Betaflight does not report `msp_override_channels_mask` over MSP, so the program measures it.
It sends values that differ from your sticks on all 8 channels. The roll, pitch, throttle and yaw values are
listed above; on the AUX channels it sends a marker, normally 1275 µs, that lies outside every mode range. It
then checks which channels the flight controller actually takes from MSP. If you see "MISMATCH", the
CLI mask and the bridge's mask differ. The bridge's mask is 15 from the profile, or what you gave with `--mask`.
Fix that first.

How step 10 works. The program never sends a value that could arm. On the ARM channel it sends only the marker
and checks that the flight controller ignored it.

`OVERALL: WARN` on 2025.12.1 is the correct result: it only says that 2025.12 holds values forever.
`FAIL` anywhere means: stop, read the line above it, and fix that before going on.

### 7.1 Two checks to do by hand

- **Radio link lost while MSP OVERRIDE is on.** Run the plain stream mode:
  `python3 -m msp_bridge.bench --port … --stream 30`. Flip MSP OVERRIDE on, then switch off the
  transmitter's RF module, or the transmitter itself. In the Receiver tab, within about half a second, all
  channels, including the four from the bridge, must go to the failsafe values: sticks centred, throttle low.
  Betaflight holds the last good values for 300 ms after the last good packet and then applies the Stage 1
  values. This follows from `rx/rx.c`, `detectAndApplySignalLossBehaviour()`, with
  `msp_override_failsafe = OFF`. ⚠ not observed on hardware yet. Betaflight's Failsafe guide recommends
  disabling the RF module as the cleanest way to emulate a link loss. If nothing changes, your receiver may be
  set to keep sending values on link loss. Then Betaflight never sees the loss: fix the receiver's failsafe
  setting first, as the Failsafe guide describes.
- **The Motors tab while the bridge runs.** Not needed for the test. If you use it, read section 8 first.

---

## 8. Configurator and the bridge at the same time: what to know

These points were read in the Betaflight 2025.12.1 and 2026.6.2 source code and in Betaflight App 2025.12.2.

1. **USB and the UART are independent MSP ports.** Each port has its own parser. Betaflight processes them one
   after another in the same task, so both work at the same time.
2. **Nobody has priority for MSP override.** There is one buffer for MSP stick values (`mspFrame[]` in
   `rx/msp.c`). Any `MSP_SET_RAW_RC` from any MSP port overwrites it, so the last sender wins. The Configurator's
   normal tabs do not send `MSP_SET_RAW_RC`. Only the stick window of the Receiver tab does, and that button
   appears only with `feature RX_MSP`, which you do not use. ⚠ Whether the Bluetooth module on UART1 or the DJI
   unit on UART3 ever send `MSP_SET_RAW_RC` was not checked.
3. **Connecting the Configurator disables arming.** On connect it sends `MSP_SET_ARMING_DISABLED`.
   Betaflight counts this per port and allows arming again only when every port has lifted it.
4. **The Motors tab switch "I understand the risks… enable motor control and arming" turns arming back ON**
   and disables runaway-takeoff protection. Motor sliders send `MSP_SET_MOTOR`, which drives the motors directly
   while disarmed, independent of MSP override. With the switch on, the transmitter can arm the drone even
   though the Configurator is connected. Use the Motors tab only with propellers off.
5. **The CLI tab:** while the CLI is open, Betaflight blocks arming (`CLI` flag), and the bridge on the UART keeps
   working. `save`, `exit` and `defaults` reboot the flight controller: the bridge loses the link for a few
   seconds, and the checklist stops with a link error. After a reboot on 2025.12, the stick buffer is empty.
   If MSP OVERRIDE is on before the bridge sends again, channels 1–4, throttle included, sit at 885 µs.
   **Turn MSP OVERRIDE off before typing `save`.** Long outputs such as `diff all` may briefly delay MSP on the
   other ports, because the CLI writes and waits. ⚠ not measured.
6. **One MSP port handles at most 100 commands per second.** Betaflight processes one MSP command per port each
   time its SERIAL task runs, and that task runs at 100 Hz by default (`serial_update_rate_hz`, 100–2000).
   The bridge now plans 94 commands/s in normal mode and 92 during the checklist: 50 stick frames plus
   telemetry. The checklist prints the planned load. Raising `serial_update_rate_hz` would add margin.
   ⚠ not tried.
7. **Stray characters on the bridge's line.** While disarmed, a lone `R` outside a frame followed by 100 ms of
   silence reboots the flight controller into the bootloader, and a lone `#` opens the CLI on that port. The
   bridge only sends complete `$`-frames, so this cannot come from the bridge. Electrical noise while plugging
   the wires in could cause it, though. If the board suddenly appears as a DFU/bootloader device or stops
   answering, unplug and replug the USB.
8. **The onboard computer is invisible to the Configurator.** On the drone you update and set up the computer
   over its own Wi-Fi or USB with the project's app, not through the flight controller.

---

## 9. After the test: what to send back

The `--report` file, for example `~/desk_report_uart.md`, is safe to publish. It contains no processor ID
(`MSP_UID` is never requested), no board signature, no craft or pilot name, no date or time, and no port serial
number: `/dev/cu.usbmodem3462…` is written as `/dev/cu.usbmodem…`.

Please add the report to issue #1 together with the output of these two CLI commands:

```
get msp_override_channels_mask
serial
```

**Do not publish** `diff all` or `dump`: they contain `mcu_id`.

## 10. Putting the board back

- To return to exactly the state before the test, restore `backup_before_desk_test.txt` (section 1.2).
  The MSP OVERRIDE mode, mask 15, `failsafe_procedure = DROP` and the UART changes disappear.
- To keep the setup for the drone, leave it. Before the first flight with the onboard computer: update to
  2026.6.2, configure again, run this checklist again, and get `OVERALL: PASS`.

---

## Sources

Betaflight firmware, source code at the release tags:

- 3 MSP ports: [`msp/msp_serial.h` @2025.12.1](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/msp/msp_serial.h), [@2026.6.2](https://github.com/betaflight/betaflight/blob/2026.6.2/src/main/msp/msp_serial.h)
- Ports reset when invalid: [`io/serial.c` `isSerialConfigValid()`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/io/serial.c), [`config/config.c` `validateAndFixConfig()`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/config/config.c). The latter also clears the switch channel from the mask and removes MSP OVERRIDE when the mask is 0.
- One command per port per run, the `R` and `#` handling, CLI per port: [`msp/msp_serial.c` `mspSerialProcess()`, `mspProcessPendingRequest()`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/msp/msp_serial.c); SERIAL task at 100 Hz: [`fc/tasks.c`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/fc/tasks.c)
- MSP stick buffer, hold vs 300 ms: [`rx/msp.c` @2025.12.1](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/rx/msp.c), [`rx/msp.c` @2026.6.2](https://github.com/betaflight/betaflight/blob/2026.6.2/src/main/rx/msp.c), [`rx/msp_override.c` @2026.6.2](https://github.com/betaflight/betaflight/blob/2026.6.2/src/main/rx/msp_override.c)
- Failsafe applies to all channels on link loss: [`rx/rx.c` `detectAndApplySignalLossBehaviour()`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/rx/rx.c)
- `MSP_SET_RAW_RC`, `MSP_SET_MOTOR`, `MSP_SET_ARMING_DISABLED` (per port): [`msp/msp.c`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/msp/msp.c)
- `serial` (name or legacy number), `aux`, `save`, `diff`, CLI arming block: [`cli/cli.c` @2025.12.1](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/cli/cli.c), [@2026.6.2](https://github.com/betaflight/betaflight/blob/2026.6.2/src/main/cli/cli.c); setting names and values (`msp_override_channels_mask`, `msp_override_failsafe`, `failsafe_procedure` = AUTO-LAND/DROP/GPS-RESCUE, `serial_update_rate_hz`): [`cli/settings.c`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/cli/settings.c)
- Hover throttle: `ap_hover_throttle` (1100–1700 on 2025.12.1, 0–1700 on 2026.6.2) in `cli/settings.c`; default 1275 in [`pg/autopilot_multirotor.c` @2025.12.1](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/pg/autopilot_multirotor.c); read over MSP as the 7th u16 of `MSP_GPS_RESCUE` (135) in [`msp/msp.c`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/msp/msp.c), same layout in 2026.6.2; the throttle curve `thr_mid`/`thr_hover` in [`fc/rc.c`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/fc/rc.c)
- MSP OVERRIDE is in every build (`USE_RX_MSP_OVERRIDE`): [`target/common_pre.h`](https://github.com/betaflight/betaflight/blob/2025.12.1/src/main/target/common_pre.h)
- Board pins and `MSP_UART = USART1`: [betaflight/config `SPEEDYBEEF405AIO/config.h` @2025.12-config](https://github.com/betaflight/config/blob/2025.12-config/configs/SPEEDYBEEF405AIO/config.h)

Betaflight documentation, repository betaflight/betaflight.com, `master`:

- [MSP-Companion-Computer-Control.md](https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/MSP-Companion-Computer-Control.md): mask 15, ARM never on an MSP channel, hold vs 300 ms, the props-off checklist
- [Serial.md](https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Serial.md): 3 MSP ports, `MAX_MSP_PORT_COUNT` custom define, reset when invalid, 2026.12 changes
- [Cli.md](https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Cli.md): `diff all` backup, never paste across versions
- [Failsafe.md](https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Failsafe.md): stages, DROP, testing by disabling the RF module
- [Safety.md](https://github.com/betaflight/betaflight.com/blob/master/docs/wiki/guides/current/Safety.md): props off

Betaflight App (Configurator), tag 2025.12.2: [`src/js/serial_backend.js`](https://github.com/betaflight/betaflight-configurator/blob/2025.12.2/src/js/serial_backend.js) (arming disabled on connect), [`src/js/tabs/motors.js`](https://github.com/betaflight/betaflight-configurator/blob/2025.12.2/src/js/tabs/motors.js) (motor test enables arming), [`src/js/tabs/receiver.js`](https://github.com/betaflight/betaflight-configurator/blob/2025.12.2/src/js/tabs/receiver.js) (MSP sticks only with RX_MSP), [`src/components/tabs/PortsTab.vue`](https://github.com/betaflight/betaflight-configurator/blob/2025.12.2/src/components/tabs/PortsTab.vue) (no MSP port limit enforced), [`locales/en/messages.json`](https://github.com/betaflight/betaflight-configurator/blob/2025.12.2/locales/en/messages.json) (button names).

Third party: [ArduPilot wiki, SpeedyBee F405 AIO](https://github.com/ArduPilot/ardupilot_wiki/blob/master/common/source/docs/common-speedybeef405aio.rst) (UART1 tied to the BT module, pinout picture).

Your own data: `betaflight-dumps/` (2025.12.1 backups: ports, aux slots, failsafe settings).

## Not verified

- Everything on the real board: this guide and the checklist have run only against the project's flight
  controller simulator. That includes a run through pyserial over a pseudo-terminal.
- Which UART pads exist on other boards (on the Master 3X build the author confirmed them); whether UART1
  really goes to the Bluetooth module.
- Your real hover throttle: `ap_hover_throttle` is still the default 1275 in the 2025.12.1 backups.
- Port names on your Mac; the macOS driver for your USB-UART adapter.
- Whether the BT module or the DJI unit send `MSP_SET_RAW_RC`.
- How long CLI output delays MSP on other ports; the effect of raising `serial_update_rate_hz`.
- The `MAX_MSP_PORT_COUNT=4` custom build.
