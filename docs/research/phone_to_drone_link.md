# Phone → drone command link for path A over ExpressLRS (desk study, 07.11.2026)

Path A: the DJI O4 Pro films, the DJI Goggles 3 share the live view to DJI Fly on the phone, our Android app
(`android/`) recognises the gestures. This note answers the last question: **how does a gesture command get from
the phone into the ELRS radio link to Betaflight**, with the person holding the radio always in charge.

**Status: desk study only.** Nothing here has been tried on a radio, TX module, receiver or flight controller.
"The code does X" means what the source does as written, not observed behaviour. Latency figures are
derived from constants in the code (🧮) unless a source is quoted; **no source publishes end-to-end ELRS latency in
milliseconds**. Prices are **not verified**: manufacturer sites (radiomaster.com, betafpv.com, happymodel.cn) answered
403 through the session's network proxy, so this note has no prices at all.

Markers: ✅ read in the source/doc at the commit below · 🧮 our arithmetic from those constants · ❓ not verified.

## Sources

Shallow clones read on 07.11.2026 (line numbers are for these commits):

| Repository | Branch | Commit | Link prefix |
|---|---|---|---|
| ExpressLRS/ExpressLRS (firmware) | master | caf1ccd | `ELRS` = https://github.com/ExpressLRS/ExpressLRS/blob/master/ |
| ExpressLRS/Docs (source of expresslrs.org) | master | 805830b | `DOCS` = https://github.com/ExpressLRS/Docs/blob/master/ |
| ExpressLRS/Backpack | master | acde2b6 | `BP` = https://github.com/ExpressLRS/Backpack/blob/master/ |
| EdgeTX/edgetx (firmware) | main | 8b784b6 | `ETX` = https://github.com/EdgeTX/edgetx/blob/main/ |
| EdgeTX/edgetx-user-manual | 2.12 | 3bfbb88 | `ETXM` = https://github.com/EdgeTX/edgetx-user-manual/blob/2.12/ |
| betaflight/betaflight | master / 2025.12-maintenance | dda87bf | `BF` = https://github.com/betaflight/betaflight/blob/master/ |
| tbs-fpv/tbs-crsf-spec | main | a73f7dc | `SPEC` = https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md |

A citation is `PREFIX path:line`; the URL is prefix + path + `#L<line>`.

## Summary

| Option | Pilot in charge? | Phone dies → | Rate / added delay | Extra hardware | Verdict |
|---|---|---|---|---|---|
| **(б) EdgeTX trainer input**, fed by SBUS into an AUX port | ✅ yes: a switch on the radio hands over the sticks; ARM stays on the radio | last values ≤ 1 s, then the pilot's own sticks ✅ | radio side ≈ 3 ms frame + ≤ 4 ms mixer 🧮, any rate up to ~50–100 Hz | a USB/BLE-to-UART bridge (ESP32-S3) + a cable to the radio's AUX port | **fallback** (fewest unknowns in the protocol, wired) |
| **(в) ELRS Backpack "trainer input"** → EdgeTX trainer "Master/CRSF" | ✅ yes, same EdgeTX takeover; plus "HT Enable" on a pilot switch | last values ≤ 1 s, then the pilot ✅ | head-tracker senders use ~47 Hz ✅; ESP-NOW + serial hops ❓ | ELRS ≥ 4.0 module **with a TX backpack** + an ESP32 bridge that speaks ESP-NOW | **recommended** (official feature, no wire to the radio) |
| (б) EdgeTX USB-VCP + Lua mixer script | ✅ with a mix-line switch | **holds the last value forever** unless the script times out ✅ | ≤ 20 Hz, ≈ 30–60 ms 🧮 | only a USB-C cable | quick desk test only |
| (б) EdgeTX Bluetooth trainer | ✅ | ≤ 1 s, then the pilot ✅ | master polls every 50 ms ✅ | a radio with a FrSky-type BT module | ❓ the BLE layout a phone must emulate is not documented |
| (а) phone drives an ELRS TX module directly over CRSF | ❌ **no radio in the loop** | module holds ≤ 1 s, stops RF; Betaflight failsafe after ≈ 1.5 s more ✅🧮 | lowest | TX module + half-duplex 3.3 V adapter | **rejected for flight** (bench only, props off) |
| (г) MSP_SET_RAW_RC through CRSF/ELRS MSP passthrough | ✅ via Betaflight MSP OVERRIDE switch | Betaflight returns to the radio after 300 ms (2026.6+) ✅ | ≈ 25 frames/s at 500 Hz, RC drops to ≈ R/4 while sending 🧮 | none | **rejected**: too slow and eats the RC link |

**Recommendation.** Keep the pilot's EdgeTX radio as the master and feed the phone's sticks in as a **trainer
("student") input** on a momentary switch the pilot holds ("dead man"): release → the pilot's own sticks on the
next mixer cycle. ARM and the flight-mode switch stay on radio channels the trainer never touches; throttle stays
with the pilot. Transport: **ELRS Backpack trainer input** (option в) if the radio's ELRS module has a TX backpack;
otherwise, or as the first test, **SBUS into the AUX port** (option б). Both need one small ESP32-S3 bridge between
the phone and the radio side, which this repository does not have yet (its message formats are implemented and
tested: `src/crsf/trainer.py`).

## Facts that every option shares

* **ARM on AUX1 (CH5).** ELRS: "Aux1 should be used as your Arming switch, with LOW (~1000us) as `disarmed`…
  AUX1 is the low-latency switch, sent with every packet… ExpressLRS uses AUX1 to determine if your model is armed"
  ✅ DOCS `docs/quick-start/pre-1stflight.md:14`. An RC frame of length 24 makes the TX arm by CH5; length 25 carries a
  status byte (bit 0 armed, bit 1 arm-by-CH5) ✅ ELRS `src/lib/tx-crsf/TXModuleEndpoint.cpp:121-148`; EdgeTX sends the
  25-byte form ✅ ETX `radio/src/pulses/crossfire.cpp:106-140`. AUX channels other than AUX1 have 3–4 bits by default
  ("Wide" switch mode: up to 128 positions) ✅ DOCS `docs/quick-start/pre-1stflight.md:12`. **The author's current ARM is
  AUX4 (channel 8) on SBUS** (`betaflight-dumps/`, `aux 0 0 3 1800 2100`): moving to ELRS means moving ARM to AUX1 and
  the ANGLE/HORIZON switch (now AUX1) elsewhere — a decision for the author.
* **Receiver UART.** CRSF is full duplex on the flight-controller side (SPEC "Dual-Wire Full-Duplex UART"); the
  author's receiver port UART2 is RX-only (profile `fpv_f405.json`), so an ELRS receiver needs a full UART: UART6
  (the board's stock RC-in, free in the dump) or UART4. Without the TX wire there is no telemetry, and our
  flight-mode gate (below) cannot work.
* **Betaflight reads CRSF RC frames only when byte 0 is 0xC8** ✅ BF `src/main/rx/crsf.c:416-424`, and converts
  `µs = 0.62477120195241 · ticks + 881` ✅ BF `src/main/rx/crsf.c:614-628`.
* **ANGLE mode is a precondition for gesture sticks.** In Betaflight 2025.12 the ANGLE target is
  `angle_limit · setpoint / maxRcRate`, i.e. it follows the rate curve, expo included ✅ BF 2025.12 `flight/pid.c:556-593`,
  `fc/rc.c applyActualRates`. A held roll/pitch deflection is a bounded tilt only in ANGLE; in ACRO it is a continuous
  rotation. Betaflight reports the mode in CRSF telemetry frame 0x21 ("ANGL", "ACRO", "HOR", "!FS!"…, suffix `*`/`!`
  while disarmed) ✅ BF 2025.12 `telemetry/crsf.c crsfFrameFlightMode`.
* **No source gives ELRS end-to-end latency in ms** ✅ DOCS `docs/quick-start/transmitters/lua-howto.md:152-171`
  ("higher rates… lower latency" only). Air time per packet (3.x table): 500 Hz 1507 µs per 2000 µs interval,
  250 Hz 3330/4000, F1000 389/1000 ✅ DOCS `docs/info/signal-health.md:82-100`. The dominant delay of path A is
  almost certainly the video path (Goggles 3 → DJI Fly → screen capture → MediaPipe), which is still unmeasured (#8).

## (а) Phone → USB-OTG serial → external ELRS TX module, the way a radio drives it

How the module listens:
* External modules use the bay's S.Port pin, "inverted bidirectional" ✅ DOCS `docs/quick-start/webui.md:415`; single wire,
  half duplex, the handset must go high-impedance after each frame ✅ SPEC "Single-Wire Half-Duplex UART". On ESP32 the
  module tries both polarities ✅ ELRS `src/lib/Handset/CRSFHandset.cpp:59-63, 496-508`.
* Baud rates it accepts: 400000, 115200, 5250000, 3750000, 1870000, 921600, 2250000 ✅ ELRS
  `src/lib/Handset/CRSFHandset.cpp:42`; 400 k allows ≤ 500 Hz, 115200 ≤ 250 Hz ✅ `:413-428`.
* Start bytes 0xEE or 0xC8 ✅ `CRSFHandset.cpp:222`. The module sends a timing-correction frame 0x3A/0x10 every 200 ms
  ✅ `CRSFHandset.cpp:38-39, 169-199`. A host that ignores it is still transmitted (the RF timer sends the latest
  channels), at the cost of up to one packet interval of jitter (🧮 from `src/src/tx_main.cpp:600-603`, ❓ on hardware).
* RF only starts after the module sees the handset on its handset UART (`UARTconnected()`); CRSF sent to the
  module's own USB port is parsed but does not start RF ✅ ELRS `src/src/tx_main.cpp:1103-1131, 724-741` (❓ on hardware).

When the phone stops: the module keeps sending the last channels for up to 1 s (`lastRcData` > 1 s stale guard) ✅
ELRS `src/src/tx_main.cpp:513-531`, then its UART watchdog stops RF ✅ `CRSFHandset.cpp:547-566`,
`tx_main.cpp:716-722`; Betaflight declares RX loss 150 ms later and stage-2 failsafe after `failsafe_delay` 1.5 s
(defaults) ✅ BF `src/main/rx/rx.c:136-137`, `flight/failsafe.c:89-92`. **For ≈ 2.6 s 🧮 the quad flies on stale
sticks with no human able to intervene.**

Safety: the phone *is* the radio. ELRS has no two-transmitter / buddy mode ("Any transmitter using the same binding
phrase will connect to any receiver with the same binding phrase" ✅ DOCS `docs/quick-start/firmware-options.md:36`;
Gemini is one TX on two frequencies ✅ DOCS `docs/software/gemini.md:10-18`); two TXs at once would collide ❓.
Hardware: a TX module plus a 3.3 V adapter that merges TX/RX into one half-duplex wire (and inverts) — which
off-the-shelf adapters and Android USB-serial stacks do this at 400 k–5.25 M is ❓. Prior art: the earlier study
(`companion_computer.md` §5.3) cites kaack/elrs-joystick-control, "EXPERIMENTAL (WORK IN PROGRESS)".

**Verdict:** violates the rule "the person with the radio can always take over and kill the motors". Desk/bench use
with propellers off only. Our codec still supports it (`build_rc_channels_frame`, timing-correction decoding), and
`CrsfRcController` pins CH5 at 1000 µs in every frame so it can never arm.

## (б) Phone → the pilot's EdgeTX radio (trainer, Lua, USB, Bluetooth)

The only native way for EdgeTX to take channels from outside is a **trainer input** ✅. Modes: Master/Jack (PPM),
Master/SBUS Module, Master/CPPM Module, Master/Serial (SBUS on AUX), Master/Bluetooth, Master/Multi, Master/CRSF ✅
ETX `radio/src/dataconstants.h:204-218`, ETXM `color-radios/model-settings/model-setup/trainer.md:20-31`.

Who decides, and what happens on loss (the core of the safety argument):
* Trainer input acts only while the Special Function "Trainer" is active on a switch the pilot chooses ✅
  ETX `radio/src/functions.cpp:236-247`. **Stick mode** overrides only the 4 sticks (per stick: Off / Add / Replace,
  source channel, weight) ✅ ETX `radio/src/mixer.cpp:654-675`, `datastructs_private.h:1015-1024`. **Never use "Chans"
  mode**: it bypasses all mixes and limits for every channel, ARM included ✅ ETX `radio/src/mixer.cpp:278-289`.
  Alternative from the ELRS docs: mix lines with source TR1, TR2… ✅ DOCS `docs/software/trainer-input.md` (EdgeTX
  Trainer Input); such lines turn off by themselves when the trainer is invalid ✅ ETX `radio/src/mixer.cpp:920-926`.
* `TRAINER_IN_VALID_TIMEOUT 100 // 1s` ✅ ETX `radio/src/trainer.cpp:28`: the last values are applied for up to 1 s after
  the last good frame, then stick mode stops overriding and the channel **jumps to the pilot's physical stick**
  (no ramp) ✅ `mixer.cpp:654-656`; unit test `TEST(Trainer, UnpluggedTest)` ✅ `radio/src/tests/mixer.cpp:1107-1122`.
  "Trainer lost/back" sounds ✅ `trainer.cpp:74-91`.
* A sender that **freezes but keeps sending identical frames is not detected** by the radio. The bridge must stop
  sending (or send SBUS frames with the failsafe flag, which EdgeTX ignores ✅ ETX `radio/src/sbus.cpp:105-108`) when
  the phone's frames stop or stop changing their sequence number.

Sub-variants:

1. **SBUS into AUX ("SBUS Trainer" + model trainer "Master/Serial")** — fallback. 25-byte frame, 0x0F … 0x00, flags at
   byte 23, 16 × 11 bit, value `(v − 0x3E0)·5/8`; the frame is accepted only when the UART goes idle with exactly 25
   bytes buffered, so frames need a gap ✅ ETX `radio/src/sbus.cpp:27-37, 47-59, 99-125`. Port: 100000 baud 8E2, RX;
   "SBUS Trainer" sets normal polarity, "SBUS Trn Inv." exists only on STM32H7/H7RS/H5 ✅ ETX `radio/src/serial.cpp:323-334,
   505-518`. Delay on the radio side ≈ 3 ms per frame + ≤ one 4 ms mixer period 🧮. Whether a given radio's AUX
   connector has a hardware inverter in front of the MCU, and its connector type, are ❓ (the board files only describe
   MCU pins). AUX ports: TX16S AUX1+AUX2; Boxer, Zorro, Pocket AUX1 ✅ ETX `radio/src/boards/hw_defs/*.json` (physical
   connectors ❓). SBUS over USB-VCP is blocked ("not yet supported") ✅ ETX `radio/src/gui/gui_common.cpp:602-607`.
2. **USB-VCP set to "LUA" + a Lua mixer script** — the only USB route ✅ ETX `radio/src/serial.cpp:210-221`. Scripts run
   every 50 ms → ≤ 20 Hz ✅ ETX `radio/src/tasks.cpp:54, 89-101`; no Lua API writes trainer inputs, only mixer-script
   outputs ✅; **if the phone stops, the output holds forever** unless the script implements a timeout ✅. The manual
   warns against scripts for primary controls ✅ ETXM `color-radios/model-settings/custom-scripts.md:12-22`. Good for a
   zero-hardware desk test, not for flight.
3. **Bluetooth trainer** — FrSky-style frame (0x7E framing, 8 × 12-bit channels, XOR) ✅ ETX `radio/src/bluetooth.cpp:136-283`;
   the master polls every 50 ms ✅ `:405, 446-448`. The radio is the BLE central; the GATT layout a phone would have to
   emulate is not in EdgeTX ❓; no documented phone trainer app found ❓.
4. **USB joystick** is radio → PC only (HID with no OUT endpoint) ✅ ETX `usbd_hid_joystick.c:148-150`.

## (в) ELRS Backpack and the TX module's Wi-Fi

* **Trainer input (recommended).** "The ExpressLRS TX backpack has the ability to receive channel data from external
  sources/backpacks… This channel data can be sent back to EdgeTX as trainer inputs… or can be configured to directly
  override channels" — needs ExpressLRS V4, TX Backpack 1.5.2, EdgeTX 2.11 ✅ DOCS `docs/software/trainer-input.md:8-18`.
  * The sender transmits over ESP-NOW an MSPv2 request `MSP_ELRS_BACKPACK_SET_PTR` (0x0383) with u16 little-endian CRSF
    values ✅ BP `src/module_base.cpp:62-95`, `lib/MSP/msptypes.h:58`; the TX backpack accepts it only from the MAC equal
    to the bind-phrase UID ✅ BP `src/Tx_main.cpp:118-142`, forwards it to the module ✅ `:103-107`; the module stores as
    many values as the payload holds ✅ ELRS `src/lib/Backpack/devBackpack.cpp:237-263`.
  * "HT Start Channel = EdgeTX": the module sends the values back to the radio as a 0x16 frame ✅ `devBackpack.cpp:265-293`;
    trainer mode "Master/CRSF" decodes them like SBUS ✅ ETX `radio/src/telemetry/crossfire.cpp:320-338` (offered only when
    the module reports ELRS ≥ 4.0 ✅ ETX `gui_common.cpp:1273-1283`). From here the EdgeTX takeover of (б) applies.
  * "HT Start Channel = AUXn" (direct override, no EdgeTX in the decision) can only touch channel index ≥ 4, never the
    sticks, and AUX1 would overwrite ARM ✅ `devBackpack.cpp:244`. Not useful for gestures.
  * "HT Enable" can be set to an AUX switch of the pilot ✅ ELRS `src/lib/CONFIG/config.h:36-54`, `devBackpack.cpp:309-337` — a
    second, independent gate.
  * The phone cannot send ESP-NOW (no public Android API found ❓) → an ESP32 bridge (USB-OTG or BLE to the phone) is
    needed; it must use the bind-phrase MAC. Existing head-tracker senders run at ~47 Hz ✅ BP `src/module_base.cpp:62-95`.
    ESP-NOW range advice for the backpack: "within 10m… (ideally 5m or less)" ✅ DOCS `docs/software/backpack-telemetry.md:75`.
  * Modules with a built-in backpack named in the docs: HappyModel ES24TX Pro and Slim Pro, NamimnoRC Flash, AxisFlying
    Thor, RadioMaster Zorro, BetaFPV Micro TX 1W ✅ DOCS `docs/hardware/hardware-selection.md`. Whether the internal ELRS
    module of other radios has a backpack: ❓ per model.
  * Telemetry back to the phone: "Backpack Telemetry" forwards CRSF telemetry frames to ESP-NOW peers ✅ DOCS
    `docs/software/backpack-telemetry.md:9` — this is how the phone can get 0x21 (flight mode) and 0x14 (link statistics)
    for our gates.
* **Wi-Fi UDP** of the backpack carries MAVLink only ✅ BP `lib/WIFI/devWIFI.cpp:926-937`; the web UI is configuration only ✅.
  **BLE Joystick** is module → PC only ✅ ELRS `src/lib/BLE/devBLE.cpp:24-42`. Neither can carry gesture sticks.

## (г) MSP through CRSF passthrough

* Betaflight wraps MSP in CRSF 0x7A/0x7B/0x7C, ≤ 57-byte chunks with a status byte ✅ SPEC "0x7A MSP Request",
  BF `src/main/telemetry/msp_shared.c:44-70`. `MSP_SET_RAW_RC` reaches the channels only through MSP OVERRIDE (pilot
  switch, mask), compiled in by default on master ✅ BF `src/main/target/common_pre.h:420-424`, stale > 300 ms → radio
  ✅ BF `src/main/rx/msp.c:43-50`. Leave `msp_override_failsafe` off ✅ BF `src/main/rx/rx.c:634-642`.
* ELRS carries uplink data in 5-byte stop-and-wait chunks that replace RC packets ✅ ELRS `src/src/tx_main.cpp:569-603`,
  `src/lib/StubbornSender/stubborn_sender.cpp:90-123`. At 500 Hz ≈ 625 B/s → ≈ 25 eight-channel frames/s, and RC drops to
  ≈ 125 Hz while sending 🧮. Works on paper for slow setpoints, but it is slower than putting the values in the RC
  stream and costs RC rate. The existing `msp_bridge/` stays the tool for path B (onboard computer on a UART).

## What our code does (`src/crsf/`, pure Python, tested without hardware)

* `protocol.py` — CRC8 0xD5 and the 0xBA command CRC, 0x16 packing (LSB-first 11 bit), µs ↔ ticks (spec rounding;
  1500 µs → 992, 988 µs → 173 like EdgeTX), Betaflight's decoding, 0x14 link statistics, 0x21 flight mode, 0x32
  commands, 0x3A.0x10 timing correction, a resynchronising stream parser. Test vectors: TBS spec examples and the
  captured frames of Betaflight's `rx_crsf_unittest.cc` (`src/crsf/test_vectors.json`).
* `rates.py` — the author's ACTUAL rates (7/7/9, expo 50/50/40, srate 67, angle_limit 75, deadband 3; profile
  `betaflight_rates`), inverted: a tilt in degrees or a yaw rate → stick µs.
* `link.py` — `CrsfRcController`, the same scheme as `msp_bridge.control` (its `ArmGuard`, `SlewLimiter`, `ChannelMap`):
  never arms (CH5 + the profile's ARM channel pinned at 1000 µs, checked every frame, a status byte may not carry ARMED);
  tilt ≤ `max_tilt_deg` and yaw ≤ `max_yaw_rate_dps` (default `NEO2_NEAR_PERSON`: 5.8°, 68.1 deg/s); throttle not
  controlled unless hover/window/fail-safe are given; slew limits; watchdog 0.5 s → neutral frames that keep coming;
  sticks leave neutral only while 0x21 says `ANGL` (fresh < 1 s) and uplink LQ ≥ 70 % (both gates can be switched off
  explicitly for a path without telemetry).
* `gesture_rc.py` — DRONY / ORBIT / FOLLOW as open-loop stick programs, ROCKET refused without throttle, LAND = sticks
  neutral + "the pilot lands" (no automatic landing on path A).
* `trainer.py` — the two recommended transports: SBUS frames for "SBUS Trainer", and the 0x0383 MSPv2 message for the
  backpack; both carry only the 4 sticks.

## Shopping list (prices not verified; check the author's radio first)

Needed in every variant:
1. **ELRS 2.4 GHz receiver** for the quad, firmware ≥ 4.0 (examples from the earlier study: HappyModel EP1/EP2,
   RadioMaster RP1/RP2), on a full UART (UART6 or UART4), ARM moved to AUX1.
2. **An EdgeTX ≥ 2.11 radio with an ELRS ≥ 4.0 module** — the author's radio model is not recorded in the repository
   (question below). For option (в) the module needs a **TX backpack** (e.g. the built-in ones listed above).
3. **ESP32-S3 dev board with native USB** (one board serves both transports: USB CDC or BLE to the phone, ESP-NOW to the
   backpack, or a UART at 100000 8E2 for SBUS) + USB-C OTG cable. For option (б): a 3-wire cable to the radio's AUX
   connector (connector type ❓ per radio).

Watch the phone's single USB-C port: if the Goggles 3 are connected by cable to the phone, the bridge must use BLE;
if the Goggles share over Wi-Fi, the bridge can use USB (❓ whether DJI Fly's live view works through a USB hub).

## Not verified

* Everything on hardware: trainer takeover feel, the 1 s hold, ESP-NOW/backpack latency, SBUS polarity on each radio's
  AUX connector, half-duplex adapters for option (а), Android USB-serial at 100000 8E2.
* Android ESP-NOW support (none known), the FrSky BT trainer GATT layout.
* Whether the trainer value path through EdgeTX (stick mode applies before expo; weights, trims, multiplier) keeps our
  µs exactly; with any expo or weight ≠ 100 % on the radio the tilt limit computed by `rates.py` is wrong. Check in the
  Betaflight Receiver tab before flying.
* ELRS end-to-end latency in ms (not published), prices of all parts.

## Questions for the author

1. Which radio and ELRS module do you have (model, EdgeTX and ELRS versions, internal or external module, does it have
   a backpack)? This decides between (в) and (б).
2. Moving ARM to AUX1 for ELRS (and the ANGLE/HORIZON switch off AUX1): agreed?
3. The takeover switch: a momentary "dead man" switch the pilot holds while the phone flies — or a toggle?
4. Is an extra ESP32-S3 bridge acceptable on the ground? Its firmware is the next piece of code.
