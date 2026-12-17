# Neo mode: controller-free flight (path B), design and limits

Status: **design + tested logic only (07.11.2026). Nothing flown, nothing measured.**
Author's decision (07.11.2026): the FPV whoop should behave like the DJI Neo, taking off and flying by
gesture without a remote controller; the DJI FPV Remote Controller 3 (RC3) is an optional takeover.
Author's limits: **2 m** from the person, **minimal speed**.

## 1. What Betaflight allows, and what it warns about

Source: Betaflight wiki, *MSP Companion Computer Control* (read 07.11.2026).

| | `feature RX_MSP` (this mode) | MSP override (paths A/B so far) |
|---|---|---|
| Receiver needed | no | yes |
| Who arms | the onboard computer | the pilot (physical switch) |
| Onboard computer dies | Betaflight failsafe (RX loss) | 2025.12: last values held forever; 2026.6+: back to the receiver after 300 ms |
| Pilot takes over | not by itself (we add it in software, section 3) | instantly, by switch |
| Betaflight's stated use | "bench use only", "not for flight" | autonomous flight |

So the firmware makes this possible (the companion "owns everything, including arming"), but its authors do not
intend it for flight. **Flying it is the project's own risk.** Everything below exists to make that risk small:
one small module (`src/onboard/neo_mode.py`), off by default, with tests for every stop path.

## 2. Altitude and position hold without GPS

- Betaflight 2025.12 (4.6) Altitude/Position Hold needs GPS (Betaflight wiki *Position Hold 4.6*: "A GPS is essential").
- Betaflight 2026.6 release notes list "Upixel UP-T1-001-Plus support and optical flow position hold" (#14922) and an
  AUTOPILOT mode (#15030). **Indoors this is the only firmware-side hold we know of.** Not verified: the sensor's
  weight and wiring on our frame, hold quality at 1–2 m, and whether `MSP_ALTITUDE` reports the rangefinder height.
- Neo mode therefore needs **Betaflight 2026.6+** (also for the MSP API 1.48 freshness rules) and a downward
  rangefinder / optical-flow sensor. Without a fresh altitude estimate the sequencer refuses to take off.

## 3. Signal path

```
RC3 (optional) -> Goggles 3 -> O4 Air Unit Pro --SBUS (yellow wire, inverted)--> onboard computer UART (via inverter)
camera -> onboard computer (recognition) -> NeoSequencer -> MSP_SET_RAW_RC (all channels incl. ARM) -> FC UART (MSP)
FC telemetry (MSP_STATUS armed flag, MSP_ALTITUDE, battery) -> onboard computer
```
The FC's receiver is the onboard computer (`feature RX_MSP`). The O4 SBUS wire goes to the onboard computer, not to
the FC, so that the pilot can take over: when RC3 is linked (SBUS frames fresh, no failsafe flag) and its override
switch is on, every channel, ARM included, is the pilot's (`PILOT` state). RC3 gives 7 channels, 4 sticks + 3 AUX
(third-party review; check in the Receiver tab), so the override switch is one of the three AUX.
Hardware note: SBUS is an inverted 100000-baud 8E2 line (200000 with DJI "SBUS Baud Fast"); the Radxa UART most
likely needs a one-transistor inverter. Not verified.

## 4. The sequence (`NeoSequencer`)

1. **SAFE** — disarmed, throttle minimum. Never leaves SAFE on a timer or on power-up (tested: 2 minutes of healthy
   idle never arms).
2. **COMMAND_READY** (left fist above the shoulder, 3 s) → **ARM_REQUEST**; then **TAKEOFF** within 5 s
   (gesture or phone app) confirms. Otherwise back to SAFE. Proposed TAKEOFF gesture: **ROCKET while the craft is
   on the ground** (arm up = "go up"); the recogniser→sequencer mapping is part of the integration step and needs
   the author's confirmation.
3. **Preflight** must pass: Neo mode enabled; Betaflight API ≥ 1.48; telemetry ≤ 0.5 s old; altitude estimate
   ≤ 0.3 s old; cell ≥ 3.70 V; a person in view at **≥ 2.0 m**; pilot override switch off.
4. **COUNTDOWN** 3 s (signal it with LEDs/beeper). Preflight is re-checked every step: a person stepping inside 2 m,
   a LAND gesture or any failing check aborts to SAFE.
5. **ARMING** — ARM high, throttle minimum; the FC must report ARMED within 1.5 s, else SAFE. 1 s spin-up.
6. **TAKEOFF** — climb at **0.3 m/s** to **1.2 m** on the altitude estimate; ALTHOLD switched on above 0.5 m;
   8 s timeout → LANDING.
7. **FLYING** — height held at 1.2 m (ceiling 1.8 m), gesture manoeuvres with roll/pitch/yaw capped at 15 % of half
   stick travel; the flight envelope (2 m, minimal speed) applies on top.
8. **LANDING** — descend at **0.3 m/s**; on the ground (≤ 0.08 m) → **LANDED** → disarm after 1 s → SAFE.

## 5. Ways to stop (independent of each other)

| Trigger | Result |
|---|---|
| LAND gesture, app LAND | LANDING (controlled) |
| Emergency "sit down" gesture (GESTURES_SPEC p. 10) | LANDING (mapped to LAND by the recogniser) |
| App KILL | motors off immediately (ARM low), from any state |
| Person not seen for 5 s | LANDING |
| Cell < 3.50 V | LANDING |
| FC telemetry stale > 0.5 s | LANDING |
| Altitude estimate lost | LANDING open-loop at descent throttle for 10 s, then disarm |
| Above ceiling + 0.3 m | LANDING |
| FC reports disarmed | SAFE |
| Onboard process dies / hangs | MSP frames stop → Betaflight RX-loss failsafe (`failsafe_procedure`) |
| RC3 linked + override switch on | PILOT: pilot has every channel |
| RC3 link lost while in PILOT and armed | LANDING |

`failsafe_procedure` for the last-but-two row is still to be chosen on the bench: DROP from ≤ 1.8 m inside ducts,
or Betaflight's landing procedure (with 2026.6 altitude hold). Measure before deciding.

## 6. Betaflight setup sketch (to verify on the bench, props off)

```
feature RX_MSP
# Modes tab: ARM on AUX1, ANGLE on AUX2, ALTHOLD (+POSHOLD) on AUX3 — matching NeoConfig arm_ch/angle_ch/hold_ch
# Ports: one UART with MSP for the onboard computer (no Serial RX — the O4 SBUS wire goes to the onboard computer)
save
```
Then follow the guide's props-off checks: MSP_RC readback of a distinct pattern; kill the onboard process and
confirm RX-loss failsafe; confirm arming only through the sequence.

## 7. Not verified (needs hardware)

Hover throttle and `throttle_per_mps` (placeholders 1500 µs / 150 µs per m/s); altitude estimate source and lag;
ALTHOLD behaviour when engaged at 0.5 m; optical-flow hold indoors; SBUS inversion on the Radxa; RC3 channel order and
the override switch channel; recognition range for COMMAND_READY/TAKEOFF at 2 m+; failsafe choice; local rules for
flying without a remote pilot (not researched).

## 8. Code and tests

`src/onboard/neo_mode.py` (`NeoConfig.enabled = False` by default), `src/onboard/sbus.py`,
`src/tests/test_neo_mode.py` (29 tests: never arms by itself, preflight refusals, full flight in a toy model,
every stop path, pilot override, SBUS layout and resync). **Not yet wired into `OnboardService`** — next step,
together with an `MSP_ALTITUDE` reader and the onboard config switch.

## Sources

- Betaflight wiki: MSP Companion Computer Control — https://betaflight.com/docs/wiki/guides/current/MSP-Companion-Computer-Control
- Betaflight wiki: Position Hold 4.6 — https://betaflight.com/docs/wiki/guides/current/Position-Hold-v4-6
- Betaflight wiki: Failsafe — https://betaflight.com/docs/wiki/guides/current/Failsafe
- Betaflight releases (2026.6 notes: optical-flow position hold #14922, AUTOPILOT #15030) — https://github.com/betaflight/betaflight/releases
- RC3 + O4 SBUS setup — https://oscarliang.com/setup-dji-rc3-o4-betaflight/
- RC3 channel count (third-party review) — https://blog.uavmodel.com/dji-fpv-remote-controller-3-complete-setup-and-review/
- SBUS frame layout — https://uwarg-docs.atlassian.net/wiki/x/KYBphQ
