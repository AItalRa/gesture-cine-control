# Gesture Specification — the author's original source (Aital_Ra)

This is the author's verbatim text from 9 June 2026. It takes precedence over any retelling in AGENTS.md and MEMORY.md: if they disagree, this file is correct. Below the text is a breakdown of how each gesture is currently implemented in code.

## Author's text (9 June 2026, 15:17:46), unedited

*Translated from the author's original Russian text.*

> We program using gestures. A raised left hand, up, with a clenched fist, held for 3 seconds, means the drone enters command mode, that is, Command mode. Second, with the second hand, the right one, we move a horizontal, outstretched palm, flat like an airplane wing, diagonally, we sweep the hand to the side
>
> We sweep the hand toward the left hand's fist — this is different from the drony mode — and then we use the command gesture with the second hand: from the chest, vertically, palm up, above the head, we indicate the rocket mode
>
> The next command mode: we clench a fist, hold it, and with the second hand with a finger extended upward we make circular movements, horizontally, and turn on the compass mode
>
> Switching to the follow mode is done with the fist command on the left hand, and with the second, right hand we grab the wrist of the left hand

> more ideas for the project: sinecontrol, control by signals. right now the DJI neo2 is controlled by hand only in follow mode, it recognizes a fist — fixing the position after the mode of following the hand, it recognizes one palm and enters follow mode, and two palms is zoom mode, you spread your hands apart and the drone flies away, you bring them together and it flies closer. my remarks: it doesn't fly up very close, I want portrait shooting, if it falls a little behind along the direction of movement it may stop recognizing the palm (solution: a signal that can be recognized well at a long distance, for example turn sideways to it, stretch the arm forward and lower it down, you can even do it with a squat, to show with the arm that you need to sit down), but it follows the person well, it can't be caught — if you walk toward it, it will fly away, wait until it sits down or ask someone to land it on the hand, it recognizes a palm held out upward toward it as an invitation to land, my ideas: a fist as a signal to turn on scenarios, each scenario has its own gesture, after showing a fist for 3 seconds the drone enters a standby mode waiting for the recognition of a command gesture, while the video recording does not switch off, it runs continuously after the drone has taken off, right now when you switch modes on the phone it interrupts the recording after the scenarios are executed (scenarios such as follow, our main one, boomerang, drony, rocket and others (we don't particularly need the others, in the course of the process we will find the most successful combinations). (remark: when it is controlled by the hand, it follows it, it doesn't really watch the frame, it allows the hand to cover the face)

## Breakdown: the author's text vs. the code (01.11.2026)

| Gesture | What the author said | What the code does now (`vision_engine/gesture_detector.py`) | Discrepancy |
|---|---|---|---|
| COMMAND | Left hand **raised up**, fist, 3 s | Left fist for 3 s, hand position is not checked | No "hand is raised" check (it needs body pose) |
| DRONY | Right hand: **outstretched palm "flat like an airplane wing"**, horizontal, **swept diagonally to the side** toward the left fist | `_is_airplane_pose`: index and middle fingers extended, ring and pinky bent (this is a "V", not a palm); motion is not tracked, only the static position on the right-on-the-diagonal is checked | Wrong pose and no motion |
| ROCKET | Right hand **palm up**, from the chest vertically **above the head** | An open hand rose by 0.2 of the frame | No "palm up" and "above the head" checks |
| ORBIT ("compass") | Fist held + right hand with a finger extended upward, **circular movements in the horizontal plane** | After the 01.11 fix: circle by the palm center **in the image plane** | A circle in the horizontal plane is seen by a front-facing camera as a flattened ellipse (right-left + toward and away from the camera) — depth estimation is needed |
| FOLLOW | Left fist + right hand **grabs the left wrist** | Since 05.11.2026 (item 8): raised left fist + the right fist mirroring it (same level, other side) held ~1 s | The wrist grab was dropped by the author: on the real clip MediaPipe merged the two hands |
| SineControl | **One** signal for long distance: turn sideways → stretch the arm forward → lower it down (can be with a squat) = "sit down" | Three independent gestures: ROTATION and HAND_DOWN without a command, SQUAT = LAND | It should be a signal sequence for landing, not three separate gestures |
| Recording | Video is not interrupted when scenarios are switched | The FSM does not manage recording | A requirement for the camera control layer |
| Frame | Do not let the hand cover the face; portrait closer | None | A task for the composition module |

## Author's decisions (01.11.2026, answers to clarifying questions)

1. **ORBIT ("compass")** — a circle "like stirring a pot": in the **horizontal** plane, index finger pointing up, next to the raised left fist. For a front-facing drone camera this is a flattened ellipse: the palm moves right-left and at the same time toward and away from the camera. Estimate depth by the change in the visible size of the hand (and/or body pose). A circle "facing the camera" (like a clock face) is not the main variant.
2. **DRONY** — right hand: a flat open palm "flat like an airplane wing" (fingers together, palm horizontal), **moving diagonally** toward the left fist. The current two-finger "fork" without motion is a mistake.
3. **SineControl** — **one** "sit down" signal: turn sideways to the drone → stretch the arm forward → lower it down; squatting is an optional reinforcement. This is a sequence (a pose-based state machine), not three independent gestures.
4. **COMMAND** — the left fist counts only if the hand is **raised above the shoulder** (body pose is needed: wrist above shoulder), held for 3 s.

## Author's decisions (01.11.2026, second round of questions)

5. **ROCKET** — the right palm is **flat, "flat like an airplane wing", fingers together, palm facing DOWN**; the hand goes from the chest vertically up and ends above the head. The "palm facing the sky" implementation is a mistake and must be fixed.
6. **DRONY** — count **only a diagonal** sweep of the palm toward the left fist (as it is now, 15–75°). Not a horizontal one.
7. **"Sit down" signal (SineControl)** — connect it to a real landing command **with confirmation**: landing only after the signal is held, and with the option to cancel before the descent begins.

## Author's decisions (05.11.2026, after the first real clip through the bench)

*Translated from the author's Russian messages in chat.*

8. **FOLLOW** — changed. Not a grab of the left wrist: first the left fist enters command mode, then the **right fist** — "grabbing the object" — is shown **at the same level as the left fist, on the other side of the body** (the fists mirror each other) and simply held (~1 s). No motion is required. For a test: just mirror the fists at one level on both sides of the body. Reason: on the real clip MediaPipe merged the two hands into one during the wrist grab, so the old gesture could not be seen.
9. **ROCKET** — clarified. The left fist enters command mode, then the right hand **moves toward the drone and up**; therefore, depending on the viewing angle, the palm **may face the camera / the drone**, not only down. A palm turned to the sky is still not ROCKET (item 5).


## Author's decision (06.11.2026, after the second look at the first real clip)

*Translated from the author's Russian message in chat.*

10. **"Sit down" (SineControl)** — clarified. "The 'sit down' command is an emergency command for when the drone (Neo 2) stops recognizing gestures because it is far from the person it follows (such a glitch has been observed). For this a visible and distinguishable signal was devised: the person being followed turns sideways to the camera, raises the arm in front of them (the fingers stretched forward together with the hand) and squats while lowering the arm down, palm down, as recorded on the video. In other modes the Neo 2 can land on an outstretched hand, palm up — that is the signal for a normal landing."

    What follows for the code: "sit down" is a long-range emergency signal, so a visible hand must not block it; only a raised COMMAND fist pauses SineControl (the rule introduced on 05.11.2026 is confirmed). Landing on a palm held up is a built-in function of the Neo 2, not one of this project's gestures: it is not added to our set and is mentioned here only to tell the two apart (palm up and the drone close = normal landing by the Neo 2 itself; sideways, arm forward, squat with the arm going down palm down = our emergency "sit down").

## Flight limits for the gestures (07.11.2026, calculation, not flown)

This section does not change the author's text or decisions above: it records how far each gesture-triggered manoeuvre may go on the open FPV drone (a 150–200 g ducted 2.2" quad with the O4 Air Unit Pro). Derivation, sources and the full table: [`research/flight_envelope.md`](research/flight_envelope.md); the numbers live in one place in the code, `src/simulator/envelope.py`, and are checked by `src/tests/test_flight_envelope.py` in a point-mass simulator. Everything is a calculation; the latency, the braking and the masses still have to be measured.

| Manoeuvre | Indoor (room 4 × 5 m, ceiling 2.5 m assumed) | Outdoor |
|---|---|---|
| Minimum distance to the person (drone centre to body axis) | 1.1 m; closest hover (portrait) 1.6 m | 2.0 m; closest hover 3.6 m |
| Speed cap / max tilt | 1.0 m/s / 15° | 5.0 m/s / 25° |
| ORBIT ("compass") | radius 1.6 m, 0.25 m/s, height 1.0–1.8 m; only with the person near the middle of the room, otherwise refused | radius 3.6–15 m, 1.85 m/s at 3.6 m, ≤ 30°/s, height 1.5–10 m |
| ROCKET | up to 2.0 m (0.5 m/s) | up to 30 m above take-off, 3 m/s up, ≤ 1.5 m/s down |
| DRONY | up to 2.5 m from the person, 1.8 m high (usually the wall stops it first) | 10 m from the person, 6 m high, ≤ 3 m/s; limited by the range at which "sit down" is still readable (to be measured) |
| FOLLOW | 1.6 m behind, ≤ 0.5 m/s (a slow walk near the middle of the room only) | 5.6 m behind, ≤ 3 m/s |
| "Sit down" (emergency) | landing in place, 0.3 m/s near the ground | landing in place, 0.5 m/s |
| Person lost from the frame | hover after 0.25 s, land after 5 s | hover, land after 10 s |
| Low battery | below 3.70 V/cell: no ORBIT/ROCKET/DRONY; 3.50 V/cell: stop the manoeuvre and land within 20 s; 3.30 V/cell: land now | same, land within 30 s |

Every mode, including one started by a false gesture, goes through the same safety filter (walls, ceiling, minimum distance, braking with the delay), so a wrong gesture gives a wrong shot, not a collision — within the limits listed in `research/flight_envelope.md` §11 (a person faster than the design speed, a person who corners the drone in a small room, flying without Betaflight position hold).
