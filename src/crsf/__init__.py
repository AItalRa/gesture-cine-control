"""
CRSF / ExpressLRS link for path A: gesture command → RC channels → CRSF frames (pure Python, stdlib only).

  protocol.py    — codec: CRC8 0xD5 / 0xBA, 0x16 RC channels (11-bit packing, µs ↔ ticks), 0x14 link statistics,
                   0x21 flight mode, 0x32 commands, 0x3A.0x10 timing correction, a resynchronising stream parser.
  rates.py       — Betaflight ACTUAL rates and ANGLE-mode tilt, inverted (limit in degrees → stick µs).
  link.py        — the safety layer (never arm, tilt/yaw/throttle limits, watchdog, flight-mode and LQ gates).
  gesture_rc.py  — gesture commands → open-loop stick programs within simulator.motion_limits.
  test_vectors.json — reference frames from the TBS spec and Betaflight's unit tests (shared with android/).

Nothing here opens a port or touches hardware. Research and the hardware options: docs/research/phone_to_drone_link.md.
"""
