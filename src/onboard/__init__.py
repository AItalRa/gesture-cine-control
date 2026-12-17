"""
onboard — the path B service for the onboard computer (Radxa ZERO 3W): camera → vision_engine → msp_bridge.

Contents:
  config     — one JSON config (serial port, baud, camera, modes, limits), validation, hard caps,
               atomic save, the list of keys the ground web page may change
  maneuvers  — gesture intents → bounded stick setpoints (roll/pitch/yaw only, never throttle, never ARM)
  camera     — camera sources: OpenCV V4L2/GStreamer (cv2 imported lazily) and a blank source for --sim
  recognizer — frame → MediaPipe Hands + Pose (lazily) → demo_webcam.GestureDemo → intent + person position
  watchdog   — heartbeats, a main-loop stall watchdog (kills the process so the serial port goes silent),
               systemd sd_notify without dependencies
  service    — OnboardService: the MSP loop, the vision loop, the command watchdog, the arm lock for settings
  web        — the local ground page (status, mode, limits) served over the board's Wi-Fi access point
  __main__   — python -m onboard [--config FILE] [--sim] [--print-default-config]

Safety rules (see docs/path_b_setup.md and docs/research/onboard_computer.md):
  * the service never arms and never touches the ARM channel (msp_bridge.ArmGuard); throttle is never in the
    override mask (config validation); the person with the transmitter flips MSP OVERRIDE and is always in charge;
  * camera or vision stalls → no fresh commands → neutral sticks → on Betaflight 2026.6+ (MSP API ≥ 1.48) the
    service stops sending and the flight controller returns the channels to the transmitter after 300 ms;
    on 4.5.x/2025.12.x Betaflight holds the last MSP frame forever, so `active` mode requires API ≥ 1.48 by default;
  * settings are locked while the flight controller reports ARMED (latched until a fresh DISARMED status).
Not verified on hardware: everything here runs against msp_bridge.fc_sim and fake cameras only.
"""
from onboard.config import (DEFAULT_CONFIG, ConfigError, EDITABLE_KEYS, HARD_CAPS, load_config, merge_patch,
                            save_config, validate_config)
from onboard.maneuvers import ManeuverController, Person, Setpoint

__all__ = [name for name in dir() if not name.startswith("_")]
