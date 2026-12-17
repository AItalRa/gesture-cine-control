"""
The single onboard config: one JSON file (default /etc/gesture-cine/onboard.json).

JSON, not TOML: the standard library reads and writes it on every supported Python (tomllib is read-only
and only on 3.11+). Missing keys take the defaults below; unknown keys are an error (a typo must not
silently fall back to a default). Values are checked against HARD_CAPS, which the web page cannot exceed.

Safety rules enforced here (not only in the UI):
  * throttle may not be in the override mask — the person with the transmitter always keeps throttle;
  * the ARM channel and the MSP OVERRIDE switch channel may not be in the mask (msp_bridge also checks this);
  * stick limits are fractions of half the stick travel and are capped (HARD_CAPS);
  * `active` mode is the only mode that moves sticks; `observe` sends centred sticks only.
"""
from __future__ import annotations

import copy
import json
import os
import tempfile
from typing import Any, Dict, Iterable, List, Optional, Tuple

SCHEMA_VERSION = 1
DEFAULT_CONFIG_PATH = "/etc/gesture-cine/onboard.json"

MODE_OBSERVE = "observe"      # recognise and log gestures, stream centred sticks (safe if MSP OVERRIDE is flipped)
MODE_ACTIVE = "active"        # gestures start bounded manoeuvres (roll/pitch/yaw only)
MODES = (MODE_OBSERVE, MODE_ACTIVE)

MANEUVERS = ("DRONY", "ORBIT", "FOLLOW")     # ROCKET and LAND need throttle: never commanded by path B v1

LOSS_POLICIES = ("auto", "NEUTRAL_HOLD", "STOP")

DEFAULT_CONFIG: Dict[str, Any] = {
    "schema_version": SCHEMA_VERSION,
    "mode": MODE_OBSERVE,
    "serial": {
        "port": "/dev/ttyS4",        # Radxa ZERO 3W UART4-M1: pin 18 TX, pin 16 RX (overlay rk3568-uart4-m1)
        "baud": 115200,              # must equal the Betaflight port speed (serial UART4 1 115200 …)
    },
    "camera": {
        "backend": "gstreamer",      # gstreamer (CSI on Radxa OS, as in the Radxa camera guide) | v4l2 (USB UVC)
        "device": "/dev/video0",
        "width": 640,
        "height": 480,
        "fps": 30,
        "pipeline": "",              # empty = built from device/width/height/fps (see camera.gstreamer_pipeline)
        "fourcc": "MJPG",            # v4l2 backend only
        "rotate_180": False,         # camera mounted upside down
    },
    "vision": {
        "pose_model": "lite",        # lite | full | heavy (bench.models)
        "model_dir": "/var/lib/gesture-cine/models",
        "num_hands": 2,
        "side_source": "pose",       # as in demo_webcam / bench
        "max_side": 640,             # longer side before detection, px
    },
    "msp": {
        "channel_map": "AETR1234",   # Betaflight `map`
        "mask": 11,                  # roll, pitch, yaw with AETR (= msp_override_channels_mask on the FC)
        "channel_count": 8,
        "rate_hz": 50.0,
        "rx_min_usec": 885,
        "rx_max_usec": 2115,
        "arm_aux_channel": 4,        # the author's ARM is AUX4 (channel 8)
        "override_aux_channel": 6,   # proposed MSP OVERRIDE switch: AUX6 (channel 10)
    },
    "limits": {
        "max_roll": 0.10,            # fraction of half the stick travel (0.10 → ±50 µs around 1500)
        "max_pitch": 0.10,
        "max_yaw": 0.20,
        "max_maneuver_s": 6.0,       # no manoeuvre lasts longer than this
    },
    "maneuvers": {
        "enabled": ["DRONY", "ORBIT", "FOLLOW"],
        "drony_s": 2.0,              # DRONY: fly back (pitch back) for this long
        "orbit_s": 5.0,              # ORBIT: roll sideways + yaw to keep the person centred
        "follow_s": 6.0,             # FOLLOW: yaw + pitch to keep the person centred and at the same size
        "person_lost_s": 0.7,        # FOLLOW/ORBIT stop if the person is not seen this long
        "yaw_gain": 1.5,             # yaw command per unit of horizontal offset (frame width = 1)
        "pitch_gain": 3.0,           # FOLLOW pitch per unit of relative size error
    },
    "watchdog": {
        "command_timeout_s": 0.5,    # no fresh vision command this long → neutral (RcOverride source watchdog)
        "camera_timeout_s": 1.0,     # no camera frame this long → camera lost
        "loop_stall_s": 2.0,         # the MSP loop did not run this long → the process exits (port goes silent)
        "loss_policy": "auto",       # auto: STOP on MSP API ≥ 1.48 (2026.6+), NEUTRAL_HOLD below
        "camera_retry_s": 2.0,
    },
    "safety": {
        "active_requires_api": "1.48",       # Betaflight 2026.6: channels return to the transmitter 300 ms after MSP stops
        "allow_edit_without_fc": True,       # settings editable while the FC link is down (never after ARMED was seen)
        "refuse_on_battery_warning": True,   # Betaflight battery WARNING/CRITICAL → no new manoeuvres, stop running ones
    },
    "web": {
        "enabled": True,
        "bind": "0.0.0.0",
        "port": 8080,
        "pin": "",                   # if set, changes need this PIN (install.sh generates one)
    },
    "logging": {
        "level": "INFO",
        "status_every_s": 10.0,
    },
}

# Upper bounds no config (file or web) may exceed.
HARD_CAPS: Dict[str, Tuple[float, float]] = {
    "limits.max_roll": (0.0, 0.30),
    "limits.max_pitch": (0.0, 0.30),
    "limits.max_yaw": (0.0, 0.50),
    "limits.max_maneuver_s": (0.5, 20.0),
    "maneuvers.drony_s": (0.1, 20.0),
    "maneuvers.orbit_s": (0.1, 20.0),
    "maneuvers.follow_s": (0.1, 20.0),
    "maneuvers.person_lost_s": (0.1, 3.0),
    "maneuvers.yaw_gain": (0.0, 5.0),
    "maneuvers.pitch_gain": (0.0, 10.0),
    "watchdog.command_timeout_s": (0.1, 2.0),
    "watchdog.camera_timeout_s": (0.2, 5.0),
    "watchdog.loop_stall_s": (0.5, 10.0),
    "watchdog.camera_retry_s": (0.5, 60.0),
    "msp.rate_hz": (25.0, 100.0),
    "camera.width": (64, 4096),
    "camera.height": (64, 4096),
    "camera.fps": (1, 240),
    "vision.num_hands": (1, 2),
    "vision.max_side": (0, 4096),
    "web.port": (1, 65535),
    "logging.status_every_s": (0.0, 3600.0),
}

# What the ground web page may change. Everything else (port, baud, camera, mask) only via the file + restart.
EDITABLE_KEYS: Tuple[str, ...] = (
    "mode",
    "limits.max_roll", "limits.max_pitch", "limits.max_yaw", "limits.max_maneuver_s",
    "maneuvers.enabled", "maneuvers.drony_s", "maneuvers.orbit_s", "maneuvers.follow_s",
    "maneuvers.person_lost_s", "maneuvers.yaw_gain", "maneuvers.pitch_gain",
)


class ConfigError(ValueError):
    """The config is malformed or unsafe."""


# ----------------------------------------------------------------------------- helpers
def get_path(cfg: Dict[str, Any], dotted: str) -> Any:
    node: Any = cfg
    for part in dotted.split("."):
        node = node[part]
    return node


def set_path(cfg: Dict[str, Any], dotted: str, value: Any) -> None:
    parts = dotted.split(".")
    node = cfg
    for part in parts[:-1]:
        node = node[part]
    node[parts[-1]] = value


def flatten(cfg: Dict[str, Any], prefix: str = "") -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for key, value in cfg.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            out.update(flatten(value, name + "."))
        else:
            out[name] = value
    return out


def _deep_merge(base: Dict[str, Any], over: Dict[str, Any], where: str = "") -> Dict[str, Any]:
    out = copy.deepcopy(base)
    for key, value in over.items():
        name = f"{where}{key}"
        if key not in base:
            raise ConfigError(f"unknown key {name!r}")
        if isinstance(base[key], dict):
            if not isinstance(value, dict):
                raise ConfigError(f"{name!r} must be an object")
            out[key] = _deep_merge(base[key], value, name + ".")
        else:
            out[key] = copy.deepcopy(value)
    return out


def _is_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _parse_api(text: str) -> Tuple[int, int]:
    try:
        major, minor = str(text).split(".")
        return int(major), int(minor)
    except ValueError as exc:
        raise ConfigError(f"safety.active_requires_api: expected 'MAJOR.MINOR', got {text!r}") from exc


# ----------------------------------------------------------------------------- validation
def validate_config(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Raises ConfigError on any problem; returns cfg unchanged."""
    from msp_bridge.control import ChannelMap, OverrideConfigError   # stdlib-only package
    from msp_bridge.messages import NON_AUX_CHANNEL_COUNT

    if cfg.get("schema_version") != SCHEMA_VERSION:
        raise ConfigError(f"schema_version must be {SCHEMA_VERSION}")
    # types follow the defaults
    flat_default = flatten(DEFAULT_CONFIG)
    flat = flatten(cfg)
    for key, default in flat_default.items():
        if key not in flat:
            raise ConfigError(f"missing key {key!r}")
        value = flat[key]
        if isinstance(default, bool):
            if not isinstance(value, bool):
                raise ConfigError(f"{key!r} must be true/false")
        elif _is_number(default):
            if not _is_number(value):
                raise ConfigError(f"{key!r} must be a number")
            if isinstance(default, int) and not isinstance(default, bool) and not float(value).is_integer():
                raise ConfigError(f"{key!r} must be an integer")
        elif isinstance(default, str):
            if not isinstance(value, str):
                raise ConfigError(f"{key!r} must be a string")
        elif isinstance(default, list):
            if not isinstance(value, list):
                raise ConfigError(f"{key!r} must be a list")
    for key, (lo, hi) in HARD_CAPS.items():
        value = get_path(cfg, key)
        if not lo <= float(value) <= hi:
            raise ConfigError(f"{key} = {value} is outside the allowed range {lo:g}..{hi:g}")

    if cfg["mode"] not in MODES:
        raise ConfigError(f"mode must be one of {MODES}")
    if cfg["camera"]["backend"] not in ("gstreamer", "v4l2"):
        raise ConfigError("camera.backend must be 'gstreamer' or 'v4l2'")
    if cfg["vision"]["pose_model"] not in ("lite", "full", "heavy"):
        raise ConfigError("vision.pose_model must be lite, full or heavy")
    if cfg["vision"]["side_source"] not in ("pose", "label", "label-swapped"):
        raise ConfigError("vision.side_source must be pose, label or label-swapped")
    bad = [m for m in cfg["maneuvers"]["enabled"] if m not in MANEUVERS]
    if bad:
        raise ConfigError(f"maneuvers.enabled: unknown {bad}; allowed {list(MANEUVERS)} "
                          "(ROCKET and LAND need throttle and are never commanded by the onboard computer)")
    if cfg["watchdog"]["loss_policy"] not in LOSS_POLICIES:
        raise ConfigError(f"watchdog.loss_policy must be one of {LOSS_POLICIES}")
    if cfg["serial"]["baud"] not in (9600, 19200, 38400, 57600, 115200, 230400, 250000, 460800, 500000, 921600, 1000000):
        raise ConfigError("serial.baud: not a Betaflight serial speed")
    if not cfg["serial"]["port"].startswith("/dev/"):
        raise ConfigError("serial.port must be a /dev/… path")
    _parse_api(cfg["safety"]["active_requires_api"])
    if cfg["web"]["pin"] and (not cfg["web"]["pin"].isdigit() or not 4 <= len(cfg["web"]["pin"]) <= 12):
        raise ConfigError("web.pin must be 4–12 digits or empty")
    if cfg["logging"]["level"] not in ("DEBUG", "INFO", "WARNING", "ERROR"):
        raise ConfigError("logging.level must be DEBUG, INFO, WARNING or ERROR")

    # MSP mask rules
    msp = cfg["msp"]
    try:
        cm = ChannelMap(msp["channel_map"])
    except Exception as exc:
        raise ConfigError(f"msp.channel_map: {exc}") from exc
    mask = int(msp["mask"])
    if mask <= 0 or mask >= (1 << 18):
        raise ConfigError("msp.mask must be a positive channel bitmap")
    if mask & (1 << cm.index("throttle")):
        raise ConfigError("msp.mask contains throttle: the onboard computer never controls throttle "
                          "(use 11 = roll, pitch, yaw with AETR; set the same msp_override_channels_mask on the FC)")
    for name in ("arm_aux_channel", "override_aux_channel"):
        idx = NON_AUX_CHANNEL_COUNT + int(msp[name]) - 1
        if mask & (1 << idx):
            raise ConfigError(f"msp.mask contains AUX{msp[name]} ({name}): forbidden")
    if msp["arm_aux_channel"] == msp["override_aux_channel"]:
        raise ConfigError("ARM and MSP OVERRIDE cannot share one AUX channel")
    if int(msp["channel_count"]) < mask.bit_length():
        raise ConfigError("msp.channel_count is smaller than the highest mask channel")
    if not 1 <= int(msp["channel_count"]) <= 18:
        raise ConfigError("msp.channel_count must be 1..18")
    try:
        override_config_from(cfg)
    except OverrideConfigError as exc:
        raise ConfigError(f"msp: {exc}") from exc
    return cfg


def override_config_from(cfg: Dict[str, Any], loss_policy: str = "NEUTRAL_HOLD"):
    """msp_bridge.OverrideConfig built from the config (ARM and override channels declared for ArmGuard)."""
    from msp_bridge.control import ChannelMap, OverrideConfig
    from msp_bridge.messages import NON_AUX_CHANNEL_COUNT
    msp = cfg["msp"]
    return OverrideConfig(
        channel_map=ChannelMap(msp["channel_map"]), mask=int(msp["mask"]), channel_count=int(msp["channel_count"]),
        rate_hz=float(msp["rate_hz"]), rx_min_usec=int(msp["rx_min_usec"]), rx_max_usec=int(msp["rx_max_usec"]),
        source_timeout_s=float(cfg["watchdog"]["command_timeout_s"]), loss_policy=loss_policy,
        arm_channel_indices=(NON_AUX_CHANNEL_COUNT + int(msp["arm_aux_channel"]) - 1,),
        override_channel_index=NON_AUX_CHANNEL_COUNT + int(msp["override_aux_channel"]) - 1)


def required_api(cfg: Dict[str, Any]) -> Tuple[int, int]:
    return _parse_api(cfg["safety"]["active_requires_api"])


# ----------------------------------------------------------------------------- patches (web page)
def merge_patch(cfg: Dict[str, Any], patch: Dict[str, Any],
                allowed: Iterable[str] = EDITABLE_KEYS) -> Tuple[Dict[str, Any], List[str]]:
    """
    Applies a flat patch {"limits.max_roll": 0.1, "mode": "active"} restricted to `allowed`, validates,
    returns (new_config, changed_keys). Raises ConfigError on any disallowed key or invalid value.
    """
    if not isinstance(patch, dict) or not patch:
        raise ConfigError("empty change")
    allowed = set(allowed)
    new = copy.deepcopy(cfg)
    changed: List[str] = []
    for key, value in patch.items():
        if key not in allowed:
            raise ConfigError(f"{key!r} cannot be changed from the web page")
        if get_path(new, key) != value:
            set_path(new, key, value)
            changed.append(key)
    validate_config(new)
    return new, changed


# ----------------------------------------------------------------------------- file I/O
def default_config() -> Dict[str, Any]:
    return copy.deepcopy(DEFAULT_CONFIG)


def load_config(path: Optional[str]) -> Dict[str, Any]:
    """Defaults merged with the file (if given and present), validated."""
    cfg = default_config()
    if path and os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except json.JSONDecodeError as exc:
            raise ConfigError(f"{path}: not valid JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise ConfigError(f"{path}: the top level must be an object")
        cfg = _deep_merge(cfg, data)
    return validate_config(cfg)


def save_config(cfg: Dict[str, Any], path: str) -> None:
    """Atomic write: temp file in the same directory + fsync + rename (a power cut leaves the old or the new file)."""
    validate_config(cfg)
    directory = os.path.dirname(os.path.abspath(path)) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".onboard-", suffix=".json", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2, sort_keys=False)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
