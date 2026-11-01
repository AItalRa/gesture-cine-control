"""
Device profiles (profiles/*.json).

A profile describes a network node: the "type/number" address, the control method, capability
flags, the list of dangerous modes and the battery policy for fail-safe.
The file format is our own. Numbers from documentation/dumps are listed
in the "sources" field; thresholds in percent are project policy, not vendor data;
unverified assumptions are placed in the "unverified" field.
"""
from __future__ import annotations

import json
import os
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Tuple

from communication_real_world.addressing import Address, DeviceType

SCHEMA_VERSION = 1
# Matches vision_engine.gesture_detector.Gesture (checked by a test),
# but is not imported, so that profiles do not pull in vision_engine dependencies.
KNOWN_MODES: Tuple[str, ...] = ("DRONY", "ROCKET", "ORBIT", "FOLLOW")
CONTROL_APIS: Tuple[str, ...] = ("none", "msp", "simulator")
FAILSAFE_ACTIONS: Tuple[str, ...] = ("NONE", "ALLOW", "WARN", "BLOCK_DANGEROUS", "HOVER", "LAND", "RTH")
FAILSAFE_EVENT_KEYS: Tuple[str, ...] = ("on_low", "on_critical", "unknown_battery")
_PROFILE_ID_RE = re.compile(r"^[a-z0-9_]+$")


class ProfileError(ValueError):
    """The profile was not found or failed validation."""


def profiles_dir() -> str:
    """The profiles/ directory next to the project packages (…/src/profiles)."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(root, "profiles")


def list_profiles(directory: Optional[str] = None) -> List[str]:
    directory = directory or profiles_dir()
    if not os.path.isdir(directory):
        return []
    return sorted(name[:-5] for name in os.listdir(directory)
                  if name.endswith(".json") and name != "routes.json")


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


@dataclass(frozen=True)
class BatteryPolicy:
    """Battery thresholds. Percentages are project policy; voltages come from the device configuration."""
    low_warning_percent: float
    critical_percent: float
    dangerous_mode_min_percent: float
    hysteresis_percent: float = 5.0
    cell_count: Optional[int] = None
    cell_full_voltage: Optional[float] = None
    cell_warning_voltage: Optional[float] = None
    cell_min_voltage: Optional[float] = None

    def validate(self) -> List[str]:
        errors: List[str] = []
        for name in ("low_warning_percent", "critical_percent",
                     "dangerous_mode_min_percent", "hysteresis_percent"):
            value = getattr(self, name)
            if not _is_number(value) or not 0 <= value <= 100:
                errors.append(f"battery.{name}: expected a number 0..100, got {value!r}")
        if errors:
            return errors
        if not self.critical_percent < self.dangerous_mode_min_percent:
            errors.append("battery: critical_percent must be less than dangerous_mode_min_percent")
        if not self.critical_percent <= self.low_warning_percent:
            errors.append("battery: critical_percent cannot exceed low_warning_percent")
        if self.dangerous_mode_min_percent + self.hysteresis_percent > 100:
            errors.append("battery: dangerous_mode_min_percent + hysteresis_percent exceeds 100")
        volts = [(name, getattr(self, name)) for name in
                 ("cell_min_voltage", "cell_warning_voltage", "cell_full_voltage")]
        for name, value in volts:
            if value is not None and (not _is_number(value) or not 2.0 <= value <= 5.0):
                errors.append(f"battery.{name}: expected a cell voltage 2.0..5.0 V, got {value!r}")
        if not errors:
            known = [value for _, value in volts if value is not None]
            if known != sorted(known) or len(set(known)) != len(known):
                errors.append("battery: voltages must increase: cell_min < cell_warning < cell_full")
        if self.cell_count is not None and (
                isinstance(self.cell_count, bool) or not isinstance(self.cell_count, int)
                or not 1 <= self.cell_count <= 16):
            errors.append(f"battery.cell_count: expected an integer 1..16 or null, got {self.cell_count!r}")
        return errors

    @property
    def has_voltage_curve(self) -> bool:
        return self.cell_min_voltage is not None and self.cell_full_voltage is not None

    def percent_from_cell_voltage(self, v_cell: float) -> Optional[float]:
        """
        A rough linear estimate: cell_min_voltage → 0 %, cell_full_voltage → 100 %.
        The real discharge curve is nonlinear — the result is marked as an estimate (estimated).
        """
        if not self.has_voltage_curve:
            return None
        span = self.cell_full_voltage - self.cell_min_voltage
        percent = (float(v_cell) - self.cell_min_voltage) / span * 100.0
        return max(0.0, min(100.0, percent))

    def percent_from_pack_voltage(self, v_pack: float, cell_count: Optional[int] = None) -> Optional[float]:
        cells = cell_count or self.cell_count
        if not cells:
            return None
        return self.percent_from_cell_voltage(float(v_pack) / cells)

    def level_from_cell_voltage(self, v_cell: float) -> Optional[str]:
        """'CRITICAL' | 'LOW' | 'OK' by the voltage thresholds; None if the thresholds are not set."""
        if self.cell_min_voltage is None and self.cell_warning_voltage is None:
            return None
        if self.cell_min_voltage is not None and v_cell <= self.cell_min_voltage:
            return "CRITICAL"
        if self.cell_warning_voltage is not None and v_cell <= self.cell_warning_voltage:
            return "LOW"
        return "OK"

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "BatteryPolicy":
        return cls(
            low_warning_percent=data.get("low_warning_percent"),
            critical_percent=data.get("critical_percent"),
            dangerous_mode_min_percent=data.get("dangerous_mode_min_percent"),
            hysteresis_percent=data.get("hysteresis_percent", 5.0),
            cell_count=data.get("cell_count"),
            cell_full_voltage=data.get("cell_full_voltage"),
            cell_warning_voltage=data.get("cell_warning_voltage"),
            cell_min_voltage=data.get("cell_min_voltage"),
        )


@dataclass(frozen=True)
class DeviceProfile:
    profile_id: str
    display_name: str
    device_type: int
    address: Address
    control_api: str
    capabilities: Mapping[str, bool]
    dangerous_modes: Tuple[str, ...]
    battery: BatteryPolicy
    failsafe: Mapping[str, Any]
    mode_support: Mapping[str, str] = field(default_factory=dict)
    sources: Tuple[str, ...] = ()
    unverified: Tuple[str, ...] = ()
    raw: Mapping[str, Any] = field(default_factory=dict, compare=False, repr=False)

    # --- queries ---
    def supports(self, capability: str) -> bool:
        return bool(self.capabilities.get(capability, False))

    def is_dangerous(self, mode: str) -> bool:
        return str(mode).upper() in self.dangerous_modes

    def mode_status(self, mode: str) -> str:
        """How the mode is implemented on this device: 'vendor_app' | 'planned' | 'native' | 'unknown'…"""
        return str(self.mode_support.get(str(mode).upper(), "unknown"))

    def failsafe_action(self, event: str, default: str = "NONE") -> str:
        return str(self.failsafe.get(event, default)).upper()

    @property
    def telemetry_timeout_s(self) -> Optional[float]:
        value = self.failsafe.get("telemetry_timeout_s")
        return None if value is None else float(value)

    @property
    def device_type_name(self) -> str:
        return DeviceType.name(self.device_type)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any], source: str = "<dict>") -> "DeviceProfile":
        errors = validate_profile_dict(data)
        if errors:
            raise ProfileError(f"profile {source}: " + "; ".join(errors))
        return cls(
            profile_id=data["profile_id"],
            display_name=data["display_name"],
            device_type=DeviceType.parse(data["device_type"]),
            address=Address.from_json(data["address"]),
            control_api=data["control_api"],
            capabilities=dict(data.get("capabilities", {})),
            dangerous_modes=tuple(str(m).upper() for m in data.get("dangerous_modes", [])),
            battery=BatteryPolicy.from_dict(data["battery"]),
            failsafe=dict(data.get("failsafe", {})),
            mode_support={str(k).upper(): str(v) for k, v in data.get("mode_support", {}).items()},
            sources=tuple(str(s) for s in data.get("sources", [])),
            unverified=tuple(str(s) for s in data.get("unverified", [])),
            raw=dict(data),
        )


def validate_profile_dict(data: Any) -> List[str]:
    """List of profile errors (an empty list means the profile is valid)."""
    if not isinstance(data, Mapping):
        return ["the profile must be a JSON object"]
    errors: List[str] = []

    if data.get("schema_version") != SCHEMA_VERSION:
        errors.append(f"schema_version must be {SCHEMA_VERSION}, got {data.get('schema_version')!r}")

    profile_id = data.get("profile_id")
    if not isinstance(profile_id, str) or not _PROFILE_ID_RE.match(profile_id):
        errors.append(f"profile_id must be a string [a-z0-9_]+, got {profile_id!r}")
    if not isinstance(data.get("display_name"), str) or not data.get("display_name"):
        errors.append("display_name must be a non-empty string")

    device_type: Optional[int] = None
    try:
        device_type = DeviceType.parse(data.get("device_type"))
    except (TypeError, ValueError) as exc:
        errors.append(f"device_type: {exc}")
    if device_type == DeviceType.BROADCAST:
        errors.append("device_type cannot be broadcast (0)")

    try:
        address = Address.from_json(data.get("address"))
    except (TypeError, ValueError, KeyError) as exc:
        errors.append(f"address: {exc}")
    else:
        if device_type is not None and address.type != device_type:
            errors.append(f"address.type ({address.type}) does not match device_type ({device_type})")
        if address.number == Address.ANY_NUMBER:
            errors.append("address.number of a specific device cannot be 0xFF (*)")

    if data.get("control_api") not in CONTROL_APIS:
        errors.append(f"control_api must be one of {CONTROL_APIS}, got {data.get('control_api')!r}")

    capabilities = data.get("capabilities", {})
    if not isinstance(capabilities, Mapping):
        errors.append("capabilities must be an object {name: bool}")
    else:
        for key, value in capabilities.items():
            if not isinstance(value, bool):
                errors.append(f"capabilities.{key}: expected bool, got {value!r}")

    modes = data.get("dangerous_modes", [])
    if not isinstance(modes, list):
        errors.append("dangerous_modes must be a list of strings")
    else:
        upper = [str(m).upper() for m in modes]
        for mode in upper:
            if mode not in KNOWN_MODES:
                errors.append(f"dangerous_modes: unknown mode {mode!r} (known: {KNOWN_MODES})")
        if len(set(upper)) != len(upper):
            errors.append("dangerous_modes: duplicates")

    mode_support = data.get("mode_support", {})
    if not isinstance(mode_support, Mapping):
        errors.append("mode_support must be an object {mode: string}")
    else:
        for key, value in mode_support.items():
            if str(key).upper() not in KNOWN_MODES:
                errors.append(f"mode_support: unknown mode {key!r}")
            if not isinstance(value, str):
                errors.append(f"mode_support.{key}: expected a string")

    battery = data.get("battery")
    if not isinstance(battery, Mapping):
        errors.append("battery: the required object with charge thresholds is missing")
    else:
        errors.extend(BatteryPolicy.from_dict(battery).validate())

    failsafe = data.get("failsafe", {})
    if not isinstance(failsafe, Mapping):
        errors.append("failsafe must be an object")
    else:
        for key in FAILSAFE_EVENT_KEYS:
            if key in failsafe and str(failsafe[key]).upper() not in FAILSAFE_ACTIONS:
                errors.append(f"failsafe.{key}: invalid action {failsafe[key]!r} (allowed: {FAILSAFE_ACTIONS})")
        timeout = failsafe.get("telemetry_timeout_s")
        if timeout is not None and (not _is_number(timeout) or timeout < 0):
            errors.append(f"failsafe.telemetry_timeout_s: expected a number >= 0 or null, got {timeout!r}")

    for key in ("sources", "unverified"):
        value = data.get(key, [])
        if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
            errors.append(f"{key} must be a list of strings")
    return errors


def load_profile(name_or_path: str, directory: Optional[str] = None) -> DeviceProfile:
    """
    Loads a profile by name ("neo2" → profiles/neo2.json) or by file path.
    Raises ProfileError if the file is not found, is not JSON, or failed validation.
    """
    by_path = (name_or_path.endswith(".json") or os.sep in name_or_path or os.path.isfile(name_or_path))
    path = name_or_path if by_path else os.path.join(directory or profiles_dir(), f"{name_or_path}.json")
    if not os.path.isfile(path):
        raise ProfileError(f"profile not found: {path}")
    with open(path, "r", encoding="utf-8") as fh:
        try:
            data = json.load(fh)
        except json.JSONDecodeError as exc:
            raise ProfileError(f"profile {path}: invalid JSON ({exc})") from exc
    profile = DeviceProfile.from_dict(data, source=path)
    if not by_path and profile.profile_id != name_or_path:
        raise ProfileError(f"profile {path}: profile_id {profile.profile_id!r} does not match the file name")
    return profile


def load_all_profiles(directory: Optional[str] = None) -> Dict[str, DeviceProfile]:
    return {name: load_profile(name, directory) for name in list_profiles(directory)}
