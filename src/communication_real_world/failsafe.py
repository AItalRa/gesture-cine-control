"""
Battery fail-safe.

The thresholds come from the device profile (profiles/*.json, DeviceProfile.battery):
  * charge <= critical_percent (or cell <= cell_min_voltage) → CRITICAL,
    action on_critical (LAND by default); only landing is allowed;
  * charge <= low_warning_percent (or cell <= cell_warning_voltage) → LOW,
    action on_low (WARN by default);
  * charge < dangerous_mode_min_percent → dangerous modes (ORBIT/ROCKET) are prohibited;
    they are allowed again only at charge >= threshold + hysteresis_percent (a latch,
    so that telemetry noise around the threshold does not toggle the modes on and off);
  * no telemetry or it is stale (failsafe.telemetry_timeout_s) → UNKNOWN,
    action unknown_battery (BLOCK_DANGEROUS by default).
If the percentage is not provided, it is estimated from the cell voltage (estimated=True).
Of the "by percentage" and "by voltage" levels, the worse one is taken.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

from communication_real_world.device_profile import DeviceProfile


class BatteryLevel:
    UNKNOWN = "UNKNOWN"
    OK = "OK"
    LOW = "LOW"
    CRITICAL = "CRITICAL"
    SEVERITY = {UNKNOWN: -1, OK: 0, LOW: 1, CRITICAL: 2}

    @classmethod
    def worst(cls, *levels: Optional[str]) -> str:
        known = [level for level in levels if level is not None]
        if not known:
            return cls.UNKNOWN
        return max(known, key=lambda level: cls.SEVERITY.get(level, -1))


class FailSafeAction:
    NONE = "NONE"
    ALLOW = "ALLOW"
    WARN = "WARN"
    BLOCK_DANGEROUS = "BLOCK_DANGEROUS"
    HOVER = "HOVER"
    LAND = "LAND"
    RTH = "RTH"
    IMMEDIATE = (LAND, RTH)   # actions during which flight modes are prohibited


@dataclass(frozen=True)
class FailSafeDecision:
    level: str
    action: str
    dangerous_allowed: bool
    percent: Optional[float] = None
    cell_voltage: Optional[float] = None
    estimated: bool = False
    reason: str = ""

    @property
    def flight_allowed(self) -> bool:
        """False → land/return immediately, do not execute modes."""
        return self.action not in FailSafeAction.IMMEDIATE


class BatteryFailSafe:
    """Fail-safe state of one device. Time is internal (seconds), advanced via dt."""

    def __init__(self, profile: DeviceProfile):
        self.profile = profile
        self.policy = profile.battery
        self._time = 0.0
        self._last_telemetry_time: Optional[float] = None
        self._percent: Optional[float] = None
        self._cell_voltage: Optional[float] = None
        self._estimated = False
        self._latched = False            # latch "dangerous modes prohibited"
        self.events: List[FailSafeDecision] = []
        self.decision: FailSafeDecision = self._evaluate()

    # ------------------------------------------------------------------ inputs
    def update(self, percent: Optional[float] = None, pack_voltage: Optional[float] = None,
               cell_voltage: Optional[float] = None, cell_count: Optional[int] = None,
               dt: float = 0.0) -> FailSafeDecision:
        """New charge telemetry. Any of the arguments may be missing."""
        self._time += float(dt)
        if percent is None and pack_voltage is None and cell_voltage is None:
            return self._evaluate()
        self._last_telemetry_time = self._time

        v_cell: Optional[float] = None
        if cell_voltage is not None:
            v_cell = float(cell_voltage)
        elif pack_voltage is not None:
            cells = cell_count or self.policy.cell_count
            if cells:
                v_cell = float(pack_voltage) / cells

        pct: Optional[float] = None
        estimated = False
        if percent is not None:
            pct = float(percent)
        elif v_cell is not None:
            pct = self.policy.percent_from_cell_voltage(v_cell)
            estimated = pct is not None
        if pct is not None:
            pct = max(0.0, min(100.0, pct))

        self._percent, self._cell_voltage, self._estimated = pct, v_cell, estimated
        return self._evaluate()

    def tick(self, dt: float) -> FailSafeDecision:
        """A time step without new telemetry (needed for the staleness timeout)."""
        self._time += float(dt)
        return self._evaluate()

    # ------------------------------------------------------------------ decision
    def _evaluate(self) -> FailSafeDecision:
        timeout = self.profile.telemetry_timeout_s
        never = self._last_telemetry_time is None
        stale = (not never and timeout is not None and timeout > 0
                 and (self._time - self._last_telemetry_time) > timeout)

        if never or stale or (self._percent is None and self._cell_voltage is None):
            policy = self.profile.failsafe_action("unknown_battery", FailSafeAction.BLOCK_DANGEROUS)
            allowed = policy in (FailSafeAction.ALLOW, FailSafeAction.NONE)
            action = FailSafeAction.NONE if allowed else FailSafeAction.BLOCK_DANGEROUS
            if never:
                reason = "battery telemetry not received"
            elif stale:
                reason = f"battery telemetry is stale (> {timeout:g} s)"
            else:
                reason = "battery telemetry is incomplete"
            if not allowed:
                reason += " — dangerous modes prohibited"
            decision = FailSafeDecision(level=BatteryLevel.UNKNOWN, action=action,
                                        dangerous_allowed=allowed, reason=reason)
        else:
            pct = self._percent
            level_pct: Optional[str] = None
            if pct is not None:
                if pct <= self.policy.critical_percent:
                    level_pct = BatteryLevel.CRITICAL
                elif pct <= self.policy.low_warning_percent:
                    level_pct = BatteryLevel.LOW
                else:
                    level_pct = BatteryLevel.OK
            level_v = (self.policy.level_from_cell_voltage(self._cell_voltage)
                       if self._cell_voltage is not None else None)
            level = BatteryLevel.worst(level_pct, level_v)

            # The dangerous-mode latch: closes below the threshold (or at LOW/CRITICAL),
            # opens only at charge >= threshold + hysteresis.
            below = ((pct is not None and pct < self.policy.dangerous_mode_min_percent)
                     or level in (BatteryLevel.LOW, BatteryLevel.CRITICAL))
            if below:
                self._latched = True
            elif (self._latched and pct is not None
                  and pct >= self.policy.dangerous_mode_min_percent + self.policy.hysteresis_percent):
                self._latched = False
            allowed = not self._latched and level != BatteryLevel.CRITICAL

            # Action in order of increasing severity: NONE → BLOCK_DANGEROUS → on_low (WARN) → on_critical (LAND).
            # The prohibition of dangerous modes is passed separately by the dangerous_allowed flag.
            if level == BatteryLevel.CRITICAL:
                action = self.profile.failsafe_action("on_critical", FailSafeAction.LAND)
            elif level == BatteryLevel.LOW:
                action = self.profile.failsafe_action("on_low", FailSafeAction.WARN)
            elif not allowed:
                action = FailSafeAction.BLOCK_DANGEROUS
            else:
                action = FailSafeAction.NONE

            parts = []
            if pct is not None:
                parts.append(f"charge {pct:.1f} %" + (" (estimated from voltage)" if self._estimated else ""))
            if self._cell_voltage is not None:
                parts.append(f"cell {self._cell_voltage:.2f} V")
            reason = ", ".join(parts) + f" → {level}"
            if level == BatteryLevel.CRITICAL:
                reason += f" — {action}"
            elif not allowed:
                reason += (f" — dangerous modes prohibited (threshold {self.policy.dangerous_mode_min_percent:g} %,"
                           f" returns at >= {self.policy.dangerous_mode_min_percent + self.policy.hysteresis_percent:g} %)")
            decision = FailSafeDecision(level=level, action=action, dangerous_allowed=allowed,
                                        percent=pct, cell_voltage=self._cell_voltage,
                                        estimated=self._estimated, reason=reason)

        previous = getattr(self, "decision", None)
        if (previous is None or previous.level != decision.level
                or previous.action != decision.action
                or previous.dangerous_allowed != decision.dangerous_allowed):
            self.events.append(decision)
        self.decision = decision
        return decision

    # ------------------------------------------------------------------ queries
    def is_mode_allowed(self, mode: str) -> bool:
        decision = self.decision
        if not decision.flight_allowed:
            return False                        # critical charge: landing only
        if self.profile.is_dangerous(mode):
            return decision.dangerous_allowed
        return True

    def check_mode(self, mode: str) -> Tuple[bool, str]:
        """(whether the mode is allowed, reason for the log/UI)."""
        if self.is_mode_allowed(mode):
            return True, f"mode {mode} allowed: {self.decision.reason}"
        return False, f"mode {mode} prohibited by fail-safe: {self.decision.reason}"

    @property
    def level(self) -> str:
        return self.decision.level

    @property
    def percent(self) -> Optional[float]:
        return self.decision.percent

    @property
    def is_latched(self) -> bool:
        return self._latched
