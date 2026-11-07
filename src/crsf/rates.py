"""
Betaflight stick → setpoint maths, inverted: "what stick deflection gives at most this tilt / yaw rate".

Source: github.com/betaflight/betaflight, branch 2025.12-maintenance (the author's firmware 2025.12.1),
the same in master dda87bf:
  * fc/rc.c updateRcCommands(): rc = constrain(rcData − midrc, −500, 500); rcCommand = fapplyDeadband(rc, deadband)
    (yaw uses yaw_deadband); rcCommandf = rcCommand / (500 − deadband).
  * fc/rc.c applyActualRates(): expof = |x|·(x⁵·e + x·(1 − e)); rate = x·center + max(0, max_rate − center)·expof,
    center = rc_rate·10 deg/s, max_rate = srate·10 deg/s, e = expo/100.
  * flight/pid.c pidLevel(): angleTarget = angle_limit · setpoint / maxRcRate (maxRcRate = rate at x = 1),
    so in ANGLE mode the tilt follows the RATE CURVE, expo included.

The author's values (betaflight-dumps/, 4.5.2 dump 26.01.2026 and 2025.12.1 backup 27.01.2026, profile 0 /
rateprofile 0): rates_type ACTUAL, roll/pitch/yaw rc_rate 7/7/9, expo 50/50/40, srate 67/67/67,
angle_limit 75, deadband 3, yaw_deadband 3, midrc 1500 (default). Only ACTUAL rates are implemented.

Not verified on the real board: rc smoothing, feedforward and the level PID make the real tilt lag and overshoot
this static target; the numbers are the FC's target, not a measured attitude.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional


@dataclass(frozen=True)
class AxisRates:
    rc_rate: int        # Betaflight "rc_rate" (×10 = center sensitivity, deg/s)
    expo: int           # 0..100
    srate: int          # Betaflight "srate" (×10 = max rate, deg/s)

    @property
    def center_dps(self) -> float:
        return self.rc_rate * 10.0

    @property
    def max_dps(self) -> float:
        return self.rate_dps(1.0)

    def rate_dps(self, x: float) -> float:
        """applyActualRates for a deflection x ∈ [−1, 1]."""
        x = max(-1.0, min(1.0, float(x)))
        e = self.expo / 100.0
        ax = abs(x)
        expof = ax * (x ** 5 * e + x * (1.0 - e))
        stick_movement = max(0.0, self.srate * 10.0 - self.center_dps)
        return x * self.center_dps + stick_movement * expof

    def deflection_for_rate(self, rate_dps: float) -> float:
        """Inverse of rate_dps on [0, 1] (the curve is monotonic); the sign follows rate_dps."""
        target = abs(float(rate_dps))
        if target <= 0.0:
            return 0.0
        if target >= self.max_dps:
            return 1.0 if rate_dps > 0 else -1.0
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if self.rate_dps(mid) < target:
                lo = mid
            else:
                hi = mid
        return lo if rate_dps > 0 else -lo


@dataclass(frozen=True)
class BetaflightRates:
    roll: AxisRates
    pitch: AxisRates
    yaw: AxisRates
    angle_limit_deg: float = 60.0        # Betaflight default; the author's profile 0 has 75
    deadband_us: int = 0
    yaw_deadband_us: int = 0
    midrc_us: int = 1500

    def axis(self, name: str) -> AxisRates:
        return {"roll": self.roll, "pitch": self.pitch, "yaw": self.yaw}[name]

    # ---------------------------------------------------------------- deflection <-> µs
    def _deadband(self, name: str) -> int:
        return self.yaw_deadband_us if name == "yaw" else self.deadband_us

    def us_for_deflection(self, name: str, x: float) -> float:
        """Stick µs that makes Betaflight compute rcCommandf = x (deadband accounted for)."""
        x = max(-1.0, min(1.0, float(x)))
        if x == 0.0:
            return float(self.midrc_us)
        db = self._deadband(name)
        span = 500.0 - db
        return self.midrc_us + (db + abs(x) * span) * (1 if x > 0 else -1)

    def deflection_for_us(self, name: str, us: float) -> float:
        rc = max(-500.0, min(500.0, float(us) - self.midrc_us))
        db = self._deadband(name)
        if abs(rc) < db:
            return 0.0
        rc = rc - db if rc >= 0 else rc + db
        return rc / (500.0 - db)

    # ---------------------------------------------------------------- ANGLE mode tilt
    def tilt_deg(self, name: str, x: float) -> float:
        """ANGLE mode target tilt for deflection x (roll or pitch)."""
        ax = self.axis(name)
        return self.angle_limit_deg * ax.rate_dps(x) / ax.max_dps

    def deflection_for_tilt(self, name: str, tilt_deg: float) -> float:
        if name not in ("roll", "pitch"):
            raise ValueError("tilt is defined for roll and pitch only")
        tilt = max(-self.angle_limit_deg, min(self.angle_limit_deg, float(tilt_deg)))
        ax = self.axis(name)
        return ax.deflection_for_rate(tilt / self.angle_limit_deg * ax.max_dps)

    # ---------------------------------------------------------------- yaw
    def yaw_rate_dps(self, x: float) -> float:
        return self.yaw.rate_dps(x)

    def deflection_for_yaw_rate(self, rate_dps: float) -> float:
        return self.yaw.deflection_for_rate(rate_dps)

    @classmethod
    def from_profile(cls, profile) -> Optional["BetaflightRates"]:
        """From profiles/*.json → ``betaflight_rates`` (None when the profile has none)."""
        raw = getattr(profile, "raw", profile) or {}
        r: Dict = raw.get("betaflight_rates") if isinstance(raw, dict) else None
        if not r:
            return None
        if str(r.get("rates_type", "ACTUAL")).upper() != "ACTUAL":
            raise ValueError("only ACTUAL rates are implemented")

        def ax(n: str) -> AxisRates:
            return AxisRates(int(r[f"{n}_rc_rate"]), int(r[f"{n}_expo"]), int(r[f"{n}_srate"]))
        return cls(ax("roll"), ax("pitch"), ax("yaw"), float(r.get("angle_limit", 60)),
                   int(r.get("deadband", 0)), int(r.get("yaw_deadband", 0)), int(r.get("midrc", 1500)))


# The author's rates (see the module docstring). Used when no profile is given.
AUTHOR_RATES = BetaflightRates(
    roll=AxisRates(7, 50, 67), pitch=AxisRates(7, 50, 67), yaw=AxisRates(9, 40, 67),
    angle_limit_deg=75.0, deadband_us=3, yaw_deadband_us=3, midrc_us=1500)
