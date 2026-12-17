"""
Desk-test checklist of the MSP bridge on a real flight controller (PROPELLERS OFF).

Runs the props-off checks of the Betaflight guide "Controlling Betaflight From a Companion Computer
Over MSP" (betaflight.com docs, MSP-Companion-Computer-Control.md, "Verifying the setup before flight")
step by step and writes a report:

  link         handshake: Betaflight, API version, board, mode ranges, ports
  firmware     firmware line → what happens when the MSP frames stop (2025.12: held forever, 2026.6: 300 ms)
  config       map, rx_min/max, ARM on a transmitter switch, MSP OVERRIDE assigned, RX_MSP off,
               MSP ports (≤ 3, otherwise the whole port setup is reset on save), the receiver port still set
  telemetry    replies per message, timeouts, CRC errors, the command budget of one MSP port
  override_off frames streaming, switch OFF → MSP_RC shows the transmitter (guide step 1)
  override_on  switch ON → MSP_RC shows our values; measures which channels the flight controller
               really overrides (msp_override_channels_mask cannot be read over MSP) (guide step 1)
  release      switch OFF → channels return to the transmitter at once
  dead_sender  frames stop with the switch ON → hold (2025.12) or receiver after 300 ms (2026.6) (step 2)
  short_frame  one 1-channel frame, switch ON → 885 µs (2025.12) or receiver (2026.6) (step 3)
  arm          the bridge refuses ARM: the guard rejects it in software, the flight controller ignores
               MSP on the ARM channel, and it stayed disarmed for the whole run (step 4)

The operator only flips the MSP OVERRIDE switch when asked; the checklist sees the switch through
MSP_STATUS. Nothing here sends an arming value: the ARM channel carries a marker outside every mode range.

Privacy: the report never contains the MCU UID (MSP_UID is never requested), the board signature,
the craft or pilot name, wall-clock date/time, or the suffix of the serial device path (on macOS
/dev/cu.usbmodem… and /dev/cu.usbserial-… carry the USB serial number, which for the flight controller's
own USB port is derived from the MCU UID).
"""
from __future__ import annotations

import re
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

from msp_bridge import messages as M
from msp_bridge.codec import MSP_V1
from msp_bridge.bridge import (LinkLost, MSP_COMMANDS_PER_SECOND_PER_PORT, MspBridge, MspError,
                               MspTimeout)
from msp_bridge.control import ArmAttemptError, ArmGuard, OverrideConfig, OverrideConfigError, RcOverride

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"
_SEVERITY = {PASS: 0, SKIP: 1, WARN: 2, FAIL: 3}

OVERRIDE_ON, OVERRIDE_OFF = "OVERRIDE_ON", "OVERRIDE_OFF"

# Stick probe (receiver order is resolved through the channel map): far enough from the centre to be
# told apart from a centred transmitter, small enough to be harmless.
PROBE_STICKS = {"roll": 0.2, "pitch": -0.2, "yaw": 0.1}       # → 1600 / 1400 / 1550 µs
PROBE_THROTTLE_MASKED = 0.15                                  # → 1150 µs if throttle is in the mask
PROBE_THROTTLE_UNMASKED = 0.10                                # → 1100 µs: shows a flight controller that overrides
                                                              #   throttle while the bridge thinks it does not
AUX_MARKER_CANDIDATES = (1275, 1725, 1325, 1250, 1750, 1300, 1700)
MATCH_US = 3            # |MSP_RC − sent| ≤ 3 µs → the channel follows MSP
BASE_US = 8             # |MSP_RC − receiver baseline| ≤ 8 µs → the channel follows the transmitter

# Telemetry polling during the checklist: 42 requests/s + 50 frames/s = 92 commands/s (< 100 per port).
CHECKLIST_SCHEDULE_HZ: Dict[int, float] = {
    M.MSP_STATUS: 8.0, M.MSP_RC: 25.0, M.MSP_ATTITUDE: 5.0, M.MSP_ALTITUDE: 1.0,
    M.MSP_ANALOG: 1.0, M.MSP_BATTERY_STATE: 1.0, M.MSP_RAW_GPS: 1.0,
}
TELEMETRY_REQUIRED = (M.MSP_STATUS, M.MSP_RC, M.MSP_ATTITUDE, M.MSP_ANALOG, M.MSP_BATTERY_STATE)


class ChecklistAbort(RuntimeError):
    """A step found a condition under which the remaining steps must not run."""


@dataclass
class StepResult:
    key: str
    title: str
    status: str = SKIP
    details: List[str] = field(default_factory=list)
    finished: bool = False

    def add(self, line: str) -> None:
        self.details.append(line)

    def worst(self, status: str) -> None:
        if _SEVERITY[status] > _SEVERITY[self.status] or self.status == SKIP:
            self.status = status


@dataclass
class ChecklistOptions:
    wait_s: float = 30.0            # how long to wait for the operator to flip the switch
    telemetry_s: float = 3.0
    settle_s: float = 0.6           # after a switch change, before reading MSP_RC
    dead_sender_watch_s: float = 2.0
    cycle_hz: float = 200.0
    short_frame: bool = True
    port_label: str = "simulator"   # already redacted (see redact_port)


# ----------------------------------------------------------------------------- operators
class ConsoleOperator:
    """A person at the bench: prints what to do; the checklist itself watches the switch over MSP."""

    def __init__(self, out):
        self.out = out

    def instruct(self, action: str, switch_text: str, wait_s: float) -> None:
        verb = "ON" if action == OVERRIDE_ON else "OFF"
        print(f"\n>>> ACTION: flip the MSP OVERRIDE switch {verb} ({switch_text}). "
              f"Do not touch the sticks. Waiting up to {wait_s:g} s…", file=self.out)

    def poll(self, now: float) -> None:
        pass


class SimOperator:
    """For the simulator: flips the simulated switch `delay_s` after being asked."""

    def __init__(self, sim, delay_s: float = 0.3, refuse: Sequence[str] = ()):
        self.sim = sim
        self.delay_s = delay_s
        self.refuse = set(refuse)
        self._pending = None
        self._asked_at = None
        self.actions: List[str] = []

    def instruct(self, action: str, switch_text: str, wait_s: float) -> None:
        self.actions.append(action)
        self._pending = None if action in self.refuse else action
        self._asked_at = None

    def poll(self, now: float) -> None:
        if self._pending is None:
            return
        if self._asked_at is None:
            self._asked_at = now
        if now - self._asked_at >= self.delay_s:
            self.sim.set_override_switch(self._pending == OVERRIDE_ON)
            self._pending = None


# ----------------------------------------------------------------------------- helpers
_PORT_PATTERNS = (
    (re.compile(r"^(/dev/(?:cu|tty)\.usbmodem).*$"), r"\1…"),
    (re.compile(r"^(/dev/(?:cu|tty)\.usbserial-?).*$"), r"\1…"),
    (re.compile(r"^(/dev/(?:cu|tty)\.(?:wchusbserial|SLAB_USBtoUART|usbserial)).*$"), r"\1…"),
    (re.compile(r"^(/dev/serial/by-id/).*$"), r"\1…"),
    (re.compile(r"^(/dev/tty(?:USB|ACM|AMA|S))\d+$"), r"\1N"),
    (re.compile(r"^(COM)\d+$", re.I), r"\1N"),
)


def redact_port(port: Optional[str]) -> str:
    """Keep the kind of port, drop anything that may be a USB serial number."""
    if not port:
        return "unknown"
    for rx, repl in _PORT_PATTERNS:
        if rx.match(port):
            return rx.sub(repl, port)
    return "serial port (name not recorded)"


def receiver_order(rc: M.RcChannels, rcmap: Optional[Sequence[int]]) -> List[int]:
    """MSP_RC (ROLL, PITCH, YAW, THROTTLE, AUX…) → receiver channel order (the SET_RAW_RC frame order)."""
    vals = list(rc.channels)
    if not rcmap:
        return vals
    out = list(vals)
    for alias, chan in enumerate(rcmap[:min(len(rcmap), len(vals))]):
        if chan < len(out):
            out[chan] = vals[alias]
    return out


def mask_channels(mask: int) -> str:
    chans = [str(i + 1) for i in range(M.MAX_SUPPORTED_RC_CHANNEL_COUNT) if mask & (1 << i)]
    return ", ".join(chans) if chans else "none"


def firmware_line(api: Optional[M.ApiVersion]) -> str:
    if api is None:
        return "unknown"
    if api.at_least(1, 49):
        return "2026.12+"
    if api.at_least(1, 48):
        return "2026.6"
    if api.at_least(1, 47):
        return "2025.12"
    if api.at_least(1, 46):
        return "4.5"
    return "older"


# ----------------------------------------------------------------------------- the checklist
class DeskChecklist:
    def __init__(self, bridge: MspBridge, config, options: Optional[ChecklistOptions] = None,
                 operator=None, out=None, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, service: Optional[Callable[[], None]] = None):
        """config: an OverrideConfig, or a callable(snapshot) → OverrideConfig that runs after the handshake
        (so the profile can take the neutral-frame throttle from the flight controller's ap_hover_throttle)."""
        self.bridge = bridge
        self._config_factory = None if isinstance(config, OverrideConfig) else config
        self.base_config: Optional[OverrideConfig] = config if isinstance(config, OverrideConfig) else None
        self.opt = options or ChecklistOptions()
        self.out = out
        self.operator = operator or ConsoleOperator(out)
        self.clock = clock
        self.sleep = sleep
        self.service = service
        self.results: List[StepResult] = []
        self.cfg: Optional[OverrideConfig] = None
        self.ov: Optional[RcOverride] = None
        self.guard: Optional[ArmGuard] = None
        self.baseline: List[int] = []
        self.sent: List[int] = []
        self.ever_armed = False
        self.expect_hold: Optional[bool] = None
        self.effective_mask: Optional[int] = None
        self.facts: Dict[str, str] = {}

    # --- output ---
    def say(self, text: str) -> None:
        if self.out is not None:
            print(text, file=self.out)

    def _step(self, key: str, title: str) -> StepResult:
        r = StepResult(key, title)
        self.results.append(r)
        self.say(f"\n[{len(self.results)}] {title}")
        return r

    def _finish(self, r: StepResult, status: Optional[str] = None) -> None:
        if status is not None:
            r.worst(status)
        if r.status == SKIP and not r.details:
            r.add("not run")
        for line in r.details:
            self.say(f"    {line}")
        self.say(f"    → {r.status}")
        r.finished = True

    def _abort_entry(self) -> StepResult:
        last = self.results[-1] if self.results else None
        if last is None or last.finished:
            return self._step("stopped", "Checklist stopped")
        return last

    # --- the loop ---
    def _cycle(self) -> float:
        now = self.clock()
        self.bridge.run_cycle(now)
        if self.service is not None:
            self.service()
        self.operator.poll(now)
        if self.bridge.snapshot.armed:
            self.ever_armed = True
        if self.ov is not None and self.ov.is_streaming:
            self._apply_probe(now)
        return now

    def _spin(self, seconds: float, until: Optional[Callable[[], bool]] = None) -> Optional[float]:
        """Run the bridge for `seconds` (or until `until()` is true). Returns the elapsed time when `until` fired."""
        start = self.clock()
        period = 1.0 / self.opt.cycle_hz
        while True:
            now = self._cycle()
            if self.ever_armed:
                raise ChecklistAbort("the flight controller is ARMED")
            if until is not None and until():
                return now - start
            if now - start >= seconds:
                return None
            self.sleep(max(0.0, period - (self.clock() - now)))

    def _override_active(self) -> Optional[bool]:
        return self.bridge.snapshot.msp_override_active

    def _rc_updated_after(self, t0: float) -> bool:
        t = self.bridge.snapshot.updated.get(M.MSP_RC)
        return t is not None and t > t0

    def _fresh_rc(self) -> List[int]:
        t0 = self.clock()
        self._spin(1.0, until=lambda: self._rc_updated_after(t0))
        rc = self.bridge.snapshot.rc
        return receiver_order(rc, self.bridge.snapshot.rcmap) if rc is not None else []

    def _switch_text(self) -> str:
        oc = self.guard.override_channel if self.guard is not None else None
        if oc is None:
            return "switch not found"
        return f"AUX{oc - M.NON_AUX_CHANNEL_COUNT + 1}, channel {oc + 1}"

    def _ask_switch(self, action: str) -> Optional[float]:
        want = action == OVERRIDE_ON
        if self._override_active() is want:
            return 0.0
        self.operator.instruct(action, self._switch_text(), self.opt.wait_s)
        return self._spin(self.opt.wait_s, until=lambda: self._override_active() is want)

    # --- probe frame ---
    def _apply_probe(self, now: float) -> None:
        cfg = self.cfg
        thr = PROBE_THROTTLE_MASKED if cfg.is_masked_name("throttle") else PROBE_THROTTLE_UNMASKED
        self.ov.set_sticks(throttle=thr, now=now, **PROBE_STICKS)

    def _classify(self, current: Sequence[int]) -> Dict[int, str]:
        """Per frame channel: 'msp' (follows our frame), 'rx' (follows the transmitter), '?' (cannot tell)."""
        out: Dict[int, str] = {}
        for j, sent in enumerate(self.sent):
            if j >= len(current) or j >= len(self.baseline):
                out[j] = "?"
                continue
            base, cur = self.baseline[j], current[j]
            if abs(sent - base) <= BASE_US:
                out[j] = "?"
            elif abs(cur - sent) <= MATCH_US:
                out[j] = "msp"
            elif abs(cur - base) <= BASE_US:
                out[j] = "rx"
            else:
                out[j] = "?"
        return out

    def _masked_follow(self, current: Sequence[int]) -> Optional[bool]:
        """True if every masked channel shows our value, False if every one shows the transmitter, else None."""
        cls = self._classify(current)
        states = {cls.get(j) for j in range(len(self.sent)) if self.cfg.is_masked(j) and cls.get(j) != "?"}
        if states == {"msp"}:
            return True
        if states == {"rx"}:
            return False
        return None

    def _pick_aux_marker(self) -> int:
        ranges = [mr for mr in self.bridge.snapshot.mode_ranges if mr.is_configured]
        aux_base = self.baseline[M.NON_AUX_CHANNEL_COUNT:self.base_config.channel_count]
        for v in AUX_MARKER_CANDIDATES:
            if any(mr.contains(v) for mr in ranges):
                continue
            if any(abs(v - b) <= 25 for b in aux_base):
                continue
            return v
        return AUX_MARKER_CANDIDATES[0]

    def _timeline(self, until_follow: bool, watch_s: float) -> Optional[float]:
        """Watch MSP_RC; return seconds until the masked channels follow MSP (True) / the transmitter (False)."""
        t0 = self.clock()
        state = {"t": None}

        def check() -> bool:
            if not self._rc_updated_after(t0):
                return False
            rc = self.bridge.snapshot.rc
            follow = self._masked_follow(receiver_order(rc, self.bridge.snapshot.rcmap))
            if follow is until_follow:
                state["t"] = self.bridge.snapshot.updated[M.MSP_RC] - t0
                return True
            return False

        self._spin(watch_s, until=check)
        return state["t"]

    # ------------------------------------------------------------------ steps
    def run(self) -> List[StepResult]:
        self.bridge.schedule_hz = dict(CHECKLIST_SCHEDULE_HZ)
        steps = [self.step_link, self.step_firmware, self.step_config, self.step_telemetry,
                 self.step_override_off, self.step_override_on, self.step_release, self.step_dead_sender]
        if self.opt.short_frame:
            steps.append(self.step_short_frame)
        steps.append(self.step_arm)
        try:
            for step in steps:
                step()
        except ChecklistAbort as exc:
            r = self._abort_entry()
            r.worst(FAIL)
            r.add(f"ABORTED: {exc}. Turn MSP OVERRIDE OFF.")
            if "ARMED" in str(exc):
                r.add("DISARM with the transmitter and turn MSP OVERRIDE off. The bridge never arms; "
                      "something else armed the flight controller during a props-off test.")
                if self.ov is not None and self.ov.is_streaming:
                    self.ov.set_sticks(roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0)
            self._finish(r)
        except (LinkLost, MspTimeout, MspError) as exc:
            r = self._abort_entry()
            r.worst(FAIL)
            r.add(f"link error: {exc}")
            self._finish(r)
        finally:
            self._shutdown()
        return self.results

    def _shutdown(self) -> None:
        if self.ov is not None and self.ov.is_streaming:
            # Neutral sticks, low throttle, a short while, then stop. On 2025.12 the flight controller then
            # holds this neutral frame until the switch is turned off — the operator is told so.
            self.ov.set_sticks(roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0)
            try:
                end = self.clock() + 0.3
                while self.clock() < end:
                    now = self.clock()
                    self.bridge.run_cycle(now)
                    if self.service is not None:
                        self.service()
                    self.sleep(1.0 / self.opt.cycle_hz)
            except (LinkLost, MspError, MspTimeout):
                pass
            self.ov.stop(reason="checklist finished")

    def step_link(self) -> None:
        r = self._step("link", "Link and identification")
        try:
            snap = self.bridge.handshake()
        except (MspTimeout, MspError, LinkLost) as exc:
            r.add(f"no Betaflight reply: {exc}")
            r.add("check: the port name, 115200 baud, MSP enabled on that port (Ports tab), "
                  "TX→RX and RX→TX crossed, a common GND, the Configurator not holding the same port")
            self._finish(r, FAIL)
            raise ChecklistAbort("no link")
        board = snap.board
        self.facts["firmware"] = f"{snap.variant} {snap.fc_version.display if snap.fc_version else '?'}"
        self.facts["api"] = snap.api.text if snap.api else "?"
        self.facts["board"] = f"{board.board_name} ({board.manufacturer_id})" if board else "?"
        self.facts["port"] = self.opt.port_label
        r.add(f"flight controller: {self.facts['firmware']}, MSP API {self.facts['api']}, board {self.facts['board']}")
        r.add(f"port: {self.opt.port_label}")
        self._finish(r, PASS)

    def step_firmware(self) -> None:
        r = self._step("firmware", "Firmware version and MSP-frame timeout")
        api = self.bridge.snapshot.api
        line = firmware_line(api)
        self.facts["firmware_line"] = line
        if line == "2026.6":
            self.expect_hold = False
            r.add("2026.6: overridden channels return to the transmitter 300 ms after MSP frames stop "
                  "(rx/msp.c RX_MSP_RC_FRAME_FRESH_MS). Recommended line for flying with the computer.")
            self._finish(r, PASS)
        elif line in ("2025.12", "4.5"):
            self.expect_hold = True
            r.add(f"{line}: NO timeout. If the bridge stops with MSP OVERRIDE on, the flight controller keeps the "
                  "last command until the pilot flips the switch (Betaflight guide, verified on 4.5.2).")
            r.add("Fine for this desk test. For flying with the computer: update to 2026.6.2 first.")
            self._finish(r, WARN)
        elif line == "2026.12+":
            self.expect_hold = False
            r.add("API ≥ 1.49 (2026.12+): not checked by this project; serial ports are configured differently "
                  "(per feature, `serial` is read-only). Treat every result below as unverified.")
            self._finish(r, WARN)
        else:
            r.add(f"API {api.text if api else '?'}: older than anything checked (4.5.x / 1.46). Update the firmware.")
            self._finish(r, FAIL)
            raise ChecklistAbort("unsupported firmware")

    def step_config(self) -> None:
        r = self._step("config", "Flight controller configuration")
        snap = self.bridge.snapshot
        if snap.hover_throttle_us is not None:
            self.facts["hover_throttle"] = f"{snap.hover_throttle_us} µs (ap_hover_throttle)"
            r.add(f"hover throttle (ap_hover_throttle): {snap.hover_throttle_us} µs")
        else:
            r.add("hover throttle (ap_hover_throttle): not answered (MSP_GPS_RESCUE missing in this build)")
        if self._config_factory is not None:
            try:
                self.base_config = self._config_factory(snap)
            except OverrideConfigError as exc:
                r.add(f"FAIL: bridge configuration: {exc}")
                self._finish(r, FAIL)
                raise ChecklistAbort("bridge configuration")
        if self.base_config.is_masked_name("throttle"):
            r.add(f"neutral-frame throttle (sent if the command source stops): {self.base_config.failsafe_throttle_us} µs")
        self.guard = ArmGuard(snap.mode_ranges, self.base_config.arm_channel_indices)
        fatal = False
        for p in self.bridge.verify_override_setup(self.base_config, self.guard):
            r.add(p)
            if p.startswith("ERROR"):
                r.worst(FAIL)
                fatal = True
            elif p.startswith("WARNING"):
                r.worst(WARN)
        if self.guard.override_channel is None:
            r.add("FAIL: MSP OVERRIDE is not assigned to a switch: the override steps cannot run "
                  "(set msp_override_channels_mask, an aux line with mode 50, save)")
            r.worst(FAIL)
            fatal = True
        else:
            r.add(f"MSP OVERRIDE switch: {self._switch_text()}")
        arm = [mr for mr in snap.mode_ranges if mr.is_configured and mr.permanent_id == M.BOX_ARM]
        for mr in arm:
            r.add(f"ARM: AUX{mr.aux_channel_index + 1} (channel {mr.channel_index + 1}) {mr.start_us}–{mr.end_us}")
        r.add(f"bridge mask {self.base_config.mask} = channels {mask_channels(self.base_config.mask)} "
              f"({', '.join(self.base_config.masked_names)}); the flight controller's mask is measured in step 6")
        msp_ports = [p.name for p in snap.serial_ports if "MSP" in p.functions]
        if snap.serial_ports:
            r.add(f"ports with MSP: {', '.join(msp_ports) or 'none'} ({len(msp_ports)} of 3 allowed by default "
                  "MAX_MSP_PORT_COUNT; a 4th MSP port makes the firmware reset ALL port settings on save)")
            rx_ports = [p.name for p in snap.serial_ports if "RX_SERIAL" in p.functions]
            if "RX_SERIAL" in snap.features and not rx_ports:
                r.add("FAIL: feature RX_SERIAL is on but no port carries Serial RX — the port setup looks "
                      "reset to defaults (too many MSP ports?). Restore it from your backup before going on.")
                r.worst(FAIL)
                fatal = True
            elif rx_ports:
                r.add(f"receiver port: {', '.join(rx_ports)}")
        else:
            r.add("port list unavailable (MSP2_COMMON_SERIAL_CONFIG did not answer)")
            r.worst(WARN)
        if r.status == SKIP:
            r.status = PASS
        self._finish(r)
        if fatal:
            raise ChecklistAbort("configuration errors — fix them before streaming")

    def step_telemetry(self) -> None:
        r = self._step("telemetry", "Telemetry")
        b = self.bridge
        before = dict(b.rx_counts)
        t_before = dict(b.stats)
        self._spin(self.opt.telemetry_s)
        secs = self.opt.telemetry_s
        for cmd in TELEMETRY_REQUIRED:
            got = b.rx_counts.get(cmd, 0) - before.get(cmd, 0)
            want = b.schedule_hz.get(cmd, 0) * secs
            name = M.MESSAGE_NAMES.get(cmd, str(cmd))
            r.add(f"{name}: {got} replies in {secs:g} s (planned {want:.0f})")
            if want and got < 0.5 * want:
                r.worst(FAIL)
        timeouts = b.stats["timeouts"] - t_before["timeouts"]
        r.add(f"timeouts {timeouts}, CRC errors {b.decoder.stats.checksum_errors}, "
              f"garbage {b.decoder.stats.garbage_bytes} bytes")
        if timeouts:
            r.worst(WARN)
        planned = b.planned_command_rate_hz(self.base_config.rate_hz)
        r.add(f"planned load with override: {planned:.0f} MSP commands/s on this port "
              f"(Betaflight serves ≤ {MSP_COMMANDS_PER_SECOND_PER_PORT:.0f}/s per port at serial_update_rate_hz = 100)")
        if planned > MSP_COMMANDS_PER_SECOND_PER_PORT:
            r.worst(WARN)
        s = b.snapshot
        if s.battery is not None and s.battery.voltage_v > 0.5:
            r.add(f"battery: {s.battery.cell_count}S {s.battery.voltage_v:.2f} V, state {s.battery.state_name}")
        else:
            r.add("battery: none (USB power only) — fine for a props-off desk test")
        if s.attitude is not None:
            r.add(f"attitude: roll {s.attitude.roll_deg:+.1f}°, pitch {s.attitude.pitch_deg:+.1f}° "
                  "(tilt the board by hand: the numbers must follow)")
        flags = s.status.arming_disable_names(s.api) if s.status else []
        r.add(f"arming disabled by: {', '.join(flags) or 'nothing'}")
        if "MSP" in flags:
            r.add("  'MSP': the Configurator (or another MSP tool) disabled arming while it is connected — expected")
        if "CLI" in flags:
            r.add("  'CLI': a CLI is open; `save`/`exit` will reboot the flight controller and cut this test")
            r.worst(WARN)
        if "RX_FAILSAFE" in flags or "FAILSAFE" in flags:
            r.add("  no receiver signal: turn the transmitter on — the MSP OVERRIDE switch is on the transmitter")
            r.worst(FAIL)
        if s.armed:
            r.add("ARMED — refusing to stream on the bench")
            self._finish(r, FAIL)
            raise ChecklistAbort("the flight controller is ARMED")
        if s.rc is None:
            self._finish(r, FAIL)
            raise ChecklistAbort("no MSP_RC")
        self.baseline = receiver_order(s.rc, s.rcmap)
        r.add(f"transmitter channels (receiver order): {self.baseline[:self.base_config.channel_count]}")
        if r.status == SKIP:
            r.status = PASS
        self._finish(r)
        if r.status == FAIL:
            raise ChecklistAbort("telemetry or receiver problem")

    def _start_stream(self) -> None:
        marker = self._pick_aux_marker()
        bc = self.base_config
        thr_fs = bc.failsafe_throttle_us
        self.cfg = OverrideConfig(
            channel_map=bc.channel_map, mask=bc.mask, channel_count=bc.channel_count, rate_hz=bc.rate_hz,
            stick_min_us=bc.stick_min_us, stick_max_us=bc.stick_max_us, rx_min_usec=bc.rx_min_usec,
            rx_max_usec=bc.rx_max_usec, neutral_us=bc.neutral_us, aux_idle_us=marker,
            failsafe_throttle_us=thr_fs, source_timeout_s=max(bc.source_timeout_s, 1.0),
            arm_channel_indices=bc.arm_channel_indices, override_channel_index=self.guard.override_channel)
        self.ov = self.bridge.attach_override(self.cfg, guard=self.guard, verify=True)
        self.ov.start(self.clock())
        self._apply_probe(self.clock())
        self.aux_marker = marker

    def step_override_off(self) -> None:
        r = self._step("override_off", "Frames streaming, MSP OVERRIDE OFF → transmitter (guide step 1)")
        if self._ask_switch(OVERRIDE_OFF) is None:
            r.add("the switch was not seen OFF in time")
            self._finish(r, FAIL)
            raise ChecklistAbort("MSP OVERRIDE stays on")
        self._start_stream()
        self._spin(self.opt.settle_s)
        self.sent = list(self.ov.last_frame or [])
        r.add(f"sending {self.cfg.rate_hz:g} Hz, frame (receiver order) {self.sent}; "
              f"AUX marker {self.aux_marker} µs (outside every mode range)")
        cur = self._fresh_rc()
        follow = self._masked_follow(cur)
        r.add(f"MSP_RC (receiver order): {cur[:self.cfg.channel_count]}")
        if follow is False:
            r.add("masked channels show the transmitter — correct")
            self._finish(r, PASS)
        elif follow is True:
            r.add("masked channels already show OUR values with the switch OFF: MSP OVERRIDE is active "
                  "some other way, or feature RX_MSP is on")
            self._finish(r, FAIL)
            raise ChecklistAbort("override active with the switch off")
        else:
            r.add("cannot tell (were the sticks moved?)")
            self._finish(r, WARN)

    def step_override_on(self) -> None:
        r = self._step("override_on", "MSP OVERRIDE ON → our values on the masked channels only (guide step 1)")
        took = self._ask_switch(OVERRIDE_ON)
        if took is None:
            r.add("MSP OVERRIDE was not seen ON (check the Modes tab: the switch must reach the range)")
            self._finish(r, FAIL)
            raise ChecklistAbort("switch not detected")
        self._spin(self.opt.settle_s)
        cur = self._fresh_rc()
        cls = self._classify(cur)
        r.add(f"MSP_RC (receiver order): {cur[:self.cfg.channel_count]}")
        eff = 0
        unknown = []
        for j, c in cls.items():
            if c == "msp":
                eff |= 1 << j
            elif c == "?":
                unknown.append(j + 1)
        self.effective_mask = eff
        expected = self.cfg.mask
        r.add(f"the flight controller overrides channels: {mask_channels(eff)} (measured mask {eff}); "
              f"bridge mask {expected} = channels {mask_channels(expected)}")
        if unknown:
            r.add(f"could not tell channels {', '.join(map(str, unknown))} (sent value ≈ transmitter value)")
        beyond = [j + 1 for j in range(self.cfg.channel_count, len(cur))
                  if cur[j] == self.cfg.rx_min_usec and abs(self.baseline[j] - cur[j]) > BASE_US]
        if beyond:
            r.add(f"FAIL: channels {beyond} beyond the frame sit at {self.cfg.rx_min_usec} µs: "
                  "the flight controller mask includes channels the bridge does not send")
            r.worst(FAIL)
        arm_leak = [i + 1 for i in self.guard.arm_channels if eff & (1 << i)]
        if arm_leak:
            r.add(f"DANGER: the ARM channel {arm_leak} follows MSP — the CLI mask includes ARM. "
                  "Set msp_override_channels_mask = 15 and save, now.")
            r.worst(FAIL)
        masked_known = {j for j in range(self.cfg.channel_count) if cls.get(j) != "?"}
        if all(bool(eff & (1 << j)) == self.cfg.is_masked(j) for j in masked_known):
            r.add("measured mask = bridge mask")
            r.worst(WARN if unknown else PASS)
        else:
            r.add("MISMATCH: set the same mask in the CLI (get msp_override_channels_mask) and in the bridge (--mask)")
            r.worst(FAIL)
        self._finish(r)
        if r.status == FAIL:
            raise ChecklistAbort("mask mismatch")

    def step_release(self) -> None:
        r = self._step("release", "MSP OVERRIDE OFF → transmitter at once")
        if self._ask_switch(OVERRIDE_OFF) is None:
            self._finish(r, FAIL)
            raise ChecklistAbort("switch not detected")
        t = self._timeline(until_follow=False, watch_s=1.0)
        if t is None:
            r.add("the masked channels did not return to the transmitter within 1 s")
            self._finish(r, FAIL)
            raise ChecklistAbort("no return to the transmitter")
        r.add(f"back to the transmitter {t * 1000:.0f} ms after the switch was seen OFF "
              "(resolution ≈ the MSP_RC poll period)")
        self._finish(r, PASS)

    def step_dead_sender(self) -> None:
        r = self._step("dead_sender", "Frames stop with MSP OVERRIDE ON (guide step 2)")
        if self._ask_switch(OVERRIDE_ON) is None:
            self._finish(r, FAIL)
            raise ChecklistAbort("switch not detected")
        if self._timeline(until_follow=True, watch_s=1.0) is None:
            r.add("our values did not come back after the switch went ON")
            self._finish(r, FAIL)
            raise ChecklistAbort("override not following")
        self.ov.stop(reason="dead-sender test")             # abrupt: no neutral frames, like a crashed process
        acked = self.bridge.stats["rc_frames"]
        r.add(f"frames sent {self.ov.frames_sent}, acknowledged {acked}")
        if self.ov.frames_sent and acked < 0.9 * self.ov.frames_sent:
            r.add("fewer than 90 % of the frames were acknowledged: the port is overloaded or the line is noisy")
            r.worst(WARN)
        t = self._timeline(until_follow=False, watch_s=self.opt.dead_sender_watch_s)
        still_on = self._override_active()
        if not still_on:
            r.add("the switch went OFF during the watch — result not valid, run again")
            self._finish(r, WARN)
        elif t is None:
            r.add(f"HELD: the last MSP values were still applied {self.opt.dead_sender_watch_s:g} s after the frames stopped")
            if self.expect_hold:
                r.add("as documented for this firmware — the pilot's switch is the only way back; "
                      "do not fly the computer on this firmware")
                r.worst(WARN)
            else:
                r.add("NOT expected on 2026.6: the 300 ms fallback did not happen")
                r.worst(FAIL)
        else:
            r.add(f"RETURNED to the transmitter {t * 1000:.0f} ms after the last frame")
            if self.expect_hold:
                r.add("NOT expected on this firmware (documented: held indefinitely) — report it")
                r.worst(FAIL)
            elif t < 0.2:
                r.add("faster than the documented 300 ms — was the switch touched?")
                r.worst(WARN)
            elif t > 1.0:
                r.add("slower than expected (300 ms + polling)")
                r.worst(WARN)
            else:
                r.add("as documented for 2026.6 (300 ms + MSP_RC polling)")
                r.worst(PASS)
        self.facts["dead_sender"] = "held" if t is None else f"returned after {t * 1000:.0f} ms"
        if self._ask_switch(OVERRIDE_OFF) is None:
            r.add("the switch was not turned OFF")
            r.worst(FAIL)
            self._finish(r)
            raise ChecklistAbort("switch not detected")
        if self._timeline(until_follow=False, watch_s=1.0) is None:
            r.add("channels did not return after the switch went OFF")
            r.worst(FAIL)
        else:
            r.add("switch OFF → transmitter")
        self._finish(r)

    def step_short_frame(self) -> None:
        r = self._step("short_frame", "One short frame, then MSP OVERRIDE ON (guide step 3)")
        # One frame with channel 1 only (neutral): the flight controller zeroes channels 2..18 in mspFrame[].
        self.bridge.send(M.MSP_SET_RAW_RC, M.encode_set_raw_rc([self.cfg.neutral_us]), version=MSP_V1)
        self._spin(0.1)
        if self._ask_switch(OVERRIDE_ON) is None:
            self._finish(r, FAIL)
            raise ChecklistAbort("switch not detected")
        self._spin(self.opt.settle_s)
        cur = self._fresh_rc()
        masked_beyond = [j for j in range(1, self.cfg.channel_count) if self.cfg.is_masked(j)]
        at_min = [j + 1 for j in masked_beyond if cur[j] == self.cfg.rx_min_usec]
        at_rx = [j + 1 for j in masked_beyond if abs(cur[j] - self.baseline[j]) <= BASE_US]
        r.add(f"MSP_RC (receiver order): {cur[:self.cfg.channel_count]}")
        if self.expect_hold:
            if len(at_min) == len(masked_beyond):
                r.add(f"masked channels {at_min} at rx_min_usec {self.cfg.rx_min_usec} µs — as documented for 2025.12: "
                      "this is why the bridge must stream BEFORE the switch goes on")
                r.worst(PASS)
            else:
                r.add("expected rx_min_usec on the masked channels 2…; got something else")
                r.worst(FAIL)
        else:
            if len(at_rx) == len(masked_beyond):
                r.add("missing channels stay with the transmitter — as documented for 2026.6")
                r.worst(PASS)
            else:
                r.add("expected the transmitter values on the missing channels")
                r.worst(FAIL)
        self.facts["short_frame"] = "rx_min" if at_min and len(at_min) == len(masked_beyond) else "receiver"
        if self._ask_switch(OVERRIDE_OFF) is None:
            r.add("the switch was not turned OFF")
            r.worst(FAIL)
        self._finish(r)

    def step_arm(self) -> None:
        r = self._step("arm", "The bridge cannot arm (guide step 4)")
        guard = self.guard
        ok = True
        for idx in guard.arm_channels:
            try:
                guard.check_mask(self.cfg.mask | (1 << idx))
                r.add(f"software: a mask with the ARM channel {idx + 1} was accepted — BUG")
                ok = False
            except OverrideConfigError:
                r.add(f"software: a mask with the ARM channel {idx + 1} is rejected")
            probe = RcOverride(self.cfg, guard, self.clock)
            try:
                probe.set_channel_us(idx, 2000)
                r.add(f"software: setting channel {idx + 1} was accepted — BUG")
                ok = False
            except ArmAttemptError:
                r.add(f"software: any value on the ARM channel {idx + 1} is refused (ArmAttemptError)")
        if self.effective_mask is not None:
            leaked = [i + 1 for i in guard.arm_channels if self.effective_mask & (1 << i)]
            if leaked:
                r.add(f"flight controller: ARM channel(s) {leaked} FOLLOWED MSP — the CLI mask includes ARM. Fix it now.")
                ok = False
            else:
                r.add(f"flight controller: the ARM channel ignored MSP (it carried the marker {self.aux_marker} µs "
                      "and MSP_RC showed the transmitter)")
        r.add(f"disarmed for the whole run: {not self.ever_armed}")
        ok = ok and not self.ever_armed
        self._finish(r, PASS if ok else FAIL)

    # ------------------------------------------------------------------ report
    @property
    def overall(self) -> str:
        if not self.results:
            return FAIL
        return max((res.status for res in self.results), key=lambda st: _SEVERITY[st])

    def report_markdown(self) -> str:
        lines = ["# MSP bridge desk test report", "",
                 "Generated by `python -m msp_bridge.bench --checklist`. Propellers off.",
                 "No identifiers are recorded: no MCU UID, board signature, craft/pilot name, port serial "
                 "suffix or date/time.", ""]
        lines.append("| Item | Value |")
        lines.append("|---|---|")
        for key in ("firmware", "api", "firmware_line", "board", "port", "hover_throttle", "dead_sender", "short_frame"):
            if self.facts.get(key):
                lines.append(f"| {key.replace('_', ' ')} | {self.facts[key]} |")
        if self.cfg is not None:
            lines.append(f"| bridge mask | {self.cfg.mask} (channels {mask_channels(self.cfg.mask)}) |")
        if self.effective_mask is not None:
            lines.append(f"| measured flight controller mask (frame channels) | {self.effective_mask} "
                         f"(channels {mask_channels(self.effective_mask)}) |")
        lines.append(f"| overall | **{self.overall}** |")
        lines.append("")
        for i, res in enumerate(self.results, 1):
            lines.append(f"## {i}. {res.title} — {res.status}")
            lines.append("")
            for d in res.details:
                lines.append(f"- {d}")
            lines.append("")
        return "\n".join(lines)
