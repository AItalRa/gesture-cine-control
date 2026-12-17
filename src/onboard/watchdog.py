"""
Watchdogs that do not depend on the code they watch being healthy.

  * Heartbeat — a timestamp a loop refreshes every iteration; age(now) tells how stale it is.
  * LoopWatchdog — a daemon thread: if the MSP loop heartbeat is older than `stall_s`, it calls on_stall()
    (default: log and os._exit(70)). A dead process closes the serial port, so MSP frames stop:
    Betaflight 2026.6+ returns the channels to the transmitter after 300 ms; systemd restarts the service.
  * sd_notify — the systemd notify protocol (READY=1, WATCHDOG=1, STATUS=…) over $NOTIFY_SOCKET, stdlib only.
    With WatchdogSec= in the unit, systemd kills the service if WATCHDOG=1 stops arriving (a hang that
    even the LoopWatchdog thread missed, e.g. the interpreter is stuck).
"""
from __future__ import annotations

import logging
import os
import socket
import threading
import time
from typing import Callable, Optional

log = logging.getLogger("onboard.watchdog")

EXIT_CODE_STALL = 70


class Heartbeat:
    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self._t: Optional[float] = None
        self._lock = threading.Lock()

    def beat(self, now: Optional[float] = None) -> None:
        with self._lock:
            self._t = self.clock() if now is None else float(now)

    @property
    def last(self) -> Optional[float]:
        with self._lock:
            return self._t

    def age(self, now: Optional[float] = None) -> Optional[float]:
        last = self.last
        if last is None:
            return None
        return (self.clock() if now is None else float(now)) - last


def _default_on_stall(reason: str) -> None:   # pragma: no cover - ends the process
    log.critical("watchdog: %s — exiting so the serial port goes silent (systemd restarts the service)", reason)
    logging.shutdown()
    os._exit(EXIT_CODE_STALL)


class LoopWatchdog:
    def __init__(self, heartbeat: Heartbeat, stall_s: float, on_stall: Callable[[str], None] = _default_on_stall,
                 clock: Callable[[], float] = time.monotonic, period_s: float = 0.1):
        self.heartbeat = heartbeat
        self.stall_s = float(stall_s)
        self.on_stall = on_stall
        self.clock = clock
        self.period_s = period_s
        self.tripped: Optional[str] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def check(self, now: Optional[float] = None) -> bool:
        """True if the loop is alive (or has not started yet). Trips on_stall once."""
        if self.tripped is not None:
            return False
        age = self.heartbeat.age(now)
        if age is not None and age > self.stall_s:
            self.tripped = f"MSP loop stalled for {age:.2f} s (> {self.stall_s:g} s)"
            self.on_stall(self.tripped)
            return False
        return True

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="loop-watchdog", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self.period_s):
            if not self.check():
                return

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def sd_notify(message: str, env: Optional[dict] = None) -> bool:
    """Send one notify message to systemd. False if not running under systemd (no NOTIFY_SOCKET)."""
    env = os.environ if env is None else env
    address = env.get("NOTIFY_SOCKET")
    if not address:
        return False
    if address.startswith("@"):
        address = "\0" + address[1:]            # abstract namespace
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.connect(address)
            sock.sendall(message.encode("utf-8"))
        return True
    except OSError as exc:
        log.debug("sd_notify failed: %s", exc)
        return False


def systemd_watchdog_interval(env: Optional[dict] = None) -> Optional[float]:
    """Half of WatchdogSec (systemd passes WATCHDOG_USEC), or None."""
    env = os.environ if env is None else env
    usec = env.get("WATCHDOG_USEC")
    pid = env.get("WATCHDOG_PID")
    if not usec or (pid and pid != str(os.getpid())):
        return None
    try:
        return int(usec) / 1e6 / 2.0
    except ValueError:
        return None
