"""
python -m onboard [--config FILE] [--sim [2025.12|2026.6]] [--duration S] [--print-default-config [--pin N]]

  --config FILE           the JSON config (default /etc/gesture-cine/onboard.json; missing file → defaults)
  --sim [FIRMWARE]        no hardware: the msp_bridge flight controller simulator (the author's board,
                          firmware line 2025.12 or 2026.6), black camera frames, no MediaPipe. For trying the
                          web page and the watchdogs on a PC: http://127.0.0.1:8080/
  --duration S            stop after S seconds (tests, smoke runs)
  --print-default-config  print the default config as JSON and exit (install.sh uses it; --pin sets web.pin)
  --check-config          validate the config and exit (0 = valid)
Exit codes: 0 normal stop, 2 bad config, 70 the MSP loop stalled (LoopWatchdog), 1 other errors.
"""
from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
from typing import List, Optional

from onboard import config as C


def _sim_link_factory(cfg, firmware: str):
    from msp_bridge import messages as M
    from msp_bridge.fc_sim import FlightControllerSim, SimConfig
    from msp_bridge.transport import LoopbackTransport
    from onboard.service import Link

    def factory() -> Link:
        host, fc = LoopbackTransport.pair()
        sim_cfg = SimConfig.for_firmware(firmware)
        sim_cfg.msp_override_channels_mask = int(cfg["msp"]["mask"])
        sim = FlightControllerSim(fc, sim_cfg)
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, int(cfg["msp"]["override_aux_channel"]) - 1, 1800, 2100)
        state = {"t": None}

        def on_cycle(now: float) -> None:
            sim.service()
            if state["t"] is not None:
                sim.tick(max(0.0, now - state["t"]))
            state["t"] = now
        factory.sim = sim             # type: ignore[attr-defined]
        return Link(host, idle_hook=sim.service, on_cycle=on_cycle)
    return factory


class _NoGestures:
    """--sim recognizer: no MediaPipe, never an intent."""

    def process(self, t, rgb):
        from onboard.recognizer import Recognition
        return Recognition(t=t)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m onboard", description="Path B onboard service (camera → gestures → MSP)")
    p.add_argument("--config", default=C.DEFAULT_CONFIG_PATH)
    p.add_argument("--sim", nargs="?", const="2026.6", choices=("2025.12", "2026.6"))
    p.add_argument("--duration", type=float, default=None)
    p.add_argument("--print-default-config", action="store_true")
    p.add_argument("--pin", default="")
    p.add_argument("--check-config", action="store_true")
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.print_default_config:
        cfg = C.default_config()
        cfg["web"]["pin"] = args.pin
        C.validate_config(cfg)
        print(json.dumps(cfg, indent=2))
        return 0
    try:
        cfg = C.load_config(args.config)
    except C.ConfigError as exc:
        print(f"config error: {exc}", file=sys.stderr)
        return 2
    if args.check_config:
        print(f"{args.config}: OK")
        return 0
    logging.basicConfig(level=getattr(logging, cfg["logging"]["level"]),
                        format="%(levelname)s %(name)s: %(message)s", stream=sys.stderr)
    from onboard.service import OnboardService, serial_link_factory
    from onboard.web import WebServer

    if args.sim:
        from onboard.camera import BlankCamera
        link_factory = _sim_link_factory(cfg, args.sim)
        camera, recognizer = BlankCamera(), _NoGestures()
        config_path = None                      # a simulation never rewrites the real config
    else:
        from onboard.camera import make_camera
        from onboard.recognizer import GestureRecognizer, create_mediapipe_landmarkers
        link_factory = serial_link_factory(cfg)
        camera = make_camera(cfg)
        recognizer = GestureRecognizer(create_mediapipe_landmarkers(cfg["vision"]),
                                       side_source=cfg["vision"]["side_source"], max_side=cfg["vision"]["max_side"])
        config_path = args.config
    service = OnboardService(cfg, link_factory, camera=camera, recognizer=recognizer, config_path=config_path)
    web = None
    if cfg["web"]["enabled"]:
        web = WebServer(service, cfg["web"]["bind"], cfg["web"]["port"], cfg["web"]["pin"])

    def _stop(signum, _frame):
        logging.getLogger("onboard").info("signal %d: stopping", signum)
        service.stop()
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    service.run(web=web, duration_s=args.duration)
    return 0


if __name__ == "__main__":
    sys.exit(main())
