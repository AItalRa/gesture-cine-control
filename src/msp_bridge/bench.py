"""
Bench check of the bridge (WITHOUT PROPELLERS): handshake, consistency of the override settings,
telemetry and (with a flag) a readback of MSP_RC while sending a distinctive stick pattern.

    cd src
    PYTHONPATH=. python3 -m msp_bridge.bench --sim                      # no hardware, simulator
    PYTHONPATH=. python3 -m msp_bridge.bench --port /dev/ttyUSB0        # real flight controller
    PYTHONPATH=. python3 -m msp_bridge.bench --port /dev/ttyUSB0 --stream 5   # + a 5 s pattern
    PYTHONPATH=. python3 -m msp_bridge.bench --port /dev/ttyUSB0 --checklist --report desk_report.md
    PYTHONPATH=. python3 -m msp_bridge.bench --sim --sim-firmware 2026.6 --checklist

--checklist runs the step-by-step desk test of msp_bridge/checklist.py (link, firmware, configuration,
telemetry, override on/off, dead sender, short frame, ARM refusal) and, with --report, writes a Markdown
report without identifiers (no UID, signature, craft name, port serial suffix, date/time).
Step-by-step instructions for a person: docs/betaflight/desk_test.md.

Stick pattern: roll +0.2 (1600), pitch −0.2 (1400), yaw 0 (1500); throttle stays at the neutral-frame value
(profile mask 15: the flight controller's ap_hover_throttle, read over MSP; with mask 11 the pilot keeps it).
Arming from code is impossible: ArmGuard rejects the ARM channel.
Order of the check follows the Betaflight "MSP Companion Computer Control" guide:
  1) the MSP OVERRIDE switch is off → MSP_RC shows the transmitter values;
  2) on → the masked channels show our values, the rest show the transmitter's;
  3) stop the pattern with override on → on 4.5/2025.12 the flight controller HOLDS the last
     values (only the switch returns control to the transmitter); 4) an ARM attempt over MSP has no effect.
"""
from __future__ import annotations

import argparse
import sys
import time

from communication_real_world.device_profile import load_profile
from msp_bridge import messages as M
from msp_bridge.bridge import LinkLost, MspBridge, MspError, MspTimeout
from msp_bridge.checklist import ChecklistOptions, ConsoleOperator, DeskChecklist, SimOperator, redact_port
from msp_bridge.control import OverrideConfig, OverrideConfigError
from msp_bridge.fc_sim import FlightControllerSim, SimConfig
from msp_bridge.transport import LoopbackTransport, SerialTransport, TransportError


def _fmt_rc(rc) -> str:
    if rc is None:
        return "—"
    return (f"roll {rc.roll} pitch {rc.pitch} yaw {rc.yaw} thr {rc.throttle} "
            f"aux {list(rc.aux)[:8]}")


def main(argv=None, out=sys.stdout) -> int:
    ap = argparse.ArgumentParser(description="Bench check of the MSP bridge (without propellers)")
    ap.add_argument("--port", help="serial port, e.g. /dev/ttyUSB0 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim", action="store_true", help="use the flight controller simulator (loopback) instead of a port")
    ap.add_argument("--profile", default="fpv_f405")
    ap.add_argument("--telemetry", type=float, default=2.0, help="seconds of telemetry polling")
    ap.add_argument("--stream", type=float, default=0.0,
                    help="seconds to send the stick pattern via MSP_SET_RAW_RC (0 = do not send)")
    ap.add_argument("--mask", type=int, default=None,
                    help="override mask (default from the profile); must equal msp_override_channels_mask on the FC")
    ap.add_argument("--failsafe-throttle", type=int, default=None,
                    help="throttle of the neutral frame when throttle is in the mask "
                         "(default: the flight controller's ap_hover_throttle, read over MSP)")
    ap.add_argument("--checklist", action="store_true", help="run the step-by-step desk-test checklist")
    ap.add_argument("--report", help="with --checklist: write a Markdown report to this file")
    ap.add_argument("--wait", type=float, default=30.0, help="with --checklist: seconds to wait for each switch flip")
    ap.add_argument("--no-short-frame", action="store_true", help="with --checklist: skip the short-frame step")
    ap.add_argument("--sim-firmware", default="2025.12", choices=("2025.12", "2026.6"),
                    help="with --sim: which Betaflight line the simulator behaves like")
    ap.add_argument("--sim-fc-mask", type=int, default=None,
                    help="with --sim: msp_override_channels_mask of the simulated FC (default = --mask)")
    args = ap.parse_args(argv)

    profile = load_profile(args.profile)
    mask = args.mask if args.mask is not None else int(profile.raw["msp"]["override_mask"])
    sim = None
    if args.sim:
        host, fc = LoopbackTransport.pair()
        sim = FlightControllerSim(fc, SimConfig.for_firmware(args.sim_firmware))
        sim.cfg.msp_override_channels_mask = args.sim_fc_mask if args.sim_fc_mask is not None else mask
        sim.set_mode_range(M.BOX_MSP_OVERRIDE, 5, 1800, 2100)
        transport = host
        print(f"[sim] the author's flight controller simulator (SPBE/SPEEDYBEEF405AIO, {sim.cfg.fc_version_text}) "
              "on loopback", file=out)
    elif args.port:
        try:
            transport = SerialTransport(args.port, args.baud)
        except TransportError as exc:
            print(f"ERROR: {exc}", file=out)
            return 2
    else:
        ap.error("specify --port or --sim")

    bridge = MspBridge(transport, profile=profile)
    if sim is not None:
        bridge.idle_hook = lambda: sim.service()

    def service(_bridge):
        if sim is not None:
            sim.service()
            sim.tick(0.005)

    overrides = {"mask": mask}
    if args.failsafe_throttle is not None:
        overrides["failsafe_throttle_us"] = args.failsafe_throttle

    if args.checklist:
        return _run_checklist(args, bridge, profile, overrides, sim, out)

    try:
        snap = bridge.handshake()
    except (MspTimeout, MspError, LinkLost) as exc:
        print(f"HANDSHAKE ERROR: {exc}. Check the port, the 115200 baud rate and the MSP function on the UART.", file=out)
        return 3

    print(f"Flight controller: {snap.variant} {snap.fc_version.display if snap.fc_version else '?'}, "
          f"MSP API {snap.api.text if snap.api else '?'}, board {snap.board.board_name if snap.board else '?'} "
          f"({snap.board.manufacturer_id if snap.board else '?'}), craft «{snap.craft_name}»", file=out)
    print(f"map {M.rcmap_to_string(snap.rcmap) if snap.rcmap else '?'}; rx_min/max "
          f"{snap.rx_config.rx_min_usec if snap.rx_config else '?'}/{snap.rx_config.rx_max_usec if snap.rx_config else '?'}; "
          f"features {snap.features}", file=out)
    free = [p.name for p in snap.serial_ports if not p.functions]
    msp_ports = [p.name for p in snap.serial_ports if "MSP" in p.functions]
    print(f"Ports with MSP: {msp_ports}; free: {free}", file=out)
    for mr in snap.mode_ranges:
        if mr.is_configured:
            print(f"  mode {mr.box_name:<24} channel {mr.channel_index + 1:>2} (AUX{mr.aux_channel_index + 1}) "
                  f"{mr.start_us}–{mr.end_us}", file=out)

    if snap.hover_throttle_us is not None:
        print(f"Hover throttle (ap_hover_throttle): {snap.hover_throttle_us} µs", file=out)
    try:
        cfg = bridge.override_config(**overrides)
    except OverrideConfigError as exc:
        print(f"CONFIGURATION ERROR: {exc}", file=out)
        bridge.close()
        return 5
    if cfg.is_masked_name("throttle"):
        print(f"Neutral-frame throttle (if the command source stops): {cfg.failsafe_throttle_us} µs", file=out)
    problems = bridge.verify_override_setup(cfg)
    print(f"Bridge mask {cfg.mask} = {cfg.masked_names}, {cfg.rate_hz:g} Hz, {cfg.channel_count} channels", file=out)
    print("IMPORTANT: the flight controller's msp_override_channels_mask cannot be read over MSP — verify in the CLI: get msp_override_channels_mask", file=out)
    for p in problems:
        print("  " + p, file=out)
    if not problems:
        print("  override settings are consistent with the flight controller data", file=out)

    # telemetry
    bridge.run_for(args.telemetry, on_cycle=service)
    s = bridge.snapshot
    print(f"Telemetry over {args.telemetry:g} s: timeouts {bridge.stats['timeouts']}, CRC errors "
          f"{bridge.decoder.stats.checksum_errors}, garbage {bridge.decoder.stats.garbage_bytes} bytes", file=out)
    if s.battery:
        print(f"  battery: {s.battery.cell_count}S {s.battery.voltage_v:.2f} V "
              f"({(s.battery.cell_voltage_v or 0):.2f} V/cell) {s.battery.amperage_a:.1f} A, "
              f"{s.battery.mah_drawn} mAh, state {s.battery.state_name}", file=out)
        payload = bridge.battery_payload()
        if payload is not None:
            print(f"  BatteryStatusPayload: percent {payload.percent} flags 0x{payload.flags:02X}", file=out)
    if s.attitude:
        print(f"  attitude: roll {s.attitude.roll_deg:+.1f}° pitch {s.attitude.pitch_deg:+.1f}° yaw {s.attitude.yaw_deg:.0f}°", file=out)
    if s.altitude:
        print(f"  altitude {s.altitude.altitude_m:.2f} m, variometer {s.altitude.vario_mps:+.2f} m/s", file=out)
    if s.gps:
        print(f"  GPS: fix {s.gps.fix}, satellites {s.gps.num_sat}, speed {s.gps.ground_speed_mps:.1f} m/s"
              + (f", pdop {s.gps.pdop:.2f}" if s.gps.pdop is not None else ""), file=out)
    if s.status:
        print(f"  armed: {s.armed}; modes: {s.active_modes}; arming disable flags: "
              f"{s.status.arming_disable_names(s.api)}; MSP OVERRIDE active: {s.msp_override_active}", file=out)
    print(f"  MSP_RC: {_fmt_rc(s.rc)}", file=out)

    if args.stream > 0:
        if s.armed:
            print("REFUSED: the flight controller is armed — the stick pattern is not sent on the bench", file=out)
            return 4
        if [p for p in problems if p.startswith("ERROR")]:
            print("REFUSED: the override configuration is unsafe — the pattern is not sent", file=out)
            return 5
        ov = bridge.attach_override(cfg, verify=False)
        ov.start()
        print(f"Sending the pattern for {args.stream:g} s (roll 1600, pitch 1400, yaw 1500) at {cfg.rate_hz:g} Hz. "
              f"Toggle MSP OVERRIDE and watch MSP_RC:", file=out)
        start = time.monotonic()
        last_print = 0.0

        def cycle(b):
            nonlocal last_print
            service(b)
            ov.set_sticks(roll=0.2, pitch=-0.2, yaw=0.0)
            if time.monotonic() - last_print >= 0.5:
                last_print = time.monotonic()
                print(f"  t={time.monotonic() - start:4.1f}s override={b.snapshot.msp_override_active} "
                      f"MSP_RC: {_fmt_rc(b.snapshot.rc)} | frames {ov.frames_sent}, "
                      f"{ov.measured_rate_hz():.0f} Hz, armed={b.snapshot.armed}", file=out)
        try:
            bridge.run_for(args.stream, on_cycle=cycle)
        except LinkLost as exc:
            print(f"LINK LOST: {exc}", file=out)
            return 6
        ov.stop(reason="end of the bench check")
        print(f"Sent {ov.frames_sent} frames, acknowledgements {bridge.stats['rc_frames']}, "
              f"blocked by ArmGuard {ov.frames_blocked}. The flight controller holds the last frame until the pilot "
              f"turns MSP OVERRIDE off (4.5/2025.12).", file=out)
    bridge.close()
    return 0


def _run_checklist(args, bridge, profile, overrides, sim, out) -> int:
    def cfg(snapshot):
        return OverrideConfig.from_profile(profile, hover_throttle_us=snapshot.hover_throttle_us, **overrides)
    options = ChecklistOptions(wait_s=args.wait, telemetry_s=max(args.telemetry, 1.0),
                               short_frame=not args.no_short_frame,
                               port_label="simulator" if sim is not None else redact_port(args.port))
    if sim is not None:
        last = {"t": time.monotonic()}

        def service():
            now = time.monotonic()
            sim.service()
            sim.tick(now - last["t"])
            last["t"] = now
        operator = SimOperator(sim)
    else:
        service = None
        operator = ConsoleOperator(out)
    print("DESK TEST — PROPELLERS OFF. The checklist will ask you to flip the MSP OVERRIDE switch; "
          "it never arms the flight controller.", file=out)
    checklist = DeskChecklist(bridge, cfg, options, operator=operator, out=out, service=service)
    checklist.run()
    bridge.close()
    print(f"\nOVERALL: {checklist.overall}", file=out)
    print("Turn MSP OVERRIDE OFF before you unplug anything (on 2025.12 the last frame is held while it is on).",
          file=out)
    if args.report:
        with open(args.report, "w", encoding="utf-8") as fh:
            fh.write(checklist.report_markdown() + "\n")
        print(f"Report written: {args.report}", file=out)
    return {"PASS": 0, "WARN": 0, "SKIP": 0}.get(checklist.overall, 7)


if __name__ == "__main__":
    sys.exit(main())
