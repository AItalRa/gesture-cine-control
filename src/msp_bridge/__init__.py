"""
msp_bridge — an MSP (MultiWii Serial Protocol) bridge to a Betaflight flight controller for the onboard computer.

Contents:
  codec      — MSP v1 / v2 frames (xor, crc8 DVB-S2), a streaming decoder that tolerates garbage
  messages   — message numbers and payload formats (checked against the Betaflight 2025.12 sources), SI units
  transport  — SerialTransport (pyserial, lazy import) and LoopbackTransport (tests/simulator)
  control    — RcOverride: MSP_SET_RAW_RC ≥ 50 Hz, a mask like msp_override_channels_mask,
               stick rate limiters, a command source watchdog, ARM prohibition (ArmGuard)
  fc_sim     — a flight controller simulator that answers MSP (no hardware)
  bridge     — MspBridge: handshake, scheduled telemetry, BatteryStatusPayload, sensor_data
  checklist  — DeskChecklist: the props-off desk test on a real flight controller, report without identifiers
  bench      — command line: python -m msp_bridge.bench (--sim | --port …) [--stream N | --checklist]
Standard library only; pyserial is needed only for a real port.
"""
from msp_bridge.codec import (MSP_V1, MSP_V2_NATIVE, MSP_V2_OVER_V1, DIR_ERROR, DIR_REQUEST, DIR_RESPONSE,
                              MspCodecError, MspDecoder, MspFrame, crc8_dvb_s2, crc8_dvb_s2_update,
                              decode_all, encode, encode_v1, encode_v2, encode_v2_over_v1, xor_checksum)
from msp_bridge import messages
from msp_bridge.transport import (LoopbackTransport, SerialTransport, Transport, TransportError,
                                  make_bit_flipper, make_byte_dropper)
from msp_bridge.control import (ArmAttemptError, ArmGuard, ChannelMap, OverrideConfig, OverrideConfigError,
                                RcOverride, SlewLimiter, LOSS_NEUTRAL_HOLD, LOSS_STOP,
                                STATE_IDLE, STATE_SOURCE_LOST, STATE_STOPPED, STATE_STREAMING)
from msp_bridge.fc_sim import FlightControllerSim, SimConfig, SimBattery, SimGps, AUTHOR_AUX_LINES
from msp_bridge.bridge import (MspBridge, MspError, MspTimeout, LinkLost, TelemetrySnapshot, DEFAULT_SCHEDULE_HZ,
                               MSP_COMMANDS_PER_SECOND_PER_PORT)
from msp_bridge.checklist import ChecklistOptions, DeskChecklist, StepResult, redact_port

__all__ = [name for name in dir() if not name.startswith("_")]
