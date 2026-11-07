"""
Tests for Neo mode (controller-free flight) and the SBUS decoder.
Run: cd src && PYTHONPATH=. python3 tests/test_neo_mode.py
"""
import sys, os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import random
import unittest

from onboard import sbus
from onboard.neo_mode import (ARM_REQUEST, ARMING, COUNTDOWN, FLYING, KILLED, LANDED, LANDING, PILOT, SAFE,
                              TAKEOFF, CH_THROTTLE, Inputs, NeoConfig, NeoSequencer, US_MAX, US_MIN)
from onboard.sbus import PilotInput

CFG = NeoConfig(enabled=True)


def good(now, **kw):
    base = dict(now=now, person_distance_m=3.0, fc_api=(1, 48), fc_armed=False, telemetry_age_s=0.05,
                altitude_m=0.0, altitude_age_s=0.05, cell_v=4.0)
    base.update(kw)
    return Inputs(**base)


def armed_bit(out, cfg=CFG):
    return out.channels_us[cfg.arm_ch] == US_MAX


class Flight:
    """A tiny world: FC arms when asked, altitude follows throttle around hover."""

    def __init__(self, cfg=CFG):
        self.seq = NeoSequencer(cfg)
        self.cfg = cfg
        self.t = 0.0
        self.alt = 0.0
        self.fc_armed = False
        self.out = None

    def step(self, dt=0.04, **kw):
        self.t += dt
        kw.setdefault("fc_armed", self.fc_armed)
        kw.setdefault("altitude_m", self.alt)
        self.out = self.seq.step(good(self.t, **kw))
        self.fc_armed = armed_bit(self.out, self.cfg) if self.out.state != PILOT else self.fc_armed
        if self.fc_armed:
            climb = (self.out.channels_us[CH_THROTTLE] - self.cfg.hover_throttle_us) / self.cfg.throttle_per_mps
            self.alt = max(0.0, self.alt + climb * dt)
        else:
            self.alt = 0.0
        return self.out

    def run(self, seconds, **kw):
        end = self.t + seconds
        while self.t < end:
            self.step(**kw)
        return self.out

    def takeoff(self):
        self.step(gesture="COMMAND_READY")
        self.step(gesture="TAKEOFF")
        assert self.seq.state == COUNTDOWN, self.seq.reason
        self.run(self.cfg.countdown_s + self.cfg.spinup_s + 0.3)
        self.run(self.cfg.takeoff_timeout_s - 1.0)
        return self.out


class TestSbus(unittest.TestCase):
    def test_roundtrip_and_mapping(self):
        raw = [random.Random(1).randrange(0, 2048) for _ in range(16)]
        f = sbus.decode(sbus.encode(raw, sbus.FLAG_FAILSAFE))
        self.assertEqual(f.raw, raw)
        self.assertTrue(f.failsafe)
        self.assertEqual(sbus.raw_to_us(192), 1000)
        self.assertEqual(sbus.raw_to_us(992), 1500)
        self.assertEqual(sbus.raw_to_us(1792), 2000)
        for us in (1000, 1234, 1500, 1789, 2000):
            self.assertLessEqual(abs(sbus.raw_to_us(sbus.us_to_raw(us)) - us), 1)

    def test_bit_layout_first_channels(self):
        f = bytearray(sbus.encode([0] * 16))
        f[1], f[2] = 0xFF, 0x07          # ch1 = 0x7FF, nothing in ch2
        self.assertEqual(sbus.decode(bytes(f)).raw[:2], [0x7FF, 0])

    def test_parser_resyncs_after_garbage(self):
        p = sbus.SbusParser()
        good_frame = sbus.encode([992] * 16)
        frames = p.feed(b"\x0f\x01\x02" + good_frame[:10])
        frames += p.feed(good_frame[10:] + good_frame)
        self.assertEqual(len(frames), 2)
        self.assertTrue(all(fr.raw == [992] * 16 for fr in frames))

    def test_rejects_bad_frames(self):
        with self.assertRaises(ValueError):
            sbus.decode(b"\x00" * 25)
        with self.assertRaises(ValueError):
            sbus.encode([0] * 15)


class TestNeverArmsByItself(unittest.TestCase):
    def test_disabled_by_default(self):
        seq = NeoSequencer(NeoConfig())
        for k in range(50):
            out = seq.step(good(k * 0.1, gesture="COMMAND_READY" if k % 2 else "TAKEOFF", app="TAKEOFF"))
            self.assertFalse(armed_bit(out))
            self.assertEqual(out.channels_us[CH_THROTTLE], US_MIN)
        self.assertEqual(seq.state, SAFE)

    def test_no_timer_arming(self):
        seq = NeoSequencer(CFG)
        for k in range(3000):            # 2 minutes of powered, idle, healthy telemetry
            out = seq.step(good(k * 0.04))
            self.assertFalse(armed_bit(out))
        self.assertEqual(seq.state, SAFE)

    def test_takeoff_without_command_ready_is_ignored(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="TAKEOFF"))
        self.assertEqual(seq.state, SAFE)

    def test_confirmation_window_expires(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY"))
        self.assertEqual(seq.state, ARM_REQUEST)
        seq.step(good(CFG.confirm_window_s + 0.1, gesture="TAKEOFF"))
        self.assertEqual(seq.state, SAFE)

    def test_random_inputs_never_arm_outside_the_sequence(self):
        rng = random.Random(7)
        for seed in range(5):
            seq = NeoSequencer(CFG)
            t = 0.0
            for _ in range(2000):
                t += 0.04
                i = good(t, gesture=rng.choice([None, None, "COMMAND_READY", "TAKEOFF", "LAND"]),
                         person_distance_m=rng.choice([None, 1.0, 1.9, 2.5, 4.0]),
                         cell_v=rng.choice([3.4, 3.6, 3.9]), fc_api=rng.choice([(1, 47), (1, 48)]),
                         fc_armed=False)
                out = seq.step(i)
                if armed_bit(out):
                    self.assertIn(seq.state, (ARMING,))
                    ok, why = seq.preflight(i)
                    self.assertTrue(ok, why)


class TestPreflight(unittest.TestCase):
    def check_refused(self, **bad):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY"))
        seq.step(good(0.1, gesture="TAKEOFF", **bad))
        self.assertEqual(seq.state, SAFE, bad)
        return seq.reason

    def test_person_closer_than_two_metres(self):
        self.assertIn("2.0 m", self.check_refused(person_distance_m=1.9))

    def test_no_person(self):
        self.check_refused(person_distance_m=None)

    def test_old_betaflight(self):
        self.assertIn("2026.6", self.check_refused(fc_api=(1, 47)))

    def test_low_battery(self):
        self.check_refused(cell_v=3.6)

    def test_no_altitude(self):
        self.check_refused(altitude_m=None)
        self.check_refused(altitude_age_s=1.0)

    def test_stale_telemetry(self):
        self.check_refused(telemetry_age_s=2.0)

    def test_person_walks_in_during_countdown(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY"))
        seq.step(good(0.1, gesture="TAKEOFF"))
        self.assertEqual(seq.state, COUNTDOWN)
        out = seq.step(good(1.0, person_distance_m=1.5))
        self.assertEqual(seq.state, SAFE)
        self.assertFalse(armed_bit(out))

    def test_land_gesture_cancels_countdown(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY"))
        seq.step(good(0.1, gesture="TAKEOFF"))
        seq.step(good(0.5, gesture="LAND"))
        self.assertEqual(seq.state, SAFE)


class TestFlight(unittest.TestCase):
    def test_full_flight(self):
        f = Flight()
        f.takeoff()
        self.assertEqual(f.seq.state, FLYING)
        self.assertAlmostEqual(f.alt, CFG.takeoff_height_m, delta=0.15)
        self.assertLessEqual(f.alt, CFG.max_height_m)
        f.run(5.0)
        self.assertEqual(f.seq.state, FLYING)
        f.step(gesture="LAND")
        self.assertEqual(f.seq.state, LANDING)
        f.run(CFG.takeoff_height_m / CFG.land_rate_mps + 3.0)
        self.assertEqual(f.seq.state, SAFE)
        self.assertFalse(f.fc_armed)
        self.assertEqual(f.alt, 0.0)

    def test_climb_rate_is_minimal(self):
        f = Flight()
        f.step(gesture="COMMAND_READY"); f.step(gesture="TAKEOFF")
        last = 0.0
        while f.t < 12.0:
            f.step()
            self.assertLessEqual(f.alt - last, CFG.climb_rate_mps * 0.04 + 1e-9)
            last = f.alt

    def test_fc_refuses_to_arm(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY"))
        seq.step(good(0.1, gesture="TAKEOFF"))
        t = 0.1
        while t < 0.1 + CFG.countdown_s + CFG.arm_verify_s + 0.5:
            t += 0.04
            seq.step(good(t, fc_armed=False))
        self.assertEqual(seq.state, SAFE)
        self.assertIn("did not arm", seq.reason)

    def test_person_lost_lands(self):
        f = Flight(); f.takeoff()
        f.run(CFG.person_lost_land_s + 0.5, person_distance_m=None)
        self.assertIn(f.seq.state, (LANDING, LANDED, SAFE))
        self.assertTrue(any("person lost" in e[2] for e in f.seq.events))

    def test_battery_low_lands(self):
        f = Flight(); f.takeoff()
        f.step(cell_v=3.4)
        self.assertEqual(f.seq.state, LANDING)

    def test_altitude_lost_lands_open_loop_then_disarms(self):
        f = Flight(); f.takeoff()
        f.step(altitude_m=None, altitude_age_s=None)
        self.assertEqual(f.seq.state, LANDING)
        f.run(CFG.land_timeout_s + CFG.disarm_after_landed_s + 0.5, altitude_m=None, altitude_age_s=None)
        self.assertEqual(f.seq.state, SAFE)

    def test_kill_cuts_motors_at_once(self):
        f = Flight(); f.takeoff()
        out = f.step(app="KILL")
        self.assertEqual(out.state, KILLED)
        self.assertFalse(armed_bit(out))
        self.assertEqual(out.channels_us[CH_THROTTLE], US_MIN)
        f.run(1.0)
        self.assertEqual(f.seq.state, SAFE)

    def test_attitude_is_capped(self):
        f = Flight(); f.takeoff()
        out = f.step(attitude=(1.0, -1.0, 1.0))
        lim = int(500 * CFG.max_attitude)
        self.assertEqual(out.channels_us[0], 1500 + lim)
        self.assertEqual(out.channels_us[1], 1500 - lim)
        self.assertLessEqual(max(out.channels_us[CH_THROTTLE] for _ in [0]), CFG.throttle_max_us)


class TestPilotOverride(unittest.TestCase):
    def pilot(self, switch_us, arm_us=US_MAX, failsafe=False):
        ch = [1500] * 16
        ch[CFG.pilot_override_ch] = switch_us
        ch[CFG.arm_ch] = arm_us
        return PilotInput(ch, failsafe)

    def test_pilot_takes_everything(self):
        f = Flight(); f.takeoff()
        out = f.step(pilot=self.pilot(2000))
        self.assertEqual(out.state, PILOT)
        self.assertEqual(out.channels_us, self.pilot(2000).channels_us[:8])

    def test_pilot_link_lost_while_flying_lands(self):
        f = Flight(); f.takeoff()
        f.step(pilot=self.pilot(2000))
        f.step(pilot=PilotInput(None))
        self.assertEqual(f.seq.state, LANDING)

    def test_failsafe_flag_is_not_a_pilot(self):
        f = Flight(); f.takeoff()
        f.step(pilot=self.pilot(2000, failsafe=True))
        self.assertEqual(f.seq.state, FLYING)

    def test_override_switch_on_blocks_takeoff(self):
        seq = NeoSequencer(CFG)
        seq.step(good(0.0, gesture="COMMAND_READY", pilot=self.pilot(1000)))
        seq.step(good(0.1, gesture="TAKEOFF", pilot=self.pilot(1000)))
        self.assertEqual(seq.state, COUNTDOWN)       # switch off: pilot present but not overriding


if __name__ == "__main__":
    unittest.main(verbosity=2)
