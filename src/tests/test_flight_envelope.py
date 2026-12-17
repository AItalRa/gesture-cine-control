"""Flight envelope (simulator/envelope.py) and its point-mass simulator (simulator/envelope_sim.py).

Checks: the physics helpers against the published numbers they come from, the internal consistency of the limits
(standoff, FOLLOW distance, ORBIT in the room, altitude), the safety filter on its own, and every scenario of every
envelope (indoor/outdoor × path A/B): the drone never comes closer than d_min to the person by its own motion and
never leaves the room keep-out. Scenarios that document a known limit (a person faster than the design speed, a
person who corners the drone, plain Angle mode without position hold) assert that limit instead.
The document table (docs/research/flight_envelope.md) must equal limits_table_markdown().

Standard library only (works under pytest and as a script):  cd src && PYTHONPATH=. python3 tests/test_flight_envelope.py
"""
import math
import os
import sys
import unittest

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from simulator import envelope as E
from simulator import envelope_sim as S
from simulator.envelope import (
    BEE25_O4PRO_4S650, CONFIG_A_PATH_B_3S, ENVELOPES, INDOOR_A, INDOOR_B, OUTDOOR_A, OUTDOOR_B,
    PAVO20_PRO_II_O4PRO_3S, SafetyFilter,
)

DOC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "research", "flight_envelope.md"))
TOL = 0.02   # m

# Scenarios whose job is to show a limit, not a guarantee (see the document, "What is dangerous").
DOCUMENTS_A_LIMIT = {"person_approaches_fast", "person_corners_drone", "command_loss_angle_mode"}
# The person keeps walking while the drone is frozen by the command loss: only the drone's own motion is guaranteed.
PERSON_MOVES_TO_FROZEN_DRONE = {"command_loss_follow"}

_CACHE = {}


def run(name, env, seed=1):
    key = (name, env.name, seed)
    if key not in _CACHE:
        _CACHE[key] = S.scenario(name, env, seed)
    return _CACHE[key]


def swept_angle(res, centre):
    total, prev = 0.0, None
    for _, x, y, _, mode in res.trace:
        if mode != "ORBIT":
            prev = None
            continue
        a = math.atan2(y - centre[1], x - centre[0])
        if prev is not None:
            d = (a - prev + math.pi) % (2 * math.pi) - math.pi
            total += d
        prev = a
    return abs(total)


class TestAirframePhysics(unittest.TestCase):
    def test_thrust_exponent_fits_the_table(self):
        n = E.THRUST_EXPONENT
        self.assertTrue(1.45 < n < 1.65, n)
        for thr, grams in E.LAVA1104_TABLE:
            self.assertAlmostEqual(234.0 * thr ** n, grams, delta=0.06 * grams)

    def test_pavo20_matches_published_twr_and_hover(self):
        # BetaFPV states 6.23:1 for the Pavo20 Pro II with O4 Pro (UNVERIFIED listing): 4 × 234 g / 150.9 g
        self.assertAlmostEqual(PAVO20_PRO_II_O4PRO_3S.twr(), 6.2, delta=0.05)
        # reviews: hover "around 28 %" (4S) and "about 39 %" (3S, O4 Pro, 680 mAh) — our estimate must sit in between
        hover = PAVO20_PRO_II_O4PRO_3S.hover_throttle()
        self.assertTrue(0.27 <= hover <= 0.39, hover)
        self.assertGreater(PAVO20_PRO_II_O4PRO_3S.hover_throttle(E.CELL_CRITICAL_V), hover)

    def test_throttle_reserve_at_the_end_of_the_battery(self):
        for env in ENVELOPES.values():
            rep = env.throttle_report()
            self.assertLess(rep["manoeuvre_critical"], 0.6, env.name)          # ≥ 40 % throttle left
            self.assertGreater(rep["max_level_tilt_critical"], 2.5 * env.tilt_cmd_deg, env.name)
            self.assertGreater(rep["twr_critical"], 3.0, env.name)

    def test_heavier_onboard_config_and_bee25(self):
        self.assertLess(CONFIG_A_PATH_B_3S.twr(), PAVO20_PRO_II_O4PRO_3S.twr())
        self.assertIsNone(BEE25_O4PRO_4S650.twr())                           # no published thrust table
        self.assertIsNone(BEE25_O4PRO_4S650.hover_throttle())
        self.assertGreater(BEE25_O4PRO_4S650.mass_kg, 0.200)                # outside the 150-200 g target
        for af in (PAVO20_PRO_II_O4PRO_3S, CONFIG_A_PATH_B_3S):
            self.assertTrue(0.150 <= af.mass_kg <= 0.200, af.name)

    def test_descent_speed_far_below_vortex_ring_onset(self):
        vi = PAVO20_PRO_II_O4PRO_3S.induced_velocity()
        self.assertAlmostEqual(vi, 7.85, delta=0.1)
        for env in ENVELOPES.values():
            self.assertLessEqual(env.v_down, 0.25 * vi, env.name)


class TestBattery(unittest.TestCase):
    def test_pack_thresholds(self):
        self.assertEqual(E.pack_thresholds(2), {"full": 8.4, "start_dangerous": 7.4, "warning": 7.0, "critical": 6.6})
        self.assertEqual(E.pack_thresholds(3, "LiHV"), {"full": 13.05, "start_dangerous": 11.1, "warning": 10.5,
                                                        "critical": 9.9})
        self.assertEqual(E.pack_thresholds(4), {"full": 16.8, "start_dangerous": 14.8, "warning": 14.0, "critical": 13.2})

    def test_levels(self):
        self.assertEqual(E.battery_state(4.0), E.BATTERY_OK)
        self.assertEqual(E.battery_state(3.65), E.BATTERY_NO_NEW_DANGEROUS)
        self.assertEqual(E.battery_state(3.5), E.BATTERY_WARNING)
        self.assertEqual(E.battery_state(3.3), E.BATTERY_CRITICAL)
        self.assertEqual(E.battery_state(None), E.BATTERY_WARNING)    # no telemetry: no dangerous modes

    def test_video_unit_supply(self):
        self.assertFalse(E.video_unit_supply_ok(2, "LiPo", "O4_PRO")[0])   # 7.0 V warning < 7.4 V minimum
        self.assertTrue(E.video_unit_supply_ok(3, "LiHV", "O4_PRO")[0])
        self.assertTrue(E.video_unit_supply_ok(4, "LiPo", "O4_PRO")[0])
        self.assertFalse(E.video_unit_supply_ok(4, "LiPo", "O4")[0])       # 16.8 V > 13.2 V
        self.assertTrue(E.video_unit_supply_ok(3, "LiHV", "O4")[0])


class TestEnvelopeConsistency(unittest.TestCase):
    def test_stop_distance_and_allowed_speed_are_inverse(self):
        for env in ENVELOPES.values():
            for v in (0.1, 0.5, 1.0, env.v_max_h):
                self.assertAlmostEqual(env.allowed_speed(env.stop_distance(v)), v, places=9)
                self.assertAlmostEqual(env.allowed_vertical_speed(env.vertical_stop_distance(v)), v, places=9)
            self.assertEqual(env.allowed_speed(-0.1), 0.0)

    def test_formula_is_conservative_against_the_simulator(self):
        for env in ENVELOPES.values():
            for v in (0.3, 0.6, 1.0, env.v_max_h):
                sim = S.stopping_distance_sim(env, v)
                no_hold = env.stop_distance(v) - v * env.command_hold_s
                self.assertLessEqual(sim, no_hold + 1e-6, (env.name, v))
                self.assertGreater(sim, 0.5 * no_hold, (env.name, v))       # but not absurdly conservative

    def test_person_distances(self):
        for env in ENVELOPES.values():
            # arm span ≈ stature: a 1.75 m person reaches ≈ 0.88 m from the body axis
            self.assertGreaterEqual(env.d_min, 0.88 + env.airframe.radius_m)
            self.assertGreaterEqual(env.standoff, env.d_min + env.gap_loss(env.person_speed_design) - 1e-9)
            self.assertLessEqual(env.standoff, env.d_min + env.gap_loss(env.person_speed_design) + 0.1)
            self.assertGreaterEqual(env.follow_distance, env.d_min + env.stop_distance(env.follow_speed_max) - 1e-9)
            self.assertGreaterEqual(env.follow_distance, env.standoff)

    def test_indoor_orbit_fits_the_room_even_if_commands_stop(self):
        centre = S.ROOM_CENTRE
        for env in (INDOOR_A, INDOOR_B):
            fits, r, v = env.orbit_fits(centre)
            self.assertTrue(fits)
            self.assertLessEqual(math.hypot(r, env.stop_distance(v)), env.wall_space(centre) + 1e-9)
            self.assertLessEqual(v * v / r, env.a_brake / 2 + 1e-9)
            self.assertLessEqual(math.degrees(v / r), env.orbit_rate_max_dps + 1e-9)
            self.assertFalse(env.orbit_fits((1.0, 1.2))[0])             # off-centre: no room
            self.assertEqual(env.orbit_speed_max(env.wall_space(centre) + 0.1, centre), 0.0)

    def test_outdoor_orbit_limits(self):
        for env in (OUTDOOR_A, OUTDOOR_B):
            for r in (env.orbit_r_min, 6.0, env.orbit_r_max_outdoor):
                v = env.orbit_speed_max(r)
                self.assertLessEqual(v, env.v_max_h)
                self.assertLessEqual(math.degrees(v / r), env.orbit_rate_max_dps + 1e-9)
                self.assertLessEqual(v * v / r, env.a_brake / 2 + 1e-9)

    def test_altitude(self):
        for env in (INDOOR_A, INDOOR_B):
            self.assertEqual(env.z_max, env.room.ceiling - env.ceiling_margin)
            self.assertLess(env.orbit_z[1], env.z_max)
            self.assertLessEqual(env.drony_z_max, env.z_max)
        for env in (OUTDOOR_A, OUTDOOR_B):
            self.assertEqual(env.rocket_top, 30.0)

    def test_path_b_is_not_slower_than_path_a(self):
        self.assertLessEqual(INDOOR_B.path.design_s, INDOOR_A.path.design_s)
        self.assertLessEqual(INDOOR_B.stop_distance(1.0), INDOOR_A.stop_distance(1.0))

    def test_motion_limits_adapter_is_never_looser(self):
        from simulator.motion_limits import NEO2_NEAR_PERSON
        for env in ENVELOPES.values():
            ml = E.as_motion_limits(env)
            for key in ("v_horizontal", "v_vertical", "a_horizontal", "a_vertical", "yaw_rate_dps", "body_tilt_deg"):
                self.assertLessEqual(getattr(ml, key), getattr(NEO2_NEAR_PERSON, key), key)
            self.assertLessEqual(ml.v_horizontal, env.v_max_h)
            self.assertLessEqual(ml.body_tilt_deg, env.tilt_cmd_deg)

    def test_bridge_overrides(self):
        self.assertEqual(E.stick_fraction_for_tilt(15, 20), 0.75)
        self.assertEqual(E.stick_fraction_for_tilt(30, 20), 1.0)
        self.assertEqual(E.bridge_overrides(INDOOR_A), {"roll_pitch_limit": 0.75, "source_timeout_s": 0.25})
        # the bridge's current roll/pitch slew of 1000 µs/s at angle_limit 20 → 40 deg/s: 15 deg in 0.375 s ≤ ramp
        self.assertLessEqual(15.0 / E.tilt_rate_dps(1000.0, 20), INDOOR_A.tilt_ramp_s)

    def test_document_table_is_generated_from_the_code(self):
        with open(DOC, encoding="utf-8") as fh:
            text = fh.read()
        self.assertIn(E.limits_table_markdown(), text,
                      "regenerate the table: cd src && python3 -m simulator.envelope")


class TestSafetyFilter(unittest.TestCase):
    def setUp(self):
        self.f = SafetyFilter(INDOOR_A)

    def test_free_space_passes_through_with_caps(self):
        out = self.f.filter((2.0, 2.5, 1.5), (0.3, -0.2, 0.1))
        self.assertAlmostEqual(out[0], 0.3, places=6)
        self.assertAlmostEqual(out[1], -0.2, places=6)
        self.assertAlmostEqual(out[2], 0.1, places=6)
        out = self.f.filter((2.0, 2.5, 1.5), (5.0, 0.0, 3.0))
        self.assertAlmostEqual(math.hypot(out[0], out[1]), INDOOR_A.v_max_h, places=6)
        self.assertLessEqual(out[2], INDOOR_A.v_up + 1e-9)

    def test_wall_and_ceiling(self):
        k = INDOOR_A.keep_out
        out = self.f.filter((4.0 - k, 2.5, 1.5), (1.0, 0.5, 0.0))
        self.assertLessEqual(out[0], 1e-6)                 # nothing further toward the wall
        self.assertGreater(out[1], 0.3)                     # sliding along it is fine
        out = self.f.filter((4.0 - k + 0.1, 2.5, 1.5), (0.0, 0.0, 0.0))
        self.assertLess(out[0], 0.0)                        # inside the keep-out: back out
        out = self.f.filter((2.0, 2.5, INDOOR_A.z_max), (0.0, 0.0, 0.5))
        self.assertLessEqual(out[2], 1e-6)
        out = self.f.filter((2.0, 2.5, INDOOR_A.z_min), (0.0, 0.0, -0.5))
        self.assertGreaterEqual(out[2], -1e-6)
        out = self.f.filter((2.0, 2.5, 0.3), (0.0, 0.0, -0.5), landing=True)
        self.assertAlmostEqual(out[2], -INDOOR_A.land_speed, places=6)

    def test_person(self):
        p, person = (2.0, 1.0, 1.5), (2.0, 1.0 + INDOOR_A.d_min)
        out = self.f.filter(p, (0.0, 1.0, 0.0), person)
        self.assertLessEqual(out[1], 1e-6)                  # no closing at d_min
        out = self.f.filter((2.0, 1.5, 1.5), (0.0, 0.0, 0.0), (2.0, 1.5 + INDOOR_A.standoff - 0.3), (0.0, -0.5))
        self.assertLess(out[1], -0.2)                       # the person walks in: retreat
        out = self.f.filter((2.0, 1.5, 1.5), (0.0, 0.0, 0.0), (2.0, 1.5 + INDOOR_A.standoff - 0.3), (0.5, 0.0))
        self.assertLess(out[1], -0.1)                       # passing by: may turn toward the drone, keep away
        self.assertTrue(self.f.info.active)

    def test_cornered_keeps_the_walls(self):
        k = INDOOR_A.keep_out
        p = (k, k, 1.5)
        out = self.f.filter(p, (0.0, 0.0, 0.0), (k + 0.5, k + 0.5), (-1.0, -1.0))
        self.assertTrue(self.f.info.cornered)
        self.assertGreaterEqual(out[0], -1e-6)
        self.assertGreaterEqual(out[1], -1e-6)


class TestScenarios(unittest.TestCase):
    def check_envelope(self, env, name, res):
        tag = f"{env.name}/{name}"
        if name in PERSON_MOVES_TO_FROZEN_DRONE:
            self.assertLessEqual(res.max_drone_closing_inside, 0.05, tag)
        elif name not in DOCUMENTS_A_LIMIT:
            self.assertGreaterEqual(res.min_person_dist, env.d_min - TOL, tag)
            self.assertLessEqual(res.max_drone_closing_inside, 0.05, tag)
        if env.room is not None and name != "command_loss_angle_mode":
            self.assertGreaterEqual(res.min_wall_clearance, env.wall_margin - 0.1, tag)
            self.assertGreaterEqual(res.min_ceiling_clearance, env.ceiling_margin - 0.1, tag)
        self.assertLessEqual(res.max_z, env.z_max + 0.1, tag)

    def test_every_scenario_stays_in_the_envelope(self):
        for env in ENVELOPES.values():
            for name in S.SCENARIOS:
                with self.subTest(env=env.name, scenario=name):
                    self.check_envelope(env, name, run(name, env))

    def test_false_gestures_several_seeds(self):
        """Random mode requests while the person walks around. Outdoors the guarantee is unconditional; indoors a
        person who walks the drone into a wall/corner can break d_min (the room is finite) — then the drone must not
        close in by itself, must keep the walls, and lands (cornered policy)."""
        for env in ENVELOPES.values():
            for seed in (2, 3, 4, 5, 6):
                with self.subTest(env=env.name, seed=seed):
                    res = run("false_gestures", env, seed)
                    self.assertGreater(len(res.modes_seen()), 1)
                    if env.room is None or not res.cornered:
                        self.check_envelope(env, "false_gestures", res)
                    else:
                        self.check_envelope(env, "person_corners_drone", res)
                        self.assertLessEqual(res.max_drone_closing_inside, 0.15)
                        if res.min_person_dist < env.d_min - TOL:
                            self.assertTrue(any(e.detail.startswith("cornered") for e in res.events))

    def test_portrait_reaches_the_standoff(self):
        for env in ENVELOPES.values():
            res = run("hover_portrait", env)
            d = math.hypot(res.final_p[0] - (2.0 if env.room else 0.0), res.final_p[1] - (2.5 if env.room else 0.0))
            self.assertAlmostEqual(d, env.standoff, delta=0.1, msg=env.name)

    def test_orbit_goes_round(self):
        for env in ENVELOPES.values():
            res = run("orbit", env)
            self.assertEqual(res.final_mode, "ORBIT")
            centre = S.ROOM_CENTRE if env.room else (0.0, 0.0)
            fits, r, v = env.orbit_fits(centre) if env.room else (True, env.orbit_r_min, env.orbit_speed_max(env.orbit_r_min))
            expected = v / r * 39.0
            self.assertGreater(swept_angle(res, centre), 0.8 * expected, env.name)

    def test_orbit_admission(self):
        for env in (INDOOR_A, INDOOR_B):
            res = run("orbit_off_centre", env)
            self.assertEqual([m for _, m, _ in res.refused], ["ORBIT"])
        for env in (OUTDOOR_A, OUTDOOR_B):
            self.assertEqual(run("orbit_off_centre", env).refused, [])

    def test_rocket(self):
        for env in ENVELOPES.values():
            res = run("rocket", env)
            self.assertGreaterEqual(res.max_z, env.rocket_top - 0.15, env.name)
            self.assertAlmostEqual(res.final_p[2], 1.5, delta=0.1, msg=env.name)
            self.assertEqual(res.final_mode, "HOVER")

    def test_drony(self):
        for env in ENVELOPES.values():
            res = run("drony", env)
            centre = S.ROOM_CENTRE if env.room else (0.0, 0.0)
            d = math.hypot(res.final_p[0] - centre[0], res.final_p[1] - centre[1])
            if env.room is None:
                self.assertAlmostEqual(d, env.drony_distance_max, delta=0.2)
            else:   # the room stops it before 2.5 m: the keep-out of the wall behind
                self.assertAlmostEqual(d, centre[1] - env.keep_out, delta=0.1)
            self.assertLessEqual(res.max_z, env.drony_z_max + 0.3)

    def test_follow_keeps_distance(self):
        for env in ENVELOPES.values():
            res = run("follow_walk", env)
            self.assertEqual(res.final_mode, "FOLLOW")
            self.assertLessEqual(res.max_speed_h, env.follow_speed_max * 1.1 + 0.05, env.name)

    def test_person_walks_at_the_drone(self):
        for env in ENVELOPES.values():
            res = run("person_approaches", env)
            self.assertFalse(res.cornered, env.name)
            self.assertGreaterEqual(res.min_person_dist, env.d_min - TOL, env.name)

    def test_faster_person_breaks_d_min_but_drone_does_not_close(self):
        for env in ENVELOPES.values():
            res = run("person_approaches_fast", env)
            self.assertLess(res.min_person_dist, env.d_min, env.name)          # the documented limit
            self.assertGreater(res.min_person_dist, 0.5 * env.d_min, env.name)
            self.assertLessEqual(res.max_drone_closing_inside, 0.05, env.name)

    def test_cornered_indoors(self):
        for env in (INDOOR_A, INDOOR_B):
            res = run("person_corners_drone", env)
            self.assertTrue(res.cornered)
            self.assertLess(res.min_person_dist, env.d_min)          # a room is finite: documented danger
            self.assertLessEqual(res.max_drone_closing_inside, 0.1)
            self.assertTrue(res.landed)                              # cornered policy: land
            self.assertTrue(any(e.detail.startswith("cornered") for e in res.events))
        for env in (OUTDOOR_A, OUTDOOR_B):
            self.assertGreaterEqual(run("person_corners_drone", env).min_person_dist, env.d_min - TOL)

    def test_person_lost_hover_then_land(self):
        for env in ENVELOPES.values():
            res = run("person_lost", env)
            self.assertTrue(res.landed, env.name)
            kinds = [e.kind + " " + e.detail for e in res.events]
            self.assertTrue(any("person lost" in k for k in kinds))
            land = [e.t for e in res.events if e.detail == "person lost too long"]
            self.assertTrue(land)
            self.assertGreaterEqual(land[0], 3.0 + env.person_lost_land_s - 0.1)

    def test_command_loss_poshold_stops(self):
        for env in ENVELOPES.values():
            res = run("command_loss", env)
            after = [(t, x, y) for t, x, y, _, _ in res.trace if t >= 8.0]
            travel = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(after, after[1:]))
            v_orbit = env.orbit_fits(S.ROOM_CENTRE)[2] if env.room else env.orbit_speed_max(env.orbit_r_min)
            self.assertLessEqual(travel, env.stop_distance(v_orbit) + 0.05, env.name)
            last = after[-10:]
            self.assertLess(math.hypot(last[-1][1] - last[0][1], last[-1][2] - last[0][2]), 0.01)

    def test_command_loss_in_angle_mode_is_dangerous_indoors(self):
        for env in (INDOOR_A, INDOOR_B):
            res = run("command_loss_angle_mode", env)
            self.assertLess(res.min_person_dist, env.d_min)
            self.assertGreater(S.coast_distance(env.v_max_h), env.room.size_y)   # drag alone does not stop it in a room

    def test_low_battery(self):
        for env in ENVELOPES.values():
            res = run("low_battery", env)
            self.assertIn("ROCKET", [m for _, m, _ in res.refused])
            details = [e.detail for e in res.events]
            self.assertIn("battery WARNING", details)
            self.assertTrue(res.landed, env.name)
            # warning at 3.5 V/cell: t = (3.9 − 3.5)/0.65·60 ≈ 36.9 s; ORBIT must stop then
            stop = [e.t for e in res.events if e.detail == "battery WARNING"][0]
            self.assertAlmostEqual(stop, 36.9, delta=0.5)

    def test_no_battery_telemetry_blocks_dangerous_modes(self):
        for env in ENVELOPES.values():
            self.assertEqual([m for _, m, _ in run("no_battery_telemetry", env).refused], ["ORBIT"])

    def test_sit_down_lands(self):
        for env in ENVELOPES.values():
            res = run("sit_down", env)
            self.assertTrue(res.landed, env.name)
            self.assertEqual(res.final_mode, "LANDED")


if __name__ == "__main__":
    unittest.main()
