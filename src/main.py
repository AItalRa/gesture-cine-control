import sys
import os
import numpy as np
import time

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '.')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), 'simulator')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), 'mobile_app')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), 'communication_real_world')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), 'hardware_interface')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), 'vision_engine')))

from simulator.drone import Drone
from simulator.control import PIDController
from simulator.physics import MASS, G
from mobile_app.core.app_manager import MobileAppManager
from simulator.cinematography import CinematicController, CompositionAnalyzer, look_at_yaw
from simulator.motion_limits import NEO2_NEAR_PERSON
from simulator.framing import PortraitPlanner, SHOTS, MIN_SAFE_DISTANCE_M, PORTRAIT_MIN_DISTANCE_M, NEO2_CAMERA_4_3


def demo_composition_row(analyzer, target_pos, drone_pos):
    """Camera heading "look at the target" and the rule-of-thirds score for a demo table row.

    Heading is look_at_yaw (ψ = atan2(dx, dy), the CompositionAnalyzer convention). Until 2026-11-01 this used
    np.arctan2(dy, dx) — the mathematical angle from +X, because of which the score dropped to 0.000 on the sweep
    (see the docstring of simulator/cinematography.py and tests/test_cinematography.py).
    """
    yaw = look_at_yaw(drone_pos, target_pos)
    return yaw, analyzer.rule_of_thirds_score(target_pos, drone_pos, yaw)


def run_cinematic_demo():
    """
    Demonstrates cinematic composition and micro-movements.
    Shows trajectory generation, composition scoring, and smooth paths.
    """
    print("=== CINEMATOGRAPHY DEMO ===")
    print("1. Rule of thirds / golden ratio — composition analysis\n")
    print("Micro-movement trajectories:")
    print("  Push-in  —  smooth approach to the target")
    print("  Sweep    —  arc around the target")
    print("  Pull-out —  smooth retreat from the target\n")

    target_pos = np.array([3.0, 3.0, 1.8])

    # 1. Test CompositionAnalyzer independently
    print("--- COMPOSITION ANALYSIS ---")
    analyzer = CompositionAnalyzer()
    positions = [
        (np.array([0.0, 0.0, 2.0]), 0.0, "Direct centering"),
        (np.array([0.8, 1.5, 2.5]), 0.3, "Rule of thirds (offset)"),
        (np.array([-1.0, 0.5, 3.0]), -0.5, "Golden ratio"),
        (np.array([-5.0, -2.0, 1.5]), 0.0, "Out of frame"),
    ]
    print(f"{'Position':>30} | {'Yaw':>6} | {'Description':>20} | {'Thirds':>8} | {'Golden':>8}")
    print("-" * 85)
    for pos, yaw, desc in positions:
        t_score = analyzer.rule_of_thirds_score(target_pos, pos, yaw)
        g_score = analyzer.golden_ratio_score(target_pos, pos, yaw)
        p_str = f"[{pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}]"
        yaw_deg = int(np.rad2deg(yaw))
        print(f"{p_str:>30} | {yaw_deg:>+5d}° | {desc:>20} | {t_score:>7.3f} | {g_score:>7.3f}")

    # 2. Test CinematicController trajectories
    print("\n--- MICRO-MOVEMENT TRAJECTORIES ---")

    class SimpleDrone:
        """Simplified drone proxy for trajectory generation."""
        def __init__(self, pos):
            self.pos = pos.copy()
            self.angles = np.zeros(3)

    drone = SimpleDrone(np.array([0.0, 0.0, 2.0]))
    # Real Neo 2 limits (p95 of filming near a person, data/neo2): movements that are too fast
    # are stretched in time so that the simulator does not demand the impossible from the drone.
    cinema = CinematicController(drone, limits=NEO2_NEAR_PERSON)
    cinema.set_target(target_pos)

    dt = 0.05
    total_time = 26.0
    pause_between = 0.5   # the next movement starts 0.5 s after the previous one finishes

    # (movement, label, parameters) — run sequentially
    schedule = [
        ("push_in", "Push-in (→2m)", dict(duration=3.0, end_distance=2.0)),
        ("sweep", "Sweep 120°", dict(duration=4.0, arc_deg=120, radius=None, from_current=True)),
        ("pull_out", "Pull-out (→8m)", dict(duration=3.0, end_distance=8.0)),
        ("push_in", "Push-in (→2.5m)", dict(duration=3.0, end_distance=2.5)),
    ]

    print(f"Limits: {NEO2_NEAR_PERSON.name}: v_h ≤ {NEO2_NEAR_PERSON.v_horizontal} m/s, "
          f"a_h ≤ {NEO2_NEAR_PERSON.a_horizontal} m/s², camera turn ≤ {NEO2_NEAR_PERSON.turn_rate_dps:.0f} °/s")
    print(f"{'Time':>6} | {'Drone trajectory':>32} | {'Movement':>20} | {'Compos.':>8} | {'Dist.':>6}")
    print("-" * 80)

    schedule_idx = 0
    active_name = "Idle"
    next_start = 0.5
    clamp_notes = []

    for i in range(int(total_time / dt)):
        current_time = i * dt

        if schedule_idx < len(schedule) and not cinema.is_active() and current_time >= next_start:
            move_type, active_name, params = schedule[schedule_idx]
            getattr(cinema, f"start_{move_type}")(**params)
            mv = cinema.active_movement
            if mv is not None and mv.duration_clamped:
                clamp_notes.append(f"  {active_name}: requested {mv.requested_duration:.1f} s → "
                                   f"{mv.duration:.1f} s under Neo 2 limits")
            schedule_idx += 1

        new_pos = cinema.update(dt)
        if new_pos is not None:
            drone.pos = new_pos
        elif active_name != "Idle":
            active_name = "Idle"
            next_start = current_time + pause_between

        if i % 40 == 0:
            p = drone.pos
            dist = np.linalg.norm(p - target_pos)
            _, score = demo_composition_row(analyzer, target_pos, p)
            pos_str = f"[{p[0]:7.2f}, {p[1]:7.2f}, {p[2]:5.2f}]"
            print(f"{current_time:>5.1f}s | {pos_str:>32} | {active_name:>20} | {score:>7.3f} | {dist:>5.1f}")

    if clamp_notes:
        print("\nDurations stretched by the real limits (tools/neo2_motion_limits.py):")
        print("\n".join(clamp_notes))

    # 2b. Portrait shots: "face + shoulders" and "waist-up"
    print("\n--- PORTRAIT: FACE + SHOULDERS / WAIST-UP (Neo 2 camera, 4:3) ---")
    planner = PortraitPlanner.for_neo2(limits=NEO2_NEAR_PERSON)
    print(f"Camera: vertical FOV {NEO2_CAMERA_4_3['fov_deg']:.1f}° (from .3.2.15.1, not confirmed), 4:3 — "
          f"the Neo 2 has no vertical frame (author)")
    print(f"General safe distance {MIN_SAFE_DISTANCE_M} m (confirmed by the author); for a portrait the drone may "
          f"come closer — down to {PORTRAIT_MIN_DISTANCE_M} m (the author's decision; the value is an engineering one)")
    print(f"{'Shot':>14} | {'Face, % of height':>16} | {'Dist., m':>9} | {'Crop':>6} | {'Tilt':>7} | Notes")
    print("-" * 100)
    for name, preset in SHOTS.items():
        plan = planner.plan(name, target_pos, drone.pos)
        frac = f"{plan.face_height_frac_achieved:.0%} / desired {plan.face_height_frac_desired:.0%}"
        note = "; ".join(plan.notes) if plan.notes else "ok — no crop"
        print(f"{preset.title:>14} | {frac:>16} | {plan.distance_m:>9.2f} | {plan.zoom_required:>5.2f}× | "
              f"{np.degrees(plan.pitch):>6.1f}° | {note}")
    plan = cinema.start_portrait("close_up", duration=3.0)
    mv = cinema.active_movement
    print(f"Approach for \"face + shoulders\": {np.linalg.norm(drone.pos - target_pos):.1f} m → {plan.distance_m:.2f} m, "
          f"duration {mv.requested_duration:.1f} s → {mv.duration:.1f} s (Neo 2 limits)")
    while cinema.is_active():
        new_pos = cinema.update(dt)
        if new_pos is not None:
            drone.pos = new_pos
    uv = planner.project_face(plan)
    print(f"Camera at [{drone.pos[0]:.2f}, {drone.pos[1]:.2f}, {drone.pos[2]:.2f}], heading {np.degrees(plan.yaw):.1f}°, "
          f"tilt {np.degrees(plan.pitch):.1f}°; face in frame u={uv[0]:+.3f}, v={uv[1]:+.3f} (upper part of the frame)")

    # 2c. The "hand does not cover the face" rule (synthetic bboxes)
    print("\n--- HAND DOES NOT COVER THE FACE ---")
    face = (0.45, 0.30, 0.55, 0.45)          # face bbox in the frame [0, 1]
    hand_over_face = (0.50, 0.32, 0.60, 0.46)  # the hand covers the right half of the face
    for gesture in (False, True):
        cinema.occlusion_guard = None
        cinema.active_movement = None
        events = []
        for frame in range(70):
            d = cinema.observe_frame(face, [hand_over_face], gesture_active=gesture)
            if frame in (0, 14, 59, 69) or d.action == "reposition":
                events.append(f"frame {frame:>2}: {d.state:<13} frame_ok={str(d.frame_ok):<5} action={d.action:<10} {d.reason}")
        print(("during the gesture" if gesture else "without the gesture") + ":")
        print("\n".join("  " + e for e in events))
        if cinema.last_reposition and not gesture:
            print(f"  → arc {cinema.last_reposition['arc_deg']:+.0f}° around the person (camera "
                  f"{'left' if cinema.last_reposition['sidestep'] < 0 else 'right'}), recording is not interrupted")

    # 3. Ideal position for best composition
    print("\n--- IDEAL POSITION FOR COMPOSITION ---")
    ideal = analyzer.ideal_position(
        target_pos, drone.pos, look_at_yaw(drone.pos, target_pos), method="thirds")
    print(f"Target:               [{target_pos[0]:.1f}, {target_pos[1]:.1f}, {target_pos[2]:.1f}]")
    print(f"Ideal position:       [{ideal[0]:.1f}, {ideal[1]:.1f}, {ideal[2]:.1f}]")
    _, ideal_score = demo_composition_row(analyzer, target_pos, ideal)
    print(f"Composition at ideal: {ideal_score:.3f}")
    print("\n=== Demo finished ===")


def run_playback_simulation():
    print("=== BLACKBOX REPLAY ===\n")

    drone = Drone()
    try:
        from simulator.sensors import SensorSuite
        sensors = SensorSuite(blackbox_file="btfl_001.bbl")
    except:
        sensors = SensorSuite()

    app = MobileAppManager(target_altitude=5.0)
    app.start()

    from simulator.mobile_node import MobileNode
    from simulator.network import NetworkSimulator
    node = MobileNode()
    node.attach_drone(drone)
    node.set_target(np.array([3.0, 3.0, 1.5]))

    dt = 0.1
    total_time = 15.0
    current_time = 0.0

    gestures_schedule = {
        2.0: "left_fist", 6.0: "right_hand_vertical",
        9.0: "right_hand_circle", 12.0: "right_hand_grasp_wrist"
    }
    analyzer = CompositionAnalyzer()
    target_pos = np.array([3.0, 3.0, 1.5])

    print(f"{'Time':>6} | {'State':>14} | {'Gesture':>14} | {'Compos.':>8}")
    print("-" * 50)

    for i in range(int(total_time / dt)):
        sensor_data = sensors.get_sensor_data(current_time, drone.pos)
        gesture = None
        for t, g in gestures_schedule.items():
            if abs(current_time - t) < dt / 2:
                gesture = g
                break
        node.process(dt, sensor_data, visual_input=gesture)
        drone.pos[2] = sensor_data['accel'][2]
        current_time += dt
        score = analyzer.rule_of_thirds_score(target_pos, drone.pos, 0.0)
        if i % 20 == 0:
            print(f"{current_time:>5.1f}s | {app.current_state:>14} | "
                  f"{str(gesture):>14} | {score:>7.3f}")
    app.stop()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--playback":
        run_playback_simulation()
    else:
        run_cinematic_demo()
