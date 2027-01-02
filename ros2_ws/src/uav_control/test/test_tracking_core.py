"""TrackingCore against a velocity-controlled plant, no ROS required.

The backends this node drives (Gazebo's multicopter velocity controller, the
PX4/CRSF adapters) accept a velocity setpoint and close their own loop on it.
``VelocityPlant`` stands in for that: a first-order lag on velocity with an
acceleration limit, integrated finer than the control rate.
"""

import math

import numpy as np
import pytest

from uav_control.tracking_core import (
    STATE_ACTIVE,
    STATE_COMPLETE,
    STATE_IDLE,
    TrackedWaypoint,
    TrackerConfig,
    TrackingCore,
    clamp_velocity,
    heading_for_velocity,
    parse_sphere_obstacles,
    world_to_body,
    wrap_angle,
)


class VelocityPlant:
    def __init__(self, p0=(0.0, 0.0, 0.0), tau=0.25, max_accel=4.0):
        self.p = np.array(p0, dtype=float)
        self.v = np.zeros(3)
        self.tau = tau
        self.max_accel = max_accel

    def step(self, v_cmd, dt, substeps=10):
        h = dt / substeps
        for _ in range(substeps):
            a = (np.asarray(v_cmd) - self.v) / self.tau
            n = np.linalg.norm(a)
            if n > self.max_accel:
                a *= self.max_accel / n
            self.v = self.v + a * h
            self.p = self.p + self.v * h


def run_mission(core, waypoints, *, p0=(0.0, 0.0, 0.0), duration=60.0, rate_hz=20.0):
    plant = VelocityPlant(p0)
    core.load_mission(waypoints, plant.p.copy())
    dt = 1.0 / rate_hz
    log = {"p": [], "v": [], "cmd": [], "status": [], "out": []}
    t = 0.0
    while t < duration:
        out = core.step(t, plant.p.copy(), plant.v.copy())
        log["p"].append(plant.p.copy())
        log["v"].append(plant.v.copy())
        log["cmd"].append(out.velocity_world.copy())
        log["status"].append(out.status_text)
        log["out"].append(out)
        if out.complete:
            break
        plant.step(out.velocity_world, dt)
        t += dt
    for key in ("p", "v", "cmd"):
        log[key] = np.array(log[key])
    log["t"] = t
    return log


def wp(x, y, z, **kw):
    return TrackedWaypoint(position=np.array([x, y, z], dtype=float), **kw)


SQUARE = [wp(8, 0, 2, acceptance_radius_m=0.4), wp(8, 8, 2, acceptance_radius_m=0.4), wp(0, 8, 3, acceptance_radius_m=0.4)]


@pytest.mark.parametrize("controller", ["mpc", "mppi"])
def test_flies_a_mission_to_completion(controller):
    core = TrackingCore(TrackerConfig(controller=controller))
    log = run_mission(core, SQUARE, p0=(0.0, 0.0, 2.0))
    final = log["out"][-1]
    assert final.complete and final.state == STATE_COMPLETE
    assert np.linalg.norm(log["p"][-1] - SQUARE[-1].position) <= 0.4
    assert log["t"] < 40.0


@pytest.mark.parametrize("controller", ["mpc", "mppi"])
def test_setpoints_respect_the_speed_limits(controller):
    cfg = TrackerConfig(controller=controller, max_xy_speed_mps=1.5, max_z_speed_mps=0.5, cruise_speed_mps=3.0)
    log = run_mission(TrackingCore(cfg), SQUARE, p0=(0.0, 0.0, 0.0))
    xy = np.hypot(log["cmd"][:, 0], log["cmd"][:, 1])
    assert xy.max() <= 1.5 + 1e-9
    assert np.abs(log["cmd"][:, 2]).max() <= 0.5 + 1e-9


def test_intermediate_waypoints_are_flown_through_not_stopped_at():
    """The executor stops at every waypoint; the tracker keeps speed through
    waypoints without a hold, because they are on one leg of one path."""
    core = TrackingCore(TrackerConfig(controller="mpc", cruise_speed_mps=2.0))
    log = run_mission(core, SQUARE, p0=(0.0, 0.0, 2.0))
    corner = SQUARE[0].position
    near = np.linalg.norm(log["p"] - corner, axis=1) < 1.5
    assert near.any()
    assert np.linalg.norm(log["v"][near], axis=1).min() > 0.5


def test_hold_time_stops_and_waits_at_the_waypoint():
    mission = [wp(5, 0, 2, hold_time_sec=2.0, acceptance_radius_m=0.3), wp(5, 5, 2, acceptance_radius_m=0.3)]
    core = TrackingCore(TrackerConfig(controller="mpc"))
    log = run_mission(core, mission, p0=(0.0, 0.0, 2.0))
    assert log["out"][-1].complete
    holding = [i for i, s in enumerate(log["status"]) if s.startswith("holding wp 1/2")]
    assert holding, "never held at the first waypoint"
    held_s = len(holding) / 20.0
    assert held_s >= 2.0 - 0.1
    # While holding it stays inside the acceptance radius.
    held_p = log["p"][holding]
    assert np.linalg.norm(held_p - mission[0].position, axis=1).max() <= 0.3 + 0.05


def test_waypoint_desired_speed_caps_the_cruise_speed():
    mission = [wp(15, 0, 2, desired_speed_mps=0.8)]
    core = TrackingCore(TrackerConfig(controller="mpc", cruise_speed_mps=2.0))
    log = run_mission(core, mission, p0=(0.0, 0.0, 2.0))
    assert log["out"][-1].complete
    assert np.linalg.norm(log["v"], axis=1).max() < 0.8 * 1.25


def test_mppi_keeps_clear_of_an_obstacle_on_the_leg():
    sphere = parse_sphere_obstacles([6.0, 0.0, 2.0, 1.2])
    cfg = TrackerConfig(controller="mppi", obstacle_margin_m=0.6, horizon=25)
    core = TrackingCore(cfg, sphere)
    log = run_mission(core, [wp(12, 0, 2)], p0=(0.0, 0.0, 2.0))
    clearance = np.linalg.norm(log["p"] - np.array(sphere[0].center), axis=1)
    assert clearance.min() > sphere[0].radius
    assert log["out"][-1].complete


def test_a_path_that_doubles_back_still_completes():
    mission = [wp(8, 0, 2, acceptance_radius_m=0.4), wp(0, 0.5, 2, acceptance_radius_m=0.4)]
    core = TrackingCore(TrackerConfig(controller="mpc"))
    log = run_mission(core, mission, p0=(0.0, 0.0, 2.0))
    assert log["out"][-1].complete
    # It went out to the turn before coming back. Intermediate waypoints are
    # flown through, so a hairpin is cut by about a metre at cruise speed.
    assert log["p"][:, 0].max() > 7.0


def test_status_reports_progress_through_the_mission():
    core = TrackingCore(TrackerConfig(controller="mpc"))
    log = run_mission(core, SQUARE, p0=(0.0, 0.0, 2.0))
    indices = [o.active_index for o in log["out"]]
    assert indices == sorted(indices)  # never goes backwards
    assert {o.state for o in log["out"][:-1]} == {STATE_ACTIVE}
    assert all(o.total_waypoints == 3 for o in log["out"])
    assert log["out"][0].predicted_positions.shape == (core.cfg.horizon, 3)


def test_planned_displacement_points_along_the_leg_from_a_standstill():
    """The node steers heading by this, not by the setpoint: with a fast
    backend (small velocity_loop_tau_s) the setpoint from rest is tiny, but the
    plan already goes somewhere."""
    core = TrackingCore(TrackerConfig(controller="mpc", velocity_loop_tau_s=0.05))
    core.load_mission([wp(10, 0, 2)], np.array([0.0, 0.0, 2.0]))
    out = core.step(0.0, np.array([0.0, 0.0, 2.0]), np.zeros(3))
    assert np.linalg.norm(out.velocity_world[:2]) < 0.3
    d = out.planned_displacement_xy
    assert d[0] > 0.3 and abs(d[1]) < 1e-6


def test_after_completion_it_commands_zero():
    core = TrackingCore(TrackerConfig())
    run_mission(core, [wp(2, 0, 0)])
    out = core.step(100.0, np.array([2.0, 0.0, 0.0]), np.zeros(3))
    assert out.complete and not np.any(out.velocity_world)


def test_no_mission_is_idle_and_a_new_mission_replaces_the_old_one():
    core = TrackingCore(TrackerConfig())
    out = core.step(0.0, np.zeros(3), np.zeros(3))
    assert out.state == STATE_IDLE and not np.any(out.velocity_world)

    core.load_mission([wp(20, 0, 0)], np.zeros(3))
    core.step(0.0, np.zeros(3), np.zeros(3))
    core.load_mission([wp(0, -3, 0)], np.zeros(3))
    out = core.step(0.1, np.zeros(3), np.zeros(3))
    assert out.velocity_world[1] < 0.0 and abs(out.velocity_world[0]) < 1e-3

    core.clear()
    assert not core.has_mission
    assert core.step(0.2, np.zeros(3), np.zeros(3)).state == STATE_IDLE


def test_matching_the_backend_velocity_loop_is_what_lets_it_settle():
    """A slow velocity loop (sim_fast's is 0.67 s) and a tracker that assumes a
    fast one: each planned acceleration arrives at a fraction of its size and
    the aircraft creeps. Matching tau is the fix, not more gain."""
    mission = [wp(6, 0, 2, acceptance_radius_m=0.3), wp(6, 6, 2, acceptance_radius_m=0.3)]

    def fly(tau_assumed):
        core = TrackingCore(TrackerConfig(controller="mpc", velocity_loop_tau_s=tau_assumed))
        plant = VelocityPlant((0.0, 0.0, 2.0), tau=1.0 / 1.5, max_accel=2.0)
        core.load_mission(mission, plant.p.copy())
        t = 0.0
        while t < 30.0:
            out = core.step(t, plant.p.copy(), plant.v.copy())
            if out.complete:
                return t
            plant.step(out.velocity_world, 0.05)
            t += 0.05
        return None

    matched = fly(1.0 / 1.5)
    assert matched is not None and matched < 20.0
    mismatched = fly(0.1)
    assert mismatched is None or mismatched > 1.5 * matched


def test_bad_config_is_rejected():
    with pytest.raises(ValueError, match="controller"):
        TrackerConfig(controller="pid")
    with pytest.raises(ValueError):
        TrackerConfig(max_xy_speed_mps=0.0)
    with pytest.raises(ValueError):
        TrackerConfig(cruise_speed_mps=-1.0)
    with pytest.raises(ValueError):
        TrackerConfig(velocity_loop_tau_s=0.0)


# ---------------------------------------------------------------------------
# Helpers the node uses
# ---------------------------------------------------------------------------


def test_clamp_velocity_limits_xy_norm_and_z_separately():
    v = clamp_velocity(np.array([3.0, 4.0, -2.0]), max_xy=2.5, max_z=1.0)
    np.testing.assert_allclose(v, [1.5, 2.0, -1.0])
    np.testing.assert_allclose(clamp_velocity(np.array([0.1, 0.2, 0.3]), 1.0, 1.0), [0.1, 0.2, 0.3])


def test_heading_conventions():
    # Nose +Y: yaw 0 faces +Y; facing +X needs yaw -90 deg.
    assert heading_for_velocity(0.0, 1.0, "+y") == pytest.approx(0.0)
    assert heading_for_velocity(1.0, 0.0, "+y") == pytest.approx(-math.pi / 2)
    # Nose +X: the usual atan2.
    assert heading_for_velocity(0.0, 1.0, "+x") == pytest.approx(math.pi / 2)
    with pytest.raises(ValueError):
        heading_for_velocity(1.0, 0.0, "-z")
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi)


def test_world_to_body_rotates_and_optionally_drops_lateral():
    v = np.array([1.0, 0.0, 0.5])
    yaw = heading_for_velocity(1.0, 0.0, "+y")  # nose pointed along +X world
    body = world_to_body(v, yaw, "+y", lateral=True)
    np.testing.assert_allclose(body, [0.0, 1.0, 0.5], atol=1e-12)  # all forward

    # Nose along world +X, so body +X (right) is world -Y.
    right = world_to_body(np.array([0.0, -1.0, 0.0]), yaw, "+y", lateral=True)
    np.testing.assert_allclose(right, [1.0, 0.0, 0.0], atol=1e-12)
    dropped = world_to_body(np.array([0.0, 1.0, 0.0]), yaw, "+y", lateral=False)
    np.testing.assert_allclose(dropped, [0.0, 0.0, 0.0], atol=1e-12)


def test_parse_sphere_obstacles():
    spheres = parse_sphere_obstacles([1, 2, 3, 0.5, 4, 5, 6, 1.0])
    assert [s.center for s in spheres] == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)]
    assert [s.radius for s in spheres] == [0.5, 1.0]
    with pytest.raises(ValueError):
        parse_sphere_obstacles([1, 2, 3])


# ---------------------------------------------------------------------------
# Obstacles: avoidance, blockage, marker parsing
# ---------------------------------------------------------------------------

from types import SimpleNamespace as NS  # noqa: E402

from aerial_kit.controllers.mppi import BoxObstacle, CylinderObstacle, SphereObstacle  # noqa: E402
from uav_control.tracking_core import obstacles_from_markers  # noqa: E402

TREE = CylinderObstacle((6.0, 0.0), 0.6, 0.0, 12.0)


def min_clearance(log, obstacles):
    P = np.asarray(log["p"])
    return min(float(np.min(o.sdf(P))) for o in obstacles)


def test_mppi_flies_around_a_tree_on_the_path():
    core = TrackingCore(TrackerConfig(controller="mppi", obstacle_margin_m=0.6))
    core.set_obstacles([TREE])
    log = run_mission(core, [wp(12, 0, 2)], p0=(0, 0, 2), duration=40)
    assert log["out"][-1].complete
    assert min_clearance(log, [TREE]) > 0.4
    assert not any(o.blocked for o in log["out"])
    assert any(o.path_blocked_ahead for o in log["out"])  # it knew, and went round


def test_mpc_stops_short_of_a_blocked_path_and_says_why():
    core = TrackingCore(TrackerConfig(controller="mpc"))
    core.set_obstacles([TREE])
    log = run_mission(core, [wp(12, 0, 2)], p0=(0, 0, 2), duration=10)
    last = log["out"][-1]
    assert last.blocked and not last.complete
    assert last.status_text.startswith("blocked: path blocked at")
    assert not np.any(last.velocity_world)
    assert min_clearance(log, [TREE]) > 1.0


def test_mppi_threads_a_small_forest():
    rng = np.random.default_rng(1)
    trees = [CylinderObstacle((float(x), float(y)), 0.4, 0.0, 10.0) for x, y in rng.uniform([3, -4], [27, 4], (25, 2))]
    start, goal = np.array([[0.0, 0.0, 2.0]]), np.array([[30.0, 0.0, 2.0]])
    trees = [t for t in trees if t.sdf(start)[0] > 2.0 and t.sdf(goal)[0] > 2.0]
    core = TrackingCore(TrackerConfig(controller="mppi", obstacle_margin_m=0.5, mppi_samples=512))
    core.set_obstacles(trees)
    log = run_mission(core, [wp(30, 0, 2)], p0=(0, 0, 2), duration=80)
    assert log["out"][-1].complete
    assert min_clearance(log, trees) > 0.0


def test_mppi_that_cannot_get_past_reports_itself_blocked():
    wall = BoxObstacle((6.0, 0.0, 5.0), (0.5, 30.0, 10.0))  # 60 m wide, 10 m tall
    core = TrackingCore(TrackerConfig(controller="mppi", stall_time_s=3.0))
    core.set_obstacles([wall])
    log = run_mission(core, [wp(12, 0, 2)], p0=(0, 0, 2), duration=20)
    assert any(o.blocked and o.blocked_reason.startswith("no progress") for o in log["out"])
    assert min_clearance(log, [wall]) > 0.0


def test_only_obstacles_within_reach_reach_the_controller():
    core = TrackingCore(TrackerConfig(controller="mppi"))
    near = SphereObstacle((3.0, 0.0, 2.0), 0.5)
    far = SphereObstacle((300.0, 0.0, 2.0), 0.5)
    core.set_obstacles([near, far])
    assert core.nearby_obstacles(np.array([0.0, 0.0, 2.0])) == [near]


def _marker(kind, pos, scale, action=0):
    return NS(type=kind, action=action, pose=NS(position=NS(x=pos[0], y=pos[1], z=pos[2])),
              scale=NS(x=scale[0], y=scale[1], z=scale[2]))


def test_terrain_markers_become_obstacles():
    markers = [
        _marker(0, (0, 0, 0), (0, 0, 0), action=3),  # DELETEALL first, as the generator sends
        _marker(3, (5.0, 1.0, 4.0), (1.0, 1.0, 8.0)),  # tree: 0.5 m radius, 0..8 m
        _marker(1, (2.0, 2.0, 1.0), (2.0, 4.0, 2.0)),  # rock
        _marker(2, (0.0, 0.0, 3.0), (2.0, 2.0, 2.0)),  # sphere
        _marker(3, (9.0, 9.0, 1.0), (1.0, 1.0, 2.0), action=2),  # DELETE: ignored
    ]
    tree, rock, ball = obstacles_from_markers(markers)
    assert tree == CylinderObstacle((5.0, 1.0), 0.5, 0.0, 8.0)
    assert rock == BoxObstacle((2.0, 2.0, 1.0), (1.0, 2.0, 1.0))
    assert ball == SphereObstacle((0.0, 0.0, 3.0), 1.0)
    # A later DELETEALL clears what came before it.
    assert obstacles_from_markers(markers[1:2] + markers[:1]) == []


# -- minimum-snap reference ----------------------------------------------------


@pytest.mark.parametrize("controller", ["mpc", "mppi"])
def test_min_snap_reference_flies_the_mission(controller):
    core = TrackingCore(TrackerConfig(controller=controller, reference="min_snap"))
    log = run_mission(core, SQUARE, p0=(0.0, 0.0, 2.0))
    assert log["out"][-1].complete
    assert np.linalg.norm(log["p"][-1] - SQUARE[-1].position) <= 0.4
    assert core.trajectory is not None


def test_min_snap_reference_is_smoother_than_the_polyline():
    """Same mission, same MPC: the polyline at cruise speed asks for a corner
    the aircraft takes at full acceleration; the trajectory does not."""

    def accel(reference):
        log = run_mission(TrackingCore(TrackerConfig(controller="mpc", reference=reference)), SQUARE, p0=(0.0, 0.0, 2.0))
        a = np.diff(log["v"], axis=0) * 20.0
        return np.linalg.norm(a, axis=1).max(), np.sqrt(np.mean(np.linalg.norm(np.diff(a, axis=0) * 20.0, axis=1) ** 2))

    a_path, j_path = accel("path")
    a_snap, j_snap = accel("min_snap")
    assert a_snap < 0.5 * a_path
    assert j_snap < 0.3 * j_path
    assert a_snap <= 1.2 * 1.1  # min_snap_accel_mps2, with tracking slack


def test_min_snap_mpc_stays_on_the_trajectory():
    core = TrackingCore(TrackerConfig(controller="mpc", reference="min_snap"))
    plant = VelocityPlant((0.0, 0.0, 2.0))
    core.load_mission(SQUARE, plant.p.copy())
    errors = []
    for k in range(int(30 * 20)):
        out = core.step(k / 20.0, plant.p.copy(), plant.v.copy())
        if out.complete:
            break
        errors.append(np.linalg.norm(core.trajectory.evaluate(core._traj_t) - plant.p))
        plant.step(out.velocity_world, 1.0 / 20.0)
    assert out.complete
    assert max(errors) < core.cfg.min_snap_slow_error_m  # the clock never had to slow


def test_the_trajectory_clock_waits_for_an_aircraft_that_falls_behind():
    cfg = TrackerConfig(controller="mpc", reference="min_snap")
    core = TrackingCore(cfg)
    core.load_mission([wp(20, 0, 2)], np.array([0.0, 0.0, 2.0]))
    stuck = np.array([0.0, 0.0, 2.0])  # an aircraft that does not move
    for k in range(200):
        core.step(k / 20.0, stuck, np.zeros(3))
    lead = np.linalg.norm(core.trajectory.evaluate(core._traj_t) - stuck)
    assert cfg.min_snap_slow_error_m < lead <= cfg.min_snap_stop_error_m + 0.05
    assert core._traj_t < 0.5 * core.trajectory.duration


def test_a_pause_does_not_fly_the_trajectory_on():
    core = TrackingCore(TrackerConfig(controller="mpc", reference="min_snap"))
    core.load_mission([wp(20, 0, 2)], np.array([0.0, 0.0, 2.0]))
    p = np.array([0.0, 0.0, 2.0])
    core.step(0.0, p, np.zeros(3))
    core.step(0.05, p, np.zeros(3))
    before = core._traj_t
    core.pause()
    core.step(60.0, p, np.zeros(3))  # resumed a minute later
    assert core._traj_t == before


def test_a_mission_loaded_in_flight_starts_at_the_aircrafts_velocity():
    core = TrackingCore(TrackerConfig(controller="mpc", reference="min_snap"))
    v0 = np.array([1.5, 0.5, 0.0])
    core.load_mission([wp(10, 6, 2)], np.array([0.0, 0.0, 2.0]), start_velocity=v0)
    np.testing.assert_allclose(core.trajectory.evaluate(0.0, 1), v0, atol=1e-9)
    # Not without an anchor: then there is no start state to match.
    core.load_mission([wp(10, 6, 2)], None, start_velocity=v0)
    assert core.trajectory is None  # a single point has no trajectory; the polyline holds it


def test_min_snap_respects_the_waypoint_speed_and_holds():
    mission = [wp(6, 0, 2, hold_time_sec=1.0, acceptance_radius_m=0.3, desired_speed_mps=1.0), wp(6, 6, 2, acceptance_radius_m=0.3)]
    core = TrackingCore(TrackerConfig(controller="mpc", reference="min_snap"))
    log = run_mission(core, mission, p0=(0.0, 0.0, 2.0))
    assert log["out"][-1].complete
    assert any(s.startswith("holding wp 1/2") for s in log["status"])
    first_leg = np.array([s.startswith("tracking wp 1/2") for s in log["status"]])
    assert np.linalg.norm(log["v"][first_leg], axis=1).max() < 1.0 * 1.15


@pytest.mark.parametrize(
    "kwargs",
    [
        {"max_xy_speed_mps": float("nan")},
        {"max_z_speed_mps": float("inf")},
        {"cruise_speed_mps": float("nan")},
        {"plan_dt": 0.0},
        {"plan_dt": float("nan")},
        {"max_accel_xy_mps2": 0.0},
        {"max_accel_z_mps2": float("inf")},
        {"approach_decel_mps2": 0.0},
        {"settle_speed_mps": -0.1},
        {"velocity_loop_tau_s": float("nan")},
        {"min_snap_accel_mps2": float("inf")},
        {"min_snap_jerk_mps3": float("nan")},
        {"min_snap_slow_error_m": float("nan")},
        {"q_pos": -1.0},
        {"q_vel": float("nan")},
        {"r_acc": 0.0},
        {"r_delta": -0.5},
        {"mppi_samples": 0},
        {"mppi_samples": True},
        {"mppi_temperature": 0.0},
        {"mppi_noise_std": -0.1},
        {"obstacle_margin_m": -0.1},
        {"blocked_lookahead_m": float("inf")},
        {"blocked_clearance_m": float("nan")},
        {"stall_time_s": 0.0},
        {"stall_progress_m": -0.2},
        {"min_altitude_m": float("nan")},
        {"min_altitude_m": True},
    ],
)
def test_non_finite_or_out_of_range_config_is_rejected(kwargs):
    with pytest.raises(ValueError):
        TrackerConfig(**kwargs)


def test_bad_min_snap_config_is_rejected():
    with pytest.raises(ValueError, match="reference"):
        TrackerConfig(reference="spline")
    with pytest.raises(ValueError):
        TrackerConfig(reference="min_snap", min_snap_accel_mps2=0.0)
    with pytest.raises(ValueError):
        TrackerConfig(reference="min_snap", min_snap_slow_error_m=2.0, min_snap_stop_error_m=1.0)


def test_helpers_and_core_guard_non_finite_and_degenerate_inputs():
    from uav_control.tracking_core import compute_tracker_twist, yaw_from_quat

    with pytest.raises(ValueError):
        clamp_velocity(np.array([float("nan"), 0.0, 0.0]), 2.0, 1.0)
    with pytest.raises(ValueError):
        clamp_velocity(np.array([1.0, 0.0, 0.0]), -1.0, 1.0)
    with pytest.raises(ValueError):
        wrap_angle(float("inf"))
    with pytest.raises(ValueError):
        heading_for_velocity(float("nan"), 1.0)
    with pytest.raises(ValueError):
        world_to_body(np.zeros(3), 0.0, nose_axis="-z", lateral=False)
    with pytest.raises(ValueError):
        world_to_body(np.array([float("inf"), 0.0, 0.0]), 0.0)

    assert yaw_from_quat(0.0, 0.0, 0.0, 0.0) is None
    assert yaw_from_quat(float("nan"), 0.0, 0.0, 1.0) is None
    assert yaw_from_quat(0.0, 0.0, 0.0, 2.0) == pytest.approx(0.0)

    v, wz = compute_tracker_twist(
        np.array([float("nan"), 0.0, 0.0]),
        np.array([1.0, 0.0]),
        0.0,
        command_frame="body",
        nose_axis="+y",
        body_lateral_enabled=False,
        heading_control_enabled=True,
        yaw_kp=1.5,
        max_yaw_rate_rps=1.2,
        heading_min_distance_m=0.3,
        yaw_alignment_min_speed_scale=0.1,
    )
    np.testing.assert_array_equal(v, np.zeros(3))
    assert wz == 0.0

    # Degenerate and non-finite markers are skipped.
    assert obstacles_from_markers([
        _marker(3, (float("nan"), 0.0, 1.0), (1.0, 1.0, 2.0)),
        _marker(3, (1.0, 1.0, 1.0), (0.0, 0.0, 2.0)),
        _marker(1, (1.0, 1.0, 1.0), (1.0, -1.0, 1.0)),
        _marker(2, (1.0, 1.0, 1.0), (0.0, 0.0, 0.0)),
    ]) == []

    with pytest.raises(ValueError, match="finite"):
        parse_sphere_obstacles([0.0, 0.0, float("nan"), 1.0])
    with pytest.raises(ValueError, match="positive"):
        parse_sphere_obstacles([0.0, 0.0, 0.0, 0.0])

    core = TrackingCore(TrackerConfig())
    with pytest.raises(ValueError):
        core.load_mission([wp(float("nan"), 0.0, 1.0)], np.zeros(3))
    with pytest.raises(ValueError):
        core.load_mission([wp(1.0, 0.0, 1.0)], np.array([float("inf"), 0.0, 0.0]))
    core.load_mission([wp(5.0, 0.0, 1.0)], np.zeros(3))
    with pytest.raises(ValueError):
        core.step(float("nan"), np.zeros(3), np.zeros(3))
    with pytest.raises(ValueError):
        core.step(0.1, np.array([1.0, float("inf"), 0.0]), np.zeros(3))
    with pytest.raises(ValueError):
        core.nearby_obstacles(np.array([0.0, float("nan"), 0.0]))


def test_teleop_controllers_guard_non_finite_inputs():
    from uav_control.fixed_wing_teleop_node import (
        KeyRepeatFilter,
        TeleopController,
        TeleopOutput,
        actuator_message,
        tuning_from_trim,
    )
    from uav_control.multirotor_teleop_node import (
        MultirotorTeleopController,
        MultirotorTeleopOutput,
        manual_message,
    )

    with pytest.raises(ValueError):
        tuning_from_trim(float("nan"), 0.0)
    with pytest.raises(ValueError):
        tuning_from_trim(1.0, 0.0, throttle_range_n=-1.0)
    with pytest.raises(ValueError):
        KeyRepeatFilter(lambda d, cb: None, lambda h: None, delay_s=-0.1)
    fw = TeleopController(tuning_from_trim(1.0, 0.0))
    with pytest.raises(ValueError):
        fw.set_focused(False, float("nan"))
    with pytest.raises(ValueError):
        fw.update(float("inf"))
    with pytest.raises(ValueError):
        actuator_message(NS, TeleopOutput(True, np.array([1.0, float("nan"), 0.0, 0.0]), False, True), 1)

    with pytest.raises(ValueError):
        MultirotorTeleopController(throttle_step=float("nan"))
    with pytest.raises(ValueError):
        MultirotorTeleopController(acro_throttle_step=0.0)
    with pytest.raises(ValueError):
        MultirotorTeleopController(unfocused_disarm_sec=-1.0)
    mr = MultirotorTeleopController()
    with pytest.raises(ValueError):
        mr.update(float("nan"))
    with pytest.raises(ValueError):
        manual_message(NS, MultirotorTeleopOutput(True, "angle", float("inf"), 0.0, 0.0, 0.5, False, True), 1)
