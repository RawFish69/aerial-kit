"""Closed-loop integration tests: MinSnapTrajectory + controllers + InsEkf + SimulatedIns.

Exercises realistic sensor noise, accelerometer bias, barometer offset, and a
temporary GPS dropout for:
  - ConstrainedMPC (point-mass closed loop)
  - MPPI (point-mass closed loop)
  - NMPCController (full 6-DOF motor-level ActuatorPlant closed loop)
"""

from __future__ import annotations

import numpy as np
import pytest

from aerial_kit.airframes.multirotor import MultirotorAirframe
from aerial_kit.controllers import ConstrainedMPC, MPPI, NMPCController, NMPCGains
from aerial_kit.controllers.reference import HorizonReference
from aerial_kit.dynamics import ActuatorPlant, ActuatorPlantParams
from aerial_kit.dynamics.actuator_loop import zup_state_of
from aerial_kit.dynamics.multirotor_actuator import QUAD_X_SPIN, quad_x_positions
from aerial_kit.dynamics.quad_x_seam import motor_commands
from aerial_kit.estimation import SensorConfig, SimulatedIns
from aerial_kit.trajectory import Limits, MinSnapTrajectory
from aerial_kit.types import SimState, Waypoint


def _rms(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(values))))


def _fly_pointmass_with_ins(
    controller: ConstrainedMPC | MPPI,
    trajectory: MinSnapTrajectory,
    sensors: SensorConfig,
    *,
    dropout_window: tuple[float, float],
    dt: float = 0.02,
    extra_s: float = 4.0,
) -> dict[str, np.ndarray | int]:
    hold = max(int(round(controller.dt / dt)), 1)
    p = trajectory.evaluate(0.0).copy()
    v = np.zeros(3)
    ins = SimulatedIns(sensors)
    est = ins.reset(SimState(position=p.copy(), velocity=v.copy(), t=0.0))

    steps = int(round((trajectory.duration + extra_s) / dt))
    accel = np.zeros(3)
    est_pos = np.zeros((steps, 3))
    est_vel = np.zeros((steps, 3))
    track_err = np.zeros(steps)
    est_err = np.zeros(steps)
    sigma_xy = np.zeros(steps)
    times = np.zeros(steps)
    gps_seen_during_dropout = 0

    for i in range(steps):
        t = i * dt
        if i % hold == 0:
            ts = t + controller.dt * np.arange(1, controller.horizon + 1)
            ref = HorizonReference(trajectory.evaluate(ts), trajectory.evaluate(ts, 1), 0.0, 0.0)
            accel = controller.solve(est.position, est.velocity, ref).accel
        v = v + accel * dt
        p = p + v * dt
        t_next = (i + 1) * dt
        in_dropout = dropout_window[0] <= t_next < dropout_window[1]
        before_gps = ins.gps_updates
        est = ins.update(
            SimState(position=p.copy(), velocity=v.copy(), t=t_next),
            gps_available=not in_dropout,
        )
        if in_dropout:
            gps_seen_during_dropout += ins.gps_updates - before_gps
        est_pos[i] = est.position
        est_vel[i] = est.velocity
        track_err[i] = float(np.linalg.norm(p - trajectory.evaluate(t_next)))
        est_err[i] = float(np.linalg.norm(est.position - p))
        sigma_xy[i] = float(ins.filter.position_sigma()[0])
        times[i] = t_next

    return {
        "t": times,
        "est_pos": est_pos,
        "est_vel": est_vel,
        "track_err": track_err,
        "est_err": est_err,
        "sigma_xy": sigma_xy,
        "gps_seen_during_dropout": gps_seen_during_dropout,
        "gps_updates": ins.gps_updates,
        "baro_updates": ins.baro_updates,
    }


def test_simulated_ins_gps_dropout_skips_fixes_without_backlog() -> None:
    ins = SimulatedIns(SensorConfig(gps_rate_hz=10.0, baro_rate_hz=20.0, seed=0))
    ins.reset(SimState(position=np.zeros(3), velocity=np.zeros(3), t=0.0))
    updates_before = 0
    for k in range(1, 31):
        t = k * 0.05
        in_drop = 0.5 <= t < 1.0
        ins.update(SimState(position=np.zeros(3), velocity=np.zeros(3), t=t), gps_available=not in_drop)
        if k == 9:
            updates_before = ins.gps_updates
        if in_drop:
            assert ins.gps_updates == updates_before
    # After dropout ends (t=1.0..1.5), only ~5-6 fixes arrive rather than a queued burst of 10+.
    assert 4 <= ins.gps_updates - updates_before <= 7


@pytest.mark.parametrize(
    "name,factory",
    [
        ("mpc", lambda: ConstrainedMPC(dt=0.1, horizon=20, max_accel_xy=4.0, max_accel_z=3.0)),
        ("mppi", lambda: MPPI(dt=0.1, horizon=20, samples=384, seed=7, max_accel_xy=4.0, max_accel_z=3.0)),
    ],
)
def test_min_snap_predictive_controllers_fly_through_noise_and_gps_dropout(
    name: str,
    factory,
) -> None:
    waypoints = np.array([
        [0.0, 0.0, 2.0],
        [8.0, 0.0, 2.0],
        [8.0, 8.0, 3.0],
        [0.0, 8.0, 2.5],
    ])
    trajectory = MinSnapTrajectory(waypoints, limits=Limits(v_max=2.0, a_max=2.0, j_max=6.0))
    sensors = SensorConfig(
        gps_rate_hz=5.0,
        gps_sigma_xy_m=0.8,
        gps_sigma_z_m=1.5,
        baro_rate_hz=20.0,
        baro_sigma_m=0.2,
        baro_offset_m=0.5,
        accel_sigma_mps2=0.08,
        accel_bias_mps2=(0.05, -0.04, 0.06),
        seed=42,
    )
    dropout = (4.0, 9.0)
    res = _fly_pointmass_with_ins(factory(), trajectory, sensors, dropout_window=dropout)

    t = res["t"]
    est_pos = res["est_pos"]
    est_vel = res["est_vel"]
    track_err = res["track_err"]
    est_err = res["est_err"]
    sigma_xy = res["sigma_xy"]
    assert isinstance(t, np.ndarray) and isinstance(est_pos, np.ndarray) and isinstance(est_vel, np.ndarray)
    assert isinstance(track_err, np.ndarray) and isinstance(est_err, np.ndarray) and isinstance(sigma_xy, np.ndarray)

    assert res["gps_seen_during_dropout"] == 0
    assert np.all(np.isfinite(est_pos))
    assert np.all(np.isfinite(est_vel))
    assert np.all(np.isfinite(track_err))
    assert np.all(np.isfinite(est_err))

    # Uncertainty grows during dropout and drops back after GPS resumes.
    pre = t < dropout[0]
    during = (t >= dropout[0]) & (t < dropout[1])
    post = t >= dropout[1] + 5.0
    assert sigma_xy[during].max() > 1.5 * sigma_xy[pre][-1]
    assert sigma_xy[post].mean() < 0.7 * sigma_xy[during].max()

    # Tracking stays bounded throughout and recovers cleanly after GPS returns.
    assert track_err.max() < 5.5, f"{name} max tracking error {track_err.max():.2f} m"
    assert _rms(track_err) < 2.2, f"{name} RMS tracking error {_rms(track_err):.2f} m"
    assert _rms(est_err[post][-150:]) < 1.0, f"{name} post-recovery est RMS too large"
    assert track_err[-1] < 1.0, f"{name} failed to settle near goal: {track_err[-1]:.2f} m"


def test_min_snap_nmpc_actuator_plant_flies_through_noise_and_gps_dropout() -> None:
    waypoints = np.array([
        [0.0, 0.0, 2.0],
        [5.0, 0.0, 2.0],
        [5.0, 4.0, 2.5],
    ])
    trajectory = MinSnapTrajectory(waypoints, limits=Limits(v_max=2.0, a_max=2.0, j_max=6.0))
    arm, mass, yaw_c, tmax = 0.2, 1.0, 0.02, 6.0
    airframe = MultirotorAirframe(arms=4, layout="x", arm_length_m=arm, mass_kg=mass, yaw_torque_coeff=yaw_c)
    plant = ActuatorPlant(
        params=ActuatorPlantParams(mass_kg=mass, max_thrust_per_motor_n=tmax, yaw_torque_coeff=yaw_c),
        motor_positions=quad_x_positions(arm),
        spin=QUAD_X_SPIN.copy(),
    )
    # ActuatorPlant is NED (north=ENU y, east=ENU x, down=-ENU z).
    plant.position[...] = np.array([waypoints[0, 1], waypoints[0, 0], -waypoints[0, 2]])

    ins = SimulatedIns(
        SensorConfig(
            gps_rate_hz=5.0,
            gps_sigma_xy_m=0.8,
            gps_sigma_z_m=1.5,
            baro_rate_hz=20.0,
            baro_sigma_m=0.2,
            baro_offset_m=0.5,
            accel_sigma_mps2=0.08,
            accel_bias_mps2=(0.05, -0.04, 0.06),
            seed=42,
        )
    )
    controller = NMPCController(NMPCGains(mass_kg=mass), reference=trajectory.as_reference(yaw=None))
    truth = zup_state_of(plant)
    est = ins.reset(truth)

    dt = 0.002
    dropout = (3.0, 6.0)
    steps = int(round((trajectory.duration + 3.0) / dt))
    goal_wp = Waypoint(position=waypoints[-1])

    times = np.zeros(steps)
    est_positions = np.zeros((steps, 3))
    est_velocities = np.zeros((steps, 3))
    track_err = np.zeros(steps)
    est_err = np.zeros(steps)
    sigma_xy = np.zeros(steps)
    gps_during_dropout = 0

    for i in range(steps):
        control = controller.compute(est, goal_wp, {})
        assert control.wrench is not None
        plant.set_motors(motor_commands(airframe, control.wrench, plant))
        plant.step(dt)
        truth = zup_state_of(plant)
        in_dropout = dropout[0] <= truth.t < dropout[1]
        before_gps = ins.gps_updates
        est = ins.update(truth, gps_available=not in_dropout)
        if in_dropout:
            gps_during_dropout += ins.gps_updates - before_gps

        times[i] = truth.t
        est_positions[i] = est.position
        est_velocities[i] = est.velocity
        track_err[i] = float(np.linalg.norm(truth.position - trajectory.evaluate(truth.t)))
        est_err[i] = float(np.linalg.norm(est.position - truth.position))
        sigma_xy[i] = float(ins.filter.position_sigma()[0])

    assert gps_during_dropout == 0
    assert np.all(np.isfinite(est_positions))
    assert np.all(np.isfinite(est_velocities))
    assert np.all(np.isfinite(track_err))
    assert np.all(np.isfinite(est_err))
    assert np.all(np.isfinite(ins.filter.x))

    pre = times < dropout[0]
    during = (times >= dropout[0]) & (times < dropout[1])
    post = times >= dropout[1] + 2.0
    assert sigma_xy[during].max() > 1.3 * sigma_xy[pre][-1]
    assert sigma_xy[post].mean() < 0.7 * sigma_xy[during].max()

    assert track_err.max() < 3.5, f"NMPC max tracking error {track_err.max():.2f} m"
    assert _rms(est_err[post][-500:]) < 1.0
    assert track_err[-1] < 1.2
