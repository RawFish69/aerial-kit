"""Closed-loop MuJoCo robustness tests under InsEkf estimation, IMU errors, and wind.

Exercises AK Q5 Mk1, AK W2 Mk1, and AK W1 Mk1 with controllers consuming only
the ``SimulatedIns`` (``InsEkf``) state estimate synthesized from noisy GPS,
biased baro, and biased/noisy body-specific-force accelerometer samples while
flying through steady crosswind plus Ornstein-Uhlenbeck gusts.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("yaml")

from aerial_kit.airframes.fixed_wing import TwinWingAirframe  # noqa: E402
from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.single_wing_airframe import SingleWingAirframe  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402
from aerial_kit.controllers.fixed_wing import FixedWingL1TECSController  # noqa: E402
from aerial_kit.controllers.geometric import FlatReference  # noqa: E402
from aerial_kit.controllers.nmpc import NMPCController, NMPCGains  # noqa: E402
from aerial_kit.controllers.single_wing import (  # noqa: E402
    SingleWingL1TECSController,
    single_wing_controller_config,
)
from aerial_kit.dynamics.fixed_wing import FixedWingDynamics  # noqa: E402
from aerial_kit.dynamics.rotations import rotmat_to_quat  # noqa: E402
from aerial_kit.estimation import SensorConfig, SimulatedIns  # noqa: E402
from aerial_kit.types import ControlTarget, SimState, Waypoint  # noqa: E402
from sim_py.backends.fixedwing_backend import FixedWingBackend  # noqa: E402
from sim_py.backends.mujoco_fixedwing_backend import MujocoFixedWingBackend  # noqa: E402
from sim_py.backends.mujoco_multirotor_backend import MujocoMultirotorBackend  # noqa: E402
from sim_py.backends.mujoco_single_wing_backend import MujocoSingleWingBackend  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
TWIN_SPEC = REPO / "aerial_kit" / "airframes" / "twin_wing" / "twin_1104.yaml"
SINGLE_SPEC = REPO / "aerial_kit" / "airframes" / "single_wing" / "single_2205.yaml"


def _ou_gusts(
    n_steps: int,
    dt: float,
    sigma_mps: float,
    tau_s: float = 1.0,
    z_scale: float = 0.3,
    seed: int = 7,
) -> np.ndarray:
    rng = np.random.default_rng(seed)
    alpha = math.exp(-dt / tau_s)
    scale = sigma_mps * math.sqrt(1.0 - alpha * alpha)
    gust = np.zeros(3, dtype=float)
    out = np.empty((n_steps, 3), dtype=float)
    for k in range(n_steps):
        gust = alpha * gust + scale * rng.normal(size=3)
        out[k] = gust
    out[:, 2] *= z_scale
    return out


def _level_frd_quat(heading_rad: float, pitch_rad: float) -> np.ndarray:
    c, s = math.cos(pitch_rad), math.sin(pitch_rad)
    ch, sh = math.cos(heading_rad), math.sin(heading_rad)
    return rotmat_to_quat(
        np.column_stack((
            np.array([c * ch, c * sh, s]),
            np.array([sh, -ch, 0.0]),
            np.array([s * ch, s * sh, -c]),
        ))
    )


def _assert_healthy(backend, est: SimState, ins: SimulatedIns) -> None:
    assert backend.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
    assert np.all(np.isfinite(backend.data.qpos))
    assert np.all(np.isfinite(backend.data.qvel))
    assert np.all(np.isfinite(est.position))
    assert np.all(np.isfinite(est.velocity))
    assert np.all(np.isfinite(ins.filter.accel_bias))
    assert math.isfinite(float(ins.filter.baro_bias))


@pytest.mark.parametrize(
    "wind_base, sigma_mps, sensors, dropout_window, est_rms_lim, track_max_lim",
    [
        (
            np.array([0.0, 3.0, 0.0]),
            1.2,
            SensorConfig(
                gps_rate_hz=5.0,
                gps_sigma_xy_m=0.8,
                gps_sigma_z_m=1.5,
                baro_rate_hz=20.0,
                baro_sigma_m=0.25,
                baro_offset_m=1.5,
                accel_sigma_mps2=0.15,
                accel_bias_mps2=(0.15, -0.10, 0.18),
                seed=17,
            ),
            None,
            0.75,
            1.5,
        ),
        (
            np.array([0.0, -4.0, 0.0]),
            1.5,
            SensorConfig(
                gps_rate_hz=5.0,
                gps_sigma_xy_m=1.0,
                gps_sigma_z_m=2.0,
                baro_rate_hz=20.0,
                baro_sigma_m=0.30,
                baro_offset_m=2.0,
                accel_sigma_mps2=0.20,
                accel_bias_mps2=(-0.18, 0.14, 0.12),
                seed=31,
            ),
            (4.0, 6.0),
            1.2,
            2.2,
        ),
    ],
    ids=["crosswind_bias_noise", "strong_wind_gps_dropout"],
)
def test_ak_q5_mk1_nmpc_ins_ekf_imu_noise_and_wind(
    wind_base: np.ndarray,
    sigma_mps: float,
    sensors: SensorConfig,
    dropout_window: tuple[float, float] | None,
    est_rms_lim: float,
    track_max_lim: float,
) -> None:
    spec = load_multirotor_spec("fpv_quad_5in")
    dt = 0.005
    n_steps = int(round(10.0 / dt))
    radius_m, omega_rad_s = 6.0, 0.7

    def circle_ref(t: float) -> FlatReference:
        theta = omega_rad_s * t
        pos = np.array([radius_m * math.cos(theta), radius_m * math.sin(theta), 3.0])
        vel = np.array([-radius_m * omega_rad_s * math.sin(theta), radius_m * omega_rad_s * math.cos(theta), 0.0])
        return FlatReference(position=pos, velocity=vel, yaw=math.atan2(vel[1], vel[0]))

    gusts = _ou_gusts(n_steps, dt, sigma_mps, tau_s=1.0, z_scale=0.35, seed=sensors.seed)
    r0 = circle_ref(0.0)
    q0 = np.array([math.cos(0.5 * r0.yaw), 0.0, 0.0, math.sin(0.5 * r0.yaw)])

    backend = MujocoMultirotorBackend()
    backend.reset(
        SimState(position=r0.position.copy(), velocity=r0.velocity.copy(), attitude_quat=q0, body_rates=np.zeros(3)),
        {},
        {"simulation": {"mujoco_multirotor": {"airframe": "fpv_quad_5in", "wind_mps": wind_base.tolist()}}},
    )
    ins = SimulatedIns(sensors)
    est = ins.reset(backend.state())

    controller = NMPCController(
        NMPCGains(
            mass_kg=spec.total_mass_kg,
            inertia_kgm2=tuple(float(v) for v in spec.inertia_diag),
            k_rate=18.0,
            k_att=8.0,
            dt=0.04,
            horizon=16,
            q_pos=18.0,
            q_vel=4.5,
            q_tilt=1.0,
            q_yaw=40.0,
            r_thrust=0.06,
            r_rate=0.20,
            r_yaw_rate=0.08,
            max_tilt_deg=45.0,
            thrust_max=28.0,
            rate_max_xy=4.0,
            rate_max_z=3.0,
            max_iter=6,
        ),
        reference=circle_ref,
    )
    hold = Waypoint(position=r0.position.copy())
    est_errs, vel_errs, track_errs, altitudes = [], [], [], []
    for k in range(n_steps):
        backend._wind = wind_base + gusts[k]
        truth = backend.state()
        gps_ok = True
        if dropout_window is not None:
            gps_ok = not (dropout_window[0] <= truth.t < dropout_window[1])
        est = ins.update(truth, gps_available=gps_ok)
        assert np.all(np.isfinite(est.position)) and np.all(np.isfinite(est.velocity))
        est_errs.append(float(np.linalg.norm(est.position - truth.position)))
        vel_errs.append(float(np.linalg.norm(est.velocity - truth.velocity)))
        track_errs.append(float(np.linalg.norm(truth.position - circle_ref(truth.t).position)))
        altitudes.append(float(truth.position[2]))
        backend.step(controller.compute(est, hold, {}), dt)

    _assert_healthy(backend, est, ins)
    est_rms = float(np.sqrt(np.mean(np.square(est_errs))))
    vel_rms = float(np.sqrt(np.mean(np.square(vel_errs))))
    assert ins.baro_updates >= 195
    if dropout_window is None:
        assert ins.gps_updates >= 48
    else:
        assert 35 <= ins.gps_updates <= 42
    assert min(altitudes) > 1.5
    assert est_rms < est_rms_lim
    assert vel_rms < 1.0
    assert max(track_errs) < track_max_lim


@pytest.mark.parametrize("mode", ["straight", "circle"])
def test_ak_w2_mk1_l1_tecs_ins_ekf_imu_noise_and_wind(mode: str) -> None:
    spec = load_twin_wing_spec(TWIN_SPEC)
    dt = 0.01
    n_steps = int(round(16.0 / dt))
    speed = 17.0
    radius_m = 60.0
    alt_m = 40.0
    wind_base = np.array([0.0, -4.0, 0.0])
    gusts = _ou_gusts(n_steps, dt, sigma_mps=1.2, tau_s=1.0, z_scale=0.3, seed=43)

    params = spec.fixed_wing_params()
    trim = FixedWingDynamics(params).compute_trim(speed)
    alpha = (
        params.mass_kg * 9.81 / (0.5 * 1.225 * speed ** 2 * params.wing_area_m2) - params.cl0
    ) / params.cl_alpha
    cfg = {
        "simulation": {
            "fixedwing": {"wind_mps": wind_base.tolist()},
            "mujoco": {"airframe_spec": str(TWIN_SPEC), "timestep": 0.002},
        },
        "controller": {
            "l1_tecs": {
                "cruise_airspeed_mps": speed,
                "l1_distance_m": 12.0,
                "max_bank_rad": math.radians(50.0),
                "trim_throttle_n": float(trim[0]),
                "max_thrust_n": float(spec.propulsion["max_thrust_n"]),
                "tecs_kp_throttle": 0.06,
                "tecs_kp_pitch": 0.09,
                "max_pitch_rad": math.radians(14.0),
                "kp_roll": 0.45,
                "kd_roll": 0.06,
                "kp_pitch": 0.35,
                "kd_pitch": 0.03,
                "kp_yaw_rate": 0.006,
            }
        },
    }
    backend = MujocoFixedWingBackend()
    controller = FixedWingL1TECSController()
    airframe = TwinWingAirframe(
        mass_kg=spec.total_mass_kg,
        cruise_airspeed_mps=speed,
        min_airspeed_mps=12.0,
        max_thrust_n=float(spec.propulsion["max_thrust_n"]),
        max_elevon_rad=spec.max_elevon_rad,
        motor_separation_m=spec.motor_separation_m,
    )
    if mode == "straight":
        pos0, heading0 = np.array([0.0, 0.0, alt_m]), 0.0
    else:
        pos0, heading0 = np.array([0.0, radius_m, alt_m]), math.pi
    vel0 = speed * np.array([math.cos(heading0), math.sin(heading0), 0.0])
    backend.reset(SimState(position=pos0, velocity=vel0, attitude_quat=_level_frd_quat(heading0, alpha)), {}, cfg)

    ins = SimulatedIns(
        SensorConfig(
            gps_rate_hz=5.0,
            gps_sigma_xy_m=1.0,
            gps_sigma_z_m=2.0,
            baro_rate_hz=20.0,
            baro_sigma_m=0.3,
            baro_offset_m=1.8,
            accel_sigma_mps2=0.18,
            accel_bias_mps2=(0.15, -0.12, 0.16),
            seed=43,
        )
    )
    est = ins.reset(backend.state())

    airspeeds, alt_errs, xte_vals, est_errs = [], [], [], []
    for k in range(n_steps):
        backend._aero.wind_mps = wind_base + gusts[k]
        truth = backend.state()
        est = ins.update(truth)
        assert np.all(np.isfinite(est.position)) and np.all(np.isfinite(est.velocity))
        assert est.airspeed_mps is not None and math.isfinite(float(est.airspeed_mps))
        if mode == "straight":
            tgt = np.array([est.position[0] + 20.0, 0.0, alt_m])
            xte_vals.append(abs(float(truth.position[1])))
        else:
            ang = math.atan2(est.position[1], est.position[0]) + 16.0 / radius_m
            tgt = np.array([radius_m * math.cos(ang), radius_m * math.sin(ang), alt_m])
            xte_vals.append(abs(math.hypot(float(truth.position[0]), float(truth.position[1])) - radius_m))
        airspeeds.append(float(truth.airspeed_mps))
        alt_errs.append(abs(float(truth.position[2]) - alt_m))
        est_errs.append(float(np.linalg.norm(est.position - truth.position)))
        out = controller.compute(est, Waypoint(position=tgt), cfg)
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": airframe.allocate(out.wrench, est)}), dt)

    _assert_healthy(backend, est, ins)
    est_rms = float(np.sqrt(np.mean(np.square(est_errs))))
    assert ins.gps_updates >= 78 and ins.baro_updates >= 315
    assert est_rms < 1.0
    assert min(airspeeds) > 12.0  # positive margin above ~11.4 m/s stall
    assert max(airspeeds) < 25.0
    assert max(alt_errs) < 7.0
    assert max(xte_vals) < (3.0 if mode == "straight" else 6.0)


@pytest.mark.parametrize(
    "mode, speed, wind_base, sigma_mps, xte_limit, alt_limit",
    [
        ("straight", 19.0, np.array([0.0, -4.0, 0.0]), 1.2, 3.5, 6.5),
        ("circle", 20.0, np.array([0.0, 3.0, 0.0]), 1.0, 20.0, 8.5),
    ],
    ids=["straight_crosswind_4mps", "circle_crosswind_3mps"],
)
def test_ak_w1_mk1_l1_tecs_ins_ekf_imu_noise_and_wind(
    mode: str,
    speed: float,
    wind_base: np.ndarray,
    sigma_mps: float,
    xte_limit: float,
    alt_limit: float,
) -> None:
    spec = load_single_wing_spec(SINGLE_SPEC)
    dt = 0.01
    n_steps = int(round(16.0 / dt))
    radius_m = 60.0
    alt_m = 40.0
    gusts = _ou_gusts(n_steps, dt, sigma_mps=sigma_mps, tau_s=1.0, z_scale=0.3, seed=59)

    cfg = single_wing_controller_config(speed, spec)
    cfg["controller"]["l1_tecs"].update({
        "l1_distance_m": 22.0,
        "max_bank_rad": math.radians(38.0),
        "tecs_kp_throttle": 0.20,
        "tecs_kp_pitch": 0.06,
        "max_pitch_rad": math.radians(14.0),
        "kp_roll": 0.55,
        "kd_roll": 0.09,
        "kp_pitch": 0.70,
        "kd_pitch": 0.11,
    })
    cfg["simulation"] = {
        "mujoco": {"timestep": 0.002},
        "singlewing": {"airframe_spec": str(SINGLE_SPEC), "wind_mps": wind_base.tolist()},
    }
    backend = MujocoSingleWingBackend()
    controller = SingleWingL1TECSController()
    airframe = SingleWingAirframe(spec=spec, cruise_airspeed_mps=speed)
    alpha = airframe.dynamics.compute_trim_detailed(speed)["alpha_rad"]
    if mode == "straight":
        pos0, heading0 = np.array([0.0, 0.0, alt_m]), 0.0
    else:
        pos0, heading0 = np.array([0.0, radius_m, alt_m]), math.pi
    vel0 = speed * np.array([math.cos(heading0), math.sin(heading0), 0.0])
    backend.reset(SimState(position=pos0, velocity=vel0, attitude_quat=_level_frd_quat(heading0, alpha)), {}, cfg)

    ins = SimulatedIns(
        SensorConfig(
            gps_rate_hz=5.0,
            gps_sigma_xy_m=1.0,
            gps_sigma_z_m=2.0,
            baro_rate_hz=20.0,
            baro_sigma_m=0.3,
            baro_offset_m=1.8,
            accel_sigma_mps2=0.18,
            accel_bias_mps2=(-0.12, 0.15, 0.14),
            seed=59,
        )
    )
    est = ins.reset(backend.state())

    min_env = float(spec.flight_envelope["min_airspeed_mps"])
    airspeeds, alt_errs, xte_vals, est_errs = [], [], [], []
    for k in range(n_steps):
        backend._aero.wind_mps = wind_base + gusts[k]
        truth = backend.state()
        est = ins.update(truth)
        assert np.all(np.isfinite(est.position)) and np.all(np.isfinite(est.velocity))
        assert est.airspeed_mps is not None and math.isfinite(float(est.airspeed_mps))
        if mode == "straight":
            tgt = np.array([est.position[0] + 25.0, 0.0, alt_m])
            xte_vals.append(abs(float(truth.position[1])))
        else:
            ang = math.atan2(est.position[1], est.position[0]) + 18.0 / radius_m
            tgt = np.array([radius_m * math.cos(ang), radius_m * math.sin(ang), alt_m])
            xte_vals.append(abs(math.hypot(float(truth.position[0]), float(truth.position[1])) - radius_m))
        airspeeds.append(float(truth.airspeed_mps))
        alt_errs.append(abs(float(truth.position[2]) - alt_m))
        est_errs.append(float(np.linalg.norm(est.position - truth.position)))
        out = controller.compute(est, Waypoint(position=tgt), cfg)
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": airframe.allocate(out.wrench, est)}), dt)

    _assert_healthy(backend, est, ins)
    est_rms = float(np.sqrt(np.mean(np.square(est_errs))))
    assert ins.gps_updates >= 78 and ins.baro_updates >= 315
    assert est_rms < 1.0
    assert min(airspeeds) > min_env + 2.0  # clear margin above 14 m/s min_airspeed_mps
    assert max(airspeeds) < float(spec.flight_envelope["max_airspeed_mps"])
    assert max(alt_errs) < alt_limit
    assert max(xte_vals) < xte_limit


def test_fixedwing_backend_apply_constraints_enforces_terrain_clearance() -> None:
    class _FlatRidge:
        def height_at(self, x: float, y: float) -> float:
            del x, y
            return 12.5

    backend = FixedWingBackend()
    backend.reset(
        SimState(position=np.array([5.0, -3.0, 10.0]), velocity=np.array([15.0, 0.0, 0.0])),
        {},
        {"simulation": {"fixedwing": {}}},
    )
    backend.apply_constraints(
        min_bounds=np.array([-100.0, -100.0, 0.0]),
        max_bounds=np.array([100.0, 100.0, 200.0]),
        terrain=_FlatRidge(),
        terrain_clearance=2.0,
    )
    assert backend.state().position[2] == pytest.approx(14.5, abs=1e-9)
