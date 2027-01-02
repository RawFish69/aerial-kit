"""MuJoCo wind and gust disturbance stress tests for AK Q5, AK W2, and AK W1 Mk1.

Verifies closed-loop stability, positive airspeed/stall margins, nose-forward
yaw alignment, and bounded tracking errors in the MuJoCo rigid-body backends
under steady crosswind plus correlated Ornstein-Uhlenbeck gusts.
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
from aerial_kit.dynamics.fixed_wing import FixedWingDynamics, quat_to_rotmat  # noqa: E402
from aerial_kit.dynamics.rotations import rotmat_to_quat, yaw_of  # noqa: E402
from aerial_kit.types import ControlTarget, SimState, Waypoint  # noqa: E402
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


def _wrap_deg(angle_rad: float) -> float:
    return math.degrees(math.atan2(math.sin(angle_rad), math.cos(angle_rad)))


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


def _assert_backend_healthy(backend) -> None:
    assert backend.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
    assert np.all(np.isfinite(backend.data.qpos))
    assert np.all(np.isfinite(backend.data.qvel))


def test_mujoco_wing_backends_validate_wind_and_clamp_thrust() -> None:
    state = SimState(
        position=np.array([0.0, 0.0, 40.0]),
        velocity=np.array([15.0, 0.0, 0.0]),
        attitude_quat=_level_frd_quat(0.0, 0.0),
        body_rates=np.zeros(3),
    )
    for bad_wind in ([1.0, 2.0], [float("nan"), 0.0, 0.0], [0.0, float("inf"), 0.0]):
        fw = MujocoFixedWingBackend()
        with pytest.raises(ValueError, match="wind_mps"):
            fw.reset(state, {}, {"simulation": {"fixedwing": {"wind_mps": bad_wind}}})
        sw = MujocoSingleWingBackend()
        with pytest.raises(ValueError, match="wind_mps"):
            sw.reset(state, {}, {"simulation": {"singlewing": {"wind_mps": bad_wind}}})

    fw = MujocoFixedWingBackend()
    cfg = {"simulation": {"mujoco": {"airframe_spec": str(TWIN_SPEC), "timestep": 0.002}}}
    fw.reset(state, {}, cfg)
    max_t = float(fw.spec.propulsion["max_thrust_n"])
    for _ in range(50):
        fw.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": [50.0, -10.0, 0.0, 0.0]}), 0.01)
    act = fw.actuator_state()
    assert 0.0 <= act["left_thrust_n"] <= max_t
    assert act["right_thrust_n"] == pytest.approx(0.0, abs=1e-12)
    _assert_backend_healthy(fw)


@pytest.mark.parametrize(
    "wind_base, sigma_mps, seed",
    [
        (np.array([0.0, 3.0, 0.0]), 1.2, 7),
        (np.array([0.0, -4.5, 0.0]), 1.8, 21),
    ],
    ids=["crosswind_3mps_gust_1.2", "crosswind_4.5mps_gust_1.8"],
)
def test_q5_nmpc_tracks_curve_with_nose_forward_in_gusty_crosswind(
    wind_base: np.ndarray,
    sigma_mps: float,
    seed: int,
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

    gusts = _ou_gusts(n_steps, dt, sigma_mps, tau_s=1.0, z_scale=0.35, seed=seed)
    r0 = circle_ref(0.0)
    q0 = np.array([math.cos(0.5 * r0.yaw), 0.0, 0.0, math.sin(0.5 * r0.yaw)])

    backend = MujocoMultirotorBackend()
    backend.reset(
        SimState(position=r0.position.copy(), velocity=r0.velocity.copy(), attitude_quat=q0, body_rates=np.zeros(3)),
        {},
        {"simulation": {"mujoco_multirotor": {"airframe": "fpv_quad_5in", "wind_mps": wind_base.tolist()}}},
    )
    controller = NMPCController(
        NMPCGains(
            mass_kg=spec.total_mass_kg,
            inertia_kgm2=tuple(float(v) for v in spec.inertia_diag),
            k_rate=24.0,
            k_att=10.0,
            dt=0.04,
            horizon=16,
            q_pos=40.0,
            q_vel=4.0,
            q_tilt=0.4,
            q_yaw=100.0,
            r_thrust=0.02,
            r_rate=0.08,
            r_yaw_rate=0.03,
            max_tilt_deg=65.0,
            thrust_max=34.0,
            rate_max_xy=7.0,
            rate_max_z=6.0,
            max_iter=6,
        ),
        reference=circle_ref,
    )
    hold = Waypoint(position=r0.position.copy())
    pos_errs, yaw_ref_errs, yaw_vel_errs = [], [], []
    for k in range(n_steps):
        backend._wind = wind_base + gusts[k]
        st = backend.state()
        ref = circle_ref(st.t)
        pos_errs.append(float(np.linalg.norm(st.position - ref.position)))
        nose = yaw_of(quat_to_rotmat(st.attitude_quat))
        yaw_ref_errs.append(_wrap_deg(nose - ref.yaw))
        if np.hypot(st.velocity[0], st.velocity[1]) > 0.5:
            course = math.atan2(float(st.velocity[1]), float(st.velocity[0]))
            yaw_vel_errs.append(_wrap_deg(nose - course))
        backend.step(controller.compute(st, hold, {}), dt)

    _assert_backend_healthy(backend)
    pos_err = np.asarray(pos_errs)
    yaw_ref = np.asarray(yaw_ref_errs)
    yaw_vel = np.asarray(yaw_vel_errs)
    assert pos_err.max() < 0.25
    assert float(np.sqrt(np.mean(pos_err ** 2))) < 0.12
    assert np.abs(yaw_ref).max() < 5.0
    assert float(np.sqrt(np.mean(yaw_ref ** 2))) < 2.0
    assert np.abs(yaw_vel).max() < 6.0
    assert float(np.sqrt(np.mean(yaw_vel ** 2))) < 2.5


@pytest.mark.parametrize("mode", ["straight", "circle"])
def test_w2_twin_wing_holds_stall_margin_and_tracking_in_gusty_crosswind(mode: str) -> None:
    spec = load_twin_wing_spec(TWIN_SPEC)
    dt = 0.01
    n_steps = int(round(16.0 / dt))
    speed = 17.0
    radius_m = 60.0
    alt_m = 40.0
    wind_base = np.array([0.0, -4.0, 0.0])
    gusts = _ou_gusts(n_steps, dt, sigma_mps=1.2, tau_s=1.0, z_scale=0.3, seed=11)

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

    airspeeds, alt_errs, xte_vals = [], [], []
    for k in range(n_steps):
        backend._aero.wind_mps = wind_base + gusts[k]
        st = backend.state()
        if mode == "straight":
            tgt = np.array([st.position[0] + 20.0, 0.0, alt_m])
            xte_vals.append(abs(float(st.position[1])))
        else:
            ang = math.atan2(st.position[1], st.position[0]) + 16.0 / radius_m
            tgt = np.array([radius_m * math.cos(ang), radius_m * math.sin(ang), alt_m])
            xte_vals.append(abs(math.hypot(float(st.position[0]), float(st.position[1])) - radius_m))
        airspeeds.append(float(st.airspeed_mps))
        alt_errs.append(abs(float(st.position[2]) - alt_m))
        out = controller.compute(st, Waypoint(position=tgt), cfg)
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": airframe.allocate(out.wrench, st)}), dt)

    _assert_backend_healthy(backend)
    assert min(airspeeds) > 12.0  # positive margin above ~11.4 m/s stall
    assert max(airspeeds) < 24.0
    assert max(alt_errs) < 6.0
    assert max(xte_vals) < (1.0 if mode == "straight" else 4.0)


@pytest.mark.parametrize(
    "mode, speed, wind_base, sigma_mps, xte_limit, alt_limit",
    [
        ("straight", 19.0, np.array([0.0, -4.0, 0.0]), 1.2, 1.5, 5.0),
        # Keep max_pitch_rad <= alpha_stall_deg (14 deg) in gusty banked turns;
        # the showcase 20 deg limit allows deep-stall departures on tailwind gusts.
        ("circle", 20.0, np.array([0.0, 3.0, 0.0]), 1.0, 18.0, 7.0),
    ],
    ids=["straight_crosswind_4mps", "circle_crosswind_3mps"],
)
def test_w1_single_wing_holds_stall_margin_and_tracking_in_gusty_crosswind(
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
    gusts = _ou_gusts(n_steps, dt, sigma_mps=sigma_mps, tau_s=1.0, z_scale=0.3, seed=19)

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

    min_env = float(spec.flight_envelope["min_airspeed_mps"])
    airspeeds, alt_errs, xte_vals = [], [], []
    for k in range(n_steps):
        backend._aero.wind_mps = wind_base + gusts[k]
        st = backend.state()
        if mode == "straight":
            tgt = np.array([st.position[0] + 25.0, 0.0, alt_m])
            xte_vals.append(abs(float(st.position[1])))
        else:
            ang = math.atan2(st.position[1], st.position[0]) + 18.0 / radius_m
            tgt = np.array([radius_m * math.cos(ang), radius_m * math.sin(ang), alt_m])
            xte_vals.append(abs(math.hypot(float(st.position[0]), float(st.position[1])) - radius_m))
        airspeeds.append(float(st.airspeed_mps))
        alt_errs.append(abs(float(st.position[2]) - alt_m))
        out = controller.compute(st, Waypoint(position=tgt), cfg)
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": airframe.allocate(out.wrench, st)}), dt)

    _assert_backend_healthy(backend)
    assert min(airspeeds) > min_env + 2.0  # clear margin above 14 m/s min_airspeed_mps
    assert max(airspeeds) < float(spec.flight_envelope["max_airspeed_mps"])
    assert max(alt_errs) < alt_limit
    assert max(xte_vals) < xte_limit


@pytest.mark.xfail(
    strict=True,
    reason="SingleWingAirframe.allocate() calls trim_moment_bases() which raises inside single_2205.yaml's [14, 16] m/s envelope (outside Wave 3 sim_py scope)",
)
def test_w1_single_wing_allocator_survives_min_airspeed_envelope() -> None:
    spec = load_single_wing_spec(SINGLE_SPEC)
    airframe = SingleWingAirframe(spec=spec, cruise_airspeed_mps=19.0)
    min_v = float(spec.flight_envelope["min_airspeed_mps"])
    airframe.dynamics.trim_moment_bases(min_v, 1.5)
