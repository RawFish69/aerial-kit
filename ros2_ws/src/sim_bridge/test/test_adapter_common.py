import math
import subprocess
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

from aerial_kit.airframes.single_wing import load_single_wing_spec
from aerial_kit.airframes.twin_wing import load_twin_wing_spec
from sim_bridge.adapter_common import (
    SOURCE_FALLBACK,
    SOURCE_HOLD,
    SOURCE_IDLE,
    SOURCE_LAND,
    SOURCE_MANUAL,
    SOURCE_NAV,
    SOURCE_TWIST,
    manual_actuator_from_msg,
    manual_from_msg,
    next_view,
    select_control_source,
    select_source,
    single_wing_manual_command,
    state_for_control,
    validate_estimator_mode,
    validate_launch_parameters,
    validate_multirotor_parameters,
    viewer_unavailable_reason,
)

GOOD = {
    "backend": "mujoco",
    "estimator_mode": "ekf",
    "estimator_seed": 7,
    "mujoco_viewer": "true",
    "sim_rate_hz": 100.0,
    "nav_timeout_sec": 1.0,
    "manual_timeout_sec": 0.3,
    "max_thrust_n": 10.0,
    "cruise_airspeed_mps": 15.0,
    "mujoco_timestep": 0.002,
    "mujoco_thrust_tau_s": 0.03,
    "wind_x_mps": 3.0,
    "wind_y_mps": 1.0,
    "wind_z_mps": 0.0,
    "mujoco_model_path": "",
    "airframe_spec": "",
}


def test_fixedwing_state_and_launch_parameter_validation():
    initial, current, estimated = object(), object(), object()
    assert state_for_control(None, initial, current) is current
    assert state_for_control(object(), estimated, current) is estimated
    assert validate_estimator_mode("EKF") == "ekf"
    with pytest.raises(ValueError, match="'truth' or 'ekf'"):
        validate_estimator_mode("ek")

    out = validate_launch_parameters(GOOD)
    assert out["backend"] == "mujoco" and out["mujoco_viewer"] is True

    for name, value, match in (
        ("backend", "mujuco", "analytic"),
        ("airframe", "tri_wing", "twin_wing"),
        ("mujoco_viewer", "maybe", "boolean"),
        ("sim_rate_hz", 0.0, "positive"),
        ("sim_rate_hz", True, "number"),
        ("mujoco_timestep", math.nan, "finite"),
        ("mujoco_thrust_tau_s", -0.1, "non-negative"),
        ("estimator_seed", True, "integer"),
        ("estimator_seed", 3.5, "integer"),
        ("mujoco_model_path", "/nonexistent/model.xml", "does not exist"),
    ):
        with pytest.raises(ValueError, match=match):
            validate_launch_parameters({**GOOD, name: value})


def test_multirotor_parameter_and_manual_message_validation():
    out = validate_multirotor_parameters({"airframe": "research_hex", "viewer": "false"})
    assert out["viewer"] is False
    for bad, match in (
        ({"airframe": "tricopter"}, "airframe"),
        ({"flight_controller": "px4"}, "flight_controller"),
        ({"sim_rate_hz": 0.0}, "positive"),
        ({"start_z_m": -1.0}, ">= 0"),
        ({"wind_x_mps": math.nan}, "finite"),
    ):
        with pytest.raises(ValueError, match=match):
            validate_multirotor_parameters({"airframe": "fpv_quad_5in", **bad})

    mode, sticks = manual_from_msg(NS(mode=1, roll=3.0, pitch=0.0, yaw=0.0, throttle=-1.0))
    assert mode == "angle" and sticks.roll == 1.0 and sticks.throttle == 0.0
    with pytest.raises(ValueError):
        manual_from_msg(NS(mode=1, roll=math.nan, pitch=0.0, yaw=0.0, throttle=0.5))
    with pytest.raises(ValueError, match="unknown manual mode"):
        manual_from_msg(NS(mode=9, roll=0.0, pitch=0.0, yaw=0.0, throttle=0.5))


def test_control_source_precedence_and_non_finite_timestamps():
    assert select_control_source(
        10.1, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        nav_valid=True, nav_time=10.0, nav_timeout_s=1.0,
    ) == SOURCE_MANUAL
    assert select_control_source(
        10.31, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        nav_valid=True, nav_time=10.0, nav_timeout_s=1.0,
    ) == SOURCE_NAV
    assert select_control_source(
        math.nan, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        nav_valid=True, nav_time=10.0, nav_timeout_s=1.0,
    ) == SOURCE_FALLBACK

    assert select_source(
        10.1, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        twist_time=10.0, twist_timeout_s=0.5, on_ground=False, height_agl_m=5.0,
    ) == SOURCE_MANUAL
    assert select_source(
        10.31, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        twist_time=10.0, twist_timeout_s=0.5, on_ground=False, height_agl_m=5.0,
    ) == SOURCE_TWIST
    assert select_source(
        9.9, enabled=True, manual_active=True, manual_time=10.0, manual_timeout_s=0.3,
        twist_time=10.0, twist_timeout_s=0.5, on_ground=False, height_agl_m=5.0,
    ) == SOURCE_HOLD
    assert select_source(
        10.1, enabled=False, manual_active=False, manual_time=None, manual_timeout_s=0.3,
        twist_time=None, twist_timeout_s=0.5, on_ground=False, height_agl_m=5.0,
    ) == SOURCE_LAND
    assert select_source(
        10.1, enabled=False, manual_active=False, manual_time=None, manual_timeout_s=0.3,
        twist_time=None, twist_timeout_s=0.5, on_ground=False, height_agl_m=0.2,
    ) == SOURCE_IDLE


def test_wing_manual_commands_clamp_and_reject_non_finite():
    twin = load_twin_wing_spec()
    cmd, clipped = manual_actuator_from_msg(
        NS(thrust_left_n=-1.0, thrust_right_n=99.0, elevon_left_rad=3.0, elevon_right_rad=-3.0),
        twin, 8.0,
    )
    assert clipped
    np.testing.assert_allclose(cmd, [0.0, 8.0, twin.max_elevon_rad, -twin.max_elevon_rad], atol=1e-6)
    with pytest.raises(ValueError, match="non-finite"):
        manual_actuator_from_msg(
            NS(thrust_left_n=1.0, thrust_right_n=math.nan, elevon_left_rad=0.0, elevon_right_rad=0.0),
            twin, 8.0,
        )

    single = load_single_wing_spec()
    cmd, clipped = single_wing_manual_command(
        NS(thrust_left_n=1.0, thrust_right_n=1.5, elevon_left_rad=-0.1, elevon_right_rad=0.2),
        single,
    )
    np.testing.assert_allclose(cmd, [2.5, -0.1, 0.2], atol=1e-6)
    assert not clipped
    with pytest.raises(ValueError, match="non-finite"):
        single_wing_manual_command(
            NS(thrust_left_n=math.inf, thrust_right_n=0.0, elevon_left_rad=0.0, elevon_right_rad=0.0),
            single,
        )


def test_viewer_helpers_without_display_or_mujoco():
    assert next_view("chase", "next") == "onboard"
    assert next_view("onboard", "next") == "chase"
    assert next_view("chase", "ONBOARD") == "onboard"
    with pytest.raises(ValueError):
        next_view("chase", "cockpit")

    if sys.platform.startswith("linux"):
        assert "DISPLAY" in viewer_unavailable_reason(env={"PATH": "/usr/bin"})
    assert "MUJOCO_GL" in viewer_unavailable_reason(env={"DISPLAY": ":0", "MUJOCO_GL": "egl"})

    def crashing(*args, **kwargs):
        return subprocess.CompletedProcess(args, -6, b"", b"GLX: BadValue\n")

    assert "-6" in viewer_unavailable_reason(env={"DISPLAY": ":0"}, runner=crashing)
