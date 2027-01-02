"""Pure-Python tests for air_unit.control_logic and rtl guards (no ROS required)."""

from __future__ import annotations

import math

import pytest

from air_unit.control_logic import (
    approach_speed_scale,
    battery_percent_remaining,
    compute_hover_twist,
    compute_mission_velocity,
    elapsed_sec_safe,
    is_zero_twist,
    limit_cmd_slew,
    linear_speed,
    manual_twist_from_sticks,
    wrap_angle,
    yaw_from_quat,
)
from air_unit.rtl import RtlParams, rtl_command


def test_rtl_guards_non_finite_and_invalid_params() -> None:
    with pytest.raises(ValueError):
        RtlParams(altitude_m=10.0, cruise_speed_mps=0.0, arrival_radius_m=1.0, kp=0.5)
    with pytest.raises(ValueError):
        RtlParams(altitude_m=float("nan"), cruise_speed_mps=2.0, arrival_radius_m=1.0, kp=0.5)
    params = RtlParams(altitude_m=10.0, cruise_speed_mps=2.0, arrival_radius_m=1.0, kp=0.5)
    with pytest.raises(ValueError):
        rtl_command(params, (float("nan"), 0.0, 10.0), (0.0, 0.0))
    with pytest.raises(ValueError):
        rtl_command(params, (0.0, 0.0, 10.0), (float("inf"), 0.0))


def test_elapsed_zero_manual_and_hover_helpers() -> None:
    assert elapsed_sec_safe(500_000_000, 1_000_000_000) == 0.0
    assert elapsed_sec_safe(2_500_000_000, 1_000_000_000) == pytest.approx(1.5)

    assert is_zero_twist((0.0, 0.0, 1e-7))
    assert not is_zero_twist((0.0, float("nan"), 0.0))

    assert manual_twist_from_sticks(
        0.5, -0.5, 1.0, 0.25, scale_xy=2.0, scale_z=1.5, scale_yaw=1.0
    ) == pytest.approx((1.0, -1.0, 1.5, 0.25))
    assert manual_twist_from_sticks(
        float("nan"), 0.0, 0.5, 0.0, scale_xy=1.0, scale_z=1.0, scale_yaw=1.0
    ) == (0.0, 0.0, 0.0, 0.0)

    hv = compute_hover_twist(
        5.0, -5.0, 0.0, 1.0, 2.0,
        damping_xy=1.0, damping_z=0.5, alt_kp=2.0, max_xy_speed=1.5, max_z_speed=0.8,
    )
    assert hv == pytest.approx((-1.5, 1.5, 0.8))
    assert compute_hover_twist(
        float("inf"), 0.0, 0.0, 1.0, 2.0,
        damping_xy=1.0, damping_z=0.5, alt_kp=1.0, max_xy_speed=1.5, max_z_speed=0.8,
    ) == (0.0, 0.0, 0.0)
    # Non-finite target altitude falls back to vertical damping only.
    assert compute_hover_twist(
        0.0, 0.0, 1.0, 1.0, float("nan"),
        damping_xy=1.0, damping_z=0.5, alt_kp=2.0, max_xy_speed=1.5, max_z_speed=0.8,
    ) == pytest.approx((0.0, 0.0, -0.5))


def test_mission_velocity_slew_and_orientation_helpers() -> None:
    assert yaw_from_quat(0.0, 0.0, 0.0, 0.0) is None
    assert yaw_from_quat(float("nan"), 0.0, 0.0, 1.0) is None
    assert yaw_from_quat(0.0, 0.0, 0.0, 2.0) == pytest.approx(0.0)
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi)
    with pytest.raises(ValueError):
        wrap_angle(float("nan"))

    assert approach_speed_scale(0.5, 1.0, 3.0, 0.25) == pytest.approx(0.25)
    assert approach_speed_scale(4.0, 1.0, 3.0, 0.25) == pytest.approx(1.0)
    assert approach_speed_scale(2.0, 1.0, 3.0, 0.25) == pytest.approx(0.625)
    # Equal slowdown and acceptance must not divide by zero.
    assert approach_speed_scale(0.5, 1.0, 1.0, 0.25) == pytest.approx(0.25)
    assert approach_speed_scale(1.5, 1.0, 1.0, 0.25) == pytest.approx(1.0)

    assert limit_cmd_slew((10.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.1, 2.0) == pytest.approx((0.2, 0.0, 0.0))
    assert limit_cmd_slew((float("nan"), 0.0, 0.0), (1.0, 0.0, 0.0), 0.1, 2.0) == (0.0, 0.0, 0.0)
    assert limit_cmd_slew((1.0, 2.0, 3.0), (0.0, 0.0, 0.0), 0.0, 2.0) == (1.0, 2.0, 3.0)

    vx, vy, vz, wz, dist = compute_mission_velocity(
        (0.0, 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 0.0), 0.0,
        position_kp=1.0, altitude_gain=1.0, damping_xy=0.0, damping_z=0.0,
        desired_speed_mps=0.0, max_speed_mps=2.5, max_xy_speed_mps=2.0, max_z_speed_mps=1.0,
        acceptance_radius_m=0.5, slowdown_distance_m=3.0, min_speed_scale=0.25,
        heading_control_enabled=True, yaw_kp=1.5, max_yaw_rate_rps=1.2,
        heading_min_xy_error_m=0.4, yaw_alignment_min_speed_scale=0.1,
        command_frame="body",
    )
    assert (vx, vy, vz, wz, dist) == pytest.approx((0.0, 2.0, 0.0, 0.0, 10.0))

    assert compute_mission_velocity(
        (float("nan"), 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 0.0), 0.0,
        position_kp=1.0, altitude_gain=1.0, damping_xy=0.0, damping_z=0.0,
        desired_speed_mps=0.0, max_speed_mps=2.5, max_xy_speed_mps=2.0, max_z_speed_mps=1.0,
        acceptance_radius_m=0.5, slowdown_distance_m=3.0, min_speed_scale=0.25,
        heading_control_enabled=True, yaw_kp=1.5, max_yaw_rate_rps=1.2,
        heading_min_xy_error_m=0.4, yaw_alignment_min_speed_scale=0.1,
        command_frame="body",
    ) == (0.0, 0.0, 0.0, 0.0, math.inf)


def test_battery_and_speed_helpers() -> None:
    assert battery_percent_remaining(-5.0, 0.1) == pytest.approx(100.0)
    assert battery_percent_remaining(50.0, 0.5) == pytest.approx(75.0)
    assert battery_percent_remaining(500.0, 1.0) == pytest.approx(0.0)
    assert battery_percent_remaining(float("nan"), 0.5) == 0.0
    with pytest.raises(ValueError):
        battery_percent_remaining(1.0, -0.1)
    assert linear_speed(3.0, 4.0, 0.0) == pytest.approx(5.0)
    assert linear_speed(float("inf"), 0.0, 0.0) is None
