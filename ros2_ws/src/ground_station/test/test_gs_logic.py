"""Pure-Python tests for ground_station.gs_logic (no ROS required)."""

from __future__ import annotations

from types import SimpleNamespace as NS

import pytest

from ground_station.gs_logic import (
    build_inflation_candidates,
    build_planner_candidates,
    clip_teleop_state,
    count_added_markers,
    quat_to_rpy_deg,
    safe_loop_period,
    validate_finite_command_fields,
)


def test_safe_loop_period_and_command_validation() -> None:
    assert safe_loop_period(10.0) == pytest.approx(0.1)
    assert safe_loop_period(0.2) == pytest.approx(1.0)
    with pytest.raises(ValueError):
        safe_loop_period(0.0)
    with pytest.raises(ValueError):
        safe_loop_period(float("nan"))
    with pytest.raises(ValueError):
        safe_loop_period(True)

    validate_finite_command_fields(
        vx=1.0, vy=0.0, vz=-0.5, yaw_rate=0.2, duration_sec=2.0, rate_hz=5.0, manual_throttle=0.5
    )
    with pytest.raises(ValueError, match="vx"):
        validate_finite_command_fields(vx=float("nan"), vy=0.0, vz=0.0, yaw_rate=0.0, duration_sec=1.0, rate_hz=5.0)
    with pytest.raises(ValueError, match="duration_sec"):
        validate_finite_command_fields(vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0, duration_sec=-1.0, rate_hz=5.0)
    with pytest.raises(ValueError, match="manual_roll"):
        validate_finite_command_fields(
            vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0, duration_sec=1.0, rate_hz=5.0, manual_roll=float("inf")
        )


def test_quat_to_rpy_deg_normalizes_and_rejects_invalid() -> None:
    rpy = quat_to_rpy_deg(0.0, 0.0, 0.0, 2.0)
    assert rpy == pytest.approx((0.0, 0.0, 0.0))
    assert quat_to_rpy_deg(0.0, 0.0, 0.0, 0.0) is None
    assert quat_to_rpy_deg(float("nan"), 0.0, 0.0, 1.0) is None


def test_clip_teleop_state_recovers_non_finite_and_clamps() -> None:
    out = clip_teleop_state(
        5.0, float("nan"), -5.0, float("inf"), float("nan"),
        max_vxy=2.0, max_vz=1.5, max_yaw_rate=1.0,
    )
    assert out == pytest.approx((2.0, 0.0, -1.5, 0.0, 1.0))
    with pytest.raises(ValueError):
        clip_teleop_state(0.0, 0.0, 0.0, 0.0, 1.0, max_vxy=-1.0, max_vz=1.0, max_yaw_rate=1.0)
    with pytest.raises(ValueError):
        clip_teleop_state(
            0.0, 0.0, 0.0, 0.0, 1.0, max_vxy=1.0, max_vz=1.0, max_yaw_rate=1.0, min_scale=5.0, max_scale=1.0
        )


def test_planner_candidates_inflation_and_marker_counting() -> None:
    assert build_planner_candidates("AStar", "fallback_planner", ["astar", "rrt", "RRT*"]) == [
        "astar", "rrt", "rrt*"
    ]
    assert build_planner_candidates("rrt", "fallback_planner", []) == ["rrt", "astar"]
    assert build_planner_candidates("astar", "abort", ["rrt"]) == ["astar"]

    assert build_inflation_candidates(2.0) == pytest.approx([2.0, 1.7, 1.5])
    assert build_inflation_candidates(0.2) == pytest.approx([1.0, 1.5])
    with pytest.raises(ValueError):
        build_inflation_candidates(float("nan"))

    markers = [NS(action=3), NS(action=0), NS(action=0), NS(action=2)]
    assert count_added_markers(markers) == 2
