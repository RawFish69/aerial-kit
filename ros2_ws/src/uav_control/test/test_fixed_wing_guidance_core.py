"""Pure-Python tests for fixed_wing_guidance_core (no ROS required)."""

from __future__ import annotations

from types import SimpleNamespace as NS

import numpy as np
import pytest

from uav_control.fixed_wing_guidance_core import (
    active_waypoint,
    nav_command_from_target,
    normalize_quaternion,
    select_cruise_airspeed,
)


def _wp(x: float, y: float, z: float, radius: float = 5.0):
    return NS(pose=NS(position=NS(x=x, y=y, z=z)), acceptance_radius_m=radius)


def test_active_waypoint_advances_and_guards_non_finite() -> None:
    points = [_wp(5.0, 0.0, 20.0), _wp(40.0, 0.0, 20.0, radius=float("nan"))]
    index, wp, target = active_waypoint(points, [0.0, 0.0, 20.0], 0, 2.0)
    assert index == 1 and wp is points[1]
    np.testing.assert_allclose(target, [40.0, 0.0, 20.0])

    # NaN waypoint radius falls back to default_radius.
    idx2, wp2, target2 = active_waypoint(points, [39.0, 0.0, 99.0], 1, 2.0)
    assert idx2 == 2 and wp2 is None and target2 is None

    with pytest.raises(ValueError, match="default_radius"):
        active_waypoint(points, [0.0, 0.0, 0.0], 0, 0.0)
    with pytest.raises(ValueError, match="default_radius"):
        active_waypoint(points, [0.0, 0.0, 0.0], 0, float("nan"))
    with pytest.raises(ValueError, match="position"):
        active_waypoint(points, [float("inf"), 0.0, 0.0], 0, 2.0)
    with pytest.raises(ValueError, match="waypoint 0"):
        active_waypoint([_wp(float("nan"), 0.0, 0.0)], [0.0, 0.0, 0.0], 0, 2.0)


def test_select_cruise_airspeed_and_normalize_quaternion() -> None:
    assert select_cruise_airspeed(18.0, 15.0) == pytest.approx(18.0)
    assert select_cruise_airspeed(0.0, 15.0) == pytest.approx(15.0)
    assert select_cruise_airspeed(float("nan"), 15.0) == pytest.approx(15.0)
    assert select_cruise_airspeed(True, 15.0) == pytest.approx(15.0)
    with pytest.raises(ValueError):
        select_cruise_airspeed(12.0, 0.0)

    q = normalize_quaternion(0.0, 0.0, 0.0, 2.0)
    assert q is not None
    np.testing.assert_allclose(q, [1.0, 0.0, 0.0, 0.0])
    assert normalize_quaternion(0.0, 0.0, 0.0, 0.0) is None
    assert normalize_quaternion(float("nan"), 0.0, 0.0, 1.0) is None


def test_nav_command_from_target_guards_missing_and_non_finite() -> None:
    good = NS(wrench=object(), metadata={"bank_cmd": 0.25, "pitch_cmd": 0.1})
    nav = nav_command_from_target(good, 15.0, [10.0, 0.0, 0.0])
    assert nav is not None
    assert nav[0] == pytest.approx(15.0)
    assert nav[1] == pytest.approx(0.25)
    assert nav[2] == pytest.approx(10.0 * np.sin(0.1))

    assert nav_command_from_target(NS(wrench=None, metadata={}), 15.0, [10.0, 0.0, 0.0]) is None
    assert nav_command_from_target(good, float("nan"), [10.0, 0.0, 0.0]) is None
    assert nav_command_from_target(good, 15.0, [float("inf"), 0.0, 0.0]) is None
    assert nav_command_from_target(
        NS(wrench=object(), metadata={"bank_cmd": float("nan"), "pitch_cmd": 0.0}),
        15.0,
        [10.0, 0.0, 0.0],
    ) is None
    assert nav_command_from_target(NS(wrench=object(), metadata={}), 15.0, [10.0, 0.0, 0.0]) is None
