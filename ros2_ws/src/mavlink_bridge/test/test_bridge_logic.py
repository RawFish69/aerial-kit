import math

import pytest

from mavlink_bridge.bridge_logic import (
    airspeed_nav_to_body_frd,
    can_disarm_safely,
    is_fresh,
    twist_to_body_frd,
)


def test_is_fresh_checks_bounds_and_non_finite_timestamps():
    assert is_fresh(10.0, 10.4, 0.5)
    assert is_fresh(10.0, 10.0, 0.5)
    assert not is_fresh(None, 10.0, 0.5)
    assert not is_fresh(10.0, 10.6, 0.5)
    assert not is_fresh(10.5, 10.0, 0.5)  # clock jumped backwards
    assert not is_fresh(math.nan, 10.0, 0.5)
    assert not is_fresh(10.0, math.inf, 0.5)
    assert not is_fresh(10.0, 10.0, -0.1)


def test_twist_to_body_frd_maps_axes_clamps_and_guards_non_finite():
    # +Y forward -> FRD x, +X right -> FRD y, +Z up -> FRD -z
    out = twist_to_body_frd(
        1.0, 2.0, 0.5, 0.4,
        stale=False,
        yaw_rate_sign=-1.0,
        max_airspeed_mps=10.0,
        max_climb_rate_mps=2.0,
        max_yaw_rate_rps=1.5,
    )
    assert out == pytest.approx((2.0, 1.0, -0.5, -0.4))

    vx, vy, vz, wz = twist_to_body_frd(
        30.0, 40.0, 10.0, -10.0,
        stale=False,
        yaw_rate_sign=-1.0,
        max_airspeed_mps=5.0,
        max_climb_rate_mps=2.0,
        max_yaw_rate_rps=1.5,
    )
    assert math.hypot(vx, vy) == pytest.approx(5.0)
    assert vz == pytest.approx(-2.0)
    assert wz == pytest.approx(1.5)

    assert twist_to_body_frd(
        1.0, 2.0, 3.0, 1.0,
        stale=True, yaw_rate_sign=-1.0,
        max_airspeed_mps=5.0, max_climb_rate_mps=2.0, max_yaw_rate_rps=1.5,
    ) == (0.0, 0.0, 0.0, 0.0)

    for bad in (math.nan, math.inf, -math.inf):
        assert twist_to_body_frd(
            bad, 1.0, 0.0, 0.5,
            stale=False, yaw_rate_sign=-1.0,
            max_airspeed_mps=5.0, max_climb_rate_mps=2.0, max_yaw_rate_rps=1.5,
        ) == (0.0, 0.0, 0.0, 0.0)


def test_airspeed_nav_to_body_frd_clamps_envelope_and_guards_bank_singularity():
    assert airspeed_nav_to_body_frd(
        valid=False, airspeed_mps=15.0, bank_rad=0.0, climb_rate_mps=0.0,
        max_airspeed_mps=20.0, max_climb_rate_mps=3.0, max_yaw_rate_rps=1.5,
    ) is None
    assert airspeed_nav_to_body_frd(
        valid=True, airspeed_mps=math.nan, bank_rad=0.0, climb_rate_mps=0.0,
        max_airspeed_mps=20.0, max_climb_rate_mps=3.0, max_yaw_rate_rps=1.5,
    ) is None

    v, vy, vz, wz = airspeed_nav_to_body_frd(
        valid=True, airspeed_mps=50.0, bank_rad=math.pi / 2.0, climb_rate_mps=10.0,
        max_airspeed_mps=20.0, max_climb_rate_mps=3.0, max_yaw_rate_rps=1.5,
    )
    assert (v, vy, vz, wz) == pytest.approx((20.0, 0.0, -3.0, 1.5))


def test_can_disarm_safely_requires_finite_low_slow_telemetry():
    assert can_disarm_safely(
        fc_armed=False, local_pos=None, max_speed_mps=0.3, max_altitude_m=0.3
    ) == (False, "already_disarmed")
    assert can_disarm_safely(
        fc_armed=True, local_pos=None, max_speed_mps=0.3, max_altitude_m=0.3
    ) == (False, "no_position_telemetry")
    assert can_disarm_safely(
        fc_armed=True, local_pos=(0.0, 0.0, math.nan, 0.0, 0.0, 0.0),
        max_speed_mps=0.3, max_altitude_m=0.3,
    ) == (False, "non_finite_telemetry")
    assert not can_disarm_safely(
        fc_armed=True, local_pos=(0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
        max_speed_mps=0.3, max_altitude_m=0.3,
    )[0]
    assert not can_disarm_safely(
        fc_armed=True, local_pos=(0.0, 0.0, -0.1, 0.5, 0.0, 0.0),
        max_speed_mps=0.3, max_altitude_m=0.3,
    )[0]
    assert can_disarm_safely(
        fc_armed=True, local_pos=(0.0, 0.0, -0.1, 0.1, 0.1, 0.0),
        max_speed_mps=0.3, max_altitude_m=0.3,
    ) == (True, "safe")
