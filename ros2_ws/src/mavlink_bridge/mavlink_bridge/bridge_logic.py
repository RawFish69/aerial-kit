"""Pure-Python control, envelope-clamping and safety helpers for mavlink_bridge."""

from __future__ import annotations

import math
from typing import Optional

_GRAVITY = 9.81
_MAX_BANK_RAD = math.pi * 0.5 - 1e-3


def is_fresh(last_time: Optional[float], now: float, timeout_sec: float) -> bool:
    """Return True iff ``last_time`` is finite and within ``[0, timeout_sec]`` before ``now``."""
    if last_time is None:
        return False
    if not (math.isfinite(last_time) and math.isfinite(now) and math.isfinite(timeout_sec)):
        return False
    if timeout_sec < 0.0:
        return False
    elapsed = now - last_time
    return 0.0 <= elapsed <= timeout_sec


def twist_to_body_frd(
    linear_x: float,
    linear_y: float,
    linear_z: float,
    angular_z: float,
    *,
    stale: bool,
    yaw_rate_sign: float,
    max_airspeed_mps: float,
    max_climb_rate_mps: float,
    max_yaw_rate_rps: float,
) -> tuple[float, float, float, float]:
    """Convert a backend Twist (+Y forward, +X right, +Z up) into clamped MAVLink FRD velocity.

    Returns zeros when stale or when any command component is non-finite.
    """
    if stale:
        return (0.0, 0.0, 0.0, 0.0)
    vals = (
        float(linear_x),
        float(linear_y),
        float(linear_z),
        float(angular_z),
        float(yaw_rate_sign),
    )
    if not all(math.isfinite(v) for v in vals):
        return (0.0, 0.0, 0.0, 0.0)

    lx, ly, lz, az, sign = vals
    vx_mav = ly
    vy_mav = lx
    vz_mav = -lz
    yaw_rate = sign * az

    max_xy = max(0.0, float(max_airspeed_mps))
    max_vz = max(0.0, float(max_climb_rate_mps))
    max_wz = max(0.0, float(max_yaw_rate_rps))

    horizontal_speed = math.hypot(vx_mav, vy_mav)
    if horizontal_speed > max_xy:
        scale = max_xy / max(horizontal_speed, 1e-6)
        vx_mav *= scale
        vy_mav *= scale
    vz_mav = max(-max_vz, min(max_vz, vz_mav))
    yaw_rate = max(-max_wz, min(max_wz, yaw_rate))
    return (vx_mav, vy_mav, vz_mav, yaw_rate)


def airspeed_nav_to_body_frd(
    *,
    valid: bool,
    airspeed_mps: float,
    bank_rad: float,
    climb_rate_mps: float,
    max_airspeed_mps: float,
    max_climb_rate_mps: float,
    max_yaw_rate_rps: float,
) -> Optional[tuple[float, float, float, float]]:
    """Convert an AirspeedNav command to clamped MAVLink BODY_NED velocity + yaw rate.

    Returns ``None`` if invalid or containing non-finite values.
    """
    if not valid:
        return None
    airspeed = float(airspeed_mps)
    bank = float(bank_rad)
    climb = float(climb_rate_mps)
    if not (math.isfinite(airspeed) and math.isfinite(bank) and math.isfinite(climb)):
        return None

    max_v = max(0.0, float(max_airspeed_mps))
    max_vz = max(0.0, float(max_climb_rate_mps))
    max_wz = max(0.0, float(max_yaw_rate_rps))

    airspeed = max(0.0, min(max_v, airspeed))
    climb = max(-max_vz, min(max_vz, climb))
    clamped_bank = max(-_MAX_BANK_RAD, min(_MAX_BANK_RAD, bank))
    yaw_rate = _GRAVITY * math.tan(clamped_bank) / max(airspeed, 1.0)
    if not math.isfinite(yaw_rate):
        yaw_rate = math.copysign(max_wz, yaw_rate)
    yaw_rate = max(-max_wz, min(max_wz, yaw_rate))
    return (airspeed, 0.0, -climb, yaw_rate)


def can_disarm_safely(
    *,
    fc_armed: bool,
    local_pos: Optional[tuple[float, float, float, float, float, float]],
    max_speed_mps: float,
    max_altitude_m: float,
) -> tuple[bool, str]:
    """Check whether sending a disarm command is safe given LOCAL_POSITION_NED telemetry."""
    if not fc_armed:
        return (False, "already_disarmed")
    if local_pos is None:
        return (False, "no_position_telemetry")
    vals = tuple(float(v) for v in local_pos)
    if len(vals) != 6 or not all(math.isfinite(v) for v in vals):
        return (False, "non_finite_telemetry")
    _, _, z_ned, vx, vy, vz = vals
    altitude = -z_ned
    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
    if speed <= max_speed_mps and altitude <= max_altitude_m:
        return (True, "safe")
    return (False, f"above_threshold(alt={altitude:.2f},speed={speed:.2f})")
