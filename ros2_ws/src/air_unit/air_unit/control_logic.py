"""Pure-Python control, clamping, and safety helpers for air_unit nodes."""

from __future__ import annotations

import math
from typing import Iterable, Optional


def elapsed_sec_safe(now_ns: int, then_ns: int) -> float:
    """Return non-negative elapsed seconds between two integer nanosecond stamps."""
    return max(0.0, (int(now_ns) - int(then_ns)) / 1e9)


def is_zero_twist(values: Iterable[float], *, abs_tol: float = 1e-6) -> bool:
    """Return True iff every twist component is finite and within ``abs_tol`` of zero."""
    if not (math.isfinite(abs_tol) and abs_tol >= 0.0):
        raise ValueError(f"abs_tol must be finite and non-negative, got {abs_tol!r}")
    items = [float(v) for v in values]
    if not all(math.isfinite(v) for v in items):
        return False
    return all(math.isclose(v, 0.0, abs_tol=abs_tol) for v in items)


def manual_twist_from_sticks(
    pitch: float,
    roll: float,
    throttle: float,
    yaw: float,
    *,
    scale_xy: float,
    scale_z: float,
    scale_yaw: float,
) -> tuple[float, float, float, float]:
    """Scale manual stick values to ``(vx, vy, vz, yaw_rate)``; zero on non-finite input."""
    vals = (
        float(pitch),
        float(roll),
        float(throttle),
        float(yaw),
        float(scale_xy),
        float(scale_z),
        float(scale_yaw),
    )
    if not all(math.isfinite(v) for v in vals):
        return (0.0, 0.0, 0.0, 0.0)
    p, r, t, y, s_xy, s_z, s_yaw = vals
    return (p * s_xy, r * s_xy, (t - 0.5) * 2.0 * s_z, y * s_yaw)


def compute_hover_twist(
    vx: float,
    vy: float,
    vz: float,
    altitude: Optional[float],
    target_altitude: Optional[float],
    *,
    damping_xy: float,
    damping_z: float,
    alt_kp: float,
    max_xy_speed: float,
    max_z_speed: float,
) -> tuple[float, float, float]:
    """Compute clamped hover-hold linear velocity ``(vx, vy, vz)``; zero on non-finite input."""
    vals = (
        float(vx),
        float(vy),
        float(vz),
        float(damping_xy),
        float(damping_z),
        float(alt_kp),
        float(max_xy_speed),
        float(max_z_speed),
    )
    if not all(math.isfinite(v) for v in vals):
        return (0.0, 0.0, 0.0)
    vx_f, vy_f, vz_f, damp_xy, damp_z, kp_alt, max_xy, max_z = vals
    max_xy = max(0.0, max_xy)
    max_z = max(0.0, max_z)
    out_x = max(-max_xy, min(max_xy, -damp_xy * vx_f))
    out_y = max(-max_xy, min(max_xy, -damp_xy * vy_f))
    if (
        altitude is not None
        and target_altitude is not None
        and math.isfinite(float(altitude))
        and math.isfinite(float(target_altitude))
    ):
        alt_err = float(target_altitude) - float(altitude)
        z_cmd = kp_alt * alt_err - damp_z * vz_f
    else:
        z_cmd = -damp_z * vz_f
    out_z = max(-max_z, min(max_z, z_cmd))
    return (out_x, out_y, out_z)


def yaw_from_quat(x: float, y: float, z: float, w: float) -> Optional[float]:
    """Extract yaw [rad] from quaternion ``(x, y, z, w)``; ``None`` if invalid."""
    vals = (float(x), float(y), float(z), float(w))
    if not all(math.isfinite(v) for v in vals):
        return None
    qx, qy, qz, qw = vals
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle_rad: float) -> float:
    """Wrap a finite angle in radians to ``[-pi, pi]``."""
    a = float(angle_rad)
    if not math.isfinite(a):
        raise ValueError(f"angle_rad must be finite, got {angle_rad!r}")
    return math.atan2(math.sin(a), math.cos(a))


def approach_speed_scale(
    dist: float,
    acceptance: float,
    slowdown_dist: float,
    min_scale: float,
) -> float:
    """Linear speed ramp factor in ``[min_scale, 1.0]`` when approaching a waypoint."""
    vals = (float(dist), float(acceptance), float(slowdown_dist), float(min_scale))
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("approach_speed_scale arguments must be finite")
    dist_f, acc_f, slow_f, min_f = vals
    slow = max(0.0, slow_f)
    lo = max(0.05, min(1.0, min_f))
    if slow <= 0.0 or dist_f >= slow:
        return 1.0
    if dist_f <= acc_f:
        return lo
    span = max(1e-6, slow - acc_f)
    t = max(0.0, min(1.0, (dist_f - acc_f) / span))
    return lo + (1.0 - lo) * t


def limit_cmd_slew(
    current: tuple[float, float, float],
    previous: Optional[tuple[float, float, float]],
    dt: float,
    max_accel: float,
) -> tuple[float, float, float]:
    """Rate-limit a 3-D velocity command; return zeros if ``current`` is non-finite."""
    cur = (float(current[0]), float(current[1]), float(current[2]))
    if not all(math.isfinite(v) for v in cur):
        return (0.0, 0.0, 0.0)
    if previous is None:
        return cur
    prev = (float(previous[0]), float(previous[1]), float(previous[2]))
    if (
        not all(math.isfinite(v) for v in prev)
        or not math.isfinite(dt)
        or not math.isfinite(max_accel)
        or max_accel <= 0.0
        or dt <= 1e-6
    ):
        return cur
    max_delta = float(max_accel) * float(dt)
    return (
        prev[0] + max(-max_delta, min(max_delta, cur[0] - prev[0])),
        prev[1] + max(-max_delta, min(max_delta, cur[1] - prev[1])),
        prev[2] + max(-max_delta, min(max_delta, cur[2] - prev[2])),
    )


def compute_mission_velocity(
    pos: tuple[float, float, float],
    target: tuple[float, float, float],
    vel: tuple[float, float, float],
    yaw: Optional[float],
    *,
    position_kp: float,
    altitude_gain: float,
    damping_xy: float,
    damping_z: float,
    desired_speed_mps: float,
    max_speed_mps: float,
    max_xy_speed_mps: float,
    max_z_speed_mps: float,
    acceptance_radius_m: float,
    slowdown_distance_m: float,
    min_speed_scale: float,
    heading_control_enabled: bool,
    yaw_kp: float,
    max_yaw_rate_rps: float,
    heading_min_xy_error_m: float,
    yaw_alignment_min_speed_scale: float,
    command_frame: str,
) -> tuple[float, float, float, float, float]:
    """Compute mission tracking ``(vx, vy, vz, yaw_rate, dist)``; zeros on non-finite inputs."""
    pos_f = (float(pos[0]), float(pos[1]), float(pos[2]))
    tgt_f = (float(target[0]), float(target[1]), float(target[2]))
    vel_f = (float(vel[0]), float(vel[1]), float(vel[2]))
    params = (
        float(position_kp),
        float(altitude_gain),
        float(damping_xy),
        float(damping_z),
        float(max_speed_mps),
        float(max_xy_speed_mps),
        float(max_z_speed_mps),
        float(acceptance_radius_m),
        float(slowdown_distance_m),
        float(min_speed_scale),
        float(yaw_kp),
        float(max_yaw_rate_rps),
        float(heading_min_xy_error_m),
        float(yaw_alignment_min_speed_scale),
    )
    if not all(math.isfinite(v) for v in (*pos_f, *tgt_f, *vel_f, *params)):
        return (0.0, 0.0, 0.0, 0.0, math.inf)
    if yaw is not None and not math.isfinite(float(yaw)):
        yaw_f: Optional[float] = None
    else:
        yaw_f = None if yaw is None else float(yaw)

    dx = tgt_f[0] - pos_f[0]
    dy = tgt_f[1] - pos_f[1]
    dz = tgt_f[2] - pos_f[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)

    vx_cmd = position_kp * dx - damping_xy * vel_f[0]
    vy_cmd = position_kp * dy - damping_xy * vel_f[1]
    vz_cmd = altitude_gain * dz - damping_z * vel_f[2]

    max_sp_cfg = max(0.1, float(max_speed_mps))
    desired = (
        float(desired_speed_mps)
        if math.isfinite(float(desired_speed_mps)) and float(desired_speed_mps) > 0.0
        else max_sp_cfg
    )
    max_speed = max(0.1, min(desired, max_sp_cfg))
    approach_scale = approach_speed_scale(
        dist=dist,
        acceptance=acceptance_radius_m,
        slowdown_dist=slowdown_distance_m,
        min_scale=min_speed_scale,
    )

    xy_norm = math.hypot(vx_cmd, vy_cmd)
    xy_limit = max(0.05, min(max_speed, max(0.0, float(max_xy_speed_mps))) * approach_scale)
    if xy_norm > xy_limit:
        xy_scale = xy_limit / max(xy_norm, 1e-6)
        vx_cmd *= xy_scale
        vy_cmd *= xy_scale

    z_limit = max(0.05, min(max_speed, max(0.0, float(max_z_speed_mps))) * approach_scale)
    vz_cmd = max(-z_limit, min(z_limit, vz_cmd))

    norm = math.sqrt(vx_cmd * vx_cmd + vy_cmd * vy_cmd + vz_cmd * vz_cmd)
    if norm > max_speed:
        scale = max_speed / max(norm, 1e-6)
        vx_cmd *= scale
        vy_cmd *= scale
        vz_cmd *= scale

    yaw_rate = 0.0
    if heading_control_enabled:
        xy_dist = math.hypot(dx, dy)
        if yaw_f is not None and xy_dist > max(0.05, float(heading_min_xy_error_m)):
            desired_yaw = math.atan2(-dx, dy)
            yaw_err = wrap_angle(desired_yaw - yaw_f)
            max_wz = abs(float(max_yaw_rate_rps))
            yaw_rate = max(-max_wz, min(max_wz, float(yaw_kp) * yaw_err))
            align = max(
                float(yaw_alignment_min_speed_scale),
                math.cos(min(abs(yaw_err), math.pi / 2.0)),
            )
            vx_cmd *= align
            vy_cmd *= align

    if str(command_frame).strip().lower() == "body" and yaw_f is not None:
        s = math.sin(yaw_f)
        c = math.cos(yaw_f)
        body_fwd = (-s * vx_cmd) + (c * vy_cmd)
        vx_cmd = 0.0
        vy_cmd = body_fwd

    return (vx_cmd, vy_cmd, vz_cmd, yaw_rate, dist)


def battery_percent_remaining(elapsed_sec: float, drain_per_sec: float) -> float:
    """Compute remaining battery percentage in ``[0.0, 100.0]``."""
    drain = float(drain_per_sec)
    if not (math.isfinite(drain) and drain >= 0.0):
        raise ValueError(f"drain_per_sec must be finite and non-negative, got {drain_per_sec!r}")
    elapsed = float(elapsed_sec)
    if not math.isfinite(elapsed):
        return 0.0
    return max(0.0, min(100.0, 100.0 - drain * max(0.0, elapsed)))


def linear_speed(vx: float, vy: float, vz: float) -> Optional[float]:
    """Euclidean speed magnitude; ``None`` if any component is non-finite."""
    vals = (float(vx), float(vy), float(vz))
    if not all(math.isfinite(v) for v in vals):
        return None
    return math.sqrt(vals[0] * vals[0] + vals[1] * vals[1] + vals[2] * vals[2])
