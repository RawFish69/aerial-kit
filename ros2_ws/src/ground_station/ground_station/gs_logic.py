"""Pure-Python validation, formatting, and planning helpers for ground_station nodes."""

from __future__ import annotations

import math
from typing import Any, Iterable, Optional, Sequence


def safe_loop_period(rate_hz: float, min_rate_hz: float = 1.0) -> float:
    """Validate ``rate_hz`` and return loop period in seconds."""
    if isinstance(rate_hz, bool) or not (math.isfinite(rate_hz) and float(rate_hz) > 0.0):
        raise ValueError(f"rate_hz must be positive and finite, got {rate_hz!r}")
    if isinstance(min_rate_hz, bool) or not (
        math.isfinite(min_rate_hz) and float(min_rate_hz) > 0.0
    ):
        raise ValueError(f"min_rate_hz must be positive and finite, got {min_rate_hz!r}")
    return 1.0 / max(float(rate_hz), float(min_rate_hz))


def quat_to_rpy_deg(x: float, y: float, z: float, w: float) -> Optional[tuple[float, float, float]]:
    """Roll, pitch, yaw in degrees from quaternion ``(x, y, z, w)``; ``None`` if invalid."""
    vals = (float(x), float(y), float(z), float(w))
    if not all(math.isfinite(v) for v in vals):
        return None
    qx, qy, qz, qw = vals
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.degrees(math.asin(sinp))
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return (roll, pitch, yaw)


def clip_teleop_state(
    vx: float,
    vy: float,
    vz: float,
    yaw_rate: float,
    scale: float,
    *,
    max_vxy: float,
    max_vz: float,
    max_yaw_rate: float,
    min_scale: float = 0.1,
    max_scale: float = 5.0,
) -> tuple[float, float, float, float, float]:
    """Clamp teleop velocities and scale, resetting non-finite state components safely."""
    for name, value in (
        ("max_vxy", max_vxy),
        ("max_vz", max_vz),
        ("max_yaw_rate", max_yaw_rate),
    ):
        if isinstance(value, bool) or not (math.isfinite(value) and float(value) >= 0.0):
            raise ValueError(f"{name} must be finite and non-negative, got {value!r}")
    if (
        isinstance(min_scale, bool)
        or isinstance(max_scale, bool)
        or not (math.isfinite(min_scale) and math.isfinite(max_scale))
        or min_scale <= 0.0
        or min_scale > max_scale
    ):
        raise ValueError("need 0 < min_scale <= max_scale and finite values")

    def _clean(v: float, fallback: float) -> float:
        vf = float(v)
        return vf if math.isfinite(vf) else fallback

    vxy_lim = float(max_vxy)
    vz_lim = float(max_vz)
    wz_lim = float(max_yaw_rate)
    return (
        max(-vxy_lim, min(vxy_lim, _clean(vx, 0.0))),
        max(-vxy_lim, min(vxy_lim, _clean(vy, 0.0))),
        max(-vz_lim, min(vz_lim, _clean(vz, 0.0))),
        max(-wz_lim, min(wz_lim, _clean(yaw_rate, 0.0))),
        max(float(min_scale), min(float(max_scale), _clean(scale, 1.0))),
    )


def validate_finite_command_fields(
    *,
    vx: float,
    vy: float,
    vz: float,
    yaw_rate: float,
    duration_sec: float,
    rate_hz: float,
    manual_roll: Optional[float] = None,
    manual_pitch: Optional[float] = None,
    manual_yaw: Optional[float] = None,
    manual_throttle: Optional[float] = None,
) -> None:
    """Validate CLI command arguments for finiteness and valid bounds."""
    for name, value in (
        ("vx", vx),
        ("vy", vy),
        ("vz", vz),
        ("yaw_rate", yaw_rate),
    ):
        if isinstance(value, bool) or not math.isfinite(float(value)):
            raise ValueError(f"{name} must be finite, got {value!r}")
    if isinstance(duration_sec, bool) or not (
        math.isfinite(float(duration_sec)) and float(duration_sec) >= 0.0
    ):
        raise ValueError(f"duration_sec must be finite and non-negative, got {duration_sec!r}")
    safe_loop_period(rate_hz)
    for name, value in (
        ("manual_roll", manual_roll),
        ("manual_pitch", manual_pitch),
        ("manual_yaw", manual_yaw),
        ("manual_throttle", manual_throttle),
    ):
        if value is not None and (isinstance(value, bool) or not math.isfinite(float(value))):
            raise ValueError(f"{name} must be finite, got {value!r}")


def build_planner_candidates(
    requested: str,
    policy: str,
    fallback_order: Sequence[str],
) -> list[str]:
    """Build ordered, deduplicated list of planner names for offboard planning."""
    candidates: list[str] = []
    req = str(requested).strip().lower()
    if req:
        candidates.append(req)
    policy_norm = str(policy).strip().lower()
    order = (
        (list(fallback_order) or ["astar", "rrt"])
        if policy_norm == "fallback_planner"
        else []
    )
    for name in order:
        norm = str(name).strip().lower()
        if norm and norm not in candidates:
            candidates.append(norm)
    return candidates


def build_inflation_candidates(
    requested_inflation: float,
    *,
    min_inflation: float = 1.0,
) -> list[float]:
    """Build deduplicated inflation retry sequence; reject non-finite inputs."""
    if isinstance(requested_inflation, bool) or not math.isfinite(float(requested_inflation)):
        raise ValueError(f"requested_inflation must be finite, got {requested_inflation!r}")
    if isinstance(min_inflation, bool) or not (
        math.isfinite(float(min_inflation)) and float(min_inflation) >= 0.0
    ):
        raise ValueError(f"min_inflation must be finite and non-negative, got {min_inflation!r}")
    req = float(requested_inflation)
    floor = float(min_inflation)
    out: list[float] = []
    for candidate in (req, req * 0.85, 1.5):
        clamped = max(floor, float(candidate))
        if all(abs(clamped - existing) > 1e-6 for existing in out):
            out.append(clamped)
    return out


def count_added_markers(
    markers: Iterable[Any],
    *,
    add_action: int = 0,
    delete_all_action: int = 3,
) -> int:
    """Count markers with ``action == add_action``, ignoring ``delete_all_action``."""
    count = 0
    for marker in markers:
        action = int(getattr(marker, "action", add_action))
        if action == delete_all_action:
            continue
        if action == add_action:
            count += 1
    return count
