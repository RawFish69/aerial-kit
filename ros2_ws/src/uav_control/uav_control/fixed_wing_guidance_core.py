"""Pure-Python waypoint and navigation helpers for fixed_wing_guidance_node."""

from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np


def _finite_vec(values: Any, min_len: int, name: str) -> np.ndarray:
    arr = np.asarray(values, dtype=float)
    if arr.ndim != 1 or arr.size < min_len:
        raise ValueError(f"{name} must be a 1-D vector of length >= {min_len}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must contain only finite values")
    return arr


def active_waypoint(
    waypoints: Sequence[Any],
    position: Any,
    index: int,
    default_radius: float,
) -> tuple[int, Any | None, np.ndarray | None]:
    """Advance through waypoints already inside their horizontal acceptance radius."""
    if isinstance(default_radius, bool) or not (
        math.isfinite(default_radius) and float(default_radius) > 0.0
    ):
        raise ValueError(f"default_radius must be positive and finite, got {default_radius!r}")
    pos = _finite_vec(position, 2, "position")
    default_r = float(default_radius)
    idx = min(max(int(index), 0), len(waypoints))
    while idx < len(waypoints):
        wp = waypoints[idx]
        target = np.array(
            [
                float(wp.pose.position.x),
                float(wp.pose.position.y),
                float(wp.pose.position.z),
            ],
            dtype=float,
        )
        if not np.all(np.isfinite(target)):
            raise ValueError(f"waypoint {idx} position must be finite")
        raw_radius = float(wp.acceptance_radius_m)
        radius = raw_radius if (math.isfinite(raw_radius) and raw_radius > 0.0) else default_r
        # Fixed-wing altitude is held by TECS independently. Waypoint arrival
        # is therefore horizontal: a small vertical-energy transient must not
        # make the aircraft orbit a point it has already overflown.
        horizontal = math.hypot(float(pos[0]) - float(target[0]), float(pos[1]) - float(target[1]))
        if horizontal > radius:
            return idx, wp, target
        idx += 1
    return idx, None, None


def select_cruise_airspeed(desired_speed_mps: float, default_airspeed_mps: float) -> float:
    """Return a positive finite cruise airspeed, falling back to ``default_airspeed_mps``."""
    if isinstance(default_airspeed_mps, bool) or not (
        math.isfinite(default_airspeed_mps) and float(default_airspeed_mps) > 0.0
    ):
        raise ValueError(
            f"default_airspeed_mps must be positive and finite, got {default_airspeed_mps!r}"
        )
    if isinstance(desired_speed_mps, bool):
        return float(default_airspeed_mps)
    desired = float(desired_speed_mps)
    if math.isfinite(desired) and desired > 0.0:
        return desired
    return float(default_airspeed_mps)


def normalize_quaternion(x: float, y: float, z: float, w: float) -> np.ndarray | None:
    """Return unit quaternion ``[w, x, y, z]`` or ``None`` if non-finite or zero-norm."""
    q = np.array([float(w), float(x), float(y), float(z)], dtype=float)
    if not np.all(np.isfinite(q)):
        return None
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    return q / norm


def nav_command_from_target(
    target_out: Any,
    cruise_airspeed_mps: float,
    velocity: Any,
) -> tuple[float, float, float] | None:
    """Convert an L1/TECS controller output to ``(airspeed_mps, bank_rad, climb_rate_mps)``.

    Returns ``None`` if no wrench was produced or if any command input is non-finite.
    """
    if getattr(target_out, "wrench", None) is None:
        return None
    if isinstance(cruise_airspeed_mps, bool):
        return None
    airspeed_cmd = float(cruise_airspeed_mps)
    if not (math.isfinite(airspeed_cmd) and airspeed_cmd > 0.0):
        return None
    vel = np.asarray(velocity, dtype=float)
    if vel.ndim != 1 or vel.size != 3 or not np.all(np.isfinite(vel)):
        return None
    metadata = getattr(target_out, "metadata", None)
    if not isinstance(metadata, dict):
        return None
    try:
        bank_cmd = float(metadata["bank_cmd"])
        pitch_cmd = float(metadata["pitch_cmd"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(bank_cmd) and math.isfinite(pitch_cmd)):
        return None
    airspeed = max(float(np.linalg.norm(vel)), 1.0)
    climb_rate = airspeed * math.sin(pitch_cmd)
    if not math.isfinite(climb_rate):
        return None
    return (airspeed_cmd, bank_cmd, climb_rate)
