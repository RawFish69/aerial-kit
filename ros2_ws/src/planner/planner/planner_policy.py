"""Pure-Python policy and bounds helpers for planner_server_node."""

from __future__ import annotations

import math
from typing import Any, Sequence

OBSTACLE_SOURCES = ("auto", "generated", "topic")


def validate_obstacle_source(source: str) -> str:
    """Normalise and validate ``obstacle_source``."""
    normalized = str(source).strip().lower()
    if normalized not in OBSTACLE_SOURCES:
        raise ValueError(
            f"obstacle_source must be auto, generated or topic, got {normalized!r}"
        )
    return normalized


def select_obstacles(obstacle_source: str, published_obstacles: Any) -> Any:
    """Choose published obstacles or ``None`` (generate from terrain config)."""
    source = validate_obstacle_source(obstacle_source)
    if source == "generated":
        return None
    if published_obstacles is None:
        if source == "topic":
            raise RuntimeError(
                'obstacle_source is "topic" but nothing has arrived on the obstacle topic yet'
            )
        return None
    return published_obstacles


def validate_endpoints(start: Sequence[float], goal: Sequence[float]) -> tuple[list[float], list[float]]:
    """Convert start/goal to 3-element float lists and reject non-finite coordinates."""
    s = [float(start[0]), float(start[1]), float(start[2])]
    g = [float(goal[0]), float(goal[1]), float(goal[2])]
    if not all(math.isfinite(v) for v in (*s, *g)):
        raise ValueError("start and goal coordinates must be finite")
    return s, g


def effective_collision_inflation(requested: float, default_inflation: float) -> float:
    """Return finite, non-negative inflation margin; reject non-finite values."""
    req = float(requested)
    default_val = float(default_inflation)
    if not math.isfinite(req):
        raise ValueError(f"collision_inflation_m must be finite, got {requested!r}")
    if not math.isfinite(default_val):
        raise ValueError(f"default_collision_inflation_m must be finite, got {default_inflation!r}")
    if req > 0.0:
        return req
    return max(0.0, default_val)


def planner_options_for(
    planner_type: str,
    *,
    terrain_clearance_m: float,
    astar_grid_resolution_m: float,
    rrt_step_size_m: float,
    rrt_goal_tolerance_m: float,
    rrt_max_iterations: int,
    rrt_goal_sample_rate: float,
    rrt_star_rewire_radius_m: float,
) -> dict[str, float | int]:
    """Build planner-specific options dict."""
    planner_key = str(planner_type).lower().strip()
    options: dict[str, float | int] = {
        "terrain_clearance": float(terrain_clearance_m),
    }
    if planner_key == "astar":
        options["grid_resolution"] = float(astar_grid_resolution_m)
    if planner_key in {"rrt", "rrt*", "rrtstar", "rrt_star"}:
        options["rrt_step_size"] = float(rrt_step_size_m)
        options["goal_tolerance"] = float(rrt_goal_tolerance_m)
        options["rrt_max_iterations"] = int(rrt_max_iterations)
    if planner_key in {"rrt*", "rrtstar", "rrt_star"}:
        options["rrt_goal_sample_rate"] = float(rrt_goal_sample_rate)
        if float(rrt_star_rewire_radius_m) > 0.0:
            options["rrt_star_rewire_radius"] = float(rrt_star_rewire_radius_m)
    return options


def normalize_request_altitudes(
    start: list[float],
    goal: list[float],
    *,
    path_z_mode: str,
    low_corridor_altitude_m: float,
) -> tuple[list[float], list[float]]:
    """Adjust request altitudes for ``low_corridor`` mode."""
    if path_z_mode != "low_corridor":
        return start, goal
    corridor_z = max(0.0, float(low_corridor_altitude_m))
    return [start[0], start[1], corridor_z], [goal[0], goal[1], corridor_z]


def apply_path_z_policy(
    points: Sequence[Sequence[float]],
    start_xyz: Sequence[float],
    goal_xyz: Sequence[float],
    *,
    path_z_mode: str,
    low_corridor_altitude_m: float,
    max_path_altitude_m: float,
    low_corridor_blend_start_goal: bool,
) -> list[list[float]]:
    """Apply the configured altitude policy to planned waypoints."""
    if path_z_mode == "goal_altitude":
        return [[float(p[0]), float(p[1]), float(p[2])] for p in points]

    if path_z_mode == "low_corridor":
        if not points:
            return []
        corridor_z = float(low_corridor_altitude_m)
        z_cap = max(corridor_z, float(max_path_altitude_m))
        adjusted: list[list[float]] = []
        last_index = len(points) - 1
        for i, p in enumerate(points):
            p_list = [float(p[0]), float(p[1]), float(p[2])]
            if low_corridor_blend_start_goal and i == 0:
                p_list[2] = float(start_xyz[2])
            elif low_corridor_blend_start_goal and i == last_index:
                p_list[2] = float(goal_xyz[2])
            else:
                p_list[2] = corridor_z
            p_list[2] = max(0.0, min(z_cap, p_list[2]))
            adjusted.append(p_list)
        return adjusted

    if path_z_mode == "terrain_relative":
        return [[float(p[0]), float(p[1]), float(p[2])] for p in points]

    return [[float(p[0]), float(p[1]), float(p[2])] for p in points]


def marker_split(
    n_points: int,
    active_waypoint_index: int,
    complete: bool,
) -> tuple[int, int, int]:
    """Compute bounded ``(active_idx, completed_end, remaining_start)`` indices for path markers."""
    n = max(0, int(n_points))
    if n == 0:
        return (0, 0, 0)
    if complete:
        active_idx = n
    else:
        active_idx = max(0, min(int(active_waypoint_index), n - 1))
    completed_end = max(0, min(active_idx + 1, n))
    remaining_start = max(0, min(active_idx, n - 1))
    return (active_idx, completed_end, remaining_start)
