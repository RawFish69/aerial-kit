import math

import pytest

from planner.planner_policy import (
    apply_path_z_policy,
    effective_collision_inflation,
    marker_split,
    normalize_request_altitudes,
    planner_options_for,
    select_obstacles,
    validate_endpoints,
    validate_obstacle_source,
)


def test_obstacle_source_selection():
    assert validate_obstacle_source(" Auto ") == "auto"
    with pytest.raises(ValueError, match="obstacle_source"):
        validate_obstacle_source("bogus")

    assert select_obstacles("generated", ["tree"]) is None
    assert select_obstacles("auto", None) is None
    assert select_obstacles("auto", ["tree"]) == ["tree"]
    assert select_obstacles("topic", []) == []
    with pytest.raises(RuntimeError, match="nothing has arrived"):
        select_obstacles("topic", None)


def test_endpoints_and_collision_inflation_reject_non_finite_values():
    s, g = validate_endpoints([1, 2, 3], [4, 5, 6])
    assert s == [1.0, 2.0, 3.0] and g == [4.0, 5.0, 6.0]
    with pytest.raises(ValueError, match="finite"):
        validate_endpoints([math.nan, 0.0, 0.0], [1.0, 1.0, 1.0])
    with pytest.raises(ValueError, match="finite"):
        validate_endpoints([0.0, 0.0, 0.0], [1.0, math.inf, 1.0])

    assert effective_collision_inflation(2.0, 1.5) == 2.0
    assert effective_collision_inflation(0.0, 1.5) == 1.5
    assert effective_collision_inflation(-1.0, -0.5) == 0.0
    with pytest.raises(ValueError, match="finite"):
        effective_collision_inflation(math.inf, 1.5)
    with pytest.raises(ValueError, match="finite"):
        effective_collision_inflation(0.0, math.nan)


def test_planner_options_match_planner_family():
    astar = planner_options_for(
        "astar", terrain_clearance_m=2.0, astar_grid_resolution_m=1.5,
        rrt_step_size_m=5.0, rrt_goal_tolerance_m=2.0, rrt_max_iterations=4000,
        rrt_goal_sample_rate=0.12, rrt_star_rewire_radius_m=0.0,
    )
    assert astar == {"terrain_clearance": 2.0, "grid_resolution": 1.5}

    rrt_star = planner_options_for(
        "rrt*", terrain_clearance_m=2.0, astar_grid_resolution_m=1.5,
        rrt_step_size_m=5.0, rrt_goal_tolerance_m=2.0, rrt_max_iterations=4000,
        rrt_goal_sample_rate=0.12, rrt_star_rewire_radius_m=8.0,
    )
    assert rrt_star["rrt_max_iterations"] == 4000
    assert rrt_star["rrt_goal_sample_rate"] == 0.12
    assert rrt_star["rrt_star_rewire_radius"] == 8.0


def test_altitude_normalization_and_z_policy():
    s, g = normalize_request_altitudes(
        [0.0, 0.0, 10.0], [5.0, 5.0, 12.0],
        path_z_mode="low_corridor", low_corridor_altitude_m=3.0,
    )
    assert s[2] == 3.0 and g[2] == 3.0
    s_neg, g_neg = normalize_request_altitudes(
        [0.0, 0.0, 1.0], [2.0, 2.0, 1.0],
        path_z_mode="low_corridor", low_corridor_altitude_m=-2.0,
    )
    assert s_neg[2] == 0.0 and g_neg[2] == 0.0

    pts = [[0.0, 0.0, 1.0], [5.0, 0.0, 9.0], [10.0, 0.0, 1.0]]
    blended = apply_path_z_policy(
        pts, [0.0, 0.0, 1.0], [10.0, 0.0, 8.0],
        path_z_mode="low_corridor", low_corridor_altitude_m=3.0,
        max_path_altitude_m=6.0, low_corridor_blend_start_goal=True,
    )
    assert [p[2] for p in blended] == [1.0, 3.0, 6.0]

    preserved = apply_path_z_policy(
        pts, [0.0, 0.0, 1.0], [10.0, 0.0, 8.0],
        path_z_mode="terrain_relative", low_corridor_altitude_m=3.0,
        max_path_altitude_m=6.0, low_corridor_blend_start_goal=False,
    )
    assert [p[2] for p in preserved] == [1.0, 9.0, 1.0]


def test_marker_split_handles_empty_out_of_range_and_complete():
    assert marker_split(0, 0, False) == (0, 0, 0)
    assert marker_split(5, -3, False) == (0, 1, 0)
    assert marker_split(5, 99, False) == (4, 5, 4)
    assert marker_split(5, 2, True) == (5, 5, 4)
    assert marker_split(5, 2, False) == (2, 3, 2)
