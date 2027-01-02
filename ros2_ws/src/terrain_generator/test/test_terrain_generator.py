"""Pure-Python tests for terrain_generator (no ROS required)."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_generator.forest_generator import generate_forest, generate_random_forest
from terrain_generator.markers import marker_specs_from_obstacles
from terrain_generator.mountains_generator import generate_mountain_ridge, generate_mountains
from terrain_generator.obstacles import (
    BoxObstacle,
    CylinderObstacle,
    HeightFieldTerrain,
    is_point_in_collision,
)
from terrain_generator.plains_generator import generate_empty_plains, generate_plains


def test_obstacles_collision_and_validation() -> None:
    cyl = CylinderObstacle([5.0, 5.0, 0.0], height=10.0, radius=2.0)
    assert cyl.is_inside([5.0, 5.0])
    assert cyl.is_inside([6.5, 5.0, 5.0])
    assert not cyl.is_inside([8.0, 5.0, 5.0])
    assert is_point_in_collision([5.0, 5.0, 5.0], [cyl])

    box = BoxObstacle([10.0, 10.0, 2.0], size=[4.0, 2.0, 4.0])
    assert box.is_inside([11.5, 10.5, 3.5])
    assert not box.is_inside([13.0, 10.0, 2.0])

    with pytest.raises(ValueError):
        CylinderObstacle([float("nan"), 0.0, 0.0], height=1.0, radius=1.0)
    with pytest.raises(ValueError):
        CylinderObstacle([0.0, 0.0, 0.0], height=-1.0, radius=1.0)
    with pytest.raises(ValueError):
        BoxObstacle([0.0, 0.0, 0.0], size=[1.0, -1.0, 1.0])
    with pytest.raises(ValueError):
        cyl.is_inside([float("inf"), 0.0, 0.0])
    with pytest.raises(ValueError):
        box.is_inside([1.0, 2.0, 3.0, 4.0])
    with pytest.raises(ValueError):
        is_point_in_collision([float("nan"), 0.0, 0.0], [])


def test_heightfield_validation_and_queries() -> None:
    xs = np.array([0.0, 5.0, 10.0])
    ys = np.array([0.0, 5.0])
    heights = np.array([[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]])
    hf = HeightFieldTerrain(xs, ys, heights)
    assert not hf.is_inside([5.0, 5.0])
    assert hf.is_inside([5.0, 5.0, 2.0])
    assert not hf.is_inside([5.0, 5.0, 10.0])
    with pytest.raises(ValueError):
        hf.height_at(float("nan"), 0.0)
    with pytest.raises(ValueError):
        HeightFieldTerrain(np.array([10.0, 0.0]), ys, np.zeros((2, 2)))
    with pytest.raises(ValueError):
        HeightFieldTerrain(xs, ys, np.full((3, 2), float("nan")))


def test_forest_and_random_forest_guards() -> None:
    np.random.seed(0)
    trees = generate_forest([40.0, 40.0, 20.0], grid_size=4, density=1.0, start_pos=[0.0, 0.0, 0.0])
    assert trees
    # Trees larger than grid cells are safely skipped rather than crashing np.random.uniform.
    assert generate_forest([2.0, 2.0, 10.0], grid_size=4, radius_range=(1.0, 1.5), density=1.0) == []
    assert generate_random_forest([1.0, 1.0, 10.0], num_trees=5, radius_range=(1.0, 1.5)) == []

    with pytest.raises(ValueError):
        generate_forest([40.0, 40.0, 20.0], grid_size=0)
    with pytest.raises(ValueError):
        generate_forest([40.0, 40.0, 20.0], density=1.5)
    with pytest.raises(ValueError):
        generate_forest([float("nan"), 40.0, 20.0])
    with pytest.raises(ValueError):
        generate_random_forest([40.0, 40.0, 20.0], num_trees=-1)
    with pytest.raises(ValueError):
        generate_random_forest([40.0, 40.0, 20.0], radius_range=(2.0, 1.0))


def test_plains_and_mountains_and_ridge_guards() -> None:
    np.random.seed(1)
    assert generate_empty_plains([20.0, 20.0, 10.0]) == []
    assert generate_plains([20.0, 20.0, 10.0], num_obstacles=5, obstacle_types=[]) == []
    plains = generate_plains([50.0, 50.0, 20.0], num_obstacles=12, start_pos=[0.0, 0.0, 0.0])
    assert len(plains) <= 12
    assert generate_plains([0.4, 0.4, 5.0], num_obstacles=5) == []

    with pytest.raises(ValueError):
        generate_plains([float("inf"), 10.0, 10.0])
    with pytest.raises(ValueError):
        generate_plains([10.0, 10.0, 10.0], num_obstacles=-2)

    mnt = generate_mountains([60.0, 60.0, 30.0], num_peaks=4, grid_resolution=15.0)
    assert isinstance(mnt[0], HeightFieldTerrain)
    ridge = generate_mountain_ridge([100.0, 100.0, 50.0], num_peaks=5)
    assert len(ridge) == 5

    with pytest.raises(ValueError):
        generate_mountain_ridge([100.0, 100.0, 50.0], num_peaks=0)
    with pytest.raises(ValueError):
        generate_mountains([60.0, 60.0, 30.0], grid_resolution=0.0)
    with pytest.raises(ValueError):
        generate_mountains([60.0, 60.0, 30.0], height_range=(10.0, 2.0))


def test_marker_specs_skips_heightfield_and_degenerate_obstacles() -> None:
    hf = HeightFieldTerrain(np.array([0.0, 1.0]), np.array([0.0, 1.0]), np.zeros((2, 2)))
    cyl = CylinderObstacle([2.0, 3.0, 0.0], height=6.0, radius=0.5)
    box = BoxObstacle([4.0, 5.0, 0.0], size=[2.0, 4.0, 2.0])
    zero_cyl = CylinderObstacle([0.0, 0.0, 0.0], height=0.0, radius=1.0)
    zero_box = BoxObstacle([0.0, 0.0, 0.0], size=[1.0, 0.0, 1.0])

    specs = marker_specs_from_obstacles([hf, cyl, box, zero_cyl, zero_box])
    assert specs == [
        {"kind": "cylinder", "position": (2.0, 3.0, 3.0), "scale": (1.0, 1.0, 6.0)},
        {"kind": "cube", "position": (4.0, 5.0, 1.0), "scale": (2.0, 4.0, 2.0)},
    ]
