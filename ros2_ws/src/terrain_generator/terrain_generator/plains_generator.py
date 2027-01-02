"""Plains terrain generator."""
import math
import numpy as np
from .obstacles import CylinderObstacle, BoxObstacle


def _validate_space_dim(space_dim) -> np.ndarray:
    dim = np.asarray(space_dim, dtype=float)
    if dim.ndim != 1 or dim.size != 3 or not np.all(np.isfinite(dim)):
        raise ValueError("space_dim must be 3 finite values")
    if dim[0] <= 0.0 or dim[1] <= 0.0 or dim[2] < 0.0:
        raise ValueError("space_dim x/y must be > 0 and z must be >= 0")
    return dim


def generate_plains(space_dim, num_obstacles=10, obstacle_types=None,
                    start_pos=None, min_start_distance=3.0,
                    local_cluster_radius=0.0):
    """
    Generate a plains terrain with sparse obstacles.

    Args:
        space_dim: Dimensions of the 3D space (x, y, z)
        num_obstacles: Number of obstacles to place
        obstacle_types: Sequence of obstacle types ('bush', 'rock', 'tree')
        start_pos: Start position to avoid
        min_start_distance: Minimum distance from start
        local_cluster_radius: If > 0, sample obstacles around start_pos within radius

    Returns:
        list: List of obstacle objects
    """
    obstacles = []
    dim = _validate_space_dim(space_dim)
    count = int(num_obstacles)
    if count < 0:
        raise ValueError(f"num_obstacles must be >= 0, got {num_obstacles!r}")
    types = list(('bush', 'rock') if obstacle_types is None else obstacle_types)
    if not types or count == 0:
        return obstacles

    if start_pos is None:
        start_pos = np.array([0.0, 0.0, 0.0])
    else:
        start_pos = np.asarray(start_pos, dtype=float)
        if start_pos.ndim != 1 or start_pos.size < 2 or not np.all(np.isfinite(start_pos)):
            raise ValueError("start_pos must contain at least 2 finite values")

    if not (math.isfinite(float(min_start_distance)) and float(min_start_distance) >= 0.0):
        raise ValueError("min_start_distance must be finite and >= 0")
    if not (math.isfinite(float(local_cluster_radius)) and float(local_cluster_radius) >= 0.0):
        raise ValueError("local_cluster_radius must be finite and >= 0")
    min_dist = float(min_start_distance)
    cluster_radius = float(max(0.0, local_cluster_radius))

    def _sample_xy(margin_x: float, margin_y: float) -> tuple[float, float] | None:
        if margin_x >= float(dim[0]) - margin_x or margin_y >= float(dim[1]) - margin_y:
            return None
        if cluster_radius > 0.0:
            xmin = max(margin_x, float(start_pos[0]) - cluster_radius)
            xmax = min(float(dim[0]) - margin_x, float(start_pos[0]) + cluster_radius)
            ymin = max(margin_y, float(start_pos[1]) - cluster_radius)
            ymax = min(float(dim[1]) - margin_y, float(start_pos[1]) + cluster_radius)
            if xmin < xmax and ymin < ymax:
                return (
                    float(np.random.uniform(xmin, xmax)),
                    float(np.random.uniform(ymin, ymax)),
                )
        return (
            float(np.random.uniform(margin_x, float(dim[0]) - margin_x)),
            float(np.random.uniform(margin_y, float(dim[1]) - margin_y)),
        )

    for _ in range(count):
        obstacle_type = np.random.choice(types)

        if obstacle_type == 'bush':
            # Small cylindrical bushes
            radius = float(np.random.uniform(0.3, 0.8))
            height = float(np.random.uniform(0.5, 2.0))
            xy = _sample_xy(radius, radius)
            if xy is None:
                continue
            center = np.array([xy[0], xy[1], 0.0])

            if np.linalg.norm(center[:2] - start_pos[:2]) < (radius + min_dist):
                continue

            obstacles.append(CylinderObstacle(center=center, height=height, radius=radius))

        elif obstacle_type == 'rock':
            # Small box rocks
            size = np.random.uniform(0.5, 2.0, 3)
            size[2] = np.random.uniform(0.3, 1.5)  # Height
            xy = _sample_xy(float(size[0] / 2.0), float(size[1] / 2.0))
            if xy is None:
                continue
            center = np.array([xy[0], xy[1], 0.0])

            if np.linalg.norm(center[:2] - start_pos[:2]) < (float(size[0] / 2.0) + min_dist):
                continue

            obstacles.append(BoxObstacle(center=center, size=size))

        elif obstacle_type == 'tree':
            # Occasional small trees
            radius = float(np.random.uniform(0.4, 1.0))
            height = float(np.random.uniform(3.0, 8.0))
            xy = _sample_xy(radius, radius)
            if xy is None:
                continue
            center = np.array([xy[0], xy[1], 0.0])

            if np.linalg.norm(center[:2] - start_pos[:2]) < (radius + min_dist):
                continue

            obstacles.append(CylinderObstacle(center=center, height=height, radius=radius))

    return obstacles


def generate_empty_plains(space_dim):
    """
    Generate empty plains with no obstacles.

    Args:
        space_dim: Dimensions of the 3D space

    Returns:
        list: Empty list (no obstacles)
    """
    _validate_space_dim(space_dim)
    return []
