"""Forest terrain generator."""
import math
import numpy as np
from .obstacles import CylinderObstacle


def _validate_space_dim(space_dim) -> np.ndarray:
    dim = np.asarray(space_dim, dtype=float)
    if dim.ndim != 1 or dim.size != 3 or not np.all(np.isfinite(dim)):
        raise ValueError("space_dim must be 3 finite values")
    if dim[0] <= 0.0 or dim[1] <= 0.0 or dim[2] < 0.0:
        raise ValueError("space_dim x/y must be > 0 and z must be >= 0")
    return dim


def _validate_range(values, name: str) -> tuple[float, float]:
    lo, hi = float(values[0]), float(values[1])
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo < 0.0 or lo > hi:
        raise ValueError(f"{name} must be finite non-negative (min, max) with min <= max")
    return lo, hi


def _validate_start_pos(start_pos) -> np.ndarray:
    if start_pos is None:
        return np.array([0.0, 0.0, 0.0])
    arr = np.asarray(start_pos, dtype=float)
    if arr.ndim != 1 or arr.size < 2 or not np.all(np.isfinite(arr)):
        raise ValueError("start_pos must contain at least 2 finite values")
    return arr


def generate_forest(space_dim, grid_size=10, radius_range=(0.5, 1.5),
                    height_range=(5.0, 15.0), density=0.7,
                    start_pos=None, min_start_distance=3.0,
                    local_cluster_radius=0.0,
                    local_cluster_num_trees=0):
    """
    Generate a forest of cylindrical obstacles (trees) using a grid-based approach.

    Args:
        space_dim: Dimensions of the 3D space (x, y, z)
        grid_size: Number of grid cells along one axis
        radius_range: (min, max) radius for tree cylinders
        height_range: (min, max) height for tree cylinders
        density: Probability of placing a tree in each grid cell (0-1)
        start_pos: Start position (x, y, z) to avoid trees near start
        min_start_distance: Minimum distance from start position
        local_cluster_radius: If > 0, bias generation near start_pos
        local_cluster_num_trees: Extra random trees spawned inside local cluster radius

    Returns:
        list: List of CylinderObstacle objects
    """
    trees = []
    dim = _validate_space_dim(space_dim)
    grid_n = int(grid_size)
    if isinstance(grid_size, bool) or grid_n < 1:
        raise ValueError(f"grid_size must be an integer >= 1, got {grid_size!r}")
    r_lo, r_hi = _validate_range(radius_range, "radius_range")
    h_lo, h_hi = _validate_range(height_range, "height_range")
    dens = float(density)
    if not math.isfinite(dens) or not (0.0 <= dens <= 1.0):
        raise ValueError(f"density must be finite and in [0, 1], got {density!r}")
    min_dist = float(min_start_distance)
    if not (math.isfinite(min_dist) and min_dist >= 0.0):
        raise ValueError(f"min_start_distance must be finite and >= 0, got {min_start_distance!r}")
    cluster_r = float(local_cluster_radius)
    if not (math.isfinite(cluster_r) and cluster_r >= 0.0):
        raise ValueError(f"local_cluster_radius must be finite and >= 0, got {local_cluster_radius!r}")
    start_arr = _validate_start_pos(start_pos)

    # Calculate grid cell size
    grid_cell_size_x = float(dim[0]) / grid_n
    grid_cell_size_y = float(dim[1]) / grid_n

    cluster_radius = max(0.0, cluster_r)

    # Iterate over grid cells
    for i in range(grid_n):
        for j in range(grid_n):
            if cluster_radius > 0.0:
                cell_center = np.array([
                    (i + 0.5) * grid_cell_size_x,
                    (j + 0.5) * grid_cell_size_y,
                ])
                if np.linalg.norm(cell_center - start_arr[:2]) > cluster_radius:
                    continue
            # Skip based on density
            if np.random.rand() > dens:
                continue

            # Compute cell bounds
            cell_min_x = i * grid_cell_size_x
            cell_max_x = (i + 1) * grid_cell_size_x
            cell_min_y = j * grid_cell_size_y
            cell_max_y = (j + 1) * grid_cell_size_y

            # Randomly place a tree within the grid cell
            radius = float(np.random.uniform(r_lo, r_hi))
            height = float(np.random.uniform(h_lo, h_hi))

            # Ensure tree fits within cell (avoid inverted uniform bounds)
            lo_x, hi_x = cell_min_x + radius, cell_max_x - radius
            lo_y, hi_y = cell_min_y + radius, cell_max_y - radius
            if lo_x > hi_x or lo_y > hi_y:
                continue
            x = float(np.random.uniform(lo_x, hi_x))
            y = float(np.random.uniform(lo_y, hi_y))
            center = np.array([x, y, 0.0])

            # Check if too close to start position
            if np.linalg.norm(center[:2] - start_arr[:2]) < (radius + min_dist):
                continue

            trees.append(CylinderObstacle(center=center, height=height, radius=radius))

    # Add an optional dense local patch independent of the coarse global grid.
    extra_local = int(max(0, local_cluster_num_trees))
    if cluster_radius > 0.0 and extra_local > 0:
        trees.extend(
            generate_random_forest(
                space_dim=dim,
                num_trees=extra_local,
                radius_range=(r_lo, r_hi),
                height_range=(h_lo, h_hi),
                start_pos=start_arr,
                min_start_distance=min_dist,
                sample_center_xy=start_arr[:2],
                sample_radius=cluster_radius,
                existing_trees=trees,
            )
        )

    return trees


def generate_random_forest(space_dim, num_trees=50, radius_range=(0.5, 1.5),
                            height_range=(5.0, 15.0), start_pos=None,
                            min_start_distance=3.0,
                            sample_center_xy=None,
                            sample_radius=0.0,
                            existing_trees=None):
    """
    Generate a random forest without grid structure.

    Args:
        space_dim: Dimensions of the 3D space (x, y, z)
        num_trees: Number of trees to generate
        radius_range: (min, max) radius for tree cylinders
        height_range: (min, max) height for tree cylinders
        start_pos: Start position to avoid
        min_start_distance: Minimum distance from start
        sample_center_xy: Optional XY center for local sampling window
        sample_radius: Optional local sampling radius around sample_center_xy
        existing_trees: Existing trees to avoid colliding with

    Returns:
        list: List of CylinderObstacle objects
    """
    trees = []
    existing_trees = list(existing_trees or [])
    dim = _validate_space_dim(space_dim)
    count = int(num_trees)
    if count < 0:
        raise ValueError(f"num_trees must be >= 0, got {num_trees!r}")
    r_lo, r_hi = _validate_range(radius_range, "radius_range")
    h_lo, h_hi = _validate_range(height_range, "height_range")
    min_dist = float(min_start_distance)
    if not (math.isfinite(min_dist) and min_dist >= 0.0):
        raise ValueError(f"min_start_distance must be finite and >= 0, got {min_start_distance!r}")
    s_radius = float(sample_radius)
    if not (math.isfinite(s_radius) and s_radius >= 0.0):
        raise ValueError(f"sample_radius must be finite and >= 0, got {sample_radius!r}")
    start_arr = _validate_start_pos(start_pos)

    center_xy = None
    if sample_center_xy is not None:
        center_xy = np.asarray(sample_center_xy, dtype=float).reshape(2)
        if not np.all(np.isfinite(center_xy)):
            raise ValueError("sample_center_xy must be finite")

    for _ in range(count):
        radius = float(np.random.uniform(r_lo, r_hi))
        height = float(np.random.uniform(h_lo, h_hi))
        if radius > float(dim[0]) - radius or radius > float(dim[1]) - radius:
            continue

        # Random position (global or local patch)
        if center_xy is not None and s_radius > 0.0:
            # Rejection sample inside a disk around the requested center.
            placed = False
            for _attempt in range(20):
                theta = float(np.random.uniform(0.0, 2.0 * np.pi))
                rho = s_radius * math.sqrt(float(np.random.uniform(0.0, 1.0)))
                x = float(center_xy[0]) + rho * math.cos(theta)
                y = float(center_xy[1]) + rho * math.sin(theta)
                if radius <= x <= (float(dim[0]) - radius) and radius <= y <= (float(dim[1]) - radius):
                    placed = True
                    break
            if not placed:
                continue
        else:
            x = float(np.random.uniform(radius, float(dim[0]) - radius))
            y = float(np.random.uniform(radius, float(dim[1]) - radius))

        center = np.array([x, y, 0.0])

        # Check distance from start
        if np.linalg.norm(center[:2] - start_arr[:2]) < (radius + min_dist):
            continue

        # Check collision with existing trees
        collision = False
        for tree in [*existing_trees, *trees]:
            if np.linalg.norm(center[:2] - tree.center[:2]) < (radius + tree.radius + 0.5):
                collision = True
                break

        if not collision:
            trees.append(CylinderObstacle(center=center, height=height, radius=radius))

    return trees
