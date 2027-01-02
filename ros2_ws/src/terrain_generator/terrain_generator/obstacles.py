"""Obstacle classes for terrain generation."""
import math
import numpy as np


def _validate_point(point) -> tuple[float, ...]:
    arr = np.asarray(point, dtype=float)
    if arr.ndim != 1 or arr.size not in (2, 3):
        raise ValueError(f"point must have 2 or 3 coordinates, got shape {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError("point coordinates must be finite")
    return tuple(float(v) for v in arr)


def _validate_vec3(values, name: str, *, non_negative: bool = False) -> np.ndarray:
    arr = np.asarray(values, dtype=float)
    if arr.ndim != 1 or arr.size != 3:
        raise ValueError(f"{name} must have 3 elements, got shape {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must be finite")
    if non_negative and np.any(arr < 0.0):
        raise ValueError(f"{name} must be non-negative")
    return arr.copy()


def _validate_scalar(value, name: str, *, non_negative: bool = False) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a number, got {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if non_negative and out < 0.0:
        raise ValueError(f"{name} must be non-negative, got {value!r}")
    return out


class CylinderObstacle:
    """Cylindrical obstacle (e.g., tree trunk)."""

    def __init__(self, center, height, radius):
        """
        Initialize a cylindrical obstacle.

        Args:
            center: Center position [x, y, z]
            height: Height of the cylinder
            radius: Radius of the cylinder
        """
        self.center = _validate_vec3(center, "center")
        self.height = _validate_scalar(height, "height", non_negative=True)
        self.radius = _validate_scalar(radius, "radius", non_negative=True)

    def is_inside(self, point, inflation=0.0):
        """
        Check if a point is inside the cylinder.

        Args:
            point: Point to check (x, y) or (x, y, z)
            inflation: Safety margin added to radius and height

        Returns:
            bool: True if point is inside the cylinder
        """
        coords = _validate_point(point)
        margin = _validate_scalar(inflation, "inflation")
        if len(coords) == 2:
            x, y = coords
            z = float(self.center[2]) + self.height / 2.0
        else:
            x, y, z = coords

        x0, y0, z0 = float(self.center[0]), float(self.center[1]), float(self.center[2])

        # Check horizontal distance
        horizontal_distance = math.hypot(x - x0, y - y0)
        if horizontal_distance > self.radius + margin:
            return False

        # Check vertical bounds
        if z < z0 or z > z0 + self.height + margin:
            return False

        return True


class BoxObstacle:
    """Box-shaped obstacle (e.g., building, rock)."""

    def __init__(self, center, size):
        """
        Initialize a box obstacle.

        Args:
            center: Center position [x, y, z]
            size: Size of the box [width, length, height]
        """
        self.center = _validate_vec3(center, "center")
        self.size = _validate_vec3(size, "size", non_negative=True)
        self.half_size = self.size / 2.0

    def is_inside(self, point, inflation=0.0):
        """Check if a point is inside the box."""
        coords = _validate_point(point)
        margin = _validate_scalar(inflation, "inflation")
        if len(coords) == 2:
            x, y = coords
            z = float(self.center[2])
        else:
            x, y, z = coords

        x0, y0, z0 = float(self.center[0]), float(self.center[1]), float(self.center[2])

        if (abs(x - x0) > float(self.half_size[0]) + margin or
            abs(y - y0) > float(self.half_size[1]) + margin or
            abs(z - z0) > float(self.half_size[2]) + margin):
            return False

        return True


class HeightFieldTerrain:
    """
    2.5D terrain surface represented as a heightfield on an (x,y) grid.

    This is *not* an XY obstacle for planning: when queried with a 2D point
    (x,y), `is_inside()` returns False.

    When queried with a 3D point (x,y,z), it reports collision if the point is
    below the ground surface (plus optional inflation).
    """

    def __init__(self, xs: np.ndarray, ys: np.ndarray, heights: np.ndarray):
        """
        Args:
            xs: 1D array of x sample locations (monotonic increasing)
            ys: 1D array of y sample locations (monotonic increasing)
            heights: 2D array of shape (len(xs), len(ys)) with ground height [m]
        """
        self.xs = np.asarray(xs, dtype=float)
        self.ys = np.asarray(ys, dtype=float)
        self.heights = np.asarray(heights, dtype=float)
        if self.xs.ndim != 1 or self.ys.ndim != 1:
            raise ValueError("HeightFieldTerrain: xs and ys must be 1D arrays")
        if self.heights.shape != (self.xs.size, self.ys.size):
            raise ValueError(
                f"HeightFieldTerrain: heights shape {self.heights.shape} "
                f"does not match (len(xs), len(ys))=({self.xs.size}, {self.ys.size})"
            )
        if not (
            np.all(np.isfinite(self.xs))
            and np.all(np.isfinite(self.ys))
            and np.all(np.isfinite(self.heights))
        ):
            raise ValueError("HeightFieldTerrain: xs, ys, and heights must be finite")
        if (self.xs.size > 1 and np.any(np.diff(self.xs) < 0.0)) or (
            self.ys.size > 1 and np.any(np.diff(self.ys) < 0.0)
        ):
            raise ValueError("HeightFieldTerrain: xs and ys must be monotonic non-decreasing")

    def height_at(self, x: float, y: float) -> float:
        """Nearest-neighbor height lookup (fast, robust)."""
        xf = _validate_scalar(x, "x")
        yf = _validate_scalar(y, "y")
        if self.xs.size == 0 or self.ys.size == 0:
            return 0.0
        i = int(np.clip(np.searchsorted(self.xs, xf), 0, self.xs.size - 1))
        j = int(np.clip(np.searchsorted(self.ys, yf), 0, self.ys.size - 1))
        return float(self.heights[i, j])

    def is_inside(self, point, inflation: float = 0.0) -> bool:
        coords = _validate_point(point)
        margin = _validate_scalar(inflation, "inflation")
        # 2D queries should NOT treat terrain as an obstacle.
        if len(coords) == 2:
            return False

        x, y, z = coords
        ground = self.height_at(x, y)
        return z <= ground + margin


def is_point_in_collision(point, obstacles, inflation=0.0):
    """
    Check if a point is in collision with any obstacle.

    Args:
        point: Point to check (x, y) or (x, y, z)
        obstacles: List of obstacle objects
        inflation: Safety margin

    Returns:
        bool: True if in collision
    """
    coords = _validate_point(point)
    margin = _validate_scalar(inflation, "inflation")
    for obstacle in obstacles:
        if obstacle.is_inside(coords, margin):
            return True
    return False
