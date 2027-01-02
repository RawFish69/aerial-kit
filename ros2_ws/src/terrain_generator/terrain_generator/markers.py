"""Pure-Python marker conversion helpers for terrain_generator_node."""

from __future__ import annotations

import math
from typing import Any, Iterable

from .obstacles import BoxObstacle, CylinderObstacle


def _all_finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def marker_specs_from_obstacles(obstacles: Iterable[Any]) -> list[dict[str, Any]]:
    """Convert renderable terrain obstacles into marker geometry dicts.

    Skips non-primitive obstacles (such as ``HeightFieldTerrain``) and any
    obstacle with non-finite coordinates or non-positive dimensions.
    """
    specs: list[dict[str, Any]] = []
    for obstacle in obstacles:
        if isinstance(obstacle, CylinderObstacle):
            cx, cy, cz = (float(v) for v in obstacle.center)
            radius = float(obstacle.radius)
            height = float(obstacle.height)
            if not _all_finite((cx, cy, cz, radius, height)) or radius <= 0.0 or height <= 0.0:
                continue
            specs.append(
                {
                    "kind": "cylinder",
                    "position": (cx, cy, cz + height / 2.0),
                    "scale": (radius * 2.0, radius * 2.0, height),
                }
            )
        elif isinstance(obstacle, BoxObstacle):
            cx, cy, cz = (float(v) for v in obstacle.center)
            sx, sy, sz = (float(v) for v in obstacle.size)
            if not _all_finite((cx, cy, cz, sx, sy, sz)) or sx <= 0.0 or sy <= 0.0 or sz <= 0.0:
                continue
            specs.append(
                {
                    "kind": "cube",
                    "position": (cx, cy, cz + sz / 2.0),
                    "scale": (sx, sy, sz),
                }
            )
    return specs
