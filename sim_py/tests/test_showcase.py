"""Smoke tests for the MuJoCo showcase (``examples/showcase``): no rendering.

Both wing drawing models compile and fly for a few seconds on their physics
backends, and the forest course is planned and flown clear of its trees.
"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("yaml")
pytest.importorskip("PIL")

SHOWCASE = Path(__file__).resolve().parents[2] / "examples" / "showcase"
sys.path.insert(0, str(SHOWCASE))

import forest_flight  # noqa: E402
import wings  # noqa: E402


class _Render:
    """The two attributes ``wings.pose`` needs from a Studio."""

    def __init__(self, model):
        self.model, self.data = model, mujoco.MjData(model)


@pytest.mark.parametrize("kind, folder", [("twin", "twin_1104"), ("single", "single_2205")])
def test_wing_model_builds_and_flies(kind, folder):
    manifest = json.loads((wings.MESHES / folder / "manifest.json").read_text())
    assets, body = wings.vehicle_xml(kind)
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    assert model.nmesh >= len(manifest["parts"])

    flight = wings.fly(kind, wings.Circle(radius_m=60.0, altitude_m=30.0, speed_mps=19.0 if kind == "single" else 17.0,
                                           lead_m=16.0), 6.0)
    assert np.isfinite(flight.position).all() and np.isfinite(flight.quat).all()
    assert abs(flight.position[-1, 2] - 30.0) < 8.0
    assert 13.0 < flight.airspeed[-1] < 26.0
    assert np.abs(flight.elevons).max() > 0.01          # the surfaces are being driven

    render = _Render(model)
    wings.pose(render, flight, len(flight.position) - 1, kind)
    mujoco.mj_forward(render.model, render.data)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    np.testing.assert_allclose(render.data.xpos[body_id], flight.position[-1], atol=1e-9)


def test_wing_meshes_are_small():
    total = sum(p.stat().st_size for folder in ("twin_1104", "single_2205")
                for p in (wings.MESHES / folder).iterdir())
    assert total < 6_000_000


def test_forest_course_is_flown_clear_of_the_trees():
    trees = forest_flight.plant()
    trajectory = forest_flight.plan(trees)
    flight = forest_flight.fly(trajectory)
    assert forest_flight.clearance(flight, trees) > 0.0
    assert np.linalg.norm(flight.position[-1] - trajectory.waypoints[-1]) < 0.3
    assets, body = forest_flight.quad_xml()
    mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
