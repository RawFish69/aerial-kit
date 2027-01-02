"""Smoke tests for the MuJoCo showcase (``examples/showcase``): no GPU rendering.

Verifies that:
- Both wing drawing models compile and fly under L1/TECS on their physics backends.
- The 5" quadrotor visual loader resolves ``assets/meshes/dc5/manifest.json`` by
  default, honours override / ``$QUAD_MESH_BUNDLE`` precedence, and compiles
  both the ``dc5`` CAD bundle and the sculpted procedural fallback.
- The 5" quadrotor FPV racing circuit is planned with A*, optimized as a periodic
  minimum-snap trajectory, flown clear of every gate post and slalom pylon, and
  compiles with ``dc5``.
- The coastal ridge-to-cove wing slalom (``twin_turn.py``) uses
  ``make_coastal_valley_terrain()`` and executes opposite-bank S-turn roll
  reversals clear of terrain and sea level with tight periodic closure.
- ``SHOWCASE_OFFLINE=1`` deterministically falls back to procedural skyboxes,
  PBR terrain textures, and props.
- The forest course remains collision-free.
"""

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("yaml")
pytest.importorskip("PIL")

SHOWCASE = Path(__file__).resolve().parents[2] / "examples" / "showcase"
if str(SHOWCASE) not in sys.path:
    sys.path.insert(0, str(SHOWCASE))

import fetch_assets  # noqa: E402
import forest_flight  # noqa: E402
import quad_racing  # noqa: E402
import quad_visual  # noqa: E402
import scenery  # noqa: E402
import studio  # noqa: E402
import twin_turn  # noqa: E402
import wings  # noqa: E402


class _Render:
    """The two attributes ``pose`` helpers need from a Studio."""

    def __init__(self, model):
        self.model, self.data = model, mujoco.MjData(model)


@pytest.mark.parametrize("kind, folder", [("twin", "twin_1104"), ("single", "single_2205")])
def test_wing_model_builds_and_flies(kind, folder):
    manifest = json.loads((wings.MESHES / folder / "manifest.json").read_text())
    assets, body = wings.vehicle_xml(kind)
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    assert model.nmesh >= len(manifest["parts"])

    flight = wings.fly(kind, wings.Circle(radius_m=60.0, altitude_m=30.0,
                                          speed_mps=19.0 if kind == "single" else 17.0,
                                          lead_m=16.0), 6.0)
    assert np.isfinite(flight.position).all() and np.isfinite(flight.quat).all()
    assert abs(flight.position[-1, 2] - 30.0) < 8.0
    assert 13.0 < flight.airspeed[-1] < 26.0
    assert np.abs(flight.elevons).max() > 0.01

    render = _Render(model)
    wings.pose(render, flight, len(flight.position) - 1, kind)
    mujoco.mj_forward(render.model, render.data)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    np.testing.assert_allclose(render.data.xpos[body_id], flight.position[-1], atol=1e-9)


def test_showcase_meshes_are_compact():
    wing_bytes = sum(p.stat().st_size for folder in ("twin_1104", "single_2205")
                     for p in (wings.MESHES / folder).iterdir())
    assert wing_bytes < 6_000_000
    assert (quad_visual.QUAD_REPO_BUNDLE / "manifest.json").is_file()
    quad_bytes = sum(p.stat().st_size for p in quad_visual.QUAD_REPO_BUNDLE.iterdir())
    assert quad_bytes < 2_000_000
    assert not (SHOWCASE / "meshes" / "dc5").exists()


def test_quad_visual_loader_cad_and_fallback(monkeypatch, tmp_path):
    monkeypatch.delenv("QUAD_MESH_BUNDLE", raising=False)
    expected_repo = quad_visual.QUAD_REPO_BUNDLE.resolve()
    assert quad_visual.resolve_cad_bundle() == expected_repo

    # Explicit override and $QUAD_MESH_BUNDLE take precedence over QUAD_REPO_BUNDLE.
    custom = tmp_path / "custom_bundle"
    custom.mkdir()
    (custom / "manifest.json").write_text((expected_repo / "manifest.json").read_text())
    assert quad_visual.resolve_cad_bundle(custom) == custom.resolve()
    monkeypatch.setenv("QUAD_MESH_BUNDLE", str(custom))
    assert quad_visual.resolve_cad_bundle() == custom.resolve()
    monkeypatch.delenv("QUAD_MESH_BUNDLE")

    # Canonical dc5 CAD bundle loader (assets/meshes/dc5/manifest.json)
    assets, body, source = quad_visual.load_quad_visual()
    assert source == f"cad:{expected_repo}"
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    assert model.nmesh >= 10

    # Procedural sculpted fallback
    f_assets, f_body, f_source = quad_visual._build_sculpted_quad()
    assert f_source == "sculpted_fpv_quad_5in"
    mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(f_assets)}</asset><worldbody>{f_body}</worldbody></mujoco>")


def test_quad_racing_circuit_plans_and_flies_cleanly(monkeypatch):
    monkeypatch.setenv("SHOWCASE_OFFLINE", "1")
    terrain = scenery.make_airfield_terrain(seed=19, arena_rx=26.0, arena_ry=20.0,
                                            berm_xy=quad_racing.BERM_XY, berm_height_m=0.95,
                                            texture_px=256)
    traj, planned_lap, t_start, t_end = quad_racing.plan_circuit(terrain)
    flight = quad_racing.fly_circuit(traj, t_end + 0.2)
    i0 = int(round(t_start / flight.dt))
    i1 = int(round(t_end / flight.dt))
    assert quad_racing.check_course_clearance(flight, i0, i1) > 0.0
    assert np.linalg.norm(flight.position[i1] - flight.position[i0]) < 0.08
    banks = [flight.bank_deg(k) for k in range(i0, i1, 8)]
    assert max(banks) > 25.0

    env_assets, env_geoms, extra_files = quad_racing.build_race_environment(terrain, planned_lap)
    q_assets, q_body, _ = quad_visual.load_quad_visual()
    xml = (f"<mujoco><asset>{''.join(scenery.forest_assets() + env_assets + q_assets)}</asset>"
           f"<worldbody>{''.join(env_geoms)}{q_body}</worldbody></mujoco>")
    mujoco.MjModel.from_xml_string(xml, extra_files)


def test_twin_turn_coastal_slalom_reverses_bank_and_loops(monkeypatch):
    monkeypatch.setenv("SHOWCASE_OFFLINE", "1")
    terrain = scenery.make_alpine_mountain_terrain(seed=41, water_level_m=twin_turn.SEA_LEVEL_M,
                                                   texture_px=256)
    assert terrain.heights.shape == (321, 321)
    assert np.all((terrain.heights >= 0.0) & (terrain.heights <= 1.0))
    assert len(terrain.texture_png) > 1000
    assert terrain.height_at(-44.0, -2.0) < twin_turn.SEA_LEVEL_M + 2.0
    assert terrain.height_at(48.0, 4.0) > twin_turn.SEA_LEVEL_M + 8.0

    circuit = twin_turn.RidgeSlalomCircuit.build("twin")
    flight, i0, i1 = twin_turn.fly_slalom("twin", circuit)
    banks = np.array([flight.bank_deg(k) for k in range(i0, i1, 4)])
    assert banks.min() < -50.0 and banks.max() > 50.0
    z_lap = flight.position[i0:i1, 2]
    assert (float(z_lap.max()) - float(z_lap.min())) > 15.0
    agls = [p[2] - max(twin_turn.SEA_LEVEL_M, terrain.height_at(float(p[0]), float(p[1])))
            for p in flight.position[i0:i1:8]]
    assert min(agls) > 2.0
    assert np.linalg.norm(flight.position[i1] - flight.position[i0]) < 0.20

    wing_assets, wing_body = wings.vehicle_xml("twin")
    coast_assets, coast_geoms = twin_turn.build_coastal_scenery(terrain, flight.position[i0:i1])
    plan_geoms, comet_bodies = twin_turn._planned_and_trail_xml(circuit.samples)
    xml, files = studio.world_xml(terrain, coast_geoms + plan_geoms, wing_body + "\n" + comet_bodies,
                                  wing_assets + coast_assets, 320, 180, sun=None, sky_id=twin_turn.SKY_ID)
    mujoco.MjModel.from_xml_string(xml, files)


def test_offline_fallback(monkeypatch):
    monkeypatch.setenv("SHOWCASE_OFFLINE", "1")
    assert fetch_assets.offline_enabled()
    assert not fetch_assets.has_cc0_sky("kloofendal_48d_partly_cloudy_puresky")
    assert not fetch_assets.has_cc0_texture("aerial_grass_rock")
    assert not fetch_assets.has_cc0_model("boulder_01")
    assert fetch_assets.load_texture_array("aerial_grass_rock") is None

    pbr = fetch_assets.pbr_material_xml("test_asphalt", "asphalt_track")
    assert any("test_asphalt_proc" in line for line in pbr)
    mesh_xml, available = fetch_assets.model_asset_xml("boulder_01", "test_boulder")
    assert mesh_xml == [] and not available

    faces, sun_dir = studio.resolve_sky("kloofendal_48d_partly_cloudy_puresky",
                                        sky_kwargs={"size": 64})
    assert set(faces) == {"fileright", "filefront", "fileleft", "fileback", "fileup", "filedown"}
    assert len(sun_dir) == 3


def test_forest_course_is_flown_clear_of_the_trees():
    trees = forest_flight.plant()
    trajectory = forest_flight.plan(trees)
    flight = forest_flight.fly(trajectory)
    assert forest_flight.clearance(flight, trees) > 0.0
    assert np.linalg.norm(flight.position[-1] - trajectory.waypoints[-1]) < 0.3
    assets, body = forest_flight.quad_xml()
    mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
