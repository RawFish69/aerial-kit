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
from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.dynamics.rotations import quat_to_rotmat  # noqa: E402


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
    manifest = json.loads((expected_repo / "manifest.json").read_text())
    spec = load_multirotor_spec("fpv_quad_5in")
    expected_inertia = np.array([0.002161, 0.002083, 0.003795])
    assert manifest["mass_properties"]["total_mass_kg"] == pytest.approx(0.6432, abs=1e-6)
    np.testing.assert_allclose(manifest["mass_properties"]["inertia_kg_m2"], expected_inertia, atol=1e-6)
    assert spec.total_mass_kg == pytest.approx(0.6432, abs=1e-6)
    np.testing.assert_allclose(spec.inertia_diag, expected_inertia, atol=1e-6)
    assert "strap_black" in manifest["materials"]
    assert "strap_weave" in manifest["textures"]
    rotor_z = float(np.mean([r["position_m"][2] for r in manifest["rotors"]]))
    cam_pos = np.asarray(manifest["camera"]["position_m"], dtype=float)
    np.testing.assert_allclose(cam_pos, spec.data["camera"]["position_m"], atol=1e-6)
    assert cam_pos[2] - rotor_z == pytest.approx(-0.00850, abs=1e-5)
    assert manifest["camera"]["uptilt_deg"] == pytest.approx(float(spec.data["camera"]["uptilt_deg"]), abs=1e-5)

    def _body_inertia_diag(m) -> np.ndarray:
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")
        rot = quat_to_rotmat(m.body_iquat[bid])
        return np.diag(rot @ np.diag(m.body_inertia[bid]) @ rot.T)

    assets, body, source = quad_visual.load_quad_visual()
    assert source == f"cad:{expected_repo}"
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    assert model.nmesh >= 10
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, "q_strap_black") >= 0
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    assert model.body_mass[body_id] == pytest.approx(0.6432, abs=1e-6)
    np.testing.assert_allclose(_body_inertia_diag(model), expected_inertia, atol=1e-6)

    # Procedural sculpted fallback
    f_assets, f_body, f_source = quad_visual._build_sculpted_quad()
    assert f_source == "sculpted_fpv_quad_5in"
    f_model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(f_assets)}</asset><worldbody>{f_body}</worldbody></mujoco>")
    f_body_id = mujoco.mj_name2id(f_model, mujoco.mjtObj.mjOBJ_BODY, "body")
    assert f_model.body_mass[f_body_id] == pytest.approx(0.6432, abs=1e-6)
    np.testing.assert_allclose(_body_inertia_diag(f_model), expected_inertia, atol=1e-6)


def test_quad_racing_circuit_plans_and_flies_cleanly(monkeypatch):
    monkeypatch.setenv("SHOWCASE_OFFLINE", "1")
    terrain = scenery.make_airfield_terrain(seed=19, arena_rx=26.0, arena_ry=20.0,
                                            berm_xy=quad_racing.BERM_XY, berm_height_m=0.95,
                                            texture_px=256)
    traj, planned_lap, t_start, t_end = quad_racing.plan_circuit(terrain)
    flight = quad_racing.fly_circuit(traj, t_end + 0.2)
    i0 = int(round(t_start / flight.dt))
    i1 = int(round(t_end / flight.dt))
    assert quad_racing.check_course_clearance(flight, i0, i1) > 0.15
    assert np.linalg.norm(flight.position[i1] - flight.position[i0]) < 0.08
    assert np.linalg.norm(flight.position[i0:i1] - flight.reference[i0:i1], axis=1).max() < 0.15
    yaw_err = flight.yaw_error_deg(i0, i1, min_speed_mps=0.5)
    assert yaw_err.size > 1000
    assert float(np.sqrt(np.mean(yaw_err ** 2))) < 7.0
    assert float(np.abs(yaw_err).max()) < 25.0
    banks = [flight.bank_deg(k) for k in range(i0, i1, 8)]
    assert max(banks) > 25.0

    env_assets, env_geoms, extra_files = quad_racing.build_race_environment(terrain, planned_lap)
    q_assets, q_body, _ = quad_visual.load_quad_visual()
    xml = (f"<mujoco><asset>{''.join(scenery.forest_assets() + env_assets + q_assets)}</asset>"
           f"<worldbody>{''.join(env_geoms)}{q_body}</worldbody></mujoco>")
    model = mujoco.MjModel.from_xml_string(xml, extra_files)
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, "q_strap_black") >= 0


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
    assert forest_flight.clearance(flight, trees) > 0.15
    assert np.linalg.norm(flight.position[-1] - trajectory.waypoints[-1]) < 0.3
    assert np.linalg.norm(flight.position - flight.reference, axis=1).max() < 0.15
    yaw_err = flight.yaw_error_deg(min_speed_mps=0.5)
    assert yaw_err.size > 100
    assert float(np.sqrt(np.mean(yaw_err ** 2))) < 2.0
    assert float(np.abs(yaw_err).max()) < 5.0
    assets, body = forest_flight.quad_xml()
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    assert model.body_subtreemass[root] == pytest.approx(0.6432, abs=1e-6)
    composite = np.zeros((3, 3))
    for b in range(1, model.nbody):
        rot = data.ximat[b].reshape(3, 3)
        r = data.xipos[b] - data.subtree_com[root]
        composite += rot @ np.diag(model.body_inertia[b]) @ rot.T
        composite += model.body_mass[b] * (float(r @ r) * np.eye(3) - np.outer(r, r))
    np.testing.assert_allclose(np.diag(composite), [0.002161, 0.002083, 0.003795], atol=1e-6)


def test_wing_fractional_interpolation_and_loop_wrap():
    def yaw_q(angle_rad: float) -> np.ndarray:
        return np.array([np.cos(0.5 * angle_rad), 0.0, 0.0, np.sin(0.5 * angle_rad)])

    # SLERP endpoints, shortest-arc sign flip, near-identical fallback, and validation.
    q0 = yaw_q(0.0)
    q1 = yaw_q(np.pi / 2.0)
    np.testing.assert_allclose(wings.slerp_quat(q0, q1, 0.0), q0, atol=1e-12)
    np.testing.assert_allclose(wings.slerp_quat(q0, q1, 1.0), q1, atol=1e-12)
    q_mid = wings.slerp_quat(q0, -q1, 0.5)
    expected_mid = yaw_q(np.pi / 4.0)
    assert abs(float(np.dot(q_mid, expected_mid))) == pytest.approx(1.0, abs=1e-12)
    q_close = wings.slerp_quat(q0, yaw_q(1e-6), 0.3)
    assert np.linalg.norm(q_close) == pytest.approx(1.0, abs=1e-12)
    with pytest.raises(ValueError):
        wings.slerp_quat(np.zeros(4), q1, 0.5)
    with pytest.raises(ValueError):
        wings.slerp_quat(q0, q1, float("nan"))

    # Synthetic 4-sample periodic loop embedded in a longer recording.
    # Flip quat hemisphere on sample 3 to verify SLERP takes the short arc across the seam.
    pos = np.array([
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 10.0],
        [10.0, 0.0, 10.0],
        [10.0, 10.0, 10.0],
        [0.0, 10.0, 10.0],
        [99.0, 99.0, 99.0],
    ])
    quat = np.array([
        yaw_q(0.0),
        yaw_q(0.0),
        yaw_q(0.4),
        -yaw_q(0.8),
        yaw_q(1.2),
        yaw_q(0.0),
    ])
    elevons = np.array([
        [0.0, 0.0],
        [0.0, 0.0],
        [0.2, -0.2],
        [0.4, -0.4],
        [0.2, -0.2],
        [0.0, 0.0],
    ])
    # Deliberately large fast-spinning prop step (> pi rad/step) with non-zero loop start phase.
    step_l, step_r = -4.2, 4.2
    props = np.array([
        [0.0, 0.0],
        [10.0, -10.0],
        [10.0 + step_l, -10.0 + step_r],
        [10.0 + 2 * step_l, -10.0 + 2 * step_r],
        [10.0 + 3 * step_l, -10.0 + 3 * step_r],
        [10.0 + 4 * step_l, -10.0 + 4 * step_r],
    ])
    airspeed = np.array([15.0, 18.0, 20.0, 22.0, 20.0, 18.0])
    target = pos + 1.0
    flight = wings.Flight(wings.DT, pos, quat, elevons, props, airspeed, target)
    loop = (1, 5)

    # Exact integer index returns raw sample identically.
    s_int = flight.sample(2, loop=loop)
    np.testing.assert_array_equal(s_int.position, pos[2])
    np.testing.assert_array_equal(s_int.quat, quat[2])
    np.testing.assert_array_equal(s_int.elevons, elevons[2])
    np.testing.assert_array_equal(s_int.props, props[2])

    # Midpoint interpolation checks linear fields, SLERP attitude, and exact constant cadence.
    s_mid = flight.sample(2.25, loop=loop)
    np.testing.assert_allclose(s_mid.position, [10.0, 2.5, 10.0], atol=1e-12)
    np.testing.assert_allclose(s_mid.elevons, [0.25, -0.25], atol=1e-12)
    np.testing.assert_allclose(s_mid.props, [10.0 + 1.25 * step_l, -10.0 + 1.25 * step_r], atol=1e-12)
    assert s_mid.airspeed == pytest.approx(20.5, abs=1e-12)
    assert abs(float(np.dot(s_mid.quat, yaw_q(0.5)))) == pytest.approx(1.0, abs=1e-12)

    # 30 fps frame indices over 100 Hz sim step uniformly (no 3-3-4 integer snap cadence).
    f_idxs = [twin_turn.frame_sample_index(k, 30, 100, 200) for k in range(30)]
    np.testing.assert_allclose(np.diff(f_idxs), 100.0 / 30.0, atol=1e-12)
    # Seamless wrap: index i1 equals i0, and approaching i1 converges cleanly to i0 without prop rewind.
    s_start = flight.sample(loop[0], loop=loop)
    s_end = flight.sample(loop[1], loop=loop)
    np.testing.assert_allclose(s_end.position, s_start.position, atol=1e-12)
    np.testing.assert_allclose(s_end.elevons, s_start.elevons, atol=1e-12)
    np.testing.assert_allclose(s_end.props, s_start.props, atol=1e-12)

    s_wrap_half = flight.sample(4.5, loop=loop)
    np.testing.assert_allclose(s_wrap_half.position, [0.0, 5.0, 10.0], atol=1e-12)
    assert abs(float(np.dot(s_wrap_half.quat, yaw_q(0.6)))) == pytest.approx(1.0, abs=1e-12)
    s_wrap_near = flight.sample(5.0 - 1e-6, loop=loop)
    np.testing.assert_allclose(s_wrap_near.position, s_start.position, atol=1e-4)
    np.testing.assert_allclose(s_wrap_near.elevons, s_start.elevons, atol=1e-4)
    assert abs(float(np.dot(s_wrap_near.quat, s_start.quat))) == pytest.approx(1.0, abs=1e-8)
    # Prop angle moves smoothly in the spin direction across the seam and ends congruent mod 2*pi.
    prop_delta = s_wrap_half.props - props[4]
    assert prop_delta[0] < 0.0 and prop_delta[1] > 0.0
    assert np.all(np.abs(prop_delta) < np.pi)
    phase_diff = (s_wrap_near.props - s_start.props + np.pi) % (2.0 * np.pi) - np.pi
    np.testing.assert_allclose(phase_diff, 0.0, atol=1e-4)

    # Periodic camera vector interpolation and pose() write exact fractional states into MuJoCo.
    smooth_v = np.array([[10.0, 0.0, 0.0], [10.0, 4.0, 0.0], [0.0, 10.0, 0.0], [-10.0, 0.0, 0.0]])
    smooth_bank = np.array([-40.0, -20.0, 20.0, 40.0])
    np.testing.assert_allclose(twin_turn.sample_periodic_array(smooth_v, 3.5), [0.0, 0.0, 0.0], atol=1e-12)
    assert twin_turn.sample_periodic_array(smooth_bank, 3.5) == pytest.approx(0.0, abs=1e-12)
    shot_a = twin_turn.wing_shot(flight, 4.5, loop[0], smooth_v, smooth_bank, "twin")
    assert np.all(np.isfinite(shot_a.lookat))

    assets, body = wings.vehicle_xml("twin")
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><asset>{''.join(assets)}</asset><worldbody>{body}</worldbody></mujoco>")
    render = _Render(model)
    wings.pose(render, flight, 2.25, "twin", loop=loop)
    mujoco.mj_forward(render.model, render.data)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body")
    np.testing.assert_allclose(render.data.xpos[body_id], s_mid.position, atol=1e-9)
    l_adr = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_elevon_joint")])
    r_adr = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_elevon_joint")])
    np.testing.assert_allclose([render.data.qpos[l_adr], render.data.qpos[r_adr]], s_mid.elevons, atol=1e-12)


def test_twin_turn_single_wing_scene_builds(monkeypatch):
    monkeypatch.setenv("SHOWCASE_OFFLINE", "1")
    terrain = scenery.make_alpine_mountain_terrain(seed=41, water_level_m=twin_turn.SEA_LEVEL_M,
                                                   texture_px=256)
    circuit = twin_turn.RidgeSlalomCircuit.build("single")
    flight, i0, i1 = twin_turn.fly_slalom("single", circuit)

    banks = np.array([flight.bank_deg(k) for k in range(i0, i1, 4)])
    assert banks.min() < -30.0 and banks.max() > 30.0
    lap_pos = flight.position[i0:i1]
    agls = [p[2] - max(twin_turn.SEA_LEVEL_M, terrain.height_at(float(p[0]), float(p[1])))
            for p in lap_pos[::8]]
    assert min(agls) > 2.0
    assert np.linalg.norm(flight.position[i1] - flight.position[i0]) < 0.25
    assert 16.0 < float(flight.airspeed[i0:i1].min()) and float(flight.airspeed[i0:i1].max()) < 25.0

    wing_assets, wing_body = wings.vehicle_xml("single")
    coast_assets, coast_geoms = twin_turn.build_coastal_scenery(terrain, lap_pos)
    plan_geoms, comet_bodies = twin_turn._planned_and_trail_xml(circuit.samples)
    xml, files = studio.world_xml(terrain, coast_geoms + plan_geoms, wing_body + "\n" + comet_bodies,
                                  wing_assets + coast_assets, 320, 180, sun=None, sky_id=twin_turn.SKY_ID)
    model = mujoco.MjModel.from_xml_string(xml, files)
    render = _Render(model)
    f_idx = twin_turn.frame_sample_index(29, 30, i0, i1)
    wings.pose(render, flight, f_idx, "single", loop=(i0, i1))
    twin_turn.update_wing_trail(render, flight, f_idx, i0, i1)
    assert np.all(np.isfinite(render.data.qpos))
    assert np.all(np.isfinite(render.data.mocap_pos))
