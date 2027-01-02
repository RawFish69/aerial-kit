"""Automated validation for generated URDFs and simulation meshes under ``assets/urdf/``."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
URDF_ROOT = REPO / "assets" / "urdf"
MESH_ROOT = REPO / "assets" / "meshes"

if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.airframes.multirotor_specs.mjcf import multirotor_mjcf  # noqa: E402
from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.single_wing.mjcf import single_wing_mjcf, twin_geometry_view  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402
from aerial_kit.airframes.twin_wing.mjcf import twin_wing_mjcf  # noqa: E402

FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])
TWIN_SPEC_PATH = REPO / "aerial_kit" / "airframes" / "twin_wing" / "twin_1104.yaml"
SINGLE_SPEC_PATH = REPO / "aerial_kit" / "airframes" / "single_wing" / "single_2205.yaml"

MODELS = [
    {
        "path": URDF_ROOT / "multirotor" / "ak_q5_mk1" / "ak_q5_mk1.urdf",
        "name": "ak_q5_mk1",
        "joints": {
            "rear_right_rotor_joint": "continuous",
            "front_right_rotor_joint": "continuous",
            "rear_left_rotor_joint": "continuous",
            "front_left_rotor_joint": "continuous",
            "camera_joint": "fixed",
        },
        "source": "dc5",
    },
    {
        "path": URDF_ROOT / "fixed_wing" / "ak_w2_mk1" / "ak_w2_mk1.urdf",
        "name": "ak_w2_mk1",
        "joints": {
            "left_elevon_joint": "revolute",
            "right_elevon_joint": "revolute",
            "left_prop_joint": "continuous",
            "right_prop_joint": "continuous",
            "camera_joint": "fixed",
        },
        "source": "twin_1104",
    },
    {
        "path": URDF_ROOT / "fixed_wing" / "ak_w1_mk1" / "ak_w1_mk1.urdf",
        "name": "ak_w1_mk1",
        "joints": {
            "left_elevon_joint": "revolute",
            "right_elevon_joint": "revolute",
            "prop_joint": "continuous",
            "camera_joint": "fixed",
        },
        "source": "single_2205",
    },
]


def _expected_mass_inertia(source: str) -> tuple[float, np.ndarray]:
    if source == "dc5":
        manifest = json.loads((MESH_ROOT / "dc5" / "manifest.json").read_text(encoding="utf-8"))
        mp = manifest["mass_properties"]
        return float(mp["total_mass_kg"]), np.asarray(mp["inertia_kg_m2"], dtype=float)
    if source == "twin_1104":
        spec = load_twin_wing_spec(REPO / "aerial_kit" / "airframes" / "twin_wing" / "twin_1104.yaml")
        return float(spec.total_mass_kg), np.asarray(spec.inertia_diag, dtype=float)
    spec = load_single_wing_spec(REPO / "aerial_kit" / "airframes" / "single_wing" / "single_2205.yaml")
    return float(spec.total_mass_kg), np.asarray(spec.inertia_diag, dtype=float)


def _xyz(elem: ET.Element | None) -> np.ndarray:
    if elem is None or "xyz" not in elem.attrib:
        return np.zeros(3)
    return np.asarray([float(v) for v in elem.attrib["xyz"].split()], dtype=float)


def _rpy_to_rotmat(elem: ET.Element | None) -> np.ndarray:
    if elem is None or "rpy" not in elem.attrib:
        return np.eye(3)
    r, p, y = (float(v) for v in elem.attrib["rpy"].split())
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def _parallel(mass: float, d: np.ndarray) -> np.ndarray:
    return mass * (float(d @ d) * np.eye(3) - np.outer(d, d))


def _rodrigues(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    u = axis / np.linalg.norm(axis)
    K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]], dtype=float)
    return np.eye(3) + math.sin(angle_rad) * K + (1.0 - math.cos(angle_rad)) * (K @ K)


def _validate_obj(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    nv = nt = nn = nf = 0
    face_shapes: set[tuple[bool, bool]] = set()
    mtllibs: list[str] = []
    used_mats: set[str] = set()
    defined_mats: set[str] = set()
    verts: list[tuple[float, float, float]] = []

    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        toks = line.split()
        tag = toks[0]
        if tag == "v":
            assert len(toks) == 4
            vals = tuple(float(t) for t in toks[1:])
            assert all(math.isfinite(x) for x in vals)
            verts.append(vals)
            nv += 1
        elif tag == "vt":
            assert len(toks) >= 3
            assert all(math.isfinite(float(t)) for t in toks[1:3])
            nt += 1
        elif tag == "vn":
            assert len(toks) == 4
            vals = [float(t) for t in toks[1:]]
            assert all(math.isfinite(x) for x in vals)
            assert np.linalg.norm(vals) > 0.9
            nn += 1
        elif tag == "mtllib":
            mtllibs.append(" ".join(toks[1:]))
        elif tag == "usemtl":
            used_mats.add(" ".join(toks[1:]))
        elif tag == "f":
            assert len(toks) == 4, f"{path}: expected triangulated face, got {line!r}"
            v_idx = []
            for corner in toks[1:]:
                parts = corner.split("/")
                vi = int(parts[0])
                assert 1 <= vi <= nv
                v_idx.append(vi)
                has_t = len(parts) >= 2 and parts[1] != ""
                has_n = len(parts) >= 3 and parts[2] != ""
                if has_t:
                    assert 1 <= int(parts[1]) <= nt
                if has_n:
                    assert 1 <= int(parts[2]) <= nn
                face_shapes.add((has_t, has_n))
            assert len(set(v_idx)) == 3, f"{path}: degenerate vertex indices {line!r}"
            nf += 1

    assert nv > 0 and nf > 0
    assert len(face_shapes) == 1, f"{path}: mixed face formats {face_shapes}"
    if nt > 0:
        assert next(iter(face_shapes))[0], f"{path}: has vt entries but faces omit them"

    assert mtllibs, f"{path}: missing mtllib"
    for lib in mtllibs:
        mtl_path = path.parent / lib
        assert mtl_path.is_file(), f"{path}: missing MTL {mtl_path}"
        for raw in mtl_path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if line.startswith("newmtl "):
                defined_mats.add(line.split(None, 1)[1])
            elif line.startswith("map_Kd "):
                tex_path = mtl_path.parent / line.split(None, 1)[1]
                assert tex_path.is_file(), f"{mtl_path}: missing texture {tex_path}"
    assert used_mats <= defined_mats, f"{path}: undefined materials {used_mats - defined_mats}"


def test_urdf_generator_has_no_drift():
    res = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "generate_urdf_assets.py"), "--check"],
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, res.stdout + res.stderr


def test_urdf_assets_compact_and_public_safe():
    total = sum(p.stat().st_size for p in URDF_ROOT.rglob("*") if p.is_file())
    assert total < 12_000_000, f"assets/urdf/ grew to {total / 1e6:.2f} MB"

    forbidden = ("/media/data", "dc35", "ak_q35_mk1", ".f3d", ".sc ", ".step")
    for p in list(URDF_ROOT.rglob("*.urdf")) + list(URDF_ROOT.rglob("*.md")) + [REPO / "assets" / "README.md"]:
        text = p.read_text(encoding="utf-8").lower()
        for token in forbidden:
            assert token not in text, f"{p}: unexpected private token {token!r}"


@pytest.mark.parametrize("spec", MODELS, ids=[m["name"] for m in MODELS])
def test_urdf_structure_mass_inertia_and_meshes(spec):
    urdf_path: Path = spec["path"]
    assert urdf_path.is_file()
    root = ET.parse(urdf_path).getroot()
    assert root.tag == "robot"
    assert root.attrib["name"] == spec["name"]

    links = {el.attrib["name"]: el for el in root.findall("link")}
    assert len(links) == len(root.findall("link")), "duplicate link name"
    joints = {el.attrib["name"]: el for el in root.findall("joint")}
    assert len(joints) == len(root.findall("joint")), "duplicate joint name"
    assert {k: v.attrib["type"] for k, v in joints.items()} == spec["joints"]

    # Tree check: single root == base_link.
    children = {j.find("child").attrib["link"] for j in joints.values()}
    roots = set(links) - children
    assert roots == {"base_link"}
    transforms: dict[str, tuple[np.ndarray, np.ndarray]] = {"base_link": (np.zeros(3), np.eye(3))}
    pending = list(joints.values())
    while pending:
        progressed = False
        for j in list(pending):
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            assert parent in links and child in links
            if parent in transforms:
                p_pos, p_rot = transforms[parent]
                orig = j.find("origin")
                transforms[child] = (p_pos + p_rot @ _xyz(orig), p_rot @ _rpy_to_rotmat(orig))
                pending.remove(j)
                progressed = True
        assert progressed, "cycle or disconnected link in URDF"

    # Composite mass, CG at origin, and inertia matching source spec.
    total_mass = 0.0
    first_moment = np.zeros(3)
    composite_I = np.zeros((3, 3))
    for lname, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        m = float(inertial.find("mass").attrib["value"])
        assert m > 0.0
        ib = inertial.find("inertia").attrib
        tensor = np.array(
            [
                [float(ib["ixx"]), float(ib["ixy"]), float(ib["ixz"])],
                [float(ib["ixy"]), float(ib["iyy"]), float(ib["iyz"])],
                [float(ib["ixz"]), float(ib["iyz"]), float(ib["izz"])],
            ],
            dtype=float,
        )
        eig = np.linalg.eigvalsh(tensor)
        assert eig.min() > 0.0 and eig.max() <= eig.sum() - eig.max() + 1e-12, f"{lname}: bad inertia {eig}"
        l_pos, l_rot = transforms[lname]
        orig = inertial.find("origin")
        com_w = l_pos + l_rot @ _xyz(orig)
        rot_w = l_rot @ _rpy_to_rotmat(orig)
        total_mass += m
        first_moment += m * com_w
        composite_I += rot_w @ tensor @ rot_w.T + _parallel(m, com_w)

    exp_mass, exp_I = _expected_mass_inertia(spec["source"])
    np.testing.assert_allclose(total_mass, exp_mass, rtol=0, atol=1e-6)
    np.testing.assert_allclose(first_moment / total_mass, np.zeros(3), atol=1e-5)
    np.testing.assert_allclose(composite_I, np.diag(exp_I), rtol=1e-3, atol=1e-6)

    # Mesh references: strictly relative, existing, valid OBJ/MTL/textures.
    mesh_count = 0
    for mesh_el in root.findall(".//mesh"):
        fname = mesh_el.attrib["filename"]
        assert not fname.startswith("/") and "://" not in fname, f"non-relative mesh path {fname!r}"
        mesh_path = urdf_path.parent / fname
        assert mesh_path.is_file(), f"missing mesh {mesh_path}"
        _validate_obj(mesh_path)
        mesh_count += 1
    assert mesh_count >= 4

    # Elevon positive-angle sign check: trailing edge (-X) lifts UP (+Z in FLU).
    for jname, j in joints.items():
        if j.attrib["type"] in ("revolute", "continuous"):
            axis = _xyz(j.find("axis"))
            np.testing.assert_allclose(np.linalg.norm(axis), 1.0, atol=1e-5)
        if j.attrib["type"] == "revolute":
            lim = j.find("limit")
            assert lim is not None
            assert float(lim.attrib["lower"]) < 0.0 < float(lim.attrib["upper"])
            assert float(lim.attrib["effort"]) > 0.0 and float(lim.attrib["velocity"]) > 0.0
        if jname.endswith("_elevon_joint"):
            axis = _xyz(j.find("axis"))
            moved = _rodrigues(axis, math.radians(20.0)) @ np.array([-0.02, 0.0, 0.0])
            assert moved[2] > 0.0, f"{jname}: positive angle should lift trailing edge (+Z)"


def _load_obj_vertices(path: Path) -> np.ndarray:
    return np.asarray(
        [
            [float(x) for x in line.split()[1:4]]
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.startswith("v ")
        ],
        dtype=float,
    )


def _assert_mirror_y_point(left: np.ndarray, right: np.ndarray, atol: float = 1e-5, label: str = "") -> None:
    np.testing.assert_allclose(left, np.array([right[0], -right[1], right[2]]), atol=atol, err_msg=label)


def _assert_mirror_y_axis(left: np.ndarray, right: np.ndarray, atol: float = 1e-5, label: str = "") -> None:
    # Reflection across XZ (diag(1, -1, 1)) has det = -1, so axial vectors transform as (-x, y, -z).
    np.testing.assert_allclose(left, np.array([-right[0], right[1], -right[2]]), atol=atol, err_msg=label)


def _assert_mirror_y_rpy(left_rpy: np.ndarray, right_rpy: np.ndarray, atol: float = 1e-5, label: str = "") -> None:
    np.testing.assert_allclose(left_rpy, np.array([-right_rpy[0], right_rpy[1], -right_rpy[2]]), atol=atol, err_msg=label)


def _assert_mirror_y_bbox(left_verts: np.ndarray, right_verts: np.ndarray, atol: float, label: str) -> None:
    l_min, l_max = left_verts.min(axis=0), left_verts.max(axis=0)
    r_min, r_max = right_verts.min(axis=0), right_verts.max(axis=0)
    exp_min = np.array([r_min[0], -r_max[1], r_min[2]])
    exp_max = np.array([r_max[0], -r_min[1], r_max[2]])
    np.testing.assert_allclose(l_min, exp_min, atol=atol, err_msg=f"{label} min")
    np.testing.assert_allclose(l_max, exp_max, atol=atol, err_msg=f"{label} max")


def _link_inertial(link: ET.Element) -> tuple[float, np.ndarray, np.ndarray]:
    inertial = link.find("inertial")
    assert inertial is not None, f"link {link.attrib['name']} missing inertial"
    mass = float(inertial.find("mass").attrib["value"])
    com = _xyz(inertial.find("origin"))
    ib = inertial.find("inertia").attrib
    tensor = np.array(
        [
            [float(ib["ixx"]), float(ib["ixy"]), float(ib["ixz"])],
            [float(ib["ixy"]), float(ib["iyy"]), float(ib["iyz"])],
            [float(ib["ixz"]), float(ib["iyz"]), float(ib["izz"])],
        ],
        dtype=float,
    )
    return mass, com, tensor


def _assert_mujoco_model_valid(mujoco, model, *, exp_mass: float, exp_I: np.ndarray, check_all_bodies_positive: bool) -> None:
    assert np.all(np.isfinite(model.body_mass))
    assert np.all(np.isfinite(model.body_inertia))
    assert np.all(np.isfinite(model.body_pos))
    assert np.all(np.isfinite(model.jnt_axis))
    assert np.all(np.isfinite(model.jnt_range))

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert np.all(np.isfinite(data.qpos))
    assert np.all(np.isfinite(data.qvel))
    assert np.all(np.isfinite(data.xpos))
    assert np.all(np.isfinite(data.xipos))
    assert np.all(np.isfinite(data.subtree_com))

    for b in range(1, model.nbody):
        mass = float(model.body_mass[b])
        inertia = np.asarray(model.body_inertia[b], dtype=float)
        if check_all_bodies_positive or mass > 0.0:
            assert mass > 0.0, f"body {b} has non-positive mass {mass}"
            assert np.all(inertia > 0.0), f"body {b} has non-positive principal inertia {inertia}"
            assert inertia.max() <= inertia.sum() - inertia.max() + 1e-12, (
                f"body {b} violates inertia triangle inequality: {inertia}"
            )

    root = 1
    np.testing.assert_allclose(model.body_subtreemass[root], exp_mass, rtol=0.0, atol=1e-5)
    np.testing.assert_allclose(data.subtree_com[root], data.xpos[root], atol=1e-5)
    composite = np.zeros((3, 3), dtype=float)
    for b in range(1, model.nbody):
        rot = data.ximat[b].reshape(3, 3)
        r = data.xipos[b] - data.subtree_com[root]
        composite += rot @ np.diag(model.body_inertia[b]) @ rot.T
        composite += model.body_mass[b] * (float(r @ r) * np.eye(3) - np.outer(r, r))
    np.testing.assert_allclose(composite, np.diag(exp_I), rtol=1e-3, atol=1e-6)

    for _ in range(50):
        mujoco.mj_step(model, data)
    assert data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
    assert np.all(np.isfinite(data.qpos))
    assert np.all(np.isfinite(data.qvel))


def _joint_spin_comment(urdf_text: str, joint_name: str) -> str:
    marker = f'<joint name="{joint_name}"'
    idx = urdf_text.index(marker)
    preceding = urdf_text[:idx].rstrip().splitlines()[-1]
    assert preceding.strip().startswith("<!--"), f"missing comment above {joint_name}"
    return preceding.strip().lower()


def test_urdf_matches_airframe_specs_and_symmetry():
    # --- AK Q5 Mk1: dc5 manifest + fpv_quad_5in rotor properties ---
    q_path = URDF_ROOT / "multirotor" / "ak_q5_mk1" / "ak_q5_mk1.urdf"
    q_text = q_path.read_text(encoding="utf-8")
    q_root = ET.parse(q_path).getroot()
    q_links = {el.attrib["name"]: el for el in q_root.findall("link")}
    q_joints = {el.attrib["name"]: el for el in q_root.findall("joint")}
    dc5 = json.loads((MESH_ROOT / "dc5" / "manifest.json").read_text(encoding="utf-8"))
    qspec = load_multirotor_spec("fpv_quad_5in")

    _, _, q_base_I = _link_inertial(q_links["base_link"])
    assert abs(q_base_I[0, 1]) < 1e-12 and abs(q_base_I[1, 2]) < 1e-12
    q_base_verts = _load_obj_vertices(q_path.parent / "meshes" / "base_link.obj")
    assert abs(float(q_base_verts[:, 1].min() + q_base_verts[:, 1].max())) < 1e-4

    exp_r_mass = float(qspec.rotor_cfg["mass_kg"])
    exp_r_axial = float(qspec.rotor_cfg["physical_inertia_kg_m2"])
    exp_r_damp = float(qspec.rotor_cfg["bearing_damping_nms"])
    exp_prop_r = 0.5 * float(dc5["prop"]["diameter_m"])

    rotor_entries = {r["name"]: r for r in dc5["rotors"]}
    for rname, entry in rotor_entries.items():
        jname = f"{rname}_rotor_joint"
        lname = f"{rname}_rotor"
        j = q_joints[jname]
        np.testing.assert_allclose(_xyz(j.find("origin")), entry["position_m"], atol=1e-6)
        np.testing.assert_allclose(_xyz(j.find("axis")), [0.0, 0.0, 1.0], atol=1e-6)
        assert float(j.find("dynamics").attrib["damping"]) == pytest.approx(exp_r_damp, rel=1e-6)
        comment = _joint_spin_comment(q_text, jname)
        assert f": {entry['spin']} " in comment, f"{jname} comment {comment!r} missing spin {entry['spin']!r}"

        rm, rcom, rI = _link_inertial(q_links[lname])
        assert rm == pytest.approx(exp_r_mass, rel=1e-6)
        np.testing.assert_allclose(rcom, np.zeros(3), atol=1e-6)
        assert rI[2, 2] == pytest.approx(exp_r_axial, rel=1e-6)
        cyl = q_links[lname].find("collision/geometry/cylinder")
        assert float(cyl.attrib["radius"]) == pytest.approx(exp_prop_r, abs=1e-5)

    for left_name, right_name in (("front_left", "front_right"), ("rear_left", "rear_right")):
        _assert_mirror_y_point(
            _xyz(q_joints[f"{left_name}_rotor_joint"].find("origin")),
            _xyz(q_joints[f"{right_name}_rotor_joint"].find("origin")),
            label=f"ak_q5_mk1 {left_name}/{right_name} joint origin",
        )
        assert rotor_entries[left_name]["spin"] != rotor_entries[right_name]["spin"]
        _assert_mirror_y_bbox(
            _load_obj_vertices(q_path.parent / "meshes" / f"{left_name}_rotor.obj"),
            _load_obj_vertices(q_path.parent / "meshes" / f"{right_name}_rotor.obj"),
            atol=1e-4,
            label=f"ak_q5_mk1 {left_name}/{right_name} rotor mesh",
        )

    cam_orig = q_joints["camera_joint"].find("origin")
    np.testing.assert_allclose(_xyz(cam_orig), dc5["camera"]["position_m"], atol=1e-6)
    cam_rpy = np.asarray([float(v) for v in cam_orig.attrib["rpy"].split()], dtype=float)
    np.testing.assert_allclose(cam_rpy, [0.0, -math.radians(float(dc5["camera"]["uptilt_deg"])), 0.0], atol=1e-5)

    # --- AK W2 Mk1 & AK W1 Mk1: YAML specs + FRD->FLU alignment + symmetry ---
    wing_cases = [
        (
            "ak_w2_mk1",
            URDF_ROOT / "fixed_wing" / "ak_w2_mk1" / "ak_w2_mk1.urdf",
            load_twin_wing_spec(TWIN_SPEC_PATH),
            True,
            np.array([0.1475, 0.0, -0.003]),
        ),
        (
            "ak_w1_mk1",
            URDF_ROOT / "fixed_wing" / "ak_w1_mk1" / "ak_w1_mk1.urdf",
            load_single_wing_spec(SINGLE_SPEC_PATH),
            False,
            np.array([0.1835, 0.0, -0.005]),
        ),
    ]
    for model_name, w_path, wspec, is_twin, lens_frd in wing_cases:
        w_text = w_path.read_text(encoding="utf-8")
        w_root = ET.parse(w_path).getroot()
        w_links = {el.attrib["name"]: el for el in w_root.findall("link")}
        w_joints = {el.attrib["name"]: el for el in w_root.findall("joint")}
        base_link = w_links["base_link"]
        _, _, w_base_I = _link_inertial(base_link)
        assert abs(w_base_I[0, 1]) < 1e-12 and abs(w_base_I[1, 2]) < 1e-12

        base_verts = _load_obj_vertices(w_path.parent / "meshes" / "base_link.obj")
        assert abs(float(base_verts[:, 1].min() + base_verts[:, 1].max())) < 1e-4

        # Wing collision box symmetry on base_link.
        base_cols = {c.attrib["name"]: c for c in base_link.findall("collision")}
        lc, rc = base_cols["left_wing_collision"], base_cols["right_wing_collision"]
        _assert_mirror_y_point(_xyz(lc.find("origin")), _xyz(rc.find("origin")), label=f"{model_name} wing col")
        l_rpy = np.asarray([float(v) for v in lc.find("origin").attrib["rpy"].split()], dtype=float)
        r_rpy = np.asarray([float(v) for v in rc.find("origin").attrib["rpy"].split()], dtype=float)
        _assert_mirror_y_rpy(l_rpy, r_rpy, label=f"{model_name} wing col rpy")
        np.testing.assert_allclose(
            [float(v) for v in lc.find("geometry/box").attrib["size"].split()],
            [float(v) for v in rc.find("geometry/box").attrib["size"].split()],
            atol=1e-6,
        )

        # Elevon placement, axis, limits, damping, mass/inertia, and left/right mirror symmetry.
        servo = wspec.elevons["servo"] if is_twin else wspec.data["articulation"]["elevon_servo"]
        el_view = wspec if is_twin else twin_geometry_view(wspec)
        for side in ("left", "right"):
            p0_frd, p1_frd, axis_frd = wspec.elevon_hinge(side)
            exp_orig_flu = FRD_TO_FLU @ (0.5 * (p0_frd + p1_frd))
            exp_axis_flu = FRD_TO_FLU @ (axis_frd / np.linalg.norm(axis_frd))
            j = w_joints[f"{side}_elevon_joint"]
            np.testing.assert_allclose(_xyz(j.find("origin")), exp_orig_flu, atol=1e-5)
            np.testing.assert_allclose(_xyz(j.find("axis")), exp_axis_flu, atol=1e-5)
            lim = j.find("limit").attrib
            assert float(lim["lower"]) == pytest.approx(-float(wspec.elevon_limit_rad), abs=1e-5)
            assert float(lim["upper"]) == pytest.approx(float(wspec.elevon_limit_rad), abs=1e-5)
            assert float(lim["effort"]) == pytest.approx(float(servo["force_limit_nm"]), abs=1e-5)
            assert float(lim["velocity"]) == pytest.approx(float(servo["max_rate_rad_s"]), abs=1e-5)
            assert float(j.find("dynamics").attrib["damping"]) == pytest.approx(
                float(servo["joint_damping_nms"]), rel=1e-6
            )

            em = el_view.elevon_mass(side)
            m_el, com_el, I_el = _link_inertial(w_links[f"{side}_elevon"])
            assert m_el == pytest.approx(em.mass_kg, rel=1e-6)
            np.testing.assert_allclose(com_el, FRD_TO_FLU @ em.com_m - exp_orig_flu, atol=1e-5)
            np.testing.assert_allclose(I_el, FRD_TO_FLU @ em.inertia_kg_m2 @ FRD_TO_FLU.T, rtol=1e-5, atol=1e-9)

        _assert_mirror_y_point(
            _xyz(w_joints["left_elevon_joint"].find("origin")),
            _xyz(w_joints["right_elevon_joint"].find("origin")),
            label=f"{model_name} elevon origin",
        )
        _assert_mirror_y_axis(
            _xyz(w_joints["left_elevon_joint"].find("axis")),
            _xyz(w_joints["right_elevon_joint"].find("axis")),
            label=f"{model_name} elevon axis",
        )
        le_col = w_links["left_elevon"].find("collision")
        re_col = w_links["right_elevon"].find("collision")
        _assert_mirror_y_point(_xyz(le_col.find("origin")), _xyz(re_col.find("origin")), label=f"{model_name} elevon col")
        _assert_mirror_y_rpy(
            np.asarray([float(v) for v in le_col.find("origin").attrib["rpy"].split()], dtype=float),
            np.asarray([float(v) for v in re_col.find("origin").attrib["rpy"].split()], dtype=float),
            label=f"{model_name} elevon col rpy",
        )
        _assert_mirror_y_bbox(
            _load_obj_vertices(w_path.parent / "meshes" / "left_elevon.obj"),
            _load_obj_vertices(w_path.parent / "meshes" / "right_elevon.obj"),
            atol=5e-4,
            label=f"{model_name} elevon mesh",
        )

        # Prop joint placement, spin, damping, radius, mass, and physical axial inertia.
        if is_twin:
            rotor_cfg = wspec.propulsion["rotor"]
            prop_r = 0.5 * float(wspec.propulsion["prop"]["diameter_m"])
            exp_axial = float(rotor_cfg["physical_inertia_kg_m2"])
            prop_entries = [
                (f"{s}_prop", FRD_TO_FLU @ wspec.prop_position(s), int(wspec.motor_spin(s)))
                for s in ("left", "right")
            ]
        else:
            rotor_cfg = wspec.data["articulation"]["rotor"]
            prop_r = 0.5 * float(wspec.propulsion["propeller"]["diameter_m"])
            exp_axial = float(wspec.prop_inertia_kg_m2) + float(wspec.motor_inertia_kg_m2)
            prop_entries = [("prop", FRD_TO_FLU @ wspec.motor_position, int(wspec.prop_spin))]

        for pname, exp_pos_flu, spin in prop_entries:
            j = w_joints[f"{pname}_joint"]
            np.testing.assert_allclose(_xyz(j.find("origin")), exp_pos_flu, atol=1e-5)
            np.testing.assert_allclose(_xyz(j.find("axis")), [1.0, 0.0, 0.0], atol=1e-6)
            assert float(j.find("dynamics").attrib["damping"]) == pytest.approx(
                float(rotor_cfg["bearing_damping_nms"]), rel=1e-6
            )
            comment = _joint_spin_comment(w_text, f"{pname}_joint")
            assert f"spin: {spin:+d}" in comment, f"{pname}_joint comment {comment!r} missing spin {spin:+d}"
            pm, pcom, pI = _link_inertial(w_links[pname])
            assert pm == pytest.approx(float(rotor_cfg["mass_kg"]), rel=1e-6)
            np.testing.assert_allclose(pcom, np.zeros(3), atol=1e-6)
            assert pI[0, 0] == pytest.approx(exp_axial, rel=1e-5)
            cyl = w_links[pname].find("collision/geometry/cylinder")
            assert float(cyl.attrib["radius"]) == pytest.approx(prop_r, abs=1e-5)

        if is_twin:
            _assert_mirror_y_point(
                _xyz(w_joints["left_prop_joint"].find("origin")),
                _xyz(w_joints["right_prop_joint"].find("origin")),
                label="ak_w2_mk1 prop origin",
            )
            assert wspec.motor_spin("left") == -wspec.motor_spin("right")
            _assert_mirror_y_bbox(
                _load_obj_vertices(w_path.parent / "meshes" / "left_prop.obj"),
                _load_obj_vertices(w_path.parent / "meshes" / "right_prop.obj"),
                atol=1e-5,
                label="ak_w2_mk1 prop mesh",
            )

        np.testing.assert_allclose(_xyz(w_joints["camera_joint"].find("origin")), FRD_TO_FLU @ lens_frd, atol=1e-5)


@pytest.mark.parametrize("spec", MODELS, ids=[m["name"] for m in MODELS])
def test_urdf_loads_in_mujoco(spec, tmp_path):
    del tmp_path
    mujoco = pytest.importorskip("mujoco")
    urdf_path: Path = spec["path"]
    # Pure URDF import
    pure = mujoco.MjModel.from_xml_path(str(urdf_path))
    assert pure.njnt == sum(1 for t in spec["joints"].values() if t != "fixed")

    # Import with visual OBJ meshes and separate base_link mass enabled.
    wrapped = urdf_path.read_text(encoding="utf-8").replace(
        "</robot>",
        '  <mujoco><compiler discardvisual="false" strippath="false" fusestatic="false"/></mujoco>\n</robot>',
    )
    # Write alongside original so relative meshes/ paths resolve directly.
    check_urdf = urdf_path.parent / "_mujoco_check.urdf"
    try:
        check_urdf.write_text(wrapped, encoding="utf-8")
        vis = mujoco.MjModel.from_xml_path(str(check_urdf))
    finally:
        check_urdf.unlink(missing_ok=True)
    assert vis.nmesh >= 4
    exp_mass, exp_I = _expected_mass_inertia(spec["source"])
    _assert_mujoco_model_valid(mujoco, vis, exp_mass=exp_mass, exp_I=exp_I, check_all_bodies_positive=False)


def test_mujoco_mjcf_matches_specs_and_urdf_joints():
    mujoco = pytest.importorskip("mujoco")

    qspec = load_multirotor_spec("fpv_quad_5in")
    q_model = mujoco.MjModel.from_xml_string(multirotor_mjcf(qspec))
    _assert_mujoco_model_valid(
        mujoco, q_model, exp_mass=qspec.total_mass_kg, exp_I=qspec.inertia_diag, check_all_bodies_positive=True
    )

    for model_name, w_path, wspec, is_twin in [
        ("ak_w2_mk1", URDF_ROOT / "fixed_wing" / "ak_w2_mk1" / "ak_w2_mk1.urdf", load_twin_wing_spec(TWIN_SPEC_PATH), True),
        ("ak_w1_mk1", URDF_ROOT / "fixed_wing" / "ak_w1_mk1" / "ak_w1_mk1.urdf", load_single_wing_spec(SINGLE_SPEC_PATH), False),
    ]:
        mjcf_xml = twin_wing_mjcf(wspec) if is_twin else single_wing_mjcf(wspec)
        mj_model = mujoco.MjModel.from_xml_string(mjcf_xml)
        _assert_mujoco_model_valid(
            mujoco, mj_model, exp_mass=wspec.total_mass_kg, exp_I=wspec.inertia_diag, check_all_bodies_positive=True
        )
        urdf_joints = {el.attrib["name"]: el for el in ET.parse(w_path).getroot().findall("joint")}
        for side in ("left", "right"):
            bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_elevon")
            jid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_elevon_joint")
            uj = urdf_joints[f"{side}_elevon_joint"]
            np.testing.assert_allclose(
                _xyz(uj.find("origin")), FRD_TO_FLU @ mj_model.body_pos[bid], atol=1e-5, err_msg=f"{model_name} {side}"
            )
            np.testing.assert_allclose(
                _xyz(uj.find("axis")), FRD_TO_FLU @ mj_model.jnt_axis[jid], atol=1e-5, err_msg=f"{model_name} {side}"
            )
            np.testing.assert_allclose(
                mj_model.jnt_range[jid],
                [float(uj.find("limit").attrib["lower"]), float(uj.find("limit").attrib["upper"])],
                atol=1e-5,
            )
        prop_names = ("left_prop", "right_prop") if is_twin else ("prop",)
        for pname in prop_names:
            bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, pname)
            jid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, f"{pname}_joint")
            uj = urdf_joints[f"{pname}_joint"]
            np.testing.assert_allclose(
                _xyz(uj.find("origin")), FRD_TO_FLU @ mj_model.body_pos[bid], atol=1e-5, err_msg=f"{model_name} {pname}"
            )
            np.testing.assert_allclose(
                _xyz(uj.find("axis")), FRD_TO_FLU @ mj_model.jnt_axis[jid], atol=1e-6, err_msg=f"{model_name} {pname}"
            )
