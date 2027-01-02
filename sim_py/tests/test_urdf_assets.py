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

from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402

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


@pytest.mark.parametrize("spec", MODELS, ids=[m["name"] for m in MODELS])
def test_urdf_loads_in_mujoco(spec, tmp_path):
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
    exp_mass, _ = _expected_mass_inertia(spec["source"])
    np.testing.assert_allclose(vis.body_mass.sum(), exp_mass, atol=1e-5)
