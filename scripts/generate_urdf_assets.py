#!/usr/bin/env python3
"""Generate ready-to-use ROS REP-103 FLU URDFs and compact OBJ/MTL meshes.

Reads the canonical visual bundles under ``assets/meshes/`` and the matching
airframe specs under ``aerial_kit/airframes/`` and writes:

    assets/urdf/multirotor/ak_q5_mk1/   (dc5 + fpv_quad_5in.yaml)
    assets/urdf/fixed_wing/ak_w2_mk1/   (twin_1104 + twin_1104.yaml)
    assets/urdf/fixed_wing/ak_w1_mk1/   (single_2205 + single_2205.yaml)

All output URDFs use ROS REP-103 FLU body coordinates (+X forward, +Y left,
+Z up), metres, with the composite center of mass at the ``base_link`` origin
``(0, 0, 0)``. Meshes are referenced with relative ``meshes/<file>.obj`` paths
so they load directly in ROS 2, RViz, Gazebo, PyBullet, MuJoCo, and Isaac Sim.

Usage:
    python3 scripts/generate_urdf_assets.py          # regenerate all three
    python3 scripts/generate_urdf_assets.py --check  # exit nonzero on drift
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.single_wing.mjcf import twin_geometry_view  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402
from aerial_kit.airframes.twin_wing.geometry import Mesh, TwinWingGeometry, cylinder_between  # noqa: E402

MESH_ROOT = REPO / "assets" / "meshes"
URDF_ROOT = REPO / "assets" / "urdf"
TWIN_SPEC_PATH = REPO / "aerial_kit" / "airframes" / "twin_wing" / "twin_1104.yaml"
SINGLE_SPEC_PATH = REPO / "aerial_kit" / "airframes" / "single_wing" / "single_2205.yaml"

# Proper 180 deg rotation about +X: FRD -> FLU (det = +1, preserves winding).
FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])

# Bought-part visual stand-ins in body FRD metres (kept in sync with showcase wings).
WING_BOUGHT = {
    "twin": {
        "motors": [
            (-0.090, -0.106, -0.036, -0.0065, 0.0068),
            (-0.090, -0.106, 0.036, -0.0065, 0.0068),
        ],
        "lens": (0.1425, 0.1475, 0.0, -0.003, 0.0062),
    },
    "single": {
        "motors": [
            (-0.066, -0.086, 0.0, -0.0084, 0.0139),
        ],
        "lens": (0.1775, 0.1835, 0.0, -0.005, 0.0085),
    },
}

WING_EXTRA_MATERIALS = {
    "motor_bell_mat": {"rgba": [0.55, 0.57, 0.60, 1.0], "specular": 0.80, "shininess": 0.80},
    "motor_dark_mat": {"rgba": [0.08, 0.08, 0.10, 1.0], "specular": 0.30, "shininess": 0.40},
    "prop_mat": {"rgba": [0.08, 0.56, 0.72, 1.0], "specular": 0.60, "shininess": 0.60},
    "lens_mat": {"rgba": [0.02, 0.04, 0.08, 1.0], "specular": 1.00, "shininess": 1.00},
}


@dataclass
class PartData:
    name: str
    material: str
    vertices: np.ndarray            # (nv, 3) float64, link-local FLU metres
    normals: np.ndarray             # (nv, 3) float64, link-local FLU unit normals
    uvs: np.ndarray | None          # (nv, 2) float64, OBJ bottom-left UV origin
    faces: np.ndarray               # (nf, 3) int64


@dataclass
class BodyMass:
    name: str
    mass_kg: float
    com_m: np.ndarray               # (3,) vehicle FLU metres about composite CG
    inertia_kg_m2: np.ndarray       # (3, 3) about body COM, FLU axes


def _parallel(mass: float, offset: np.ndarray) -> np.ndarray:
    d = np.asarray(offset, dtype=float)
    return mass * (float(d @ d) * np.eye(3) - np.outer(d, d))


def _f(value: float, digits: int = 6) -> str:
    val = float(value)
    if abs(val) < 1e-12:
        val = 0.0
    text = f"{val:.{digits}f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _vec(values: Iterable[float], digits: int = 6) -> str:
    return " ".join(_f(v, digits) for v in values)


def _fmt_sci(value: float) -> str:
    val = float(value)
    if abs(val) < 1e-15:
        return "0"
    return f"{val:.8g}"


def _read_msh(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray | None, np.ndarray]:
    raw = path.read_bytes()
    nv, nn, nuv, nf = struct.unpack_from("<4i", raw, 0)
    expected = 16 + nv * 12 + nn * 12 + nuv * 8 + nf * 12
    if len(raw) != expected:
        raise ValueError(f"{path}: size {len(raw)} does not match header ({expected})")
    off = 16
    verts = np.frombuffer(raw, "<f4", nv * 3, off).reshape(nv, 3).astype(np.float64)
    off += nv * 12
    norms = np.frombuffer(raw, "<f4", nn * 3, off).reshape(nn, 3).astype(np.float64)
    off += nn * 12
    uvs = (
        np.frombuffer(raw, "<f4", nuv * 2, off).reshape(nuv, 2).astype(np.float64)
        if nuv > 0
        else None
    )
    off += nuv * 8
    faces = np.frombuffer(raw, "<i4", nf * 3, off).reshape(nf, 3).astype(np.int64)
    return verts, norms, uvs, faces


def _normalize_rows(arr: np.ndarray) -> np.ndarray:
    lens = np.linalg.norm(arr, axis=1, keepdims=True)
    return np.where(lens > 1e-12, arr / np.maximum(lens, 1e-12), np.array([0.0, 0.0, 1.0]))


def _mesh_to_part(
    name: str,
    material: str,
    mesh: Mesh,
    rot: np.ndarray = FRD_TO_FLU,
    shift_flu: np.ndarray | None = None,
) -> PartData:
    verts = mesh.vertices @ rot.T
    if shift_flu is not None:
        verts = verts + shift_flu
    faces = np.asarray(mesh.faces, dtype=np.int64)
    fn = np.cross(verts[faces[:, 1]] - verts[faces[:, 0]], verts[faces[:, 2]] - verts[faces[:, 0]])
    keep = np.linalg.norm(fn, axis=1) > 1e-14
    faces = faces[keep]
    fn = _normalize_rows(fn[keep])
    # Expand corners with face normals so sharp stand-in cylinders/blades shade cleanly.
    tri_v = verts[faces].reshape(-1, 3)
    tri_n = np.repeat(fn, 3, axis=0)
    tri_f = np.arange(len(tri_v), dtype=np.int64).reshape(-1, 3)
    return PartData(name=name, material=material, vertices=tri_v, normals=tri_n, uvs=None, faces=tri_f)


def _x_cylinder_mesh(x0: float, x1: float, y: float, z: float, radius: float, segments: int = 20) -> Mesh:
    return cylinder_between(
        np.array([x0, y, z], dtype=float),
        np.array([x1, y, z], dtype=float),
        radius,
        segments=segments,
    )


def _uv_ellipsoid_mesh(center: np.ndarray, radii: np.ndarray, lat: int = 8, lon: int = 16) -> Mesh:
    verts = []
    for i in range(lat + 1):
        theta = math.pi * i / lat
        st, ct = math.sin(theta), math.cos(theta)
        for j in range(lon):
            phi = 2.0 * math.pi * j / lon
            verts.append(center + radii * np.array([ct, st * math.cos(phi), st * math.sin(phi)]))
    faces = []
    for i in range(lat):
        for j in range(lon):
            jn = (j + 1) % lon
            a = i * lon + j
            b = i * lon + jn
            c = (i + 1) * lon + jn
            d = (i + 1) * lon + j
            if i > 0:
                faces.append((a, d, c))
            if i < lat - 1:
                faces.append((a, c, b))
    return Mesh(np.asarray(verts, dtype=float), np.asarray(faces, dtype=np.int64))


def _write_mtl(materials: dict[str, dict], texture_files: dict[str, str], header: str) -> bytes:
    lines = [f"# {header}", ""]
    for name in sorted(materials):
        m = materials[name]
        r, g, b = (float(c) for c in m["rgba"][:3])
        alpha = float(m["rgba"][3]) if len(m["rgba"]) > 3 else 1.0
        spec = float(m.get("specular", 0.35))
        shine = float(m.get("shininess", 0.4))
        ns = max(1.0, min(1000.0, shine * 128.0))
        tex_key = m.get("texture")
        if tex_key:
            lines += [
                f"newmtl {name}",
                "Ka 0.550 0.550 0.550",
                f"Kd {r:.3f} {g:.3f} {b:.3f}",
                f"Ks {spec:.3f} {spec:.3f} {spec:.3f}",
                f"Ns {ns:.1f}",
                f"d {alpha:.3f}",
                f"map_Kd {texture_files[tex_key]}",
                "",
            ]
        else:
            lines += [
                f"newmtl {name}",
                f"Ka {0.45 * r:.3f} {0.45 * g:.3f} {0.45 * b:.3f}",
                f"Kd {r:.3f} {g:.3f} {b:.3f}",
                f"Ks {spec:.3f} {spec:.3f} {spec:.3f}",
                f"Ns {ns:.1f}",
                f"d {alpha:.3f}",
                "",
            ]
    return ("\n".join(lines)).encode("utf-8")


def _fmt_compact(value: float, decimals: int) -> str:
    val = round(float(value), decimals)
    if val == 0.0:
        return "0"
    text = f"{val:.{decimals}f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _encode_obj(parts: list[PartData], mtl_name: str, header: str) -> bytes:
    """Serialize deduplicated multi-material OBJ with vertices (0.01 mm), UVs, and normals."""
    v_map: dict[tuple[float, float, float], int] = {}
    t_map: dict[tuple[float, float], int] = {}
    n_map: dict[tuple[float, float, float], int] = {}
    vs: list[tuple[float, float, float]] = []
    ts: list[tuple[float, float]] = []
    ns: list[tuple[float, float, float]] = []
    face_blocks: list[str] = []

    # Check upfront whether any part in this OBJ carries texture coordinates so
    # every face line uses a uniform format (avoids strict parsers dropping UVs).
    any_uv = any(p.uvs is not None and len(p.uvs) == len(p.vertices) for p in parts)
    default_vt_idx: int | None = None
    if any_uv:
        t_map[(0.0, 0.0)] = 1
        ts.append((0.0, 0.0))
        default_vt_idx = 1

    for part in parts:
        # Filter degenerate faces before indexing vertices.
        v, n, uv, f = part.vertices, part.normals, part.uvs, part.faces
        area = np.linalg.norm(
            np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1
        )
        valid = (
            (f[:, 0] != f[:, 1])
            & (f[:, 1] != f[:, 2])
            & (f[:, 0] != f[:, 2])
            & (area > 1e-14)
        )
        f = f[valid]
        if len(f) == 0:
            continue

        vi_lookup = []
        for x in v:
            key = (round(float(x[0]), 5), round(float(x[1]), 5), round(float(x[2]), 5))
            idx = v_map.get(key)
            if idx is None:
                idx = len(vs) + 1
                v_map[key] = idx
                vs.append(key)
            vi_lookup.append(idx)

        ni_lookup = []
        for x in n:
            key = (round(float(x[0]), 2), round(float(x[1]), 2), round(float(x[2]), 2))
            if key == (0.0, 0.0, 0.0):
                key = (0.0, 0.0, 1.0)
            idx = n_map.get(key)
            if idx is None:
                idx = len(ns) + 1
                n_map[key] = idx
                ns.append(key)
            ni_lookup.append(idx)

        ti_lookup = None
        if any_uv:
            if uv is not None and len(uv) == len(v):
                ti_lookup = []
                for x in uv:
                    key = (round(float(x[0]), 4), round(float(x[1]), 4))
                    idx = t_map.get(key)
                    if idx is None:
                        idx = len(ts) + 1
                        t_map[key] = idx
                        ts.append(key)
                    ti_lookup.append(idx)
            else:
                ti_lookup = [default_vt_idx] * len(v)

        face_blocks.append(f"o {part.name}")
        face_blocks.append(f"usemtl {part.material}")
        for tri in f:
            a, b, c = int(tri[0]), int(tri[1]), int(tri[2])
            va, vb, vc = vi_lookup[a], vi_lookup[b], vi_lookup[c]
            if va == vb or vb == vc or va == vc:
                continue
            na, nb, nc = ni_lookup[a], ni_lookup[b], ni_lookup[c]
            if ti_lookup is not None:
                ta, tb, tc = ti_lookup[a], ti_lookup[b], ti_lookup[c]
                face_blocks.append(f"f {va}/{ta}/{na} {vb}/{tb}/{nb} {vc}/{tc}/{nc}")
            else:
                face_blocks.append(f"f {va}//{na} {vb}//{nb} {vc}//{nc}")

    lines = [f"# {header}", f"mtllib {mtl_name}"]
    lines.extend(
        f"v {_fmt_compact(x[0], 5)} {_fmt_compact(x[1], 5)} {_fmt_compact(x[2], 5)}" for x in vs
    )
    lines.extend(f"vt {_fmt_compact(x[0], 4)} {_fmt_compact(x[1], 4)}" for x in ts)
    lines.extend(
        f"vn {_fmt_compact(x[0], 2)} {_fmt_compact(x[1], 2)} {_fmt_compact(x[2], 2)}" for x in ns
    )
    lines.extend(face_blocks)
    return ("\n".join(lines) + "\n").encode("utf-8")


def _load_bundle_parts(
    folder: Path,
    rot: np.ndarray,
    skip_materials: set[str] | None = None,
) -> tuple[dict, dict[str, list[PartData]]]:
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    by_body: dict[str, list[PartData]] = {}
    for entry in manifest["parts"]:
        mat = entry["material"]
        if skip_materials and mat in skip_materials:
            continue
        v, n, uv, f = _read_msh(folder / f"{entry['name']}.msh")
        v_out = v @ rot.T
        n_out = _normalize_rows(n @ rot.T)
        # MuJoCo .msh uses top-left image UV origin; Wavefront OBJ uses bottom-left.
        uv_out = None
        if uv is not None and len(uv) == len(v):
            uv_out = np.column_stack([uv[:, 0], 1.0 - uv[:, 1]])
        by_body.setdefault(entry["body"], []).append(
            PartData(
                name=entry["name"],
                material=mat,
                vertices=v_out,
                normals=n_out,
                uvs=uv_out,
                faces=f,
            )
        )
    return manifest, by_body


def _shift_parts(parts: list[PartData], offset: np.ndarray) -> list[PartData]:
    return [
        PartData(
            name=p.name,
            material=p.material,
            vertices=p.vertices + offset,
            normals=p.normals,
            uvs=p.uvs,
            faces=p.faces,
        )
        for p in parts
    ]


def _check_physical_inertia(label: str, inertia: np.ndarray) -> np.ndarray:
    sym = 0.5 * (inertia + inertia.T)
    eig = np.linalg.eigvalsh(sym)
    if eig.min() <= 0.0 or eig.max() > eig.sum() - eig.max() + 1e-12:
        raise ValueError(f"{label}: unphysical inertia eigenvalues {eig}")
    return sym


def _solve_root_mass(
    total_mass: float,
    total_inertia_diag: np.ndarray,
    children: list[BodyMass],
    label: str,
) -> BodyMass:
    m_root = float(total_mass) - sum(c.mass_kg for c in children)
    if m_root <= 0.0:
        raise ValueError(f"{label}: child masses exceed total mass {total_mass}")
    com_root = -sum(c.mass_kg * c.com_m for c in children) / m_root
    inertia = np.diag(np.asarray(total_inertia_diag, dtype=float))
    for c in children:
        inertia -= c.inertia_kg_m2 + _parallel(c.mass_kg, c.com_m)
    inertia -= _parallel(m_root, com_root)
    inertia = _check_physical_inertia(f"{label} base_link", inertia)
    return BodyMass("base_link", m_root, com_root, inertia)


def _inertial_xml(mass: float, com_local: np.ndarray, inertia: np.ndarray, indent: str) -> str:
    return (
        f"{indent}<inertial>\n"
        f'{indent}  <origin xyz="{_vec(com_local)}" rpy="0 0 0"/>\n'
        f'{indent}  <mass value="{_fmt_sci(mass)}"/>\n'
        f'{indent}  <inertia ixx="{_fmt_sci(inertia[0, 0])}" ixy="{_fmt_sci(inertia[0, 1])}" '
        f'ixz="{_fmt_sci(inertia[0, 2])}" iyy="{_fmt_sci(inertia[1, 1])}" '
        f'iyz="{_fmt_sci(inertia[1, 2])}" izz="{_fmt_sci(inertia[2, 2])}"/>\n'
        f"{indent}</inertial>"
    )


def _rotmat_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Convert proper rotation matrix to URDF fixed-axis XYZ (roll, pitch, yaw)."""
    sy = -R[2, 0]
    sy = max(-1.0, min(1.0, float(sy)))
    pitch = math.asin(sy)
    if abs(sy) < 1.0 - 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def _align_x_and_chord_rpy(
    axis_x: np.ndarray, chord_hint: np.ndarray
) -> tuple[tuple[float, float, float], float]:
    """Build orthonormal basis with +X along ``axis_x`` and return ``(rpy, chord_proj)``."""
    ex = axis_x / np.linalg.norm(axis_x)
    ey = chord_hint - np.dot(chord_hint, ex) * ex
    if np.linalg.norm(ey) < 1e-9:
        ey = np.array([1.0, 0.0, 0.0])
    ey /= np.linalg.norm(ey)
    ez = np.cross(ex, ey)
    if ez[2] < 0.0:
        ey = -ey
        ez = -ez
    return _rotmat_to_rpy(np.column_stack([ex, ey, ez])), abs(float(np.dot(ey, chord_hint)))


def _align_y_rpy(axis_y: np.ndarray) -> tuple[tuple[float, float, float], float]:
    """Build orthonormal basis with +Y along ``axis_y`` and return ``(rpy, chord_proj)``."""
    ey = axis_y / np.linalg.norm(axis_y)
    if ey[1] < 0.0:
        ey = -ey
    ex = np.array([1.0, 0.0, 0.0]) - float(ey[0]) * ey
    if np.linalg.norm(ex) < 1e-9:
        ex = np.array([0.0, 0.0, 1.0])
    ex /= np.linalg.norm(ex)
    ez = np.cross(ex, ey)
    if ez[2] < 0.0:
        ex = -ex
        ez = -ez
    return _rotmat_to_rpy(np.column_stack([ex, ey, ez])), abs(float(ex[0]))


def _build_ak_q5_mk1() -> dict[str, bytes]:
    bundle = MESH_ROOT / "dc5"
    manifest, by_body = _load_bundle_parts(bundle, np.eye(3), skip_materials={"rotor_disc"})
    qspec = load_multirotor_spec("fpv_quad_5in")

    total_mass = float(manifest["mass_properties"]["total_mass_kg"])
    total_inertia = np.asarray(manifest["mass_properties"]["inertia_kg_m2"], dtype=float)
    r_mass = float(qspec.rotor_cfg["mass_kg"])
    r_axial = float(qspec.rotor_cfg["physical_inertia_kg_m2"])
    r_trans = 0.5 * r_axial + 1e-9
    r_inertia = np.diag([r_trans, r_trans, r_axial])
    prop_r = 0.5 * float(manifest["prop"]["diameter_m"])

    rotors = manifest["rotors"]
    children = [
        BodyMass(
            name=f"{r['name']}_rotor",
            mass_kg=r_mass,
            com_m=np.asarray(r["position_m"], dtype=float),
            inertia_kg_m2=r_inertia,
        )
        for r in rotors
    ]
    root = _solve_root_mass(total_mass, total_inertia, children, "ak_q5_mk1")

    materials = {k: v for k, v in manifest["materials"].items() if k != "rotor_disc"}
    texture_files = {t: f"{t}.png" for t in manifest.get("textures", [])}
    out: dict[str, bytes] = {}
    mtl_name = "ak_q5_mk1.mtl"
    header = "AK Q5 Mk1 (5-inch deadcat FPV quadrotor), FLU metres, CG at base_link origin."

    out[f"meshes/{mtl_name}"] = _write_mtl(materials, texture_files, header)
    for t in manifest.get("textures", []):
        out[f"meshes/{t}.png"] = (bundle / f"{t}.png").read_bytes()

    out["meshes/base_link.obj"] = _encode_obj(by_body["body"], mtl_name, header)
    for r in rotors:
        rbody = f"{r['name']}_rotor"
        hub = np.asarray(r["position_m"], dtype=float)
        out[f"meshes/{rbody}.obj"] = _encode_obj(
            _shift_parts(by_body[rbody], -hub), mtl_name, f"{header} Link: {rbody}."
        )

    cam = manifest["camera"]
    cam_pos = np.asarray(cam["position_m"], dtype=float)
    cam_pitch_rad = -math.radians(float(cam["uptilt_deg"]))  # negative pitch tilts +X upward in FLU

    # Compact collision bounds aligned with the dc5 body & battery pack.
    rotor_links_xml = []
    rotor_joints_xml = []
    for r in rotors:
        rname = r["name"]
        rbody = f"{rname}_rotor"
        hub = np.asarray(r["position_m"], dtype=float)
        spin_comment = "CW from above (negative +Z)" if r["spin"] == "cw" else "CCW from above (positive +Z)"
        rotor_links_xml.append(
            f'  <link name="{rbody}">\n'
            f"{_inertial_xml(r_mass, np.zeros(3), r_inertia, '    ')}\n"
            f'    <visual name="{rbody}_visual">\n'
            f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
            f'      <geometry>\n'
            f'        <mesh filename="meshes/{rbody}.obj"/>\n'
            f'      </geometry>\n'
            f'    </visual>\n'
            f'    <collision name="{rbody}_collision">\n'
            f'      <origin xyz="0 0 0.002" rpy="0 0 0"/>\n'
            f'      <geometry>\n'
            f'        <cylinder radius="{_f(prop_r, 5)}" length="0.012"/>\n'
            f'      </geometry>\n'
            f'    </collision>\n'
            f'  </link>'
        )
        rotor_joints_xml.append(
            f'  <!-- {rname}: {spin_comment} -->\n'
            f'  <joint name="{rbody}_joint" type="continuous">\n'
            f'    <parent link="base_link"/>\n'
            f'    <child link="{rbody}"/>\n'
            f'    <origin xyz="{_vec(hub)}" rpy="0 0 0"/>\n'
            f'    <axis xyz="0 0 1"/>\n'
            f'    <dynamics damping="{_fmt_sci(qspec.rotor_cfg["bearing_damping_nms"])}" friction="0"/>\n'
            f'  </joint>'
        )

    urdf = f"""<?xml version="1.0"?>
<robot name="ak_q5_mk1">
  <!--
    AK Q5 Mk1 — 5-inch deadcat FPV quadrotor (AerialKit).
    Frame: ROS REP-103 body FLU (+X forward, +Y left, +Z up), metres.
    Composite CG is at the base_link origin (0, 0, 0):
      total mass: {_f(total_mass, 4)} kg
      inertia diag (kg*m^2): [{_vec(total_inertia, 6)}]
    Geometry, composite mass/inertia, deadcat rotor hubs, and 25 deg FPV
    camera come from assets/meshes/dc5/manifest.json; rotor mass (0.012 kg),
    physical rotor inertia (8e-6 kg*m^2), and bearing damping come from
    aerial_kit/airframes/multirotor_specs/fpv_quad_5in.yaml.
    Mass, inertia, and thrust parameters are design/research estimates, not
    bench measurements.
    License: MIT (see repository root LICENSE). Credit to AerialKit appreciated.
  -->

  <link name="base_link">
{_inertial_xml(root.mass_kg, root.com_m, root.inertia_kg_m2, '    ')}
    <visual name="base_link_visual">
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="meshes/base_link.obj"/>
      </geometry>
    </visual>
    <!-- Main chassis/arms/skids box -->
    <collision name="chassis_collision">
      <origin xyz="-0.008 0 -0.008" rpy="0 0 0"/>
      <geometry>
        <box size="0.21 0.16 0.044"/>
      </geometry>
    </collision>
    <!-- Top-mounted 6S 1300 mAh LiPo -->
    <collision name="battery_collision">
      <origin xyz="-0.004 0 0.025" rpy="0 0 0"/>
      <geometry>
        <box size="0.08 0.038 0.028"/>
      </geometry>
    </collision>
  </link>

{chr(10).join(rotor_links_xml)}

  <!-- Onboard FPV camera frame (+X optical axis, {cam["uptilt_deg"]:.0f} deg uptilt) -->
  <link name="camera_link"/>

{chr(10).join(rotor_joints_xml)}

  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="{_vec(cam_pos)}" rpy="0 {_f(cam_pitch_rad)} 0"/>
  </joint>
</robot>
"""
    out["ak_q5_mk1.urdf"] = urdf.encode("utf-8")
    return out


def _build_wing_bundle(kind: str) -> dict[str, bytes]:
    if kind == "twin":
        model_name = "ak_w2_mk1"
        title = "AK W2 Mk1 — 240 mm twin-pusher flying wing (AerialKit)"
        bundle = MESH_ROOT / "twin_1104"
        spec = load_twin_wing_spec(TWIN_SPEC_PATH)
        blades_spec = spec
        hinge_fn = spec.elevon_hinge
        elevon_masses = {s: spec.elevon_mass(s) for s in ("left", "right")}
        servo = spec.elevons["servo"]
        rotor_cfg = spec.propulsion["rotor"]
        r_mass = float(rotor_cfg["mass_kg"])
        r_axial = float(rotor_cfg["physical_inertia_kg_m2"])
        r_trans = 0.5 * r_axial + 1e-8
        prop_specs = [
            (
                f"{s}_prop",
                s,
                spec.prop_position(s),
                spec.motor_spin(s),
                WING_BOUGHT["twin"]["motors"][i],
            )
            for i, s in enumerate(("left", "right"))
        ]
        spec_note = "aerial_kit/airframes/twin_wing/twin_1104.yaml"
        prop_damping = float(rotor_cfg["bearing_damping_nms"])
        prop_d_m = float(spec.propulsion["prop"]["diameter_m"])
        center_half = np.asarray(spec.collision["center_box_half_m"], dtype=float)
        wing_thick = 0.012
        extra_note = (
            "    Physical rotor inertia (6e-7 kg*m^2 per rotor) is used here rather than\n"
            "    the angular-momentum-scaled display shaft inertia used inside MuJoCo."
        )
    else:
        model_name = "ak_w1_mk1"
        title = "AK W1 Mk1 — 434 mm single-pusher flying wing (AerialKit)"
        bundle = MESH_ROOT / "single_2205"
        spec = load_single_wing_spec(SINGLE_SPEC_PATH)
        blades_spec = twin_geometry_view(spec)
        hinge_fn = spec.elevon_hinge
        elevon_masses = {s: blades_spec.elevon_mass(s) for s in ("left", "right")}
        servo = spec.data["articulation"]["elevon_servo"]
        rotor_cfg = spec.data["articulation"]["rotor"]
        r_mass = float(rotor_cfg["mass_kg"])
        r_axial = float(spec.prop_inertia_kg_m2) + float(spec.motor_inertia_kg_m2)
        r_trans = 0.5 * r_axial + 1e-8
        prop_specs = [
            ("prop", "right", spec.motor_position, spec.prop_spin, WING_BOUGHT["single"]["motors"][0])
        ]
        spec_note = "aerial_kit/airframes/single_wing/single_2205.yaml"
        prop_damping = float(rotor_cfg["bearing_damping_nms"])
        prop_d_m = float(spec.propulsion["propeller"]["diameter_m"])
        center_half = np.asarray(spec.data["collision"]["center_box_half_m"], dtype=float)
        wing_thick = 0.016
        extra_note = (
            "    Rotor axial inertia (1.2e-5 kg*m^2) sums propeller and motor bell\n"
            "    inertias from the YAML spec."
        )

    manifest, by_body = _load_bundle_parts(bundle, FRD_TO_FLU)
    materials = dict(manifest["materials"])
    materials.update(WING_EXTRA_MATERIALS)
    texture_files = {t: f"{t}.png" for t in manifest.get("textures", [])}
    out: dict[str, bytes] = {}
    mtl_name = f"{model_name}.mtl"
    header = f"{model_name} ({title.split(' — ')[1]}), FLU metres, CG at base_link origin."

    out[f"meshes/{mtl_name}"] = _write_mtl(materials, texture_files, header)
    for t in manifest.get("textures", []):
        out[f"meshes/{t}.png"] = (bundle / f"{t}.png").read_bytes()

    # Add motor stator and nose lens visual stand-ins onto base_link (same as showcase wings).
    bought = WING_BOUGHT[kind]
    base_parts = list(by_body["body"])
    for k, (x0, x1, y, z, r) in enumerate(bought["motors"]):
        stator = _x_cylinder_mesh(x0, x0 - 0.3 * (x0 - x1), y, z, 0.8 * r, segments=18)
        base_parts.append(_mesh_to_part(f"motor_stator_{k}", "motor_dark_mat", stator))
    lx0, lx1, ly, lz, lr = bought["lens"]
    barrel = _x_cylinder_mesh(lx0 - 0.004, lx1, ly, lz, lr, segments=18)
    glass = _uv_ellipsoid_mesh(
        np.array([lx1, ly, lz], dtype=float),
        np.array([0.25 * lr, 0.66 * lr, 0.66 * lr], dtype=float),
        lat=6,
        lon=14,
    )
    base_parts.append(_mesh_to_part("camera_barrel", "motor_dark_mat", barrel))
    base_parts.append(_mesh_to_part("camera_glass", "lens_mat", glass))
    out["meshes/base_link.obj"] = _encode_obj(base_parts, mtl_name, header)

    # Mass split in FLU about composite CG (0, 0, 0).
    children: list[BodyMass] = []
    elevon_info = {}
    for side in ("left", "right"):
        p0_frd, p1_frd, axis_frd = hinge_fn(side)
        origin_flu = FRD_TO_FLU @ (0.5 * (p0_frd + p1_frd))
        axis_flu = FRD_TO_FLU @ axis_frd
        axis_flu /= np.linalg.norm(axis_flu)
        em = elevon_masses[side]
        com_flu = FRD_TO_FLU @ em.com_m
        inertia_flu = FRD_TO_FLU @ em.inertia_kg_m2 @ FRD_TO_FLU.T
        elevon_info[side] = (origin_flu, axis_flu, em.mass_kg, com_flu, inertia_flu, p0_frd, p1_frd)
        children.append(BodyMass(f"{side}_elevon", em.mass_kg, com_flu, inertia_flu))

        out[f"meshes/{side}_elevon.obj"] = _encode_obj(
            _shift_parts(by_body[f"{side}_elevon"], -origin_flu),
            mtl_name,
            f"{header} Link: {side}_elevon.",
        )

    blade_geo = TwinWingGeometry(blades_spec)
    prop_info = []
    prop_inertia = np.diag([r_axial, r_trans, r_trans])
    for body_name, blade_side, pos_frd, spin, motor in prop_specs:
        pos_flu = FRD_TO_FLU @ np.asarray(pos_frd, dtype=float)
        children.append(BodyMass(body_name, r_mass, pos_flu, prop_inertia))
        blades, tips = blade_geo.prop_blades(blade_side)
        length = motor[0] - motor[1]
        bell = _x_cylinder_mesh(
            motor[1] - pos_frd[0] + 0.001, motor[1] - pos_frd[0] + 0.7 * length, 0.0, 0.0, motor[4], 18
        )
        hub = _x_cylinder_mesh(
            -0.004, motor[1] - pos_frd[0] + 0.001, 0.0, 0.0, 0.28 * motor[4], 14
        )
        prop_parts = [
            _mesh_to_part(f"{body_name}_blades", "prop_mat", blades),
            _mesh_to_part(f"{body_name}_tips", "prop_mat", tips),
            _mesh_to_part(f"{body_name}_bell", "motor_bell_mat", bell),
            _mesh_to_part(f"{body_name}_hub", "motor_bell_mat", hub),
        ]
        out[f"meshes/{body_name}.obj"] = _encode_obj(
            prop_parts, mtl_name, f"{header} Link: {body_name}."
        )
        prop_info.append((body_name, pos_flu, spin))

    total_mass = float(spec.total_mass_kg)
    total_inertia = np.asarray(spec.inertia_diag, dtype=float)
    root = _solve_root_mass(total_mass, total_inertia, children, model_name)

    # Swept wing collision slabs (thin rotated boxes derived from YAML planform).
    wing_coll_xml = []
    half_span = float(spec.span if hasattr(spec, "span") else 0.0) * 0.5
    for side, sgn in (("left", -1.0), ("right", 1.0)):
        y_in = float(center_half[1])
        y_out = half_span - 0.005
        p_in = FRD_TO_FLU @ np.array(
            [spec.le_x(y_in) - 0.5 * spec.chord(y_in), sgn * y_in, spec.wing_z(y_in)]
        )
        p_out = FRD_TO_FLU @ np.array(
            [spec.le_x(y_out) - 0.5 * spec.chord(y_out), sgn * y_out, spec.wing_z(y_out)]
        )
        mid = 0.5 * (p_in + p_out)
        span_vec = p_out - p_in
        span_len = float(np.linalg.norm(span_vec))
        mean_chord = 0.5 * (spec.chord(y_in) + spec.chord(y_out))
        rpy, chord_proj = _align_x_and_chord_rpy(span_vec, np.array([1.0, 0.0, 0.0]))
        wing_coll_xml.append(
            f'    <collision name="{side}_wing_collision">\n'
            f'      <origin xyz="{_vec(mid)}" rpy="{_vec(rpy)}"/>\n'
            f'      <geometry>\n'
            f'        <box size="{_f(span_len, 4)} {_f(mean_chord * chord_proj, 4)} {_f(wing_thick, 4)}"/>\n'
            f'      </geometry>\n'
            f'    </collision>'
        )

    travel_deg = float(spec.elevons["travel_deg"])
    limit_rad = float(spec.elevon_limit_rad)
    elevon_links_xml = []
    elevon_joints_xml = []
    for side in ("left", "right"):
        origin_flu, axis_flu, em_mass, com_flu, inertia_flu, p0_frd, p1_frd = elevon_info[side]
        el_span = float(np.linalg.norm(p1_frd - p0_frd))
        ym = 0.5 * (float(spec.elevons["inboard_y_m"]) + float(spec.elevons["outboard_y_m"]))
        el_chord = float(spec.elevons["chord_fraction"]) * spec.chord(ym)
        el_rpy, el_chord_proj = _align_y_rpy(axis_flu)
        com_local = com_flu - origin_flu
        elevon_links_xml.append(
            f'  <link name="{side}_elevon">\n'
            f"{_inertial_xml(em_mass, com_local, inertia_flu, '    ')}\n"
            f'    <visual name="{side}_elevon_visual">\n'
            f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
            f'      <geometry>\n'
            f'        <mesh filename="meshes/{side}_elevon.obj"/>\n'
            f'      </geometry>\n'
            f'    </visual>\n'
            f'    <collision name="{side}_elevon_collision">\n'
            f'      <origin xyz="{_vec(com_local)}" rpy="{_vec(el_rpy)}"/>\n'
            f'      <geometry>\n'
            f'        <box size="{_f(el_chord * el_chord_proj, 4)} {_f(el_span, 4)} 0.008"/>\n'
            f'      </geometry>\n'
            f'    </collision>\n'
            f'  </link>'
        )
        elevon_joints_xml.append(
            f'  <!-- Positive angle moves the {side} trailing edge up (+Z in FLU). '
            f'Commanded travel: +/-{travel_deg:.0f} deg; mechanical limit: +/-{math.degrees(limit_rad):.0f} deg. -->\n'
            f'  <joint name="{side}_elevon_joint" type="revolute">\n'
            f'    <parent link="base_link"/>\n'
            f'    <child link="{side}_elevon"/>\n'
            f'    <origin xyz="{_vec(origin_flu)}" rpy="0 0 0"/>\n'
            f'    <axis xyz="{_vec(axis_flu)}"/>\n'
            f'    <limit lower="{_f(-limit_rad)}" upper="{_f(limit_rad)}" '
            f'effort="{_f(servo["force_limit_nm"], 4)}" velocity="{_f(servo["max_rate_rad_s"], 4)}"/>\n'
            f'    <dynamics damping="{_fmt_sci(servo["joint_damping_nms"])}" friction="0"/>\n'
            f'  </joint>'
        )

    prop_links_xml = []
    prop_joints_xml = []
    for body_name, pos_flu, spin in prop_info:
        spin_dir = "positive +X" if spin > 0 else "negative +X"
        prop_links_xml.append(
            f'  <link name="{body_name}">\n'
            f"{_inertial_xml(r_mass, np.zeros(3), prop_inertia, '    ')}\n"
            f'    <visual name="{body_name}_visual">\n'
            f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
            f'      <geometry>\n'
            f'        <mesh filename="meshes/{body_name}.obj"/>\n'
            f'      </geometry>\n'
            f'    </visual>\n'
            f'    <collision name="{body_name}_collision">\n'
            f'      <origin xyz="0 0 0" rpy="0 {_f(math.pi / 2.0)} 0"/>\n'
            f'      <geometry>\n'
            f'        <cylinder radius="{_f(0.5 * prop_d_m, 5)}" length="0.01"/>\n'
            f'      </geometry>\n'
            f'    </collision>\n'
            f'  </link>'
        )
        prop_joints_xml.append(
            f'  <!-- Pusher rotor spin: {spin:+d} ({spin_dir} rotation) -->\n'
            f'  <joint name="{body_name}_joint" type="continuous">\n'
            f'    <parent link="base_link"/>\n'
            f'    <child link="{body_name}"/>\n'
            f'    <origin xyz="{_vec(pos_flu)}" rpy="0 0 0"/>\n'
            f'    <axis xyz="1 0 0"/>\n'
            f'    <dynamics damping="{_fmt_sci(prop_damping)}" friction="0"/>\n'
            f'  </joint>'
        )

    cam_flu = FRD_TO_FLU @ np.array([lx1, ly, lz], dtype=float)
    urdf = f"""<?xml version="1.0"?>
<robot name="{model_name}">
  <!--
    {title}.
    Frame: ROS REP-103 body FLU (+X forward, +Y left, +Z up), metres.
    Converted from the FRD airframe spec and visual bundle via diag(1, -1, -1)
    so composite CG sits at the base_link origin (0, 0, 0):
      total mass: {_f(total_mass, 4)} kg
      inertia diag (kg*m^2): [{_vec(total_inertia, 7)}]
    Source: {spec_note} and assets/meshes/{bundle.name}/.
    Mass, inertia, aerodynamic, and propulsion values are design estimates —
    not measured. Stand-in nose lens, motor stators/bells, and propellers are
    synthesized because bought hardware is excluded from the CAD export.
{extra_note}
    License: MIT (see repository root LICENSE). Credit to AerialKit appreciated.
  -->

  <link name="base_link">
{_inertial_xml(root.mass_kg, root.com_m, root.inertia_kg_m2, '    ')}
    <visual name="base_link_visual">
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="meshes/base_link.obj"/>
      </geometry>
    </visual>
    <collision name="center_body_collision">
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="{_vec(2.0 * center_half, 4)}"/>
      </geometry>
    </collision>
{chr(10).join(wing_coll_xml)}
  </link>

{chr(10).join(elevon_links_xml)}

{chr(10).join(prop_links_xml)}

  <!-- Onboard nose FPV camera frame (+X optical axis) -->
  <link name="camera_link"/>

{chr(10).join(elevon_joints_xml)}

{chr(10).join(prop_joints_xml)}

  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="{_vec(cam_flu)}" rpy="0 0 0"/>
  </joint>
</robot>
"""
    out[f"{model_name}.urdf"] = urdf.encode("utf-8")
    return out


def generate_all() -> dict[Path, dict[str, bytes]]:
    return {
        URDF_ROOT / "multirotor" / "ak_q5_mk1": _build_ak_q5_mk1(),
        URDF_ROOT / "fixed_wing" / "ak_w2_mk1": _build_wing_bundle("twin"),
        URDF_ROOT / "fixed_wing" / "ak_w1_mk1": _build_wing_bundle("single"),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify checked-in files match freshly generated output without modifying disk.",
    )
    args = parser.parse_args()

    bundles = generate_all()
    if args.check:
        drift = []
        for out_dir, files in bundles.items():
            for rel, data in sorted(files.items()):
                path = out_dir / rel
                if not path.is_file():
                    drift.append(f"missing: {path.relative_to(REPO)}")
                elif path.read_bytes() != data:
                    drift.append(f"changed: {path.relative_to(REPO)}")
            if out_dir.is_dir():
                expected = {Path(rel) for rel in files}
                for existing in sorted(out_dir.rglob("*")):
                    if existing.is_file() and existing.relative_to(out_dir) not in expected:
                        drift.append(f"extra:   {existing.relative_to(REPO)}")
        if drift:
            print("URDF asset drift detected:")
            for line in drift:
                print("  " + line)
            return 1
        print("URDF assets match generator output.")
        return 0

    total_bytes = 0
    for out_dir, files in bundles.items():
        if out_dir.exists():
            shutil.rmtree(out_dir)
        model_bytes = 0
        for rel, data in sorted(files.items()):
            path = out_dir / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            model_bytes += len(data)
        total_bytes += model_bytes
        print(f"{out_dir.relative_to(REPO)}: {len(files)} files, {model_bytes / 1e6:.2f} MB")
    print(f"Total: {total_bytes / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
