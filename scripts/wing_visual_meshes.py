#!/usr/bin/env python3
"""Make the simulator's visual meshes of the two small wings from their CAD files.

Only needed when a wing's design changes; the meshes are committed under
``assets/meshes/``. The CAD files are not in this repository:

    python3 scripts/wing_visual_meshes.py --wings <folder> --work <scratch>

It needs ``solidcraft-cli`` and ``pip install fast-simplification pillow``.
The CAD files are copied into ``--work`` first and only the copies are opened.

What goes into a mesh is the outside of a part and nothing else: each body is
simplified, then every triangle that cannot be seen from outside the assembled
aircraft is dropped, so bosses, pockets, screw holes and internal structure are
not published. Bought parts (camera, motor, propeller, servo) are not taken
from the CAD at all; the demos draw their own stand-ins.

Output frame: metres, body FRD (x forward, y right, z down), origin at the
reference CG used by the airframe spec. Elevon meshes are in the same frame;
the model places them on their hinge.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "assets" / "meshes"

# CAD frame of both designs: X aft, Y right, Z up, millimetres.
CAD_TO_FRD = np.diag([-1.0, 1.0, -1.0])
CREASE_DEG = 38.0


#: Reference CG, CAD (x, z) in mm. Twin: the design's stated balance point,
#: 52 mm behind the root leading edge and 145 mm behind the camera's front.
#: Single: an estimate, about 8 % of the mean chord ahead of the quarter-chord
#: neutral point of its outline; the real balance point is not known.
TWIN_CG_X, TWIN_CG_Z = 145.0, 6.0
SINGLE_CG_X, SINGLE_CG_Z = 60.0, 4.0


# ---------------------------------------------------------------- CAD export
def cad_bodies(sc: Path, out: Path, names: list[str]) -> dict[str, np.ndarray]:
    """{body name: triangles (n, 3, 3)} for the named bodies of one .sc file."""
    out.mkdir(parents=True, exist_ok=True)
    cmds, files = [], {}
    for i, name in enumerate(names):
        path = (out / f"{i:03d}.stl").resolve()
        files[name] = path
        cmds.append({"command": "file.export", "params": {"path": str(path), "bodies": [name]}})
    script = out / "export.json"
    script.write_text(json.dumps({"commands": cmds}))
    run = subprocess.run(["solidcraft-cli", "run", str(script), "--in", str(sc), "--quiet"],
                         capture_output=True, text=True)
    if run.returncode:
        sys.exit(f"{sc.name}: export failed\n{run.stderr[-1500:]}")
    return {name: read_stl(path) for name, path in files.items()}


def read_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    count = struct.unpack("<I", raw[80:84])[0]
    record = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(raw, dtype=record, count=count, offset=84)["v"].astype(float)


# ---------------------------------------------------------------- simplify
def weld(tri: np.ndarray, tol_mm: float = 0.005):
    pts = tri.reshape(-1, 3)
    _, first, inverse = np.unique(np.round(pts / tol_mm).astype(np.int64), axis=0,
                                  return_index=True, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    keep = ((faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2])
            & (faces[:, 0] != faces[:, 2]))
    return pts[first], faces[keep]


def simplify(verts, faces, target: int):
    import fast_simplification

    if len(faces) <= target:
        return verts, faces
    v, f = fast_simplification.simplify(
        verts.astype(np.float32), faces.astype(np.int32),
        target_reduction=1.0 - target / len(faces), agg=3)
    return np.asarray(v, float), np.asarray(f, np.int64)


# ---------------------------------------------------------------- visibility
def _view_directions(n: int = 90) -> np.ndarray:
    k = np.arange(n) + 0.5
    z = 1.0 - 2.0 * k / n
    r = np.sqrt(1.0 - z * z)
    phi = k * math.pi * (3.0 - math.sqrt(5.0))
    axes = np.vstack([np.eye(3), -np.eye(3)])
    return np.vstack([axes, np.stack([r * np.cos(phi), r * np.sin(phi), z], axis=1)])


def _visible(tri: np.ndarray, direction: np.ndarray, size: int) -> np.ndarray:
    """Ids of the triangles seen first by parallel rays along ``direction``."""
    d = direction / np.linalg.norm(direction)
    a = np.cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0.0, 0.0])
    a /= np.linalg.norm(a)
    b = np.cross(d, a)
    uv = np.stack([tri @ a, tri @ b], axis=2)
    depth = tri @ d
    lo = uv.reshape(-1, 2).min(0)
    scale = (size - 2) / max((uv.reshape(-1, 2).max(0) - lo).max(), 1e-9)
    p = (uv - lo) * scale + 0.5

    zbuf = np.full(size * size, np.inf)
    idbuf = np.full(size * size, -1, dtype=np.int64)
    pmin = np.ceil(p.min(1) - 0.5).astype(np.int64)
    pmax = np.floor(p.max(1) - 0.5).astype(np.int64)
    n = np.maximum(pmax - pmin + 1, 0)
    count = n[:, 0] * n[:, 1]
    ids = np.flatnonzero(count > 0)
    start = 0
    total = np.cumsum(count[ids])
    while start < len(ids):
        base = total[start - 1] if start else 0
        end = max(start + 1, int(np.searchsorted(total, base + 3_000_000)))
        chunk = ids[start:end]
        start = end
        c = count[chunk]
        t = np.repeat(chunk, c)
        k = np.arange(c.sum()) - np.repeat(np.cumsum(c) - c, c)
        ix = pmin[t, 0] + k % n[t, 0]
        iy = pmin[t, 1] + k // n[t, 0]
        q0, q1, q2 = p[t, 0], p[t, 1], p[t, 2]
        det = ((q1[:, 0] - q0[:, 0]) * (q2[:, 1] - q0[:, 1])
               - (q2[:, 0] - q0[:, 0]) * (q1[:, 1] - q0[:, 1]))
        ok = np.abs(det) > 1e-12
        det = np.where(ok, det, 1.0)
        x, y = ix + 0.5 - q0[:, 0], iy + 0.5 - q0[:, 1]
        u = (x * (q2[:, 1] - q0[:, 1]) - (q2[:, 0] - q0[:, 0]) * y) / det
        v = ((q1[:, 0] - q0[:, 0]) * y - x * (q1[:, 1] - q0[:, 1])) / det
        ok &= (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1.0 + 1e-6)
        t, u, v, pix = t[ok], u[ok], v[ok], (iy * size + ix)[ok]
        z = depth[t, 0] + u * (depth[t, 1] - depth[t, 0]) + v * (depth[t, 2] - depth[t, 0])
        order = np.lexsort((z, pix))
        pix, z, t = pix[order], z[order], t[order]
        first = np.r_[True, pix[1:] != pix[:-1]]
        pix, z, t = pix[first], z[first], t[first]
        nearer = z < zbuf[pix]
        zbuf[pix[nearer]] = z[nearer]
        idbuf[pix[nearer]] = t[nearer]
    return np.unique(idbuf[idbuf >= 0])


def outer_faces(parts: dict[str, tuple[np.ndarray, np.ndarray]], size: int = 1100):
    """Drop every face of the assembled parts that no outside view reaches."""
    tris = [v[f] for v, f in parts.values()]
    tri = np.concatenate(tris)
    seen = np.zeros(len(tri), bool)
    for direction in _view_directions():
        seen[_visible(tri, direction, size)] = True
    out, start = {}, 0
    for (name, (v, f)), t in zip(parts.items(), tris):
        keep = f[seen[start:start + len(t)]]
        start += len(t)
        if len(keep):
            used, inverse = np.unique(keep, return_inverse=True)
            out[name] = (v[used], inverse.reshape(-1, 3))
    return out


# ---------------------------------------------------------------- write
def crease_normals(verts, faces):
    """Split vertices where faces meet at a sharp edge; return (v, n, f)."""
    raw = np.cross(verts[faces[:, 1]] - verts[faces[:, 0]], verts[faces[:, 2]] - verts[faces[:, 0]])
    unit = raw / np.maximum(np.linalg.norm(raw, axis=1, keepdims=True), 1e-18)
    limit = math.cos(math.radians(CREASE_DEG))
    around: list[list[tuple[int, int]]] = [[] for _ in range(len(verts))]
    for fi, face in enumerate(faces):
        for corner, vi in enumerate(face):
            around[vi].append((fi, corner))
    out_v, out_n, out_f = [], [], faces.copy()
    for vi, uses in enumerate(around):
        uses.sort(key=lambda u: -float(raw[u[0]] @ raw[u[0]]))
        groups: list[list] = []                       # [seed normal, sum, uses]
        for fi, corner in uses:
            for g in groups:
                if unit[fi] @ g[0] >= limit:
                    g[1] = g[1] + raw[fi]
                    g[2].append((fi, corner))
                    break
            else:
                groups.append([unit[fi], raw[fi].copy(), [(fi, corner)]])
        for _, total, members in groups:
            index = len(out_v)
            out_v.append(verts[vi])
            out_n.append(total / max(np.linalg.norm(total), 1e-18))
            for fi, corner in members:
                out_f[fi, corner] = index
    return np.asarray(out_v), np.asarray(out_n), out_f


def write_msh(path: Path, v, n, f, uv=None) -> None:
    nuv = 0 if uv is None else len(uv)
    with open(path, "wb") as handle:
        handle.write(struct.pack("<4i", len(v), len(n), nuv, len(f)))
        handle.write(np.asarray(v, "<f4").tobytes())
        handle.write(np.asarray(n, "<f4").tobytes())
        if uv is not None:
            handle.write(np.asarray(uv, "<f4").tobytes())
        handle.write(np.asarray(f, "<i4").tobytes())


def plan_uv(v_mm_cad, box):
    """Top-down texture coordinates over the CAD (x, y) box."""
    x0, x1, y0, y1 = box
    return np.stack([(v_mm_cad[:, 0] - x0) / (x1 - x0), (v_mm_cad[:, 1] - y0) / (y1 - y0)], axis=1)


def rib_texture(path: Path, box, ribs: list[np.ndarray], base, line, px_per_mm: float = 5.0):
    """A top-down picture of the ribs as they show through the translucent skin."""
    from PIL import Image, ImageDraw, ImageFilter

    x0, x1, y0, y1 = box
    w, h = int((x1 - x0) * px_per_mm), int((y1 - y0) * px_per_mm)
    mask = Image.new("L", (w, h), 0)
    draw = ImageDraw.Draw(mask)
    for tri in ribs:
        pts = (tri[:, :, :2] - [x0, y0]) * px_per_mm
        for t in pts:
            draw.polygon([tuple(p) for p in t], fill=255)
    mask = mask.filter(ImageFilter.GaussianBlur(1.0))
    out = Image.composite(Image.new("RGB", (w, h), line), Image.new("RGB", (w, h), base), mask)
    out.resize((w // 2, h // 2), Image.LANCZOS).save(path, optimize=True)


# ---------------------------------------------------------------- the designs
def split_faces(verts, faces, predicate):
    """(matching, rest) by triangle centroid in CAD millimetres."""
    hit = predicate(verts[faces].mean(axis=1))
    out = []
    for keep in (faces[hit], faces[~hit]):
        used, inverse = np.unique(keep, return_inverse=True)
        out.append((verts[used], inverse.reshape(-1, 3)))
    return out


class Design:
    """Collects (part name, body, material) pieces and writes one mesh folder."""

    def __init__(self, name: str, cg_cad_mm):
        self.name = name
        self.cg = np.asarray(cg_cad_mm, float)
        self.parts: dict[str, tuple] = {}
        self.info: dict[str, dict] = {}

    def add(self, name, tri_mm, material, target, body="body", uv_box=None):
        v, f = simplify(*weld(tri_mm), target)
        self.parts[name] = (v, f)
        self.info[name] = {"material": material, "body": body, "uv_box": uv_box}

    def add_split(self, name, tri_mm, target, first, rest, predicate):
        v, f = simplify(*weld(tri_mm), target)
        for suffix, piece, info in zip(("a", "b"), split_faces(v, f, predicate), (first, rest)):
            if len(piece[1]):
                self.parts[f"{name}_{suffix}"] = piece
                self.info[f"{name}_{suffix}"] = {"material": info[0], "body": info[1],
                                                 "uv_box": info[2] if len(info) > 2 else None}

    def write(self, materials: dict, textures: dict | None = None):
        folder = OUT / self.name
        shutil.rmtree(folder, ignore_errors=True)
        folder.mkdir(parents=True)
        listing = []
        for name, (v, f) in outer_faces(self.parts).items():
            info = self.info[name]
            body_v = (v - self.cg) @ CAD_TO_FRD.T / 1000.0      # a proper rotation
            vn, nn, fn = crease_normals(body_v, f)
            uv = None
            if info["uv_box"] is not None:
                cad = vn @ CAD_TO_FRD * 1000.0 + self.cg
                uv = plan_uv(cad, info["uv_box"])
            write_msh(folder / f"{name}.msh", vn, nn, fn, uv)
            listing.append({"name": name, "body": info["body"], "material": info["material"],
                            "faces": int(len(fn))})
        for key, (box, ribs, base, line) in (textures or {}).items():
            rib_texture(folder / f"{key}.png", box, ribs, base, line)
        manifest = {"parts": listing, "materials": materials,
                    "textures": sorted(textures or {})}
        (folder / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
        faces = sum(p["faces"] for p in listing)
        size = sum(p.stat().st_size for p in folder.iterdir())
        print(f"{self.name}: {len(listing)} meshes, {faces} triangles, {size / 1e6:.2f} MB")
        allv = np.concatenate([(v - self.cg) for v, _ in self.parts.values()])
        print(f"  bounds about CG, CAD mm: {allv.min(0).round(1)} .. {allv.max(0).round(1)}")


def mat(rgb, specular=0.35, shininess=0.4, texture=None):
    entry = {"rgba": [*rgb, 1.0], "specular": specular, "shininess": shininess}
    if texture:
        entry["texture"] = texture
    return entry


def twin(wings: Path, work: Path, cg_x: float, cg_z: float):
    cad = work / "twin_cad"
    shutil.copytree(wings / "twin_wing_v4" / "cad", cad, dirs_exist_ok=True)
    names = ["tray", "canopy", "plate", "tail_unit", "nose_guard", "arm_plug",
             "nacelle_lid_R", "nacelle_lid_L", "skin_R", "skin_L", "skel_R", "skel_L",
             "elevon_R", "elevon_L", "winglet_R", "winglet_L"]
    b = cad_bodies(cad / "twin_wing_v4.sc", work / "twin_stl", names)
    d = Design("twin_1104", [cg_x, 0.0, cg_z])

    d.add("tray", b["tray"], "shell_dark", 5000)
    d.add("canopy", b["canopy"], "shell_light", 4000)
    d.add("plate", b["plate"], "shell_dark", 1500)
    d.add("tail_unit", b["tail_unit"], "shell_dark", 3000)
    d.add("nose_guard", b["nose_guard"], "accent", 1500)
    d.add("arm_plug", b["arm_plug"], "arm_red", 400)
    textures = {}
    for side in ("R", "L"):
        s = "right" if side == "R" else "left"
        d.add(f"{s}_nacelle_lid", b[f"nacelle_lid_{side}"], "shell_light", 1200)
        d.add(f"{s}_winglet", b[f"winglet_{side}"], "winglet", 1500)
        skin, elevon = b[f"skin_{side}"], b[f"elevon_{side}"]
        lo, hi = skin.reshape(-1, 3).min(0), skin.reshape(-1, 3).max(0)
        box = [float(lo[0]) - 1, float(hi[0]) + 1, float(lo[1]) - 1, float(hi[1]) + 1]
        textures[f"{s}_wing_ribs"] = (box, [b[f"skel_{side}"]], (150, 158, 170), (64, 70, 82))
        textures[f"{s}_elevon_ribs"] = (box, [elevon], (236, 150, 120), (206, 88, 52))
        hinge = hinge_line(elevon)
        d.add_split(f"{s}_skin", skin, 9000,
                    (f"{s}_elevon", f"{s}_elevon", box), (f"{s}_wing", "body", box),
                    lambda c, h=hinge: c[:, 0] > h[0] + h[1] * np.abs(c[:, 1]))
        print(f"  twin {s} hinge in CAD mm: x = {hinge[0]:.2f} + {hinge[1]:.4f}|y|")
    materials = {
        "shell_light": mat((0.86, 0.87, 0.89)), "shell_dark": mat((0.07, 0.085, 0.12)),
        "accent": mat((0.93, 0.33, 0.09)), "arm_red": mat((0.75, 0.05, 0.05)),
        "winglet": mat((0.075, 0.085, 0.11)),
    }
    for side in ("left", "right"):
        materials[f"{side}_wing"] = mat((1, 1, 1), 0.55, 0.6, f"{side}_wing_ribs")
        materials[f"{side}_elevon"] = mat((1, 1, 1), 0.4, 0.5, f"{side}_elevon_ribs")
    d.write(materials, textures)


def hinge_line(elevon_tri: np.ndarray):
    """(x0, slope): the elevon's leading edge, x = x0 + slope*|y|, in CAD mm."""
    pts = elevon_tri.reshape(-1, 3)
    y = np.abs(pts[:, 1])
    stations = np.linspace(y.min() + 3.0, y.max() - 3.0, 12)
    front = []
    for s in stations:
        near = np.abs(y - s) < 3.0
        front.append(pts[near, 0].min() if near.any() else np.nan)
    front = np.asarray(front)
    ok = np.isfinite(front)
    slope, x0 = np.polyfit(stations[ok], front[ok], 1)
    return float(x0), float(slope)


def single(wings: Path, work: Path, cg_x: float, cg_z: float):
    cad = work / "single_cad"
    shutil.copytree(wings / "single_wing_original_fpv" / "cad", cad, dirs_exist_ok=True)
    names = ["camera_nose", "brow", "Open frame", "Battery deck", "Motor mount",
             "Battery hatch", "Rear cover", "strap"]
    for side in ("R", "L"):
        names += [f"Wing with winglet {side}", f"Inner wing skin {side}",
                  f"Outer wing skin {side}", f"Elevon {side}"]
    b = cad_bodies(cad / "plane_with_cover.sc", work / "single_stl", names)
    d = Design("single_2205", [cg_x, 0.0, cg_z])

    d.add("nose", b["camera_nose"], "shell_dark", 5000)
    d.add("brow", b["brow"], "accent", 1200)
    d.add("frame", b["Open frame"], "shell_dark", 7000)
    d.add("deck", b["Battery deck"], "shell_dark", 1500)
    d.add("motor_mount", b["Motor mount"], "accent", 1200)
    d.add("battery_hatch", b["Battery hatch"], "shell_light", 5000)
    d.add("rear_cover", b["Rear cover"], "shell_light", 4000)
    d.add("strap", b["strap"], "strap", 800)
    for side in ("R", "L"):
        s = "right" if side == "R" else "left"
        d.add_split(f"{s}_wing", b[f"Wing with winglet {side}"], 9000,
                    ("winglet", "body"), ("wing", "body"),
                    lambda c: np.abs(c[:, 1]) > 199.0)
        d.add(f"{s}_inner_skin", b[f"Inner wing skin {side}"], "wing", 3000)
        d.add(f"{s}_outer_skin", b[f"Outer wing skin {side}"], "wing", 2500)
        d.add(f"{s}_elevon", b[f"Elevon {side}"], "accent", 1500, body=f"{s}_elevon")
        hinge = hinge_line(b[f"Elevon {side}"])
        print(f"  single {s} hinge in CAD mm: x = {hinge[0]:.2f} + {hinge[1]:.4f}|y|")
    materials = {
        "shell_light": mat((0.84, 0.86, 0.89)), "shell_dark": mat((0.06, 0.075, 0.11)),
        "accent": mat((0.93, 0.32, 0.08)), "strap": mat((0.03, 0.03, 0.035), 0.1, 0.1),
        "wing": mat((0.66, 0.69, 0.74), 0.4, 0.5), "winglet": mat((0.075, 0.085, 0.12)),
    }
    d.write(materials)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--wings", type=Path, required=True, help="the wing design folder")
    parser.add_argument("--work", type=Path, required=True, help="scratch folder for copies")
    parser.add_argument("--only", choices=("twin", "single"))
    parser.add_argument("--twin-cg", type=float, nargs=2, default=(TWIN_CG_X, TWIN_CG_Z),
                        metavar=("X", "Z"), help="CAD mm")
    parser.add_argument("--single-cg", type=float, nargs=2, default=(SINGLE_CG_X, SINGLE_CG_Z),
                        metavar=("X", "Z"), help="CAD mm")
    args = parser.parse_args()
    args.work.mkdir(parents=True, exist_ok=True)
    if args.only != "single":
        twin(args.wings, args.work, *args.twin_cg)
    if args.only != "twin":
        single(args.wings, args.work, *args.single_cg)


if __name__ == "__main__":
    main()
