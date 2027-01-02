"""Visual model loader for the 5-inch FPV quadrotor showcase.

Supports two visual backends behind one interface:

1. **Bundled or external CAD mesh export** (``manifest.json`` + ``.msh`` + ``.png``,
   resolved in order from an explicit override / ``$QUAD_MESH_BUNDLE``, the
   canonical in-repo bundle ``assets/meshes/dc5/``, or
   ``/media/data/CAD/SC_Projects/Multirotors/ak_q5_mk1/sim_export/``).
2. **Sculpted 5" FPV quadrotor procedural visual** (chamfered plates, tapered
   arms, CNC camera cage, copper-coil brushless motors, rounded 6S LiPo with
   dual straps & XT60, rear V-antenna pod, and swept 3-blade twisted props) so
   offline and pre-CAD renders already look sharp and realistic.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec
from aerial_kit.airframes.multirotor_specs.geometry import (
    _axis_angle,
    _rounded_rect,
    cylinder_between,
    loft,
    oriented_box,
    plate,
    prop_blades,
    revolve,
    z_cylinder,
)
from aerial_kit.airframes.twin_wing.geometry import Mesh

REPO = Path(__file__).resolve().parents[2]

QUAD_REPO_BUNDLE = REPO / "assets" / "meshes" / "dc5"
QUAD_CAD_BUNDLE = Path("/media/data/CAD/SC_Projects/Multirotors/ak_q5_mk1/sim_export")


def resolve_cad_bundle(override: Path | str | None = None) -> Path | None:
    """Return the active ``dc5`` CAD mesh export folder if ready, else ``None``.

    Precedence:
    1. Explicit ``override`` argument
    2. ``$QUAD_MESH_BUNDLE`` environment variable
    3. Canonical in-repo bundle ``assets/meshes/dc5/`` (``QUAD_REPO_BUNDLE``)
    4. Workstation CAD export ``/media/data/CAD/SC_Projects/Multirotors/ak_q5_mk1/sim_export`` (``QUAD_CAD_BUNDLE``)
    """
    candidates = []
    if override is not None:
        candidates.append(Path(override))
    env = os.environ.get("QUAD_MESH_BUNDLE")
    if env:
        candidates.append(Path(env))
    candidates.extend([QUAD_REPO_BUNDLE, QUAD_CAD_BUNDLE])
    for folder in candidates:
        if (folder / "manifest.json").is_file():
            return folder.resolve()
    return None


def _f(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in np.asarray(values, float).ravel())


def _inline_mesh(name: str, mesh: Mesh) -> str:
    tri = mesh.vertices[mesh.faces].reshape(-1)
    faces = " ".join(str(i) for i in range(len(mesh.faces) * 3))
    return f'<mesh name="{name}" vertex="{_f(tri)}" face="{faces}" inertia="shell"/>'


def _load_from_manifest(folder: Path, airframe: str = "fpv_quad_5in") -> tuple[list[str], str, str]:
    """Build ``(assets_xml, body_xml, source_label)`` from an ``ak_q5_mk1/sim_export`` bundle."""
    spec = load_multirotor_spec(airframe)
    manifest = json.loads((folder / "manifest.json").read_text())

    assets: list[str] = []
    for tex in manifest.get("textures", []):
        assets.append(f'<texture name="q_{tex}" type="2d" file="{folder / (tex + ".png")}"/>')

    materials = manifest.get("materials", {})
    for name, m in materials.items():
        tex_attr = f' texture="q_{m["texture"]}"' if "texture" in m else ""
        rough = f' roughness="{float(m["roughness"]):.3f}"' if "roughness" in m else ""
        metal = f' metallic="{float(m["metallic"]):.3f}"' if "metallic" in m else ""
        assets.append(
            f'<material name="q_{name}" rgba="{_f(m["rgba"])}" '
            f'specular="{float(m.get("specular", 0.35)):.3f}" '
            f'shininess="{float(m.get("shininess", 0.4)):.3f}"{rough}{metal}{tex_attr}/>'
        )
    if "rotor_disc" not in materials:
        assets.append('<material name="q_rotor_disc" rgba="0.82 0.88 0.96 0.14" specular="0.05" roughness="0.4"/>')

    # Optional rotor hub overrides from CAD manifest; defaults to spec rotor hubs.
    cad_hubs = {r["name"]: np.asarray(r["position_m"], float) for r in manifest.get("rotors", [])
                if "name" in r and "position_m" in r}
    rotor_hubs = {r.name: cad_hubs.get(r.name, r.position_m.copy()) for r in spec.rotors}
    in_vehicle_frame = manifest.get("mesh_frame", "vehicle_cg_flu_m") == "vehicle_cg_flu_m"

    geoms: dict[str, list[tuple[str, str]]] = {}
    for part in manifest["parts"]:
        mname = f'q_{part["name"]}'
        assets.append(f'<mesh name="{mname}" file="{folder / (part["name"] + ".msh")}" inertia="shell"/>')
        body_key = part["body"]
        geoms.setdefault(body_key, []).append((part["name"], part["material"]))

    prop_r = float(manifest.get("prop", {}).get("diameter_m", 2.0 * spec.prop_radius_m)) * 0.5
    children = []
    for rotor in spec.rotors:
        rbody = f"{rotor.name}_rotor"
        hub = rotor_hubs[rotor.name]
        part_entries = geoms.get(rbody, [])
        rgeoms: list[str] = []
        has_disc = False
        pos_attr = f' pos="{_f(-hub)}"' if in_vehicle_frame else ""
        for pname, pmat in part_entries:
            if "disc" in pname or pmat == "rotor_disc":
                has_disc = True
            rgeoms.append(
                f'<geom name="q_{pname}" type="mesh" mesh="q_{pname}" material="q_{pmat}"{pos_attr} '
                'contype="0" conaffinity="0" group="1"/>'
            )
        if not rgeoms:
            blades, tips = prop_blades(spec, rotor)
            assets.append(_inline_mesh(f"q_{rotor.name}_blades", blades))
            assets.append(_inline_mesh(f"q_{rotor.name}_tips", tips))
            assets.append(f'<material name="q_{rotor.name}_fprop" rgba="0.18 0.52 0.88 0.92" specular="0.6" shininess="0.6"/>')
            rgeoms.append(f'<geom type="mesh" mesh="q_{rotor.name}_blades" material="q_{rotor.name}_fprop" contype="0" conaffinity="0" group="1"/>')
            rgeoms.append(f'<geom type="mesh" mesh="q_{rotor.name}_tips" material="q_{rotor.name}_fprop" contype="0" conaffinity="0" group="1"/>')
        if not has_disc:
            rgeoms.append(
                f'<geom type="cylinder" pos="0 0 0.001" size="{prop_r:.4f} 0.00045" '
                'material="q_rotor_disc" contype="0" conaffinity="0" group="1"/>'
            )
        inside = "\n      ".join(rgeoms)
        children.append(
            f'    <body name="{rbody}" pos="{_f(hub)}">\n'
            f'      <joint name="{rotor.name}_rotor_joint" type="hinge" axis="0 0 1"/>\n'
            f'      <inertial pos="0 0 0" mass="0.012" diaginertia="1e-6 1e-6 2e-6"/>\n'
            f'      {inside}\n'
            f'    </body>'
        )

    fixed = "\n    ".join(
        f'<geom name="q_{pname}" type="mesh" mesh="q_{pname}" material="q_{pmat}" '
        'contype="0" conaffinity="0" group="1"/>'
        for pname, pmat in geoms.get("body", [])
    )
    mp = manifest.get("mass_properties", {})
    body_mass = float(mp.get("total_mass_kg", spec.total_mass_kg))
    body_inertia = mp.get("inertia_kg_m2", spec.inertia_diag)
    body_xml = (
        '  <body name="body">\n'
        '    <freejoint name="root"/>\n'
        f'    <inertial pos="0 0 0" mass="{body_mass:.6g}" diaginertia="{_f(body_inertia)}"/>\n'
        f'    {fixed}\n'
        + "\n".join(children)
        + "\n  </body>"
    )
    return assets, body_xml, f"cad:{folder}"


def _tapered_arm(p0, p1, w_root: float, w_tip: float, z: float, thick: float) -> Mesh:
    """Sculpted carbon arm tapering from center sandwich out to the motor pad."""
    p0 = np.asarray(p0[:2], float)
    p1 = np.asarray(p1[:2], float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    u = d / max(L, 1e-9)
    n = np.array([-u[1], u[0]])
    rings = []
    for dz, bevel in ((-0.5 * thick, 0.92), (-0.32 * thick, 1.0), (0.32 * thick, 1.0), (0.5 * thick, 0.92)):
         wr = 0.5 * w_root * bevel
         wt = 0.5 * w_tip * bevel
         poly = np.array([
             [*(p0 + wr * n), z + dz],
             [*(p0 - wr * n), z + dz],
             [*(p1 - wt * n), z + dz],
             [*(p1 + wt * n), z + dz],
         ])
         rings.append(poly)
    return loft(rings, "fan", "fan")


def _rounded_battery(center, size) -> Mesh:
    """Rounded 6S LiPo pack mesh (chamfered cross-section along body X)."""
    cx, cy, cz = center
    lx, ly, lz = size
    rings = []
    for s, shrink in ((-0.5, 0.88), (-0.45, 1.0), (0.45, 1.0), (0.5, 0.88)):
        ring_2d = _rounded_rect(cy, cz, 0.5 * ly * shrink, 0.5 * lz * shrink, 0.0045, cx + s * lx, n_corner=5)
        # Swap (y, z, x) -> (x, y, z)
        rings.append(np.column_stack([ring_2d[:, 2], ring_2d[:, 0], ring_2d[:, 1]]))
    return loft(rings, "fan", "fan")


def _build_sculpted_quad(airframe: str = "fpv_quad_5in") -> tuple[list[str], str, str]:
    """High-detail sculpted 5-inch FPV quadrotor when ``ak_q5_mk1/sim_export`` is not yet present."""
    spec = load_multirotor_spec(airframe)
    rz = float(np.mean([r.position_m[2] for r in spec.rotors]))
    motor_h = float(spec.geometry["motor"]["height_m"])
    r_st = float(spec.geometry["motor"]["stator_radius_m"])
    arm_t = 0.0055
    arm_z = rz - motor_h - 0.004 - 0.5 * arm_t
    top_z = arm_z + 0.025

    assets = [
        '<texture name="q_carbon_weave" type="2d" builtin="checker" rgb1="0.095 0.100 0.112" '
        'rgb2="0.135 0.142 0.158" width="128" height="128"/>',
        '<material name="q_carbon" texture="q_carbon_weave" texrepeat="28 28" '
        'specular="0.38" shininess="0.45" roughness="0.42" metallic="0.15"/>',
        '<material name="q_cnc_accent" rgba="0.94 0.34 0.08 1" specular="0.75" shininess="0.72" roughness="0.28" metallic="0.65"/>',
        '<material name="q_titanium" rgba="0.66 0.69 0.74 1" specular="0.85" shininess="0.80" roughness="0.24" metallic="0.85"/>',
        '<material name="q_tpu" rgba="0.13 0.14 0.16 1" specular="0.15" shininess="0.20" roughness="0.78"/>',
        '<material name="q_copper" rgba="0.78 0.42 0.16 1" specular="0.80" shininess="0.75" roughness="0.28" metallic="0.88"/>',
        '<material name="q_bell" rgba="0.14 0.16 0.20 1" specular="0.82" shininess="0.78" roughness="0.25" metallic="0.80"/>',
        '<material name="q_stack" rgba="0.10 0.28 0.52 1" specular="0.45" shininess="0.50" roughness="0.45"/>',
        '<material name="q_lipo" rgba="0.14 0.18 0.25 1" specular="0.35" shininess="0.40" roughness="0.48"/>',
        '<material name="q_lipo_label" rgba="0.22 0.56 0.94 1" specular="0.45" shininess="0.50" roughness="0.40"/>',
        '<material name="q_strap" rgba="0.08 0.08 0.09 1" specular="0.08" shininess="0.10" roughness="0.90"/>',
        '<material name="q_xt60" rgba="0.96 0.74 0.08 1" specular="0.45" shininess="0.45" roughness="0.45"/>',
        '<material name="q_lens" rgba="0.02 0.04 0.09 1" specular="1.0" shininess="1.0" roughness="0.06"/>',
        '<material name="q_prop_front" rgba="0.98 0.42 0.08 0.92" specular="0.65" shininess="0.65" roughness="0.30"/>',
        '<material name="q_prop_rear" rgba="0.16 0.58 0.94 0.88" specular="0.65" shininess="0.65" roughness="0.30"/>',
        '<material name="q_prop_tip" rgba="0.98 0.98 0.98 0.95" specular="0.6" shininess="0.6"/>',
        '<material name="q_rotor_disc" rgba="0.82 0.89 0.98 0.15" specular="0.05" roughness="0.4"/>',
    ]

    body_parts: list[tuple[str, str, Mesh]] = [
        ("bottom_deck", "q_carbon", plate(0.002, 0.0, arm_z - 0.0028, 0.156, 0.048, 0.0026, 0.014)),
        ("mid_deck", "q_carbon", plate(-0.004, 0.0, arm_z + 0.0028, 0.138, 0.044, 0.0022, 0.012)),
        ("top_deck", "q_carbon", plate(0.003, 0.0, top_z, 0.134, 0.038, 0.0026, 0.011)),
        # ESC + Flight Controller + Rear O4 VTX stack inside the standoff bay
        ("esc_board", "q_stack", plate(0.002, 0.0, arm_z + 0.009, 0.038, 0.038, 0.0035, 0.004)),
        ("fc_board", "q_cnc_accent", plate(0.002, 0.0, arm_z + 0.016, 0.034, 0.034, 0.0030, 0.004)),
        ("vtx_unit", "q_bell", plate(-0.044, 0.0, arm_z + 0.013, 0.034, 0.032, 0.011, 0.004)),
    ]

    # Tapered arms + petal motor pads + TPU bumper guards + copper stator coils
    for rotor in spec.rotors:
        hub = rotor.position_m
        root_anchor = np.array([0.022 * np.sign(hub[0]), 0.014 * np.sign(hub[1]), arm_z])
        body_parts.append((f"{rotor.name}_arm", "q_carbon",
                           _tapered_arm(root_anchor, hub, 0.020, 0.013, arm_z, arm_t)))
        body_parts.append((f"{rotor.name}_pad", "q_carbon",
                           z_cylinder([hub[0], hub[1], arm_z], 0.0148, arm_t, segments=20)))
        out_dir = hub[:2] / max(float(np.linalg.norm(hub[:2])), 1e-9)
        guard_c = np.array([*(hub[:2] + 0.0035 * out_dir), arm_z])
        body_parts.append((f"{rotor.name}_tpu_guard", "q_tpu",
                           z_cylinder(guard_c, 0.0165, arm_t + 0.0026, segments=18)))
        body_parts.append((f"{rotor.name}_stator_base", "q_titanium",
                           z_cylinder(hub - [0, 0, 0.004 + 0.82 * motor_h], r_st * 0.96, 0.24 * motor_h, segments=18)))
        body_parts.append((f"{rotor.name}_copper", "q_copper",
                           z_cylinder(hub - [0, 0, 0.004 + 0.54 * motor_h], r_st * 0.84, 0.36 * motor_h, segments=18)))

    # 6 stepped titanium standoffs
    for sx in (-0.052, 0.002, 0.054):
        for sy in (-0.0155, 0.0155):
            p = np.array([sx, sy, 0.0])
            body_parts.append((f"standoff_{sx:+.3f}_{sy:+.3f}", "q_titanium",
                               cylinder_between(p + [0, 0, arm_z + 0.003], p + [0, 0, top_z - 0.001], 0.0024, 10)))

    # Sculpted 6S 1300mAh LiPo pack + side label + dual woven Velcro straps + XT60 connector
    bpos = np.array([-0.004, 0.0, top_z + 0.0185])
    bsize = np.array([0.076, 0.036, 0.032])
    body_parts.append(("lipo_pack", "q_lipo", _rounded_battery(bpos, bsize)))
    body_parts.append(("lipo_label", "q_lipo_label",
                       plate(bpos[0], 0.0, bpos[2] + 0.5 * bsize[2] + 0.0004, 0.052, 0.024, 0.0008, 0.003)))
    for dx in (-0.018, 0.018):
        body_parts.append((f"strap_{dx:+.2f}", "q_strap",
                           _rounded_battery([bpos[0] + dx, 0.0, bpos[2] - 0.001],
                                            [0.011, bsize[1] + 0.0024, bsize[2] + 0.004])))
    body_parts.append(("xt60_plug", "q_xt60",
                       oriented_box([-0.050, 0.016, top_z + 0.008], [0.008, 0.0045, 0.0045], yaw=0.25)))

    # Beveled CNC anodized aluminum FPV camera cage + spec-uptilt camera barrel & glass lens
    cpos = np.array([0.068, 0.0, arm_z + 0.0145])
    tilt = math.radians(float(spec.data.get("camera", {}).get("uptilt_deg", 25.0)))
    for sy in (-1, 1):
        tag = "l" if sy > 0 else "r"
        body_parts.append((f"cam_plate_{tag}", "q_cnc_accent",
                           oriented_box(cpos + [-0.003, sy * 0.0135, 0.0], [0.014, 0.0016, 0.0125], pitch=-0.12)))
    body_parts.append(("cam_body", "q_tpu",
                       oriented_box(cpos, [0.010, 0.010, 0.010], pitch=-tilt)))
    cam_fwd = np.array([math.cos(tilt), 0.0, math.sin(tilt)])
    body_parts.append(("cam_barrel", "q_bell",
                       cylinder_between(cpos + 0.006 * cam_fwd, cpos + 0.0155 * cam_fwd, 0.0072, 18)))

    # Rear TPU tail pod + GPS puck + V-angled dual VTX antennas
    tail_base = np.array([-0.068, 0.0, arm_z + 0.012])
    body_parts.append(("tail_tpu_pod", "q_tpu",
                       oriented_box(tail_base, [0.013, 0.015, 0.010], pitch=0.22)))
    body_parts.append(("gps_puck", "q_cnc_accent",
                       oriented_box(tail_base + [0.002, 0.0, 0.011], [0.009, 0.009, 0.0032], pitch=0.25)))
    for sy in (-1, 1):
        tag = "l" if sy > 0 else "r"
        a0 = tail_base + [-0.008, sy * 0.007, 0.006]
        a1 = a0 + [-0.036, sy * 0.022, 0.048]
        a2 = a1 + [-0.008, sy * 0.005, 0.014]
        body_parts.append((f"ant_stalk_{tag}", "q_tpu", cylinder_between(a0, a1, 0.0022, 10)))
        body_parts.append((f"ant_can_{tag}", "q_bell", cylinder_between(a1, a2, 0.0046, 12)))

    body_geoms = []
    for pname, mat, mesh in body_parts:
        mname = f"q_{pname}"
        assets.append(_inline_mesh(mname, mesh))
        body_geoms.append(
            f'<geom name="{mname}" type="mesh" mesh="{mname}" material="{mat}" '
            'contype="0" conaffinity="0" group="1"/>'
        )
    lens_pos = cpos + 0.016 * cam_fwd
    body_geoms.append(
        f'<geom name="q_lens_glass" type="sphere" pos="{_f(lens_pos)}" size="0.0058" '
        'material="q_lens" contype="0" conaffinity="0" group="1"/>'
    )

    children = []
    for rotor in spec.rotors:
        rbody = f"{rotor.name}_rotor"
        hub = rotor.position_m
        is_front = hub[0] > 0.0
        pmat = "q_prop_front" if is_front else "q_prop_rear"
        bell = z_cylinder([0.0, 0.0, -0.004 - 0.25 * motor_h], r_st * 1.02, 0.52 * motor_h, segments=20)
        cap = z_cylinder([0.0, 0.0, -0.004 + 0.02 * motor_h], r_st * 0.92, 0.10 * motor_h, segments=20)
        nut = (revolve([(0.0, 0.26 * r_st), (-0.0055, 0.46 * r_st)], 14)
               .transformed(_axis_angle([0, 1, 0], -math.pi / 2), [0, 0, 0.0055]))
        blades, tips = prop_blades(spec, rotor)
        for sub_name, sub_mesh in (("bell", bell), ("cap", cap), ("nut", nut), ("blades", blades), ("tips", tips)):
            assets.append(_inline_mesh(f"q_{rotor.name}_{sub_name}", sub_mesh))
        children.append(
            f'    <body name="{rbody}" pos="{_f(hub)}">\n'
            f'      <joint name="{rotor.name}_rotor_joint" type="hinge" axis="0 0 1"/>\n'
            f'      <inertial pos="0 0 0" mass="0.012" diaginertia="1e-6 1e-6 2e-6"/>\n'
            f'      <geom type="mesh" mesh="q_{rotor.name}_bell" material="q_bell" contype="0" conaffinity="0" group="1"/>\n'
            f'      <geom type="mesh" mesh="q_{rotor.name}_cap" material="q_cnc_accent" contype="0" conaffinity="0" group="1"/>\n'
            f'      <geom type="mesh" mesh="q_{rotor.name}_nut" material="q_cnc_accent" contype="0" conaffinity="0" group="1"/>\n'
            f'      <geom type="mesh" mesh="q_{rotor.name}_blades" material="{pmat}" contype="0" conaffinity="0" group="1"/>\n'
            f'      <geom type="mesh" mesh="q_{rotor.name}_tips" material="q_prop_tip" contype="0" conaffinity="0" group="1"/>\n'
            f'      <geom type="cylinder" pos="0 0 0.001" size="{spec.prop_radius_m:.4f} 0.00045" '
            'material="q_rotor_disc" contype="0" conaffinity="0" group="1"/>\n'
            f'    </body>'
        )

    fixed = "\n    ".join(body_geoms)
    body_xml = (
        '  <body name="body">\n'
        '    <freejoint name="root"/>\n'
        f'    <inertial pos="0 0 0" mass="{spec.total_mass_kg:.6g}" diaginertia="{_f(spec.inertia_diag)}"/>\n'
        f'    {fixed}\n'
        + "\n".join(children)
        + "\n  </body>"
    )
    return assets, body_xml, "sculpted_fpv_quad_5in"


def load_quad_visual(airframe: str = "fpv_quad_5in",
                     bundle_override: Path | str | None = None) -> tuple[list[str], str, str]:
    """Return ``(assets_xml, body_xml, source_label)`` for the 5-inch quadrotor."""
    bundle = resolve_cad_bundle(bundle_override)
    if bundle is not None:
        return _load_from_manifest(bundle, airframe=airframe)
    return _build_sculpted_quad(airframe=airframe)
