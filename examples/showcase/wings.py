"""The two small wings: simulated flight, and the model they are drawn with.

Flight uses the existing pieces unchanged: the airframe specs
``twin_1104.yaml`` / ``single_2205.yaml``, the MuJoCo fixed-wing backends, the
L1/TECS controller and the airframe's control allocation. The drawing model
takes its meshes from ``assets/meshes`` (made from the CAD by
``scripts/wing_visual_meshes.py``) and draws its own camera, motors and props.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.fixed_wing import TwinWingAirframe  # noqa: E402
from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.single_wing_airframe import SingleWingAirframe  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402
from aerial_kit.airframes.twin_wing.geometry import TwinWingGeometry  # noqa: E402
from aerial_kit.controllers.fixed_wing import FixedWingL1TECSController  # noqa: E402
from aerial_kit.controllers.single_wing import (  # noqa: E402
    SingleWingL1TECSController, single_wing_controller_config)
from aerial_kit.dynamics.fixed_wing import FixedWingDynamics, quat_to_rotmat  # noqa: E402
from aerial_kit.dynamics.rotations import rotmat_to_quat  # noqa: E402
from aerial_kit.types import ControlTarget, SimState, Waypoint  # noqa: E402
from sim_py.backends.mujoco_fixedwing_backend import MujocoFixedWingBackend  # noqa: E402
from sim_py.backends.mujoco_single_wing_backend import MujocoSingleWingBackend  # noqa: E402

TWIN_SPEC = REPO / "aerial_kit" / "airframes" / "twin_wing" / "twin_1104.yaml"
SINGLE_SPEC = REPO / "aerial_kit" / "airframes" / "single_wing" / "single_2205.yaml"
MESHES = REPO / "assets" / "meshes"
DT = 0.01


def slerp_quat(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Shortest-arc spherical linear interpolation between two w-first quaternions."""
    a = np.asarray(q0, dtype=float).reshape(4)
    b = np.asarray(q1, dtype=float).reshape(4)
    t = float(alpha)
    if not math.isfinite(t):
        raise ValueError(f"interpolation factor alpha must be finite, got {alpha}")
    na = float(np.linalg.norm(a))
    nb = float(np.linalg.norm(b))
    if not (math.isfinite(na) and math.isfinite(nb)) or na <= 1e-12 or nb <= 1e-12:
        raise ValueError("cannot SLERP a zero-norm or non-finite quaternion")
    a = a / na
    b = b / nb
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    if t == 0.0:
        return a
    if t == 1.0:
        return b
    if dot > 1.0 - 1e-8:
        out = (1.0 - t) * a + t * b
        return out / float(np.linalg.norm(out))
    theta = math.acos(float(np.clip(dot, -1.0, 1.0)))
    sin_theta = math.sin(theta)
    out = (math.sin((1.0 - t) * theta) / sin_theta) * a + (math.sin(t * theta) / sin_theta) * b
    return out / float(np.linalg.norm(out))


def _resolve_frame_indices(index: float, length: int,
                           loop: tuple[int, int] | None = None) -> tuple[int, int, float]:
    """Map a possibly fractional sample index onto ``(idx0, idx1, alpha)``."""
    f = float(index)
    if not math.isfinite(f):
        raise ValueError(f"sample index must be finite, got {index}")
    if length < 1:
        raise ValueError("cannot sample an empty flight")
    if loop is not None:
        i0, i1 = int(loop[0]), int(loop[1])
        if not (0 <= i0 < i1 <= length):
            raise ValueError(f"invalid loop bounds {loop} for length {length}")
        span = i1 - i0
        rel = (f - i0) % span
        base = int(math.floor(rel))
        alpha = rel - base
        if base >= span or alpha >= 1.0:
            base = (base + 1) % span
            alpha = 0.0
        idx0 = i0 + base
        if alpha == 0.0:
            return idx0, idx0, 0.0
        return idx0, i0 + ((base + 1) % span), alpha
    clamped = float(np.clip(f, 0.0, float(length - 1)))
    idx0 = int(math.floor(clamped))
    alpha = clamped - idx0
    if alpha == 0.0 or idx0 >= length - 1:
        return idx0, idx0, 0.0
    return idx0, idx0 + 1, alpha


@dataclass(frozen=True)
class FlightSample:
    """Single interpolated pose from a :class:`Flight`."""

    position: np.ndarray            # (3,) world ENU
    quat: np.ndarray                # (4,) body FRD to world
    elevons: np.ndarray             # (2,) left, right hinge angle, rad
    props: np.ndarray               # (k,) shaft angle, rad
    airspeed: float
    target: np.ndarray              # (3,) chased waypoint


@dataclass
class Flight:
    """Simulated states at a fixed rate, ready to draw."""

    dt: float
    position: np.ndarray            # (n, 3) world ENU
    quat: np.ndarray                # (n, 4) body FRD to world
    elevons: np.ndarray             # (n, 2) left, right hinge angle, rad
    props: np.ndarray               # (n, k) shaft angle, rad
    airspeed: np.ndarray
    target: np.ndarray              # (n, 3) the waypoint being chased

    def sample(self, index: float, loop: tuple[int, int] | None = None) -> FlightSample:
        """Interpolate linearly (SLERP for attitude) at a fractional sample index.

        When ``loop=(i0, i1)`` is given, ``index`` wraps modulo ``i1 - i0`` so
        ``sample(i1, loop) == sample(i0, loop)`` and the propeller phase wraps
        smoothly modulo ``2*pi`` matching the local angular step rate.
        """
        idx0, idx1, alpha = _resolve_frame_indices(index, len(self.position), loop)
        if alpha == 0.0:
            return FlightSample(
                position=self.position[idx0].copy(),
                quat=self.quat[idx0].copy(),
                elevons=self.elevons[idx0].copy(),
                props=self.props[idx0].copy(),
                airspeed=float(self.airspeed[idx0]),
                target=self.target[idx0].copy(),
            )
        p0, p1 = self.props[idx0], self.props[idx1]
        if loop is not None and idx1 == int(loop[0]) and idx0 == int(loop[1]) - 1:
            i0, i1 = int(loop[0]), int(loop[1])
            two_pi = 2.0 * math.pi
            if i1 - i0 >= 2:
                d_ref = 0.5 * ((p0 - self.props[idx0 - 1]) + (self.props[i0 + 1] - p1))
            else:
                d_ref = np.zeros_like(p0)
            n_turns = np.round((p1 - p0 - d_ref) / two_pi)
            props = p0 + alpha * ((p1 - p0) - n_turns * two_pi)
        else:
            props = (1.0 - alpha) * p0 + alpha * p1
        return FlightSample(
            position=(1.0 - alpha) * self.position[idx0] + alpha * self.position[idx1],
            quat=slerp_quat(self.quat[idx0], self.quat[idx1], alpha),
            elevons=(1.0 - alpha) * self.elevons[idx0] + alpha * self.elevons[idx1],
            props=props,
            airspeed=float((1.0 - alpha) * self.airspeed[idx0] + alpha * self.airspeed[idx1]),
            target=(1.0 - alpha) * self.target[idx0] + alpha * self.target[idx1],
        )

    def bank_deg(self, i: int) -> float:
        right = quat_to_rotmat(self.quat[i]) @ np.array([0.0, 1.0, 0.0])
        return math.degrees(-math.asin(float(np.clip(right[2], -1, 1))))

    def heading(self, i: int) -> float:
        fwd = quat_to_rotmat(self.quat[i]) @ np.array([1.0, 0.0, 0.0])
        return math.atan2(fwd[1], fwd[0])


@dataclass
class Circle:
    """A level or climbing turn: the reference the guidance chases."""

    radius_m: float
    altitude_m: float
    climb_mps: float = 0.0
    lead_m: float = 12.0
    turn: int = 1                    # +1 anticlockwise from above (left turn)
    speed_mps: float = 16.0

    def target(self, position, t: float) -> np.ndarray:
        angle = math.atan2(position[1], position[0]) + self.turn * self.lead_m / self.radius_m
        return np.array([self.radius_m * math.cos(angle), self.radius_m * math.sin(angle),
                         self.altitude_m + self.climb_mps * t])


def level_quat(heading: float, pitch: float) -> np.ndarray:
    """Body-FRD to world attitude: wings level, nose ``pitch`` up."""
    c, s, ch, sh = math.cos(pitch), math.sin(pitch), math.cos(heading), math.sin(heading)
    return rotmat_to_quat(np.column_stack(([c * ch, c * sh, s], [sh, -ch, 0.0], [s * ch, s * sh, -c])))


def twin_config(speed: float) -> dict:
    """L1/TECS gains for the 174 g twin (thrust is per motor)."""
    spec = load_twin_wing_spec(TWIN_SPEC)
    trim = FixedWingDynamics(spec.fixed_wing_params()).compute_trim(speed)
    return {"controller": {"l1_tecs": {
        "cruise_airspeed_mps": speed, "l1_distance_m": 12.0, "max_bank_rad": math.radians(50.0),
        "trim_throttle_n": float(trim[0]), "max_thrust_n": float(spec.propulsion["max_thrust_n"]),
        "tecs_kp_throttle": 0.06, "tecs_kp_pitch": 0.09, "max_pitch_rad": math.radians(14.0),
        "kp_roll": 0.45, "kd_roll": 0.06, "kp_pitch": 0.35, "kd_pitch": 0.03, "kp_yaw_rate": 0.006}}}


def single_config(speed: float) -> dict:
    """L1/TECS gains for the single wing. Tuned at 18 to 21 m/s on a 60 m turn only."""
    cfg = single_wing_controller_config(speed, load_single_wing_spec(SINGLE_SPEC))
    cfg["controller"]["l1_tecs"].update({
        "l1_distance_m": 22.0, "max_bank_rad": math.radians(38.0),
        "tecs_kp_throttle": 0.10, "tecs_kp_pitch": 0.06, "max_pitch_rad": math.radians(20.0),
        "kp_roll": 0.55, "kd_roll": 0.09, "kp_pitch": 0.70, "kd_pitch": 0.11})
    return cfg


def fly(kind: str, path: Circle, seconds: float, start_angle: float = 0.0, sample_dt: float = DT) -> Flight:
    """Fly ``kind`` ("twin" or "single") round ``path`` in the MuJoCo backend."""
    speed = path.speed_mps
    heading = start_angle + path.turn * math.pi / 2
    start = np.array([path.radius_m * math.cos(start_angle), path.radius_m * math.sin(start_angle),
                      path.altitude_m])
    if kind == "twin":
        spec = load_twin_wing_spec(TWIN_SPEC)
        backend, controller = MujocoFixedWingBackend(), FixedWingL1TECSController()
        cfg = twin_config(speed)
        cfg["simulation"] = {"mujoco": {"airframe_spec": str(TWIN_SPEC), "timestep": 0.002}}
        airframe = TwinWingAirframe(
            mass_kg=spec.total_mass_kg, cruise_airspeed_mps=speed, min_airspeed_mps=12.0,
            max_thrust_n=float(spec.propulsion["max_thrust_n"]), max_elevon_rad=spec.max_elevon_rad,
            motor_separation_m=spec.motor_separation_m)
        params = spec.fixed_wing_params()
        alpha = (params.mass_kg * 9.81 / (0.5 * 1.225 * speed ** 2 * params.wing_area_m2)
                 - params.cl0) / params.cl_alpha
        props = ("left_prop_joint", "right_prop_joint")
    else:
        spec = load_single_wing_spec(SINGLE_SPEC)
        backend, controller = MujocoSingleWingBackend(), SingleWingL1TECSController()
        cfg = single_config(speed)
        cfg["simulation"] = {"mujoco": {"timestep": 0.002},
                             "singlewing": {"airframe_spec": str(SINGLE_SPEC)}}
        airframe = SingleWingAirframe(spec=spec, cruise_airspeed_mps=speed)
        alpha = airframe.dynamics.compute_trim_detailed(speed)["alpha_rad"]
        props = ("prop_joint",)
    velocity = speed * np.array([math.cos(heading), math.sin(heading), 0.0])
    backend.reset(SimState(position=start, velocity=velocity, attitude_quat=level_quat(heading, alpha)),
                  {}, cfg)

    import mujoco

    def adr(name):
        jid = mujoco.mj_name2id(backend.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(backend.model.jnt_qposadr[jid])

    elevon_adr = [adr("left_elevon_joint"), adr("right_elevon_joint")]
    prop_adr = [adr(n) for n in props]
    every = max(1, round(sample_dt / DT))
    rows = []
    for k in range(int(round(seconds / DT))):
        state = backend.state()
        target = path.target(state.position, state.t)
        out = controller.compute(state, Waypoint(position=target), cfg)
        command = airframe.allocate(out.wrench, state)
        if k % every == 0:
            qpos = backend.data.qpos
            rows.append((state.position, state.attitude_quat, qpos[elevon_adr].copy(),
                         qpos[prop_adr].copy(), state.airspeed_mps, target))
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": command}), DT)
    cols = [np.array(c) for c in zip(*rows)]
    return Flight(every * DT, *cols)


# ------------------------------------------------------------------ drawing
def _f(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def _cylinder(name, x0, x1, y, z, radius, material) -> str:
    """A cylinder along body x."""
    return (f'<geom name="{name}" type="cylinder" fromto="{_f((x0, y, z, x1, y, z))}" '
            f'size="{radius:.6g}" material="{material}" contype="0" conaffinity="0" group="1"/>')


def _inline_mesh(name, mesh) -> str:
    tri = mesh.vertices[mesh.faces].reshape(-1)
    return (f'<mesh name="{name}" vertex="{_f(tri)}" '
            f'face="{" ".join(str(i) for i in range(len(mesh.faces) * 3))}" inertia="shell"/>')


#: Where the bought parts sit, body FRD metres: from the CAD for the positions,
#: drawn here as plain shapes.
BOUGHT = {
    "twin": {
        "props": {"left_prop": (-0.109, -0.036, -0.0065), "right_prop": (-0.109, 0.036, -0.0065)},
        "motors": [(-0.090, -0.106, -0.036, -0.0065, 0.0068), (-0.090, -0.106, 0.036, -0.0065, 0.0068)],
        "lens": (0.1425, 0.1475, 0.0, -0.003, 0.0062),
    },
    "single": {
        "props": {"prop": (-0.091, 0.0, -0.0084)},
        "motors": [(-0.066, -0.086, 0.0, -0.0084, 0.0139)],
        "lens": (0.1775, 0.1835, 0.0, -0.005, 0.0085),
    },
}


def vehicle_xml(kind: str) -> tuple[list[str], str]:
    """(assets, worldbody bodies) drawing one wing, joints named like the physics model."""
    folder = MESHES / {"twin": "twin_1104", "single": "single_2205"}[kind]
    manifest = json.loads((folder / "manifest.json").read_text())
    if kind == "twin":
        spec = load_twin_wing_spec(TWIN_SPEC)
        blades_spec, hinge = spec, spec.elevon_hinge
    else:
        from aerial_kit.airframes.single_wing.mjcf import twin_geometry_view

        spec = load_single_wing_spec(SINGLE_SPEC)
        blades_spec, hinge = twin_geometry_view(spec), spec.elevon_hinge

    assets = [f'<texture name="{kind}_{t}" type="2d" file="{folder / (t + ".png")}"/>'
              for t in manifest["textures"]]
    for name, m in manifest["materials"].items():
        texture = f' texture="{kind}_{m["texture"]}"' if "texture" in m else ""
        assets.append(f'<material name="{kind}_{name}" rgba="{_f(m["rgba"])}" '
                      f'specular="{m["specular"]}" shininess="{m["shininess"]}"{texture}/>')
    for name, rgba, spec_, shine in (
            ("motor", "0.55 0.57 0.6 1", 0.8, 0.8), ("motor_dark", "0.08 0.08 0.1 1", 0.3, 0.4),
            ("prop", "0.08 0.56 0.72 1", 0.6, 0.6), ("disc", "0.3 0.75 0.9 0.16", 0.0, 0.0),
            ("lens", "0.02 0.04 0.08 1", 1.0, 1.0)):
        assets.append(f'<material name="{kind}_{name}" rgba="{rgba}" specular="{spec_}" shininess="{shine}"/>')

    geoms: dict[str, list[str]] = {}
    for part in manifest["parts"]:
        mesh = f'{kind}_{part["name"]}'
        assets.append(f'<mesh name="{mesh}" file="{folder / (part["name"] + ".msh")}" inertia="shell"/>')
        geoms.setdefault(part["body"], []).append(
            (mesh, f'<geom name="{mesh}" type="mesh" mesh="{mesh}" material="{kind}_{part["material"]}" '
                   'contype="0" conaffinity="0" group="1"{pos}/>'))

    bought = BOUGHT[kind]
    base = geoms.setdefault("body", [])
    for k, (x0, x1, y, z, r) in enumerate(bought["motors"]):
        base.append((None, _cylinder(f"{kind}_stator{k}", x0, x0 - 0.3 * (x0 - x1), y, z, 0.8 * r, f"{kind}_motor_dark")))
    x0, x1, y, z, r = bought["lens"]
    base.append((None, _cylinder(f"{kind}_barrel", x0 - 0.004, x1, y, z, r, f"{kind}_motor_dark")))
    base.append((None, f'<geom name="{kind}_glass" type="ellipsoid" pos="{_f((x1, y, z))}" '
                       f'size="{0.25 * r:.5f} {0.66 * r:.5f} {0.66 * r:.5f}" material="{kind}_lens" '
                       'contype="0" conaffinity="0" group="1"/>'))

    children = []
    for side in ("left", "right"):
        p0, p1, axis = hinge(side)
        origin = 0.5 * (p0 + p1)
        inside = "\n".join(t.replace("{pos}", f' pos="{_f(-origin)}"') for _, t in geoms.get(f"{side}_elevon", []))
        children.append(f'<body name="{side}_elevon" pos="{_f(origin)}">'
                        f'<joint name="{side}_elevon_joint" type="hinge" axis="{_f(axis)}"/>'
                        f'<inertial pos="0 0 0" mass="0.001" diaginertia="1e-7 1e-7 1e-7"/>\n{inside}\n</body>')

    blade_geo = TwinWingGeometry(blades_spec)
    for k, (body, pos) in enumerate(bought["props"].items()):
        side = body.split("_")[0] if body != "prop" else "right"
        blades, tips = blade_geo.prop_blades(side)
        radius = 0.5 * float(blades_spec.propulsion["prop"]["diameter_m"])
        motor = bought["motors"][k]
        assets.append(_inline_mesh(f"{kind}_{body}_blades", blades))
        assets.append(_inline_mesh(f"{kind}_{body}_tips", tips))
        length = motor[0] - motor[1]
        joint = f"{body}_joint"
        children.append(
            f'<body name="{body}" pos="{_f(pos)}">'
            f'<joint name="{joint}" type="hinge" axis="1 0 0"/>'
            '<inertial pos="0 0 0" mass="0.001" diaginertia="1e-7 1e-7 1e-7"/>\n'
            f'<geom type="mesh" mesh="{kind}_{body}_blades" material="{kind}_prop" contype="0" conaffinity="0" group="1"/>\n'
            f'<geom type="mesh" mesh="{kind}_{body}_tips" material="{kind}_prop" contype="0" conaffinity="0" group="1"/>\n'
            + _cylinder(f"{kind}_{body}_bell", motor[1] - pos[0] + 0.001, motor[1] - pos[0] + 0.7 * length,
                        0.0, 0.0, motor[4], f"{kind}_motor") + "\n"
            + _cylinder(f"{kind}_{body}_hub", -0.004, motor[1] - pos[0] + 0.001, 0.0, 0.0,
                        0.28 * motor[4], f"{kind}_motor") + "\n"
            + _cylinder(f"{kind}_{body}_disc", -0.00015, 0.00015, 0.0, 0.0, radius, f"{kind}_disc")
            + "\n</body>")

    fixed = "\n".join(t.replace("{pos}", "") for _, t in base)
    body = (f'<body name="body"><freejoint name="root"/>'
            '<inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>\n'
            f"{fixed}\n" + "\n".join(children) + "\n</body>")
    return assets, body


def pose(studio, flight: Flight, i: int | float, kind: str,
         *, loop: tuple[int, int] | None = None) -> None:
    """Copy simulated sample (or interpolated fractional sample) ``i`` into the render model."""
    import mujoco

    def adr(name):
        return int(studio.model.jnt_qposadr[mujoco.mj_name2id(studio.model, mujoco.mjtObj.mjOBJ_JOINT, name)])

    sample = flight.sample(i, loop=loop)
    q = studio.data.qpos
    root = adr("root")
    q[root:root + 3] = sample.position
    q[root + 3:root + 7] = sample.quat
    q[adr("left_elevon_joint")], q[adr("right_elevon_joint")] = sample.elevons
    names = ("left_prop_joint", "right_prop_joint") if kind == "twin" else ("prop_joint",)
    for k, name in enumerate(names):
        q[adr(name)] = sample.props[k]
