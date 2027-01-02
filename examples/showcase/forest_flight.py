"""A 5" quad flying a planned path through a stand of conifers.

    python examples/showcase/forest_flight.py

A* (``sim_py.planner``) finds a route between the trunks, the route becomes a
minimum-snap trajectory, and the full-dynamics nonlinear MPC
(``NMPCController``, iLQR over collective thrust and body rates with
nose-forward yaw tracking) flies it on the MuJoCo multirotor backend (rotor
thrusts, motor lag, drag). The blue dashes are the planned trajectory and the
orange line is where the simulated quad went. The trees exist for the planner
and the picture, not for the physics, so the run stops with an error if the
flown path ever comes within a rotor's reach of a crown.

Writes ``docs/showcase/forest_flight.webp`` (still) and ``forest_flight_loop.webp``.
"""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.airframes.multirotor_specs.mjcf import multirotor_mjcf  # noqa: E402
from aerial_kit.controllers.nmpc import NMPCController, NMPCGains  # noqa: E402
from aerial_kit.dynamics.rotations import quat_to_rotmat, yaw_of  # noqa: E402
from aerial_kit.sim.terrain import CylinderObstacle  # noqa: E402
from aerial_kit.trajectory.min_snap import Limits, MinSnapTrajectory, thin_waypoints  # noqa: E402
from aerial_kit.types import SimState, Waypoint  # noqa: E402
from sim_py.backends.mujoco_multirotor_backend import MujocoMultirotorBackend  # noqa: E402
from sim_py.planner import default_plan  # noqa: E402

from scenery import Terrain, make_terrain, mesh_asset, pine, rock, scatter, tuft  # noqa: E402
from studio import (MEDIA, Shot, Studio, save_clip, save_still, seamless,  # noqa: E402
                    trail, world_xml)

AIRFRAME = "fpv_quad_5in"
DT = 0.005
ALTITUDE_M = 1.5
ROTOR_REACH_M = 0.2                       # CG to blade tip, rounded up
HALF_M = 18.0                             # the course spans +/- this in x and y
START, GOAL = np.array([-16.0, -9.0]), np.array([16.0, 9.0])
SAPLINGS = (2.6, 3.2, 3.9)                # conifer heights, m
STILL_AT_S = 5.2
CLIP_FROM_S, CLIP_SECONDS, CLIP_FPS, FADE_FRAMES = 3.0, 4.6, 15, 9


@dataclass
class Tree:
    x: float
    y: float
    kind: int
    yaw: float

    @property
    def crown_radius(self) -> float:
        return 0.24 * SAPLINGS[self.kind]


def plant(seed: int = 4, spacing: float = 3.9) -> list[Tree]:
    """A jittered grid of conifers, leaving the start and goal open."""
    rng = np.random.default_rng(seed)
    trees = []
    for gx in np.arange(-HALF_M + 1.0, HALF_M, spacing):
        for gy in np.arange(-HALF_M + 1.0, HALF_M, spacing):
            x, y = gx + rng.uniform(-1.2, 1.2), gy + rng.uniform(-1.2, 1.2)
            if min(np.hypot(*(START - (x, y))), np.hypot(*(GOAL - (x, y)))) > 2.6:
                trees.append(Tree(float(x), float(y), int(rng.integers(3)), float(rng.uniform(0, math.pi))))
    return trees


def plan(trees: list[Tree]) -> MinSnapTrajectory:
    """A* between the crowns, then a minimum-snap trajectory along the route."""
    offset = np.array([HALF_M, HALF_M, 0.0])          # the planner's map starts at (0, 0)
    obstacles = [CylinderObstacle(np.array([t.x, t.y, 0.0]) + offset, SAPLINGS[t.kind], t.crown_radius)
                 for t in trees]
    waypoints = default_plan(
        np.array([2 * HALF_M, 2 * HALF_M, 6.0]), np.zeros(3), obstacles,
        {"planner_type": "astar", "grid_resolution": 0.25, "collision_inflation": 0.62,
         "start_abs": [*(START + HALF_M), ALTITUDE_M], "goal_abs": [*(GOAL + HALF_M), ALTITUDE_M]})
    route = np.array([w.position for w in waypoints]) - offset
    route = thin_waypoints(route, min_spacing=1.6, max_turn_deg=10.0)
    return MinSnapTrajectory(route, limits=Limits(v_max=4.0, a_max=3.5, j_max=14.0))


@dataclass
class Flight:
    dt: float
    position: np.ndarray            # (n, 3)
    quat: np.ndarray                # (n, 4)
    velocity: np.ndarray            # (n, 3)
    rotors: np.ndarray              # (n, 4) visual shaft angles
    reference: np.ndarray           # (n, 3)

    def heading(self, i: int, window_s: float = 0.6) -> float:
        """Direction of travel, averaged so the camera does not twitch."""
        half = int(window_s / self.dt)
        v = self.velocity[max(0, i - half):i + half + 1].sum(axis=0)
        return math.atan2(v[1], v[0])

    def yaw_error_deg(self, min_speed_mps: float = 0.5) -> np.ndarray:
        """Signed nose-to-velocity heading error (deg) where horizontal speed exceeds ``min_speed_mps``."""
        speed_xy = np.hypot(self.velocity[:, 0], self.velocity[:, 1])
        indices = np.flatnonzero(speed_xy > min_speed_mps)
        errors = np.empty(indices.size, dtype=float)
        for out_k, idx in enumerate(indices):
            nose = yaw_of(quat_to_rotmat(self.quat[idx]))
            course = math.atan2(float(self.velocity[idx, 1]), float(self.velocity[idx, 0]))
            errors[out_k] = math.degrees(math.atan2(math.sin(nose - course), math.cos(nose - course)))
        return errors


def fly(trajectory: MinSnapTrajectory, seconds: float | None = None) -> Flight:
    spec = load_multirotor_spec(AIRFRAME)
    backend = MujocoMultirotorBackend()
    init_dir = trajectory.waypoints[1] - trajectory.waypoints[0]
    yaw0 = math.atan2(float(init_dir[1]), float(init_dir[0]))
    q0 = np.array([math.cos(0.5 * yaw0), 0.0, 0.0, math.sin(0.5 * yaw0)])
    backend.reset(SimState(position=trajectory.waypoints[0], velocity=np.zeros(3),
                           attitude_quat=q0, body_rates=np.zeros(3)),
                  {}, {"simulation": {"mujoco_multirotor": {"airframe": AIRFRAME}}})
    inertia = tuple(float(v) for v in spec.inertia_diag)
    controller = NMPCController(
        NMPCGains(
            mass_kg=spec.total_mass_kg,
            inertia_kgm2=inertia,
            k_rate=24.0,
            k_att=10.0,
            dt=0.04,
            horizon=16,
            q_pos=40.0,
            q_vel=4.0,
            q_tilt=0.4,
            q_yaw=100.0,
            r_thrust=0.02,
            r_rate=0.08,
            r_yaw_rate=0.03,
            max_tilt_deg=65.0,
            thrust_max=34.0,
            rate_max_xy=7.0,
            rate_max_z=6.0,
            max_iter=6,
        ),
        reference=trajectory.as_reference("velocity"))
    adr = [int(backend._model.jnt_qposadr[backend._mujoco.mj_name2id(
        backend._model, backend._mujoco.mjtObj.mjOBJ_JOINT, f"{r.name}_rotor_joint")]) for r in spec.rotors]
    hold = Waypoint(position=trajectory.waypoints[-1])
    rows = []
    for _ in range(int(round((seconds or trajectory.duration + 1.0) / DT))):
        state = backend.state()
        rows.append((state.position, state.attitude_quat, state.velocity,
                     backend._data.qpos[adr].copy(), trajectory.evaluate(min(state.t, trajectory.duration), 0)))
        backend.step(controller.compute(state, hold, {}), DT)
    return Flight(DT, *[np.array(c) for c in zip(*rows)])


def clearance(flight: Flight, trees: list[Tree]) -> float:
    """Least distance from the flown path to a crown, less the rotor reach."""
    centres = np.array([[t.x, t.y] for t in trees])
    radii = np.array([t.crown_radius for t in trees])
    gap = np.linalg.norm(flight.position[::4, None, :2] - centres[None], axis=2) - radii
    return float(gap.min()) - ROTOR_REACH_M


def quad_xml() -> tuple[list[str], str]:
    """The quad as the physics model draws it, plus a faint disc for each rotor."""
    spec = load_multirotor_spec(AIRFRAME)
    root = ET.fromstring(multirotor_mjcf(spec, ground=False))
    assets = [ET.tostring(e, encoding="unicode").strip() for e in root.find("asset")
              if e.tag == "mesh" or (e.tag == "material" and e.get("name") != "ground")]
    assets.append('<material name="rotor_disc" rgba="0.85 0.88 0.95 0.13" specular="0"/>')
    body = root.find("worldbody/body[@name='body']")
    for parent in list(body.iter("body")):
        for element in list(parent):
            if element.tag in ("camera", "site") or element.get("class") == "collision":
                parent.remove(element)
            elif element.tag == "geom":
                element.attrib.pop("class", None)
                element.attrib.update(contype="0", conaffinity="0", group="1")
        if str(parent.get("name", "")).endswith("_rotor"):
            ET.SubElement(parent, "geom", type="cylinder", material="rotor_disc", contype="0",
                          conaffinity="0", group="1", size=f"{spec.prop_radius_m:.4f} 0.0005")
    return assets, ET.tostring(body, encoding="unicode")


def course_xml(trees: list[Tree], terrain: Terrain) -> tuple[list[str], list[str]]:
    rng = np.random.default_rng(8)
    assets = [mesh_asset(f"sapling{i}", *pine(rng, h, tiers=9, sides=17)) for i, h in enumerate(SAPLINGS)]
    assets += [mesh_asset(f"tuft{i}", *tuft(rng)) for i in range(4)]
    assets += ['<material name="needle_a" rgba="0.10 0.28 0.12 1" specular="0.08" shininess="0.1"/>',
               '<material name="needle_b" rgba="0.17 0.35 0.12 1" specular="0.08" shininess="0.1"/>',
               '<material name="blade_a" rgba="0.30 0.45 0.12 1" specular="0.05" shininess="0.05"/>',
               '<material name="blade_b" rgba="0.55 0.55 0.22 1" specular="0.05" shininess="0.05"/>']
    geoms = []
    # Ground cover, all far below the flight altitude.
    for k in range(5200):
        x, y = rng.uniform(-HALF_M - 3, HALF_M + 3, 2)
        yaw = rng.uniform(0, math.pi)
        geoms.append(f'<geom type="mesh" mesh="tuft{k % 4}" pos="{x:.2f} {y:.2f} {terrain.height_at(x, y):.3f}" '
                     f'quat="{math.cos(yaw):.4f} 0 0 {math.sin(yaw):.4f}" material="blade_{"ab"[int(k % 7 == 0)]}" '
                     'contype="0" conaffinity="0" group="1"/>')
    for _ in range(130):
        x, y = rng.uniform(-HALF_M, HALF_M, 2)
        geoms.append(rock(rng, x, y, terrain.height_at(x, y), "pebble"))
    for k, t in enumerate(trees):
        h, z = SAPLINGS[t.kind], terrain.height_at(t.x, t.y) - 0.05
        half = 0.5 * t.yaw
        geoms.append(f'<geom type="cylinder" size="{0.028 * h:.3f} {0.16 * h:.3f}" '
                     f'pos="{t.x:.3f} {t.y:.3f} {z + 0.14 * h:.3f}" material="bark" contype="0" conaffinity="0" group="1"/>')
        geoms.append(f'<geom type="mesh" mesh="sapling{t.kind}" pos="{t.x:.3f} {t.y:.3f} {z:.3f}" '
                     f'quat="{math.cos(half):.4f} 0 0 {math.sin(half):.4f}" material="needle_{"ab"[k % 2]}" '
                     'contype="0" conaffinity="0" group="1"/>')
    return assets, geoms


def path_lines(planned: np.ndarray, flight: "Flight", i: int, still: bool) -> list[str]:
    """For the still: flown (orange) up to the quad, planned (blue) ahead of it.
    For the clip: the whole plan, just below flight height."""
    blue, orange = (0.25, 0.75, 1.0), (1.0, 0.45, 0.05)
    if not still:
        # Drawn a hand's width low, so the line does not run through the quad.
        return trail(planned - [0.0, 0.0, 0.11], 0.008, blue, alpha=(0.95, 0.95), name="plan", dash=(2, 2))
    here = flight.position[i]
    nearest = int(np.argmin(np.linalg.norm(planned - here, axis=1)))
    ahead = planned[nearest:][np.linalg.norm(planned[nearest:] - here, axis=1) > 0.3]
    flown = flight.position[:i:10]
    flown = flown[np.linalg.norm(flown - here, axis=1) > 0.22]
    return (trail(ahead, 0.008, blue, alpha=(0.95, 0.95), name="plan", dash=(2, 2))
            + trail(flown, 0.01, orange, alpha=(0.3, 0.95), name="flown"))


def build(still: bool = True, width: int = 1920, height: int = 1080):
    terrain = make_terrain(12, runway=False, flat_radius_m=60.0)
    trees = plant()
    trajectory = plan(trees)
    flight = fly(trajectory)
    margin = clearance(flight, trees)
    if margin <= 0.0:
        raise RuntimeError(f"the flown path touched a tree (clearance {margin:.2f} m)")

    i = int(round(STILL_AT_S / DT))
    assets, body = quad_xml()
    tree_assets, geoms = course_xml(trees, terrain)
    geoms += scatter(terrain, 5, lambda x, y: max(abs(x), abs(y)) < HALF_M + 4, count=520, rocks=40)
    planned = trajectory.evaluate(np.arange(0.0, trajectory.duration, 0.03), 0)
    xml, files = world_xml(terrain, geoms + path_lines(planned, flight, i, still), body,
                           tree_assets + assets, width, height, sun=(0.22, -0.36, -0.80), gain=1.22)
    studio = Studio(xml, files, terrain, width, height)
    yaw_err = flight.yaw_error_deg()
    stats = dict(clearance=margin, length=float(np.linalg.norm(np.diff(planned, axis=0), axis=1).sum()),
                 error=float(np.linalg.norm(flight.position - flight.reference, axis=1).max()),
                 yaw_rms=float(np.sqrt(np.mean(yaw_err ** 2))) if yaw_err.size else 0.0,
                 yaw_max=float(np.abs(yaw_err).max()) if yaw_err.size else 0.0,
                 trees=len(trees), duration=trajectory.duration)
    return studio, flight, i, stats


def pose(studio: Studio, flight: Flight, i: int) -> None:
    import mujoco

    spec = load_multirotor_spec(AIRFRAME)

    def adr(name):
        return int(studio.model.jnt_qposadr[mujoco.mj_name2id(studio.model, mujoco.mjtObj.mjOBJ_JOINT, name)])

    q, root = studio.data.qpos, adr("root")
    q[root:root + 3] = flight.position[i]
    q[root + 3:root + 7] = flight.quat[i]
    for k, rotor in enumerate(spec.rotors):
        q[adr(f"{rotor.name}_rotor_joint")] = flight.rotors[i, k]


def chase(flight: Flight, i: int) -> Shot:
    """Above and behind, looking past the quad down the route."""
    heading = flight.heading(i)
    ahead = np.array([math.cos(heading), math.sin(heading), 0.0])
    return Shot(flight.position[i] + 0.55 * ahead, 1.7, math.degrees(heading) - 12.0, -22.0, 48.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--stills-only", action="store_true", help="skip the looping clip")
    parser.add_argument("--out", type=lambda s: Path(s).resolve(), default=MEDIA)
    args = parser.parse_args()

    studio, flight, i, stats = build(still=True)
    print(f"{stats['trees']} trees, route {stats['length']:.1f} m in {stats['duration']:.1f} s, "
          f"tracking error up to {stats['error']:.2f} m, "
          f"yaw error {stats['yaw_rms']:.2f} deg RMS ({stats['yaw_max']:.2f} deg max), "
          f"rotor clearance {stats['clearance']:.2f} m")
    pose(studio, flight, i)
    save_still(studio.render(chase(flight, i)), "forest_flight", args.out)
    if args.stills_only:
        return

    studio, flight, _, _ = build(still=False)
    frames = []
    for k in range(int(CLIP_SECONDS * CLIP_FPS) + FADE_FRAMES):
        j = int(round((CLIP_FROM_S + k / CLIP_FPS) / flight.dt))
        pose(studio, flight, j)
        frames.append(studio.render(chase(flight, j)).resize((960, 540), Image.LANCZOS))
    save_clip(seamless(frames, FADE_FRAMES), "forest_flight_loop", CLIP_FPS, args.out)


if __name__ == "__main__":
    main()
