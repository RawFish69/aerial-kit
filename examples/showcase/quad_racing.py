"""AK Q5 Mk1 (5" deadcat FPV quadrotor) flying an autonomous closed-loop lap on an air-race circuit.

    python examples/showcase/quad_racing.py

Each sector of the circuit is planned with ``sim_py.planner`` (A* around the
gate posts and backstretch slalom pylons), compiled into a piecewise 7th-order
minimum-snap trajectory, and flown closed-loop on the MuJoCo multirotor physics
backend by the full-dynamics nonlinear MPC (``NMPCController``, iLQR over
collective thrust and body rates). Recording one steady-state middle lap from
a multi-lap run yields an authentic physics loop with no cross-fade.

Dashed blue shows the planned minimum-snap racing line; the fading orange trail
behind the quad shows its actual simulated path.

Writes ``docs/showcase/quad_racing_loop.webp`` (and ``quad_racing.webp`` with ``--still``).
"""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
from dataclasses import dataclass
import math
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.multirotor_specs import load_multirotor_spec  # noqa: E402
from aerial_kit.controllers.nmpc import NMPCController, NMPCGains  # noqa: E402
from aerial_kit.dynamics.rotations import quat_to_rotmat, yaw_of  # noqa: E402
from aerial_kit.sim.terrain import CylinderObstacle  # noqa: E402
from aerial_kit.trajectory.min_snap import Limits, MinSnapTrajectory, thin_waypoints  # noqa: E402
from aerial_kit.types import SimState, Waypoint  # noqa: E402
from sim_py.backends.mujoco_multirotor_backend import MujocoMultirotorBackend  # noqa: E402
from sim_py.planner import default_plan  # noqa: E402

from fetch_assets import model_asset_xml, pbr_material_xml  # noqa: E402
from quad_visual import load_quad_visual  # noqa: E402
from scenery import Terrain, make_airfield_terrain, scatter  # noqa: E402
from studio import (  # noqa: E402
    FFmpegStreamWriter,
    MEDIA,
    Shot,
    Studio,
    mocap_trail_xml,
    parse_size,
    save_clip,
    save_poster,
    save_still,
    trail,
    update_mocap_trail,
    world_xml,
)

AIRFRAME = "fpv_quad_5in"
DT = 0.004
ROTOR_REACH_M = 0.20
ARENA_HALF_X, ARENA_HALF_Y = 20.0, 16.0
BERM_XY = (10.8, 4.2)
SKY_ID = "kloofendal_48d_partly_cloudy_puresky"
CLIP_FPS = 18
CLIP_SIZE = (960, 540)
TRAIL_COUNT = 52
TRAIL_HISTORY_S = 1.60


@dataclass(frozen=True)
class Gate:
    name: str
    x: float
    y: float
    yaw_deg: float          # normal direction of flight THROUGH the gate
    width_m: float = 2.76
    height_m: float = 2.15
    fly_agl_m: float = 1.28
    accent: str = "cyan"    # "cyan" or "orange"
    start_banner: bool = False

    @property
    def yaw(self) -> float:
        return math.radians(self.yaw_deg)

    @property
    def forward(self) -> np.ndarray:
        return np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])

    @property
    def left(self) -> np.ndarray:
        return np.array([-math.sin(self.yaw), math.cos(self.yaw), 0.0])

    def post_xy(self) -> tuple[np.ndarray, np.ndarray]:
        c = np.array([self.x, self.y])
        off = 0.5 * self.width_m * self.left[:2]
        return c + off, c - off


@dataclass(frozen=True)
class Pylon:
    x: float
    y: float
    height_m: float = 3.7
    radius_m: float = 0.36
    accent: str = "orange"


GATES: tuple[Gate, ...] = (
    Gate("start_finish", 0.0, -8.0, 0.0, width_m=3.15, height_m=2.30, fly_agl_m=1.24,
         accent="cyan", start_banner=True),
    Gate("turn1_entry", 9.6, -5.0, 48.0, fly_agl_m=1.30, accent="orange"),
    Gate("tabletop_crest", 10.8, 4.2, 128.0, fly_agl_m=1.36, accent="cyan"),
    Gate("hairpin_in", -10.2, 4.4, -126.0, fly_agl_m=1.30, accent="orange"),
    Gate("chicane_exit", -9.4, -5.0, -42.0, fly_agl_m=1.25, accent="cyan"),
)

# Backstretch slalom pylons placed across the direct corridor between Gate 2 and Gate 3
# so A* actively weaves a high-speed S-slalom path around them.
PYLONS: tuple[Pylon, ...] = (
    Pylon(4.6, 6.4, height_m=3.75, radius_m=0.35, accent="orange"),
    Pylon(0.0, 4.5, height_m=3.85, radius_m=0.37, accent="cyan"),
    Pylon(-4.6, 6.4, height_m=3.75, radius_m=0.35, accent="orange"),
)


def course_obstacles() -> list[CylinderObstacle]:
    """Obstacle cylinders for A*: every gate post and every slalom pylon."""
    obs: list[CylinderObstacle] = []
    for g in GATES:
        p_left, p_right = g.post_xy()
        obs.append(CylinderObstacle(np.array([p_left[0], p_left[1], 0.0]), g.height_m + 1.0, 0.20))
        obs.append(CylinderObstacle(np.array([p_right[0], p_right[1], 0.0]), g.height_m + 1.0, 0.20))
    for p in PYLONS:
        obs.append(CylinderObstacle(np.array([p.x, p.y, 0.0]), p.height_m + 1.0, p.radius_m))
    return obs


def plan_circuit(terrain: Terrain) -> tuple[MinSnapTrajectory, np.ndarray, float, float]:
    """Plan one closed circuit lap with A*, then build a 3-lap periodic MinSnapTrajectory.

    Returns ``(trajectory_3lap, planned_lap_pts, t_lap_start, t_lap_end)``.
    """
    offset = np.array([ARENA_HALF_X, ARENA_HALF_Y, 0.0])
    space = np.array([2.0 * ARENA_HALF_X, 2.0 * ARENA_HALF_Y, 8.0])
    shifted_obs = [CylinderObstacle(o.center + offset, o.height, o.radius) for o in course_obstacles()]

    lap_pts: list[np.ndarray] = []
    n_gates = len(GATES)
    for idx in range(n_gates):
        g_cur = GATES[idx]
        g_nxt = GATES[(idx + 1) % n_gates]
        p0 = np.array([g_cur.x, g_cur.y, terrain.height_at(g_cur.x, g_cur.y) + g_cur.fly_agl_m])
        p1 = np.array([g_nxt.x, g_nxt.y, terrain.height_at(g_nxt.x, g_nxt.y) + g_nxt.fly_agl_m])

        wps = default_plan(
            space,
            np.zeros(3),
            shifted_obs,
            {
                "planner_type": "astar",
                "grid_resolution": 0.25,
                "collision_inflation": 0.65,
                "start_abs": (p0 + 1.0 * g_cur.forward + offset).tolist(),
                "goal_abs": (p1 - 1.0 * g_nxt.forward + offset).tolist(),
            },
        )
        sector = np.array([w.position for w in wps]) - offset
        sector = thin_waypoints(sector, min_spacing=2.4, max_turn_deg=9.0)
        lap_pts.append(p0)
        for mpt in sector[1:-1]:
            if min(np.linalg.norm(mpt[:2] - p0[:2]), np.linalg.norm(mpt[:2] - p1[:2])) > 2.1:
                lap_pts.append(np.array([mpt[0], mpt[1], terrain.height_at(mpt[0], mpt[1]) + 1.30]))

    lap_unique = np.asarray(lap_pts, dtype=float)
    one_closed = np.vstack([lap_unique, lap_unique[0:1]])
    seg_dists = np.linalg.norm(np.diff(one_closed, axis=0), axis=1)

    # Optimize relative segment timing on a single lap, then tile 3 identical middle laps
    # with gentle start/end rest ramps so Lap 2 cruises aggressively at 7..9 m/s.
    seed = MinSnapTrajectory(one_closed, limits=Limits(v_max=8.8, a_max=11.5, j_max=52.0), optimize_times=True)
    opt_ratios = seed.durations / seed.durations.sum()
    uni_ratios = seg_dists / seg_dists.sum()
    lap_durs = (0.45 * opt_ratios + 0.55 * uni_ratios) * (float(seg_dists.sum()) / 7.8)

    multi_wps = np.vstack([lap_unique[-2:], lap_unique, lap_unique, lap_unique, lap_unique[:2]])
    multi_durs = np.concatenate([
        [lap_durs[-2] * 3.0, lap_durs[-1] * 1.45],
        lap_durs,
        lap_durs,
        lap_durs,
        [lap_durs[0] * 3.0],
    ])
    limits = Limits(v_max=9.8, a_max=14.2, j_max=68.0)
    traj = MinSnapTrajectory(multi_wps, durations=multi_durs, limits=limits, optimize_times=False)
    traj.scale_to_limits()

    n_lap = len(lap_durs)
    idx_start = 2 + n_lap
    idx_end = idx_start + n_lap
    t_start = float(traj.times[idx_start])
    t_end = float(traj.times[idx_end])
    sample_ts = np.linspace(t_start, t_end, 260, endpoint=True)
    planned_lap = traj.evaluate(sample_ts, 0)
    return traj, planned_lap, t_start, t_end


@dataclass
class RaceFlight:
    dt: float
    t: np.ndarray
    position: np.ndarray
    quat: np.ndarray
    velocity: np.ndarray
    rotors: np.ndarray
    reference: np.ndarray

    def bank_deg(self, i: int) -> float:
        b3 = quat_to_rotmat(self.quat[i])[:, 2]
        return math.degrees(math.acos(float(np.clip(b3[2], -1.0, 1.0))))

    def yaw_error_deg(self, i0: int = 0, i1: int | None = None, min_speed_mps: float = 0.5) -> np.ndarray:
        """Signed nose-to-velocity heading error (deg) over ``[i0, i1)`` above ``min_speed_mps``."""
        vel = self.velocity[i0:i1]
        quat = self.quat[i0:i1]
        speed_xy = np.hypot(vel[:, 0], vel[:, 1])
        indices = np.flatnonzero(speed_xy > min_speed_mps)
        errors = np.empty(indices.size, dtype=float)
        for out_k, idx in enumerate(indices):
            nose = yaw_of(quat_to_rotmat(quat[idx]))
            course = math.atan2(float(vel[idx, 1]), float(vel[idx, 0]))
            errors[out_k] = math.degrees(math.atan2(math.sin(nose - course), math.cos(nose - course)))
        return errors


def fly_circuit(traj: MinSnapTrajectory, t_end_sim: float) -> RaceFlight:
    spec = load_multirotor_spec(AIRFRAME)
    backend = MujocoMultirotorBackend()
    init_dir = traj.waypoints[1] - traj.waypoints[0]
    yaw0 = math.atan2(init_dir[1], init_dir[0])
    q0 = np.array([math.cos(0.5 * yaw0), 0.0, 0.0, math.sin(0.5 * yaw0)])
    backend.reset(
        SimState(
            position=traj.waypoints[0].copy(),
            velocity=np.zeros(3),
            attitude_quat=q0,
            body_rates=np.zeros(3),
        ),
        {},
        {"simulation": {"mujoco_multirotor": {"airframe": AIRFRAME}}},
    )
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
        reference=traj.as_reference("velocity"),
    )
    adr = [
        int(
            backend._model.jnt_qposadr[
                backend._mujoco.mj_name2id(backend._model, backend._mujoco.mjtObj.mjOBJ_JOINT, f"{r.name}_rotor_joint")
            ]
        )
        for r in spec.rotors
    ]
    hold = Waypoint(position=traj.waypoints[-1])
    rows = []
    steps = int(round(t_end_sim / DT))
    for _ in range(steps):
        st = backend.state()
        t_clamped = min(st.t, traj.duration)
        rows.append((
            st.t,
            st.position.copy(),
            st.attitude_quat.copy(),
            st.velocity.copy(),
            backend._data.qpos[adr].copy(),
            traj.evaluate(t_clamped, 0),
        ))
        backend.step(controller.compute(st, hold, {}), DT)
    cols = [np.array(c) for c in zip(*rows)]
    return RaceFlight(DT, *cols)


def check_course_clearance(flight: RaceFlight, i0: int, i1: int) -> float:
    """Verify the flown race lap clears every gate post and slalom pylon by > rotor reach."""
    pts_xy = flight.position[i0:i1:2, :2]
    obs = course_obstacles()
    centres = np.array([o.center[:2] for o in obs])
    radii = np.array([o.radius for o in obs])
    gap = np.linalg.norm(pts_xy[:, None, :] - centres[None, :, :], axis=2) - radii[None, :]
    return float(gap.min()) - ROTOR_REACH_M


# ------------------------------------------------------------ Track & Props
def _pack_msh(v: np.ndarray, n: np.ndarray, uv: np.ndarray, f: np.ndarray) -> bytes:
    header = struct.pack("<4i", len(v), len(n), len(uv), len(f))
    return (
        header
        + np.asarray(v, "<f4").tobytes()
        + np.asarray(n, "<f4").tobytes()
        + np.asarray(uv, "<f4").tobytes()
        + np.asarray(f, "<i4").tobytes()
    )


def _ribbon_msh(centerline_xy: np.ndarray, terrain: Terrain, half_width: float,
                z_lift: float = 0.022, tex_tile_m: float = 3.6,
                lateral_offset: float = 0.0) -> bytes:
    """Build a closed UV-mapped 3D triangle-strip ribbon mesh draped onto ``terrain``."""
    pts = np.asarray(centerline_xy, float)
    m = len(pts)
    prev_pts = np.roll(pts, 1, axis=0)
    next_pts = np.roll(pts, -1, axis=0)
    tangents = next_pts - prev_pts
    tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-9)
    normals_2d = np.column_stack([-tangents[:, 1], tangents[:, 0]])

    seg_ds = np.linalg.norm(np.diff(np.vstack([pts, pts[0:1]]), axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg_ds)])

    verts, norms, uvs, faces = [], [], [], []
    for k in range(m + 1):
        idx = k % m
        c = pts[idx] + lateral_offset * normals_2d[idx]
        n2 = normals_2d[idx]
        for side in (-1.0, 1.0):
            xy = c + side * half_width * n2
            z = terrain.height_at(float(xy[0]), float(xy[1])) + z_lift
            verts.append([xy[0], xy[1], z])
            norms.append([0.0, 0.0, 1.0])
            uvs.append([arc[k] / tex_tile_m, 0.5 + 0.5 * side])
        if k < m:
            b = 2 * k
            faces.append([b, b + 2, b + 1])
            faces.append([b + 1, b + 2, b + 3])
    return _pack_msh(np.array(verts), np.array(norms), np.array(uvs), np.array(faces))


def _gate_xml(gate: Gate, idx: int, terrain: Terrain) -> list[str]:
    """MultiGP / DRL-style air gate: carbon outer arch, vibrant padded banner, glowing LED inner trim."""
    z0 = terrain.height_at(gate.x, gate.y) - 0.04
    c = np.array([gate.x, gate.y, z0])
    left = gate.left
    fwd = gate.forward
    hw = 0.5 * gate.width_m
    h = gate.height_m
    led_mat = "gate_led_cyan" if gate.accent == "cyan" else "gate_led_orange"
    pad_mat = "gate_banner_blue" if gate.accent == "cyan" else "gate_banner_orange"

    pL_bot = c + hw * left
    pR_bot = c - hw * left
    pL_top = pL_bot + [0.0, 0.0, h]
    pR_top = pR_bot + [0.0, 0.0, h]

    def ft(a, b):
        return " ".join(f"{v:.4f}" for v in (*a, *b))

    q_yaw = f"{math.cos(0.5 * gate.yaw):.5f} 0 0 {math.sin(0.5 * gate.yaw):.5f}"
    geoms = [
        f'<geom name="g{idx}_baseL" type="cylinder" pos="{pL_bot[0]:.3f} {pL_bot[1]:.3f} {z0 + 0.05:.3f}" '
        'size="0.26 0.05" material="gate_frame" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="g{idx}_baseR" type="cylinder" pos="{pR_bot[0]:.3f} {pR_bot[1]:.3f} {z0 + 0.05:.3f}" '
        'size="0.26 0.05" material="gate_frame" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="g{idx}_colL" type="box" pos="{pL_bot[0]:.3f} {pL_bot[1]:.3f} {z0 + 0.5 * h:.3f}" '
        f'quat="{q_yaw}" size="0.13 0.13 {0.5 * h:.3f}" material="{pad_mat}" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="g{idx}_colR" type="box" pos="{pR_bot[0]:.3f} {pR_bot[1]:.3f} {z0 + 0.5 * h:.3f}" '
        f'quat="{q_yaw}" size="0.13 0.13 {0.5 * h:.3f}" material="{pad_mat}" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="g{idx}_top" type="box" pos="{c[0]:.3f} {c[1]:.3f} {z0 + h + 0.12:.3f}" '
        f'quat="{q_yaw}" size="0.14 {hw + 0.15:.3f} 0.14" material="gate_frame" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="g{idx}_top_pad" type="box" pos="{c[0]:.3f} {c[1]:.3f} {z0 + h + 0.12:.3f}" '
        f'quat="{q_yaw}" size="0.145 {hw - 0.08:.3f} 0.10" material="{pad_mat}" contype="0" conaffinity="0" group="1"/>',
    ]
    for s_tag, f_off in (("f", 0.138), ("b", -0.138)):
        df = f_off * fwd
        inL_b = pL_bot - 0.138 * left + df + [0, 0, 0.10]
        inL_t = pL_top - 0.138 * left + df - [0, 0, 0.03]
        inR_b = pR_bot + 0.138 * left + df + [0, 0, 0.10]
        inR_t = pR_top + 0.138 * left + df - [0, 0, 0.03]
        geoms.extend([
            f'<geom name="g{idx}_ledL_{s_tag}" type="capsule" size="0.024" fromto="{ft(inL_b, inL_t)}" '
            f'material="{led_mat}" contype="0" conaffinity="0" group="1"/>',
            f'<geom name="g{idx}_ledR_{s_tag}" type="capsule" size="0.024" fromto="{ft(inR_b, inR_t)}" '
            f'material="{led_mat}" contype="0" conaffinity="0" group="1"/>',
            f'<geom name="g{idx}_ledT_{s_tag}" type="capsule" size="0.024" fromto="{ft(inL_t, inR_t)}" '
            f'material="{led_mat}" contype="0" conaffinity="0" group="1"/>',
        ])

    if gate.start_banner:
        for k in range(7):
            u = (k - 3) * (gate.width_m / 7.2)
            bp = c + u * left + [0, 0, h + 0.33]
            bmat = "curb_white" if k % 2 == 0 else "gate_frame"
            geoms.append(
                f'<geom name="g{idx}_chk{k}" type="box" pos="{bp[0]:.3f} {bp[1]:.3f} {bp[2]:.3f}" '
                f'quat="{q_yaw}" size="0.12 {gate.width_m / 15.0:.3f} 0.085" material="{bmat}" '
                'contype="0" conaffinity="0" group="1"/>'
            )
    return geoms


def _pylon_xml(pylon: Pylon, idx: int, terrain: Terrain) -> list[str]:
    """Tapered high-contrast air-race slalom pylon with glowing LED crown."""
    z0 = terrain.height_at(pylon.x, pylon.y) - 0.04
    bands = 6
    dh = pylon.height_m / bands
    acc_mat = "gate_banner_orange" if pylon.accent == "orange" else "gate_banner_blue"
    led_mat = "gate_led_orange" if pylon.accent == "orange" else "gate_led_cyan"
    geoms = [
        f'<geom name="pyl{idx}_base" type="cylinder" pos="{pylon.x:.3f} {pylon.y:.3f} {z0 + 0.06:.3f}" '
        f'size="{pylon.radius_m * 1.25:.3f} 0.06" material="gate_frame" contype="0" conaffinity="0" group="1"/>'
    ]
    for b in range(bands):
        zc = z0 + (b + 0.5) * dh
        taper = 1.0 - 0.36 * (b / bands)
        r = pylon.radius_m * taper
        mat = acc_mat if b % 2 == 0 else "curb_white"
        geoms.append(
            f'<geom name="pyl{idx}_b{b}" type="cylinder" pos="{pylon.x:.3f} {pylon.y:.3f} {zc:.3f}" '
            f'size="{r:.3f} {0.5 * dh:.3f}" material="{mat}" contype="0" conaffinity="0" group="1"/>'
        )
    geoms.append(
        f'<geom name="pyl{idx}_crown" type="cylinder" pos="{pylon.x:.3f} {pylon.y:.3f} {z0 + pylon.height_m + 0.09:.3f}" '
        f'size="{pylon.radius_m * 0.62:.3f} 0.09" material="{led_mat}" contype="0" conaffinity="0" group="1"/>'
    )
    return geoms


def _flag_xml(x: float, y: float, yaw_deg: float, accent: str, idx: int, terrain: Terrain) -> list[str]:
    """Teardrop FPV racing feather flag beside track corners and start paddock."""
    z0 = terrain.height_at(x, y) - 0.02
    yaw = math.radians(yaw_deg)
    q_yaw = f"{math.cos(0.5 * yaw):.5f} 0 0 {math.sin(0.5 * yaw):.5f}"
    fmat = "gate_banner_orange" if accent == "orange" else "gate_banner_blue"
    dx, dy = 0.24 * math.cos(yaw), 0.24 * math.sin(yaw)
    return [
        f'<geom name="flg{idx}_pole" type="capsule" fromto="{x:.3f} {y:.3f} {z0:.3f} {x:.3f} {y:.3f} {z0 + 2.35:.3f}" '
        'size="0.018" material="gate_frame" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="flg{idx}_tip" type="capsule" '
        f'fromto="{x:.3f} {y:.3f} {z0 + 2.35:.3f} {x + 1.8 * dx:.3f} {y + 1.8 * dy:.3f} {z0 + 2.60:.3f}" '
        'size="0.013" material="gate_frame" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="flg{idx}_sail" type="box" pos="{x + dx:.3f} {y + dy:.3f} {z0 + 1.55:.3f}" '
        f'quat="{q_yaw}" size="0.24 0.008 0.78" material="{fmat}" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="flg{idx}_stripe" type="box" pos="{x + 0.9 * dx:.3f} {y + 0.9 * dy:.3f} {z0 + 1.15:.3f}" '
        f'quat="{q_yaw}" size="0.22 0.010 0.14" material="curb_white" contype="0" conaffinity="0" group="1"/>',
    ]


def build_race_environment(terrain: Terrain, planned_lap: np.ndarray) -> tuple[list[str], list[str], dict[str, bytes]]:
    """Build all racing-course PBR materials, 3D asphalt ribbon, flush curbs, gates, pylons, flags, and barriers."""
    assets: list[str] = [
        *pbr_material_xml("track_asphalt", "asphalt_track", texrepeat=(1.0, 1.0),
                          fallback_rgba=(0.20, 0.21, 0.23, 1.0), roughness=0.82),
        *pbr_material_xml("paddock_concrete", "concrete_floor_worn_001", texrepeat=(6.0, 3.0),
                          fallback_rgba=(0.56, 0.56, 0.54, 1.0), roughness=0.86),
        '<material name="gate_frame" rgba="0.10 0.11 0.13 1" specular="0.45" shininess="0.45" roughness="0.42" metallic="0.35"/>',
        '<material name="gate_banner_blue" rgba="0.09 0.44 0.88 1" specular="0.28" shininess="0.30" roughness="0.58"/>',
        '<material name="gate_banner_orange" rgba="0.95 0.34 0.07 1" specular="0.28" shininess="0.30" roughness="0.58"/>',
        '<material name="gate_led_cyan" rgba="0.28 0.90 1.00 1" emission="0.95" specular="0.9" roughness="0.15"/>',
        '<material name="gate_led_orange" rgba="1.00 0.52 0.10 1" emission="0.95" specular="0.9" roughness="0.15"/>',
        '<material name="curb_red" rgba="0.86 0.14 0.12 1" specular="0.22" roughness="0.72"/>',
        '<material name="curb_white" rgba="0.94 0.95 0.96 1" specular="0.25" roughness="0.68"/>',
        '<material name="track_line" rgba="0.92 0.93 0.95 0.92" specular="0.20" roughness="0.70"/>',
    ]

    # Resample closed track centerline uniformly by arc length so curbs sit flush end-to-end
    raw_xy = planned_lap[:-1, :2]
    ds = np.linalg.norm(np.diff(np.vstack([raw_xy, raw_xy[0:1]]), axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(ds)])
    total_len = float(arc[-1])
    n_uni = int(round(total_len / 0.55))
    s_uni = np.linspace(0.0, total_len, n_uni, endpoint=False)
    closed_xy = np.vstack([raw_xy, raw_xy[0:1]])
    cl_xy = np.column_stack([np.interp(s_uni, arc, closed_xy[:, 0]), np.interp(s_uni, arc, closed_xy[:, 1])])

    track_msh = _ribbon_msh(cl_xy, terrain, half_width=1.95, z_lift=0.022, tex_tile_m=3.5)
    line_l_msh = _ribbon_msh(cl_xy, terrain, half_width=0.06, z_lift=0.028, lateral_offset=1.78)
    line_r_msh = _ribbon_msh(cl_xy, terrain, half_width=0.06, z_lift=0.028, lateral_offset=-1.78)
    extra_files = {
        "track_ribbon.msh": track_msh,
        "track_line_l.msh": line_l_msh,
        "track_line_r.msh": line_r_msh,
    }
    assets.extend([
        '<mesh name="track_ribbon" file="track_ribbon.msh" inertia="shell"/>',
        '<mesh name="track_line_l" file="track_line_l.msh" inertia="shell"/>',
        '<mesh name="track_line_r" file="track_line_r.msh" inertia="shell"/>',
    ])

    geoms: list[str] = [
        '<geom name="asphalt_circuit" type="mesh" mesh="track_ribbon" material="track_asphalt" contype="0" conaffinity="0" group="1"/>',
        '<geom name="edge_line_l" type="mesh" mesh="track_line_l" material="track_line" contype="0" conaffinity="0" group="1"/>',
        '<geom name="edge_line_r" type="mesh" mesh="track_line_r" material="track_line" contype="0" conaffinity="0" group="1"/>',
    ]

    # Uniform 0.55 m FIA red-and-white apex curbs (no overlapping boxes)
    prev_xy = np.roll(cl_xy, 2, axis=0)
    next_xy = np.roll(cl_xy, -2, axis=0)
    v1 = cl_xy - prev_xy
    v2 = next_xy - cl_xy
    cross_z = (v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0]) / (
        np.maximum(np.linalg.norm(v1, axis=1) * np.linalg.norm(v2, axis=1), 1e-6)
    )
    step_len = total_len / n_uni
    curb_id = 0
    for k in range(n_uni):
        if abs(cross_z[k]) < 0.085:
            continue
        tan_v = np.roll(cl_xy, -1, axis=0)[k] - np.roll(cl_xy, 1, axis=0)[k]
        yaw = math.atan2(tan_v[1], tan_v[0])
        n2 = np.array([-math.sin(yaw), math.cos(yaw)])
        inside_sign = 1.0 if cross_z[k] > 0 else -1.0
        cp = cl_xy[k] + inside_sign * 1.93 * n2
        cz = terrain.height_at(float(cp[0]), float(cp[1])) + 0.032
        q_yaw = f"{math.cos(0.5 * yaw):.5f} 0 0 {math.sin(0.5 * yaw):.5f}"
        cmat = "curb_red" if k % 2 == 0 else "curb_white"
        geoms.append(
            f'<geom name="curb_{curb_id}" type="box" pos="{cp[0]:.3f} {cp[1]:.3f} {cz:.3f}" '
            f'quat="{q_yaw}" size="{0.46 * step_len:.3f} 0.19 0.026" material="{cmat}" '
            'contype="0" conaffinity="0" group="1"/>'
        )
        curb_id += 1

    # Checkered Start/Finish timing stripe on the asphalt under Gate 0
    g0 = GATES[0]
    z_sf = terrain.height_at(g0.x, g0.y) + 0.030
    for row in (-0.20, 0.20):
        for col in range(-5, 5):
            cy = g0.y + (col + 0.5) * 0.34
            cx = g0.x + row
            cmat = "curb_white" if (col + (0 if row < 0 else 1)) % 2 == 0 else "gate_frame"
            geoms.append(
                f'<geom name="sf_tile_{row:+.2f}_{col}" type="box" pos="{cx:.3f} {cy:.3f} {z_sf:.3f}" '
                f'size="0.19 0.165 0.005" material="{cmat}" contype="0" conaffinity="0" group="1"/>'
            )

    # Concrete staging / timing paddock south of Start/Finish + CC0 Jersey barriers
    z_pad = terrain.height_at(0.0, -13.8) + 0.025
    geoms.append(
        f'<geom name="staging_paddock" type="box" pos="0.0 -13.8 {z_pad:.3f}" '
        'size="7.5 2.0 0.03" material="paddock_concrete" contype="0" conaffinity="0" group="1"/>'
    )
    barrier_xml, has_barrier = model_asset_xml("concrete_road_barrier", "jersey_barrier", scale=1.0)
    assets.extend(barrier_xml)
    for b_idx, bx in enumerate((-5.4, -3.7, -2.0, 2.0, 3.7, 5.4)):
        bz = terrain.height_at(bx, -11.4)
        if has_barrier:
            geoms.append(
                f'<geom name="barrier_{b_idx}" type="mesh" mesh="jersey_barrier_mesh" '
                f'pos="{bx:.3f} -11.45 {bz:.3f}" material="jersey_barrier_mat" '
                'contype="0" conaffinity="0" group="1"/>'
            )
        else:
            geoms.append(
                f'<geom name="barrier_{b_idx}" type="box" pos="{bx:.3f} -11.45 {bz + 0.40:.3f}" '
                'size="0.75 0.24 0.40" material="paddock_concrete" contype="0" conaffinity="0" group="1"/>'
            )

    for idx, gate in enumerate(GATES):
        geoms.extend(_gate_xml(gate, idx, terrain))
    for idx, pylon in enumerate(PYLONS):
        geoms.extend(_pylon_xml(pylon, idx, terrain))

    flag_spots = [
        (-7.2, -11.3, 25.0, "orange"),
        (7.2, -11.3, 155.0, "cyan"),
        (13.8, -7.0, 130.0, "cyan"),
        (14.4, 6.6, -140.0, "orange"),
        (0.0, 10.2, -90.0, "orange"),
        (-14.2, 6.4, -45.0, "cyan"),
        (-13.4, -7.2, 45.0, "orange"),
    ]
    for f_idx, (fx, fy, fyaw, facc) in enumerate(flag_spots):
        geoms.extend(_flag_xml(fx, fy, fyaw, facc, f_idx, terrain))

    geoms.extend(
        scatter(
            terrain,
            seed=17,
            keep_clear=lambda x, y: (abs(x) < 21.0 and abs(y) < 18.0),
            count=360,
            rocks=45,
            inner_m=23.0,
            outer_m=175.0,
        )
    )
    return assets, geoms, extra_files


def pose_quad(studio: Studio, flight: RaceFlight, i: int) -> None:
    import mujoco

    spec = load_multirotor_spec(AIRFRAME)

    def adr(name: str) -> int:
        return int(studio.model.jnt_qposadr[mujoco.mj_name2id(studio.model, mujoco.mjtObj.mjOBJ_JOINT, name)])

    q = studio.data.qpos
    root = adr("root")
    q[root:root + 3] = flight.position[i]
    q[root + 3:root + 7] = flight.quat[i]
    for k, rotor in enumerate(spec.rotors):
        q[adr(f"{rotor.name}_rotor_joint")] = flight.rotors[i, k]


def build_periodic_camera(flight: RaceFlight, i0: int, i1: int) -> tuple[np.ndarray, np.ndarray]:
    """Pre-smooth periodic travel direction and curvature over the closed lap [i0, i1)."""
    vel = flight.velocity[i0:i1].copy()
    win = max(5, int(round(0.55 / flight.dt)))
    idx = np.arange(-win, win + 1)
    weights = np.exp(-0.5 * (idx / (0.42 * win)) ** 2)
    weights /= weights.sum()

    smooth_v = np.zeros_like(vel)
    for shift, w in zip(idx, weights):
        smooth_v += w * np.roll(vel, -int(shift), axis=0)

    headings = np.arctan2(smooth_v[:, 1], smooth_v[:, 0])
    d_head = np.angle(np.exp(1j * (np.roll(headings, -12) - np.roll(headings, 12)))) / (24.0 * flight.dt)
    return smooth_v, d_head


def race_shot(flight: RaceFlight, i: int, i0: int, smooth_v: np.ndarray, turn_rate: np.ndarray) -> Shot:
    k = (i - i0) % len(smooth_v)
    v = smooth_v[k]
    heading = math.atan2(v[1], v[0])
    fwd = np.array([math.cos(heading), math.sin(heading), 0.16 * v[2] / max(float(np.linalg.norm(v[:2])), 1.0)])
    left = np.array([-math.sin(heading), math.cos(heading), 0.0])
    outside_deg = float(np.clip(-turn_rate[k] * 7.0, -16.0, 16.0)) - 10.0
    look = flight.position[i] + 0.52 * fwd + 0.06 * left + np.array([0.0, 0.0, 0.03])
    return Shot(look, distance=1.34, azimuth=math.degrees(heading) + outside_deg, elevation=-17.0, fovy=46.0)


def build_scene(width: int = 1920, height: int = 1080, terrain_px: int = 3584):
    terrain = make_airfield_terrain(seed=19, arena_rx=26.0, arena_ry=20.0, berm_xy=BERM_XY,
                                    berm_height_m=0.95, texture_px=terrain_px)
    traj, planned_lap, t_start, t_end = plan_circuit(terrain)
    flight = fly_circuit(traj, t_end + 0.35)

    i0 = int(round(t_start / flight.dt))
    i1 = int(round(t_end / flight.dt))
    margin = check_course_clearance(flight, i0, i1)
    if margin <= 0.0:
        raise RuntimeError(f"quadrotor came within rotor reach of a gate post or pylon (clearance {margin:.2f} m)")

    quad_assets, quad_body, visual_source = load_quad_visual(AIRFRAME)
    env_assets, env_geoms, extra_files = build_race_environment(terrain, planned_lap)

    plan_geoms = trail(
        planned_lap - np.array([0.0, 0.0, 0.06]),
        radius=0.010,
        rgb=(0.24, 0.76, 1.00),
        alpha=(0.55, 0.55),
        name="plan_line",
        dash=(2, 2),
    )
    lap_len = float(np.linalg.norm(np.diff(planned_lap, axis=0), axis=1).sum())
    seg_half = 0.55 * (7.2 * TRAIL_HISTORY_S) / TRAIL_COUNT
    flown_mocap = mocap_trail_xml(
        TRAIL_COUNT,
        seg_half_len=seg_half,
        radius=0.0105,
        rgb=(1.00, 0.46, 0.06),
        alpha=(0.04, 0.78),
        prefix="flown_seg",
    )

    xml, files = world_xml(
        terrain,
        env_geoms + plan_geoms,
        quad_body + "\n" + flown_mocap,
        env_assets + quad_assets,
        width,
        height,
        sun=None,
        gain=1.08,
        sky_id=SKY_ID,
        sky_yaw_deg=25.0,
        extent=26.0,
        zfar=90.0,
        shadowclip=2.6,
        haze=0.12,
    )
    files.update(extra_files)
    studio = Studio(xml, files, terrain, width, height)

    lap_pos = flight.position[i0:i1]
    lap_ref = flight.reference[i0:i1]
    banks = [flight.bank_deg(k) for k in range(i0, i1, 4)]
    speeds = np.linalg.norm(flight.velocity[i0:i1], axis=1)
    closure_cm = 100.0 * float(np.linalg.norm(flight.position[i1] - flight.position[i0]))
    stats = {
        "lap_m": lap_len,
        "lap_s": t_end - t_start,
        "v_max": float(speeds.max()),
        "v_mean": float(speeds.mean()),
        "bank_max_deg": float(max(banks)),
        "track_err_m": float(np.linalg.norm(lap_pos - lap_ref, axis=1).max()),
        "clearance_m": margin,
        "closure_cm": closure_cm,
        "visual_source": visual_source,
    }
    return studio, flight, i0, i1, stats


def update_flown_comet(studio: Studio, flight: RaceFlight, i: int) -> None:
    """Update the subtle orange trailing flown-path ribbon behind the quadrotor."""
    hist_steps = int(round(TRAIL_HISTORY_S / flight.dt))
    raw = flight.position[max(0, i - hist_steps):i + 1:2]
    here = flight.position[i]
    keep = raw[np.linalg.norm(raw - here, axis=1) > 0.23]
    if len(keep) >= 2:
        update_mocap_trail(studio, keep, TRAIL_COUNT, prefix="flown_seg")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--still", action="store_true", help="render a 1920x1080 still frame as well")
    parser.add_argument("--stills-only", action="store_true", help="render only the 1920x1080 still frame")
    parser.add_argument("--preview-frames", action="store_true", help="save 4 key inspection frames")
    parser.add_argument("--size", type=parse_size, default=None, help="override clip size WIDTHxHEIGHT")
    parser.add_argument("--fps", type=float, default=None, help="override clip frames per second")
    parser.add_argument("--mp4", type=lambda s: Path(s).resolve(), default=None,
                        help="stream frames straight to ffmpeg and write an H.264 MP4 to this path")
    parser.add_argument("--poster", type=lambda s: Path(s).resolve(), default=None,
                        help="save exact frame 0 as a WebP poster (<250 KB) to this path")
    parser.add_argument("--crf", type=float, default=None,
                        help="single-pass x264 CRF when using --mp4 (omit for 2-pass sized to --max-mb)")
    parser.add_argument("--max-mb", type=float, default=7.8,
                        help="target size cap in MB for 2-pass --mp4 output")
    parser.add_argument("--terrain-px", type=int, default=3584,
                        help="baked ground texture resolution in pixels (default 3584)")
    parser.add_argument("--keep-lossless", type=lambda s: Path(s).resolve(), default=None,
                        help="optional path to keep the streamed lossless intermediate for re-encoding")
    parser.add_argument("--out", type=lambda s: Path(s).resolve(), default=MEDIA)
    args = parser.parse_args()

    clip_size = args.size if args.size is not None else CLIP_SIZE
    clip_fps = args.fps if args.fps is not None else CLIP_FPS

    render_w, render_h = (1920, 1080) if (args.still or args.stills_only) else clip_size
    studio, flight, i0, i1, stats = build_scene(width=render_w, height=render_h, terrain_px=args.terrain_px)
    print(
        f"quad_racing [{stats['visual_source']}]: lap {stats['lap_m']:.1f} m in {stats['lap_s']:.2f} s "
        f"(mean {stats['v_mean']:.1f} m/s, peak {stats['v_max']:.1f} m/s, peak bank {stats['bank_max_deg']:.0f} deg, "
        f"max err {stats['track_err_m']:.3f} m, clearance {stats['clearance_m']:.2f} m, "
        f"loop closure {stats['closure_cm']:.2f} cm)"
    )
    smooth_v, turn_rate = build_periodic_camera(flight, i0, i1)

    # High-bank slalom/gate shot for the hero still
    banks_lap = [flight.bank_deg(k) for k in range(i0, i1)]
    hero_i = i0 + int(np.argmax(banks_lap))
    if args.still or args.stills_only:
        pose_quad(studio, flight, hero_i)
        update_flown_comet(studio, flight, hero_i)
        save_still(studio.render(race_shot(flight, hero_i, i0, smooth_v, turn_rate)), "quad_racing", args.out)
        if args.stills_only:
            return

    if (render_w, render_h) != clip_size:
        studio, flight, i0, i1, _ = build_scene(width=clip_size[0], height=clip_size[1], terrain_px=args.terrain_px)

    lap_s = (i1 - i0) * flight.dt
    n_frames = int(round(lap_s * clip_fps))

    if args.mp4 is not None:
        with FFmpegStreamWriter(
            args.mp4, clip_size[0], clip_size[1], clip_fps,
            crf=args.crf, max_mb=args.max_mb, keep_lossless=args.keep_lossless,
        ) as writer:
            for k in range(n_frames):
                idx = i0 + int(round(k * (i1 - i0) / n_frames))
                pose_quad(studio, flight, idx)
                update_flown_comet(studio, flight, idx)
                img = studio.render(race_shot(flight, idx, i0, smooth_v, turn_rate))
                if img.size != clip_size:
                    img = img.resize(clip_size, Image.LANCZOS)
                if k == 0 and args.poster is not None:
                    save_poster(img, args.poster)
                writer.write(img)
        return

    frames: list[Image.Image] = []
    for k in range(n_frames):
        idx = i0 + int(round(k * (i1 - i0) / n_frames))
        pose_quad(studio, flight, idx)
        update_flown_comet(studio, flight, idx)
        img = studio.render(race_shot(flight, idx, i0, smooth_v, turn_rate))
        if img.size != clip_size:
            img = img.resize(clip_size, Image.LANCZOS)
        if k == 0 and args.poster is not None:
            save_poster(img, args.poster)
        frames.append(img)

    if args.preview_frames:
        prev_dir = REPO / ".local" / "previews"
        prev_dir.mkdir(parents=True, exist_ok=True)
        for q_idx, frac in enumerate((0.0, 0.25, 0.52, 0.78)):
            f_i = int(frac * len(frames)) % len(frames)
            frames[f_i].save(prev_dir / f"quad_racing_f{q_idx}.png")
        print(f"wrote 4 preview frames to {prev_dir}")

    save_clip(frames, "quad_racing_loop", clip_fps, args.out)


if __name__ == "__main__":
    main()
