"""AK W2 Mk1 (240 mm twin-pusher flying wing) carving a 3D alpine figure-8 under L1/TECS.

    python examples/showcase/twin_turn.py

The aircraft flies itself on the 6-DOF MuJoCo fixed-wing backend under L1/TECS
guidance and control allocation around a closed 3D alpine mountain-valley
figure-8: snapping symmetrically between ~64 deg left bank and ~61 deg right
bank with crisp roll reversals over a pine-forested canyon, diving 20+ m into
the glacial lake basin (surging past 21 m/s) and climbing back over the
eastern mountain shoulder. Recording one steady-state periodic lap produces a
true closed-loop clip with no cross-fade. Mass, inertia and aerodynamics in
``twin_1104.yaml`` are design estimates, so this is not a prediction of how the
real aircraft will fly.

Writes ``docs/showcase/twin_turn_loop.webp`` (and ``twin_turn.webp`` with ``--still``).
"""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
from dataclasses import dataclass
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.interpolate import CubicSpline

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from aerial_kit.airframes.fixed_wing import TwinWingAirframe  # noqa: E402
from aerial_kit.airframes.single_wing import load_single_wing_spec  # noqa: E402
from aerial_kit.airframes.single_wing_airframe import SingleWingAirframe  # noqa: E402
from aerial_kit.airframes.twin_wing import load_twin_wing_spec  # noqa: E402
from aerial_kit.controllers.fixed_wing import FixedWingL1TECSController  # noqa: E402
from aerial_kit.controllers.single_wing import SingleWingL1TECSController  # noqa: E402
from aerial_kit.types import ControlTarget, SimState, Waypoint  # noqa: E402
from sim_py.backends.mujoco_fixedwing_backend import MujocoFixedWingBackend  # noqa: E402
from sim_py.backends.mujoco_single_wing_backend import MujocoSingleWingBackend  # noqa: E402

from fetch_assets import model_asset_xml  # noqa: E402
from scenery import Terrain, make_alpine_mountain_terrain, scatter  # noqa: E402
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
    update_mocap_trail,
    world_xml,
)
from wings import (  # noqa: E402
    DT,
    Flight,
    SINGLE_SPEC,
    TWIN_SPEC,
    level_quat,
    pose,
    single_config,
    twin_config,
    vehicle_xml,
)

SEA_LEVEL_M = 5.0
SKY_ID = "qwantani_afternoon_puresky"
CLIP_FPS = 10
CLIP_SIZE = (800, 450)
TRAIL_COUNT = 44
TRAIL_HISTORY_S = 2.2
TRAIL_OFFSET_S = 0.15


@dataclass
class RidgeSlalomCircuit:
    """Closed 3D constant-radius alpine figure-8 tracked monotonically by L1/TECS."""

    samples: np.ndarray         # (M, 3) uniform-parameter samples
    s_grid: np.ndarray          # (M + 1,) cumulative arc-length
    spline: CubicSpline
    length: float
    lead_m: float
    speed_mps: float

    @classmethod
    def build(cls, kind: str = "twin") -> "RidgeSlalomCircuit":
        if kind == "twin":
            radius, center_d, speed, lead = 30.0, 44.0, 18.0, 12.0
            z_base, z_amp = 32.0, 9.0
        else:
            radius, center_d, speed, lead = 44.0, 62.0, 19.5, 22.0
            z_base, z_amp = 46.0, 7.5

        alpha = math.asin(radius / center_d)

        def arc_pts(cx: float, cy: float, a0: float, a1: float, n: int) -> np.ndarray:
            ang = np.linspace(a0, a1, n, endpoint=False)
            return np.column_stack([cx + radius * np.cos(ang), cy + radius * np.sin(ang)])

        def seg_pts(p0: np.ndarray, p1: np.ndarray, n: int) -> np.ndarray:
            t = np.linspace(0.0, 1.0, n, endpoint=False)[:, None]
            return p0 * (1.0 - t) + p1 * t

        p1 = np.array([-center_d + radius * math.sin(alpha), +radius * math.cos(alpha)])
        p2 = np.array([+center_d - radius * math.sin(alpha), -radius * math.cos(alpha)])
        p3 = np.array([+center_d - radius * math.sin(alpha), +radius * math.cos(alpha)])
        p4 = np.array([-center_d + radius * math.sin(alpha), -radius * math.cos(alpha)])

        l_seg = float(np.linalg.norm(p2 - p1))
        l_arc = radius * (math.pi + 2.0 * alpha)
        n_seg = max(24, int(round(l_seg * 1.5)))
        n_arc = max(72, int(round(l_arc * 1.5)))

        xy = np.vstack([
            seg_pts(p1, p2, n_seg),
            arc_pts(+center_d, 0.0, -math.pi / 2 - alpha, +math.pi / 2 + alpha, n_arc),
            seg_pts(p3, p4, n_seg),
            arc_pts(-center_d, 0.0, -math.pi / 2 + alpha, -3.0 * math.pi / 2 - alpha, n_arc),
        ])

        ds0 = np.linalg.norm(np.diff(np.vstack([xy, xy[0:1]]), axis=0), axis=1)
        s0 = np.concatenate([[0.0], np.cumsum(ds0)])
        phi = 2.0 * math.pi * s0[:-1] / float(s0[-1])
        # High eastern mountain lobe (+x, sin(phi) > 0) -> steep diving roll reversal through
        # the pine valley -> low western glacial lake lobe (-x, sin(phi) < 0) -> climb back.
        cz = z_base + z_amp * np.sin(phi)

        pts = np.column_stack([xy, cz])
        ds = np.linalg.norm(np.diff(np.vstack([pts, pts[0:1]]), axis=0), axis=1)
        s_grid = np.concatenate([[0.0], np.cumsum(ds)])
        spline = CubicSpline(s_grid, np.vstack([pts, pts[0:1]]), bc_type="periodic")
        return cls(pts, s_grid, spline, float(s_grid[-1]), lead, speed)

    def nearest_advance(self, s_unwrapped: float, position: np.ndarray) -> float:
        """Advance ``s_unwrapped`` monotonically along the closed loop toward ``position``."""
        L = self.length
        s_mod = s_unwrapped % L
        deltas = ((self.s_grid[:-1] - s_mod + 0.5 * L) % L) - 0.5 * L
        cand = np.flatnonzero((deltas > -12.0) & (deltas < 26.0))
        d2 = np.sum((self.samples[cand] - position) ** 2, axis=1)
        best_ds = float(deltas[cand[int(np.argmin(d2))]])
        return s_unwrapped + max(0.0, best_ds)


def fly_slalom(kind: str, circuit: RidgeSlalomCircuit, laps: float = 2.45) -> tuple[Flight, int, int]:
    """Fly ``kind`` ("twin" or "single") for ``laps`` around ``circuit`` and return steady Lap 2."""
    import mujoco

    speed = circuit.speed_mps
    tan0 = circuit.spline(0.0, 1)
    heading0 = math.atan2(tan0[1], tan0[0])
    start_pos = circuit.spline(0.0)

    if kind == "twin":
        spec = load_twin_wing_spec(TWIN_SPEC)
        backend, controller = MujocoFixedWingBackend(), FixedWingL1TECSController()
        cfg = twin_config(speed)
        cfg["controller"]["l1_tecs"].update({
            "l1_distance_m": circuit.lead_m,
            "max_bank_rad": math.radians(60.0),
            "max_pitch_rad": math.radians(24.0),
        })
        cfg["simulation"] = {"mujoco": {"airframe_spec": str(TWIN_SPEC), "timestep": 0.002}}
        airframe = TwinWingAirframe(
            mass_kg=spec.total_mass_kg,
            cruise_airspeed_mps=speed,
            min_airspeed_mps=12.0,
            max_thrust_n=float(spec.propulsion["max_thrust_n"]),
            max_elevon_rad=spec.max_elevon_rad,
            motor_separation_m=spec.motor_separation_m,
        )
        params = spec.fixed_wing_params()
        alpha = (params.mass_kg * 9.81 / (0.5 * 1.225 * speed ** 2 * params.wing_area_m2)
                 - params.cl0) / params.cl_alpha
        prop_names = ("left_prop_joint", "right_prop_joint")
    else:
        spec = load_single_wing_spec(SINGLE_SPEC)
        backend, controller = MujocoSingleWingBackend(), SingleWingL1TECSController()
        cfg = single_config(speed)
        cfg["controller"]["l1_tecs"].update({
            "l1_distance_m": circuit.lead_m,
        })
        cfg["simulation"] = {
            "mujoco": {"timestep": 0.002},
            "singlewing": {"airframe_spec": str(SINGLE_SPEC)},
        }
        airframe = SingleWingAirframe(spec=spec, cruise_airspeed_mps=speed)
        alpha = airframe.dynamics.compute_trim_detailed(speed)["alpha_rad"]
        prop_names = ("prop_joint",)

    vel0 = speed * tan0 / np.linalg.norm(tan0)
    backend.reset(
        SimState(position=start_pos, velocity=vel0, attitude_quat=level_quat(heading0, alpha)),
        {},
        cfg,
    )

    def adr(name: str) -> int:
        jid = mujoco.mj_name2id(backend.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return int(backend.model.jnt_qposadr[jid])

    elevon_adr = [adr("left_elevon_joint"), adr("right_elevon_joint")]
    prop_adr = [adr(n) for n in prop_names]

    max_steps = int(round((laps * circuit.length / (0.68 * speed)) / DT))
    s_cur = 0.0
    s_hist: list[float] = []
    rows = []
    target_s_end = laps * circuit.length

    for _ in range(max_steps):
        st = backend.state()
        s_cur = circuit.nearest_advance(s_cur, st.position)
        tgt = circuit.spline((s_cur + circuit.lead_m) % circuit.length)
        out = controller.compute(st, Waypoint(position=tgt), cfg)
        cmd = airframe.allocate(out.wrench, st)
        qpos = backend.data.qpos
        rows.append((
            st.position.copy(),
            st.attitude_quat.copy(),
            qpos[elevon_adr].copy(),
            qpos[prop_adr].copy(),
            st.airspeed_mps,
            tgt.copy(),
        ))
        s_hist.append(s_cur)
        backend.step(ControlTarget(accel_cmd=np.zeros(3), metadata={"actuator_cmd": cmd}), DT)
        if s_cur >= target_s_end:
            break

    s_arr = np.asarray(s_hist, float)
    L = circuit.length
    if s_arr[-1] < 2.22 * L:
        raise RuntimeError(f"wing did not complete steady-state lap ({s_arr[-1] / L:.2f} laps)")
    i0 = int(np.searchsorted(s_arr, 1.20 * L))
    i1 = int(np.searchsorted(s_arr, 2.20 * L))
    cols = [np.array(c) for c in zip(*rows)]
    return Flight(DT, *cols), i0, i1


# ------------------------------------------------------------ Alpine Scenery
def _planned_and_trail_xml(planned_pts: np.ndarray) -> tuple[list[str], str]:
    """Dynamic mocap orange flown comet trail behind the wing (no lens-clipping static line)."""
    _ = planned_pts
    # 2.2 s at ~18 m/s = ~40 m ribbon across 44 segments -> seg_half_len ~ 0.46 m
    comet_bodies = mocap_trail_xml(
        TRAIL_COUNT,
        seg_half_len=0.46,
        radius=0.024,
        rgb=(0.98, 0.44, 0.10),
        alpha=(0.03, 0.72),
        prefix="wcomet",
    )
    return [], comet_bodies


def build_coastal_scenery(terrain: Terrain, flight_xyz: np.ndarray) -> tuple[list[str], list[str]]:
    """Build dense alpine conifer forest, glacial mountain lake, and granite boulders.

    Name kept as ``build_coastal_scenery`` for backwards compatibility with existing smoke tests.
    Accepts either (N, 2) or (N, 3) flight points.
    """
    rng = np.random.default_rng(43)
    assets: list[str] = [
        '<material name="alpine_water" rgba="0.04 0.20 0.31 0.96" specular="0.04" shininess="0.06" '
        'roughness="0.88" reflectance="0.0"/>',
    ]

    boulder_xml, has_boulder = model_asset_xml("boulder_01", "cc0_boulder", scale=1.65)
    assets.extend(boulder_xml)

    geoms: list[str] = [
        # Glacial mountain lake nestled in the low western canyon basin
        f'<geom name="alpine_lake" type="box" pos="-44.0 -2.0 {SEA_LEVEL_M - 0.04:.3f}" '
        'size="95.0 72.0 0.04" '
        'material="alpine_water" contype="0" conaffinity="0" group="1"/>',
    ]

    # Granite boulders scattered along the eastern ridge shoulder, gorge crossing, and lake shore
    boulder_spots = [
        (44.0, 2.0), (54.0, 14.0), (36.0, -14.0), (62.0, -8.0),
        (14.0, 16.0), (10.0, -18.0), (-8.0, 18.0), (-14.0, -20.0),
        (-28.0, 22.0), (-64.0, 18.0), (-66.0, -16.0), (-26.0, -24.0),
        (28.0, 24.0), (76.0, 16.0), (-78.0, 4.0), (0.0, 28.0),
    ]
    for k, (bx, by) in enumerate(boulder_spots):
        bz = terrain.height_at(bx, by) - 0.16
        if bz < SEA_LEVEL_M - 0.2:
            continue
        q = float(rng.uniform(0.0, math.pi))
        quat = f"{math.cos(q):.4f} 0 0 {math.sin(q):.4f}"
        if has_boulder:
            geoms.append(
                f'<geom name="alpine_boulder_{k}" type="mesh" mesh="cc0_boulder_mesh" '
                f'pos="{bx:.2f} {by:.2f} {bz:.2f}" quat="{quat}" material="cc0_boulder_mat" '
                'contype="0" conaffinity="0" group="1"/>'
            )
        else:
            geoms.append(
                f'<geom name="alpine_boulder_{k}" type="mesh" mesh="rock{k % 3}" '
                f'pos="{bx:.2f} {by:.2f} {bz + 0.15:.2f}" quat="{quat}" material="rock" '
                'contype="0" conaffinity="0" group="1"/>'
            )

    sub = flight_xyz[::6]
    has_z = sub.ndim == 2 and sub.shape[1] >= 3

    def keep_clear(x: float, y: float) -> bool:
        gz = terrain.height_at(x, y)
        if gz < SEA_LEVEL_M + 0.6:
            return True
        if has_z:
            # Keep trees well clear of the 3D flight tube (allowing dense pines right underneath high passes!)
            d_xy = np.hypot(sub[:, 0] - x, sub[:, 1] - y)
            near = d_xy < 10.5
            if np.any(near):
                min_clearance_z = float(np.min(sub[near, 2] - (gz + 8.5)))
                if min_clearance_z < 3.5:
                    return True
            return False
        d_track = float(np.min(np.hypot(sub[:, 0] - x, sub[:, 1] - y)))
        return d_track < 9.5

    geoms.extend(
        scatter(
            terrain,
            seed=47,
            keep_clear=keep_clear,
            count=680,
            rocks=90,
            inner_m=2.0,
            outer_m=265.0,
            min_elev_m=SEA_LEVEL_M + 0.7,
            max_elev_m=46.0,
        )
    )
    return assets, geoms


def build_periodic_wing_camera(flight: Flight, i0: int, i1: int) -> tuple[np.ndarray, np.ndarray]:
    """Periodic smoothed travel vector and bank angle over the closed lap [i0, i1)."""
    pos = flight.position[i0:i1]
    vel = (np.roll(pos, -1, axis=0) - np.roll(pos, 1, axis=0)) / (2.0 * flight.dt)
    banks = np.array([flight.bank_deg(k) for k in range(i0, i1)], float)

    win = max(5, int(round(0.65 / flight.dt)))
    idx = np.arange(-win, win + 1)
    weights = np.exp(-0.5 * (idx / (0.42 * win)) ** 2)
    weights /= weights.sum()

    smooth_v = np.zeros_like(vel)
    smooth_bank = np.zeros_like(banks)
    for shift, w in zip(idx, weights):
        smooth_v += w * np.roll(vel, -int(shift), axis=0)
        smooth_bank += w * np.roll(banks, -int(shift))
    return smooth_v, smooth_bank


def frame_sample_index(k: int, n_frames: int, i0: int, i1: int) -> float:
    """Exact fractional sample index for frame ``k`` of a periodic ``n_frames`` loop."""
    return i0 + k * (i1 - i0) / n_frames


def sample_periodic_array(values: np.ndarray, rel_index: float) -> np.ndarray | float:
    """Linearly interpolate a periodic sequence ``values`` at fractional index ``rel_index``."""
    f = float(rel_index)
    if not math.isfinite(f):
        raise ValueError(f"rel_index must be finite, got {rel_index}")
    n = len(values)
    wrapped = f % n
    idx0 = int(math.floor(wrapped))
    alpha = wrapped - idx0
    if idx0 >= n or alpha >= 1.0:
        idx0 = (idx0 + 1) % n
        alpha = 0.0
    if alpha == 0.0:
        return values[idx0].copy() if values.ndim > 1 else float(values[idx0])
    idx1 = (idx0 + 1) % n
    out = (1.0 - alpha) * values[idx0] + alpha * values[idx1]
    return out if values.ndim > 1 else float(out)


def wing_shot(flight: Flight, i: int | float, i0: int, smooth_v: np.ndarray,
              smooth_bank: np.ndarray, kind: str) -> Shot:
    """Wide cinematic chase camera showcasing the wing's upper planform across banked reversals."""
    rel = float(i) - i0
    v = sample_periodic_array(smooth_v, rel)
    bank = float(sample_periodic_array(smooth_bank, rel))
    pos = flight.sample(i, loop=(i0, i0 + len(smooth_v))).position
    horiz = max(1e-3, math.hypot(v[0], v[1]))
    heading = math.atan2(v[1], v[0])
    climb_deg = math.degrees(math.atan2(v[2], horiz))
    # Swing smoothly to the upper/outside of each banked turn so the grey/orange wing planform
    # stays brightly visible against the alpine pines and mountain peaks on BOTH left and right turns.
    az_offset = float(np.clip(0.36 * bank, -24.0, 24.0))
    elev = float(np.clip(-18.5 + 0.35 * climb_deg, -25.0, -11.0))
    dist = 0.84 if kind == "twin" else 1.24
    fwd = np.array([math.cos(heading), math.sin(heading), 0.0])
    look = pos + (0.11 if kind == "twin" else 0.15) * fwd
    return Shot(look, distance=dist, azimuth=math.degrees(heading) + az_offset, elevation=elev, fovy=50.0)


def update_wing_trail(studio: Studio, flight: Flight, i: int | float,
                      i0: int | None = None, i1: int | None = None) -> None:
    """Update the dynamic mocap orange comet trail aft of the wing (oldest -> newest)."""
    import mujoco

    loop = (i0, i1) if (i0 is not None and i1 is not None and i1 > i0) else None
    step_span = TRAIL_HISTORY_S / flight.dt
    offset_steps = TRAIL_OFFSET_S / flight.dt

    # Oldest -> newest, ending offset_steps behind the wing so the trail never clips the camera
    pts = np.array([
        flight.sample(
            float(i) - offset_steps - (TRAIL_COUNT - k) * step_span / TRAIL_COUNT,
            loop=loop,
        ).position
        for k in range(TRAIL_COUNT + 1)
    ])
    update_mocap_trail(studio, pts, TRAIL_COUNT, prefix="wcomet")
    mujoco.mj_forward(studio.model, studio.data)


def build_scene(kind: str = "twin", width: int = 1920, height: int = 1080, terrain_px: int = 3584):
    terrain = make_alpine_mountain_terrain(seed=41, water_level_m=SEA_LEVEL_M, texture_px=terrain_px)
    circuit = RidgeSlalomCircuit.build(kind)
    flight, i0, i1 = fly_slalom(kind, circuit)

    lap_pos = flight.position[i0:i1]
    agls = [p[2] - max(SEA_LEVEL_M, terrain.height_at(float(p[0]), float(p[1]))) for p in lap_pos[::3]]
    if min(agls) < 2.0:
        raise RuntimeError(f"wing came too close to terrain/water (min AGL {min(agls):.2f} m)")

    wing_assets, wing_body = vehicle_xml(kind)
    scenery_assets, scenery_geoms = build_coastal_scenery(terrain, lap_pos)
    plan_geoms, comet_bodies = _planned_and_trail_xml(circuit.samples)

    xml, files = world_xml(
        terrain,
        scenery_geoms + plan_geoms,
        wing_body + "\n" + comet_bodies,
        wing_assets + scenery_assets,
        width,
        height,
        sun=None,
        gain=1.08,
        sky_id=SKY_ID,
        sky_yaw_deg=125.0,
        extent=48.0,
        zfar=130.0,
        shadowclip=2.8,
        haze=0.16,
        haze_rgb=(0.76, 0.80, 0.86),
    )
    studio = Studio(xml, files, terrain, width, height)

    banks = [flight.bank_deg(k) for k in range(i0, i1)]
    closure_cm = 100.0 * float(np.linalg.norm(flight.position[i1] - flight.position[i0]))
    stats = {
        "kind": kind,
        "lap_m": circuit.length,
        "lap_s": (i1 - i0) * flight.dt,
        "v_min": float(flight.airspeed[i0:i1].min()),
        "v_max": float(flight.airspeed[i0:i1].max()),
        "bank_min_deg": float(min(banks)),
        "bank_max_deg": float(max(banks)),
        "agl_min_m": float(min(agls)),
        "agl_max_m": float(max(agls)),
        "z_min_m": float(lap_pos[:, 2].min()),
        "z_max_m": float(lap_pos[:, 2].max()),
        "closure_cm": closure_cm,
    }
    return studio, flight, i0, i1, stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--wing", choices=("twin", "single"), default="twin")
    parser.add_argument("--still", action="store_true", help="render a 1920x1080 still frame as well")
    parser.add_argument("--stills-only", action="store_true", help="render only the 1920x1080 still frame")
    parser.add_argument("--preview-frames", action="store_true", help="save 6 key inspection frames")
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
    studio, flight, i0, i1, stats = build_scene(
        kind=args.wing, width=render_w, height=render_h, terrain_px=args.terrain_px
    )
    print(
        f"twin_turn [{stats['kind']}]: alpine fig-8 {stats['lap_m']:.1f} m in {stats['lap_s']:.2f} s "
        f"(airspeed {stats['v_min']:.1f}..{stats['v_max']:.1f} m/s, "
        f"bank {stats['bank_min_deg']:+.1f}..{stats['bank_max_deg']:+.1f} deg, "
        f"z {stats['z_min_m']:.1f}..{stats['z_max_m']:.1f} m, "
        f"AGL {stats['agl_min_m']:.1f}..{stats['agl_max_m']:.1f} m, "
        f"loop closure {stats['closure_cm']:.2f} cm)"
    )
    smooth_v, smooth_bank = build_periodic_wing_camera(flight, i0, i1)

    hero_i = i0 + int(0.18 * (i1 - i0))
    if args.still or args.stills_only:
        pose(studio, flight, hero_i, args.wing)
        update_wing_trail(studio, flight, hero_i, i0, i1)
        save_still(studio.render(wing_shot(flight, hero_i, i0, smooth_v, smooth_bank, args.wing)),
                   "twin_turn", args.out)
        if args.stills_only:
            return

    if (render_w, render_h) != clip_size:
        studio, flight, i0, i1, _ = build_scene(
            kind=args.wing, width=clip_size[0], height=clip_size[1], terrain_px=args.terrain_px
        )

    lap_s = (i1 - i0) * flight.dt
    n_frames = int(round(lap_s * clip_fps))

    if args.mp4 is not None:
        with FFmpegStreamWriter(
            args.mp4, clip_size[0], clip_size[1], clip_fps,
            crf=args.crf, max_mb=args.max_mb, keep_lossless=args.keep_lossless,
        ) as writer:
            for k in range(n_frames):
                f_idx = frame_sample_index(k, n_frames, i0, i1)
                pose(studio, flight, f_idx, args.wing, loop=(i0, i1))
                update_wing_trail(studio, flight, f_idx, i0, i1)
                img = studio.render(wing_shot(flight, f_idx, i0, smooth_v, smooth_bank, args.wing))
                if img.size != clip_size:
                    img = img.resize(clip_size, Image.LANCZOS)
                if k == 0 and args.poster is not None:
                    save_poster(img, args.poster)
                writer.write(img)
        return

    frames: list[Image.Image] = []
    for k in range(n_frames):
        f_idx = frame_sample_index(k, n_frames, i0, i1)
        pose(studio, flight, f_idx, args.wing, loop=(i0, i1))
        update_wing_trail(studio, flight, f_idx, i0, i1)
        img = studio.render(wing_shot(flight, f_idx, i0, smooth_v, smooth_bank, args.wing))
        if img.size != clip_size:
            img = img.resize(clip_size, Image.LANCZOS)
        if k == 0 and args.poster is not None:
            save_poster(img, args.poster)
        frames.append(img)

    if args.preview_frames:
        prev_dir = REPO / ".local" / "previews"
        prev_dir.mkdir(parents=True, exist_ok=True)
        for q_idx, frac in enumerate((0.0, 0.17, 0.34, 0.50, 0.67, 0.84)):
            f_i = int(frac * len(frames)) % len(frames)
            frames[f_i].save(prev_dir / f"alpine_wing_f{q_idx}.png")
        print(f"wrote 6 preview frames to {prev_dir}")

    save_clip(frames, "twin_turn_loop", clip_fps, args.out)


if __name__ == "__main__":
    main()
