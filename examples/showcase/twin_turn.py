"""The CAD AK W2 Mk1 twin-pusher flying wing carving a coastal dive-and-climb slalom with L1/TECS.

    python examples/showcase/twin_turn.py

The aircraft flies itself on the 6-DOF MuJoCo fixed-wing backend under L1/TECS
guidance and control allocation around a dramatic closed coastal circuit:
cresting the headland ridge, diving toward the turquoise cove, skimming low
past the channel buoy in a high-bank (~60 deg) S-reversal, then pulling up into
a climbing Chandelle back over the ridge. Recording one steady-state periodic
lap produces a true closed-loop clip with no cross-fade. Mass, inertia and
aerodynamics in ``twin_1104.yaml`` are design estimates, so this is not a
prediction of how the real aircraft will fly.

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
from scenery import Terrain, make_coastal_valley_terrain, scatter  # noqa: E402
from studio import (  # noqa: E402
    MEDIA,
    Shot,
    Studio,
    save_clip,
    save_still,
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

SEA_LEVEL_M = 3.2
SKY_ID = "kloofendal_48d_partly_cloudy_puresky"
CLIP_FPS = 14
CLIP_SIZE = (960, 540)
TRAIL_COUNT = 46
TRAIL_HISTORY_S = 2.1


@dataclass
class RidgeSlalomCircuit:
    """Closed 3D coastal ridge-dive, low cove buzz, and Chandelle climb circuit."""

    samples: np.ndarray         # (M, 3) uniform-parameter samples
    s_grid: np.ndarray          # (M + 1,) cumulative arc-length
    spline: CubicSpline
    length: float
    lead_m: float
    speed_mps: float

    @classmethod
    def build(cls, kind: str = "twin") -> "RidgeSlalomCircuit":
        th = np.linspace(0.0, 2.0 * math.pi, 420, endpoint=False)
        if kind == "twin":
            r0, amp, squash, speed, lead = 45.0, 14.0, 0.92, 17.0, 13.0
            z_base, z_amp = 20.5, 8.0
        else:
            r0, amp, squash, speed, lead = 58.0, 15.0, 0.92, 19.2, 19.0
            z_base, z_amp = 23.0, 6.5

        # Concave pinched-peanut loop oriented along the NE headland -> SW cove axis (34 deg):
        # th ~ 0 crests high over the NE headland (+x, +y), th ~ pi dives low over the SW cove (-x, -y),
        # with crisp concave S-turn pinch reversals at th ~ pi/2 and 3*pi/2.
        r = r0 - amp * np.cos(2.0 * th)
        ux, uy = r * np.cos(th), squash * r * np.sin(th)
        rot = math.radians(34.0)
        cx = ux * math.cos(rot) - uy * math.sin(rot) - 1.5
        cy = ux * math.sin(rot) + uy * math.cos(rot) + 1.5
        # High crest (~28.5 m) over NE headland -> steep dive down to ~9.5 m MSL (~4.1 m AGL)
        # over the SW turquoise cove & channel buoy -> steep Chandelle climb back over the ridge.
        cz = z_base + z_amp * np.cos(th - 0.15)

        pts = np.column_stack([cx, cy, cz])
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
        cfg["controller"]["l1_tecs"]["l1_distance_m"] = circuit.lead_m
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


# ------------------------------------------------------------ Coastal Landmarks
def _windsock_station_xml(x: float, y: float, terrain: Terrain) -> list[str]:
    """Aviation windsock mast + segmented orange/white cone + telemetry box on the ridge crest."""
    z0 = terrain.height_at(x, y) - 0.04
    geoms = [
        f'<geom name="ws_pad" type="cylinder" pos="{x:.2f} {y:.2f} {z0 + 0.08:.2f}" '
        'size="0.65 0.08" material="beacon_white" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="ws_box" type="box" pos="{x - 0.36:.2f} {y + 0.22:.2f} {z0 + 0.36:.2f}" '
        'size="0.22 0.18 0.22" material="beacon_white" contype="0" conaffinity="0" group="1"/>',
    ]
    for b in range(6):
        zb = z0 + 0.15 + (b + 0.5) * 0.78
        mat = "beacon_red" if b % 2 else "beacon_white"
        geoms.append(
            f'<geom name="ws_mast_{b}" type="cylinder" pos="{x:.2f} {y:.2f} {zb:.2f}" '
            f'size="0.055 0.39" material="{mat}" contype="0" conaffinity="0" group="1"/>'
        )
    top_z = z0 + 4.85
    breeze = np.array([0.82, 0.54, -0.14])
    breeze /= np.linalg.norm(breeze)
    for k in range(5):
        p_a = np.array([x, y, top_z]) + (0.12 + k * 0.34) * breeze
        p_b = np.array([x, y, top_z]) + (0.12 + (k + 1) * 0.34) * breeze
        r_seg = 0.22 * (1.0 - 0.13 * k)
        mat = "sock_orange" if k % 2 == 0 else "beacon_white"
        geoms.append(
            f'<geom name="ws_cone_{k}" type="capsule" '
            f'fromto="{p_a[0]:.3f} {p_a[1]:.3f} {p_a[2]:.3f} {p_b[0]:.3f} {p_b[1]:.3f} {p_b[2]:.3f}" '
            f'size="{r_seg:.3f}" material="{mat}" contype="0" conaffinity="0" group="1"/>'
        )
    return geoms


def _channel_buoy_xml(x: float, y: float) -> list[str]:
    """Floating red/white maritime channel marker buoy in the coastal bay."""
    z = SEA_LEVEL_M
    return [
        f'<geom name="buoy_ring" type="cylinder" pos="{x:.2f} {y:.2f} {z + 0.12:.2f}" '
        'size="0.85 0.16" material="beacon_red" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="buoy_waist" type="cylinder" pos="{x:.2f} {y:.2f} {z + 0.52:.2f}" '
        'size="0.46 0.28" material="beacon_white" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="buoy_tower" type="cylinder" pos="{x:.2f} {y:.2f} {z + 1.15:.2f}" '
        'size="0.18 0.42" material="beacon_red" contype="0" conaffinity="0" group="1"/>',
        f'<geom name="buoy_lamp" type="sphere" pos="{x:.2f} {y:.2f} {z + 1.72:.2f}" '
        'size="0.16" material="buoy_light" contype="0" conaffinity="0" group="1"/>',
    ]


def build_coastal_scenery(terrain: Terrain, flight_xy: np.ndarray) -> tuple[list[str], list[str]]:
    rng = np.random.default_rng(31)
    assets: list[str] = [
        '<material name="bay_water" rgba="0.04 0.22 0.33 1.0" specular="0.05" shininess="0.08" '
        'roughness="0.86" reflectance="0.0"/>',
        '<material name="beacon_red" rgba="0.84 0.15 0.11 1" specular="0.30" roughness="0.58"/>',
        '<material name="beacon_white" rgba="0.93 0.94 0.95 1" specular="0.32" roughness="0.55"/>',
        '<material name="sock_orange" rgba="0.96 0.38 0.07 1" specular="0.22" roughness="0.65"/>',
        '<material name="buoy_light" rgba="1.0 0.85 0.30 1" emission="0.85" specular="0.9" roughness="0.15"/>',
    ]

    boulder_xml, has_boulder = model_asset_xml("boulder_01", "cc0_boulder", scale=1.35)
    assets.extend(boulder_xml)

    geoms: list[str] = [
        f'<geom name="sea_surface" type="box" pos="0 0 {SEA_LEVEL_M - 0.04:.3f}" '
        'size="3200.0 3200.0 0.04" '
        'material="bay_water" contype="0" conaffinity="0" group="1"/>',
        *_windsock_station_xml(34.0, 26.0, terrain),
        *_channel_buoy_xml(-30.0, -22.0),
    ]

    boulder_spots = [
        (26.0, 18.0), (38.0, 14.0), (18.0, 31.0), (-8.0, 18.0),
        (-22.0, 8.0), (10.0, -8.0), (24.0, -4.0), (-42.0, 14.0),
        (46.0, 32.0), (6.0, 34.0), (-16.0, 26.0), (30.0, -16.0),
    ]
    for k, (bx, by) in enumerate(boulder_spots):
        bz = terrain.height_at(bx, by) - 0.14
        if bz < SEA_LEVEL_M - 0.3:
            continue
        q = float(rng.uniform(0.0, math.pi))
        quat = f"{math.cos(q):.4f} 0 0 {math.sin(q):.4f}"
        if has_boulder:
            geoms.append(
                f'<geom name="ridge_boulder_{k}" type="mesh" mesh="cc0_boulder_mesh" '
                f'pos="{bx:.2f} {by:.2f} {bz:.2f}" quat="{quat}" material="cc0_boulder_mat" '
                'contype="0" conaffinity="0" group="1"/>'
            )
        else:
            geoms.append(
                f'<geom name="ridge_boulder_{k}" type="mesh" mesh="rock{k % 3}" '
                f'pos="{bx:.2f} {by:.2f} {bz + 0.12:.2f}" quat="{quat}" material="rock" '
                'contype="0" conaffinity="0" group="1"/>'
            )

    sub_xy = flight_xy[::6]

    def keep_clear(x: float, y: float) -> bool:
        if math.hypot(x - 34.0, y - 26.0) < 9.0:
            return True
        d_track = float(np.min(np.hypot(sub_xy[:, 0] - x, sub_xy[:, 1] - y)))
        return d_track < 9.5

    geoms.extend(
        scatter(
            terrain,
            seed=29,
            keep_clear=keep_clear,
            count=430,
            rocks=65,
            inner_m=10.0,
            outer_m=235.0,
            min_elev_m=SEA_LEVEL_M + 1.8,
            max_elev_m=36.0,
        )
    )
    return assets, geoms


def build_periodic_wing_camera(flight: Flight, i0: int, i1: int) -> tuple[np.ndarray, np.ndarray]:
    """Periodic smoothed travel vector and bank angle over the closed lap [i0, i1)."""
    pos = flight.position[i0:i1]
    vel = (np.roll(pos, -1, axis=0) - np.roll(pos, 1, axis=0)) / (2.0 * flight.dt)
    banks = np.array([flight.bank_deg(k) for k in range(i0, i1)], float)

    win = max(5, int(round(0.75 / flight.dt)))
    idx = np.arange(-win, win + 1)
    weights = np.exp(-0.5 * (idx / (0.42 * win)) ** 2)
    weights /= weights.sum()

    smooth_v = np.zeros_like(vel)
    smooth_bank = np.zeros_like(banks)
    for shift, w in zip(idx, weights):
        smooth_v += w * np.roll(vel, -int(shift), axis=0)
        smooth_bank += w * np.roll(banks, -int(shift))
    return smooth_v, smooth_bank


def wing_shot(flight: Flight, i: int, i0: int, smooth_v: np.ndarray,
              smooth_bank: np.ndarray, kind: str) -> Shot:
    """Dynamic chase camera swinging with the wing's bank reversals, dives, and climbs."""
    k = (i - i0) % len(smooth_v)
    v = smooth_v[k]
    horiz = max(1e-3, math.hypot(v[0], v[1]))
    heading = math.atan2(v[1], v[0])
    climb_deg = math.degrees(math.atan2(v[2], horiz))
    az_offset = float(np.clip(0.32 * smooth_bank[k], -18.0, 18.0)) - 15.0
    elev = float(np.clip(-18.5 + 0.55 * climb_deg, -28.0, -9.0))
    dist = 0.76 if kind == "twin" else 1.16
    fwd = np.array([math.cos(heading), math.sin(heading), 0.0])
    look = flight.position[i] + (0.10 if kind == "twin" else 0.15) * fwd
    return Shot(look, distance=dist, azimuth=math.degrees(heading) + az_offset, elevation=elev, fovy=44.0)


def update_wing_trail(studio: Studio, flight: Flight, i: int) -> None:
    """No-op kept for caller compatibility; wing renders cleanly without a lens-clipping trail."""
    _ = (studio, flight, i)


def build_scene(kind: str = "twin", width: int = 1920, height: int = 1080):
    terrain = make_coastal_valley_terrain(seed=23, sea_level_m=SEA_LEVEL_M)
    circuit = RidgeSlalomCircuit.build(kind)
    flight, i0, i1 = fly_slalom(kind, circuit)

    lap_pos = flight.position[i0:i1]
    agls = [p[2] - max(SEA_LEVEL_M, terrain.height_at(float(p[0]), float(p[1]))) for p in lap_pos[::3]]
    if min(agls) < 1.5:
        raise RuntimeError(f"wing came too close to terrain/water (min AGL {min(agls):.2f} m)")

    wing_assets, wing_body = vehicle_xml(kind)
    coast_assets, coast_geoms = build_coastal_scenery(terrain, lap_pos[:, :2])

    xml, files = world_xml(
        terrain,
        coast_geoms,
        wing_body,
        wing_assets + coast_assets,
        width,
        height,
        sun=None,
        gain=1.06,
        sky_id=SKY_ID,
        sky_yaw_deg=155.0,
        extent=34.0,
        zfar=95.0,
        shadowclip=2.6,
        haze=0.14,
        haze_rgb=(0.74, 0.79, 0.86),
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
        "closure_cm": closure_cm,
    }
    return studio, flight, i0, i1, stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--wing", choices=("twin", "single"), default="twin")
    parser.add_argument("--still", action="store_true", help="render a 1920x1080 still frame as well")
    parser.add_argument("--stills-only", action="store_true", help="render only the 1920x1080 still frame")
    parser.add_argument("--preview-frames", action="store_true", help="save 4 key inspection frames")
    parser.add_argument("--out", type=lambda s: Path(s).resolve(), default=MEDIA)
    args = parser.parse_args()

    render_w, render_h = (1920, 1080) if (args.still or args.stills_only) else CLIP_SIZE
    studio, flight, i0, i1, stats = build_scene(kind=args.wing, width=render_w, height=render_h)
    print(
        f"twin_turn [{stats['kind']}]: circuit {stats['lap_m']:.1f} m in {stats['lap_s']:.2f} s "
        f"(airspeed {stats['v_min']:.1f}..{stats['v_max']:.1f} m/s, "
        f"bank {stats['bank_min_deg']:+.1f}..{stats['bank_max_deg']:+.1f} deg, "
        f"AGL {stats['agl_min_m']:.1f}..{stats['agl_max_m']:.1f} m, "
        f"loop closure {stats['closure_cm']:.2f} cm)"
    )
    smooth_v, smooth_bank = build_periodic_wing_camera(flight, i0, i1)

    hero_i = i0 + int(0.18 * (i1 - i0))
    if args.still or args.stills_only:
        pose(studio, flight, hero_i, args.wing)
        update_wing_trail(studio, flight, hero_i)
        save_still(studio.render(wing_shot(flight, hero_i, i0, smooth_v, smooth_bank, args.wing)),
                   "twin_turn", args.out)
        if args.stills_only:
            return

    if (render_w, render_h) != CLIP_SIZE:
        studio, flight, i0, i1, _ = build_scene(kind=args.wing, width=CLIP_SIZE[0], height=CLIP_SIZE[1])

    lap_s = (i1 - i0) * flight.dt
    n_frames = int(round(lap_s * CLIP_FPS))
    frames: list[Image.Image] = []
    for k in range(n_frames):
        idx = i0 + int(round(k * (i1 - i0) / n_frames))
        pose(studio, flight, idx, args.wing)
        update_wing_trail(studio, flight, idx)
        img = studio.render(wing_shot(flight, idx, i0, smooth_v, smooth_bank, args.wing))
        if img.size != CLIP_SIZE:
            img = img.resize(CLIP_SIZE, Image.LANCZOS)
        frames.append(img)

    if args.preview_frames:
        prev_dir = REPO / ".local" / "previews"
        prev_dir.mkdir(parents=True, exist_ok=True)
        for q_idx, frac in enumerate((0.0, 0.25, 0.50, 0.75)):
            f_i = int(frac * len(frames)) % len(frames)
            frames[f_i].save(prev_dir / f"twin_turn_f{q_idx}.png")
        print(f"wrote 4 preview frames to {prev_dir}")

    save_clip(frames, "twin_turn_loop", CLIP_FPS, args.out)


if __name__ == "__main__":
    main()
