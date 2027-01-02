# MuJoCo showcase

The flight clips in the root README. Each script simulates a closed-loop flight
on a 6-DOF MuJoCo backend and renders it off-screen: the render model is posed
directly from simulated joint states, and nothing animates a vehicle along a
scripted spline.

```bash
pip install -r examples/showcase/requirements.txt
```

Download and prepare the curated CC0 environment assets (Poly Haven HDRI
skyboxes, PBR track/terrain textures, and photogrammetry props) into
gitignored `.local/assets/showcase/`:

```bash
python examples/showcase/fetch_assets.py
python examples/showcase/fetch_assets.py --verify
```

Render the two flagship looping showcase clips (`docs/showcase/`):

```bash
python examples/showcase/twin_turn.py
python examples/showcase/quad_racing.py
```

Additional showcase scenes (`single_climb.py`, `forest_flight.py`) use the same
rendering pipeline:

| Script | Vehicle and closed-loop stack | Output |
| --- | --- | --- |
| `twin_turn.py` | **AK W2 Mk1** (240 mm twin-pusher CAD wing; `--wing single` for **AK W1 Mk1** 434 mm single wing), L1/TECS 3D alpine mountain-forest figure-8 with symmetric ±60° left/right bank reversals and 21 m canyon dive | `twin_turn_loop.webp` (`--still` adds `twin_turn.webp`) |
| `quad_racing.py` | **AK Q5 Mk1** (5" deadcat FPV quad, `dc5` CAD visual mesh, `fpv_quad_5in` physics), A* gate/slalom route, 3-lap periodic minimum-snap trajectory, nonlinear MPC (NMPC) control | `quad_racing_loop.webp` (`--still` adds `quad_racing.webp`) |
| `single_climb.py` | **AK W1 Mk1** (434 mm single-pusher wing), L1/TECS, climbing helix | `single_climb.webp` |
| `forest_flight.py` | 5" quad, A* conifer route, minimum-snap trajectory, nonlinear MPC (NMPC) with nose-forward yaw tracking | `forest_flight.webp`, `forest_flight_loop.webp` |

Output goes to `docs/showcase/` (`--out DIR` writes elsewhere). Looping clips
are 960x540 animated WebP kept under 4.6 MB for fast GitHub README loading;
stills are 1920x1080 WebP.

## Offline fallback

Every scene renders deterministically without network access or
`.local/assets/showcase/` (or when `SHOWCASE_OFFLINE=1` is set), falling back to
procedural skybox cubemaps, multi-scale terrain textures, and barrier/boulder
geometry so automated tests and offline machines always work.

## Renderer

Rendering uses MuJoCo 4.2's Filament renderer, which draws off-screen through
Vulkan with 8192-resolution shadows, skybox cubemaps, and multi-layer PBR
materials (`rgb`, `normal`, `orm`) without needing an X11/Wayland display.
Without Vulkan, the classic OpenGL renderer draws the same scenes:

```bash
SHOWCASE_RENDERER=classic MUJOCO_GL=egl python examples/showcase/quad_racing.py
```

## Vehicle visual meshes

- **5" Deadcat FPV Quadrotor (`assets/meshes/dc5/` and `quad_visual.py`):**
  Resolved in order from an explicit override / `$QUAD_MESH_BUNDLE`, the
  canonical in-repo `.msh` + `.png` bundle at `assets/meshes/dc5/`, or
  `/media/data/CAD/SC_Projects/Multirotors/ak_q5_mk1/sim_export/` when present on the
  workstation, with an automatic sculpted procedural fallback if no bundle is
  found.
- **Flying Wings (`assets/meshes/twin_1104/` and `assets/meshes/single_2205/`):**
  Display meshes built from the wing CAD assemblies by
  `scripts/wing_visual_meshes.py`, with hinged elevons and spinning pusher
  propellers driven from the simulated MuJoCo joint positions.

## What the flights do and do not show

They show the repository's dynamics, controllers, control allocation, trajectory
generation, and path planner flying simulated vehicles of the right geometry.
Mass, inertia, aerodynamic coefficients, and propulsion constants in
`twin_1104.yaml`, `single_2205.yaml`, and `fpv_quad_5in.yaml` are design
estimates rather than wind-tunnel or flight-test measurements, so these renders
do **not** predict how a real aircraft will fly. Gates, pylons, and trees are
obstacles for the planner and visual landmarks; the scripts abort if a flown
path ever breaches rotor or terrain clearance.

## CC0 external asset attribution

`examples/showcase/fetch_assets.py` downloads the following public-domain assets
into gitignored `.local/assets/showcase/` (all dedicated under
[**CC0 1.0 Universal**](https://polyhaven.com/license) via Poly Haven):

| Asset ID | Category | Author(s) | License | Source |
| --- | --- | --- | --- | --- |
| `kloofendal_48d_partly_cloudy_puresky` | HDRI skybox (2K `.hdr` -> cubemap) | Greg Zaal, Jarod Guest | CC0 1.0 | https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky |
| `qwantani_afternoon_puresky` | HDRI skybox (2K `.hdr` -> cubemap) | Greg Zaal, Jarod Guest | CC0 1.0 | https://polyhaven.com/a/qwantani_afternoon_puresky |
| `kloppenheim_06_puresky` | HDRI skybox (2K `.hdr` -> cubemap) | Greg Zaal, Jarod Guest | CC0 1.0 | https://polyhaven.com/a/kloppenheim_06_puresky |
| `asphalt_track` | PBR texture (`diff`, `nor_gl`, `arm`) | Dimitrios Savva | CC0 1.0 | https://polyhaven.com/a/asphalt_track |
| `concrete_floor_worn_001` | PBR texture (`diff`, `nor_gl`, `arm`) | Dimitrios Savva, Rico Cilliers | CC0 1.0 | https://polyhaven.com/a/concrete_floor_worn_001 |
| `aerial_grass_rock` | PBR terrain texture (`diff`, `nor_gl`, `arm`) | Rob Tuytel | CC0 1.0 | https://polyhaven.com/a/aerial_grass_rock |
| `aerial_rocks_02` | PBR terrain texture (`diff`, `nor_gl`, `arm`) | Rob Tuytel | CC0 1.0 | https://polyhaven.com/a/aerial_rocks_02 |
| `coast_sand_rocks_02` | PBR terrain texture (`diff`, `nor_gl`, `arm`) | Rob Tuytel | CC0 1.0 | https://polyhaven.com/a/coast_sand_rocks_02 |
| `concrete_road_barrier` | Photogrammetry 3D model (1K glTF -> `.msh`) | Amal Kumar | CC0 1.0 | https://polyhaven.com/a/concrete_road_barrier |
| `boulder_01` | Photogrammetry 3D model (1K glTF -> `.msh`) | Rico Cilliers | CC0 1.0 | https://polyhaven.com/a/boulder_01 |
