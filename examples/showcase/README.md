# MuJoCo showcase

The pictures and clips in the root README. Each script simulates a flight under
a closed-loop controller and then draws it: the render model is posed from the
simulated joint states, and nothing moves a vehicle along an animation path.

```bash
pip install -r examples/showcase/requirements.txt
```

```bash
python examples/showcase/twin_turn.py
```

```bash
python examples/showcase/single_climb.py
```

```bash
python examples/showcase/forest_flight.py
```

Output goes to `docs/showcase/` (`--out DIR` puts it somewhere else,
`--stills-only` skips the clips). Stills are 1920x1080 WebP; clips are looping
animated WebP, 960x540, kept under 5 MB.

| Script | Vehicle and controller | Output |
| --- | --- | --- |
| `twin_turn.py` | 240 mm twin-pusher wing, L1/TECS, 34 m radius turn, chase camera | `twin_turn.webp`, `twin_turn_loop.webp` |
| `single_climb.py` | 434 mm single-pusher wing, L1/TECS, climbing turn | `single_climb.webp` |
| `forest_flight.py` | 5" quad, A* route, minimum-snap trajectory, geometric SE(3) control | `forest_flight.webp`, `forest_flight_loop.webp` |

## Renderer

Rendering uses MuJoCo 4.2's Filament renderer, which draws off-screen through
Vulkan and needs no display. Without it, the OpenGL renderer draws the same
scenes with plainer lighting:

```bash
SHOWCASE_RENDERER=classic MUJOCO_GL=egl python examples/showcase/twin_turn.py
```

Rendered on an Intel integrated GPU, each still takes about a minute and a clip
two to three minutes. Pixels can differ slightly between GPUs and drivers.

## What the flights do and do not show

They show the repository's dynamics, controllers, allocation and planner flying
a simulated vehicle of the right shape. They do **not** predict how a real
aircraft will fly. Neither wing has flown.

| | Twin 1104 wing (`twin_1104.yaml`) | Single 2205 wing (`single_2205.yaml`) |
| --- | --- | --- |
| Outline, hinge lines, motor positions | from the CAD design | from the CAD design |
| Mass | 0.174 kg, design estimate, not weighed | 0.60 kg, placeholder: the real mass is unknown |
| Inertia | estimate | estimate |
| Balance point | the design's intended CG | estimate |
| Aerodynamic coefficients | estimates, not fitted | estimates, not fitted |
| Thrust, motor lag | estimates | estimates |
| Propeller size | design (2.5") | assumed 5" |

The quad is the repository's `fpv_quad_5in` research airframe, whose values are
also defaults rather than measurements. In `forest_flight.py` the trees are
obstacles for the planner and scenery for the picture, not physics geometry; the
script stops with an error if the flown path comes within a propeller's reach of
a crown.

## Wing meshes

`assets/meshes/twin_1104/` and `assets/meshes/single_2205/` are display meshes:
assembled, simplified, with hidden surfaces removed, one file per part, with the
elevons separate so they move. They are not printable and carry no internal
structure; the rib layout on the twin is a picture painted on its skins. Motors,
propellers and the camera lens are drawn from simple shapes by `wings.py`.

`scripts/wing_visual_meshes.py` rebuilds them from the CAD sources, which are
not part of this repository (it also needs `solidcraft-cli` and
`fast-simplification`).
