# Airframe Assets (URDFs & Simulation Meshes)

Simulation-ready robot descriptions and meshes for the Aerial Kit airframes.
Raw CAD sources stay private; everything in this folder is safe to use under the
root [MIT license](../LICENSE). If you use these models in a project, paper,
video, or simulator, a quick credit to **Aerial Kit** is much appreciated.

## What's included

| Airframe | Description | URDF package | Canonical `.msh` bundle |
| --- | --- | --- | --- |
| **AK Q5 Mk1** | 5" deadcat FPV quadrotor (4 rotors, 25° FPV camera) | [`urdf/multirotor/ak_q5_mk1/`](urdf/multirotor/ak_q5_mk1/) | [`meshes/dc5/`](meshes/dc5/) |
| **AK W2 Mk1** | 240 mm twin-pusher flying wing (2 elevons, 2 props, nose camera) | [`urdf/fixed_wing/ak_w2_mk1/`](urdf/fixed_wing/ak_w2_mk1/) | [`meshes/twin_1104/`](meshes/twin_1104/) |
| **AK W1 Mk1** | 434 mm single-pusher flying wing (2 elevons, 1 prop, nose camera) | [`urdf/fixed_wing/ak_w1_mk1/`](urdf/fixed_wing/ak_w1_mk1/) | [`meshes/single_2205/`](meshes/single_2205/) |

Each URDF package contains a self-contained `.urdf` plus a `meshes/` folder with
multi-material `.obj` visuals, an `.mtl` file, and any PNG textures referenced
by that material file. Collision geometry uses fast primitive boxes and
cylinders derived from the airframe specs.

> Mass, inertia, aerodynamic, and propulsion figures are design/research
> estimates rather than bench measurements. On the two wings, nose camera lens,
> motor stators/bells, and propellers are synthesized stand-ins because bought
> hardware is excluded from the CAD export.

## Coordinate conventions

- **URDF packages (`assets/urdf/`)**: ROS REP-103 body **FLU** (`+X` forward,
  `+Y` left, `+Z` up), metres, composite center of mass at the `base_link`
  origin `(0, 0, 0)`. Mesh paths are relative (`meshes/<link>.obj`), with no
  absolute paths or `package://` prefixes.
  - Positive elevon joint angles deflect the trailing edge **up** (`+Z` in FLU)
    on both sides.
  - Rotor spin directions are noted directly above each rotor joint in the URDF.
- **Canonical `.msh` bundles (`assets/meshes/`)**: used directly by the MuJoCo
  showcase and the web configurator's 3D attitude view. `dc5` is in **FLU**;
  `twin_1104` and `single_2205` are in **FRD** (`+X` forward, `+Y` right,
  `+Z` down) and are converted to FLU with `diag(1, -1, -1)` when generating
  the URDFs.

## Quick usage

- **ROS 2 / RViz / Gazebo**: pass the `.urdf` directly to
  `robot_state_publisher` or import it into your package. Relative
  `meshes/*.obj` paths resolve against the URDF directory.
- **PyBullet**:
  ```python
  import pybullet as p
  robot = p.loadURDF("assets/urdf/multirotor/ak_q5_mk1/ak_q5_mk1.urdf")
  ```
- **Isaac Sim**: import the `.urdf` through the URDF importer; `.obj` + `.mtl`
  materials and PNG textures travel alongside it.
- **MuJoCo**: `mujoco.MjModel.from_xml_path(...)` loads the kinematics,
  inertials, and collision shapes directly. To keep visual `.obj` meshes when
  importing a URDF into MuJoCo, add
  `<mujoco><compiler discardvisual="false" strippath="false"/></mujoco>` inside
  `<robot>`.

## Regenerating

The URDFs and OBJ/MTL bundles are generated from `assets/meshes/` and the YAML
specs under `aerial_kit/airframes/`:

```bash
python3 scripts/generate_urdf_assets.py          # regenerate all three
python3 scripts/generate_urdf_assets.py --check  # verify zero drift
```

## License & credit

Distributed under the repository's [MIT license](../LICENSE). You're free to
simulate, modify, and share these URDFs and simulation meshes — please credit
**Aerial Kit** (`https://github.com/RawFish69/aerial-kit`) when you do.
