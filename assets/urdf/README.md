# Airframe URDFs

Vehicle description files, one folder per airframe family. See
[`../README.md`](../README.md) for coordinate conventions, quick loader snippets,
regeneration commands, and attribution notes.

```
assets/urdf/
├── multirotor/
│   └── ak_q5_mk1/     AK Q5 Mk1 (5" deadcat FPV quadrotor)
├── fixed_wing/
│   ├── ak_w2_mk1/     AK W2 Mk1 (240 mm twin-pusher flying wing)
│   └── ak_w1_mk1/     AK W1 Mk1 (434 mm single-pusher flying wing)
├── monocopter/
└── tvc/               thrust-vector-controlled airframes
```

## Conventions

- **Frame**: `base_link` at the vehicle composite center of mass, **x** forward,
  **y** left, **z** up (ROS REP-103 FLU), metres.
- **Naming**: `<family>/<airframe>/<airframe>.urdf` with sibling `meshes/`
  holding multi-material `.obj` visuals, `.mtl`, and PNG textures.
- **Meshes**: referenced with relative `meshes/<file>.obj` paths (no absolute
  paths or `package://` lock-in) so the same file loads cleanly in ROS 2,
  Gazebo, PyBullet, MuJoCo, and Isaac Sim.
- **Gazebo variants**: if a model needs Gazebo-specific plugin tags, keep the
  clean description and the Gazebo variant as separate files
  (`<airframe>.urdf` / `<airframe>_gazebo.urdf`), the way
  `ros2_ws/src/sim_gazebo/models/lr_drone_urdf` already does.

## Existing ROS/Gazebo models

The older Gazebo-specific models live under `ros2_ws/src/sim_gazebo/models/`
(`lr_drone_urdf`, `lr_drone_controlled`, `x3_velocity_control`). They stay
there for now while airframe consolidation continues.
