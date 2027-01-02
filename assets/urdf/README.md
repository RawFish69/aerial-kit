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
- **Simulator-specific variants**: keep the clean description free of
  simulator-specific plugin tags so it stays portable across tools.

## Legacy CAD URDF assets

The `lr_drone_urdf` CAD export (used by `micro_lr_quad.yaml`) lives under
`assets/meshes/lr_drone_urdf/` after legacy Gazebo packages were removed.
