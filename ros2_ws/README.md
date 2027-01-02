# ROS 2 Workspace (`sim_fast`, MuJoCo, Air Unit & Ground Station)

This workspace contains the ROS 2 simulation, autonomy, and hardware-bridge stack for `aerial-kit`.

Active packages:
- `uav_msgs`: command, telemetry, mission, planner service, `AirspeedNav`, actuator, and manual-stick interfaces
- `sim_bridge`: backend adapters for point-mass fast sim, MuJoCo multirotors, swarm, and fixed/single-wing plants
- `sim_fast`: bringup launches for point-mass, MuJoCo, swarm, fixed-wing/single-wing, and keyboard teleop flows
- `air_unit`: `command_manager_node`, `mission_executor_node`, `telemetry_adapter_node`
- `uav_control`: predictive mission tracker (`mpc_tracker_node` with constrained MPC or MPPI), fixed-wing guidance, and keyboard teleop nodes
- `ground_station`: CLI, telemetry monitor, keyboard teleop, and demo mission nodes
- `planner`: ROS 2 planner service wrapping `sim_py` planners (`straight`, `astar`, `rrt`, `rrtstar`, `dubins`)
- `terrain_generator`: shared forest, mountains, and plains obstacle publisher (`/terrain/obstacles`)
- `uav_algorithms`: shared planning, terrain, and repo-path helpers
- `hw_bridge`: CRSF/ELRS radio backend, simulated ELRS link, state estimator, and PX4 adapter
- `mavlink_bridge`: MAVLink backend adapter for PX4 / ArduPilot

Primary target: Linux (Ubuntu 24.04 / ROS 2 Jazzy; Ubuntu 22.04 / ROS 2 Humble via `docker/Dockerfile.humble`). For interactive browser 6-DOF simulation without ROS, see `apps/sim/` (`/sim/`).

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash   # or /opt/ros/humble/setup.bash on 22.04
colcon build --symlink-install
source install/setup.bash
```

If colcon warns that packages already exist in an underlay and you intend to override them, pass `--allow-overriding <pkg>...`.

ROS packages import `aerial_kit` directly when run inside the repo, via `pip install -e .`, or with `AERIAL_KIT_REPO_ROOT=/path/to/aerial-kit`. MuJoCo launches additionally require `mujoco` to be importable by the ROS Python interpreter.

## Test

Run the workspace tests (builds with colcon and invokes pytest across package test suites):

```bash
../scripts/test_ros2.sh
```

Set `ROS_SETUP=/path/to/setup.bash` to select another ROS underlay. Plain `colcon test` does not discover pytest-style functions in this workspace.

The eight pure-Python packages can also be tested without ROS installed:

```bash
for pkg in air_unit ground_station hw_bridge mavlink_bridge planner terrain_generator uav_algorithms uav_control; do
  (cd "ros2_ws/src/$pkg" && python3 -m pytest test -q)
done
```

## Simulation Launches

Source the ROS underlay and `ros2_ws/install/setup.bash` first.

### Multirotors (point-mass and MuJoCo)

```bash
# Fast point-mass backend with autonomous demo mission
ros2 launch sim_fast bringup.launch.py start_demo:=true

# MuJoCo multirotor backend (fpv_quad_5in, micro_lr_quad, research_hex, research_octo, swarm_quad)
ros2 launch sim_fast bringup.launch.py start_demo:=true sim_backend:=mujoco airframe:=research_hex

# Select mission follower: executor (default), mpc, or mppi
ros2 launch sim_fast bringup.launch.py start_demo:=true mission_tracker:=mpc

# Optional MuJoCo viewer
ros2 launch sim_fast bringup.launch.py start_demo:=true sim_backend:=mujoco airframe:=fpv_quad_5in viewer:=true

# Swarm (N drones in one MuJoCo scene)
ros2 launch sim_fast swarm_mujoco.launch.py n:=12 demo:=true [viewer:=true]
```

### Fixed-Wing & Single-Wing

```bash
# Analytic 6-DOF twin wing autonomous three-waypoint mission
ros2 launch sim_fast fixed_wing_demo.launch.py

# MuJoCo twin or single wing autonomous mission
ros2 launch sim_fast fixed_wing_mujoco_demo.launch.py [airframe:=single_wing] [viewer:=true] \
  [wind_x_mps:=3.0 wind_y_mps:=1.0] [estimator_mode:=ekf estimator_seed:=7]
```

### Keyboard Teleop

```bash
ros2 launch sim_fast multirotor_mujoco_teleop.launch.py airframe:=fpv_quad_5in [mode:=velocity|angle|acro]
ros2 launch sim_fast fixed_wing_mujoco_teleop.launch.py [airframe:=single_wing] [start_z_m:=150.0]
```

Click the small Tk teleop window to focus it and press `Enter` to arm.

### Simulated ELRS Radio & AK Firmware SIL

```bash
ros2 launch sim_fast bringup.launch.py start_demo:=true sim_backend:=mujoco \
  airframe:=fpv_quad_5in radio_sim:=true radio_rate_hz:=150 \
  radio_latency_ms:=8 radio_packet_loss_percent:=10
```

Add `flight_controller:=firmware` (requires `sim_backend:=mujoco radio_sim:=true`) to fly the host-compiled AK Firmware flight core over the simulated ELRS link.

## Ground Station, Terrain & Planner

```bash
ros2 launch terrain_generator terrain_generator.launch.py
ros2 launch ground_station ground.launch.py start_planner:=true
ros2 run ground_station ground_station_demo_mission
```

`planner_server_node` accepts `obstacle_source`:
- `auto` (default): plan around obstacles published on `/terrain/obstacles` once received; generate from terrain config until then.
- `topic`: use published obstacles only and fail if none have arrived.
- `generated`: generate obstacles per request from terrain parameters.

`sim_fast` runs both mission followers (`executor` and `mpc_tracker_node`) with `command_frame: world` and heading control disabled, and sets `velocity_loop_tau_s` automatically to match the active backend (`1/1.5 s` for point mass, `1 / velocity_kp` from the airframe spec for MuJoCo).

## Hardware Backends

```bash
# CRSF / Betaflight over ESP-NOW UDP relay
ros2 launch hw_bridge hw_crsf.launch.py udp_host:=192.168.4.1

# PX4 / ArduPilot over MAVLink
ros2 launch mavlink_bridge real_hardware.launch.py
```

See [docs/HARDWARE.md](../docs/HARDWARE.md), [docs/SOFTWARE_GUIDE.md](../docs/SOFTWARE_GUIDE.md), and [src/mavlink_bridge/README.md](src/mavlink_bridge/README.md) for wiring and configuration details.

## Topic / Node Diagram

```mermaid
flowchart LR
  subgraph Ground["Ground Station"]
    GSCLI["ground_station_cli / demo_mission"]
    GSMON["ground_station_telemetry_monitor"]
    GSP["/gs/planner/planner_server_node"]
  end

  subgraph Air["Air Unit & Control"]
    CM["command_manager_node"]
    MF["mission_executor_node | mpc_tracker_node"]
    TA["telemetry_adapter_node"]
    AP["/uav/planner/planner_server_node"]
  end

  subgraph Backend["Backend (sim_fast / MuJoCo / Hardware)"]
    SB["sim_bridge | hw_bridge | mavlink_bridge"]
  end

  GSCLI -->|/uav/command| CM
  GSCLI -->|/uav/mission| MF
  GSCLI -->|PlanPath.srv| GSP
  GSMON -->|/uav/telemetry| GSCLI
  MF -->|/uav/mission_status| GSMON

  MF -->|/uav/internal/mission_cmd_vel| CM
  CM -->|/uav/backend/cmd_twist| SB
  CM -->|/uav/backend/enable| SB
  SB -->|/uav/backend/odom| TA
  TA -->|/uav/backend/telemetry_raw| CM
  CM -->|/uav/telemetry| GSCLI
  MF -->|/uav/mission_status| GSCLI

  MF -->|PlanPath.srv| AP
```

## Core Topics

- `/uav/command` (`uav_msgs/msg/Command`)
- `/uav/mission` (`uav_msgs/msg/Trajectory`)
- `/uav/telemetry` (`uav_msgs/msg/Telemetry`)
- `/uav/mission_status` (`uav_msgs/msg/MissionStatus`)
- `/uav/internal/mission_cmd_vel` (`geometry_msgs/msg/Twist`)
- `/uav/backend/cmd_twist` (`geometry_msgs/msg/Twist`)
- `/uav/backend/enable` (`std_msgs/msg/Bool`)
- `/uav/backend/odom` (`nav_msgs/msg/Odometry`)
- `/uav/backend/telemetry_raw` (`uav_msgs/msg/Telemetry`)
- `/uav/backend/cmd_airspeed_nav` (`uav_msgs/msg/AirspeedNav`)
- `/uav/backend/cmd_actuators` (`uav_msgs/msg/ActuatorCommand`)
- `/uav/backend/manual` (`uav_msgs/msg/MultirotorManualCommand`)
- `/terrain/obstacles` (`visualization_msgs/msg/MarkerArray`)

## Troubleshooting

- **`ModuleNotFoundError: aerial_kit`:** run from inside the repo, install editable (`pip install -e .`), or set `AERIAL_KIT_REPO_ROOT`.
- **`rclpy._rclpy_pybind11` not found or colcon `install_layout` error:** ensure the ROS distro's Python interpreter is first on `PATH` before sourcing and building.
- **`viewer:=true` shows no window:** the adapter logs whether `DISPLAY`, `MUJOCO_GL`, or OpenGL probing failed and continues running headless.
- **Mission does not start or vehicle creeps:** verify only one mission follower is running, `/uav/telemetry` reports `MODE_MISSION`, and `sim_fast` launch arguments set `command_frame: world` and `velocity_loop_tau_s` for the selected backend.
- **Leftover nodes after hard kill:** check `ps -eo args | grep _node` before starting the next run.
