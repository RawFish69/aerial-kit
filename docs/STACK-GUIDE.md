# Aerial Kit stack guide

What the stack supports, how it fits together, and where it is going. To **run** anything
(simulators, vehicles, teleop, ROS launches, tests), see the
[software guide](SOFTWARE_GUIDE.md). For the custom flight controller and web app, see
[firmware](flight-controller-firmware.md) and [configurator](web-configurator.md).

## Supported airframes

Everything below is simulation; nothing claims flight readiness.

| Airframe | Simulation | Control |
|----------|-----------|---------|
| Quadcopter (generic) | ✅ point mass, 6-DOF, RotorPy, firmware-matched actuator plant | ✅ PID / LQR / MPC / MPPI; geometric / NMPC / cascade |
| Hexa- / octocopter (generic) | ✅ mixer verified | ✅ same as quad |
| **AK Q5 Mk1** / `fpv_quad_5in`, `micro_lr_quad` (`lr_drone` CAD), `research_hex`, `research_octo`, `swarm_quad` | ✅ MuJoCo: spinning rotors, motor speed + battery sag + ground effect, contact; ROS autonomous + keyboard (velocity / angle / acro); generated Gazebo kinematic visuals; **AK Q5 Mk1** (`dc5`) CAD mesh in NMPC racing showcase & configurator | ✅ cascade, geometric SE(3), and iLQR NMPC (`NMPCController`); ROS executor / MPC / MPPI |
| **AK W2 Mk1** (240 mm twin wing, `twin_1104.yaml`) & `twin_wing` (1.40 m) | ✅ 6-DOF Python, MuJoCo (articulated elevons and props), ROS autonomous + keyboard, Gazebo kinematic visual, alpine figure-8 showcase (`assets/meshes/twin_1104/`) | ✅ L1/TECS |
| **AK W1 Mk1** (434 mm single wing, `single_2205.yaml`) & `single_wing` (1.20 m) | ✅ 6-DOF Python, MuJoCo, ROS autonomous + keyboard, climb showcase (`assets/meshes/single_2205/`) | ✅ L1/TECS (no yaw actuator) |
| Monocopter, TVC | ⏳ no dynamics model yet | ⏳ |

Aerodynamic, propulsion and battery numbers are research defaults, not fitted to real
aircraft. Per-vehicle detail: [MULTIROTOR_MUJOCO.md](MULTIROTOR_MUJOCO.md),
[TWIN_WING_AIRFRAME.md](TWIN_WING_AIRFRAME.md), [SINGLE_WING.md](SINGLE_WING.md).

Still quad-shaped: the `rotorpy` backend, the `hover_throttle` / velocity-to-stick mapping
in `hw_bridge`, and the physics-equipped Gazebo `x3` / `lr_drone` models (the five
bundled MuJoCo multirotors have generated static Gazebo visual models under
`ros2_ws/src/sim_gazebo/models/*_visual/`).

## Autopilot & firmware support

| Platform | Link / scope | Package / source | Status |
|----------|--------------|------------------|--------|
| **AK Firmware** | Custom C flight controller (`FEATHER_F405`, `AERIALKIT_F405`, `AERIALKIT_GHF435`, `ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`) + web configurator (dark Modern default theme, 3D CAD Attitude view for **AK Q5 Mk1**, **AK W2 Mk1**, **AK W1 Mk1**) | `firmware/`, `apps/configurator/` | 🧪 Build, image checks & SIL verified; partial bench checks (`AERIALKIT_F405` clock/USB, `AERIALKIT_GHF435` RX/GPS/IMU); **not yet flight-tested** |
| **AK ESC** | Six-step sensorless ESC core, DShot150/300/600 & bidir telemetry, lock-free SPSC mailbox, `STM32G431` / `STM32G071` port contracts | `firmware/esc/` | 🧪 Simulation & Cortex-M0+/M4 QEMU checks only; **no hardware target yet** |
| **AerialKit 2.4GHz LoRa Transceiver** | Dual-role ExpressLRS today (built for AerialKit protocols too); direct CRSF over host UART / USB-CDC and RF | `ros2_ws/src/hw_bridge` (`crsf_radio_backend_node`), `firmware/elrs-usb-tx-rev-a3/` | 🧪 SIL validated; RF bench in progress |
| Betaflight | CRSF over ESP-NOW/UDP relay | `ros2_ws/src/hw_bridge` (`crsf_backend_adapter_node`) | ✅ Working |
| PX4 | MAVLink over USB / UART / telemetry radio | `ros2_ws/src/mavlink_bridge` | ✅ Working |
| ArduPilot | MAVLink, same node (`flight_stack: ardupilot`) | `ros2_ws/src/mavlink_bridge` | 🚧 Supported, in testing |
| Legacy ESP32 links | ESP-NOW + CRSF, 2.4 GHz SX1280 ELRS, LoRa telemetry | `firmware/legacy/` (`espnow`, `elrs`, `lora`) | ✅ Working |

`firmware/legacy/wing` is **not** part of the table above: it is a bench sketch
with its own controller, not a supported flight configuration — see
[`firmware/legacy/README.md`](../firmware/legacy/README.md#airframe-demonstrations--not-flight-controllers).

Every autopilot backend implements the same `/uav/backend/*` contract as the sim
adapters, so the mission and control stack above stays identical across sim,
Betaflight and PX4/ArduPilot.

## Architecture

**Manual flight**

```
TX (IMU+Joystick) -> ESP-NOW -> RX -> Protocol Bridge -> Flight Controller
                                      (CRSF/SBUS/PPM/iBus/FrSky)
```

**Autonomous (hardware in the loop)**

```
/uav/backend/cmd_twist + /uav/backend/enable
    -> hw_bridge (crsf_backend_adapter_node)      -> Betaflight over CRSF/ESP-NOW
     | hw_bridge (crsf_radio_backend_node)        -> CRSF UART / USB-CDC -> 2.4GHz LoRa Transceiver (TX/RX)
     | mavlink_bridge (mavlink_bridge_node)       -> PX4 / ArduPilot over MAVLink

FC sensors (/uav/hw/imu, /uav/hw/baro, /uav/hw/gps)
    -> hw_state_estimator_node -> /uav/backend/odom
    -> telemetry_adapter_node  -> /uav/backend/telemetry_raw
```

**Simulation**

```
ROS 2:        ground station / air unit -> sim_bridge -> point mass | MuJoCo | Gazebo
              (multirotors: cmd_twist / odom; wings: AirspeedNav / telemetry;
               keyboard: ActuatorCommand or MultirotorManualCommand)
              optional SIL: CRSF backend -> simulated ELRS latency/loss -> receiver -> backend
Python only:  planner -> controller -> dynamics backend -> Matplotlib 3D
```

One spec file per airframe drives its dynamics parameters, its MuJoCo model and (for the
twin wing) its generated Gazebo model, so they cannot drift apart.

## Docker

Dockerfiles are split by workflow:

- ROS 2 Humble: `docker/Dockerfile.humble`
- Python simulator/tools: `docker/Dockerfile.sim`
- Firmware tooling (PlatformIO): `docker/Dockerfile.firmware`

```bash
docker build -f docker/Dockerfile.humble --target ros-dev -t uav-controller:ros-humble .
docker run --rm -it --network=host --privileged -v "$PWD":/workspace uav-controller:ros-humble

docker build -f docker/Dockerfile.sim -t uav-controller:sim .
docker run --rm -it -v "$PWD":/workspace uav-controller:sim

docker build -f docker/Dockerfile.firmware -t uav-controller:firmware .
docker run --rm -it -v "$PWD":/workspace uav-controller:firmware
```

More details: `docker/README.md`. The development machine runs ROS 2 Jazzy; the Humble
image is the containerised option.

## GPS module (ESP32)

`firmware/legacy/gps/` is an ESP32 GPS bring-up/telemetry module using `Adafruit_GPS`:
PMTK/NMEA and u-blox (UBX config) modules, auto-probed baud rates (9600/38400/115200),
fix/satellite/SNR diagnostics over serial.

```bash
pio run -d firmware/legacy/gps -e gps_auto -t upload    # auto-detect PMTK vs UBLOX
pio run -d firmware/legacy/gps -e gps_pmtk -t upload    # force PMTK
pio run -d firmware/legacy/gps -e gps_ublox -t upload   # force UBLOX
```

The host-side live dashboard is `tools/gps_dashboard.py` (see `tools/GPS_DASHBOARD.md`).

<img src="../docs/gps_demo_1.png" alt="GPS telemetry demo output" width="700">

## Packages / folders

| Path | Type | Purpose |
|------|------|---------|
| `aerial_kit` | Python | ROS-free library: airframes and specs, dynamics, controllers, estimation, simulator API |
| `sim_py` | Python | Standalone simulator: planners, backends (incl. MuJoCo), visualizer, tests |
| `ros2_ws/src/air_unit` | Python | Command manager / mission executor / telemetry adapter |
| `ros2_ws/src/ground_station` | Python | CLI, monitor and demo mission tools |
| `ros2_ws/src/planner` | Python | ROS 2 planner service wrapper for `sim_py` planners |
| `ros2_ws/src/sim_bridge` | Python | Simulation backend adapters: point mass, MuJoCo multirotor, fixed wing (analytic / MuJoCo), Gazebo |
| `ros2_ws/src/hw_bridge` | Python | Hardware backend adapters + estimator (CRSF/Betaflight) |
| `ros2_ws/src/mavlink_bridge` | Python | MAVLink backend adapter for PX4 / ArduPilot |
| `ros2_ws/src/sim_fast` | Python | Headless and MuJoCo bringups, fixed-wing and teleop launches |
| `ros2_ws/src/sim_gazebo` | Python | Gazebo Sim bringup and assets |
| `ros2_ws/src/uav_algorithms` | Python | Shared algorithms / planning API helpers |
| `ros2_ws/src/uav_control` | Python | Predictive mission tracker (constrained MPC / MPPI), fixed-wing guidance, keyboard teleop nodes |
| `ros2_ws/src/uav_msgs` | ROS msgs/srvs | Command, telemetry, mission, planner, AirspeedNav, actuator and manual-stick interfaces |
| `ros2_ws/src/terrain_generator` | Python | Terrain + obstacles (forest/mountains/plains) |
| `firmware` | C | AK Firmware (`FEATHER_F405`, `AERIALKIT_F405`, `AERIALKIT_GHF435`, `ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`) + host SIL/tests |
| `firmware/esc` | C11 | AK ESC (simulated six-step sensorless core, DShot, `STM32G431`/`STM32G071` port contracts) |
| `firmware/elrs-usb-tx-rev-a3` | C++ / PlatformIO | AerialKit 2.4GHz LoRa Transceiver firmware (dual-role ExpressLRS + RF-off diagnostic) |
| `apps/configurator` | TypeScript / React | Web configurator (dark Modern default theme + Light/Classic/OG, Web Serial / local bridge, 3D CAD Attitude view) |
| `examples/showcase` | Python / MuJoCo | Closed-loop showcase renders (**AK Q5 Mk1** NMPC racing, **AK W2 Mk1** alpine figure-8, **AK W1 Mk1** climb) |
| `firmware/legacy/espnow` | ESP32 | ESP-NOW TX/RX firmware + protocol bridging |
| `firmware/legacy/elrs` | ESP32 | ExpressLRS-compatible SX1280 TX/RX (CRSF over the air) |
| `firmware/legacy/lora` | ESP32 | LoRa point-to-point template (long-range telemetry) |
| `firmware/legacy/gps` | ESP32 | GPS telemetry module (Adafruit_GPS / NMEA + PMTK + UBX) |
| `firmware/legacy/wing` | Arduino / STM32 | Flying-wing bench demonstration — **not a flight controller** |
| `tools` | Python | RC protocol decoders/monitors, 3D visualizer, GPS dashboard |
| `assets/meshes` | `.msh`, `.png`, JSON | Shared CAD simulation meshes (`dc5` for **AK Q5 Mk1**, `twin_1104` for **AK W2 Mk1**, `single_2205` for **AK W1 Mk1**) |
| `assets/urdf` | URDF/SDF | Airframe descriptions, one folder per airframe family |

## Docs

- **[SOFTWARE_GUIDE.md](SOFTWARE_GUIDE.md)**: how to run everything (start here)
- **[flight-controller-firmware.md](flight-controller-firmware.md)**: AK Firmware targets, build steps and SIL checks
- **[firmware/esc/README.md](../firmware/esc/README.md)**: AK ESC simulated core and port contracts
- **[web-configurator.md](web-configurator.md)**: web configurator, transceiver flashing and USB recovery
- **[RADIO-BENCH.md](RADIO-BENCH.md)**: native-USB CRSF bench, binding and teleop acceptance
- **[PROTOCOLS.md](PROTOCOLS.md)**: Python protocol clients (`aerial_kit.comms`) and safety gates
- **[EXAMPLE_USAGE.md](EXAMPLE_USAGE.md)**: worked terrain + planner + controller examples
- **[examples/showcase/README.md](../examples/showcase/README.md)**: MuJoCo NMPC racing & alpine wing showcases
- **[MULTIROTOR_MUJOCO.md](MULTIROTOR_MUJOCO.md)**, **[TWIN_WING_AIRFRAME.md](TWIN_WING_AIRFRAME.md)**,
  **[TWIN_WING_TELEOP.md](TWIN_WING_TELEOP.md)**, **[SINGLE_WING.md](SINGLE_WING.md)**: per-vehicle models
- **[evidence/](evidence/)**: measured test, mission and teleop results
- **[ros2_ws/README.md](../ros2_ws/README.md)**: Gazebo demos, topic diagram, troubleshooting
- **[sim_py/INFO.md](../sim_py/INFO.md)**: standalone simulator architecture
- **[HARDWARE.md](HARDWARE.md)**: TX integration for autonomous mode
- **[FIRMWARE_WING_CONTROL.md](FIRMWARE_WING_CONTROL.md)**: firmware wing mixing
- **[firmware/README.md](../firmware/README.md)**, `firmware/legacy/*/README.md`: firmware and radio-link projects
- **[ros2_ws/src/mavlink_bridge/README.md](../ros2_ws/src/mavlink_bridge/README.md)**: PX4 / ArduPilot wiring and setup
- **[tools/README.md](../tools/README.md)**, **[tools/GPS_DASHBOARD.md](../tools/GPS_DASHBOARD.md)**: protocol tools, GPS dashboard
- **[docker/README.md](../docker/README.md)**, **[assets/urdf/README.md](../assets/urdf/README.md)**

## Roadmap

1. **Airframe abstraction** — done. `aerial_kit` provides `Airframe` / `Capabilities` /
   `Wrench` / `trim()`; a controller/airframe `CommandKind` mismatch fails at startup.
   Published on PyPI as [`aerial-kit`](https://pypi.org/project/aerial-kit/).
2. **Multirotor family** — done in simulation: generic quad/hex/octo mixers, plus five
   spec-driven MuJoCo airframes (`fpv_quad_5in` / **AK Q5 Mk1**, `micro_lr_quad`,
   `research_hex`, `research_octo`, `swarm_quad`) with generated static Gazebo visuals,
   ROS autonomous/swarm and keyboard flight, and the NMPC racing showcase. Next: hardware-fitted
   aerodynamics/propulsion and rotor-inflow fidelity.
3. **Fixed wings** — simulation only, not flown. Twin and single-motor wings with L1/TECS,
   6-DOF and MuJoCo plants, ROS missions and keyboard teleop. Next: fitted aerodynamics,
   native Gazebo aerodynamics, flight test.
4. **Remaining airframes** — monocopter, TVC (each needs its dynamics and control first).
5. **Autopilot & hardware** — bench-verify and flight-test AK Firmware (`FEATHER_F405`,
   `AERIALKIT_F405`, `AERIALKIT_GHF435`, `ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`) and
   ArduPilot, and finish RF bench validation for the AerialKit 2.4GHz LoRa Transceiver
   alongside Betaflight and PX4 behind the shared backend contract.

## Notes

- The **Python-only sim** (`sim_py`, `aerial_kit.sim`) needs no ROS; ROS 2 Jazzy is the
  tested distro for the workspace.
- Airframe-specific behaviour lives in the control stack, not the link firmware: the
  legacy ESP32 link projects (`espnow`, `elrs`, `lora`, `gps`) and the AerialKit 2.4GHz
  LoRa Transceiver carry RC channels and telemetry and stay airframe-agnostic.
  `firmware/legacy/wing` is the exception (its own mixer, controller and guidance) and is
  strictly a bench sketch. The AK flight controller lives in [`firmware/`](../firmware/README.md);
  public builds have not been flight-tested on real hardware yet.
