<h1>
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="apps/configurator/public/brand/aerial-kit-logo-dark.svg">
    <img src="apps/configurator/public/brand/aerial-kit-logo.svg" alt="Aerial Kit" width="560">
  </picture>
</h1>

**UAS Controller, Planner, Simulator, Firmware & Configurator** - an open-source stack for aerial robots, from planning a path in simulation to configuring the flight controller.

## Demo

### MuJoCo flight simulation

Each of these is a closed-loop flight in MuJoCo, drawn off-screen: the
controller flies the simulated vehicle, and the camera and props follow its
state.

<p align="center">
  <img src="docs/showcase/twin_turn_loop.webp" alt="AK W2 Mk1 240 mm twin-pusher flying wing carving a 3D alpine figure-8 through pine-forested mountains and a glacial canyon lake" width="100%">
</p>

***AK W2 Mk1** (240 mm twin-pusher flying wing) carving a 3D alpine figure-8 through pine-forested mountains: symmetric ±60° left/right bank reversals, a 21 m canyon dive past the glacial lake, and a climbing pull-up back over the ridge under L1/TECS guidance.*

<p align="center">
  <img src="docs/showcase/quad_racing_loop.webp" alt="AK Q5 Mk1 5-inch deadcat FPV quadrotor banking through air-race gates and slalom pylons along a dashed blue minimum-snap line" width="100%">
</p>

***AK Q5 Mk1** (5" deadcat FPV quadrotor) running a 5-gate and slalom circuit: A\* clears the posts and pylons, minimum-snap smooths the racing line (dashed blue), and nonlinear MPC (NMPC) flies the lap.*

Both aircraft are drawn from their CAD designs. Their mass, inertia,
aerodynamic and thrust values are estimates rather than measurements, so these
flights do not predict how the real aircraft will fly.

### AerialKit 2.4GHz LoRa Transceiver

The AerialKit 2.4GHz LoRa Transceiver is a fabricated
**ESP32-S3-MINI-1U + SX1280 + RFX2401C** four-layer USB board. It runs
**ExpressLRS** today — with an RF-off hardware diagnostic and a dual-role image
where one file holds both TX and RX and a switch picks the role at reset — and
is built to support **AerialKit protocols** as well.

<p align="center">
  <img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-tx-1200.png" alt="Fabricated AerialKit 2.4GHz LoRa Transceiver boards" width="82%">
</p>

Fabricated transceiver boards: ESP32-S3 module and USB-C side, alongside the
SX1280/RFX2401C RF and control side.

<table>
  <tr>
    <td width="50%" align="center"><img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-pcb-front-720.png" alt="AerialKit 2.4GHz LoRa Transceiver PCB front"></td>
    <td width="50%" align="center"><img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-pcb-back-720.png" alt="AerialKit 2.4GHz LoRa Transceiver PCB back"></td>
  </tr>
  <tr>
    <td valign="top"><em>Front: USB-C, ESP32-S3 module, role select, boot control and breakout pads.</em></td>
    <td valign="top"><em>Back: SX1280 transceiver, RFX2401C front end, RF matching network and U.FL output.</em></td>
  </tr>
</table>

[Hardware sources and pinout](hardware/overlays/elrs-usb-tx/rev-a3/) ·
[Dual-role ExpressLRS and diagnostic firmware](firmware/elrs-usb-tx-rev-a3/) ·
[Native-USB bench guide](docs/RADIO-BENCH.md)

### Web flight simulator & configurator

[**Open the flight simulator**](https://rawfish69.github.io/aerial-kit/sim/) · [**Open the configurator**](https://rawfish69.github.io/aerial-kit/) · [Guide](docs/web-configurator.md)

<p align="center">
  <img src="docs/web-sim-demo.webp" alt="Aerial Kit Web Flight Simulator in a 600 m 3D open world starting in FPV cockpit view, then Follow orbit with 3D X-Ray thrust vectors and live NMPC (iLQR) gain tuner, and a quick look at the top-down A* path planner" width="100%">
</p>

***Web Flight Simulator** (`/sim/`): interactive 6-DOF browser simulator in a 600 m open world with `NMPC (iLQR)`, `Geometric`, `Cascade PID`, `MPPI`, and fixed-wing `L1 + TECS` controllers — FPV cockpit HUD, chase orbit, 3D X-Ray force vectors, live gain tuning, manual flight, and click-to-fly A\* path planning.*

<p align="center">
  <img src="docs/configurator-demo.webp" alt="Aerial Kit Web Configurator in Modern Dark theme showing live 3D CAD attitude for AK Q5 Mk1 and AK W2 Mk1, CRSF receiver sticks and channels, motor outputs with eRPM telemetry, and 10 Hz live streaming" width="100%">
</p>

***Web Configurator** (built-in demo board, Modern Dark default): live 3D CAD attitude (`AK Q5 Mk1`, `AK W2 Mk1`, `AK W1 Mk1`), CRSF receiver sticks and channels, motor mixer and bidirectional eRPM/temperature telemetry, and real-time 10 Hz streaming over USB or a local bridge (Light, Classic, and OG themes are also included).*

### Hovering & Landing (IMU + Barometer + GPS)

https://github.com/user-attachments/assets/44837663-b281-45db-9803-5aaa9812833d

*Autonomous hover and landing, commanded over the CRSF/ESP-NOW link. The state estimate fuses IMU
attitude, barometric altitude, and GPS position.*


## What's in this repo

- **Controller** - standalone Python and ROS 2 control: PID, LQR, MPC, constrained MPC and MPPI, plus L1/TECS for fixed wing. The [`uav_control`](ros2_ws/src/uav_control/README.md) ROS 2 package flies missions with the constrained MPC or MPPI.
- **Planner** - straight, A*, RRT, RRT* and Dubins paths with shared terrain models.
- **Simulator** - Python simulation without ROS, plus interactive browser 6-DOF sim (`/sim/`) and ROS 2 fast and MuJoCo backends: FPV, micro long-range, research hex/octo multirotors and twin/single-motor flying wings, flyable autonomously or by keyboard.
- **AK Firmware** - custom C flight controller with a portable control core, host SIL suite and image checks for STM32F405 (`FEATHER_F405`, `AERIALKIT_F405`), AT32F435 (`AERIALKIT_GHF435`) and ESP32 (`ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`); build/check-verified with partial bench checks (`AERIALKIT_F405` clock/USB, `AERIALKIT_GHF435` receiver/GPS/IMU), not yet flight-tested on real hardware.
- **AerialKit 2.4GHz LoRa Transceiver** - custom ESP32-S3 + SX1280 + RFX2401C USB transceiver running ExpressLRS today and built to support AerialKit protocols.
- **Airframe assets** - ready-to-use URDFs and compact simulation meshes (`.obj`/`.mtl` + textures) for **AK Q5 Mk1**, **AK W2 Mk1**, and **AK W1 Mk1** in [`assets/`](assets/), free to use under the MIT license (credit to Aerial Kit appreciated).
- **Web configurator** - live attitude, diagnostics and parameter editing over USB or a local bridge; includes a demo board.

The ROS-free control package is also on [PyPI](https://pypi.org/project/aerial-kit/): `pip install aerial-kit` or `pip install "aerial-kit[sim]"`.

## Autopilot & firmware support

| Platform | Integration | Guide |
| --- | --- | --- |
| **AK Firmware** | Custom C flight controller (`FEATHER_F405`, `AERIALKIT_F405`, `AERIALKIT_GHF435`, `ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`; not yet flight-tested) + web configurator | [Guide](docs/flight-controller-firmware.md) |
| Betaflight | CRSF over ESP-NOW / UDP relay | [Guide](docs/HARDWARE.md) |
| PX4 | MAVLink over USB / UART / telemetry radio | [Guide](ros2_ws/src/mavlink_bridge/README.md) |
| ArduPilot | MAVLink through the same backend | [Guide](ros2_ws/src/mavlink_bridge/README.md) |
| ESP32 radio links | ESP-NOW, ELRS, LoRa and GPS | [Guide](firmware/legacy/README.md) |
| **AerialKit 2.4GHz LoRa Transceiver** | Custom hardware running dual-role ExpressLRS today (built for AerialKit protocols too), RF-off diagnostic and native-USB bench tools | [Hardware](hardware/overlays/elrs-usb-tx/rev-a3/) · [Firmware](firmware/elrs-usb-tx-rev-a3/README.md) · [Bench](docs/RADIO-BENCH.md) |
| **Python protocol clients** | CRSF, Aerial Kit, MAVLink and gated-write MSP | [Protocol guide](docs/PROTOCOLS.md) |

## Start here

| Explore | Guide |
| --- | --- |
| Run a simulator or controller | [Software guide](docs/SOFTWARE_GUIDE.md) · [Examples](docs/EXAMPLE_USAGE.md) |
| Build AK firmware | [Firmware quick start & board status](docs/flight-controller-firmware.md) |
| Configure a board | [Web configurator quick start](docs/web-configurator.md) · [Build & deployment](apps/configurator/docs/BUILD-AND-DEPLOY.md) |
| Connect Python to firmware | [USB telemetry and attitude example](examples/firmware/) |
| Hardware designs and overlays | [Hardware workspace](hardware/) |
| Understand the stack | [Architecture, airframes, ROS 2 and roadmap](docs/STACK-GUIDE.md) |
| Connect hardware | [Hardware guide](docs/HARDWARE.md) · [Radio firmware](firmware/legacy/README.md) |
| Query radios and vehicles from Python | [Protocol examples](examples/comms/) · [Protocol guide](docs/PROTOCOLS.md) |
| Grab URDFs & sim meshes | [Airframe assets](assets/) (MIT — credit to Aerial Kit appreciated) |
| Use the logo | [Branding & SVG assets](docs/branding.md) |

## Python protocol client

`aerial_kit.comms` provides one Python boundary for ELRS/CRSF radios, Aerial
Kit and Betaflight flight controllers, PX4/ArduPilot over MAVLink, and MSP
devices. Reads are safe by default; every mutation has an explicit gate.
The console can query a radio or flight controller directly:

```bash
pip install "aerial-kit[radio,mavlink]"
ak radio status --port /dev/ttyACM0
ak radio uid --port /dev/ttyACM0 --role tx
ak radio uid --port /dev/ttyACM1 --role rx
ak radio diag --port /dev/ttyACM0 --role tx
ak radio monitor --port /dev/ttyACM0 --duration 5 --json monitor.json
ak radio drive --port /dev/ttyACM0 --hz 150 --duration 10 --write
ak radio drive --port /dev/ttyACM0 --profile betaflight --write
ak radio teleop --port /dev/ttyACM0 --profile betaflight --duration 30 --write --confirm-arm
ak doctor                                   # list serial endpoints, no port opening
ak doctor --probe /dev/ttyACM0              # read-only radio/AKP/Betaflight probe
ak fc status --port /dev/ttyACM0             # auto-detects AKP or MSP
ak fc status --port /dev/ttyACM0 --protocol betaflight
ak fc params --port /dev/ttyACM0             # Aerial Kit indexed table
ak fc params --port /dev/ttyACM0 --name failsafe_throttle
ak fc get failsafe_throttle --port /dev/ttyACM0
ak fc set failsafe_throttle 1200 --port /dev/ttyACM0 --write
ak fc save --port /dev/ttyACM0 --write
ak fc preflight --port /dev/ttyACM0 --protocol betaflight --json fc-preflight.json
ak fc rc --port /dev/ttyACM0 --protocol betaflight --json fc-rc.json
ak sim --no-show
```

Use `--radio /dev/ttyUSB0` with `fc` to tunnel Aerial Kit requests over an ELRS link. `fc` auto-detects Aerial Kit AKP and Betaflight MSP (pass `--protocol akp` or `--protocol betaflight` to skip the probe wait). Since MSP can't list all setting names, Betaflight settings are read by name. Mutations require `--write`, and the CLI refuses config writes while the board reports itself armed. On Betaflight, a successful set reply is the read-back; saving to flash is a separate `MSP_EEPROM_WRITE` via `ak fc save`. Bind and UID writes reboot the module, reconnect, and fail unless the six-byte UID reads back verbatim. `aerial-kit-link`, `aerial-kit-sim` and `aerial-kit-teleop` still work as compatibility aliases, though new scripts should use `ak`.

Betaflight MSP status has no receiver-link-live field, so `ak fc status` prints `link=unknown` rather than guessing link health from USB. Use `ak fc rc` to check live channels and `ak fc preflight` to decode Betaflight arming-disable flags (failsafe and receiver-failsafe bits make preflight exit nonzero).

`ak radio teleop` sends live keyboard control through a CRSF transmitter. It starts disarmed; press Enter to arm after the low-throttle hold. `A`/`D`, `W`/`S` and `Q`/`E` step roll, pitch and yaw, `R`/`F` adjust throttle, `C` centres the sticks, and `X` panic-disarms and exits. Timeout, Ctrl-C, panic and transport errors all attempt a final disarmed frame. It is bounded by `--duration` and requires `--write --confirm-arm` (`ak teleop` remains simulator-only).

`ak doctor` lists `/dev/serial/by-id` aliases, raw ACM/USB paths, permissions and installed protocol extras without opening any ports. Add `--probe PATH` for a read-only check (tries CRSF device info, Aerial Kit AKP, then Betaflight MSP).

See [docs/PROTOCOLS.md](docs/PROTOCOLS.md) for framing, transport and safety details, and [docs/RADIO-BENCH.md](docs/RADIO-BENCH.md) for native-USB radio monitor, drive, capture, telemetry injection and two-board bench workflows.

## Licence

The Python/ROS stack and existing link projects retain the root [MIT licence](LICENSE). AK flight-controller firmware and the web configurator are **GPL-3.0-or-later**, each with its own [firmware](firmware/LICENSE) and [configurator](apps/configurator/LICENSE) licence. Third-party notices stay with their components.
