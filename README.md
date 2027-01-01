# <img src="apps/configurator/public/brand/aerialkit-rotor-a.svg" alt="" width="44"> Aerial Kit

**UAS Controller, Planner, Simulator, Firmware & Configurator** - an open-source stack for aerial robots, from planning a path in simulation to configuring the flight controller.

## Demo

### Custom 2.4 GHz LoRa / ELRS radio hardware

The Aerial Kit 2.4 GHz USB transceiver is a fabricated
**ESP32-S3-MINI-1U + SX1280 + RFX2401C** four-layer board. Its paired firmware
includes an RF-off hardware diagnostic and a dual-role ExpressLRS image: one
file holds TX and RX, and a switch picks the role at reset. It is built from a
pinned upstream revision.

<p align="center">
  <img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-tx-1200.png" alt="Fabricated Aerial Kit ELRS USB TX Rev A3 boards" width="82%">
</p>

Fabricated Rev A3 boards: ESP32-S3 module and USB-C side, alongside the
SX1280/RFX2401C RF and control side.

<table>
  <tr>
    <td width="50%" align="center"><img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-pcb-front-720.png" alt="Aerial Kit ELRS USB TX Rev A3 PCB front"></td>
    <td width="50%" align="center"><img src="hardware/overlays/elrs-usb-tx/rev-a3/previews/ak-pcb-back-720.png" alt="Aerial Kit ELRS USB TX Rev A3 PCB back"></td>
  </tr>
  <tr>
    <td valign="top"><em>Rev A3 front: USB-C, ESP32-S3 module, role select, boot control and breakout pads.</em></td>
    <td valign="top"><em>Rev A3 back: SX1280 transceiver, RFX2401C front end, RF matching network and U.FL output.</em></td>
  </tr>
</table>

[Hardware sources and pinout](hardware/overlays/elrs-usb-tx/rev-a3/) ·
[Diagnostic and dual-role ExpressLRS firmware](firmware/elrs-usb-tx-rev-a3/)

### MuJoCo simulation

Each of these is a closed-loop flight in MuJoCo, drawn off-screen: the
controller flies the simulated vehicle, and the camera and props follow its
state. [How to render them](examples/showcase/).

<p align="center">
  <img src="docs/showcase/twin_turn_loop.webp" alt="Grey and orange twin-motor flying wing banked in a turn over fields and conifers, seen from behind" width="100%">
</p>

*Twin-pusher flying wing (240 mm) holding a 34 m radius turn with L1/TECS guidance.*

<p align="center">
  <img src="docs/showcase/single_climb.webp" alt="Single-motor flying wing banked in a climbing turn, a dashed orange line marking the path it has flown" width="100%">
</p>

*Single-motor wing (434 mm) in a climbing turn; the dashed line is the path it has flown.*

<p align="center">
  <img src="docs/showcase/forest_flight_loop.webp" alt="5-inch quadrotor following a dashed blue planned path between conifers" width="100%">
</p>

*5" quad through a forest: A\* finds the route, a minimum-snap trajectory smooths
it (dashed blue) and the geometric SE(3) controller flies it.*

<table>
  <tr>
    <td width="50%"><img src="docs/showcase/forest_flight.webp" alt="Still of the quadrotor in the forest: flown path in orange behind it, planned path in blue ahead" width="100%"></td>
    <td width="50%"><img src="docs/showcase/twin_turn.webp" alt="Still of the twin-motor wing in its turn" width="100%"></td>
  </tr>
  <tr>
    <td valign="top"><em>Flown path in orange, the plan ahead in blue.</em></td>
    <td valign="top"><em>The twin wing's ribs, elevons and pusher props.</em></td>
  </tr>
</table>

The two wings are drawn from their CAD designs. Their mass, inertia,
aerodynamic and thrust values are estimates, not measurements, so these flights
do not predict how the real aircraft will fly.

### Web configurator

[**Open the configurator**](https://rawfish69.github.io/aerial-kit/) · [Guide](docs/web-configurator.md)

Live attitude, receiver, sensors and parameter editing in the browser, over USB. Screenshots use the built-in demo board.

<table>
  <tr>
    <td width="50%"><img src="docs/configurator-classic.jpg" alt="Aerial Kit Configurator in the Classic theme: the demo board's attitude in 3D, with the About text file open" width="100%"></td>
    <td width="50%"><img src="docs/configurator-og.jpg" alt="Aerial Kit Configurator in the OG theme: the same view in 95/98 style" width="100%"></td>
  </tr>
  <tr>
    <td><em>Classic theme.</em></td>
    <td><em>OG theme. A dark Modern theme is the default.</em></td>
  </tr>
</table>

### Hovering & Landing (IMU + Barometer + GPS)

https://github.com/user-attachments/assets/44837663-b281-45db-9803-5aaa9812833d

*Autonomous hover and landing, commanded over the CRSF/ESP-NOW link. The state estimate fuses IMU
attitude, barometric altitude, and GPS position.*

### ROS navigation

<p>
  <img src="docs/sim_demo_1.png" alt="ROS2 Gazebo simulation demo" width="98%">
</p>


## What's in this repo

- **Controller** - standalone Python and ROS 2 control: PID, LQR, MPC, constrained MPC and MPPI, plus L1/TECS for fixed wing. The [`uav_control`](ros2_ws/src/uav_control/README.md) ROS 2 package flies missions with the constrained MPC or MPPI.
- **Planner** - straight, A*, RRT, RRT* and Dubins paths with shared terrain models.
- **Simulator** - Python simulation without ROS, plus ROS 2 fast, Gazebo and MuJoCo backends: FPV, micro long-range, research hex/octo multirotors and twin/single-motor flying wings, flyable autonomously or by keyboard.
- **AK Firmware** - our custom C flight controller, for the Feather F405 and ESP32 boards, with a portable control core and image checks.
- **ELRS USB TX Rev A3** - custom ESP32-S3 + SX1280 + RFX2401C transceiver
  hardware and pinned ExpressLRS firmware target.
- **Web configurator** - live attitude, diagnostics and parameter editing over USB or a local bridge; includes a demo board.

The ROS-free control package is also on [PyPI](https://pypi.org/project/aerial-kit/): `pip install aerial-kit` or `pip install "aerial-kit[sim]"`.

## Autopilot & firmware support

| Platform | Integration | Guide |
| --- | --- | --- |
| **AK Firmware** | Custom flight-controller firmware + web configurator | [Guide](docs/flight-controller-firmware.md) |
| Betaflight | CRSF over ESP-NOW / UDP relay | [Guide](docs/HARDWARE.md) |
| PX4 | MAVLink over USB / UART / telemetry radio | [Guide](ros2_ws/src/mavlink_bridge/README.md) |
| ArduPilot | MAVLink through the same backend | [Guide](ros2_ws/src/mavlink_bridge/README.md) |
| ESP32 radio links | ESP-NOW, ELRS, LoRa and GPS | [Guide](firmware/legacy/README.md) |
| **Aerial Kit ELRS USB TX Rev A3** | Custom hardware, RF-off diagnostic, dual-role ELRS image and native-USB bench tools | [Firmware](firmware/elrs-usb-tx-rev-a3/README.md) · [Bench](docs/RADIO-BENCH.md) |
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

Use `--radio /dev/ttyUSB0` with `fc` to carry Aerial Kit requests over an ELRS
link. `fc` auto-detects Aerial Kit AKP and Betaflight MSP; `--protocol akp` or
`--protocol betaflight` removes the probe wait. MSP has no command that lists
all setting names, so Betaflight settings are read by name. Mutations require
`--write`; omitting it refuses before a frame is sent, and the CLI also refuses
configuration writes while the board reports itself armed. A successful
Betaflight setting reply is the read-back, while save remains a separate
`MSP_EEPROM_WRITE` operation. Bind and UID writes reconnect after the module
reboot and fail unless the six-byte UID reads back exactly. `aerial-kit-link`,
`aerial-kit-sim` and `aerial-kit-teleop` remain compatibility commands; new
scripts should use `ak`.

Betaflight MSP status does not contain a receiver-link-live field. `ak fc
status` therefore prints `link=unknown` for Betaflight instead of inferring a
healthy link from a successful USB response. Use `ak fc rc` for a fresh channel
observation and `ak fc preflight` to decode Betaflight arming-disable flags;
failsafe and receiver-failsafe bits make preflight exit nonzero.

`ak radio teleop` is the live keyboard path through a CRSF transmitter. It
starts disarmed; press Enter to arm after the low-throttle hold. A/D, W/S and
Q/E step roll, pitch and yaw, R/F change throttle, C neutralises the sticks,
and X immediately disarms and exits. Timeout, Ctrl-C, panic and transport
errors all attempt a final disarmed frame. The command is bounded by
`--duration` and requires both `--write` and `--confirm-arm`. The existing
`ak teleop` command remains simulator-only.

`ak doctor` lists `/dev/serial/by-id` aliases, raw ACM/USB paths, read/write
permissions and optional protocol dependencies without opening a port. Add
`--probe PATH` only when a read-only identification attempt is intended; it
tries CRSF device information, Aerial Kit AKP and Betaflight MSP in that order.

See [docs/PROTOCOLS.md](docs/PROTOCOLS.md) for framing,
transport and safety details. Native-USB radio monitor, drive, capture,
telemetry injection and two-board evidence are covered in
[docs/RADIO-BENCH.md](docs/RADIO-BENCH.md).

## Licence

The Python/ROS stack and existing link projects retain the root [MIT licence](LICENSE). AK flight-controller firmware and the web configurator are **GPL-3.0-or-later**, each with its own [firmware](firmware/LICENSE) and [configurator](apps/configurator/LICENSE) licence. Third-party notices stay with their components.
