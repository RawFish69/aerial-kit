# AK firmware

[Source and quick start](../firmware/README.md) - [Web configurator](web-configurator.md)

AK firmware is the custom flight-controller runtime in `firmware/`. This public tree includes six profiles (none yet flight-tested on real hardware):

| Target | Build | Hardware status |
| --- | --- | --- |
| Feather F405 (`FEATHER_F405`) | ARM GNU Toolchain + Make | Pin map and BNO055/LSM6DSO support; verify the physical sensor/address/wiring on your board; not flown |
| WeAct STM32F405RGT6 core board (`AERIALKIT_F405`) | ARM GNU Toolchain + Make | Builds and passes the image check; clock/USB checked on a board (DShot only, no PWM motor output); see `firmware/src/boards/AERIALKIT_F405/board.h`; not flown |
| JHEMCU GHF435 AIO V2 (`AERIALKIT_GHF435`) | ARM GNU Toolchain + Make | Builds and passes the image check; receiver UART, GPS pin swap and ICM-42688P checked on a board; see `firmware/src/boards/AERIALKIT_GHF435/board.h`; not flown |
| ESP32 devkit (`ESP32DEV`) | ESP-IDF | ESP32 runtime port; physical devkit validation remains separate from recorded emulator results; not flown |
| ESP32-C3 and S3 devkits (`ESP32C3DEV`, `ESP32S3DEV`) | ESP-IDF | Same port; built in CI, not run on hardware |

The C runtime includes control, estimation, flight-state handling, parameters and the configuration protocol. The STM32F405, AT32F435 and ESP32 architecture ports are included. The older PlatformIO projects live in [firmware/legacy/](../firmware/legacy/README.md).

## Feather F405

Install Make, Python 3 and ARM GNU Toolchain, with `arm-none-eabi-*` on PATH:

```sh
cd firmware
make
make check
```

The default is `FEATHER_F405`, part `stm32f405rg`. Images are written to `build/feather/`. An absolute `CROSS` prefix can select the compiler; add its directory to PATH for symbol checks. Use separate output directories for compile-time variants.

## AERIALKIT_F405 and AERIALKIT_GHF435

The same toolchain and commands, naming the board:

```sh
cd firmware
make BOARD=AERIALKIT_F405 all check
make BOARD=AERIALKIT_GHF435 all check
```

Images are written to `build/f405/` and `build/ghf435/`. Neither board offers bidirectional DShot.

## ESP32

Install ESP-IDF and activate it by sourcing its `export.sh`:

```sh
cd firmware/ports/esp32
idf.py set-target esp32
idf.py build
```

The default configuration uses emulated Ethernet. For a physical devkit's Wi-Fi build, from the same directory:

```sh
idf.py -B build-wifi -DSDKCONFIG=build-wifi/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.wifi" build
```

Configure credentials through the parameter interface. Never commit credentials into a board definition or sdkconfig.

The C3 and S3 build the same way, each in its own build directory:

```sh
idf.py -B build-s3 -DAK_BOARD=ESP32S3DEV -DSDKCONFIG=build-s3/sdkconfig \
  -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.s3" build
```

## Configuration and evidence

Use the [web configurator](web-configurator.md) for identity, attitude, sensor diagnostics and parameters. Stage edits, send them to the board, then save to flash. The demo transport needs no hardware.

Image checks verify layout and symbols. They do not verify I2C, output waveforms, servo/ESC wiring or failsafe. No flight qualification is claimed. Historical core/register tests and host simulations were run against the full development tree; that larger C harness is not included here. Simulator-based Python tools and optional app SITL tests can use an externally built simulator.

## Licence

The runtime is [GPL-3.0-or-later](../firmware/LICENSE), separate from the root MIT-licensed Python/ROS package and existing archived link projects.

## Simulated firmware

`make -C firmware test` runs the unit tests, the host checks, every simulator
session, the parser fuzzer and the protocol clients against the simulated
firmware. `make -C firmware sil` runs the sessions alone, `make -C firmware
sanitize` repeats them under asan and ubsan, and `firmware/scripts/ci.sh` runs
every stage and writes `ci-report/`. The simulator sources are in
`firmware/tools/host/`.

Ten sessions are known failures, marked in `firmware/scripts/sil.sh`: nine
where a quadrotor does not confirm its heading in time, or at all, to fly a
return or a mission, and one where a wing yaws harder in a turn than the check
allows. They are reported as `KNOWN`, not as passes.
