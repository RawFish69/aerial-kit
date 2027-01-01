# AK Firmware

The custom C flight controller for the **Feather F405**, the **AERIALKIT_F405** and **AERIALKIT_GHF435** boards and the **ESP32** devkits. This directory contains the runtime source and board build files. Older radio/link projects are in [legacy/](legacy/README.md).

Custom radio hardware has its own board-specific firmware projects. The
first is [ELRS USB TX Rev A3](elrs-usb-tx-rev-a3/README.md), with an RF-off
diagnostic and separate ExpressLRS TX and RX images.

## Feather F405

Install GNU Make, Python 3 and ARM GNU Toolchain. Put `arm-none-eabi-*` on PATH, then:

```sh
cd firmware
make
make check
```

The default image is `build/feather/aerialkit-feather-f405.bin`. Set `CROSS=/path/to/toolchain/bin/arm-none-eabi-` if needed; image checks also require that toolchain directory on PATH. `EXTRA_CFLAGS` selects fitted-hardware options and diagnostic instruments. Build a different variant in a separate OUT directory.

Feather F405 includes its pin map and BNO055/LSM6DSO support. Check the physical sensor address, I2C wiring and board diagnostics before relying on it. The firmware has not been flown.

## AERIALKIT_F405

The WeAct STM32F405RGT6 core board, with the same toolchain:

```sh
cd firmware
make BOARD=AERIALKIT_F405 all check
```

The image is `build/f405/aerialkit-f405.bin`. Barometer and pack divider are compiled out unless `EXTRA_CFLAGS="-DAK_BOARD_BARO_FITTED=1 -DAK_BOARD_VBAT_FITTED=1"` says they are fitted. Pins are in [board.h](src/boards/AERIALKIT_F405/board.h). The firmware has not been flown.

## AERIALKIT_GHF435

The JHEMCU GHF435 AIO V2, an AT32F435 board:

```sh
cd firmware
make BOARD=AERIALKIT_GHF435 all check
```

The image is `build/ghf435/aerialkit-ghf435.bin`. Read the [bring-up notes](docs/26-ghf435-bringup.md) before putting it on a board, and the [board header](src/boards/AERIALKIT_GHF435/board.h) for which pins have been verified. The firmware has not been flown.

## ESP32DEV

Install ESP-IDF and source its `export.sh`, then:

```sh
cd firmware/ports/esp32
idf.py set-target esp32
idf.py build
```

`ESP32DEV` is the default. `ESP32C3DEV` and `ESP32S3DEV` are built from the same project, each in its own build directory with its chip's sdkconfig fragment:

```sh
idf.py -B build-s3 -DAK_BOARD=ESP32S3DEV -DSDKCONFIG=build-s3/sdkconfig \
       -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.s3" build
```

Use `c3` in the same places for the C3. CI builds all three; none of the C3 and S3 builds has run on hardware. Check the pins before wiring: `python3 tools/board_resources.py` lists the clash that appears once sensors are fitted on the C3. There is no ESP32-S2 board: its Wi-Fi image does not fit the chip's memory yet. The default network profile supports the emulated Ethernet environment; use `sdkconfig.wifi` for a physical devkit's Wi-Fi build. See the [firmware guide](../docs/flight-controller-firmware.md) for both invocations.

See [current runtime and protocol notes](docs/35-public-runtime-sync.md) and the
[Feather pin map](docs/34-feather-pinmap.md).

## Configure and verify

- [Web configurator](../apps/configurator/README.md)
- [Firmware guide and target status](../docs/flight-controller-firmware.md)
- [Source](src/) - portable core, STM32F405/AT32F435/ESP32 ports and seven board profiles
- [Historical design/evidence](docs/) - records from the full verification tree

Run the C unit tests with `make -C firmware/tests -j2` from the repository root; they need only a host C compiler. Python protocol clients are under `tools/`; the simulator-based ones run against the simulated firmware, which `make -C firmware host` builds. Some quadrotor simulator sessions are still marked as known failures.

Supported boards are the Feather F405, the AERIALKIT_F405, the AERIALKIT_GHF435 and the ESP32, ESP32-C3 and ESP32-S3 devkits.

## Licence

AK firmware is GPL-3.0-or-later; see [LICENSE](LICENSE). The archived projects in `legacy/` retain their existing licensing.
