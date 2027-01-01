# AK Firmware

The custom C flight controller for the **Feather F405** and the **ESP32** devkits. This directory contains the runtime source and board build files. Older radio/link projects are in [legacy/](legacy/README.md).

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

## ESP32DEV

Install ESP-IDF and source its `export.sh`, then:

```sh
cd firmware/ports/esp32
idf.py set-target esp32
idf.py build
```

`ESP32DEV` is the default. `ESP32C3DEV`, `ESP32S2DEV` and `ESP32S3DEV` are built from the same project, each in its own build directory with its chip's sdkconfig fragment:

```sh
idf.py -B build-s3 -DAK_BOARD=ESP32S3DEV -DSDKCONFIG=build-s3/sdkconfig \
       -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.s3" build
```

Use `c3` or `s2` in the same places for the other two. Those three have not been built from this tree. Check the pins before wiring: on `ESP32S2DEV` the status LED and servo 1 share GPIO 15, and `python3 tools/board_resources.py` lists that and the clashes that appear once sensors are fitted on the C3 and S2. The default network profile supports the emulated Ethernet environment; use `sdkconfig.wifi` for a physical devkit's Wi-Fi build. See the [firmware guide](../docs/flight-controller-firmware.md) for both invocations.

See [current runtime and protocol notes](docs/35-public-runtime-sync.md) and the
[Feather pin map](docs/34-feather-pinmap.md).

## Configure and verify

- [Web configurator](../apps/configurator/README.md)
- [Firmware guide and target status](../docs/flight-controller-firmware.md)
- [Source](src/) - portable core, STM32F405/ESP32 ports and five board profiles
- [Historical design/evidence](docs/) - records from the full verification tree

Run the C unit tests with `make -C firmware/tests -j2` from the repository root; they need only a host C compiler. Python protocol clients are under `tools/`; the simulator-based ones need a simulator that is not in this repository.

Supported boards are the Feather F405 and the ESP32, ESP32-C3, ESP32-S2 and ESP32-S3 devkits.

## Licence

AK firmware is GPL-3.0-or-later; see [LICENSE](LICENSE). The archived projects in `legacy/` retain their existing licensing.
