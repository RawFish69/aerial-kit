# Native-USB CRSF radio bench

`ak radio` (with `aerial-kit-link` kept as a compatibility alias) provides
bounded CRSF bench tools over `aerial_kit.comms.crsf` for the **AerialKit
2.4GHz LoRa Transceiver** — running ExpressLRS today, and built to support
AerialKit protocols too. On Rev A3 hardware, the USB-only bench uses native
USB-CDC on both endpoints:

- TX logical host rate: 400000 baud.
- RX logical FC-facing rate: 420000 baud.
- CDC may ignore baud; the logical value names the endpoint behaviour.
- Serial ports end up with DTR and RTS deasserted. Both stay asserted until the
  port is open, then RTS is released before DTR, so an ESP32-S3 on native USB
  never sees its reset state (RTS asserted, DTR released). Tested with a fake
  port; still to be checked on a Rev A3 board.
- Decoders resynchronize on CRSF address byte `0xC8`.

ROM or bootloader text is not CRSF. A port that resets while opening may emit
that text first; the decoder discards it until a valid frame begins.

## Commands

```bash
# A real DEVICE_INFO response is required.
ak radio status --port /dev/ttyACM0 --baud 400000

# Read-only endpoint discovery. Without --probe this does not open a port.
ak doctor
ak doctor --probe /dev/ttyACM0

# Read the MSP RXTX UID with a four-second window and one post-reconnect retry.
ak radio uid --port /dev/ttyACM0 --baud 400000 --role tx
ak radio uid --port /dev/ttyACM1 --baud 420000 --role rx

# Force a reset/open and capture the role's RF boot identity: UID seed,
# packet-rate enum, FHSS first channel, initial frequency and FEM pin state.
ak radio diag --port /dev/ttyACM0 --baud 400000 --role tx --json tx-boot.json
ak radio diag --port /dev/ttyACM1 --baud 420000 --role rx --json rx-boot.json

# During a drive/receive run, sample GPIO6/7 transitions, SX1280 IRQ state,
# instantaneous RSSI and the last packet statistics once per second.
ak radio diag --port /dev/ttyACM1 --role rx --duration 12 \
  --watch-rf --json rx-rf.json

# Set one shared phrase on each endpoint. Each command reads the old UID,
# writes, reconnects, and refuses success without an exact six-byte readback.
ak radio bind-phrase replace-with-your-phrase \
  --port /dev/ttyACM1 --baud 420000 --role rx --write
ak radio bind-phrase replace-with-your-phrase \
  --port /dev/ttyACM0 --baud 400000 --role tx --write

# A direct six-byte UID is also supported and has the same gates/readback.
ak radio set-uid AA:BB:CC:DD:EE:FF \
  --port /dev/ttyACM0 --baud 400000 --role tx --write

# Decode all valid CRSF traffic and preserve counters as JSON evidence.
ak radio monitor \
  --port /dev/ttyACM0 --baud 400000 --duration 5 --json monitor.json

# Send 26-byte RC_CHANNELS_PACKED frames at 150 Hz.
ak radio drive \
  --port /dev/ttyACM0 --baud 400000 \
  --hz 150 --duration 10 --pattern arm-test --write --json drive.json

# A Betaflight vehicle with arm on AUX1/CH5 and its mode switch on CH7.
ak radio drive \
  --port /dev/ttyACM0 --baud 400000 \
  --profile betaflight --pattern arm-test --write

# Hold an explicit roll,pitch,yaw,throttle setpoint after the arm sequence.
# This is bounded bench control and always sends a safe throttle-low/arm-low
# sequence on exit.
ak radio drive \
  --port /dev/ttyACM0 --profile betaflight --duration 2 \
  --sticks 0.2,0,0,0.35 --confirm-arm --write --json stick-test.json

# Bounded live keyboard control through the transmitter. The stream starts
# disarmed; press Enter to arm after the low-throttle hold.
ak radio teleop \
  --port /dev/ttyACM0 --profile betaflight --duration 30 \
  --write --confirm-arm --json teleop.json

# Capture FC-facing receiver frames and channels.
ak radio capture \
  --port /dev/ttyACM1 --baud 420000 --duration 10 --json capture.json

# Inject validated attitude, battery, GPS and barometer telemetry.
ak radio inject \
  --port /dev/ttyACM1 --baud 420000 \
  --file protocols/vectors/crsf.json --write --json inject.json

# The bench first proves that TX and RX report the same non-zero UID.
# RF PASS still requires observed RX RC and link statistics.
ak radio bench \
  --tx /dev/ttyACM0 --rx /dev/ttyACM1 \
  --duration 15 --json bench.json --write
```

The guided pair command performs both phrase writes/readbacks and then the
two-board bench as one bounded run:

```bash
ak radio pair --tx /dev/ttyACM0 --rx /dev/ttyACM1 \
  --phrase "replace-with-your-phrase" --duration 15 \
  --json pair.json --write
```

Use `--json -` for JSON on standard output. Human output remains a compact
summary; JSON is stable and sorted.

The complete two-endpoint acceptance helper is:

```bash
python3 firmware/tools/verify_uid_binding.py \
  --tx /dev/ttyACM0 --rx /dev/ttyACM1 \
  --phrase "replace-with-your-phrase" --write --confirm --rf-duration 15 \
  --json uid-binding.json
```

Omit `--write --confirm` for a read-only UID comparison. With both flags, the
helper writes the same phrase to RX and TX sequentially, waits for each reboot,
requires exact readback from both, and only then starts the two-board drive.

To evaluate captured diagnostic or `AK-BOOT`/`AK-RF` serial logs offline into a
PASS/FAIL JSON report:

```bash
python3 firmware/elrs-usb-tx-rev-a3/tools/parse_bench_log.py \
  captured.log --expected-role tx --json bench-log-report.json
```

### Offline AK-Link 2.4 (`ak-lora`) host verification

The native `ak-lora` protocol stack (SX1280 driver, FHSS hop-sync recovery,
ESP32-S3 HAL adapter, and host/FC bridge) is **host-tested only** and has not
been compiled with ESP-IDF or flashed on physical hardware. ExpressLRS 4.1.0
release `9b48f01f` remains the production RF image. Run the host suite and
offline JSON/JSONL telemetry analyzer without touching serial hardware:

```bash
python3 -m pytest firmware/elrs-usb-tx-rev-a3/tests/test_ak_lora.py -v
python3 firmware/elrs-usb-tx-rev-a3/tests/ak_lora_bench_analyzer.py \
  firmware/elrs-usb-tx-rev-a3/tests/fixtures/ak_lora_telemetry_sample.json \
  --json ak-lora-report.json
```

Reports are tagged `"hardware_status": "host_simulation_only"` unless an input
log explicitly records a different source. See
[`firmware/elrs-usb-tx-rev-a3/ak-lora/README.md`](../firmware/elrs-usb-tx-rev-a3/ak-lora/README.md).

## Evidence rules

`radio drive` establishes only that valid RC frames were written and that the
configured arm sequence completed. It reports received telemetry and link
statistics if observed, but its TX-only result leaves RX capture and RF link
as `NOT TESTED`.

`radio capture` fails when no valid RC frame arrives. It distinguishes:

- no bytes;
- resynchronization/framing traffic without valid RC;
- CRC errors;
- valid RC frames and their cadence.

When RF does not acquire, compare `radio diag` from both roles before changing
power or antennas. `uid`, `seed`, `crc`, `rate_enum`, `fhss0` and `freq` must
describe the same 2.4 GHz configuration. RX is expected to cycle
`rate_enum` while searching; TX reports the configured rate it is actually
transmitting. `txen`/`rxen` describe the FEM pins at boot, and `conn` is the
ExpressLRS connection-state enum.

`radio inject` rejects malformed, partial, non-telemetry and mutation frames.
Injection proves the sequence was sent, not that RF forwarded it.

`radio bench` marks `rf_link` PASS only when receiver RC frames and link
statistics are observed. Command transmission alone cannot produce RF PASS.
A single transceiver may still pass USB identity and device-information checks,
but cannot establish a two-endpoint RF link.

## Safety

All commands that transmit RC, arm, inject or run a two-board bench require
`--write`. `radio bench`
refuses mismatched or all-zero endpoint UIDs before transmitting RC. Arm
patterns wait at low throttle for longer than the firmware's
500 ms arm hold. Every drive exit path, including timeout and Ctrl-C, sends a
throttle-low/armed frame followed by an arm-low frame before returning.

`--profile aerial-kit` keeps the Aerial Kit default of arm on CH6 and mode on
CH5. `--profile betaflight` uses the bench-verified arm default of CH5 and the
workflow's mode default of CH7, which must still be checked against the
vehicle's Betaflight modes tab. `--arm-channel`, `--mode-channel` and
`--velocity-channel` override those defaults for a particular vehicle.

`--sticks` is a second explicit control gate on top of `--write`: it also
requires `--confirm-arm`, waits for a throttle-low arm hold, then holds the
requested normalised values for the bounded duration. Do not use the bounded
bench command as an in-flight stick controller; its exit path disarms.

`radio teleop` is the live keyboard path. A/D, W/S and Q/E step roll, pitch and
yaw, R/F change throttle, C centres all sticks, and X panic-disarms and exits.
Ctrl-C, timeout, panic and transport failure all attempt a final disarmed
frame. It requires an interactive terminal plus `--write --confirm-arm`; the
command starts disarmed and Enter is still required before the arm hold. A
sent arm request is not evidence that the flight controller armed.

### Keyboard teleop acceptance

Keep the vehicle restrained and props off for the first session. Confirm the
flight-controller arm channel and mode channel before sending RC.

1. Run `ak fc preflight` and resolve every nonzero exit.
2. Run `ak radio status`; record the TX path, product, firmware and role.
3. Start the bounded session with the transmitter at minimum power and
   antennas or loads attached:

   ```bash
   ak radio teleop --profile betaflight --duration 30 \
     --write --confirm-arm --json teleop.json
   ```
4. Before pressing Enter, confirm the receiver reports disarmed and the report
   stream is being written at the requested rate.
5. Press Enter and leave throttle at zero through the arm hold. Do not increase
   throttle for this first pass.
6. Press X. Require `stop_reason=panic` and `disarmed_at_end=true` in the JSON.
7. Repeat with Ctrl-C and with the bounded timeout. Both must leave the FC
   disarmed.

Do not call teleop hardware-ready until the receiver endpoint independently
observes the RC stream and link statistics. A transmitted frame or a sent arm
request alone is not a PASS.

Use antennas or 50-ohm loads and minimum RF power for physical testing. Do not
change the Rev A3 role switch while powered.

## Current Rev A3 accepted release artifact

The bench-confirmed G-R-B operational order, labeled role mapping
(`GPIO4` high = TX, `GPIO4` low = RX), and UID-persistence fix are frozen in
release `9b48f01f`:

```text
size: 8331264 bytes
sha256: 9b48f01f522783d872b72f36c69c7171bcc851e2fcbfe5f60cb717efcb0331b4
flash offset: 0x0
bootloader: bootloader_qio_80m.elf / qio_qspi
```

Release metadata is in
[`firmware/elrs-usb-tx-rev-a3/releases/9b48f01f/README.md`](../firmware/elrs-usb-tx-rev-a3/releases/9b48f01f/README.md).
Replacement pair A+B (`90:70:69:28:56:E4` TX, `90:70:69:27:20:38` RX) passed
250 Hz / 25 mW link, telemetry, solid blue TX / green RX connected LEDs, and
power cycle 1 of 3 in
[`evidence/rev-a3-uid-binding-2026-11-19.md`](evidence/rev-a3-uid-binding-2026-11-19.md).
TX board A also passed the props-off Betaflight receiver check in
[`evidence/rev-a3-real-drone-bench-2026-11-20.md`](evidence/rev-a3-real-drone-bench-2026-11-20.md).
Power cycles 2-3, flight, and range/attenuation remain NOT TESTED; board C
(`90:70:69:27:20:64`) is excluded due to bridged `RADIO_BUSY`/`RADIO_DIO1`.
Earlier records
[`evidence/rev-a3-rx-role-hang-fix-2026-11-19.md`](evidence/rev-a3-rx-role-hang-fix-2026-11-19.md)
(`7c671442`) and
[`evidence/rev-a3-role-inverted-final-2026-11-19.md`](evidence/rev-a3-role-inverted-final-2026-11-19.md)
are superseded.
