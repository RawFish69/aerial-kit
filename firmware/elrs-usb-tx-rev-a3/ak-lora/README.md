# AK-Link 2.4 (`ak-lora`) — Native AerialKit LoRa Protocol Module

Portable, zero-allocation C++17 framing, AKP tunnel reassembly, and link/failsafe
supervision for running native AerialKit protocols on the **AerialKit 2.4GHz
LoRa Transceiver** (Rev A3 hardware: ESP32-S3-MINI-1U + SX1280 + RFX2401C).

Status: **host-tested protocol, SX1280 driver, FHSS hop-sync recovery,
ESP32-S3 HAL adapter, host/FC bridge runtime, standalone TX/RX app loop, and
two-node end-to-end/stress simulation layer**. Production RF today continues
to run the bench-tested ExpressLRS 4.1.0 dual-role release (`9b48f01f`);
`ak-lora` has been exercised only against host mock SX1280 / ESP32-S3 nodes
and a simulated lossy 2.4 GHz RF air channel and has **not** been compiled with
ESP-IDF or flashed/tested on physical hardware yet (pending Rev A3 bench run).

## Hardware contract (`include/ak_lora_rev_a3.h`)

- Pin assignments match [`esp32-pin-map.csv`](../../../hardware/overlays/elrs-usb-tx/rev-a3/data/esp32-pin-map.csv)
  and are cross-checked offline by `tests/test_rev_a3_consistency.py`.
- `clamp_sx1280_drive_dbm()` clamps all TX power requests to `[-18, +5]` dBm so
  no path can overdrive the RFX2401C PA input limit (`+5 dBm`).
- `fem_pins_for_mode()` enforces Skyworks RFX2401C Table 6 (`TXEN=1/RXEN=0` for
  TX, `TXEN=0/RXEN=1` for RX, `0/0` for shutdown; never both asserted).
- `role_switch_matches()` enforces the Rev A3 labeled switch polarity (`GPIO4`
  high = TX, `GPIO4` low = RX). On mismatch, `LinkSupervisor` latches
  `RoleFault` and forces `FemMode::Shutdown`.

## Over-the-air frame layout (`include/ak_lora_link.h`)

Every packet fits inside the 255-byte SX1280 FIFO:

| Offset | Size | Field | Description |
| --- | ---: | --- | --- |
| `0` | 2 B | `magic` | `0x41 0x4B` (`"AK"`) |
| `2` | 1 B | `version` | Protocol version (`1`) |
| `3` | 1 B | `pkt_type` | `0x01` RC channels, `0x02` AKP tunnel, `0x03` link stats, `0x04` heartbeat, `0x05` bind |
| `4` | 4 B | `link_id` | Bound 32-bit link ID (little-endian, non-zero) |
| `8` | 2 B | `seq` | Monotonic 16-bit sequence number (little-endian) |
| `10` | 1 B | `flags` | `bit0` armed, `bit1` failsafe, `bit2` tunnel-first, `bit3` tunnel-last |
| `11` | 1 B | `payload_len` | `0..241` bytes |
| `12` | `N` B | `payload` | Packet payload |
| `12+N` | 2 B | `crc16` | CRC-16/CCITT-FALSE (little-endian) over bytes `0..(12+N-1)` |

- **RC channels (`0x01`)**: 22-byte packed 16×11-bit channels (`0..2047`),
  matching the CRSF channel packing layout.
- **AKP tunnel (`0x02`)**: carries raw `AA 55` AerialKit Protocol frames
  (segmented across `kFlagTunnelFirst` / `kFlagTunnelLast` chunks up to 512 B)
  without requiring CRSF MSP envelopes.
- **Link supervisor**: rejects unbound (`link_id == 0`), foreign, duplicate, or
  stale frames; tracks 32-packet sliding-window LQ; transitions `Connected` →
  `Failsafe` after timeout (`500 ms` default).

## SX1280 radio driver (`include/ak_sx1280_drv.h`)

- **Command framing**: zero-allocation builders for `SetStandby`,
  `SetRegulatorMode`, `SetPacketType` (LoRa/FLRC), `SetRfFrequency` (52 MHz
  crystal PLL conversion within 2.4 GHz ISM bounds), `SetTxParams` (strictly
  clamped to `[-18, +5]` dBm / register `[0, 23]`), `SetBufferBaseAddress`,
  `SetDioIrqParams`, `WriteBuffer` / `ReadBuffer`, `SetTx` / `SetRx`,
  `GetRxBufferStatus`, `GetIrqStatus` / `ClearIrqStatus`, and
  `GetPacketStatus` (LoRa RSSI/SNR and FLRC RSSI/error decoding).
- **Frequency hopping**: `ChannelHopTable` produces a deterministic,
  duplicate-free 2.4 GHz ISM channel sequence seeded from the bound `link_id`
  (40 channels at 2 MHz spacing by default, or up to 80 channels at 1 MHz
  spacing) with a fixed bind channel (`2402 MHz`).
- **RFX2401C safety & fault handling**: break-before-make switching always
  passes through `Shutdown (0/0)` between `Transmit (1/0)` and `Receive (0/1)`
  and never asserts `TXEN` and `RXEN` simultaneously. Deterministic BUSY
  timeouts (elapsed µs + poll cap), SPI errors, and `GPIO4` role mismatches all
  force immediate FEM shutdown; `RoleFault` stays latched permanently until
  reset/power-cycle.
- **DIO1 dispatch**: `poll_dio1()` classifies `TxDone`, `RxPacket`,
  `RxCrcError` (including combined `RxDone | CrcError`), `RxHeaderError`, and
  `Timeout`, feeding valid decoded frames and timeouts into `LinkSupervisor`.

## Host/FC bridge & two-node runtime (`include/ak_lora_bridge.h`)

Zero-allocation TDMA runtime bridging host USB-CDC/serial, flight-controller
UART, `ak_lora_link.h`, and `ak_sx1280_drv.h`:

```text
Host PC <-- CRSF 0x16/0x14 + AA 55 AKP --> TxBridge <-> Sx1280Driver
                                                            |
                                                      2.4 GHz ISM FHSS
                                                            |
FC UART <-- CRSF 0x16      + AA 55 AKP --> RxBridge <-> Sx1280Driver
```

- **Stream demux (`HostStreamDemux`)**: accepts interleaved CRSF frames
  (`0xC8`/`0xEA`/`0xEC`/`0xEE`, CRC-8/DVB-S2) and raw `AA 55` AKP frames
  (CRC-16/CCITT-FALSE, up to `262 B`), discards ASCII boot banners/noise, and
  recovers from bad CRCs or truncated frame gaps (`5 ms` CRSF, `50 ms` AKP).
- **Reliable multi-chunk AKP tunnel (`AkpTunnelSender` / `AkpTunnelReceiver`)**:
  adds a 4-byte stop-and-wait ARQ sub-header
  (`[msg_id][chunk_idx][chunk_count][chunk_len][data...]`) and compact 3-byte
  ACK packets (`flags |= kFlagTunnelAck`, bit 4) over `PacketType::AkpTunnel`
  while preserving `kFlagTunnelFirst` / `kFlagTunnelLast`. Retries lost data
  chunks and lost ACKs, deduplicates retransmissions, and validates full
  `AA 55` framing and CRC-16 before emitting to the FC UART or host.
- **TX bridge (`TxBridge`)**: drives synchronized `TX -> ListenDownlink` hop
  slots, prioritizes tunnel ACKs, alternates AKP chunks with RC frames so
  control stays responsive during transfers, signals upstream failsafe if host
  RC input goes stale, and emits CRSF `LINK_STATISTICS` (`0x14`, carrying the
  clamped SX1280 power register `0..23` in `uplink_tx_power` so drive dBm is
  recoverable) plus reassembled downlink AKP frames back to the host.
- **RX bridge (`RxBridge`)**: emits valid RC channels and 26-byte CRSF `0x16`
  frames, forces clean neutral/disarmed failsafe channels (`throttle=172`,
  `A/E/R=992`, `aux=172`) on link timeout, upstream failsafe flag, or
  `RoleFault`, supports Bind ACK loss recovery by returning to `2402 MHz` if
  no post-bind traffic arrives within two slots, forwards validated AKP frames
  to the FC UART, and relays FC AKP replies plus `LinkStats` telemetry back to
  TX in the reply window.
- **Safety**: `BridgeConfig::tx_drive_dbm` is clamped to `[-18, +5]` dBm before
  reaching `Sx1280Driver`, and any `GPIO4` role-switch mismatch permanently
  latches `RoleFault` and forces RFX2401C `FemMode::Shutdown (0/0)`.

## FHSS hop-sync recovery (`include/ak_lora_hop.h`)

Zero-allocation acquisition and resync controller integrated into `RxBridge`
without altering wire frames:

- **`Locked`**: re-anchors `anchor_ms_` to `(now_ms - rx_guard_ms)` on every
  accepted packet from the bound `link_id`, cancelling continuous clock drift
  automatically and tracking signed arrival phase error (`last_phase_err_ms()`).
- **Coasting**: holds the locked hop schedule across short fades up to
  `hop_resync_coast_ms` (`800 ms` default) so brief outages recover in a single
  slot without scanning delay.
- **`Acquiring` / `Resyncing`**: parks on one channel in the duplicate-free
  `ChannelHopTable` for `(hop_count + 2)` slots before stepping to the next
  channel (avoiding jammed frequencies). Because TX visits every channel once
  per cycle, rendezvous completes within `hop_count` slots using zero extra
  over-the-air bytes.
- **`Fault`**: permanently latched on `GPIO4` `RoleFault`; refuses
  `force_hop_resync()`, `start_acquire()`, `start_locked()`, and packet updates.

## Standalone TX/RX runtime loop (`include/ak_lora_app.h`)

Portable, zero-allocation top-level lifecycle wrapper (`AkLoraApp`) combining
`Esp32S3Sx1280Hal`, `Sx1280Driver`, `HopSyncController`, and
`TxBridge`/`RxBridge` over a minimal byte-stream seam (`AppSerialOps`):

```text
BootRoleCheck -> Binding / Acquiring -> Connected <-> Failsafe
       \________________________________________/
                         -> Fault (latched on RoleFault / init error)
```

- Samples `GPIO4` at boot and on every tick; mismatches permanently latch
  `AppState::Fault`, force RFX2401C `Shutdown (0/0)`, and emit a neutral,
  disarmed 26-byte CRSF `0x16` frame to the FC UART on RX.
- Bounds serial reads per tick (`4 × 64 B`) so noisy host/FC traffic cannot
  starve TDMA RF slot deadlines.
- Clamps `tx_drive_dbm` (`[-18, +5]` dBm) and `spi_clock_hz`
  (`[100 kHz, 18 MHz]`) before touching the HAL or radio driver.
- Host-tested only; pending ESP-IDF build and physical Rev A3 bench run.

## ESP32-S3 HAL adapter (`include/ak_lora_esp32s3_hal.h`)

Zero-allocation binding from `Sx1280Hal` to ESP32-S3 peripherals (`SPI2_HOST`,
mode 0, 8 MHz default / 18 MHz max, `GPIO10..13` SPI, `GPIO14` reset, `GPIO9`
falling-edge BUSY ISR, `GPIO8` rising-edge DIO1 ISR, `GPIO6`/`GPIO7` RFX2401C
enables, `GPIO4` pull-up role select matching `R26`).

- Compile-time `static_assert`s verify all 18 Rev A3 pin assignments against
  `ak_lora_rev_a3.h`, pin uniqueness on `ESP32-S3-MINI-1U-N8`, RFX2401C Table 6,
  `+5 dBm` max PA drive, `GPIO4` polarity, SPI clock ceiling, and the `26/255`
  WS2812 brightness cap.
- Runtime defense-in-depth refuses raw `SetTxParams` register values above `23`
  (`+5 dBm`), blocks `SetTx`/`SetRx` when FEM pins do not match the operation,
  enforces break-before-make `Shutdown (0/0)` transitions, and permanently
  latches `RoleFault` on any `GPIO4` mismatch.
- `EspIdfPlatformOps` provides the concrete ESP-IDF backend behind
  `#if defined(ESP_PLATFORM) && !defined(AK_LORA_NO_ESP_IDF)`; it has not yet
  been compiled with ESP-IDF or flashed on physical hardware.

## Running host tests

```bash
python3 -m unittest discover -s firmware/elrs-usb-tx-rev-a3/tests -p "test_ak_lora.py" -v
```

- `tests/native_ak_lora/test_ak_lora_link.cpp`: framing, AKP reassembly,
  RFX2401C safety contracts, and `LinkSupervisor` state machine.
- `tests/native_ak_lora/test_ak_sx1280_drv.cpp`: mock SX1280 SPI command
  framing, FEM switching traces, BUSY timeout handling, DIO1 dispatch, and FHSS.
- `tests/native_ak_lora/test_ak_lora_e2e.cpp`: full two-node end-to-end
  simulation (`Host PC <-> TxBridge <-> Mock SX1280 <-> Lossy RF Air Channel
  <-> Mock SX1280 <-> RxBridge <-> Mock FC`) covering bind handshake with ACK
  loss, continuous hopped RC control, multi-chunk round-trip AKP request/reply
  over packet loss and CRC corruption, link-loss failsafe entry/recovery, TX
  host RC timeout, FLRC mode, and `GPIO4` role-switch fault shutdown.
- `tests/native_ak_lora/test_ak_lora_esp32s3_hal.cpp`: mock ESP32-S3 platform
  test verifying pin-contract rejection, `SPI2_HOST` config & clock clamp,
  BUSY/DIO1 ISR routing (including brief pulse latch and auto-clear),
  RFX2401C break-before-make and illegal `1/1` rejection, HAL-level `+5 dBm`
  register clamp, `GPIO4` boot/runtime fault latch, and optional
  `--dump-telemetry` JSON emission from a two-node bridge run.
- `tests/ak_lora_bench_analyzer.py` + `tests/fixtures/ak_lora_telemetry_sample.json`:
  offline link-quality and AKP tunnel-latency JSON/JSONL analyzer producing
  PASS/FAIL/NOT_TESTED reports (explicitly marked `host_simulation_only`).
- `tests/native_ak_lora/test_ak_lora_app.cpp`: cross-layer `AkLoraApp`
  boot-to-flight lifecycle test loaded dynamically from
  `protocols/vectors/akp.json` and `protocols/vectors/crsf.json` verifying boot
  role-pin mismatch shutdown, byte-exact golden `AA 55` AKP and CRSF RC demux
  parity, dynamic bind, multi-chunk `captured_log_get_reply` round-trip over
  packet drop, blackout failsafe/recovery, runtime `GPIO4` `RoleFault` latch,
  and strict `+5 dBm` PA / RFX2401C Table 6 invariants.
- `tests/native_ak_lora/test_ak_lora_stress.cpp`: `HopSyncController` unit
  tests (uint32 wraparound, dwell stepping, phase error, permanent `Fault`
  latch), cold prebound acquisition across offset slots, `+3%`/`-3%` continuous
  clock drift, and a deterministic 1,500-slot randomized stress run with packet
  drops, CRC errors, a 900 ms fade + `+13`-slot clock jump triggering
  `Locked -> Resyncing -> Locked`, concurrent multi-chunk AKP round-trips, and
  mid-run `GPIO4` role-switch fault shutdown.

Run the offline telemetry analyzer directly on a JSON/JSONL capture:

```bash
python3 firmware/elrs-usb-tx-rev-a3/tests/ak_lora_bench_analyzer.py \
  firmware/elrs-usb-tx-rev-a3/tests/fixtures/ak_lora_telemetry_sample.json \
  --json ak-lora-report.json
```
