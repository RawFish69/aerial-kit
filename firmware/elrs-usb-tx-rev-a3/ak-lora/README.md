# AK-Link 2.4 (`ak-lora`) — Native AerialKit LoRa Protocol Module

Portable, zero-allocation C++17 framing, AKP tunnel reassembly, and link/failsafe
supervision for running native AerialKit protocols on the **AerialKit 2.4GHz
LoRa Transceiver** (Rev A3 hardware: ESP32-S3-MINI-1U + SX1280 + RFX2401C).

Status: **host-tested protocol, SX1280 driver, host/FC bridge runtime, and
two-node end-to-end simulation layer**. Production RF today continues to run
the bench-tested ExpressLRS 4.1.0 dual-role release (`9b48f01f`); `ak-lora` has
been exercised only against host mock SX1280 nodes and a simulated lossy 2.4 GHz
RF air channel and has **not** been flashed or tested on physical hardware yet.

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
