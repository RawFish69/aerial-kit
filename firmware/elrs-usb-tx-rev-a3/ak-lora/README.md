# AK-Link 2.4 (`ak-lora`) — Native AerialKit LoRa Protocol Module

Portable, zero-allocation C++17 framing, AKP tunnel reassembly, and link/failsafe
supervision for running native AerialKit protocols on the **AerialKit 2.4GHz
LoRa Transceiver** (Rev A3 hardware: ESP32-S3-MINI-1U + SX1280 + RFX2401C).

Status: **host-tested protocol and hardware-contract layer**. Production RF
today continues to run the bench-tested ExpressLRS 4.1.0 dual-role release
(`9b48f01f`); an on-air SX1280 radio driver and physical bench validation for
`ak-lora` have not been flashed or tested on hardware yet.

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

## Running host tests

```bash
python3 -m unittest discover -s firmware/elrs-usb-tx-rev-a3/tests -p "test_ak_lora.py" -v
```
