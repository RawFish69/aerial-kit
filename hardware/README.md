# Hardware

This directory holds editable Aerial Kit hardware sources and their
supporting documents; `assets/` continues to hold images and simulation
assets.

Current overlay:

- **AerialKit 2.4GHz LoRa Transceiver** ([ELRS USB TX Rev A3](overlays/elrs-usb-tx/rev-a3/)) —
  ESP32-S3-MINI-1U, SX1280 and RFX2401C 2.4 GHz transceiver (runs ExpressLRS
  now, built for AerialKit protocols too). The matching diagnostic and
  ExpressLRS builds are under
  [`firmware/elrs-usb-tx-rev-a3/`](../firmware/elrs-usb-tx-rev-a3/);
  Rev A3 lessons and Rev A4 ECO items are tracked in
  [REV-A4-ERRATA.md](overlays/elrs-usb-tx/REV-A4-ERRATA.md).

<p align="center">
  <img src="overlays/elrs-usb-tx/rev-a3/previews/ak-tx-1200.png" alt="Fabricated Aerial Kit ELRS USB TX Rev A3 boards" width="82%">
</p>

Feather F405 and ESP32 firmware profiles remain in
[`firmware/src/boards/`](../firmware/src/boards/).

## Overlays

Put future contributions under `overlays/<board>/<revision>/`. Each contribution should include:

- A README identifying the board, revision, purpose and supported firmware profile.
- Editable source files with a licence and attribution.
- Pin assignments, voltage levels, buses and conflicts with the stock board.
- Assembly/wiring instructions and an explicit distinction between tested hardware and proposed designs.
- Exported drawings or fabrication files alongside their source, with generation instructions.

See the [overlays directory](overlays/README.md). Adding files here does not automatically add firmware support.

## Checking overlays

[`tools/check_overlays.py`](tools/check_overlays.py) (standard library only,
read-only) checks each overlay's required files, `SHA256SUMS`, CSVs and pin
maps, and compares EAGLE nets and components with the CSV exports:

```bash
python3 hardware/tools/check_overlays.py
python3 -m unittest discover -s hardware/tools
```
