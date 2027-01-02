# Bench checklist · Rev A3, about 15 minutes

**Nothing here has been run.** Each "Expected" line is a prediction from the design files and source code. Write what you see under "Result".

Board used (MAC or mark): ________  Date: ________  Repository commit: ________

Do not use the board recorded with bridged RADIO_BUSY and RADIO_DIO1 (MAC `90:70:69:27:20:64`).

## Before you start (not counted in the 15 minutes)

- One Rev A3, a USB-C data cable, a 2.4 GHz antenna or 50 Ω load on **J2** (bottom side, `RF ANT`; not the connector on the ESP32 module), and a multimeter.
- On a new or unlabeled board, first check with power off for a `3V3`–`GND` short (`J5.1` to `J5.2`) and a `RADIO_BUSY`–`RADIO_DIO1` bridge (`TP7` `BUSY` to `TP8` `IRQ`, bottom side), and run **Board diagnostic (RF off)** before flashing the dual-role image.
- `aerialkit-rev-a3-elrs-dual-role.bin`. It is not in the repository. Use a copy of release `9b48f01f`, or build one with `firmware/elrs-usb-tx-rev-a3/scripts/build.sh`; your own build also needs its `.json` manifest under **Advanced** in step 2.
- A checkout of `main` with pyserial installed. Run the commands from the repository root.
- Flashing erases the binding phrase and settings. Note the phrase. To keep the old contents, first make the [flash backup](UBUNTU-BRINGUP.md#identify-and-back-up-before-writing).
- Close anything else that may hold the port (browser tabs, serial monitors).

## 1. SW2 continuity, power off (3 min)

Unplug USB. Top side, USB-C at the bottom. Measure from the `G` pad in the row of pads right of the module (J5.2) to the end of R26 nearer the USB connector (R26 is the leftmost 0402 resistor in the row just below SW2's right end, left of R28 and R12; its USB-side end is pad 1, `ROLE_SEL`). If R26 is hard to reach, use the middle terminal of SW2.

| Knob | Expected | Result |
|---|---|---|
| Left, toward the `TX/RX` text | open (no beep) | |
| Right, toward BOOT | short to GND (beep) | |

Is anything printed at the switch besides `TX/RX`? Expected: no. Result: ________

## 2. Flash the dual-role image from the live configurator (4 min)

1. Fit the antenna or load on J2. Set the knob left.
2. Open <https://rawfish69.github.io/aerial-kit/> in desktop Chrome or Edge and click **Flash firmware** in the top bar.
3. Choose the `.bin`, read the warning, tick the box, press **Flash the TX and RX image** and pick the board.

| Check | Expected | Result |
|---|---|---|
| Page offers the TX and RX image by default | yes, release `9b48f01f` | |
| File check before writing | size and SHA-256 accepted | |
| Write and verify | completes, board resets by itself (if the LED stays off, unplug and replug) | |
| How long the write took | no prediction | |

## 3. Which position is TX (2 min)

For each position: unplug, set the knob, plug in, and watch the LED from the start.

| Knob | Expected | Result |
|---|---|---|
| Left | one blue pulse, then blue only (TX) | |
| Right | two green pulses, then green only (RX) | |

If the colours are the other way round, the table in [HARDWARE.md](HARDWARE.md#sw2-positions) is wrong. Write down both this and step 1. (Fast red indicates an SX1280 fault; three amber pulses indicate a role/model mismatch — see [HOST-LINK.md](../../../../firmware/elrs-usb-tx-rev-a3/docs/HOST-LINK.md#led-state).)

## 4. Does opening the serial port reboot the board? (3 min)

Knob left, board plugged in and started. Find the port (usually `/dev/ttyACM0`). First learn what a reboot looks like: replug once and watch the pulses.

```bash
python3 -m aerial_kit.cli radio status --port /dev/ttyACM0 --baud 400000
```

Run it three times, watching the LED. Then listen for boot text after an open:

```bash
python3 -c "from aerial_kit.comms.transport import SerialTransport as S; t=S('/dev/ttyACM0'); d=t.read(4096, timeout=3); t.close(); print('rebooted:', b'ESP-ROM' in d or b'AK-BOOT' in d)"
```

| Check | Expected | Result |
|---|---|---|
| `radio status` | prints `role=tx` and a product line, each time | |
| LED during the three runs | no boot pulse | |
| Boot-text listener | `rebooted: False` | |

Move the knob right, replug (check the port name if it changed, e.g. `ls /dev/ttyACM*`), and repeat with `--baud 420000` (`radio status` probes TX then RX automatically; USB-CDC ignores the logical baud):

| Check | Expected | Result |
|---|---|---|
| `radio status` | prints `role=rx` and a product line | |
| LED and listener | no boot pulse, `rebooted: False` | |

A `False` from the listener alone is weak evidence: its ability to catch a reboot has not been shown on hardware, and if RX is streaming CRSF frames `read(4096)` can return early before `AK-BOOT`. Trust it together with the LED. Grounding TP1 (bottom side, `RST`) resets the ESP32-S3 native USB peripheral too, so `/dev/ttyACM*` drops and re-enumerates; `SerialTransport`'s default reconnect may raise `TransportError` or miss the boot banner instead of cleanly printing `True`. Note what happened if you try it: ________

## 5. Recovery through BOOT (3 min)

The ESP32-S3 ROM loader cannot be overwritten, so an interrupted write is recoverable.

1. Start the flash again as in step 2 and unplug the board when the progress bar is part way.
2. Plug it in normally and note what it does.
3. Unplug. Hold **BOOT** (SW1), plug in, release BOOT.
4. Flash the same file again (pick the board again in the browser port prompt), then replug without BOOT.

| Check | Expected | Result |
|---|---|---|
| Page after the unplug | reports that the write stopped | |
| Normal plug-in after the interrupted write | may not start (depends on where it stopped) | |
| Plug-in with BOOT held | no boot pulses; the page can select the board | |
| Second flash | completes and verifies | |
| Final replug | pulses match the knob position | |

## Notes

