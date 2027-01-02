# AerialKit 2.4GHz LoRa Transceiver · Rev A3 Errata & Rev A4 ECO Checklist

Actionable hardware changes and release-prep items captured from Rev A3
fabrication, inspection, and bench bring-up. The frozen Rev A3 design files
remain untouched under [`rev-a3/`](rev-a3/).

## Engineering Change Orders (Rev A3 → Rev A4)

| ID | Priority | Refs | Rev A3 Observation | Proposed Rev A4 Change | Verification Gate |
| --- | --- | --- | --- | --- | --- |
| `ECO-01` | High | `SW2`, `R26`, `TP5`, `TP6` | Schematic names pad 1 (GND) `TX` and pad 3 `RX` (`low=TX`, `high=RX`), while released firmware maps `GPIO4` high=TX / low=RX. Only `TX/RX` is printed left of `SW2`; nearby `TX`/`RX` labels belong to `TP5` (`PA_TXEN`) and `TP6` (`PA_RXEN`). | Align schematic pin names and Sheet 5 notes with the released firmware (`high=TX`, `low=RX`), print unambiguous `TX` and `RX` direction arrows at opposite ends of `SW2`, and rename `TP5`/`TP6` silkscreen to `TXEN`/`RXEN`. | Power-off continuity check matches silkscreen arrows and bootloader selector without inversion. |
| `ECO-02` | High | `U4`, `TP7`, `TP8` | Defective board C (`90:70:69:27:20:64`) failed RF acquisition due to a solder bridge between `RADIO_BUSY` (`GPIO9`, `TP7`) and `RADIO_DIO1` (`GPIO8`, `TP8`). | Review `U4` QFN24 pad/solder-mask web between `DIO1` and `BUSY`, increase trace/via clearance, widen `TP7`/`TP8` spacing if board area allows, and require the diagnostic `radio_pin_isolation` check on every assembled unit before RF flashing. | Zero `BUSY`–`DIO1` shorts across fab lot; diagnostic reports `busy_dio1=ok`. |
| `ECO-03` | Medium | `J3`, `J5` | Sheet 5 notes describe the breakout group as bottom-side, but PCB places `J3` on bottom (`MR0`) and `J5` on top (`R90`). | Explicitly document both sides in schematic notes (or move both to the same side if enclosure allows) and add clear pin-1 markers and voltage warnings (`3V3` / `5V OUT`) on both silkscreens. | Schematic notes, PCB placement, and silkscreen pin-1 marks agree 100%. |
| `ECO-04` | Medium | `C2`, `C3`, `C4`, `R24`, `U5`, `J2` | `C2` (`4.7n DNP`), `C3`/`C4` (`12p DNP`) are unpopulated in CAD; exact fab stackup, 50 Ω RF trace impedance, 90 Ω USB differential pair geometry, and VNA/conducted RF output measurements are not recorded in the Rev A3 handoff. | Lock the 4-layer fabrication stackup (`layerSetup (1*2*15*16)`) with supplier dielectric specs, decide keep-vs-remove on `C2`/`C3`/`C4`, archive submitted Gerbers/drill/BOM/CPL alongside EAGLE sources, and record conducted TX power vs the `+5 dBm` `U5` (`RFX2401C`) drive limit. | Archived fab pack + VNA return-loss and conducted power table in `rev-a4/`. |
| `ECO-05` | Low | `LED1`, `R15` | Operational wire order on assembled `WS2812B-2020` (`LED1`) was bench-confirmed as G-R-B (`T0H 300 ns`, `T1H 750 ns`, `300 µs` latch). | Pin exact `WS2812B-2020` supplier MPN/bin in the assembly BOM so future lots preserve G-R-B wire order and timing margin. | `AKLT` RGB self-test shows red → green → blue in order. |
| `ECO-06` | Low | `J1`, `F1`, `U2`, `L1`, `C9`, `C11`, `C12` | Schematic budgets ~428 mA USB input at 4.75 V / 85% efficiency; real USB surge, steady current, and rail ripple on `3V3` (`C9`), `3V3_RADIO` (`C11`), and `3V3_PA` (`C12`) remain unmeasured. | Measure idle, RX, and peak TX rail currents and ripple during Rev A3/A4 bring-up; verify `F1` (`0.5A hold` PTC) thermal margin under sustained TX. | Recorded current/ripple measurements in bring-up log. |

## Open Release-Prep Gates

- [ ] Complete the 15-minute Rev A3 [bench checklist](rev-a3/BENCH-CHECKLIST.md) (SW2 continuity, serial-open non-reset check, BOOT recovery).
- [ ] Complete power cycles 2–3, conducted/attenuated range check, and VNA sweep on `J2`.
- [ ] Archive exact order-submitted Gerbers, drill files, stackup, supplier BOM, and pick-and-place files for the next revision.
- [ ] **Select and assert a hardware license** (currently no hardware license is asserted in [`rev-a3/README.md`](rev-a3/README.md)):
  - **CERN-OHL-P v2** (permissive hardware license, closest analogue to MIT/Apache-2.0)
  - **CERN-OHL-S v2** (strongly reciprocal hardware copyleft)
  - **MIT** (matches the repository's software/URDF license if a single uniform license is preferred)
