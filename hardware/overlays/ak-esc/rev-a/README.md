# AK ESC Rev A: proposed design

> **Proposed design. Nothing here has been built, powered or tested.** There is
> no schematic, PCB layout or firmware for it yet. The parts need approval
> first. Do not order from this BOM without reviewing it.

A single-motor, sensorless, six-step brushless ESC for the Aerial Kit
multirotor airframes: 3S to 6S, 35 A continuous and 50 A burst **with
airflow**, DShot input, STM32G071.

| File | Contents |
| --- | --- |
| [esc_calc.py](esc_calc.py) | All numbers below; `python3 hardware/overlays/ak-esc/rev-a/esc_calc.py` |
| [pin-map.csv](pin-map.csv) | MCU pin assignments (UFQFPN32, GP pinout) |
| [bom.csv](bom.csv) | Part numbers, datasheet links and how far each was checked |
| [BLOCK-DIAGRAM.md](BLOCK-DIAGRAM.md) | Block diagram |

`SHA256SUMS` covers these files. After editing one, regenerate it from this
directory with `sha256sum BLOCK-DIAGRAM.md README.md bom.csv esc_calc.py pin-map.csv > SHA256SUMS`,
then run `python3 hardware/tools/check_overlays.py` from the repository root.

## Decisions needed

1. **MCU:** STM32G071KBU6 (recommended), or STM32G431 for FOC headroom, or
   AT32F421 for lowest cost.
2. **Format:** one ESC per motor (assumed here, fits quad, hex and octo) or a
   4-in-1 for the quads.
3. **MOSFET voltage:** 40 V (recommended, 9.3 W at 35 A) or 60 V (more spike
   margin, 13.6 W at 35 A).
4. **Input capacitor:** accept the ripple risk below for a first prototype, or
   require a bank that meets ratings on paper before layout.
5. **Reverse-polarity protection:** none is proposed. A reversed battery will
   destroy the board.
6. **Hardware licence** for future design files. These documents and the script
   fall under the repository's MIT licence.

## Requirements

`[repo]` is from `aerial_kit/airframes/multirotor_specs/`, whose own headers say
these are research defaults and not measurements. Motor current, KV and pole
counts are **not given**. Current is momentum theory with each file's figure of
merit and drive efficiency at an assumed 3.7 V per cell.

| Airframe | Cells [repo] | Current per motor | Max rpm [repo] | Pole pairs (assumed) | eRPM |
| --- | --- | --- | --- | --- | --- |
| fpv_quad_5in | 6 | 27.3 A | 31 500 | 7 | 221 000 |
| micro_lr_quad | 4 | 7.0 A | 38 200 | 6 | 229 000 |
| research_hex | 6 | 26.9 A | 8 600 | 14 | 120 000 |
| research_octo | 6 | 22.2 A | 8 600 | 14 | 120 000 |
| swarm_quad | 3 | 11.0 A | 28 600 | 6 | 172 000 |

| Requirement | Value | Basis (all assumed design choices) |
| --- | --- | --- |
| Supply | 3S to 6S, 9 V to 25.2 V | Table above |
| Current | 35 A continuous, 50 A for 10 s | About 1.3 times the largest estimate; real 5-inch motors can draw more than momentum theory predicts |
| Speed | 300 000 eRPM | About 1.3 times the highest row |
| Commutation | 30 kHz, 33 us per step, 16.7 us for 30 degrees | 5 kHz electrical |
| PWM | 48 kHz default, 24 to 96 kHz | 1.6 PWM periods per step at top speed |
| Command | DShot300/600, bidirectional; DShot1200 optional | 107 timer counts per DShot600 bit at 64 MHz |
| Braking | Complementary PWM with the battery connected | See protection |

## MCU comparison

| | STM32F051 | **STM32G071** | STM32G431 | AT32F421 |
| --- | --- | --- | --- | --- |
| Core | M0, 48 MHz | **M0+, 64 MHz** | M4F, 170 MHz | M4, 120 MHz |
| Flash / RAM | 16-64 / 8 KB | **64-128 / 36 KB** | up to 128 / 32 KB | 16-64 / 8-16 KB |
| Advanced timer with dead time | yes | **yes** | yes (two) | yes |
| Comparators | 2 | **2** | 4, plus 3 op-amps | 1 |
| ADC | 1 us | **0.4 us** | 2 x 0.25 us | 2 MSPS |
| Package used for ESCs | 32-pin QFN | **32-pin QFN, 5x5** | 32-pin QFN | QFN28/32 |
| Price seen (cached, unconfirmed) | from $1.15 | **$1.78 to $4.04** | from $6.18 | about $0.84 (LQFP32) |
| Stock seen at LCSC (cached) | 760 or more | **0 to 2384, pages disagree** | about 2400 | not found for K8U7 |

Specifications come from the manufacturer datasheets: ST
[F051](https://www.st.com/resource/en/datasheet/stm32f051c6.pdf),
[G071](https://www.st.com/resource/en/datasheet/stm32g071c8.pdf),
[G431](https://www.st.com/resource/en/datasheet/stm32g431c6.pdf) and Artery
[AT32F421](https://www.arterychip.com/download/DS/DS_AT32F421_V2.02_EN.pdf).
Input capture with DMA for DShot is available on all four. Prices and stock come
from search-result snapshots of LCSC pages
([G071](https://www.lcsc.com/product-detail/C529350.html),
[G431](https://www.lcsc.com/product-detail/C529358.html)) and were **not checked
live**.

**Recommendation: STM32G071KBU6.**

- Two comparators: one for back-EMF zero crossing and one for a hardware
  overcurrent trip against the DAC into the TIM1 break. The AT32F421 has one.
- Enough flash and RAM for a new firmware core with bidirectional DShot and
  telemetry, at well below the G431 price.
- The pin map matches the `HARDWARE_GROUP_G0_N` signal, phase, comparator,
  voltage and current pins in
  [AM32](https://github.com/am32-firmware/AM32/blob/c2e7fd70d5a10b6634eca35c711f03dc47a27c32/Inc/targets.h)
  (GPL-3.0). That gives an existing firmware for bringing up the hardware
  separately from new code. No AM32 code is included here, and AM32 has not been
  built or run for this board.

Choose G431 instead if field-oriented control is a goal: this board's single
shunt and pin map would then need rework (its op-amps suit three shunts).

### What the firmware core should target

- Cortex-M0+ with **no FPU and no hardware divide**: integer or fixed-point.
- TIM1 complementary PWM on three channels, dead time 300 ns, break input from
  COMP1.
- COMP2 with a switched minus input (PB7, PB3, PA2 for phases A, B, C) against
  PA3.
- DShot on TIM3_CH1 (PB4) with DMA, switching direction for telemetry replies.
- ADC: current (PA4), battery voltage (PA6), FET temperature (PA5).
- Braking limit: reduce regenerative braking when the bus exceeds 29 V, and cap
  duty near 98 % so the bootstrap capacitors refresh.
- Keep the register layer separate so a G431 or AT32 port stays possible.

## Power stage

**Gate driver: DRV8300NRGER** with three external bootstrap diodes. The variant
with built-in diodes limits the phase-node slew rate to 2 V/ns, close to the
estimated 1.8 V/ns edges. The N variant allows 50 V/ns. Gate drive is 10.1 V
with 10 ohm gate resistors.

**MOSFETs: six BSC014N04LS** (40 V, 1.4 mOhm max, 61 nC typical).

| At 25.2 V, 48 kHz | 35 A | 50 A |
| --- | --- | --- |
| Conduction (hot, 1.4 x max RDS(on)) | 4.80 W | 9.80 W |
| Switching | 1.71 W | 2.45 W |
| Dead-time diode | 0.83 W | 1.18 W |
| Reverse recovery, output and gate charge | 0.15 W | 0.15 W |
| Shunt and copper (1 mOhm assumed) | 1.84 W | 3.75 W |
| **Total** | **9.3 W** | **17.3 W** |

**Dead time:** turn-off needs about 137 ns by a crude gate-charge estimate. The
driver guarantees at least 150 ns, which is a thin margin, so firmware programs
300 ns. Measure both gates before raising current.

**Thermal:** for a 50 x 30 mm board (assumed), 35 C ambient and 110 C on the
board, the script gives about **14 A in still air**, 29 A in gentle airflow and
49 A in prop wash. The heat-transfer coefficients are assumptions. 35 A is not a
still-air or bench rating. A stalled step can put 4.9 W into one FET.

**Current sensing:** one 0.5 mOhm low-side shunt and an INA181A3 give 50 mV/A,
66 A full scale and about 1 A of offset error before calibration. The amplifier
(150 kHz) reaches a trip point in a few microseconds: protection against stall
and overload, not against a dead short. It reads bus current, not phase current.

**Regulators:** TPS7A1601 (60 V rated) makes 10.1 V, and a TLV767 makes 3.3 V
from it. Worst estimated rise on the first is 61 K (all three legs switching at
96 kHz, 62 mA of its 100 mA). Below about 10.2 V input it is in dropout; the
driver's undervoltage lockout is near 4.4 V.

**Back-EMF sensing:** 22k/2.2k on each phase, and a virtual neutral from three
22k with 732 ohm to ground (ratios 0.0909 and 0.0908). The 20 mV comparator
offset equals 0.22 V at the motor, which limits sensing at very low speed.

## Risks and protection

- **Input capacitor ripple is not met.** A propeller load peaks near 9.1 A rms
  at 35 A full-throttle current. One 470 uF capacitor is rated 1.76 A, and with
  12 MLCCs the estimate still puts 8.1 A through it at 48 kHz (4.6 A with 20
  MLCCs at 96 kHz). Short leads and extra capacitance at the power distribution
  board help but are not quantified. Measure capacitor temperature on the first
  prototype. A polymer capacitor option has not been evaluated.
- **Voltage spikes:** 40 V parts on a 25.2 V pack. The SMBJ26A starts
  conducting near 29 to 32 V and passes 40 V only above about 11 A (linear
  estimate). It does not replace a tight layout and capacitors.
- **Braking energy:** a spinning 5-inch rotor holds about 44 J; the capacitors
  absorb about 0.1 J between 25.2 and 32 V. Braking energy must go into the
  battery, under a firmware voltage limit. Do not power this from a bench
  supply that cannot sink current while braking.
- **Overtemperature:** firmware reads the NTC; there is no hardware cutout other
  than the regulators' own.
- **Missing:** reverse-polarity protection, fuse, conformal coat.

## Wiring (proposed)

Battery positive and negative pads; three motor pads (swap any two to reverse,
or set direction in firmware); signal and ground pads to one flight-controller
motor output; telemetry pad to a flight-controller UART RX (optional); SWD pads
for SWDIO, SWCLK, NRST, 3V3 and GND.

The signal is 3.3 V logic. Board ground is on the FET side of the shunt, so it
sits up to 25 mV above battery negative at 50 A. No firmware profile in this
repository supports this board yet, and there is no stock board it modifies.

## Not confirmed

- Every value marked assumed in the script, including pole pairs and copper
  resistance.
- Live price and stock for any part; no price looked up or found for the MOSFET,
  regulators or passives.
- Cached LCSC pages showed only 17 to 122 DRV8300NRGER in stock (about $0.85)
  and about 1784 INA181A3IDBVR (about $0.18).
- MLCC datasheet and DC-bias derating.
- Board size, layout, parasitics and thermals.
- The 60 V MOSFET's output charge and threshold charge are assumed in the script.
