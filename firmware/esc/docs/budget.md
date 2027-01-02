# CPU and memory budget

No chip is chosen and there is no port. **Instruction counts below were counted
under QEMU; cycles, load and latency are estimates.** Nothing was timed on
hardware.

## How the counts were made

`make insn-count` (needs `arm-none-eabi-gcc` and `qemu-arm`) builds the core
with `-Os` and counts the instructions each entry point executes for a chosen
state (`tools/insn_count.c`). Figures here are from arm-none-eabi-gcc 13.2.1
and QEMU 8.2.2; the Cortex-M0+ build runs on QEMU's Cortex-M0 model, which has
the same instruction set.

- HAL functions are empty. A port's register writes are extra.
- Interrupt entry and exit are extra.
- The states are the longest paths that were looked for, not a proof of the
  worst case. Division time depends on its operands on Cortex-M0+.

| Entry point | M0+ | M4 |
| --- | --- | --- |
| `ak_esc_on_bemf`, blanked | 28 | 16 |
| `ak_esc_on_bemf`, ordinary sample | 76 | 47 |
| `ak_esc_on_bemf`, crossing accepted | 226 | 131 |
| `ak_esc_on_bemf`, handover to running (once per start) | 423 | 149 |
| `ak_esc_on_timer`, commutation | 173 | 108 |
| `ak_esc_on_timer`, commutation while starting | 253 | 116 |
| `ak_esc_on_timer`, missed crossing | 195 | 124 |
| `ak_esc_on_sense` | 46 | 34 |
| `ak_esc_on_sense`, cutting current | 75 | 54 |
| `ak_esc_tick`, running | 258 | 164 |
| `ak_esc_tick`, braking relief | 338 | 149 |
| `ak_esc_on_edges`, throttle frame | 501 | 412 |
| `ak_esc_on_edges`, rejected frame | 445 | 372 |
| `ak_esc_on_edges`, bidirectional with reply | 619 | 506 |

## Work per PWM cycle and per commutation

| | M0+ | M4 |
| --- | --- | --- |
| Per PWM cycle: one comparator sample and one measurement | 122 (151 cutting current) | 81 (101) |
| Per commutation: accepted crossing and timer | 399 | 239 |
| Per millisecond: tick | 338 | 164 |
| Per DShot frame, bidirectional | 619 | 506 |

## Estimated load

Assumed: **2 cycles per instruction** (an estimate to cover multi-cycle
instructions and flash wait states), STM32G071 at 64 MHz, STM32G431 at
170 MHz, one sample and one measurement per 48 kHz PWM cycle.

| Share of the CPU (estimate) | G071 | G431 |
| --- | --- | --- |
| Samples and measurements at 48 kHz | 18 % | 5 % |
| Commutation at 100 000 eRPM | 12 % | 3 % |
| Commutation at 300 000 eRPM | 37 % | 8 % |
| Tick | 1 % | under 1 % |
| Bidirectional DShot at 4 kHz | 8 % | 2 % |
| Bidirectional DShot at 8 kHz | 15 % | 5 % |
| **Total, 100 000 eRPM and 4 kHz** | **40 %** | **10 %** |
| **Total, 300 000 eRPM and 8 kHz** | **72 %** | **18 %** |

| Latency (estimate) | G071 | G431 |
| --- | --- | --- |
| Accepted crossing until the commutation timer is set | 7.1 µs | 1.5 µs |
| Bidirectional frame handler | 19 µs | 6.0 µs |
| Longest wait for a commutation behind a frame handler | 19 µs | 6.0 µs |

## What this means

- **STM32G071 now fits the 30 µs bidirectional DShot reply window and aggregate
  CPU budget on paper**, with the bidirectional frame handler down to 619
  instructions (~19 µs at 64 MHz, 2 cycles/insn) and 300 000 eRPM + 8 kHz
  bidirectional DShot at ~72 % estimated load before port HAL/ISR overhead.
  That leaves limited headroom on G071 once timer, DMA, and comparator ISRs are
  added, so real hardware timing is still required before committing to it.
- All entry points still run at one priority, so a frame handler delays
  commutation. 19 µs is ~35 electrical degrees at 300 000 eRPM on G071, and
  6.0 µs is ~11 degrees on G431: decoding DShot edges outside the commutation
  priority (via a split interface / mailbox) remains worthwhile at high eRPM on
  either chip.
- One sample per PWM cycle is too few at high speed (1.6 samples in a sector at
  300 000 eRPM, and three are needed). The simulation samples every 2 µs. At
  500 kHz an ordinary sample alone would be ~119 % of a G071 and ~28 % of a
  G431 (estimates), so a port should use the comparator's edge interrupt or its
  hardware filter.

## Flash and RAM

| | M0+ | M4 |
| --- | --- | --- |
| Core code (`make size`) | 4338 bytes | 4012 bytes |
| Compiler division helpers it pulls in | about 280 bytes | none (hardware divide) |
| One `ak_esc_t` | 296 bytes | 296 bytes |
| Edge capture buffer, in the port | 128 bytes | 128 bytes |
| Stack, deepest path (estimate from `-fstack-usage`) | under 200 bytes | under 150 bytes |

The STM32G071 has up to 128 KB of flash and 36 KB of SRAM (32 KB with parity),
and the STM32G431 up to 128 KB of flash and 32 KB of SRAM, both depending on
the part number. Memory is not the constraint on either.
