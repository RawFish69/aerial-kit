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
| `ak_esc_on_bemf`, blanked | 30 | 17 |
| `ak_esc_on_bemf`, ordinary sample | 82 | 57 |
| `ak_esc_on_bemf`, crossing accepted | 406 | 133 |
| `ak_esc_on_bemf`, handover to running (once per start) | 501 | 152 |
| `ak_esc_on_timer`, commutation | 217 | 110 |
| `ak_esc_on_timer`, commutation while starting | 404 | 126 |
| `ak_esc_on_timer`, missed crossing | 239 | 126 |
| `ak_esc_on_sense` | 46 | 34 |
| `ak_esc_on_sense`, cutting current | 75 | 54 |
| `ak_esc_tick`, running | 339 | 164 |
| `ak_esc_tick`, braking relief | 381 | 149 |
| `ak_esc_on_edges`, throttle frame | 1611 | 542 |
| `ak_esc_on_edges`, bidirectional with reply | 2017 | 834 |

## Work per PWM cycle and per commutation

| | M0+ | M4 |
| --- | --- | --- |
| Per PWM cycle: one comparator sample and one measurement | 128 (157 cutting current) | 91 (111) |
| Per commutation: accepted crossing and timer | 623 | 243 |
| Per millisecond: tick | 381 | 164 |
| Per DShot frame, bidirectional | 2017 | 834 |

## Estimated load

Assumed: **2 cycles per instruction** (an estimate to cover multi-cycle
instructions and flash wait states), STM32G071 at 64 MHz, STM32G431 at
170 MHz, one sample and one measurement per 48 kHz PWM cycle.

| Share of the CPU (estimate) | G071 | G431 |
| --- | --- | --- |
| Samples and measurements at 48 kHz | 19 % | 5 % |
| Commutation at 100 000 eRPM | 19 % | 3 % |
| Commutation at 300 000 eRPM | 58 % | 9 % |
| Tick | 1 % | under 1 % |
| Bidirectional DShot at 4 kHz | 25 % | 4 % |
| Bidirectional DShot at 8 kHz | 50 % | 8 % |
| **Total, 100 000 eRPM and 4 kHz** | **64 %** | **12 %** |
| **Total, 300 000 eRPM and 8 kHz** | **over 100 %** | **22 %** |

| Latency (estimate) | G071 | G431 |
| --- | --- | --- |
| Accepted crossing until the commutation timer is set | 13 µs | 1.6 µs |
| Bidirectional frame handler | 63 µs | 10 µs |
| Longest wait for a commutation behind a frame handler | 63 µs | 10 µs |

## What this means

- **STM32G071 does not fit as the core stands.** The reply to a bidirectional
  frame is due about 30 µs after it, and the handler alone is 2017
  instructions: 31 µs even at one cycle each.
- All entry points run at one priority, so a frame handler delays commutation.
  63 µs is two whole sectors at 300 000 eRPM. 10 µs is 18 degrees there, which
  also needs attention on the G431: decoding outside the shared priority would
  need a change to the core's interface.
- One sample per PWM cycle is too few at high speed (1.6 samples in a sector at
  300 000 eRPM, and three are needed). The simulation samples every 2 µs. At
  500 kHz an ordinary sample alone would be 130 % of a G071 and 34 % of a G431
  (estimates), so a port should use the comparator's edge interrupt or its
  hardware filter.
- Most of the frame handler is the edge decoder (a rejected frame costs 1555
  instructions on M0+), so that is where to optimise first.

## Flash and RAM

| | M0+ | M4 |
| --- | --- | --- |
| Core code (`make size`) | 4228 bytes | 3986 bytes |
| Compiler division helpers it pulls in | about 750 bytes | none (hardware divide) |
| One `ak_esc_t` | 296 bytes | 296 bytes |
| Edge capture buffer, in the port | 128 bytes | 128 bytes |
| Stack, deepest path (estimate from `-fstack-usage`) | under 200 bytes | under 150 bytes |

The STM32G071 has up to 128 KB of flash and 36 KB of SRAM (32 KB with parity),
and the STM32G431 up to 128 KB of flash and 32 KB of SRAM, both depending on
the part number. Memory is not the constraint on either.
