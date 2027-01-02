# CPU and memory budget

No board hardware has been run yet; port contracts for `STM32G431` and
`STM32G071` define the target clocks, timers, and NVIC split. **Instruction
counts below were measured under QEMU; cycles, load and latency are estimates.**
Nothing was timed on silicon.

## How the counts were made

`make insn-count` (needs `arm-none-eabi-gcc` and `qemu-arm-static`) builds the
core and mailbox with `-Os` and counts the instructions each entry point
executes for a chosen state (`tools/insn_count.c`). Figures here are from
`arm-none-eabi-gcc` 13.2.1 and QEMU 8.2.2; the Cortex-M0+ build runs on QEMU's
Cortex-M0 model, which has the same instruction set.

- HAL functions are empty. A port's register writes are extra.
- Interrupt entry and exit are extra (16 cycles on M0+, 12 cycles on M4).
- The states are the longest paths that were looked for, not a proof of the
  worst case. Division time depends on its operands on Cortex-M0+.

| Entry point | Domain | M0+ (`G071`) | M4 (`G431`) |
| --- | --- | --- | --- |
| `ak_esc_on_bemf`, blanked | Fast | 28 | 16 |
| `ak_esc_on_bemf`, ordinary sample | Fast | 76 | 47 |
| `ak_esc_on_bemf`, crossing accepted | Fast | 217 | 121 |
| `ak_esc_on_bemf`, handover to running (once per start) | Fast | 421 | 148 |
| `ak_esc_on_timer`, commutation | Fast | 168 | 104 |
| `ak_esc_on_timer`, commutation while starting | Fast | 248 | 112 |
| `ak_esc_on_timer`, missed crossing | Fast | 190 | 120 |
| `ak_esc_on_sense` | Fast | 46 | 34 |
| `ak_esc_on_sense`, cutting current | Fast | 75 | 54 |
| `ak_esc_tick`, running | Fast | 255 | 158 |
| `ak_esc_tick`, braking relief | Fast | 340 | 145 |
| `ak_esc_dshot_on_edges`, throttle frame (push cmd) | DShot | 512 | 424 |
| `ak_esc_dshot_on_edges`, rejected frame (push reject) | DShot | 492 | 412 |
| `ak_esc_dshot_on_edges`, bidirectional eRPM reply | DShot | 633 | 517 |
| `ak_esc_dshot_on_edges`, bidirectional EDT reply | DShot | 642 | 525 |
| `ak_esc_poll_mailbox`, empty ring | Fast | 181 | 130 |
| `ak_esc_poll_mailbox`, 1 throttle frame + telem publish | Fast | 325 | 238 |
| `ak_esc_mailbox_publish_telem` | Fast | 114 | 77 |
| `ak_esc_on_edges`, legacy single-priority eRPM reply | Single | 630 | 511 |

## Work per PWM cycle, commutation, and DShot frame

| | M0+ (`G071`) | M4 (`G431`) |
| --- | --- | --- |
| Per PWM cycle: one comparator sample and one measurement | 122 (151 cutting current) | 81 (101) |
| Per commutation: accepted crossing and timer | 385 | 225 |
| Per millisecond: tick + mailbox poll (empty / 1 frame) | 436 / 580 | 288 / 396 |
| Per DShot frame, bidirectional (DShot domain) | 633 (642 EDT) | 517 (525 EDT) |

## Estimated load and preemption latency

Assumed: **2 cycles per instruction** (an estimate to cover multi-cycle
instructions and flash wait states), `STM32G071` at 64 MHz, `STM32G431` at
170 MHz, one sample and one measurement per 48 kHz PWM cycle, and
`ak_esc_poll_mailbox()` draining queued frames on the 1 kHz tick (or per-frame
at 8 kHz for minimum command latency).

| Share of the CPU (estimate) | G071 (64 MHz) | G431 (170 MHz) |
| --- | --- | --- |
| Samples and measurements at 48 kHz | 18 % | 5 % |
| Commutation at 100 000 eRPM | 12 % | 3 % |
| Commutation at 300 000 eRPM | 36 % | 8 % |
| Tick + 1 kHz mailbox poll | 2 % | under 1 % |
| Bidirectional DShot at 4 kHz (DShot domain) | 8 % | 2 % |
| Bidirectional DShot at 8 kHz (DShot domain) | 16 % | 5 % |
| **Total, 100 000 eRPM and 4 kHz** | **40 %** | **11 %** |
| **Total, 300 000 eRPM and 8 kHz** | **72 %** | **19 %** |

| Latency (estimate) | G071 (64 MHz) | G431 (170 MHz) |
| --- | --- | --- |
| Accepted crossing until the commutation timer is set | 6.8 µs | 1.4 µs |
| Bidirectional DShot decode + reply encoding (`ak_esc_dshot_on_edges`) | 19.8 µs | 6.1 µs |
| Commutation wait behind DShot frame handler (legacy single-priority) | 19.7 µs | 6.0 µs |
| Commutation wait behind DShot frame handler (**priority-split**) | **0.25 µs** (IRQ stack) | **0.07 µs** (IRQ stack) |
| Longest Fast-domain block (`ak_esc_tick` / `ak_esc_poll_mailbox` @ 1 kHz) | 10.6 µs | 2.8 µs |

## What this means

- **Priority split removes DShot decode from the commutation critical path.**
  Because DShot DMA/capture runs at NVIC priority 2 while commutation, BEMF
  comparator, sense, and tick share NVIC priority 1, `ak_esc_dshot_on_edges()`
  is preempted immediately (16 cycles / 0.25 µs on G071, 12 cycles / 0.07 µs on
  G431) instead of delaying commutation by ~20 µs (~36 electrical degrees at
  300k eRPM on G071) or 6.0 µs (~11 degrees on G431).
- **Bidirectional DShot still fits the ~30 µs turnaround window.**
  `ak_esc_dshot_on_edges()` executes 633 instructions (~19.8 µs at 64 MHz) on
  G071 and 517 instructions (~6.1 µs at 170 MHz) on G431, reading a lock-free
  seqlock telemetry snapshot without touching `ak_esc_t`.
- **STM32G071 remains tight on aggregate CPU at 300 000 eRPM + 8 kHz DShot
  (~72 % before register/ISR overhead)**, while `STM32G431` sits around ~19 %.
  Comparator edge interrupts / hardware filtering remain essential at high eRPM
  on either target because polling every 2 µs in software does not scale on M0+.

## Flash and RAM

| | M0+ (`G071`) | M4 (`G431`) |
| --- | --- | --- |
| `ak_esc.o` + `ak_esc_dshot.o` (`make size`) | 4532 bytes | 4164 bytes |
| `ak_esc_mailbox.o` + `ak_esc_port.o` (`make size`) | 1904 bytes | 1802 bytes |
| **Total core + mailbox + port contract (`make size`)** | **6436 bytes** | **5966 bytes** |
| Compiler division helpers pulled in | about 280 bytes | none (hardware divide) |
| One `ak_esc_t` | 296 bytes | 296 bytes |
| One `ak_esc_mailbox_t` (16-slot command ring + seqlock) | 252 bytes | 252 bytes |
| Edge capture buffer, in the port | 128 bytes | 128 bytes |
| Stack, deepest path (estimate from `-fstack-usage`) | under 220 bytes | under 170 bytes |

The `STM32G071` has up to 128 KB of flash and 36 KB of SRAM (32 KB with parity),
and the `STM32G431` up to 128 KB of flash and 32 KB of SRAM, both depending on
the part number. Memory is not the constraint on either.
