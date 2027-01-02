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
| `ak_esc_on_bemf`, crossing accepted | Fast | 226 | 131 |
| `ak_esc_on_bemf`, handover to running (once per start) | Fast | 423 | 149 |
| `ak_esc_on_timer`, commutation | Fast | 173 | 108 |
| `ak_esc_on_timer`, commutation while starting | Fast | 253 | 116 |
| `ak_esc_on_timer`, missed crossing | Fast | 195 | 124 |
| `ak_esc_on_sense` | Fast | 46 | 34 |
| `ak_esc_on_sense`, cutting current | Fast | 75 | 54 |
| `ak_esc_tick`, running | Fast | 258 | 164 |
| `ak_esc_tick`, braking relief | Fast | 338 | 149 |
| `ak_esc_dshot_on_edges`, throttle frame (push cmd) | DShot | 493 | 403 |
| `ak_esc_dshot_on_edges`, rejected frame (push reject) | DShot | 479 | 402 |
| `ak_esc_dshot_on_edges`, bidirectional eRPM reply | DShot | 613 | 495 |
| `ak_esc_dshot_on_edges`, bidirectional EDT reply | DShot | 622 | 503 |
| `ak_esc_poll_mailbox`, empty ring | Fast | 162 | 112 |
| `ak_esc_poll_mailbox`, 1 throttle frame + telem publish | Fast | 298 | 210 |
| `ak_esc_mailbox_publish_telem` | Fast | 108 | 70 |
| `ak_esc_on_edges`, legacy single-priority eRPM reply | Single | 634 | 512 |

## Work per PWM cycle, commutation, and DShot frame

| | M0+ (`G071`) | M4 (`G431`) |
| --- | --- | --- |
| Per PWM cycle: one comparator sample and one measurement | 122 (151 cutting current) | 81 (101) |
| Per commutation: accepted crossing and timer | 399 | 239 |
| Per millisecond: tick + mailbox poll (empty / 1 frame) | 420 / 556 | 276 / 374 |
| Per DShot frame, bidirectional (DShot domain) | 613 (622 EDT) | 495 (503 EDT) |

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
| Commutation at 300 000 eRPM | 37 % | 8 % |
| Tick + 1 kHz mailbox poll | 2 % | under 1 % |
| Bidirectional DShot at 4 kHz (DShot domain) | 7 % | 2 % |
| Bidirectional DShot at 8 kHz (DShot domain) | 15 % | 5 % |
| **Total, 100 000 eRPM and 4 kHz** | **39 %** | **10 %** |
| **Total, 300 000 eRPM and 8 kHz** | **72 %** | **18 %** |

| Latency (estimate) | G071 (64 MHz) | G431 (170 MHz) |
| --- | --- | --- |
| Accepted crossing until the commutation timer is set | 7.1 µs | 1.5 µs |
| Bidirectional DShot decode + reply encoding (`ak_esc_dshot_on_edges`) | 19.2 µs | 5.8 µs |
| Commutation wait behind DShot frame handler (legacy single-priority) | 19.8 µs | 6.0 µs |
| Commutation wait behind DShot frame handler (**priority-split**) | **0.25 µs** (IRQ stack) | **0.07 µs** (IRQ stack) |
| Longest Fast-domain block (`ak_esc_tick` / `ak_esc_poll_mailbox` @ 1 kHz) | 10.6 µs | 2.5 µs |

## What this means

- **Priority split removes DShot decode from the commutation critical path.**
  Because DShot DMA/capture runs at NVIC priority 2 while commutation, BEMF
  comparator, sense, and tick share NVIC priority 1, `ak_esc_dshot_on_edges()`
  is preempted immediately (16 cycles / 0.25 µs on G071, 12 cycles / 0.07 µs on
  G431) instead of delaying commutation by 19 µs (~35 electrical degrees at
  300k eRPM on G071) or 6.0 µs (~11 degrees on G431).
- **Bidirectional DShot still fits the ~30 µs turnaround window.**
  `ak_esc_dshot_on_edges()` executes 613 instructions (~19.2 µs at 64 MHz) on
  G071 and 495 instructions (~5.8 µs at 170 MHz) on G431, reading a lock-free
  seqlock telemetry snapshot without touching `ak_esc_t`.
- **STM32G071 remains tight on aggregate CPU at 300 000 eRPM + 8 kHz DShot
  (~72 % before register/ISR overhead)**, while `STM32G431` sits around ~18 %.
  Comparator edge interrupts / hardware filtering remain essential at high eRPM
  on either target because polling every 2 µs in software does not scale on M0+.

## Flash and RAM

| | M0+ (`G071`) | M4 (`G431`) |
| --- | --- | --- |
| `ak_esc.o` + `ak_esc_dshot.o` (`make size`) | 4374 bytes | 4026 bytes |
| `ak_esc_mailbox.o` + `ak_esc_port.o` (`make size`) | 1338 bytes | 1278 bytes |
| **Total core + mailbox + port contract (`make size`)** | **5712 bytes** | **5304 bytes** |
| Compiler division helpers pulled in | about 280 bytes | none (hardware divide) |
| One `ak_esc_t` | 296 bytes | 296 bytes |
| One `ak_esc_mailbox_t` (16-slot command ring + seqlock) | 180 bytes | 180 bytes |
| Edge capture buffer, in the port | 128 bytes | 128 bytes |
| Stack, deepest path (estimate from `-fstack-usage`) | under 220 bytes | under 170 bytes |

The `STM32G071` has up to 128 KB of flash and 36 KB of SRAM (32 KB with parity),
and the `STM32G431` up to 128 KB of flash and 32 KB of SRAM, both depending on
the part number. Memory is not the constraint on either.
