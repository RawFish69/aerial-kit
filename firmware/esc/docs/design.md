# AK ESC design, priority-split and port contracts

Status: host simulation and freestanding port contracts for `STM32G431` and
`STM32G071`. Not yet run on motor hardware.

## Architecture

```
  DShot domain (lower NVIC prio)        Fast / commutation domain (higher NVIC prio)
  ──────────────────────────────        ────────────────────────────────────────────
  captured DShot edges                  comparator samples ──┐
         │                              one-shot timer     ──┤
         ▼                              V / I / temp sense ──┼──> ak_esc_t (core) ──> HAL outputs
  ak_esc_dshot_on_edges()               1 kHz tick         ──┤
    ├─> SPSC cmd ring  ───────────────> ak_esc_poll_mailbox()┘
    └─< SPSC telem seqlock <─────────── ak_esc_mailbox_publish_telem()
         │
         ▼
  dshot_reply() (~30 µs gap)            hardware break (prio 0) ──> MOE off + hw_fault_seq
```

The core (`ak_esc_t`) is plain integer C11 with no allocation and no vendor or
CMSIS headers. The compiler asks for `memcpy`, `memset` and libgcc's division
helpers on targets without hardware divide (`STM32G071`), which a port must
link. A port supplies the four outputs in `ak_esc_hal.h` and follows one of
two integration modes:

1. **Single-priority mode (`ak_esc_on_edges()`):** all `ak_esc.h` entry points
   run at one interrupt priority. Kept for backward compatibility and lockstep
   testing (`firmware/tools/host/test_dshot_bidir.c`).
2. **Priority-split mode (`ak_esc_mailbox.h`):**
   - **DShot domain (lower NVIC priority):** decodes captured edges
     (`ak_esc_dshot_decode_edges()`, `ak_esc_dshot_parse()`), enqueues commands
     or reject notices into a lock-free 16-slot SPSC ring buffer, reads the
     latest consistent telemetry snapshot through a single-writer seqlock
     (`ak_esc_mailbox_read_telem()`), and fires `dshot_reply()` within the
     ~30 µs reply gap without delaying commutation.
   - **Fast / commutation domain (higher NVIC priority):** `ak_esc_on_bemf()`,
     `ak_esc_on_timer()`, `ak_esc_on_sense()`, `ak_esc_tick()`, and
     `ak_esc_poll_mailbox()` share non-preempting NVIC preemption priority so
     `ak_esc_t` remains strictly single-threaded/non-reentrant.
   - **Hardware break domain (highest NVIC priority 0):** hardware `BKIN`
     disables `TIM1` outputs in silicon asynchronously and calls
     `ak_esc_mailbox_request_hw_fault()`, which `ak_esc_poll_mailbox()` turns
     into `ak_esc_on_hw_fault()` safely without reentering `ak_esc_t`.
   - **Pre-fault epoch & reject-burst accounting:** every queued command slot
     carries the `hw_fault_seq` snapshot observed when DShot started decoding,
     so pre-fault slots committed after a break flush are still discarded and
     stale replies are suppressed. Rejected frames dropped when the 16-slot
     ring overflows are tracked via `dropped_bad_seq` so noise bursts still
     trip `link_bad` / `SIGNAL_LOST`.

## Target port contracts (`STM32G431` & `STM32G071`)

Target profiles live in `include/ak_esc_port.h`, `include/ak_esc_port_g431.h`,
and `include/ak_esc_port_g071.h` (`src/ak_esc_port.c` validates them at runtime
and `_Static_assert` checks invariants at compile time):

| Parameter / Role | `STM32G431` (RM0440) | `STM32G071` (RM0444) |
| --- | --- | --- |
| Core & clock | Cortex-M4 @ 170 MHz (`idiv`) | Cortex-M0+ @ 64 MHz (no `idiv`) |
| Flash / SRAM | 128 KB / 32 KB | 128 KB / 36 KB |
| NVIC priority bits | 4 bits (`PRIGROUP=5`: 2-bit preempt, 2-bit sub) | 2 bits (4 preemption levels, fixed vector order) |
| Fault / Break priority | Group 0 (`TIM1_BRK` + `BKIN` MOE off) | Level 0 (`TIM1_BRK` + `BKIN` MOE off) |
| Fast / Commutation domain | Group 1 (sub 0 break sync, 1 COMP/TIM2, 2 ADC/DMA, 3 TIM6) | Level 1 (COMP1/2, TIM2, ADC1/DMA, TIM6; non-preempting) |
| DShot capture / reply | Group 2 (`TIM3` + DMA @ 42.5 MHz, 16-bit unwrapped) | Level 2 (`TIM3` + DMA @ 32 MHz, 16-bit unwrapped) |
| 3-phase PWM & deadtime | `TIM1` @ 48 kHz center-aligned, `ARR=1770`, `DTG=68` (400 ns) | `TIM1` @ 48 kHz center-aligned, `ARR=667`, `DTG=26` (406 ns) |
| 1 MHz timebase & one-shot | `TIM2` (32-bit) | `TIM2` (32-bit) |
| BEMF comparators | `COMP1`/`COMP2`/`COMP3` + `TIM1` blanking | `COMP1`/`COMP2` muxed + `TIM1` blanking |
| Sense ADC | `ADC1`/`ADC2` triggered by `TIM1_TRGO2` | `ADC1` triggered by `TIM1_TRGO2` |
| Safe off-state & watchdog | `OSSI=1, OSSR=1`, `BKIN`/`BKIN2` (`MOE` off, `AOE=0`), `IWDG` | `OSSI=1, OSSR=1`, `BKIN`/`BKIN2` (`MOE` off, `AOE=0`), `IWDG` |

`ak_esc_port_deadtime_ns()` decodes STM32 `TIM1_BDTR.DTG` (assuming `CKD=00`)
across all four piecewise ranges, and `ak_esc_port_valid()` enforces `PRIGROUP`
bit limits, center-aligned `ARR`, dead-time matching (`150..2000 ns`), hardware
break/MOE/`AOE=0` semantics, `TIM1_TRGO2` ADC on-time trigger alignment, and
`TIM1` comparator blanking.

## Closed-loop STM32 ISR wiring (`ak_esc_stm32.h` / `ak_esc_stm32.c`)

`src/ak_esc_stm32.c` implements CMSIS-free, register-level peripheral init and
closed-loop ISR entrypoints for both `STM32G431` (RM0440) and `STM32G071`
(RM0444), keeping strict separation across the three NVIC priority domains:

| ISR / Entrypoint | Domain (NVIC) | Hardware registers touched | Core interaction |
| --- | --- | --- | --- |
| `ak_esc_stm32_on_tim1_brk_isr()` | Fault (`0`) | `TIM1` (`BDTR`/`CCER`/`CCRx`/`CCMRx`/`EGR`/`SR`) | Sets atomic `hw_fault_latched`, clears `MOE=0` (`AOE=0`), bumps `hw_fault_seq`; never touches `ak_esc_t` |
| `ak_esc_stm32_on_tim1_up_isr()` | Fast (`1`) | `TIM1_SR` (`UIF`, `BIF`/`B2IF` check), `TIM2_CNT` | Runs `ak_esc_poll_mailbox()` + `ak_esc_tick()` every `ticks_per_ms` (48) PWM cycles |
| `ak_esc_stm32_on_tim1_com_isr()` | Fast (`1`) | `TIM1_SR` (`COMIF`), `TIM1` safe-off on break, `TIM2_CCR2` | Enforces safe-off if break latched; arms post-commutation blanking window |
| `ak_esc_stm32_on_comp_isr()` | Fast (`1`) | `COMPx_CSR` (`EN`, `VALUE`, `POLARITY` de-inversion), `TIM2_CNT` | Skips blanked windows; forwards `above` to `ak_esc_on_bemf()` |
| `ak_esc_stm32_on_tim2_isr()` | Fast (`1`) | `TIM2` (`CCR1`/`CC1IE`, `CCR2`/`CC2IE`), `COMPx_CSR` | `CCR1` calls `ak_esc_on_timer()` and arms `CCR2` blanking; `CCR2` re-enables `COMP` |
| `ak_esc_stm32_on_adc_dma_isr()` | Fast (`1`) | `DMA1_ISR`/`IFCR` (`TC`/`TE`), `TIM2_CNT` | Converts `adc_buf[0..2]` via integer Q10/Q8 scaling to `ak_esc_on_sense()` |
| `ak_esc_stm32_on_dshot_dma_isr()` | DShot (`2`) | `TIM3`, `DMA1`/`DMAMUX1` DShot channel only | Unwraps 16→32 edges, calls `ak_esc_dshot_on_edges()`, sends 21-bit reply, re-arms RX; never touches `ak_esc_t` |

Key hardware-level invariants verified in `tests/test_stm32_regs.c` and
`tests/test_stm32_closed_loop.c` (against `rig.c`'s 3-phase motor model):

- `TIM1_BDTR.AOE` is never set; `OSSI=1`, `OSSR=1`, `BKE=1`, `BK2E=1` remain
  enabled across every update, and `set_bridge()` re-checks atomic
  `hw_fault_latched` immediately after writing `MOE=1` (a board port can
  additionally guard that store with `PRIMASK`).
- `TIM1_CR2.CCPC=1` with `TIM1_EGR.COMG` latches all three phases atomically;
  `tim1_force_all_off()` clears `COMIF` right after its own `COMG` so fault
  shutdown cannot re-trigger `TIM1_COM`.
- `TIM1_RCR=1` yields one update event per center-aligned 48 kHz PWM cycle
  instead of two (96 kHz).
- `TIMx_SR` (`rc_w0`) clears use atomic `~FLAG` writes rather than
  read-modify-write.
- `ADC1` DMA ignores spurious `HT` events without `TC`, rejects `TE` transfer
  errors without calling `ak_esc_on_sense()`, and supports signed current plus
  positive or negative temperature slopes.
- `TIM3`+`DMA1` DShot ignores `HT` without `TC` and re-arms RX cleanly on
  `TE` without injecting false link rejects.
- `ak_esc_stm32_clear_hw_fault()` refuses release until both `ak_esc_t` has
  cleared its fault and `TIM1_SR.BIF`/`B2IF` are low.

## Measured Wave 3 size and instruction budget

Measured with `arm-none-eabi-gcc` 13.3.1 (`-Os -mthumb -ffreestanding`, zero
warnings under `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wundef -Wconversion
-Wsign-conversion -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes
-Wcast-qual -Wformat=2`) and `qemu-arm-static` via `make size` and
`make insn-count`. `tools/insn_count.c` maps `0x40000000` (and `0x50000000` on
`G431`) with `SYS_mmap2` so `ak_esc_stm32.c` executes unmocked direct register
accesses. Estimated µs figures assume **2 cycles per instruction** (not timed
on silicon; IRQ entry/exit adds 16 cycles on M0+ and 12 cycles on M4).

### Object size (`make -C firmware/esc size`)

| Object | M0+ (`STM32G071`) | M4 (`STM32G431`) |
| --- | ---: | ---: |
| `ak_esc.o` | 4688 B | 4226 B |
| `ak_esc_cfg.o` | 2432 B | 2202 B |
| `ak_esc_diag.o` | 882 B | 772 B |
| `ak_esc_dshot.o` | 564 B | 556 B |
| `ak_esc_mailbox.o` | 1028 B | 1020 B |
| `ak_esc_port.o` | 860 B | 796 B |
| `ak_esc_stm32.o` | 3974 B | 3424 B |
| **Total `.text` (0 `.data`, 0 `.bss`)** | **14428 B** | **12996 B** |

Static state sizes: `sizeof(ak_esc_t) = 416 B` (includes embedded `ak_esc_diag_t`),
`sizeof(ak_esc_mailbox_t) = 252 B`, `sizeof(ak_esc_stm32_t) = 236 B`
(**904 B** combined, excluding stack and libgcc divide helpers on M0+).

### STM32 HAL & ISR instruction counts (`make -C firmware/esc insn-count`)

| Entrypoint | Domain | M0+ (`G071`) insns | Est. µs @ 64 MHz | M4 (`G431`) insns | Est. µs @ 170 MHz |
| --- | --- | ---: | ---: | ---: | ---: |
| `ak_esc_stm32_on_tim1_brk_isr` | Fault | 109 | 3.4 | 78 | 0.9 |
| `ak_esc_stm32_on_tim1_up_isr` (idle cycle, 47/48) | Fast | 41 | 1.3 | 30 | 0.4 |
| `ak_esc_stm32_on_tim1_up_isr` (1 kHz tick + drain) | Fast | 672 | 21.0 | 448 | 5.3 |
| `ak_esc_stm32_on_tim1_com_isr` | Fast | 76 | 2.4 | 45 | 0.5 |
| `ak_esc_stm32_on_comp_isr` (sample) | Fast | 130 | 4.1 | 78 | 0.9 |
| `ak_esc_stm32_on_comp_isr` (crossing accepted) | Fast | 303 | 9.5 | 179 | 2.1 |
| `ak_esc_stm32_on_tim2_isr` (blank expiry) | Fast | 70 | 2.2 | 50 | 0.6 |
| `ak_esc_stm32_on_tim2_isr` (commutate) | Fast | 429 | 13.4 | 291 | 3.4 |
| `ak_esc_stm32_on_adc_dma_isr` | Fast | 155 | 4.8 | 109 | 1.3 |
| `ak_esc_stm32_on_dshot_dma_isr` (RX + eRPM TX setup) | DShot | 1394 | 43.6 | 1044 | 12.3 |
| `ak_esc_stm32_on_dshot_dma_isr` (TX done → re-arm RX) | DShot | 118 | 3.7 | 81 | 1.0 |
| `ak_esc_stm32_set_bridge` | Fast | 105 | 3.3 | 72 | 0.8 |

Note on `STM32G071` bidirectional DShot600 turnaround: on `STM32G431`
(170 MHz), 1044 insns (~12.3 µs at 2 CPI) clears the ~30 µs reply gap with
ample margin. On `STM32G071` (64 MHz), 1394 insns (~43.6 µs at 2 CPI under
`-Os`) exceeds the ~30 µs DShot600 gap; closing that on M0+ requires either
DShot300, a fused 16-bit edge decoder / `-O2` hot-path compile, and DWT/GPIO
timing on silicon.

## Wave 4 bring-up init, NVIC table, and standalone ELF link footprint

`include/ak_esc_stm32_boot.h` and `src/ak_esc_stm32_boot.c` add CMSIS-free
RCC/PWR/FLASH/GPIO/SCB/NVIC bring-up, reset-safe power-stage startup, and the
vector table (`Reset_Handler`, `Default_Handler`, and active ESC IRQ entries).
Minimal linker scripts live in `linker/stm32g431.ld` (128 KB flash, 32 KB
SRAM) and `linker/stm32g071.ld` (128 KB flash, 36 KB SRAM; 32 KB with parity),
each enforcing a 2 KB minimum stack-headroom `ASSERT`. Default pin assignments
and `G071` `DMAMUX1` request IDs in `tools/link_check_main.c` are illustrative
bring-up placeholders; no ESC schematic or PCB pinout is fixed in this
repository.

**Status: simulated and link-verified only — not yet flashed or run on
hardware.**

### Reset-safe power-stage startup sequence

1. **FET pins forced LOW before TIM1 or PLL:** `ak_esc_stm32_boot_gpio_safe_init()`
   enables GPIO port clocks first and drives all 6 FET pins via `BSRR` reset
   (LOW), push-pull (`OTYPER=0`), internal pull-down (`PUPDR=2`), and GPIO
   output mode (`MODER=1`) strictly before enabling `TIM1`'s clock or locking
   the PLL.
2. **Hardware break active before AF muxing:** `BKIN` and `BKIN2` are muxed to
   `TIM1` AF with fail-safe internal pull toward the asserted break polarity
   (pull-up for active-high, pull-down for active-low). Peripheral clocks are
   then enabled and `TIM1` is locked with `BKE=1`, `BK2E=1`, `OSSI=1`, `OSSR=1`,
   `MOE=0`, and `AOE=0`. `AOE` is never set anywhere.
3. **Clocks and bounded polls:** `ak_esc_stm32_boot_clocks_init()` enables `PWR`
   Range 1 (plus `PWR_CR5.R1MODE=0` boost mode on `G431` for 170 MHz), raises
   `FLASH_ACR` wait states (`4 WS` + prefetch/`ICEN`/`DCEN` on `G431`, `2 WS` +
   prefetch/`ICEN` on `G071`) strictly before switching `SYSCLK` to the HSI16
   PLL (`16 / 4 * 85 / 2 = 170 MHz` on `G431`, `16 / 1 * 8 / 2 = 64 MHz` on
   `G071`), and returns `-1` on any poll timeout without switching `SYSCLK`.
4. **Gated PWM pin muxing:** `ak_esc_stm32_boot_pwm_pins_enable_af()` refuses to
   switch the 6 FET pins to `TIM1` AF unless `BKE=1`, `BK2E=1`, `OSSI=1`,
   `OSSR=1`, `AOE=0`, `MOE=0`, and `TIM1_CCER=0`.

### NVIC priority hierarchy (`ak_esc_stm32_boot_nvic_init()`)

All NVIC/SCB accesses use 32-bit aligned word transfers (mandatory on
Cortex-M0+). `G071` rejects DMA channel pairs that share an NVIC IRQ line
(`ch1/ch2` share IRQ 10; `ch3..6` share IRQ 11) so DShot and ADC sense never
collapse onto one priority.

| Domain | `STM32G431` (`PRIGROUP=5`, 2:2 split) | `STM32G071` (2-bit fixed levels) |
| --- | --- | --- |
| Fault (highest) | `TIM1_BRK_TIM15` (IRQ 24): preempt 0, sub 0 | `TIM1_BRK_UP_TRG_COM` (IRQ 13): level 0 |
| Fast — comm | `TIM1_TRG_COM_TIM17` (26), `TIM2` (28), `COMP1_2_3` (64): preempt 1, sub 1 | `TIM1_CC` (14), `TIM2` (15), `ADC1_COMP` (12): level 1 |
| Fast — sense | `DMA1` ADC ch (11+ch), `ADC1_2` (18): preempt 1, sub 2 | `DMA1` ADC ch (IRQ 10 for ch1): level 1 |
| Fast — tick | `TIM1_UP_TIM16` (25), `TIM6_DAC` (54): preempt 1, sub 3 | `TIM6_DAC_LPTIM1` (17): level 1 |
| DShot (lowest) | `TIM3` (29), `DMA1` DShot ch (11+ch): preempt 2, sub 0 | `TIM3` (16), `DMA1` DShot ch (IRQ 9 for ch0): level 2 |

On `STM32G071`, `TIM1_BRK`, `TIM1_UP`, and `TIM1_COM` share IRQ 13, so
`ak_esc_stm32_boot_g071_tim1_irq_dispatch()` services `BIF`/`B2IF` directly at
priority 0, masks `UIE`/`COMIE`, records deferred flags under a brief `PRIMASK`
critical section (avoiding `__atomic_*` libatomic calls absent on ARMv6-M),
and pends `TIM6_DAC_LPTIM1` (IRQ 17, priority 1) via `NVIC_ISPR` so `ak_esc_t`
stays strictly single-threaded. `tests/test_stm32_boot.c` verifies all register
writes, sequencing, timeout paths, AF-enable guards, NVIC word alignment,
priority ordering, and `G071` IRQ 13 deferral against an ordered mock trace.

### Standalone linked ELF footprint & automated budgets (`make -C firmware/esc link-check`)

Linked with `arm-none-eabi-gcc` 13.3.1 (`-Os -mthumb -ffreestanding
-fno-builtin -nostdlib -fstack-usage -Wl,--gc-sections -Wl,--no-undefined` +
`-lgcc`, zero warnings, zero undefined symbols) using `tools/link_check_main.c`
pulling in `ak_esc.c`, `ak_esc_cfg.c`, `ak_esc_diag.c`, `ak_esc_dshot.c`,
`ak_esc_mailbox.c`, `ak_esc_port.c`, `ak_esc_stm32.c`, and
`ak_esc_stm32_boot.c`. `link-check` enforces `FLASH <= 20480 B`,
`RAM <= 2048 B`, stack headroom `>= 2048 B` against conservative 32 KB SRAM,
strictly `static` `.su` entries, and max single-function stack frame
`<= 512 B`. Simulated / link-verified only; not yet flashed on hardware.

| Section / Metric | `ak_esc_g071.elf` (`STM32G071`, M0+) | `ak_esc_g431.elf` (`STM32G431`, M4) | Budget |
| --- | ---: | ---: | ---: |
| `.isr_vector` | 192 B | 472 B | — |
| `.text` | 15828 B | 13952 B | — |
| `.rodata` | 244 B | 244 B | — |
| `.data` | 0 B | 0 B | — |
| `.bss` | 932 B | 928 B | — |
| **Flash total** (`.isr_vector` + `.text` + `.rodata` + `.data`) | **16264 B** (12.4% of 128 KB) | **14668 B** (11.2% of 128 KB) | ≤ 20480 B |
| **RAM total** (`.data` + `.bss`) | **932 B** (2.5% of 36 KB; 2.8% w/ parity) | **928 B** (2.8% of 32 KB) | ≤ 2048 B |
| **Stack headroom** (vs 32 KB SRAM) | **31836 B** | **31840 B** | ≥ 2048 B |
| **Max single-fn stack** (`ak_esc_boot_main`) | **416 B** | **400 B** | ≤ 512 B |

## Power-on diagnostics, fault history, and EDT scheduling (`ak_esc_diag.h` / `ak_esc_diag.c`)

`ak_esc_diag_t` (embedded in `ak_esc_t`, 112 B, zero heap) provides:

- **Pre-arm lockout bitmask (`AK_ESC_DIAG_LOCK_*`):** fresh sense (`NO_SENSE`),
  supply window (`UNDERVOLTAGE` / `OVERVOLTAGE`), temperature sanity
  (`-40..150 °C` and `< overtemp_clear_c`), stopped zero-current offset check
  (`|phase_ma| <= min(2000 mA, current_limit_ma / 8)` plus latched 16-sample
  calibration verdict), live external `BKIN` hardware fault (`HW_FAULT`),
  `LINK_BAD`, and permanent `CONFIG` fault.
- **Saturating counters & ring history:** 8-entry newest-overwrites-oldest
  fault history ring plus `uint16_t` saturating counters for desync, stall,
  overcurrent, overtemp, hardware trips, UV, OV, braking, signal loss, and
  sense loss. `ak_esc_diag_reset_counters()` clears counters, history, and
  DShot CRC totals while preserving the zero-current calibration verdict.
- **DShot CRC error rate:** monotonic saturating totals plus a halving 1024-frame
  sliding window reporting error rate in basis points (`0..10000`, or `-1` when
  empty).
- **Unified EDT scheduling (`ak_esc_diag_edt_value()`):** shared by single-priority
  and mailbox paths (`ak_esc_telem_snapshot_t.status_events`). Normal healthy
  64-frame cycle sends temperature (`0`), voltage (`16`), current (`32`), and
  `STATE_EVENTS` (`48`, EDT type `0xE`), leaving 60/64 slots for eRPM. When any
  lockout or runtime alert (`LINK_BAD`, `brake_ov_guarded`) is active,
  `STATE_EVENTS` is promoted onto slots `4, 12, 20, 28, 36, 44, 52, 60` (9/64
  total) without starving T/V/I frames. `STATE_EVENTS` still reports `NO_SENSE`
  before the first valid measurement arrives.

## State machine

| State | Bridge | Leaves when |
| --- | --- | --- |
| DISARMED | off | zero throttle for `arm_ms` with good supply, temperature and measurements → IDLE |
| IDLE | off | throttle ≥ 48 → ALIGN |
| ALIGN | driven | after `align_ms` (two steps, `align_duty`) → START |
| START | driven | `handover_crossings` consistent crossings → RUN; `start_timeout_ms` → retry |
| RUN | driven | zero throttle → IDLE; rotor lost → retry |
| RETRY_WAIT | off | after `restart_delay_ms` → ALIGN |
| FAULT | off | cause gone and zero throttle for `arm_ms` → IDLE |

Zero throttle returns any armed state to IDLE and clears the retry count.

## Commutation

Six sectors, each driving one phase with PWM, holding one low and floating the
third. The floating phase's back-EMF crosses the neutral in the middle of the
sector; commutation follows 30 degrees later, less `advance_deg` (a fixed
angle, 0 to 25).

A comparator sample counts only after a blanking time (a fifth of a sector in
RUN). A crossing is accepted when the phase has first been seen on the near
side and then `zc_samples` times in a row on the far side. The first condition
matters: just after commutation the winding current clamps the floating phase
to the far-side rail through a body diode.

**Start.** The field is stepped at a rising rate. Below `listen_erpm` the
comparator is ignored, because the back-EMF is smaller than the noise. Above
it, crossings pull the commutation forward, and a phase that reads steadily on
the far side (rotor ahead of the field) advances the field at once. Handover
needs `handover_crossings` in a row whose spacing agrees within a factor of two.

**Rotor lost.** In RUN the timer forces a commutation if no crossing arrives in
two sectors. Misses, and crossings outside half to double the expected spacing,
add to a score that good crossings pay down. A high score, four misses in a row
or a speed below `min_erpm` turns the bridge off. After `max_restarts` retries
the fault latches. The count clears after one second of running.

## Duty and current

Duty follows throttle between `min_duty` and `max_duty`, limited in rate each
way. Above `current_limit_ma` the duty ceiling is cut on every measurement.

**Raising the throttle.** After power-up, and after any rejected frame, a
higher throttle is taken only once three frames in a row have passed; the first
two are ignored for throttle. A lower throttle, or zero, is taken at once. A
test or a port that sends a single frame and expects the new throttle will not
get it.

**Noise on the signal line.** A four bit checksum passes one random frame in
sixteen, hence the rule above. In addition, when more than
about two frames in three are rejected the link counts as bad: the throttle
holds and the signal timeout runs. A single corrupted frame that passes the
checksum on a clean link cannot be told from a real one.

**Braking.** While braking current exceeds `brake_limit_ma`, or the supply
exceeds `overvoltage_mv`, the duty stops falling. It may be given back, but
only while the motor is still losing speed, and never above the duty it was
last settled at, scaled down by the speed lost since. A commanded increase is
still followed. If the condition lasts `brake_fault_ms` without a break, the
bridge turns off and the fault latches: by then the reading is wrong, or
something outside is turning the motor. Turning off means no more braking, but
also no drive, including when a windmilling propeller is the cause.

This limits braking; it does not absorb energy. A supply that cannot take
current back can still rise, so the power stage needs its own margin.

## A stuck measurement

No single stuck reading can raise the duty above what the throttle asks for, or
above what the motor was already running at.

| Stuck reading | Effect |
| --- | --- |
| Current at zero, or any value inside both limits | **The software current limit and overcurrent trip are lost.** Only the hardware trip covers this. |
| Current high | Duty is cut, or the fault trips |
| Current negative beyond `brake_limit_ma` | Duty held within the bound above, then fault |
| Supply high | The same, then overvoltage fault; no arming |
| Supply low | Undervoltage fault; no arming |
| Supply at a normal value | Undervoltage and overvoltage protection are lost |
| Temperature high | Overtemperature fault |
| Temperature normal | Overtemperature protection is lost |

## Safety behaviour

The bridge is off after `ak_esc_init()`, in every non-driving state and on every
fault.

| Condition | Response |
| --- | --- |
| No valid frame, or a mostly rejected link, for `signal_timeout_ms` | off, DISARMED |
| Supply below `undervoltage_mv` for `undervoltage_ms` | off, latched |
| Current at or above `overcurrent_ma` for two samples | off, latched |
| Braking current or supply over its limit for `brake_fault_ms` | off, latched |
| Temperature at or above `overtemp_c` | off, latched until below `overtemp_clear_c` |
| No measurements for `sense_timeout_ms` | off, latched |
| Port's hardware trip | off, latched |
| Rotor lost or never found, retries spent | off, latched |
| Rejected configuration | off, permanently |

A latched fault clears only by re-arming with zero throttle. Direction (DShot
commands 7, 8, 20, 21) and extended telemetry (13, 14) change only with the
motor stopped, the telemetry bit set and six identical frames.

## Fault injection

`tests/test_faults.c` applies each fault to the four simulated motors at idle,
half and full throttle, while running, and (for sensor and comparator faults)
during a start or a throttle change. Throughout, the duty stays at or below
what was already applied or asked for, the phase current stays under 1.2 times
`overcurrent_ma` (1.3 for comparator faults), and a latched fault stays latched once its cause is removed.
`test-sanitize` runs the same matrix; only the simulated motor model is left
uninstrumented, because it is where the time goes and none of it ships.

| Fault | Bridge off within | Recorded as |
| --- | --- | --- |
| Current at or above the trip level | 5 ms | overcurrent |
| Current stuck negative | 210 ms | braking |
| Supply reading zero, or supply collapsed | 60 ms | undervoltage |
| Supply reading high | 210 ms (in RUN) | overvoltage |
| Measurements stop | 25 ms | sense lost |
| Crossings lost, comparator stuck, rotor jammed, many false crossings | 50 ms | desync or overcurrent |
| Comparator inverted | 400 ms | desync |
| DShot lost or pure noise | 110 ms | signal lost |
| DShot frames of random bits | 200 ms | signal lost |

The times are for faults that arrive while running; `current held` or `zero`,
offsets, noise, gaps, load steps, a short prop strike, supply sag,
regeneration and a half noisy link may leave the motor running, inside the
bounds above.

What the suite shows that the software does not cover:

- A current reading stuck at a normal value removes the software current limit.
- False or missing crossings at full throttle commutate against the back-EMF.
  The simulated phase current then reaches up to 1.24 times `overcurrent_ma`
  (100 noise sequences per motor) before the overcurrent trip, which needs two
  measurements, turns the bridge off. Faster measurement or the hardware trip
  narrows this.
- Overvoltage and braking are acted on in RUN, not during alignment or start.
  Starting from IDLE is blocked while the bus reads above `overvoltage_mv`, and
  arming requires a fresh measurement (`sense_timeout_ms`).
- Random frames can set any throttle until the link is declared bad.

`tests/test_stress.c` adds open-phase (A/B/C) detection, load-step and
consecutive locked-rotor recovery/forgiveness, brownout/over-voltage and
stale/non-monotonic arming guards, DShot command-storm and loss-of-signal
timing across ALIGN/START/RUN, and mailbox burst/preemption ordering checks.

`tests/test_stm32_closed_loop.c` drives the full `STM32G431` and `STM32G071`
register-level ISR chain (`TIM1` BRK/UP/COM, `COMP` with `POLARITY` inversion,
`TIM2` CCR1/CCR2 commutation/blanking, `ADC1`+`DMA1` fixed-point sensing, and
`TIM3`+`DMA1` bidirectional DShot600 capture/reply decoded by the flight
controller's GCR/EDT decoder) against `rig.c`'s 3-phase motor model through
arm, align, start, closed-loop run, eRPM/EDT telemetry, priority-split
isolation, `BKIN`/`BKIN2` break latching, overcurrent, and locked-rotor stall.

## DShot

Frames arrive as 32 edge timestamps, so signal polarity does not matter.
Bidirectional mode expects the inverted checksum and answers every valid frame
with 21 levels at five quarters of the frame's bit rate. The eRPM value is the
period of one electrical revolution in microseconds as a 3-bit exponent and
9-bit mantissa, always normalised, which also keeps it distinct from extended
telemetry. Above 65 ms per revolution it reads as stopped.

## Timing budget

Arithmetic from the settings, not measurements on any MCU. Instruction counts,
load estimates and memory are in [budget.md](budget.md).

| Electrical speed | One sector | 30° | Comment |
| --- | --- | --- | --- |
| 1 200 eRPM (`min_erpm`) | 8.3 ms | 4.2 ms | |
| 100 000 eRPM | 100 µs | 50 µs | |
| 300 000 eRPM | 33 µs | 17 µs | 1 µs time step is 1.8° |
| 500 000 eRPM (`max_erpm`) | 20 µs | 10 µs | |

- Comparator samples: several are needed in the clean part of each sector. The
  tests sample every 2 µs, and every 21 µs (once per 48 kHz PWM period) only at
  low throttle. High speed needs sampling much faster than the PWM, or a
  comparator edge interrupt with the port doing the confirmation.
- Timer to bridge update: the delay adds directly to commutation angle; aim
  under 2 µs.
- DShot600 frame: 27 µs, and the reply starts about 30 µs after it, so decode
  and reply encoding must finish inside that gap.

## What the MCU and power stage must provide

- Three complementary PWM pairs with hardware dead time and a hardware break
  input that disables all gates without software.
- Gate driver inputs that are off while the MCU is in reset or unprogrammed.
- An independent watchdog: if the core stops being called, the outputs must
  turn off. The core cannot do this for itself.
- Three back-EMF comparators or a fast ADC with a virtual neutral, sampled
  where the PWM makes the reading valid.
- A 1 MHz free running time base and a one shot compare.
- DShot input capture at 8 MHz or finer with DMA, and the same pin usable as a
  timed output for replies.
- Signed current sense (both directions), supply voltage and temperature.
- A hardware overcurrent trip. The software limits are too slow for a shorted
  winding, and they do nothing if the current reading sticks.

## Known gaps

- Restarting a motor that is still spinning goes through alignment, which
  brakes it. There is no catch-spinning.
- No demagnetisation-time adaptation, variable PWM frequency, braking mode or
  stored configuration.
- A duty falling much faster than the default can lose the rotor in the
  simulation; the retry logic then restarts it.
- The default `overvoltage_mv` (29 V) suits packs up to 6S. A lower voltage
  design needs its own value.
- The simulation has no switching effects, so blanking and filtering figures
  must be revisited on hardware.

## Later

Field oriented control, sinusoidal start, a bootloader with firmware update
over the signal wire, stored and host-editable configuration, speed dependent
advance, catch-spinning.

## References

- Brushless Whoop, "DSHOT - the missing handbook":
  <https://brushlesswhoop.com/dshot-and-bidirectional-dshot/> (frame, checksum,
  reply coding).
- The flight controller's decoder, `firmware/src/core/flight/ak_dshot_*.c`.
- Six-step sensorless commutation is textbook material; see Microchip AN857,
  "Brushless DC Motor Control Made Easy".

No code was taken from AM32, BLHeli or Bluejay.
