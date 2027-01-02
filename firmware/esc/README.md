# AK ESC

Six-step sensorless firmware core for a brushless ESC, in C11.

**This is simulated only. It has never driven a motor and has no board
target.** No power stage or pinout has been chosen, and nothing here can be
flashed. Passing tests say the logic and register sequences behave against the
host models in `tests/rig.c` and `tests/test_stm32_regs.c`, not that it is safe
on hardware or ready to fly.

```sh
make -C firmware/esc test            # host tests, warnings are errors
make -C firmware/esc test-sanitize   # the same under ASan and UBSan
make -C firmware/esc size            # object-only Cortex-M0+ and M4 build
make -C firmware/esc insn-count      # instructions per entry point, under QEMU
```

`size` needs `arm-none-eabi-gcc` on PATH, or `CROSS=/path/to/arm-none-eabi-`.

## What is here

- `include/ak_esc_hal.h`: what a port must provide. A half bridge can be off,
  PWM or low; there is no value that turns both of its transistors on.
- `include/ak_esc_mailbox.h`, `src/ak_esc_mailbox.c`: lock-free SPSC mailbox
  splitting DShot capture/reply (lower NVIC priority) from commutation, sense,
  and tick (higher NVIC priority).
- `include/ak_esc_port.h`, `include/ak_esc_port_g431.h`,
  `include/ak_esc_port_g071.h`, `src/ak_esc_port.c`: freestanding, CMSIS-free
  target port contracts and NVIC/timer/ADC/PWM profiles for `STM32G431` and
  `STM32G071`.
- `include/ak_esc_stm32_regs.h`, `include/ak_esc_stm32.h`,
  `src/ak_esc_stm32.c`: freestanding, CMSIS-free register-level HAL scaffolding
  for `TIM1` (complementary PWM, dead-time, `BKIN`/`BKIN2` `MOE` shutdown,
  `TRGO2` ADC trigger, `OC5` blanking), `TIM2` (1 MHz one-shot), `COMP`
  (mux/blanking/polarity), `ADC1` (external `TIM1_TRGO2` trigger + DMA), and
  `TIM3`+`DMA1`+`DMAMUX1` DShot capture/reply wired to `ak_esc_mailbox`.
- `src/ak_esc.c`: arming, alignment, start, sensorless commutation, duty ramps,
  current limiting, desync and stall handling, protections.
- `src/ak_esc_dshot.c`: DShot150/300/600 decoding and bidirectional replies
  (eRPM and extended telemetry), checked against the flight controller's own
  decoder in `../src/core/flight/`.
- `tests/`: a three-phase motor and inverter model (`rig.c`) plus memory-mapped
  `STM32G431`/`STM32G071` register mock tests (`test_stm32_regs.c`).
- [`docs/design.md`](docs/design.md): state machine, timing, safety behaviour,
  MCU requirements and what comes later.

## Limits of the simulation

The inverter is an average-voltage model: no switching ripple, dead time,
comparator offset, ringing or supply sag. The four motors are illustrative
parameter sets, not measured products, and each needs its own start settings
(`tests/motors.h`). The defaults are not safe for an arbitrary motor.

GPL-3.0-or-later, like the rest of `firmware/`.
