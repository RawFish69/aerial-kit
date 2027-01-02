/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_PORT_G431_H
#define AK_ESC_PORT_G431_H

#include "ak_esc_port.h"

/*
 * STM32G431 (Cortex-M4 @ 170 MHz) AK ESC port contract.
 *
 * Peripheral role assignment (RM0440):
 * - TIM1: 48 kHz center-aligned 3-phase complementary PWM (CH1/1N, CH2/2N,
 *   CH3/3N), hardware deadtime (DTG = 68 => 400 ns at 170 MHz), hardware
 *   break BKIN/BKIN2, and CH4/TRGO2 ADC sense trigger during PWM on-time.
 * - TIM2: 32-bit 1 MHz free-running timebase + CCR1 one-shot commutation IRQ.
 * - COMP1/COMP2/COMP3: 3-phase BEMF comparators with TIM1 blanking & EXTI IRQ.
 * - ADC1/ADC2 + DMA1 (DMAMUX): bus voltage, phase current, stage temperature.
 * - TIM3 + DMA1 (DMAMUX): 16-bit 42.5 MHz DShot input capture (unwrapped to
 *   uint32_t) and 21-level bidirectional reply output on the same pin.
 * - TIM6: 1 kHz protection, duty slew, and mailbox poll tick.
 *
 * NVIC priority split (4 bits, PRIGROUP=5 -> 2-bit preemption, 2-bit sub):
 * - Preemption 0: TIM1_BRK (sets atomic hw_fault_seq; MOE cleared in silicon)
 * - Preemption 1: Fast domain (non-reentrant ak_esc_t owner)
 *     sub 0: fault sync, sub 1: COMP/TIM2, sub 2: ADC/DMA sense, sub 3: TIM6
 * - Preemption 2: DShot TIM3/DMA capture & reply (preemptible by commutation!)
 * - Preemption 3: Idle / background
 */

#define AK_ESC_G431_SYSCLK_HZ 170000000u
#define AK_ESC_G431_FLASH_BYTES 131072u
#define AK_ESC_G431_SRAM_BYTES 32768u
#define AK_ESC_G431_PRIO_BITS 4u
#define AK_ESC_G431_PRIGROUP 5u
#define AK_ESC_G431_FAULT_PRIO 0u
#define AK_ESC_G431_FAST_PRIO 1u
#define AK_ESC_G431_DSHOT_PRIO 2u
#define AK_ESC_G431_BG_PRIO 3u
#define AK_ESC_G431_SUB_BREAK 0u
#define AK_ESC_G431_SUB_COMM 1u
#define AK_ESC_G431_SUB_SENSE 2u
#define AK_ESC_G431_SUB_TICK 3u
#define AK_ESC_G431_PWM_HZ 48000u
#define AK_ESC_G431_PWM_ARR 1770u /* 170 MHz / (2 * 48 kHz) = 1770.8 -> 48.02 kHz */
#define AK_ESC_G431_DEADTIME_NS 400u
#define AK_ESC_G431_DTG 68u       /* 68 / 170 MHz = 400 ns */
#define AK_ESC_G431_DSHOT_HZ 42500000u /* 170 MHz / 4: 106.7 us frame = 4533 ticks */
#define AK_ESC_G431_DSHOT_BITS 16u
#define AK_ESC_G431_COMP_COUNT 3u
#define AK_ESC_G431_ADC_COUNT 2u

#define AK_ESC_PORT_G431_INIT                                                  \
    {                                                                          \
        .target = AK_ESC_TARGET_STM32G431,                                     \
        .core = AK_ESC_CORE_CORTEX_M4,                                         \
        .name = "stm32g431",                                                   \
        .sysclk_hz = AK_ESC_G431_SYSCLK_HZ,                                    \
        .flash_bytes = AK_ESC_G431_FLASH_BYTES,                                \
        .sram_bytes = AK_ESC_G431_SRAM_BYTES,                                  \
        .has_hw_idiv = 1u,                                                     \
        .nvic =                                                                \
            {                                                                  \
                .prio_bits = AK_ESC_G431_PRIO_BITS,                            \
                .prigroup = AK_ESC_G431_PRIGROUP,                              \
                .fault_prio = AK_ESC_G431_FAULT_PRIO,                          \
                .fast_prio = AK_ESC_G431_FAST_PRIO,                            \
                .dshot_prio = AK_ESC_G431_DSHOT_PRIO,                          \
                .bg_prio = AK_ESC_G431_BG_PRIO,                                \
                .sub_break = AK_ESC_G431_SUB_BREAK,                            \
                .sub_comm = AK_ESC_G431_SUB_COMM,                              \
                .sub_sense = AK_ESC_G431_SUB_SENSE,                            \
                .sub_tick = AK_ESC_G431_SUB_TICK,                              \
            },                                                                 \
        .periph =                                                              \
            {                                                                  \
                .pwm_timer = AK_ESC_TIMER_1,                                   \
                .timebase_timer = AK_ESC_TIMER_2,                              \
                .dshot_timer = AK_ESC_TIMER_3,                                 \
                .tick_timer = AK_ESC_TIMER_6,                                  \
                .dshot_timer_bits = AK_ESC_G431_DSHOT_BITS,                    \
                .bemf_comp_count = AK_ESC_G431_COMP_COUNT,                     \
                .adc_instances = AK_ESC_G431_ADC_COUNT,                        \
                .dmamux_channels = 3u,                                         \
                .adc_trigger = AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME,             \
                .comp_blanking_tim1 = 1u,                                      \
                .dshot_capture_hz = AK_ESC_G431_DSHOT_HZ,                      \
                .timebase_hz = 1000000u,                                       \
                .tick_hz = 1000u,                                              \
            },                                                                 \
        .pwm =                                                                 \
            {                                                                  \
                .timer_clk_hz = AK_ESC_G431_SYSCLK_HZ,                         \
                .pwm_freq_hz = AK_ESC_G431_PWM_HZ,                             \
                .arr = AK_ESC_G431_PWM_ARR,                                    \
                .deadtime_ns = AK_ESC_G431_DEADTIME_NS,                        \
                .dtg_reg = AK_ESC_G431_DTG,                                    \
                .hw_break_required = 1u,                                       \
                .break_clears_moe = 1u,                                        \
                .break_aoe_disabled = 1u,                                      \
                .idle_safe_off = 1u,                                           \
                .iwdg_required = 1u,                                           \
            },                                                                 \
    }

_Static_assert(
    AK_ESC_PORT_CONST_CHECK(
        AK_ESC_G431_SYSCLK_HZ, AK_ESC_G431_FLASH_BYTES,
        AK_ESC_G431_SRAM_BYTES, AK_ESC_G431_PRIO_BITS,
        AK_ESC_G431_FAULT_PRIO, AK_ESC_G431_FAST_PRIO,
        AK_ESC_G431_DSHOT_PRIO, AK_ESC_G431_BG_PRIO, AK_ESC_G431_SUB_BREAK,
        AK_ESC_G431_SUB_COMM, AK_ESC_G431_SUB_SENSE, AK_ESC_G431_SUB_TICK,
        AK_ESC_G431_DSHOT_HZ, 1000000u, 1000u, AK_ESC_G431_DSHOT_BITS,
        AK_ESC_G431_COMP_COUNT, AK_ESC_G431_ADC_COUNT,
        AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME, 1u, AK_ESC_G431_SYSCLK_HZ,
        AK_ESC_G431_PWM_HZ, AK_ESC_G431_DEADTIME_NS, AK_ESC_G431_PWM_ARR, 1u,
        1u, 1u, 1u, 1u),
    "STM32G431 port profile violates contract invariants");
_Static_assert(AK_ESC_G431_PRIGROUP >= (7u - AK_ESC_G431_PRIO_BITS) &&
                   AK_ESC_G431_BG_PRIO < (1u << (7u - AK_ESC_G431_PRIGROUP)) &&
                   AK_ESC_G431_SUB_TICK <
                       (1u << (AK_ESC_G431_PRIGROUP -
                               (7u - AK_ESC_G431_PRIO_BITS))),
               "G431 NVIC priorities exceed PRIGROUP split");
_Static_assert(AK_ESC_G431_PWM_ARR ==
                       AK_ESC_G431_SYSCLK_HZ / (2u * AK_ESC_G431_PWM_HZ) ||
                   AK_ESC_G431_PWM_ARR ==
                       AK_ESC_G431_SYSCLK_HZ / (2u * AK_ESC_G431_PWM_HZ) + 1u,
               "G431 TIM1 ARR does not match center-aligned PWM frequency");
_Static_assert(AK_ESC_G431_DTG <= 127u &&
                   ((uint32_t)AK_ESC_G431_DTG * 1000000u) /
                           (AK_ESC_G431_SYSCLK_HZ / 1000u) ==
                       AK_ESC_G431_DEADTIME_NS,
               "G431 TIM1 DTG does not match declared deadtime_ns");
_Static_assert((uint32_t)AK_ESC_G431_DSHOT_HZ <=
                   (uint32_t)(65535u * 8500u), /* < 16-bit full span at 150 */
               "G431 DShot150 frame must fit inside 16-bit capture timer");

#if defined(AK_ESC_PORT_TARGET_G431) && defined(__arm__)
#ifndef __ARM_FEATURE_IDIV
#error "STM32G431 target build requires hardware integer divide (Cortex-M4)"
#endif
#if defined(__ARM_ARCH) && (__ARM_ARCH < 7)
#error "STM32G431 target build requires ARMv7E-M (Cortex-M4)"
#endif
#endif

#endif /* AK_ESC_PORT_G431_H */
