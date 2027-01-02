/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_PORT_G071_H
#define AK_ESC_PORT_G071_H

#include "ak_esc_port.h"

/*
 * STM32G071 (Cortex-M0+ @ 64 MHz) AK ESC port contract.
 *
 * Peripheral role assignment (RM0444):
 * - TIM1: 48 kHz center-aligned 3-phase complementary PWM (CH1/1N, CH2/2N,
 *   CH3/3N), hardware deadtime (DTG = 26 => 406 ns at 64 MHz), hardware
 *   break BKIN/BKIN2, and CH4/TRGO2 ADC sense trigger during PWM on-time.
 * - TIM2: 32-bit 1 MHz free-running timebase + CCR1 one-shot commutation IRQ.
 * - COMP1/COMP2: multiplexed 3-phase BEMF comparators with TIM1 blanking & EXTI.
 * - ADC1 + DMA1 (DMAMUX): bus voltage, phase current, stage temperature.
 * - TIM3 + DMA1 (DMAMUX): 16-bit 32 MHz DShot input capture (unwrapped to
 *   uint32_t) and 21-level bidirectional reply output on the same pin.
 * - TIM6: 1 kHz protection, duty slew, and mailbox poll tick.
 *
 * NVIC priority split (2 bits => 4 preemption levels 0..3, no subpriority):
 * - Priority 0: TIM1_BRK (sets atomic hw_fault_seq; MOE cleared in silicon)
 * - Priority 1: Fast domain (non-reentrant ak_esc_t owner: COMP/TIM2/ADC/TIM6;
 *   equal NVIC priority prevents preemption between ak_esc_t callers)
 * - Priority 2: DShot TIM3/DMA capture & reply (preemptible by commutation!)
 * - Priority 3: Idle / background
 */

#define AK_ESC_G071_SYSCLK_HZ 64000000u
#define AK_ESC_G071_FLASH_BYTES 131072u
#define AK_ESC_G071_SRAM_BYTES 36864u
#define AK_ESC_G071_PRIO_BITS 2u
#define AK_ESC_G071_PRIGROUP 0u
#define AK_ESC_G071_FAULT_PRIO 0u
#define AK_ESC_G071_FAST_PRIO 1u
#define AK_ESC_G071_DSHOT_PRIO 2u
#define AK_ESC_G071_BG_PRIO 3u
#define AK_ESC_G071_SUB_BREAK 0u
#define AK_ESC_G071_SUB_COMM 1u
#define AK_ESC_G071_SUB_SENSE 2u
#define AK_ESC_G071_SUB_TICK 3u
#define AK_ESC_G071_PWM_HZ 48000u
#define AK_ESC_G071_PWM_ARR 667u /* 64 MHz / (2 * 48 kHz) = 666.7 -> 47.98 kHz */
#define AK_ESC_G071_DEADTIME_NS 406u
#define AK_ESC_G071_DTG 26u      /* 26 / 64 MHz = 406.25 ns */
#define AK_ESC_G071_DSHOT_HZ 32000000u /* 64 MHz / 2: 106.7 us frame = 3413 ticks */
#define AK_ESC_G071_DSHOT_BITS 16u
#define AK_ESC_G071_COMP_COUNT 2u
#define AK_ESC_G071_ADC_COUNT 1u

#define AK_ESC_PORT_G071_INIT                                                  \
    {                                                                          \
        .target = AK_ESC_TARGET_STM32G071,                                     \
        .core = AK_ESC_CORE_CORTEX_M0PLUS,                                     \
        .name = "stm32g071",                                                   \
        .sysclk_hz = AK_ESC_G071_SYSCLK_HZ,                                    \
        .flash_bytes = AK_ESC_G071_FLASH_BYTES,                                \
        .sram_bytes = AK_ESC_G071_SRAM_BYTES,                                  \
        .has_hw_idiv = 0u,                                                     \
        .nvic =                                                                \
            {                                                                  \
                .prio_bits = AK_ESC_G071_PRIO_BITS,                            \
                .prigroup = AK_ESC_G071_PRIGROUP,                              \
                .fault_prio = AK_ESC_G071_FAULT_PRIO,                          \
                .fast_prio = AK_ESC_G071_FAST_PRIO,                            \
                .dshot_prio = AK_ESC_G071_DSHOT_PRIO,                          \
                .bg_prio = AK_ESC_G071_BG_PRIO,                                \
                .sub_break = AK_ESC_G071_SUB_BREAK,                            \
                .sub_comm = AK_ESC_G071_SUB_COMM,                              \
                .sub_sense = AK_ESC_G071_SUB_SENSE,                            \
                .sub_tick = AK_ESC_G071_SUB_TICK,                              \
            },                                                                 \
        .periph =                                                              \
            {                                                                  \
                .pwm_timer = AK_ESC_TIMER_1,                                   \
                .timebase_timer = AK_ESC_TIMER_2,                              \
                .dshot_timer = AK_ESC_TIMER_3,                                 \
                .tick_timer = AK_ESC_TIMER_6,                                  \
                .dshot_timer_bits = AK_ESC_G071_DSHOT_BITS,                    \
                .bemf_comp_count = AK_ESC_G071_COMP_COUNT,                     \
                .adc_instances = AK_ESC_G071_ADC_COUNT,                        \
                .dmamux_channels = 3u,                                         \
                .adc_trigger = AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME,             \
                .comp_blanking_tim1 = 1u,                                      \
                .dshot_capture_hz = AK_ESC_G071_DSHOT_HZ,                      \
                .timebase_hz = 1000000u,                                       \
                .tick_hz = 1000u,                                              \
            },                                                                 \
        .pwm =                                                                 \
            {                                                                  \
                .timer_clk_hz = AK_ESC_G071_SYSCLK_HZ,                         \
                .pwm_freq_hz = AK_ESC_G071_PWM_HZ,                             \
                .arr = AK_ESC_G071_PWM_ARR,                                    \
                .deadtime_ns = AK_ESC_G071_DEADTIME_NS,                        \
                .dtg_reg = AK_ESC_G071_DTG,                                    \
                .hw_break_required = 1u,                                       \
                .break_clears_moe = 1u,                                        \
                .break_aoe_disabled = 1u,                                      \
                .idle_safe_off = 1u,                                           \
                .iwdg_required = 1u,                                           \
            },                                                                 \
    }

_Static_assert(
    AK_ESC_PORT_CONST_CHECK(
        AK_ESC_G071_SYSCLK_HZ, AK_ESC_G071_FLASH_BYTES,
        AK_ESC_G071_SRAM_BYTES, AK_ESC_G071_PRIO_BITS,
        AK_ESC_G071_FAULT_PRIO, AK_ESC_G071_FAST_PRIO,
        AK_ESC_G071_DSHOT_PRIO, AK_ESC_G071_BG_PRIO, AK_ESC_G071_SUB_BREAK,
        AK_ESC_G071_SUB_COMM, AK_ESC_G071_SUB_SENSE, AK_ESC_G071_SUB_TICK,
        AK_ESC_G071_DSHOT_HZ, 1000000u, 1000u, AK_ESC_G071_DSHOT_BITS,
        AK_ESC_G071_COMP_COUNT, AK_ESC_G071_ADC_COUNT,
        AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME, 1u, AK_ESC_G071_SYSCLK_HZ,
        AK_ESC_G071_PWM_HZ, AK_ESC_G071_DEADTIME_NS, AK_ESC_G071_PWM_ARR, 1u,
        1u, 1u, 1u, 1u),
    "STM32G071 port profile violates contract invariants");
_Static_assert(AK_ESC_G071_PRIGROUP == 0u,
               "G071 Cortex-M0+ must use fixed PRIGROUP=0");
_Static_assert(AK_ESC_G071_PWM_ARR ==
                       AK_ESC_G071_SYSCLK_HZ / (2u * AK_ESC_G071_PWM_HZ) ||
                   AK_ESC_G071_PWM_ARR ==
                       AK_ESC_G071_SYSCLK_HZ / (2u * AK_ESC_G071_PWM_HZ) + 1u,
               "G071 TIM1 ARR does not match center-aligned PWM frequency");
_Static_assert(AK_ESC_G071_DTG <= 127u &&
                   ((uint32_t)AK_ESC_G071_DTG * 1000000u) /
                           (AK_ESC_G071_SYSCLK_HZ / 1000u) ==
                       AK_ESC_G071_DEADTIME_NS,
               "G071 TIM1 DTG does not match declared deadtime_ns");
_Static_assert((uint32_t)AK_ESC_G071_DSHOT_HZ <=
                   (uint32_t)(65535u * 8500u), /* < 16-bit full span at 150 */
               "G071 DShot150 frame must fit inside 16-bit capture timer");

#if defined(AK_ESC_PORT_TARGET_G071) && defined(__arm__)
#ifdef __ARM_FEATURE_IDIV
#error "STM32G071 target build must not assume hardware integer divide"
#endif
#if defined(__ARM_ARCH) && (__ARM_ARCH != 6)
#error "STM32G071 target build requires ARMv6-M (Cortex-M0+)"
#endif
#endif

#endif /* AK_ESC_PORT_G071_H */
