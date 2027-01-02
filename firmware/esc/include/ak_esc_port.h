/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_PORT_H
#define AK_ESC_PORT_H

#include <stdint.h>

#include "ak_esc_dshot.h"
#include "ak_esc_hal.h"

/*
 * Freestanding, CMSIS-free MCU port contract for AK ESC targets.
 *
 * Defines the peripheral role assignments, NVIC priority-split invariants,
 * PWM deadtime/break safety requirements, and timing constraints shared by
 * target ports without depending on vendor or CMSIS headers.
 */

typedef enum {
    AK_ESC_TARGET_STM32G431 = 1,
    AK_ESC_TARGET_STM32G071 = 2
} ak_esc_target_t;

typedef enum {
    AK_ESC_CORE_CORTEX_M4 = 1,
    AK_ESC_CORE_CORTEX_M0PLUS = 2
} ak_esc_core_t;

typedef enum {
    AK_ESC_TIMER_1 = 1,
    AK_ESC_TIMER_2 = 2,
    AK_ESC_TIMER_3 = 3,
    AK_ESC_TIMER_6 = 6,
    AK_ESC_TIMER_15 = 15,
    AK_ESC_TIMER_16 = 16
} ak_esc_hw_timer_t;

typedef struct {
    uint8_t prio_bits;  /* implemented NVIC priority bits (4 on M4, 2 on M0+) */
    uint8_t prigroup;   /* AIRCR.PRIGROUP split (0 on M0+ fixed, 5 on M4 2:2) */
    uint8_t fault_prio; /* highest preemption group: hardware break latch */
    uint8_t fast_prio;  /* commutation domain: COMP/Timer/Sense/Tick */
    uint8_t dshot_prio; /* lower preemption group: DShot DMA & reply */
    uint8_t bg_prio;    /* lowest priority: idle / housekeeping */
    /* Tie-break order inside fast_prio (hardware subpriority on M4). */
    uint8_t sub_break;
    uint8_t sub_comm;
    uint8_t sub_sense;
    uint8_t sub_tick;
} ak_esc_nvic_split_t;

typedef enum {
    AK_ESC_ADC_TRIG_NONE = 0,
    AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME = 1,
    AK_ESC_ADC_TRIG_TIM1_CH4_ON_TIME = 2
} ak_esc_adc_trig_t;

typedef struct {
    ak_esc_hw_timer_t pwm_timer;       /* complementary 3-phase + BKIN */
    ak_esc_hw_timer_t timebase_timer;  /* 32-bit 1 MHz timebase + one-shot */
    ak_esc_hw_timer_t dshot_timer;     /* >= 8 MHz capture + reply timer */
    ak_esc_hw_timer_t tick_timer;      /* 1 kHz protection/slew tick */
    uint8_t dshot_timer_bits;          /* 16 or 32; 16-bit must unwrap to u32 */
    uint8_t bemf_comp_count;           /* 3 on G431, 2 muxed on G071 */
    uint8_t adc_instances;             /* 2 on G431, 1 on G071 */
    uint8_t dmamux_channels;           /* DMAMUX channels used (capture/reply/ADC) */
    ak_esc_adc_trig_t adc_trigger;     /* TIM1 PWM on-time ADC trigger */
    uint8_t comp_blanking_tim1;        /* hardware TIM1 OC blanking wired to COMP */
    uint32_t dshot_capture_hz;         /* >= 8 MHz required by decoder */
    uint32_t timebase_hz;              /* 1 MHz free-running microsecond base */
    uint32_t tick_hz;                  /* 1000 Hz */
} ak_esc_periph_map_t;

typedef struct {
    uint32_t timer_clk_hz;
    uint32_t pwm_freq_hz;
    uint16_t arr;              /* center-aligned ARR: timer_clk / (2 * freq) */
    uint16_t deadtime_ns;      /* hardware deadtime in [150, 2000] ns */
    uint8_t dtg_reg;           /* TIM1_BDTR.DTG encoded value (CKD=00) */
    uint8_t hw_break_required; /* TIM1 BKIN/BKIN2 mandatory */
    uint8_t break_clears_moe;  /* BKIN/BKIN2 clears TIM1_BDTR.MOE in silicon */
    uint8_t break_aoe_disabled;/* TIM1_BDTR.AOE=0: no auto re-enable after break */
    uint8_t idle_safe_off;     /* OSSI=1, OSSR=1, gate drivers pull off in reset */
    uint8_t iwdg_required;     /* independent watchdog mandatory on target */
} ak_esc_pwm_contract_t;

typedef struct {
    ak_esc_target_t target;
    ak_esc_core_t core;
    const char *name;
    uint32_t sysclk_hz;
    uint32_t flash_bytes;
    uint32_t sram_bytes;
    uint8_t has_hw_idiv;
    ak_esc_nvic_split_t nvic;
    ak_esc_periph_map_t periph;
    ak_esc_pwm_contract_t pwm;
} ak_esc_port_profile_t;

/* Compile-time constant check helper for target header #define parameters. */
#define AK_ESC_PORT_CONST_CHECK(sysclk, flash, sram, pbits, fault_p, fast_p,   \
                                dshot_p, bg_p, sb, sc, ss, st, dshot_hz,       \
                                tb_hz, tick_hz, dshot_bits, comps, adcs,       \
                                adc_trig, comp_blk, tclk_hz, pwm_hz, dt_ns,    \
                                arr_v, bkin, b_moe, b_aoe_off, off_safe, iwdg) \
    ((sysclk) >= 48000000u && (flash) >= 32768u && (sram) >= 8192u &&          \
     (pbits) >= 2u && (pbits) <= 4u && (fault_p) < (fast_p) &&                 \
     (fast_p) < (dshot_p) && (dshot_p) <= (bg_p) &&                            \
     (bg_p) < (1u << (pbits)) && (sb) < (sc) && (sc) < (ss) && (ss) < (st) &&  \
     (dshot_hz) >= 8000000u && (tb_hz) == 1000000u && (tick_hz) == 1000u &&    \
     (dshot_bits) >= 16u && (comps) >= 2u && (adcs) >= 1u &&                   \
     (adc_trig) != AK_ESC_ADC_TRIG_NONE && (comp_blk) == 1u &&                 \
     (tclk_hz) > 0u && (tclk_hz) <= (sysclk) &&                                \
     (pwm_hz) >= 24000u && (pwm_hz) <= 96000u &&                               \
     (dt_ns) >= 150u && (dt_ns) <= 2000u &&                                    \
     (arr_v) >= 400u && (bkin) == 1u && (b_moe) == 1u && (b_aoe_off) == 1u &&  \
     (off_safe) == 1u && (iwdg) == 1u)

/* Runtime profile check predicate. */
#define AK_ESC_PORT_PROFILE_CHECK(p)                                           \
    AK_ESC_PORT_CONST_CHECK(                                                   \
        (p).sysclk_hz, (p).flash_bytes, (p).sram_bytes, (p).nvic.prio_bits,    \
        (p).nvic.fault_prio, (p).nvic.fast_prio, (p).nvic.dshot_prio,          \
        (p).nvic.bg_prio, (p).nvic.sub_break, (p).nvic.sub_comm,               \
        (p).nvic.sub_sense, (p).nvic.sub_tick, (p).periph.dshot_capture_hz,    \
        (p).periph.timebase_hz, (p).periph.tick_hz,                            \
        (p).periph.dshot_timer_bits, (p).periph.bemf_comp_count,               \
        (p).periph.adc_instances, (p).periph.adc_trigger,                      \
        (p).periph.comp_blanking_tim1, (p).pwm.timer_clk_hz,                   \
        (p).pwm.pwm_freq_hz, (p).pwm.deadtime_ns, (p).pwm.arr,                 \
        (p).pwm.hw_break_required, (p).pwm.break_clears_moe,                   \
        (p).pwm.break_aoe_disabled, (p).pwm.idle_safe_off,                     \
        (p).pwm.iwdg_required)

/* Decode STM32 TIM1_BDTR.DTG (assuming CKD=00, t_DTS = 1 / timer_clk_hz) to
 * nanoseconds (truncated). Returns 0 if timer_clk_hz < 1000. */
uint32_t ak_esc_port_deadtime_ns(uint32_t timer_clk_hz, uint8_t dtg_reg);

/* Validate a port profile at runtime. Returns 1 if valid, 0 otherwise. */
int ak_esc_port_valid(const ak_esc_port_profile_t *profile);

/* Return the static contract profile for a supported target, or NULL. */
const ak_esc_port_profile_t *ak_esc_port_profile(ak_esc_target_t target);

#endif /* AK_ESC_PORT_H */
