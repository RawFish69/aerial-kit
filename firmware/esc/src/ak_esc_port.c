/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_port.h"

#include <stddef.h>

#include "ak_esc_port_g071.h"
#include "ak_esc_port_g431.h"

static const ak_esc_port_profile_t g431_profile = AK_ESC_PORT_G431_INIT;
static const ak_esc_port_profile_t g071_profile = AK_ESC_PORT_G071_INIT;

uint32_t ak_esc_port_deadtime_ns(uint32_t timer_clk_hz, uint8_t dtg_reg)
{
    uint32_t ticks;
    uint32_t clk_khz;

    if (timer_clk_hz < 1000u) {
        return 0u;
    }
    if ((dtg_reg & 0x80u) == 0u) {
        ticks = dtg_reg;
    } else if ((dtg_reg & 0xC0u) == 0x80u) {
        ticks = (64u + (uint32_t)(dtg_reg & 0x3Fu)) * 2u;
    } else if ((dtg_reg & 0xE0u) == 0xC0u) {
        ticks = (32u + (uint32_t)(dtg_reg & 0x1Fu)) * 8u;
    } else {
        ticks = (32u + (uint32_t)(dtg_reg & 0x1Fu)) * 16u;
    }
    clk_khz = timer_clk_hz / 1000u;
    return (ticks * 1000000u) / clk_khz;
}

int ak_esc_port_valid(const ak_esc_port_profile_t *p)
{
    uint32_t expected_arr;
    uint32_t dt_decoded;
    uint32_t dt_diff;
    uint32_t half_period_ns;

    if (p == NULL || p->name == NULL) {
        return 0;
    }
    if (!AK_ESC_PORT_PROFILE_CHECK(*p)) {
        return 0;
    }
    if (p->periph.pwm_timer == p->periph.timebase_timer ||
        p->periph.pwm_timer == p->periph.dshot_timer ||
        p->periph.pwm_timer == p->periph.tick_timer ||
        p->periph.timebase_timer == p->periph.dshot_timer ||
        p->periph.timebase_timer == p->periph.tick_timer ||
        p->periph.dshot_timer == p->periph.tick_timer) {
        return 0;
    }
    if (p->periph.dshot_timer_bits == 16u &&
        p->periph.dshot_capture_hz > 65535u * 8500u) {
        return 0;
    }
    expected_arr = p->pwm.timer_clk_hz / (2u * p->pwm.pwm_freq_hz);
    if (p->pwm.arr + 1u < expected_arr || p->pwm.arr > expected_arr + 1u) {
        return 0;
    }
    dt_decoded = ak_esc_port_deadtime_ns(p->pwm.timer_clk_hz, p->pwm.dtg_reg);
    dt_diff = dt_decoded > p->pwm.deadtime_ns ? dt_decoded - p->pwm.deadtime_ns
                                              : p->pwm.deadtime_ns - dt_decoded;
    half_period_ns = 1000000000u / (2u * p->pwm.pwm_freq_hz);
    if (dt_diff > 1u || (uint32_t)p->pwm.deadtime_ns * 4u >= half_period_ns) {
        return 0;
    }
    if (p->target == AK_ESC_TARGET_STM32G431) {
        const uint8_t min_group = (uint8_t)(7u - p->nvic.prio_bits);
        uint8_t preempt_bits;
        uint8_t sub_bits;

        if (p->core != AK_ESC_CORE_CORTEX_M4 || p->has_hw_idiv != 1u ||
            p->nvic.prio_bits != 4u || p->nvic.prigroup < min_group ||
            p->nvic.prigroup > 7u) {
            return 0;
        }
        preempt_bits = (uint8_t)(7u - p->nvic.prigroup);
        sub_bits = (uint8_t)(p->nvic.prigroup - min_group);
        return p->nvic.bg_prio < (1u << preempt_bits) &&
               p->nvic.sub_tick < (1u << sub_bits);
    }
    if (p->target == AK_ESC_TARGET_STM32G071) {
        return p->core == AK_ESC_CORE_CORTEX_M0PLUS && p->has_hw_idiv == 0u &&
               p->nvic.prio_bits == 2u && p->nvic.prigroup == 0u;
    }
    return 0;
}

const ak_esc_port_profile_t *ak_esc_port_profile(ak_esc_target_t target)
{
    switch (target) {
    case AK_ESC_TARGET_STM32G431:
        return &g431_profile;
    case AK_ESC_TARGET_STM32G071:
        return &g071_profile;
    default:
        return NULL;
    }
}
