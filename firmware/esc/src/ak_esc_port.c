/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_port.h"

#include <stddef.h>

#include "ak_esc_port_g071.h"
#include "ak_esc_port_g431.h"

static const ak_esc_port_profile_t g431_profile = AK_ESC_PORT_G431_INIT;
static const ak_esc_port_profile_t g071_profile = AK_ESC_PORT_G071_INIT;

int ak_esc_port_valid(const ak_esc_port_profile_t *p)
{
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
    if (p->target == AK_ESC_TARGET_STM32G431) {
        return p->core == AK_ESC_CORE_CORTEX_M4 && p->has_hw_idiv == 1u &&
               p->nvic.prio_bits == 4u;
    }
    if (p->target == AK_ESC_TARGET_STM32G071) {
        return p->core == AK_ESC_CORE_CORTEX_M0PLUS && p->has_hw_idiv == 0u &&
               p->nvic.prio_bits == 2u;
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
