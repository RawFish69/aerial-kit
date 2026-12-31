/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_TEST_MOTORS_H
#define AK_ESC_TEST_MOTORS_H

#include "rig.h"

/*
 * Illustrative motors, not measurements of particular products. Each entry
 * carries the settings it needs; everything else is the default.
 */
typedef struct {
    motor_t motor;
    uint16_t align_duty, start_duty, min_duty;
    int32_t current_limit_ma, overcurrent_ma;
    uint32_t undervoltage_mv;
    uint16_t align_ms; /* heavier rotors take longer to settle */
    uint32_t listen_erpm; /* depends on how much back-EMF the motor makes */
} setup_t;

#define MOTOR_COUNT 4u

static const setup_t setups[MOTOR_COUNT] = {
    {{"2207 1900KV 4S 5in", 14.8, 1900, 7, 0.07, 15e-6, 8e-6, 0.004, 4.0e-8},
     600, 900, 700, 40000, 70000, 12000, 120, 1500},
    {{"2212 920KV 3S 10in", 11.1, 920, 7, 0.12, 30e-6, 1.0e-4, 0.006, 2.5e-7},
     700, 1100, 700, 25000, 45000, 9000, 500, 1500},
    {{"0803 14000KV 1S", 3.8, 14000, 6, 0.35, 6e-6, 8e-8, 0.0002, 1.0e-10},
     2000, 2500, 1200, 6000, 10000, 2900, 120, 1500},
    {{"4108 380KV 6S 15in", 22.2, 380, 11, 0.10, 50e-6, 3.0e-4, 0.015, 6.0e-7},
     500, 900, 600, 30000, 55000, 18000, 120, 400},
};

static void setup_config(const setup_t *s, ak_esc_config_t *cfg)
{
    ak_esc_default_config(cfg);
    cfg->align_ms = s->align_ms;
    cfg->listen_erpm = s->listen_erpm;
    cfg->align_duty = s->align_duty;
    cfg->start_duty = s->start_duty;
    cfg->min_duty = s->min_duty;
    cfg->current_limit_ma = s->current_limit_ma;
    cfg->brake_limit_ma = s->current_limit_ma / 3;
    cfg->overcurrent_ma = s->overcurrent_ma;
    cfg->undervoltage_mv = s->undervoltage_mv;
}

#endif
