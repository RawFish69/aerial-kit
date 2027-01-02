/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_HAL_H
#define AK_ESC_HAL_H

#include <stdint.h>

/*
 * What the ESC core needs from a microcontroller and power stage.
 *
 * The core only calls outputs through this table. Inputs arrive the other way,
 * as calls into ak_esc.h with a timestamp: back-EMF samples, timer expiry,
 * captured DShot edges, measurements and hardware trips.
 */

/*
 * One half bridge. There is deliberately no value that turns on both
 * transistors of a leg: the core cannot ask for shoot-through. A port must
 * treat any value it does not recognise as AK_ESC_LEG_FLOAT.
 */
typedef enum {
    AK_ESC_LEG_FLOAT = 0, /* both transistors off */
    AK_ESC_LEG_PWM = 1,   /* high side at `duty`; complementary low side, if
                             used, only with hardware-enforced dead time */
    AK_ESC_LEG_LOW = 2    /* low side on continuously */
} ak_esc_leg_t;

typedef enum {
    AK_ESC_PWM_COMPLEMENTARY = 0,  /* active freewheeling (CC1E|CC1NE) with
                                      hardware-enforced dead time */
    AK_ESC_PWM_DIODE_FREEWHEEL = 1 /* non-synchronous (CC1E only); low-side off
                                      during PWM off-time */
} ak_esc_pwm_mode_t;

#define AK_ESC_PHASES 3u
#define AK_ESC_DUTY_ONE 10000u /* duty is in 0.01 % steps */

/* A zeroed bridge is all off. */
typedef struct {
    uint8_t leg[AK_ESC_PHASES]; /* ak_esc_leg_t for phases A, B, C */
    uint8_t pwm_mode;           /* ak_esc_pwm_mode_t for the PWM leg */
    uint16_t duty;              /* 0..AK_ESC_DUTY_ONE, for the PWM leg */
} ak_esc_bridge_t;

typedef struct {
    void *ctx;

    /* Apply all three legs together. */
    void (*set_bridge)(void *ctx, const ak_esc_bridge_t *bridge);

    /* Route the comparator (or ADC) to this phase. `rising` is the direction
     * of the crossing the core is waiting for; a port may use it for an edge
     * interrupt or ignore it. */
    void (*bemf_select)(void *ctx, unsigned phase, int rising);

    /* One shot timer: call ak_esc_on_timer() after `delay_us`. Starting it
     * again replaces the pending shot. */
    void (*timer_start)(void *ctx, uint32_t delay_us);

    /* Bidirectional DShot reply: 21 line levels, bit 0 first, at `bit_hz`,
     * then release the line. May be null if the port has no reply. */
    void (*dshot_reply)(void *ctx, uint32_t levels, uint32_t bit_hz);
} ak_esc_hal_t;

/* One set of measurements. */
typedef struct {
    uint32_t bus_mv;    /* supply voltage */
    int32_t phase_ma;   /* current in the driven phases, as from a bus shunt
                           sampled during the PWM on time: positive when the
                           motor draws it, negative when it gives it back */
    int16_t temp_c;     /* power stage temperature */
} ak_esc_sense_t;

#endif /* AK_ESC_HAL_H */
