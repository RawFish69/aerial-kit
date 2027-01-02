/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_TEST_RIG_H
#define AK_ESC_TEST_RIG_H

#include <stdint.h>

#include "ak_esc.h"

/*
 * A host motor, inverter and flight controller around the real ESC core.
 *
 * The inverter is an average-voltage model: a PWM leg sits at duty * supply, so
 * there is no switching ripple and the comparator is read as if always inside a
 * valid window. A floating leg that still carries current is clamped to a rail
 * by the body diode. Back-EMF is sinusoidal.
 */

typedef struct {
    const char *name;
    double supply_v;
    double kv;          /* rpm per volt, line to line */
    unsigned pole_pairs;
    double r_ohm;       /* per phase */
    double l_h;         /* per phase */
    double inertia;     /* kg m^2, rotor and load */
    double friction_nm; /* constant drag */
    double prop_nm;     /* load torque = prop_nm * w^2 */
} motor_t;

typedef struct rig rig_t;

struct rig {
    ak_esc_t esc;
    motor_t m;

    /* plant */
    double theta;  /* electrical angle, rad */
    double w;      /* mechanical rad/s */
    double i[3];
    int locked;
    int open_phase;  /* 0: all intact; 1..3: phase A/B/C open-circuit */
    double supply_v;
    double extra_nm; /* added load torque */
    double noise_v;  /* comparator noise amplitude */
    uint32_t rng;

    /* HAL state */
    ak_esc_bridge_t bridge;
    unsigned sense_phase;
    int timer_armed;
    uint32_t timer_at;

    /* link and measurements */
    uint32_t now;
    int link_on;
    uint16_t throttle;
    int telemetry_bit;
    int sense_on;
    int16_t temp_c;
    int32_t force_ma;    /* reported instead of the true current, */
    uint32_t force_mv;   /* and of the supply voltage, unless not forced */
    unsigned bemf_every; /* comparator sample period, us */

    /* what came back over DShot, decoded by the flight controller's code */
    unsigned replies, reply_errors;
    uint32_t reply_erpm;
    uint32_t reply_celsius, reply_millivolts, reply_milliamps;

    /* bookkeeping */
    unsigned starts;      /* entries into ALIGN */
    unsigned bridge_bad;  /* HAL contract violations */
    double peak_a;
    double angle_err_sum; /* commutation error, electrical degrees */
    double angle_err_abs;
    unsigned angle_count;
    int last_state;
    unsigned peak_duty; /* most duty the bridge was given while driven */

    /* fault injection, each optional */
    int (*bemf_hook)(rig_t *r, int above);   /* <0: the sample is lost */
    int (*sense_hook)(rig_t *r, ak_esc_sense_t *s);      /* 0: lost */
    int (*frame_hook)(rig_t *r, uint32_t *edges);        /* 0: lost */
};

#define RIG_TRUE_MA INT32_MIN /* force_ma: report the real current */

void rig_init(rig_t *r, const motor_t *m, const ak_esc_config_t *cfg);
/* Initialize only the 3-phase motor/inverter plant state (no internal HAL). */
void rig_init_plant(rig_t *r, const motor_t *m);
/* Step the 3-phase plant 1 us using an externally decoded bridge and phase. */
double rig_step_plant(rig_t *r, const ak_esc_bridge_t *bridge,
                      unsigned sense_phase);
void rig_run_ms(rig_t *r, unsigned ms);
/* Zero throttle long enough to arm. */
void rig_arm(rig_t *r);
/* A throttle command, 0..100 percent; 0 is stop. */
void rig_throttle(rig_t *r, unsigned percent);
void rig_command(rig_t *r, uint16_t command, unsigned ms);
int rig_bridge_off(const rig_t *r);
double rig_true_erpm(const rig_t *r);
void rig_clear_angle_stats(rig_t *r);

/* A DShot word as the capture timer would see it; `edges` holds 32. */
void rig_frame_edges(uint16_t word, unsigned khz, uint32_t start,
                     uint32_t *edges);
#define RIG_CAPTURE_HZ 40000000u

/* Reply levels through the flight controller's slicer and GCR decoder.
 * Returns 1 and the 12-bit value on success. */
int rig_decode_reply(uint32_t levels, uint16_t *value);

#endif
