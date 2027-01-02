/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc.h"

#include <stddef.h>

_Static_assert((int)AK_ESC_FAULT_SIGNAL_LOST == (int)AK_ESC_DIAG_FAULT_SIGNAL_LOST &&
               (int)AK_ESC_FAULT_UNDERVOLTAGE == (int)AK_ESC_DIAG_FAULT_UNDERVOLTAGE &&
               (int)AK_ESC_FAULT_OVERCURRENT == (int)AK_ESC_DIAG_FAULT_OVERCURRENT &&
               (int)AK_ESC_FAULT_OVERTEMPERATURE == (int)AK_ESC_DIAG_FAULT_OVERTEMPERATURE &&
               (int)AK_ESC_FAULT_DESYNC == (int)AK_ESC_DIAG_FAULT_DESYNC &&
               (int)AK_ESC_FAULT_START == (int)AK_ESC_DIAG_FAULT_START &&
               (int)AK_ESC_FAULT_SENSE_LOST == (int)AK_ESC_DIAG_FAULT_SENSE_LOST &&
               (int)AK_ESC_FAULT_HARDWARE == (int)AK_ESC_DIAG_FAULT_HARDWARE &&
               (int)AK_ESC_FAULT_CONFIG == (int)AK_ESC_DIAG_FAULT_CONFIG &&
               (int)AK_ESC_FAULT_BRAKING == (int)AK_ESC_DIAG_FAULT_BRAKING &&
               (int)AK_ESC_FAULT_OVERVOLTAGE == (int)AK_ESC_DIAG_FAULT_OVERVOLTAGE,
               "ak_esc_fault_t and ak_esc_diag_fault_t must stay aligned");

/*
 * Sector k drives `high` against `low` and watches `open`. With the rotor's
 * back-EMF sinusoidal, the open phase crosses the neutral in the middle of the
 * sector, falling in even sectors and rising in odd ones.
 */
typedef struct {
    uint8_t high, low, open, rising;
} step_t;

static const step_t steps[6] = {
    {0, 1, 2, 0}, {0, 2, 1, 1}, {1, 2, 0, 0},
    {1, 0, 2, 1}, {2, 0, 1, 0}, {2, 1, 0, 1},
};

#define EDGE_LIMIT 6u     /* more comparator changes than this is noise */
#define TROUBLE_LIMIT 10u
#define MISS_LIMIT 4u
#define SETTLE_MS 100u    /* at a duty, before it counts as a running point */
#define STABLE_MS 1000u   /* running this long forgives earlier restarts */
/* Each rejected frame scores one and each good one takes two off, so a link
 * fails when more than two frames in three are rejected. */
#define LINK_ERROR_LIMIT 32u
/* Frames that must pass in a row before a higher throttle is believed. */
#define LINK_TRUST 3u

/* 60 electrical degrees take 10^7 / eRPM microseconds, and vice versa. */
static uint32_t swap_erpm_period(uint32_t x)
{
    return x == 0u ? 0u : 10000000u / x;
}

/* Equivalent to period_us < 10000000u / erpm, without dividing on targets
 * lacking hardware integer divide (config_ok bounds max_erpm <= 1000000). */
static int faster_than(uint32_t period_us, uint32_t erpm)
{
#ifdef __ARM_FEATURE_IDIV
    return period_us < swap_erpm_period(erpm);
#else
    if (period_us < 4096u) {
        return (period_us + 1u) * erpm <= 10000000u;
    }
    return erpm < 2442u && period_us < swap_erpm_period(erpm);
#endif
}

/* Equivalent to period_us > 10000000u / erpm, without dividing on targets
 * lacking hardware integer divide. */
static int slower_than(uint32_t period_us, uint32_t erpm)
{
#ifdef __ARM_FEATURE_IDIV
    return period_us > swap_erpm_period(erpm);
#else
    if (period_us <= 65535u && erpm <= 65535u) {
        return period_us * erpm > 10000000u;
    }
    return period_us > swap_erpm_period(erpm);
#endif
}

/* Exact x / 5 without dividing on targets lacking hardware divide (x <= 81919). */
static uint32_t div5(uint32_t x)
{
#ifdef __ARM_FEATURE_IDIV
    return x / 5u;
#else
    return x <= 81919u ? (x * 52429u) >> 18 : x / 5u;
#endif
}

/* Exact x / 60 without dividing on targets lacking hardware divide (x < 240000). */
static uint32_t div60(uint32_t x)
{
#ifdef __ARM_FEATURE_IDIV
    return x / 60u;
#else
    return x < 240000u ? ((x >> 2) * 69906u) >> 20 : x / 60u;
#endif
}

static int reached(uint32_t now, uint32_t when)
{
    return (int32_t)(now - when) >= 0;
}

static unsigned phase_of(const ak_esc_t *esc, unsigned logical)
{
    /* Reversing is swapping two motor wires. */
    if (esc->reversed && logical != 0u) {
        return 3u - logical;
    }
    return logical;
}

static void apply_bridge(ak_esc_t *esc)
{
    esc->hal.set_bridge(esc->hal.ctx, &esc->bridge);
}

static void bridge_off(ak_esc_t *esc)
{
    for (unsigned i = 0u; i < AK_ESC_PHASES; i++) {
        esc->bridge.leg[i] = AK_ESC_LEG_FLOAT;
    }
    esc->bridge.pwm_mode = AK_ESC_PWM_DIODE_FREEWHEEL;
    esc->bridge.duty = 0u;
    esc->decel = 0u;
    apply_bridge(esc);
}

static int bridge_is_off(const ak_esc_t *esc)
{
    return esc->bridge.duty == 0u &&
           esc->bridge.leg[0] == AK_ESC_LEG_FLOAT &&
           esc->bridge.leg[1] == AK_ESC_LEG_FLOAT &&
           esc->bridge.leg[2] == AK_ESC_LEG_FLOAT;
}

static uint32_t ov_guard_mv(const ak_esc_config_t *c)
{
    return c->overvoltage_mv - c->brake_ov_margin_mv;
}

static uint8_t select_pwm_mode(const ak_esc_t *esc)
{
    if (esc->cfg.brake_mode == AK_ESC_BRAKE_COAST || esc->brake_ov_guarded ||
        (esc->cfg.brake_mode == AK_ESC_BRAKE_ACTIVE_FREEWHEEL && esc->decel)) {
        return AK_ESC_PWM_DIODE_FREEWHEEL;
    }
    return AK_ESC_PWM_COMPLEMENTARY;
}

static void enter(ak_esc_t *esc, ak_esc_state_t state)
{
    esc->state = state;
    esc->state_ms = 0u;
    if (state != AK_ESC_ALIGN && state != AK_ESC_START && state != AK_ESC_RUN) {
        esc->duty = 0u;
        bridge_off(esc);
    }
}

static void trip(ak_esc_t *esc, ak_esc_fault_t fault)
{
    if (esc->fault == AK_ESC_FAULT_CONFIG) {
        return;
    }
    ak_esc_diag_record_fault(&esc->diag, esc->now_us, (uint8_t)fault,
                             (uint8_t)esc->state);
    esc->fault = fault;
    esc->arming = 0u;
    enter(esc, AK_ESC_FAULT);
}

static void timer_in(ak_esc_t *esc, uint32_t delay_us)
{
    if (delay_us == 0u) {
        delay_us = 1u;
    }
    esc->deadline_us = esc->now_us + delay_us;
    esc->hal.timer_start(esc->hal.ctx, delay_us);
}

static uint16_t driven_duty(const ak_esc_t *esc)
{
    return esc->duty < esc->duty_ceiling ? esc->duty : esc->duty_ceiling;
}

static void drive_sector(ak_esc_t *esc)
{
    const step_t *s = &steps[esc->sector];

    esc->bridge.leg[phase_of(esc, s->high)] = AK_ESC_LEG_PWM;
    esc->bridge.leg[phase_of(esc, s->low)] = AK_ESC_LEG_LOW;
    esc->bridge.leg[phase_of(esc, s->open)] = AK_ESC_LEG_FLOAT;
    esc->bridge.pwm_mode = select_pwm_mode(esc);
    esc->bridge.duty = driven_duty(esc);
    apply_bridge(esc);
}

/* Moves to the next sector and begins listening for its crossing. */
static void commutate(ak_esc_t *esc)
{
    uint32_t period, blank, timeout;
    const uint32_t last_sector = esc->now_us - esc->commutated_us;
    uint8_t next = (uint8_t)(esc->sector + 1u);

    if (next == 6u) {
        next = 0u;
    }
    esc->sector = next;
    drive_sector(esc);
    esc->hal.bemf_select(esc->hal.ctx, phase_of(esc, steps[next].open),
                         steps[next].rising);

    if (esc->state == AK_ESC_RUN) {
        period = esc->period_us;
        blank = div5(period);
        timeout = 2u * period;
    } else {
        /* A lightly loaded rotor can run well ahead of the forced rate, so
         * blanking follows the sector just finished when that was shorter. */
        timeout = swap_erpm_period(esc->ramp_erpm);
        period = last_sector < timeout ? last_sector : timeout;
        esc->listen_us = period;
        blank = period >> 3;
    }
    if (blank < esc->cfg.blank_min_us) {
        blank = esc->cfg.blank_min_us;
    }

    esc->commutated_us = esc->now_us;
    esc->blank_until_us = esc->now_us + blank;
    esc->wait_crossing = 1u;
    esc->seen_pre = 0u;
    esc->post_count = 0u;
    esc->pre_run = 0u;
    esc->samples = 0u;
    esc->edges_seen = 0u;
    esc->last_level = 2u;
    timer_in(esc, timeout);
}

static void begin_align(ak_esc_t *esc)
{
    /* Two steps, because a rotor sitting exactly opposite the first one feels
     * no torque from it. */
    esc->sector = 5u;
    esc->duty = esc->cfg.align_duty;
    esc->duty_ceiling = esc->cfg.max_duty;
    enter(esc, AK_ESC_ALIGN);
    drive_sector(esc);
}

static void begin_start(ak_esc_t *esc)
{
    enter(esc, AK_ESC_START);
    esc->duty = esc->cfg.start_duty;
    esc->ramp_erpm = esc->cfg.start_erpm;
    esc->have_crossing = 0u;
    esc->good_crossings = 0u;
    esc->interval_count = 0u;
    esc->interval_index = 0u;
    /* Aligned on sector 0 the rotor rests where sector 2 begins. */
    esc->sector = 1u;
    commutate(esc);
}

static void lose_rotor(ak_esc_t *esc, ak_esc_fault_t why)
{
    esc->desync_events++;
    if (esc->restarts >= esc->cfg.max_restarts) {
        trip(esc, why);
        return;
    }
    esc->restarts++;
    enter(esc, AK_ESC_RETRY_WAIT);
}

static void note_interval(ak_esc_t *esc, uint32_t interval)
{
    uint8_t idx = esc->interval_index;

    esc->interval_us[idx] = interval;
    if (++idx == 6u) {
        idx = 0u;
    }
    esc->interval_index = idx;
    if (esc->interval_count < 6u) {
        esc->interval_count++;
    }
}

static int add_trouble(ak_esc_t *esc)
{
    esc->trouble = (uint8_t)(esc->trouble + 2u);
    if (esc->trouble >= TROUBLE_LIMIT) {
        lose_rotor(esc, AK_ESC_FAULT_DESYNC);
        return 1;
    }
    return 0;
}

/* Delay from a crossing to the commutation: 30 degrees, less the advance,
 * less the time it took to confirm the crossing. */
static uint32_t commutation_delay(const ak_esc_t *esc, uint32_t period)
{
    const uint32_t delay = div60(period * (30u - esc->cfg.advance_deg));
    const uint32_t late = esc->now_us - esc->post_since_us;

    return delay > late ? delay - late : 0u;
}

static void crossing_in_start(ak_esc_t *esc)
{
    const uint32_t at = esc->post_since_us;
    const uint32_t forced = swap_erpm_period(esc->ramp_erpm);
    /* Until two crossings have been timed, the last sector is the best guess
     * at how fast the rotor is going. */
    uint32_t period = esc->listen_us;

    if (esc->have_crossing) {
        const uint32_t interval = at - esc->last_crossing_us;

        if (esc->good_crossings != 0u &&
            (interval > 2u * esc->period_us || interval < esc->period_us / 2u)) {
            esc->good_crossings = 0u;
        } else {
            esc->good_crossings++;
        }
        esc->period_us = interval;
        note_interval(esc, interval);
        if (interval < forced) {
            period = interval;
            esc->ramp_erpm = swap_erpm_period(interval);
            if (esc->ramp_erpm > esc->cfg.start_end_erpm) {
                esc->ramp_erpm = esc->cfg.start_end_erpm;
            }
        }
    } else {
        esc->period_us = period;
    }
    esc->last_crossing_us = at;
    esc->have_crossing = 1u;
    esc->wait_crossing = 0u;

    if (esc->good_crossings >= esc->cfg.handover_crossings) {
        esc->brake_duty = driven_duty(esc);
        esc->brake_period_us = esc->period_us;
        esc->slowest_us = esc->period_us;
        esc->settled_ms = 0u;
        esc->brake_ms = 0u;
        esc->state = AK_ESC_RUN;
        esc->state_ms = 0u;
        esc->trouble = 0u;
        esc->misses = 0u;
        period = esc->period_us;
    }
    timer_in(esc, commutation_delay(esc, period));
}

static void crossing_in_run(ak_esc_t *esc)
{
    const uint32_t at = esc->post_since_us;

    if (esc->have_crossing) {
        const uint32_t interval = at - esc->last_crossing_us;

        if (interval < (esc->period_us >> 1) || interval > 2u * esc->period_us ||
            faster_than(interval, esc->cfg.max_erpm)) {
            if (add_trouble(esc)) {
                return;
            }
        } else {
            /* Two intervals: rising and falling crossings are not evenly
             * spaced if the comparator has an offset. */
            const uint8_t prev_idx =
                esc->interval_index == 0u ? 5u : (uint8_t)(esc->interval_index - 1u);
            const uint32_t previous = esc->interval_us[prev_idx];

            esc->period_us = (interval + previous) >> 1;
            note_interval(esc, interval);
            if (esc->trouble > 0u) {
                esc->trouble--;
            }
        }
    }
    if (slower_than(esc->period_us, esc->cfg.min_erpm)) {
        ak_esc_diag_record_stall(&esc->diag);
        lose_rotor(esc, AK_ESC_FAULT_DESYNC);
        return;
    }
    esc->misses = 0u;
    esc->last_crossing_us = at;
    esc->have_crossing = 1u;
    esc->wait_crossing = 0u;
    timer_in(esc, commutation_delay(esc, esc->period_us));
}

void ak_esc_on_bemf(ak_esc_t *esc, uint32_t now_us, int above)
{
    const ak_esc_state_t state = esc->state;
    unsigned level, prev;

    esc->now_us = now_us;
    if ((state != AK_ESC_START && state != AK_ESC_RUN) ||
        !esc->wait_crossing || !reached(now_us, esc->blank_until_us)) {
        return;
    }
    if (state == AK_ESC_START && esc->ramp_erpm < esc->cfg.listen_erpm) {
        return; /* open loop: the timer alone moves the field */
    }

    level = above ? 1u : 0u;
    prev = esc->last_level;
    if (prev <= 1u && level != prev && esc->edges_seen < 255u) {
        esc->edges_seen++;
    }
    esc->last_level = (uint8_t)level;
    if (esc->samples < UINT16_MAX) {
        esc->samples++;
    }

    /* Even sectors fall (rising = 0), odd sectors rise (rising = 1). */
    if (level != (esc->sector & 1u)) {
        /* Only a phase first seen on the near side can cross: just after
         * commutation the winding current clamps it to the far side. */
        if (state == AK_ESC_RUN) {
            esc->seen_pre = 1u;
        } else {
            /* While starting, sectors are long, so ask for a steadier reading:
             * it is what tells a turning rotor from noise on a stalled one. */
            if (esc->pre_run < 255u) {
                esc->pre_run++;
            }
            if (esc->pre_run >= 2u * esc->cfg.zc_samples) {
                esc->seen_pre = 1u;
            }
        }
        esc->post_count = 0u;
        return;
    }
    esc->pre_run = 0u;
    if (esc->post_count == 0u) {
        esc->post_since_us = now_us;
    }
    if (esc->post_count < 255u) {
        esc->post_count++;
    }
    if (esc->post_count < esc->cfg.zc_samples) {
        return;
    }

    if (!esc->seen_pre) {
        /* While starting, a phase that stays on the far side means the rotor
         * is ahead of the field: move the field on. */
        if (state == AK_ESC_START && esc->edges_seen <= 2u &&
            esc->post_count >= 2u * esc->cfg.zc_samples &&
            reached(now_us, esc->blank_until_us + (esc->listen_us >> 3))) {
            esc->good_crossings = 0u;
            esc->have_crossing = 0u;
            esc->wait_crossing = 0u;
            timer_in(esc, 1u);
        }
        return;
    }

    if (esc->edges_seen > EDGE_LIMIT &&
        4u * (uint32_t)esc->edges_seen > esc->samples) {
        esc->good_crossings = 0u;
        esc->have_crossing = 0u;
        return; /* let the timeout deal with it */
    }

    if (state == AK_ESC_START) {
        crossing_in_start(esc);
    } else {
        crossing_in_run(esc);
    }
}

void ak_esc_on_timer(ak_esc_t *esc, uint32_t now_us)
{
    esc->now_us = now_us;
    if ((esc->state != AK_ESC_START && esc->state != AK_ESC_RUN) ||
        !reached(now_us + 1u, esc->deadline_us)) {
        return; /* stale shot */
    }

    if (esc->wait_crossing) {
        /* No crossing in time. */
        esc->have_crossing = 0u;
        esc->good_crossings = 0u;
        if (esc->state == AK_ESC_RUN) {
            esc->misses++;
            if (esc->misses >= MISS_LIMIT) {
                lose_rotor(esc, AK_ESC_FAULT_DESYNC);
                return;
            }
            if (add_trouble(esc)) {
                return;
            }
        }
    }
    commutate(esc);
}

static uint16_t throttle_duty(const ak_esc_t *esc)
{
    const uint32_t span = (uint32_t)(esc->cfg.max_duty - esc->cfg.min_duty);
    const uint32_t num = span * (esc->throttle - AK_ESC_DSHOT_THROTTLE_MIN);
#ifdef __ARM_FEATURE_IDIV
    const uint32_t q = num / (AK_ESC_DSHOT_THROTTLE_MAX - AK_ESC_DSHOT_THROTTLE_MIN);
#else
    /* Exact num / 1999 without dividing (num <= 19990000). */
    uint32_t q = ((num >> 7) * 16786u) >> 18;

    if (q * 1999u > num) {
        q--;
    } else if ((q + 1u) * 1999u <= num) {
        q++;
    }
#endif
    return (uint16_t)(esc->cfg.min_duty + q);
}

static int32_t magnitude(int32_t x)
{
    if (x == INT32_MIN) {
        return INT32_MAX;
    }
    return x < 0 ? -x : x;
}

static void reply(ak_esc_t *esc, unsigned rate)
{
    uint32_t revolution = 0u;
    uint16_t value;
    const uint32_t n = ++esc->reply_count;
    ak_esc_edt_frame_in_t in;

    if (esc->hal.dshot_reply == NULL) {
        return;
    }
    if (esc->state == AK_ESC_RUN && esc->interval_count == 6u) {
        for (unsigned i = 0u; i < 6u; i++) {
            revolution += esc->interval_us[i];
        }
    }
    in = (ak_esc_edt_frame_in_t){
        .revolution_us = revolution,
        .bus_mv = esc->sense.bus_mv,
        .phase_ma_abs = (uint32_t)magnitude(esc->sense.phase_ma),
        .temp_c = esc->sense.temp_c,
        .edt = esc->edt,
        .have_sense = esc->have_sense,
        .running = esc->state == AK_ESC_RUN ? 1u : 0u,
        .status_events = ak_esc_status_events(esc),
    };
    value = ak_esc_diag_edt_value(&in, n);
    /* The reply runs at five quarters of the command bit rate. */
    esc->hal.dshot_reply(esc->hal.ctx, ak_esc_dshot_reply_levels(value),
                         rate * 1250u);
}

/* Commands change settings only with the motor stopped, the telemetry bit set
 * and six identical frames in a row. 7/8 and 20/21 are spin direction, 13/14
 * extended telemetry. */
static void command_frame(ak_esc_t *esc, const ak_esc_frame_t *frame)
{
    if (!frame->telemetry ||
        (esc->state != AK_ESC_DISARMED && esc->state != AK_ESC_IDLE)) {
        esc->command_count = 0u;
        return;
    }
    if (frame->value != esc->command) {
        esc->command = (uint8_t)frame->value;
        esc->command_count = 0u;
    }
    if (esc->command_count < 6u && ++esc->command_count == 6u) {
        switch (esc->command) {
        case 7u:
        case 20u:
            esc->reversed = 0u;
            break;
        case 8u:
        case 21u:
            esc->reversed = 1u;
            break;
        case 13u:
            esc->edt = 1u;
            break;
        case 14u:
            esc->edt = 0u;
            break;
        default:
            break;
        }
    }
}

static int sense_fresh(const ak_esc_t *esc)
{
    const uint32_t age = esc->now_us - esc->last_sense_us;
    const uint32_t behind = esc->last_sense_us - esc->now_us;

    /* Allow buffered mailbox frames whose capture timestamp trails the latest
     * sense sample slightly, while still rejecting stale measurements. */
    return esc->have_sense &&
           (age <= 1000u * (uint32_t)esc->cfg.sense_timeout_ms ||
            behind <= 100000u);
}

static int conditions_allow_arming(ak_esc_t *esc)
{
    const ak_esc_diag_limits_t lim = {
        .undervoltage_mv = esc->cfg.undervoltage_mv,
        .overvoltage_mv = esc->cfg.overvoltage_mv,
        .current_limit_ma = esc->cfg.current_limit_ma,
        .overtemp_clear_c = esc->cfg.overtemp_clear_c,
    };

    return ak_esc_diag_eval_prearm(&esc->diag, &lim, &esc->sense,
                                   sense_fresh(esc), esc->link_bad,
                                   esc->fault == AK_ESC_FAULT_CONFIG) ==
           AK_ESC_DIAG_LOCK_NONE;
}

static void throttle_frame(ak_esc_t *esc, uint16_t throttle)
{
    esc->throttle = throttle;

    if (esc->state == AK_ESC_DISARMED || esc->state == AK_ESC_FAULT) {
        if (throttle != 0u || esc->fault == AK_ESC_FAULT_CONFIG ||
            !conditions_allow_arming(esc)) {
            esc->arming = 0u;
            return;
        }
        if (!esc->arming) {
            esc->arming = 1u;
            esc->arm_since_us = esc->now_us;
            esc->arm_frames = 0u;
        }
        esc->arm_frames++;
        if (esc->arm_frames >= 10u && reached(esc->now_us, esc->arm_since_us) &&
            esc->now_us - esc->arm_since_us >= 1000u * (uint32_t)esc->cfg.arm_ms) {
            esc->arming = 0u;
            esc->fault = AK_ESC_FAULT_NONE;
            esc->restarts = 0u;
            enter(esc, AK_ESC_IDLE);
        }
        return;
    }

    if (throttle == 0u) {
        esc->restarts = 0u;
        if (esc->state != AK_ESC_IDLE) {
            enter(esc, AK_ESC_IDLE);
        }
    } else if (esc->state == AK_ESC_IDLE) {
        if (sense_fresh(esc) && esc->sense.bus_mv > esc->cfg.overvoltage_mv) {
            return;
        }
        begin_align(esc);
    }
}

/*
 * A four bit checksum passes one random frame in sixteen, so a line carrying
 * noise would otherwise keep the signal timeout alive and set the throttle.
 */
static void score_link(ak_esc_t *esc, int good)
{
    ak_esc_diag_record_dshot(&esc->diag, good);
    if (!good) {
        esc->good_frames = 0u;
        if (esc->link_errors < LINK_ERROR_LIMIT) {
            esc->link_errors++;
        }
        if (esc->link_errors >= LINK_ERROR_LIMIT) {
            esc->link_bad = 1u;
        }
        return;
    }
    if (esc->good_frames < LINK_TRUST) {
        esc->good_frames++;
    }
    esc->link_errors =
        esc->link_errors > 2u ? (uint8_t)(esc->link_errors - 2u) : 0u;
    if (esc->link_errors <= LINK_ERROR_LIMIT / 2u) {
        esc->link_bad = 0u;
    }
}

void ak_esc_apply_frame(ak_esc_t *esc, uint32_t frame_us,
                        const ak_esc_frame_t *frame, int valid)
{
    esc->now_us = frame_us;
    if (!valid || frame == NULL) {
        esc->bad_frames++;
        score_link(esc, 0);
        return;
    }
    score_link(esc, 1);
    /* A gap in the link starts the arming time over. */
    if (frame_us - esc->last_frame_us >
        1000u * (uint32_t)esc->cfg.signal_timeout_ms) {
        esc->arming = 0u;
    }
    /* On a bad link the throttle holds, and the signal timeout runs. */
    if (!esc->link_bad) {
        esc->last_frame_us = frame_us;
    }

    if (esc->link_bad) {
        esc->command_count = 0u;
    } else if (frame->value >= 1u &&
               frame->value < AK_ESC_DSHOT_THROTTLE_MIN) {
        command_frame(esc, frame);
        throttle_frame(esc, 0u); /* a command also means no throttle */
    } else {
        esc->command_count = 0u;
        if (frame->value <= esc->throttle || esc->good_frames >= LINK_TRUST) {
            throttle_frame(esc, frame->value);
        }
    }
}

void ak_esc_on_edges(ak_esc_t *esc, uint32_t now_us, const uint32_t *edges,
                     uint32_t timer_hz)
{
    uint16_t word;
    ak_esc_frame_t frame;
    const unsigned rate = ak_esc_dshot_decode_edges(edges, timer_hz, &word);
    int rate_ok = rate != 0u;

    switch (esc->cfg.dshot_mode) {
    case AK_ESC_DSHOT_MODE_UNI_150:
        rate_ok = (rate == 150u);
        break;
    case AK_ESC_DSHOT_MODE_UNI_300:
    case AK_ESC_DSHOT_MODE_BIDIR_300:
        rate_ok = (rate == 300u);
        break;
    case AK_ESC_DSHOT_MODE_UNI_600:
    case AK_ESC_DSHOT_MODE_BIDIR_600:
        rate_ok = (rate == 600u);
        break;
    default:
        break;
    }
    const int valid = rate_ok &&
                      ak_esc_dshot_parse(word, esc->cfg.bidirectional, &frame);

    ak_esc_apply_frame(esc, now_us, &frame, valid);
    if (valid && esc->cfg.bidirectional) {
        reply(esc, rate);
    }
}

static int driving(const ak_esc_t *esc)
{
    return esc->state == AK_ESC_ALIGN || esc->state == AK_ESC_START ||
           esc->state == AK_ESC_RUN;
}

void ak_esc_on_sense(ak_esc_t *esc, uint32_t now_us,
                     const ak_esc_sense_t *sense)
{
    const uint32_t guard_mv = ov_guard_mv(&esc->cfg);
    uint8_t guard_changed = 0u;

    esc->now_us = now_us;
    esc->sense = *sense;
    esc->have_sense = 1u;
    esc->last_sense_us = now_us;

    if (sense->bus_mv >= guard_mv ||
        (sense->phase_ma < 0 && esc->cfg.brake_mode != AK_ESC_BRAKE_COAST &&
         sense->phase_ma < -esc->cfg.brake_limit_ma)) {
        if (!esc->brake_ov_guarded) {
            esc->brake_ov_guarded = 1u;
            guard_changed = 1u;
        }
    } else if (esc->brake_ov_guarded) {
        const uint32_t hyst = esc->cfg.brake_ov_margin_mv >> 1;
        const uint32_t release_mv = guard_mv > hyst ? guard_mv - hyst : 0u;
        const int32_t release_ma = esc->cfg.brake_limit_ma >> 1;

        if (sense->bus_mv <= release_mv && sense->phase_ma >= -release_ma) {
            esc->brake_ov_guarded = 0u;
            guard_changed = 1u;
        }
    }

    if (magnitude(sense->phase_ma) >= esc->cfg.overcurrent_ma) {
        /* Two samples, so that one switching spike is not a fault. */
        if (esc->oc_samples < 2u) {
            esc->oc_samples++;
        }
        if (esc->oc_samples >= 2u && esc->state != AK_ESC_FAULT) {
            trip(esc, AK_ESC_FAULT_OVERCURRENT);
        }
    } else {
        esc->oc_samples = 0u;
    }

    /* The current loop acts on every sample: a winding reaches the trip level
     * far sooner than the next tick. */
    if (driving(esc)) {
        uint8_t bridge_dirty = 0u;

        if (guard_changed) {
            esc->bridge.pwm_mode = select_pwm_mode(esc);
            bridge_dirty = 1u;
        }
        if (sense->phase_ma > esc->cfg.current_limit_ma) {
            const uint16_t duty = driven_duty(esc);
            const uint16_t cut = (uint16_t)(duty / 8u + 1u);

            esc->duty_ceiling = duty > cut ? (uint16_t)(duty - cut) : 0u;
            esc->bridge.duty = esc->duty_ceiling;
            bridge_dirty = 1u;
        }
        if (bridge_dirty) {
            apply_bridge(esc);
        }
    }
}

void ak_esc_on_hw_fault(ak_esc_t *esc)
{
    trip(esc, AK_ESC_FAULT_HARDWARE);
}

static void protections(ak_esc_t *esc)
{
    const ak_esc_config_t *c = &esc->cfg;
    const int live = esc->state != AK_ESC_DISARMED && esc->state != AK_ESC_FAULT;

    if (!live) {
        esc->uv_ms = 0u;
        (void)conditions_allow_arming(esc);
        return;
    }
    if (esc->now_us - esc->last_frame_us >
        1000u * (uint32_t)c->signal_timeout_ms) {
        ak_esc_diag_record_fault(&esc->diag, esc->now_us,
                                 AK_ESC_DIAG_FAULT_SIGNAL_LOST,
                                 (uint8_t)esc->state);
        esc->fault = AK_ESC_FAULT_SIGNAL_LOST;
        esc->throttle = 0u;
        esc->arming = 0u;
        enter(esc, AK_ESC_DISARMED);
        return;
    }
    if (esc->now_us - esc->last_sense_us >
        1000u * (uint32_t)c->sense_timeout_ms) {
        trip(esc, AK_ESC_FAULT_SENSE_LOST);
        return;
    }
    if (esc->sense.temp_c >= c->overtemp_c) {
        trip(esc, AK_ESC_FAULT_OVERTEMPERATURE);
        return;
    }
    if (esc->sense.bus_mv < c->undervoltage_mv) {
        if (++esc->uv_ms >= c->undervoltage_ms) {
            trip(esc, AK_ESC_FAULT_UNDERVOLTAGE);
        }
    } else {
        esc->uv_ms = 0u;
    }
}

/* The supply is taking back more than it should. */
static int braking_too_hard(const ak_esc_t *esc)
{
    return esc->sense.phase_ma < -esc->cfg.brake_limit_ma ||
           esc->sense.bus_mv > esc->cfg.overvoltage_mv;
}

/* Lets the ceiling recover once the current is back inside its limit. */
static void recover_ceiling(ak_esc_t *esc)
{
    if (esc->sense.phase_ma <= esc->cfg.current_limit_ma &&
        !braking_too_hard(esc) && esc->duty_ceiling < esc->cfg.max_duty) {
        const uint32_t up = (uint32_t)esc->duty_ceiling + esc->cfg.duty_up_per_ms;

        esc->duty_ceiling =
            up < esc->cfg.max_duty ? (uint16_t)up : esc->cfg.max_duty;
    }
}

static void mark_running_point(ak_esc_t *esc)
{
    esc->brake_duty = driven_duty(esc);
    esc->brake_period_us = esc->period_us;
    esc->slowest_us = esc->period_us;
}

/*
 * The most duty that braking relief may ask for: what the motor was running at
 * before it began to slow, scaled down with the speed it has lost since.
 */
static uint16_t relief_limit(const ak_esc_t *esc)
{
    if (esc->period_us <= esc->brake_period_us) {
        return esc->brake_duty;
    }
    return (uint16_t)((uint32_t)esc->brake_duty * esc->brake_period_us /
                      esc->period_us);
}

static void slew_duty(ak_esc_t *esc)
{
    const uint16_t target = throttle_duty(esc);
    const uint32_t up = (uint32_t)esc->duty + esc->cfg.duty_up_per_ms;
    const int braking = braking_too_hard(esc) || esc->brake_ov_guarded;
    const int slowing = esc->period_us >= esc->slowest_us;

    esc->decel = esc->duty > target ? 1u : 0u;
    if (slowing) {
        esc->slowest_us = esc->period_us;
    }

    if (esc->duty < target) {
        esc->duty = up < target ? (uint16_t)up : target;
    } else if (braking) {
        /* Stop lowering the duty. Give some back only while the motor is
         * still losing speed, so that relief can never speed it up, and never
         * past the limit, whatever the sensors claim. */
        const uint16_t limit = relief_limit(esc);
        const uint32_t more = (uint32_t)esc->duty + esc->cfg.duty_down_per_ms;

        if (slowing && esc->duty < limit) {
            esc->duty = more < limit ? (uint16_t)more : limit;
        }
    } else if (esc->duty > target) {
        esc->duty = esc->duty - target > esc->cfg.duty_down_per_ms
                        ? (uint16_t)(esc->duty - esc->cfg.duty_down_per_ms)
                        : target;
    }

    /* A new running point: while speeding up, or once the motor has had time
     * to come down to a lower duty without braking. */
    if (braking || esc->duty > target) {
        esc->settled_ms = 0u;
    } else if (esc->duty < target) {
        mark_running_point(esc);
    } else if (esc->settled_ms < SETTLE_MS) {
        esc->settled_ms++;
    } else {
        mark_running_point(esc);
    }
}

/* Braking that outlasts the relief means the relief is not what is needed:
 * a failed sensor, or something turning the motor. Returns 1 if it tripped. */
static int brake_watch(ak_esc_t *esc)
{
    if (!braking_too_hard(esc)) {
        esc->brake_ms = 0u;
        return 0;
    }
    if (++esc->brake_ms < esc->cfg.brake_fault_ms) {
        return 0;
    }
    trip(esc, esc->sense.bus_mv > esc->cfg.overvoltage_mv
                  ? AK_ESC_FAULT_OVERVOLTAGE
                  : AK_ESC_FAULT_BRAKING);
    return 1;
}

void ak_esc_tick(ak_esc_t *esc, uint32_t now_us)
{
    const ak_esc_config_t *c = &esc->cfg;

    esc->now_us = now_us;
    protections(esc);
    if (esc->state_ms < UINT32_MAX) {
        esc->state_ms++;
    }

    switch (esc->state) {
    case AK_ESC_ALIGN:
        recover_ceiling(esc);
        if (esc->state_ms == c->align_ms / 2u) {
            esc->sector = 0u;
        }
        if (esc->state_ms >= c->align_ms) {
            begin_start(esc);
            return;
        }
        drive_sector(esc);
        break;
    case AK_ESC_START:
        recover_ceiling(esc);
        if (esc->state_ms >= c->start_timeout_ms) {
            lose_rotor(esc, AK_ESC_FAULT_START);
            return;
        }
        esc->ramp_erpm += c->start_accel_erpm_per_ms;
        if (esc->ramp_erpm > c->start_end_erpm) {
            esc->ramp_erpm = c->start_end_erpm;
        }
        drive_sector(esc);
        break;
    case AK_ESC_RUN:
        if (brake_watch(esc)) {
            return;
        }
        recover_ceiling(esc);
        slew_duty(esc);
        if (esc->state_ms >= STABLE_MS) {
            esc->restarts = 0u;
        }
        drive_sector(esc);
        break;
    case AK_ESC_RETRY_WAIT:
        if (esc->state_ms >= c->restart_delay_ms) {
            begin_align(esc);
        }
        break;
    default:
        bridge_off(esc); /* keep saying so */
        break;
    }
}

uint32_t ak_esc_erpm(const ak_esc_t *esc)
{
    return esc->state == AK_ESC_RUN ? swap_erpm_period(esc->period_us) : 0u;
}

uint8_t ak_esc_status_events(const ak_esc_t *esc)
{
    if (esc == NULL) {
        return AK_ESC_DIAG_LOCK_CONFIG;
    }
    if (esc->state == AK_ESC_DISARMED || esc->state == AK_ESC_FAULT) {
        return esc->diag.lock_flags;
    }
    return (uint8_t)((esc->link_bad ? AK_ESC_DIAG_LOCK_LINK_BAD : 0u) |
                     (esc->brake_ov_guarded ? AK_ESC_DIAG_LOCK_OVERVOLTAGE
                                            : 0u));
}

void ak_esc_default_config(ak_esc_config_t *cfg)
{
    *cfg = (ak_esc_config_t){
        .bidirectional = 0,
        .pole_pairs = 7,
        .default_reversed = AK_ESC_DIR_NORMAL,
        .dshot_mode = AK_ESC_DSHOT_MODE_UNI_AUTO,
        .edt_default = 0,
        .brake_mode = AK_ESC_BRAKE_DAMPED_LIGHT,
        .arm_ms = 300,
        .signal_timeout_ms = 100,
        .align_ms = 120,
        .align_duty = 600,
        .start_duty = 900,
        .start_erpm = 400,
        .start_accel_erpm_per_ms = 8,
        .start_end_erpm = 6000,
        .listen_erpm = 1500,
        .start_timeout_ms = 1200,
        .handover_crossings = 12,
        .advance_deg = 15,
        .zc_samples = 3,
        .blank_min_us = 6,
        .min_erpm = 1200,
        .max_erpm = 500000,
        .min_duty = 700,
        .max_duty = AK_ESC_DUTY_ONE,
        .duty_up_per_ms = 50,
        .duty_down_per_ms = 25,
        .restart_delay_ms = 300,
        .max_restarts = 3,
        .undervoltage_mv = 12000,
        .undervoltage_ms = 50,
        .current_limit_ma = 40000,
        .brake_limit_ma = 15000,
        .overvoltage_mv = 29000,
        .brake_ov_margin_mv = 1000,
        .brake_fault_ms = 200,
        .overcurrent_ma = 70000,
        .overtemp_c = 110,
        .overtemp_clear_c = 90,
        .sense_timeout_ms = 20,
    };
}

static int config_ok(const ak_esc_config_t *c)
{
    return c->pole_pairs >= 1u && c->pole_pairs <= 32u &&
           c->default_reversed <= AK_ESC_DIR_REVERSED &&
           c->dshot_mode <= AK_ESC_DSHOT_MODE_BIDIR_AUTO &&
           c->edt_default <= 1u &&
           c->brake_mode <= AK_ESC_BRAKE_DAMPED_LIGHT &&
           c->arm_ms > 0u && c->signal_timeout_ms > 0u && c->align_ms >= 2u &&
           c->align_duty <= AK_ESC_DUTY_ONE / 4u &&
           c->start_duty <= AK_ESC_DUTY_ONE / 2u && c->start_erpm >= 100u &&
           c->start_end_erpm >= c->start_erpm && c->start_timeout_ms > 0u &&
           c->listen_erpm <= c->start_end_erpm &&
           c->handover_crossings >= 6u && c->advance_deg <= 25u &&
           c->zc_samples >= 1u && c->min_erpm >= 100u &&
           c->max_erpm > c->start_end_erpm && c->min_erpm < c->max_erpm &&
           c->max_erpm <= 1000000u &&
           c->min_duty <= c->max_duty && c->max_duty <= AK_ESC_DUTY_ONE &&
           c->duty_up_per_ms > 0u && c->duty_down_per_ms > 0u &&
           c->current_limit_ma > 0 && c->brake_limit_ma > 0 &&
           c->overvoltage_mv > c->undervoltage_mv &&
           c->brake_ov_margin_mv < (c->overvoltage_mv - c->undervoltage_mv) &&
           c->brake_fault_ms > 0u &&
           c->overcurrent_ma > c->current_limit_ma &&
           c->overcurrent_ma > c->brake_limit_ma &&
           c->overtemp_clear_c < c->overtemp_c && c->sense_timeout_ms > 0u;
}

int ak_esc_init(ak_esc_t *esc, const ak_esc_config_t *cfg,
                const ak_esc_hal_t *hal)
{
    if (hal == NULL || hal->set_bridge == NULL) {
        *esc = (ak_esc_t){.state = AK_ESC_FAULT, .fault = AK_ESC_FAULT_CONFIG};
        ak_esc_diag_record_fault(&esc->diag, 0u, AK_ESC_DIAG_FAULT_CONFIG,
                                 AK_ESC_FAULT);
        return -1;
    }
    *esc = (ak_esc_t){.hal = *hal};
    bridge_off(esc);

    if (cfg == NULL || !config_ok(cfg) || hal->bemf_select == NULL ||
        hal->timer_start == NULL) {
        esc->state = AK_ESC_FAULT;
        esc->fault = AK_ESC_FAULT_CONFIG;
        ak_esc_diag_record_fault(&esc->diag, 0u, AK_ESC_DIAG_FAULT_CONFIG,
                                 AK_ESC_FAULT);
        return -1;
    }
    esc->cfg = *cfg;
    esc->reversed = cfg->default_reversed;
    esc->edt = cfg->edt_default;
    esc->duty_ceiling = cfg->max_duty;
    esc->diag.lock_flags = AK_ESC_DIAG_LOCK_NO_SENSE;
    return 0;
}

int ak_esc_apply_config(ak_esc_t *esc, const ak_esc_config_t *cfg)
{
    if (esc == NULL || cfg == NULL || esc->hal.set_bridge == NULL) {
        return -1;
    }
    if (esc->state != AK_ESC_DISARMED || esc->throttle != 0u ||
        !bridge_is_off(esc) || !config_ok(cfg)) {
        return -1;
    }
    esc->cfg = *cfg;
    esc->reversed = cfg->default_reversed;
    esc->edt = cfg->edt_default;
    esc->arming = 0u;
    esc->arm_frames = 0u;
    esc->brake_ov_guarded = 0u;
    esc->decel = 0u;
    esc->duty_ceiling = cfg->max_duty;
    bridge_off(esc);
    (void)conditions_allow_arming(esc);
    return 0;
}
