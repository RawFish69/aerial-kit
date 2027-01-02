/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "rig.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "ak_dshot_capture.h"
#include "ak_dshot_edt.h"
#include "ak_dshot_gcr.h"
#include "ak_dshot_timing.h"
#include "ak_output.h"

#define PI 3.14159265358979323846
#define DT 1e-6
#define HALF_ROOT3 0.86602540378443864676

static const double phase_offset[3] = {0.0, 2.0 * PI / 3.0, 4.0 * PI / 3.0};

void rig_frame_edges(uint16_t word, unsigned khz, uint32_t start,
                     uint32_t *edges)
{
    ak_dshot_edge_t items[AK_DSHOT_EDGES];
    uint32_t t = start;

    ak_dshot_edges(word, ak_dshot_ticks_per_bit(khz, 25u), items);
    for (unsigned i = 0u; i < AK_ESC_DSHOT_EDGES; i++) {
        edges[i] = t;
        t += items[i].ticks;
    }
}

int rig_decode_reply(uint32_t levels, uint16_t *value)
{
    ak_dshot_run_t runs[AK_ESC_REPLY_BITS + 1u];
    uint8_t bits[AK_DSHOT_GCR_BITS];
    ak_dshot_gcr_frame_t frame;
    unsigned count = 0u;

    for (unsigned i = 0u; i < AK_ESC_REPLY_BITS; i++) {
        const uint8_t level = (uint8_t)((levels >> i) & 1u);

        if (count > 0u && runs[count - 1u].level == level) {
            runs[count - 1u].samples += AK_DSHOT_CAPTURE_OVERSAMPLE;
        } else {
            runs[count].level = level;
            runs[count].samples = AK_DSHOT_CAPTURE_OVERSAMPLE;
            count++;
        }
    }
    /* A final high run merges into the idle line and is never measured. */
    if (count > 0u && runs[count - 1u].level != 0u) {
        count--;
    }
    if (ak_dshot_capture_slice(runs, count, bits) != AK_DSHOT_CAPTURE_OK ||
        ak_dshot_gcr_decode(bits, value) != AK_DSHOT_GCR_OK) {
        return 0;
    }
    ak_dshot_gcr_read(bits, &frame);
    *value = (uint16_t)(frame.word >> 4);
    return 1;
}

static void hal_set_bridge(void *ctx, const ak_esc_bridge_t *bridge)
{
    rig_t *r = ctx;
    const ak_esc_state_t s = r->esc.state;
    int driven = 0;

    for (unsigned k = 0u; k < 3u; k++) {
        if (bridge->leg[k] > AK_ESC_LEG_LOW) {
            r->bridge_bad++;
        }
        driven |= bridge->leg[k] != AK_ESC_LEG_FLOAT;
    }
    if (bridge->pwm_mode > AK_ESC_PWM_DIODE_FREEWHEEL ||
        bridge->duty > AK_ESC_DUTY_ONE) {
        r->bridge_bad++;
    }
    /* Nothing may be driven outside the three driving states. */
    if (driven && s != AK_ESC_ALIGN && s != AK_ESC_START && s != AK_ESC_RUN) {
        r->bridge_bad++;
    }
    r->bridge = *bridge;
    if (driven && bridge->duty > r->peak_duty) {
        r->peak_duty = bridge->duty;
    }
}

static void hal_bemf_select(void *ctx, unsigned phase, int rising)
{
    rig_t *r = ctx;
    /* The ideal moment to commutate into this sector is where the rotor is 30
     * degrees short of the sector's centre, advance aside. */
    const double e_angle = r->theta - phase_offset[phase];
    const double direction = r->w < 0.0 ? -1.0 : 1.0;
    double at = fmod(e_angle, 2.0 * PI);
    const double centre = ((rising != 0) == (direction > 0.0)) ? 0.0 : PI;
    double error;

    r->sense_phase = phase;
    if (r->esc.state != AK_ESC_RUN) {
        return;
    }
    error = (at - centre) * direction + PI / 6.0;
    while (error > PI) {
        error -= 2.0 * PI;
    }
    while (error < -PI) {
        error += 2.0 * PI;
    }
    error = error * 180.0 / PI + r->esc.cfg.advance_deg;
    r->angle_err_sum += error;
    r->angle_err_abs += fabs(error);
    r->angle_count++;
}

static void hal_timer_start(void *ctx, uint32_t delay_us)
{
    rig_t *r = ctx;

    r->timer_armed = 1;
    r->timer_at = r->now + delay_us;
}

static void hal_dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    rig_t *r = ctx;
    uint16_t value;
    ak_dshot_edt_value_t out;

    (void)bit_hz;
    r->replies++;
    if (!rig_decode_reply(levels, &value)) {
        r->reply_errors++;
        return;
    }
    switch (ak_dshot_edt_decode(value, r->esc.edt, &out)) {
    case AK_DSHOT_EDT_OK:
        if (out.type == AK_DSHOT_EDT_ERPM) {
            r->reply_erpm = out.erpm;
        } else if (out.type == AK_DSHOT_EDT_TEMPERATURE) {
            r->reply_celsius = out.celsius;
        } else if (out.type == AK_DSHOT_EDT_VOLTAGE) {
            r->reply_millivolts = out.millivolts;
        } else {
            r->reply_milliamps = out.milliamps;
        }
        break;
    case AK_DSHOT_EDT_STOPPED:
        r->reply_erpm = 0u;
        break;
    case AK_DSHOT_EDT_NO_UNIT:
        break;
    default:
        r->reply_errors++;
        break;
    }
}

void rig_init_plant(rig_t *r, const motor_t *m)
{
    memset(r, 0, sizeof(*r));
    r->m = *m;
    r->supply_v = m->supply_v;
    r->theta = 1.0;
    r->rng = 0x2545F491u;
    r->temp_c = 25;
    r->force_ma = RIG_TRUE_MA;
    r->sense_on = 1;
    r->bemf_every = 2u;
    r->now = 0xFFF00000u; /* so the 32-bit clock wraps during the run */
}

void rig_init(rig_t *r, const motor_t *m, const ak_esc_config_t *cfg)
{
    const ak_esc_hal_t hal = {r, hal_set_bridge, hal_bemf_select,
                              hal_timer_start, hal_dshot_reply};

    rig_init_plant(r, m);
    (void)ak_esc_init(&r->esc, cfg, &hal);
}

static double noise(rig_t *r)
{
    r->rng ^= r->rng << 13;
    r->rng ^= r->rng >> 17;
    r->rng ^= r->rng << 5;
    return r->noise_v * ((double)r->rng / 2147483648.0 - 1.0);
}

/*
 * The motor model is where a sanitizer run spends its time: fixed-size floating
 * point arithmetic, a million times a simulated second, none of it code that
 * ships. It alone is left uninstrumented; the core and the rest of the tests
 * are not.
 */
#if defined(__GNUC__)
#define PLANT_UNCHECKED \
    __attribute__((no_sanitize_address, no_sanitize("undefined"), noinline))
#else
#define PLANT_UNCHECKED
#endif

/* One microsecond of motor and inverter. Returns the floating-phase voltage
 * relative to the virtual neutral for the sensed phase. */
PLANT_UNCHECKED static double plant_step(rig_t *r)
{
    const double ke = 60.0 / (2.0 * PI * r->m.kv) / sqrt(3.0);
    double shape[3], e[3], v[3], vn = 0.0, torque = 0.0, sum = 0.0;
    int on[3], driven[3], count = 0;
    /* The three phases from one sine and cosine: this loop is the slow part. */
    const double sine = sin(r->theta), cosine = cos(r->theta);

    shape[0] = sine;
    shape[1] = -0.5 * sine - HALF_ROOT3 * cosine;
    shape[2] = -0.5 * sine + HALF_ROOT3 * cosine;

    for (unsigned k = 0u; k < 3u; k++) {
        const int is_open = r->open_phase != 0 && (int)k == r->open_phase - 1;

        e[k] = ke * r->w * shape[k];
        if (is_open) {
            driven[k] = 0;
            on[k] = 0;
            r->i[k] = 0.0;
            /* Inverter node is disconnected from the motor winding: PWM still
             * drives the PCB sense node; floating reads 0 via divider. */
            v[k] = r->bridge.leg[k] == AK_ESC_LEG_PWM
                       ? r->supply_v * r->bridge.duty / AK_ESC_DUTY_ONE
                       : 0.0;
            continue;
        }
        driven[k] = r->bridge.leg[k] != AK_ESC_LEG_FLOAT;
        on[k] = driven[k] || r->i[k] != 0.0;
        v[k] = 0.0;
        if (r->bridge.leg[k] == AK_ESC_LEG_PWM) {
            v[k] = r->supply_v * r->bridge.duty / AK_ESC_DUTY_ONE;
        } else if (!driven[k] && r->i[k] < 0.0) {
            v[k] = r->supply_v;
        }
        if (on[k]) {
            vn += v[k] - e[k] - r->m.r_ohm * r->i[k];
            count++;
        }
    }
    if (r->open_phase != 0 && count == 1) {
        /* Single intact phase connected carries zero current: star point rides
         * at that terminal minus its back-EMF. */
    } else {
        vn = count >= 2 ? vn / count : (v[0] + v[1] + v[2]) / 3.0;
    }

    for (unsigned k = 0u; k < 3u; k++) {
        const int is_open = r->open_phase != 0 && (int)k == r->open_phase - 1;
        const double before = r->i[k];

        if (count < 2 || !on[k]) {
            r->i[k] = 0.0;
        } else {
            r->i[k] += DT * (v[k] - vn - e[k] - r->m.r_ohm * r->i[k]) / r->m.l_h;
            if (!driven[k] && before * r->i[k] <= 0.0) {
                r->i[k] = 0.0; /* the diode stops conducting */
            }
        }
        if (!on[k] && !is_open) {
            v[k] = vn + e[k];
        }
    }
    /* Keep the star point balanced after a diode cut off. */
    for (unsigned k = 0u; k < 3u; k++) {
        sum += r->i[k];
    }
    for (unsigned k = 0u; k < 3u; k++) {
        if (driven[k] && r->bridge.leg[k] == AK_ESC_LEG_LOW) {
            r->i[k] -= sum;
            break;
        }
    }
    for (unsigned k = 0u; k < 3u; k++) {
        torque += ke * shape[k] * r->i[k];
        if (fabs(r->i[k]) > r->peak_a) {
            r->peak_a = fabs(r->i[k]);
        }
    }

    {
        const double drag = r->m.friction_nm + r->extra_nm +
                            r->m.prop_nm * r->w * r->w;

        if (r->locked) {
            r->w = 0.0;
        } else if (r->w == 0.0 && fabs(torque) <= drag) {
            /* held by friction */
        } else {
            const double way = r->w != 0.0 ? (r->w > 0.0 ? 1.0 : -1.0)
                                           : (torque > 0.0 ? 1.0 : -1.0);
            const double next = r->w + DT * (torque - way * drag) / r->m.inertia;

            r->w = (next * r->w < 0.0 && fabs(torque) <= drag) ? 0.0 : next;
        }
        r->theta = fmod(r->theta + DT * r->w * r->m.pole_pairs, 2.0 * PI);
    }

    return v[r->sense_phase] - (v[0] + v[1] + v[2]) / 3.0;
}

double rig_step_plant(rig_t *r, const ak_esc_bridge_t *bridge,
                      unsigned sense_phase)
{
    r->bridge = *bridge;
    r->sense_phase = sense_phase;
    return plant_step(r);
}

static void send_frame(rig_t *r)
{
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint16_t word = ak_dshot_pack(r->throttle, r->telemetry_bit);

    if (r->esc.cfg.bidirectional) {
        word ^= 0x000Fu; /* the inverted checksum */
    }
    rig_frame_edges(word, 600u, r->now * 40u, edges);
    if (r->frame_hook != NULL && !r->frame_hook(r, edges)) {
        return;
    }
    ak_esc_on_edges(&r->esc, r->now, edges, RIG_CAPTURE_HZ);
}

static void send_sense(rig_t *r)
{
    ak_esc_sense_t s;
    double amps = 0.0;

    for (unsigned k = 0u; k < 3u; k++) {
        /* Positive into the motor at the PWM leg, out of it at the low one. */
        const double a = r->bridge.leg[k] == AK_ESC_LEG_PWM   ? r->i[k]
                         : r->bridge.leg[k] == AK_ESC_LEG_LOW ? -r->i[k]
                                                             : 0.0;
        if (fabs(a) > fabs(amps)) {
            amps = a;
        }
    }
    s.bus_mv = r->force_mv != 0u ? r->force_mv
                                 : (uint32_t)(r->supply_v * 1000.0);
    s.phase_ma = r->force_ma != RIG_TRUE_MA ? r->force_ma
                                            : (int32_t)(amps * 1000.0);
    s.temp_c = r->temp_c;
    if (r->sense_hook != NULL && !r->sense_hook(r, &s)) {
        return;
    }
    ak_esc_on_sense(&r->esc, r->now, &s);
}

void rig_run_ms(rig_t *r, unsigned ms)
{
    for (unsigned long step = 0; step < 1000ul * ms; step++) {
        const double diff = plant_step(r);

        r->now++;
        if (r->timer_armed && (int32_t)(r->now - r->timer_at) >= 0) {
            r->timer_armed = 0;
            ak_esc_on_timer(&r->esc, r->now);
        }
        if (r->now % r->bemf_every == 0u) {
            int above = diff + (r->noise_v > 0.0 ? noise(r) : 0.0) > 0.0;

            if (r->bemf_hook != NULL) {
                above = r->bemf_hook(r, above);
            }
            if (above >= 0) {
                ak_esc_on_bemf(&r->esc, r->now, above);
            }
        }
        if (r->sense_on && r->now % 50u == 0u) {
            send_sense(r);
        }
        if (r->now % 1000u == 0u) {
            if (r->link_on) {
                send_frame(r);
            }
            ak_esc_tick(&r->esc, r->now);
        }
        if ((int)r->esc.state != r->last_state) {
            if (r->esc.state == AK_ESC_ALIGN) {
                r->starts++;
            }
            r->last_state = (int)r->esc.state;
        }
    }
}

void rig_arm(rig_t *r)
{
    r->link_on = 1;
    r->throttle = 0u;
    rig_run_ms(r, r->esc.cfg.arm_ms + 30u);
}

void rig_throttle(rig_t *r, unsigned percent)
{
    r->telemetry_bit = 0;
    r->throttle = percent == 0u
                      ? 0u
                      : (uint16_t)(48u + (2047u - 48u) * percent / 100u);
}

void rig_command(rig_t *r, uint16_t command, unsigned ms)
{
    r->telemetry_bit = 1;
    r->throttle = command;
    rig_run_ms(r, ms);
    r->telemetry_bit = 0;
    r->throttle = 0u;
}

int rig_bridge_off(const rig_t *r)
{
    return r->bridge.leg[0] == AK_ESC_LEG_FLOAT &&
           r->bridge.leg[1] == AK_ESC_LEG_FLOAT &&
           r->bridge.leg[2] == AK_ESC_LEG_FLOAT && r->bridge.duty == 0u;
}

double rig_true_erpm(const rig_t *r)
{
    return fabs(r->w) * r->m.pole_pairs * 60.0 / (2.0 * PI);
}

void rig_clear_angle_stats(rig_t *r)
{
    r->angle_err_sum = 0.0;
    r->angle_err_abs = 0.0;
    r->angle_count = 0u;
}
