/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The real core turning the simulated motors. */
#include <math.h>

#include "check.h"
#include "motors.h"

static void build(rig_t *r, unsigned m, double load)
{
    motor_t motor = setups[m].motor;
    ak_esc_config_t cfg;

    motor.prop_nm *= load;
    setup_config(&setups[m], &cfg);
    rig_init(r, &motor, &cfg);
}

static int erpm_matches(const rig_t *r)
{
    const double truth = rig_true_erpm(r);

    return truth > 0.0 && fabs((double)ak_esc_erpm(&r->esc) - truth) < 0.05 * truth;
}

/* Every motor, with no propeller, its propeller and a heavy one, from several
 * resting angles. */
static void start_matrix(void)
{
    static const double loads[3] = {0.0, 1.0, 1.6};
    static const double angles[3] = {0.1, 2.7, 4.9};

    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        for (unsigned l = 0u; l < 3u; l++) {
            for (unsigned a = 0u; a < 3u; a++) {
                rig_t r;

                build(&r, m, loads[l]);
                r.theta = angles[a];
                rig_arm(&r);
                rig_throttle(&r, 10u);
                rig_run_ms(&r, 2500u);
                CHECK(r.esc.state == AK_ESC_RUN && r.starts == 1u &&
                          erpm_matches(&r) && r.bridge_bad == 0u,
                      "%s load %.1f angle %.1f: state %d starts %u erpm %u/%.0f",
                      r.m.name, loads[l], angles[a], r.esc.state, r.starts,
                      ak_esc_erpm(&r.esc), rig_true_erpm(&r));
            }
        }
    }
}

static void throttle_steps(void)
{
    static const unsigned steps[] = {10u, 100u, 15u, 70u, 5u, 100u, 1u, 50u};

    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        rig_t r;
        double slow = 0.0, fast = 0.0;

        build(&r, m, 1.0);
        rig_arm(&r);
        rig_throttle(&r, steps[0]);
        rig_run_ms(&r, 2000u);
        for (unsigned s = 0u; s < sizeof(steps) / sizeof(steps[0]); s++) {
            rig_throttle(&r, steps[s]);
            rig_run_ms(&r, 700u);
            rig_clear_angle_stats(&r);
            rig_run_ms(&r, 100u);
            CHECK(r.esc.state == AK_ESC_RUN && erpm_matches(&r),
                  "%s step to %u%%: state %d erpm %u/%.0f", r.m.name, steps[s],
                  r.esc.state, ak_esc_erpm(&r.esc), rig_true_erpm(&r));
            CHECK(r.angle_count > 0u &&
                      r.angle_err_abs / r.angle_count < 6.0,
                  "%s at %u%%: commutation %.1f degrees out", r.m.name,
                  steps[s],
                  r.angle_count ? r.angle_err_abs / r.angle_count : -1.0);
            if (steps[s] == 100u) {
                fast = rig_true_erpm(&r);
            } else if (steps[s] == 5u) {
                slow = rig_true_erpm(&r);
            }
        }
        CHECK(fast > 3.0 * slow, "%s: throttle barely changes speed", r.m.name);
        CHECK(r.esc.desync_events == 0u, "%s: %u desyncs", r.m.name,
              r.esc.desync_events);
        CHECK(r.peak_a * 1000.0 < setups[m].overcurrent_ma, "%s: peak %.1f A",
              r.m.name, r.peak_a);
        printf("  %-20s full %.0f eRPM, peak %.1f A\n", r.m.name, fast,
               r.peak_a);
    }
}

/* Comparator noise, and a port that can only sample once per 48 kHz PWM. */
static void rough_comparator(void)
{
    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        rig_t r;

        build(&r, m, 1.0);
        r.noise_v = 0.02 * r.supply_v / 14.8;
        rig_arm(&r);
        rig_throttle(&r, 30u);
        rig_run_ms(&r, 2000u);
        CHECK(r.esc.state == AK_ESC_RUN && erpm_matches(&r) &&
                  r.esc.desync_events == 0u,
              "%s noisy: state %d desyncs %u", r.m.name, r.esc.state,
              r.esc.desync_events);
    }
    for (unsigned m = 0u; m < MOTOR_COUNT; m += 2u) {
        rig_t r;

        build(&r, m == 2u ? 3u : m, 1.0);
        r.bemf_every = 21u;
        rig_arm(&r);
        rig_throttle(&r, 20u);
        rig_run_ms(&r, 2000u);
        CHECK(r.esc.state == AK_ESC_RUN && erpm_matches(&r),
              "%s slow sampling: state %d", r.m.name, r.esc.state);
    }
}

/* The rotor is knocked out of step, and separately loaded to a standstill. */
static void induced_desync(void)
{
    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        rig_t r;

        build(&r, m, 1.0);
        rig_arm(&r);
        rig_throttle(&r, 40u);
        rig_run_ms(&r, 2000u);
        const unsigned before = r.esc.desync_events;

        /* A violent jam: the rotor stops dead for 30 ms. */
        r.locked = 1;
        rig_run_ms(&r, 30u);
        CHECK(r.esc.desync_events > before && rig_bridge_off(&r),
              "%s jam: not detected, state %d", r.m.name, r.esc.state);
        r.locked = 0;
        rig_run_ms(&r, 2500u);
        CHECK(r.esc.state == AK_ESC_RUN && erpm_matches(&r),
              "%s jam: did not recover, state %d fault %d", r.m.name,
              r.esc.state, r.esc.fault);
        CHECK(r.bridge_bad == 0u, "%s", r.m.name);
    }
    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        rig_t r;

        build(&r, m, 1.0);
        rig_arm(&r);
        rig_throttle(&r, 40u);
        rig_run_ms(&r, 2000u);
        /* A kick of most of a sector, both ways. */
        r.theta += 2.0;
        rig_run_ms(&r, 2000u);
        r.theta += 4.0;
        rig_run_ms(&r, 2000u);
        CHECK(r.esc.state == AK_ESC_RUN && erpm_matches(&r) &&
                  r.peak_a * 1000.0 < setups[m].overcurrent_ma * 1.2,
              "%s kick: state %d fault %d peak %.1f", r.m.name, r.esc.state,
              r.esc.fault, r.peak_a);
    }
}

static void stalled_rotor(void)
{
    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        for (int noisy = 0; noisy < 2; noisy++) {
            rig_t r;

            build(&r, m, 1.0);
            r.locked = 1;
            r.noise_v = noisy ? 0.05 * r.supply_v / 14.8 : 0.0;
            rig_arm(&r);
            rig_throttle(&r, 50u);
            rig_run_ms(&r, 10000u);
            CHECK(r.esc.state == AK_ESC_FAULT &&
                      r.esc.fault == AK_ESC_FAULT_START && rig_bridge_off(&r),
                  "%s locked noisy=%d: state %d fault %d", r.m.name, noisy,
                  r.esc.state, r.esc.fault);
            CHECK(r.starts == 1u + r.esc.cfg.max_restarts,
                  "%s locked noisy=%d: %u start attempts", r.m.name, noisy,
                  r.starts);
            /* It stays off for as long as the throttle stays up. */
            rig_run_ms(&r, 2000u);
            CHECK(r.starts == 1u + r.esc.cfg.max_restarts && rig_bridge_off(&r),
                  "%s: retried after latching", r.m.name);
        }

        /* Jammed while running and never freed. */
        rig_t r;
        build(&r, m, 1.0);
        rig_arm(&r);
        rig_throttle(&r, 40u);
        rig_run_ms(&r, 1500u);
        r.locked = 1;
        rig_run_ms(&r, 20u);
        CHECK(r.esc.state == AK_ESC_RETRY_WAIT && rig_bridge_off(&r),
              "%s jam while running: state %d", r.m.name, r.esc.state);
        rig_run_ms(&r, 8000u);
        CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r),
              "%s jam while running: state %d", r.m.name, r.esc.state);
    }
}

static void reverse_and_telemetry(void)
{
    motor_t motor = setups[0].motor;
    ak_esc_config_t cfg;
    rig_t r;

    setup_config(&setups[0], &cfg);
    cfg.bidirectional = 1;
    rig_init(&r, &motor, &cfg);
    rig_arm(&r);
    CHECK(r.replies > 0u && r.reply_erpm == 0u, "stopped replies");
    rig_throttle(&r, 30u);
    rig_run_ms(&r, 1500u);
    CHECK(r.w > 0.0 && r.esc.state == AK_ESC_RUN, "forward");
    CHECK(r.reply_errors == 0u &&
              fabs((double)r.reply_erpm - rig_true_erpm(&r)) <
                  0.05 * rig_true_erpm(&r),
          "eRPM over the wire %u, true %.0f, %u errors", r.reply_erpm,
          rig_true_erpm(&r), r.reply_errors);

    /* A command while spinning changes nothing but does stop the motor. */
    rig_command(&r, 21u, 2u);
    CHECK(r.esc.reversed == 0u, "reversed while spinning");
    rig_run_ms(&r, 1500u);
    rig_command(&r, 21u, 20u);
    CHECK(r.esc.reversed == 1u, "reverse command ignored");
    rig_command(&r, 13u, 20u);
    rig_run_ms(&r, 3000u);
    rig_throttle(&r, 30u);
    rig_run_ms(&r, 1500u);
    CHECK(r.w < 0.0 && r.esc.state == AK_ESC_RUN, "reverse: w %.0f state %d",
          r.w, r.esc.state);
    CHECK(r.reply_errors == 0u && r.reply_celsius == 25u &&
              r.reply_millivolts == 14750u && r.reply_milliamps > 0u,
          "extended telemetry: %u C %u mV %u mA", r.reply_celsius,
          r.reply_millivolts, r.reply_milliamps);
    CHECK(r.bridge_bad == 0u, "bridge contract");
}

int main(void)
{
    start_matrix();
    throttle_steps();
    rough_comparator();
    induced_desync();
    stalled_rotor();
    reverse_and_telemetry();
    return check_result("test_motor");
}
