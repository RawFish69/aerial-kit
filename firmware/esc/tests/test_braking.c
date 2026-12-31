/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Braking relief raises duty, so no sensor reading may turn it into power. */
#include "check.h"
#include "motors.h"

static void running(rig_t *r, unsigned percent)
{
    ak_esc_config_t cfg;

    setup_config(&setups[0], &cfg);
    rig_init(r, &setups[0].motor, &cfg);
    rig_arm(r);
    rig_throttle(r, percent);
    rig_run_ms(r, 1500u);
    CHECK(r->esc.state == AK_ESC_RUN, "setup did not reach RUN");
}

/* Runs on, tracking the most duty applied and the fastest the motor turned. */
static void watch(rig_t *r, unsigned ms, unsigned *duty, double *erpm)
{
    for (unsigned i = 0u; i < ms; i++) {
        rig_run_ms(r, 1u);
        if (r->bridge.duty > *duty) {
            *duty = r->bridge.duty;
        }
        if (rig_true_erpm(r) > *erpm) {
            *erpm = rig_true_erpm(r);
        }
    }
}

/* A current or voltage reading that sticks while the throttle is steady. */
static void stuck_while_steady(int32_t ma, uint32_t mv, ak_esc_fault_t fault)
{
    static const unsigned throttles[] = {5u, 20u, 60u};

    for (unsigned t = 0u; t < 3u; t++) {
        rig_t r;
        unsigned duty = 0u;
        double erpm = 0.0;

        running(&r, throttles[t]);
        const unsigned duty_before = r.bridge.duty;
        const double erpm_before = rig_true_erpm(&r);

        r.force_ma = ma;
        r.force_mv = mv;
        watch(&r, 600u, &duty, &erpm);
        CHECK(duty <= duty_before + 20u, "%u%%: duty %u -> %u", throttles[t],
              duty_before, duty);
        CHECK(erpm < 1.05 * erpm_before, "%u%%: eRPM %.0f -> %.0f",
              throttles[t], erpm_before, erpm);
        CHECK(r.esc.state == AK_ESC_FAULT && r.esc.fault == fault &&
                  rig_bridge_off(&r),
              "%u%%: state %d fault %d", throttles[t], r.esc.state,
              r.esc.fault);
    }
}

/* The reading sticks just before, or part way through, a throttle cut. */
static void stuck_during_cut(int32_t ma, uint32_t mv, ak_esc_fault_t fault)
{
    static const unsigned after_ms[] = {0u, 30u, 150u, 600u};

    for (unsigned t = 0u; t < 4u; t++) {
        rig_t r;
        unsigned duty = 0u;
        double erpm = 0.0;

        running(&r, 80u);
        const unsigned duty_before = r.bridge.duty;
        const double erpm_before = rig_true_erpm(&r);

        rig_throttle(&r, 10u);
        rig_run_ms(&r, after_ms[t]);
        const double erpm_then = rig_true_erpm(&r);

        r.force_ma = ma;
        r.force_mv = mv;
        watch(&r, 600u, &duty, &erpm);
        CHECK(duty <= duty_before, "after %u ms: duty %u above %u",
              after_ms[t], duty, duty_before);
        CHECK(erpm < 1.05 * erpm_then && erpm < 1.02 * erpm_before,
              "after %u ms: eRPM %.0f -> %.0f", after_ms[t], erpm_then, erpm);
        CHECK(r.esc.state == AK_ESC_FAULT && r.esc.fault == fault &&
                  rig_bridge_off(&r),
              "after %u ms: state %d fault %d", after_ms[t], r.esc.state,
              r.esc.fault);
    }
}

/* With honest sensors a quick cut has its braking current held down, finishes,
 * and does not fault. A tight limit makes sure the relief is what is tested. */
static void genuine_cuts(void)
{
    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        double worst[2] = {0.0, 0.0};

        for (unsigned relief = 0u; relief < 2u; relief++) {
            motor_t motor = setups[m].motor;
            ak_esc_config_t cfg;
            rig_t r;

            setup_config(&setups[m], &cfg);
            cfg.brake_limit_ma = relief != 0u ? cfg.current_limit_ma / 8
                                              : cfg.overcurrent_ma - 1;
            cfg.duty_down_per_ms = 50u;
            rig_init(&r, &motor, &cfg);
            rig_arm(&r);
            rig_throttle(&r, 80u);
            rig_run_ms(&r, 2500u);
            rig_throttle(&r, 10u);
            for (unsigned ms = 0u; ms < 2000u; ms++) {
                rig_run_ms(&r, 1u);
                if (-r.esc.sense.phase_ma / 1000.0 > worst[relief]) {
                    worst[relief] = -r.esc.sense.phase_ma / 1000.0;
                }
            }
            if (relief != 0u) {
                CHECK(r.esc.state == AK_ESC_RUN && r.esc.desync_events == 0u &&
                          r.bridge.duty < 2200u,
                      "%s: state %d fault %d desyncs %u duty %u", r.m.name,
                      r.esc.state, r.esc.fault, r.esc.desync_events,
                      r.bridge.duty);
            }
        }
        CHECK(worst[1] <= worst[0] + 0.5, "%s: relief made braking worse",
              setups[m].motor.name);
        /* The heavier two brake hard enough for the relief to show. */
        if (m == 1u || m == 3u) {
            CHECK(worst[1] < 0.7 * worst[0], "%s: %.1f A against %.1f A",
                  setups[m].motor.name, worst[1], worst[0]);
        }
        printf("  %-20s cut: braking %.1f A, %.1f A without relief\n",
               setups[m].motor.name, worst[1], worst[0]);
    }
}

/* A real supply rise during a cut pauses the ramp, which then finishes. */
static void brief_overvoltage(void)
{
    rig_t r;
    unsigned duty = 0u;
    double erpm = 0.0;

    running(&r, 80u);
    rig_throttle(&r, 10u);
    rig_run_ms(&r, 30u);
    const unsigned held = r.bridge.duty;

    r.force_mv = 30000u;
    rig_run_ms(&r, 100u);
    CHECK(r.bridge.duty >= held, "duty kept falling: %u then %u", held,
          r.bridge.duty);
    r.force_mv = 0u;
    watch(&r, 1500u, &duty, &erpm);
    CHECK(r.esc.state == AK_ESC_RUN && r.bridge.duty < 2000u,
          "did not finish the cut: state %d duty %u", r.esc.state,
          r.bridge.duty);
}

int main(void)
{
    stuck_while_steady(-20000, 0u, AK_ESC_FAULT_BRAKING);
    stuck_during_cut(-20000, 0u, AK_ESC_FAULT_BRAKING);
    stuck_while_steady(RIG_TRUE_MA, 35000u, AK_ESC_FAULT_OVERVOLTAGE);
    stuck_during_cut(RIG_TRUE_MA, 35000u, AK_ESC_FAULT_OVERVOLTAGE);
    genuine_cuts();
    brief_overvoltage();
    return check_result("test_braking");
}
