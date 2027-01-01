/*
 * Velocity hold with no climb asked for, against a vertical plant whose hover
 * throttle is not the configured one and keeps rising, as it does under a
 * sagging pack. The aircraft has to stay where it is, not sink at whatever
 * rate the integrator ignores.
 *
 * The plant is thrust = throttle squared, a short motor lag and no drag. It is
 * a regression check on ak_nav.c, not a model of an airframe: see the MuJoCo
 * runs in docs/14-navigation.md.
 */
#include <math.h>
#include <stdio.h>

#include "ak_nav.h"

#define DT 0.001f
#define HOVER 0.34f
#define SECONDS 150

static int failures;

static void check(const char *name, int ok, float change_m, float rate_m_s)
{
    printf("%s  %s: %+.2f m, %+.4f m/s over the last half\n",
           ok ? "ok  " : "FAIL", name, change_m, rate_m_s);
    failures += !ok;
}

/* `trim` is rth_cruise minus the true hover throttle, `sag` is how fast the
 * true one rises (throttle per second), `noise_m` is uniform barometer noise
 * drawn every 30 ms. */
static void run(const char *name, float trim, float sag, float noise_m,
                float max_change_m, float max_rate_m_s)
{
    static ak_nav_t nav;
    ak_nav_velocity_setpoint_t setpoint = {0};
    ak_nav_input_t in = {0};
    ak_rc_command_t command;
    float height = 20.0f, speed = 0.0f, applied = HOVER, noise = 0.0f;
    float start = 0.0f, middle = 0.0f;
    unsigned seed = 1u;

    ak_nav_init(&nav);
    ak_nav_set_profile(&nav, AK_NAV_PROFILE_QUAD);
    nav.cruise = HOVER + trim;
    in.velocity_valid = 1;
    in.gps_valid = 1;
    in.yaw_aligned = 1;
    in.max_tilt_rad = 0.6f;
    in.dt_s = DT;

    /* 20 s to settle the configured trim, then the measured 150 s. */
    for (int i = 0; i < (SECONDS + 20) * 1000; i++) {
        float hover = HOVER + sag * (float)i * DT;
        float ratio;

        if (noise_m > 0.0f && i % 30 == 0) {
            seed = seed * 1103515245u + 12345u;
            noise = noise_m * ((float)((seed >> 16) & 0x7fffu) / 16383.5f - 1.0f);
        }
        in.alt_mm = (int32_t)((height + noise) * 1000.0f);
        ak_nav_velocity_set(&nav, &setpoint);
        ak_nav_velocity_step(&nav, &in, &command);
        applied += (command.throttle - applied) * DT / (0.03f + DT);
        ratio = applied / hover;
        speed += 9.80665f * (ratio * ratio - 1.0f) * DT;
        height += speed * DT;
        if (i == 20000) {
            start = height;
        }
        if (i == (20 + SECONDS / 2) * 1000) {
            middle = height;
        }
    }

    float change = height - start;
    float rate = (height - middle) / (float)(SECONDS / 2);
    check(name, fabsf(change) <= max_change_m && fabsf(rate) <= max_rate_m_s,
          change, rate);
}

int main(void)
{
    /* The sag is the simulator's: about 0.007 of throttle in 150 s. */
    run("configured hover is right", 0.0f, 0.0f, 0.0f, 0.3f, 0.005f);
    run("configured hover 0.03 high", 0.03f, 0.0f, 0.0f, 0.5f, 0.005f);
    run("configured hover 0.03 low", -0.03f, 0.0f, 0.0f, 0.5f, 0.005f);
    run("pack sagging", 0.0f, 5.0e-5f, 0.0f, 0.5f, 0.005f);
    run("pack sagging, 0.3 m barometer noise", 0.0f, 5.0e-5f, 0.3f, 1.5f, 0.01f);

    printf("velocity hold: %d failures\n", failures);
    return failures != 0;
}
