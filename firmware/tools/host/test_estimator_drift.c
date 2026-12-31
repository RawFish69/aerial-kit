/*
 * Host test: does the real estimator stay bounded with a biased gyro?
 *
 * Links the unmodified flight core. The plant is deliberately small: a true
 * attitude, and the specific force an accelerometer would report there. Every
 * case is fed gyro bias and vibration noise. Simulation only.
 *
 *     make -C firmware check-estimator
 */

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

#include "ak_estimator.h"
#include "ak_selftest.h"

#define DT  0.001f
#define G   9.81f
#define RAD 0.01745329252f
#define PI  3.14159265f

static int failures;

static void check(const char *name, int ok, double value, const char *unit)
{
    printf("%s %-58s %8.2f %s\n", ok ? "ok  " : "FAIL", name, value, unit);
    failures += !ok;
}

static int print(const char *fmt, ...)
{
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vprintf(fmt, ap);
    va_end(ap);
    return n;
}

/* Deterministic noise in [-1, 1]. */
static float noise(void)
{
    static unsigned s = 1u;

    s = s * 1103515245u + 12345u;
    return (float)((s >> 16) & 0x7fffu) / 16383.5f - 1.0f;
}

/* One sample: true rates and true specific force, plus bias and vibration. */
static void feed(ak_estimator_t *est, const float rate[3], const float force[3],
                 float bias_dps)
{
    static const float sign[3] = { 1.0f, -1.0f, 1.0f };
    ak_imu_sample_t imu = { 0 };

    for (int i = 0; i < 3; i++) {
        imu.gyro[i] = rate[i] + sign[i] * bias_dps * RAD + 3.0f * RAD * noise();
        imu.accel[i] = force[i] + 0.15f * noise();
    }
    imu.valid = 1;
    ak_estimator_update(est, &imu, DT);
}

static float tilt_error_deg(const ak_estimator_t *est, float roll, float pitch)
{
    float r = fabsf(est->roll - roll), p = fabsf(est->pitch - pitch);

    return (r > p ? r : p) / RAD;
}

/* Specific force of a body supported along its own z axis (a multirotor in
 * balance, or a wing in straight flight), for a small true attitude. */
static void up_in_body(float roll, float pitch, float f[3])
{
    f[0] = -sinf(pitch);
    f[1] = sinf(roll) * cosf(pitch);
    f[2] = cosf(roll) * cosf(pitch);
}

static void on_ground(ak_estimator_t *est, float seconds, float bias_dps)
{
    const float still[3] = { 0.0f, 0.0f, 0.0f };
    const float up[3] = { 0.0f, 0.0f, 1.0f };

    ak_estimator_init(est, 0.5f);
    for (int i = 0; i < (int)(seconds / DT); i++) {
        feed(est, still, up, bias_dps);
    }
}

/*
 * A multirotor kept in place by its pilot for `seconds`: it rocks a few degrees
 * and has the specific force of thrust plus drag, so the accelerometer is wrong
 * in the short term and right on average. Returns the worst error.
 */
static float quad_hover(float seconds, float bias_dps, int levelling,
                        ak_estimator_t *est)
{
    float vx = 0.0f, vy = 0.0f, worst = 0.0f;
    float roll = 0.0f, pitch = 0.0f;

    est->in_flight = 1;
    for (int i = 0; i < (int)(seconds / DT); i++) {
        float t = (float)i * DT;
        float r = 6.0f * RAD * sinf(2.0f * PI * t / 7.0f);
        float p = 6.0f * RAD * sinf(2.0f * PI * t / 11.0f);
        float rate[3] = { (r - roll) / DT, (p - pitch) / DT, 0.0f };
        float force[3] = { -0.3f * vx / G, -0.3f * vy / G, cosf(r) * cosf(p) };

        roll = r;
        pitch = p;
        /* Thrust is along body z; only drag shows in x and y. */
        vx += (-G * sinf(pitch) - 0.3f * vx) * DT;
        vy += (G * sinf(roll) - 0.3f * vy) * DT;
        force[2] = 1.0f / (cosf(r) * cosf(p));

        if (!levelling) {
            /* What the estimator did before: gyro only once armed. */
            force[0] = force[1] = force[2] = 0.0f;
        }
        feed(est, rate, force, bias_dps);
        if (tilt_error_deg(est, roll, pitch) > worst) {
            worst = tilt_error_deg(est, roll, pitch);
        }
    }
    return worst;
}

/* Hold a true attitude with a constant specific force and rate. */
static float hold(ak_estimator_t *est, float seconds, const float rate[3],
                  const float force[3], float bias_dps)
{
    for (int i = 0; i < (int)(seconds / DT); i++) {
        feed(est, rate, force, bias_dps);
    }
    return tilt_error_deg(est, 0.0f, 0.0f);
}

int main(void)
{
    ak_estimator_t est;
    const float still[3] = { 0.0f, 0.0f, 0.0f };
    const float level[3] = { 0.0f, 0.0f, 1.0f };
    float e;

    check("flight self-test", ak_flight_selftest(print) == 0, 0.0, "");

    /* The reference: a zero accelerometer is the old gyro-only flight. */
    on_ground(&est, 5.0f, 0.0f);
    e = quad_hover(120.0f, 0.5f, 0, &est);
    check("reference, gyro only, 120 s at 0.5 deg/s", e > 45.0f, e, "deg");

    on_ground(&est, 5.0f, 0.0f);
    e = quad_hover(600.0f, 0.5f, 1, &est);
    check("bias appears at take-off, 0.5 deg/s, 10 min", e < 9.0f, e, "deg");
    e = tilt_error_deg(&est, 0.0f, 0.0f);
    check("  learned roll bias (true 0.50)",
          fabsf(est.bias[0] / RAD - 0.5f) < 0.15f, est.bias[0] / RAD, "deg/s");

    on_ground(&est, 5.0f, 0.0f);
    e = quad_hover(600.0f, 1.0f, 1, &est);
    check("bias appears at take-off, 1 deg/s, 10 min", e < 16.0f, e, "deg");

    on_ground(&est, 30.0f, 0.5f);
    check("bias present on the ground is learned there (true 0.50)",
          fabsf(est.bias[0] / RAD - 0.5f) < 0.1f, est.bias[0] / RAD, "deg/s");
    e = quad_hover(300.0f, 0.5f, 1, &est);
    check("  and the flight that follows", e < 3.0f, e, "deg");

    /* Coordinated turn without compensation (a multirotor): the gate holds.
     * 15 m/s: heading rate g tan(30)/V, seen by the body as q and r. */
    on_ground(&est, 5.0f, 0.0f);
    est.in_flight = 1;
    {
        float turn = G * tanf(30.0f * RAD) / 15.0f;
        float rate[3] = { 0.0f, turn * sinf(30.0f * RAD),
                          turn * cosf(30.0f * RAD) };
        float force[3] = { 0.0f, 0.0f, 1.0f / cosf(30.0f * RAD) };

        est.roll = 30.0f * RAD;
        for (int i = 0; i < 60000; i++) {
            feed(&est, rate, force, 0.0f);
        }
        e = fabsf(est.roll - 30.0f * RAD) / RAD;
        check("wing loiter at 30 deg bank, 60 s", e < 3.0f, e, "deg");
    }

    /* A fixed wing takes the turn out with a speed, measured or nominal, and
     * stays bounded circling with a biased gyro even when the guess is poor. */
    {
        static const struct { const char *name; float speed; int known; float max; }
        cases[] = {
            { "wing circling 10 min, 15 m/s, speed measured", 15.0f, 1, 10.0f },
            { "  same wing, no speed (assumes 20 m/s)", 15.0f, 0, 15.0f },
            { "  12 m/s, no speed", 12.0f, 0, 15.0f },
            { "  35 m/s, no speed", 35.0f, 0, 20.0f },
        };

        for (int c = 0; c < 4; c++) {
            float turn = G * tanf(20.0f * RAD) / cases[c].speed;
            float rate[3] = { 0.0f, turn * sinf(20.0f * RAD),
                              turn * cosf(20.0f * RAD) };
            float force[3] = { 0.0f, 0.0f, 1.0f / cosf(20.0f * RAD) };
            float worst = 0.0f;

            on_ground(&est, 5.0f, 0.0f);
            est.in_flight = 1;
            est.fixed_wing = 1;
            est.roll = 20.0f * RAD;
            for (int i = 0; i < 600000; i++) {
                if (cases[c].known && i % 100 == 0) {
                    ak_estimator_aid_heading(&est, est.yaw, cases[c].speed, 0.1f);
                }
                feed(&est, rate, force, 0.5f);
                e = fabsf(est.roll - 20.0f * RAD) / RAD;
                if (e > worst) {
                    worst = e;
                }
            }
            check(cases[c].name, worst < cases[c].max, worst, "deg");
        }
    }

    /* A quad accelerating at a held 17.5 deg: "down" is falsely along body z. */
    on_ground(&est, 5.0f, 0.0f);
    est.in_flight = 1;
    est.pitch = -17.5f * RAD;
    {
        float force[3] = { 0.0f, 0.0f, 1.0f / cosf(17.5f * RAD) };

        for (int i = 0; i < 5000; i++) {
            feed(&est, still, force, 0.0f);
        }
        e = fabsf(est.pitch + 17.5f * RAD) / RAD;
        check("5 s of false horizon at 17.5 deg", e < 5.0f, e, "deg");
    }

    /* Wing launch: half a g of thrust along the body for 3 s. */
    on_ground(&est, 5.0f, 0.0f);
    est.in_flight = 1;
    {
        float force[3] = { -0.5f, 0.0f, 1.0f };

        e = hold(&est, 3.0f, still, force, 0.0f);
        check("3 s of launch thrust", e < 1.0f, e, "deg");
    }

    /* The hold a wing launches under: nothing corrects until it runs out. */
    on_ground(&est, 5.0f, 0.0f);
    est.in_flight = 1;
    est.hold_s = AK_ESTIMATOR_LAUNCH_HOLD_S;
    {
        float force[3] = { -0.18f, 0.0f, 1.0f };

        e = hold(&est, AK_ESTIMATOR_LAUNCH_HOLD_S - 1.0f, still, force, 0.0f);
        check("14 s of launch acceleration under the hold", e < 4.0f, e, "deg");
    }

    /* A large error is limited in rate, not locked out. */
    on_ground(&est, 5.0f, 0.0f);
    est.in_flight = 1;
    est.roll = 25.0f * RAD;
    e = hold(&est, 180.0f, still, level, 0.0f);
    check("25 deg of error, 180 s of steady flight later", e < 2.0f, e, "deg");

    /* Still on the ground after the flight: fast levelling again. */
    on_ground(&est, 5.0f, 0.0f);
    {
        float force[3];

        up_in_body(20.0f * RAD, 0.0f, force);
        hold(&est, 4.0f, still, force, 0.0f);
        e = fabsf(est.roll - 20.0f * RAD) / RAD;
        check("disarmed levelling is unchanged", e < 1.0f, e, "deg");
    }

    printf("%d failure(s)\n", failures);
    return failures != 0;
}
