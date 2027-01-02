/*
 * Host tests for the flight core.
 *
 * These run on the development machine, where there is a libm, a debugger and
 * no risk of a prop turning. They check the things a bench cannot easily
 * provoke - a sensor going quiet, a failsafe latch, our own atan2 against a
 * reference - and then call the same selftest the board prints at boot.
 *
 *   make -C firmware/tests
 */

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ak_estimator.h"
#include "ak_log.h"
#include "ak_crsf.h"
#include "ak_flight.h"
#include "ak_math.h"
#include "ak_mixer.h"
#include "ak_output.h"
#include "ak_pid.h"
#include "ak_selftest.h"
#include "tests.h"

/* Shared with the other test files, which is why they are not static. */
int failures;
int checks;

void expect(const char *name, int passed)
{
    checks++;
    if (passed) {
        printf("  ok       %s\n", name);
    } else {
        printf("  FAILED   %s\n", name);
        failures++;
    }
}

int expect_failures(void)
{
    return failures;
}

static int printf_shim(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vprintf(fmt, ap);
    va_end(ap);
    return n;
}

static void test_math_against_libm(void)
{
    float worst_sqrt = 0.0f;
    for (int i = 1; i < 2000; i++) {
        float x = (float)i * 0.37f;
        float want = sqrtf(x);
        float got = ak_sqrtf(x);
        float rel = fabsf(got - want) / want;
        if (rel > worst_sqrt) {
            worst_sqrt = rel;
        }
    }
    printf("  sqrt     worst relative error vs libm: %.3e\n", (double)worst_sqrt);
    expect("ak_sqrtf within 1e-5 relative of libm", worst_sqrt < 1e-5f);

    float worst_atan = 0.0f;
    for (int iy = -40; iy <= 40; iy++) {
        for (int ix = -40; ix <= 40; ix++) {
            float y = (float)iy * 0.25f;
            float x = (float)ix * 0.25f;
            if (x == 0.0f && y == 0.0f) {
                continue;
            }
            float err = fabsf(ak_atan2f(y, x) - atan2f(y, x));
            if (err > worst_atan) {
                worst_atan = err;
            }
        }
    }
    printf("  atan2    worst absolute error vs libm: %.3e rad\n", (double)worst_atan);
    expect("ak_atan2f within 1e-4 rad of libm", worst_atan < 1e-4f);

    /* Sine and cosine, which board alignment needs. Checked over enough turns
     * that a mistake in the range reduction shows up. */
    float worst_trig = 0.0f;
    for (int i = -3000; i <= 3000; i++) {
        float x = (float)i * 0.01f;
        float err_sin = fabsf(ak_sinf(x) - sinf(x));
        float err_cos = fabsf(ak_cosf(x) - cosf(x));
        if (err_sin > worst_trig) {
            worst_trig = err_sin;
        }
        if (err_cos > worst_trig) {
            worst_trig = err_cos;
        }
    }
    printf("  sin/cos  worst absolute error vs libm: %.3e over -30..30 rad\n",
           (double)worst_trig);
    expect("ak_sinf and ak_cosf within 1e-5 of libm", worst_trig < 1e-5f);

    /*
     * The wrap the log and the attitude telemetry are written through.
     *
     * Two things are being checked, and the second is the one that matters:
     * that it is the true remainder - the same heading one whole turn earlier
     * or later - and that it *always* comes back inside the circle, because
     * what it feeds is a float-to-int16 conversion and an angle outside the
     * circle is a conversion that is undefined rather than merely wrong. That
     * is how this was found: the sanitizer stopped the three-hundred-second
     * session inside the log writer, at a yaw of 3276.85 degrees.
     */
    float worst_wrap = 0.0f;
    for (int i = -100000; i <= 100000; i++) {
        float x = (float)i * 0.01f; /* -1000..1000 rad: 159 turns either way */
        float got = ak_wrap_pi(x);
        float err = fabsf(got - remainderf(x, 6.28318531f));
        if (err > AK_PI) {
            err = fabsf(err - 6.28318531f); /* the same heading, from the far side */
        }
        if (err > worst_wrap) {
            worst_wrap = err;
        }
        if (!(got >= -AK_PI && got <= AK_PI)) {
            worst_wrap = 1.0e9f; /* out of the circle: not "wrong", undefined */
        }
    }
    printf("  wrap     worst error vs libm remainder: %.3e rad over -1000..1000\n",
           (double)worst_wrap);
    expect("ak_wrap_pi is the true remainder", worst_wrap < 1.0e-4f);

    expect("and a whole turn later is the same heading",
           fabsf(ak_wrap_pi(ak_deg2rad(370.0f)) - ak_deg2rad(10.0f)) < 0.001f &&
               fabsf(ak_wrap_pi(ak_deg2rad(-350.0f)) - ak_deg2rad(10.0f)) < 0.001f);

    /* The attitude fields are what a caller converts with, and the first of
     * these is the sanitizer's number exactly: 3276.85 degrees, nine turns
     * into a flight, which reached the log as a 32768 that its int16 could not
     * hold. As a heading it is 36.85 degrees - and it is the same heading one
     * whole turn earlier and one whole turn later, which is the property a
     * continuous angle cannot have and a field this narrow needs. */
    expect("a yaw nine turns into a flight is the heading it really is",
           ak_attitude_ddeg(ak_deg2rad(3276.85f)) == 368 &&
               ak_attitude_ddeg(ak_deg2rad(36.85f)) == 368 &&
               ak_attitude_ddeg(ak_deg2rad(396.85f)) == 368);
    expect("and the field is the tenth of a degree its header claims",
           ak_attitude_ddeg(0.0f) == 0 &&
               ak_attitude_ddeg(AK_PI) == 1800 &&
               ak_attitude_ddeg(-AK_PI) == -1800);

    /* Not angles, so not answers: NaN and the infinities are what a sensor
     * that has gone wrong produces, and both of those are undefined to
     * convert. Zero is a heading the aircraft is not claiming to have. */
    expect("an angle that is not a number wraps to nothing, not to UB",
           ak_wrap_pi(NAN) == 0.0f && ak_wrap_pi(INFINITY) == 0.0f &&
               ak_wrap_pi(-INFINITY) == 0.0f && ak_wrap_pi(1.0e30f) == 0.0f);
}

static void test_pid(void)
{
    ak_pid_t pid;

    /* Proportional only: output is kp * error, immediately. */
    ak_pid_init(&pid, 2.0f, 0.0f, 0.0f, 1.0f, 10.0f, 0.0f);
    float out = ak_pid_update(&pid, 1.0f, 0.0f, 0.001f);
    expect("pid proportional gain is exact", fabsf(out - 2.0f) < 1e-6f);

    /* The integral is clamped, so holding an unreachable setpoint cannot build
     * up a term that takes seconds to unwind. */
    ak_pid_init(&pid, 0.0f, 1.0f, 0.0f, 0.25f, 5.0f, 0.0f);
    for (int i = 0; i < 5000; i++) {
        out = ak_pid_update(&pid, 1.0f, 0.0f, 0.001f);
    }
    expect("pid integral clamps", fabsf(pid.integral) <= 0.25f + 1e-6f);
    expect("pid output clamps", fabsf(out) <= 5.0f + 1e-6f);

    /* Derivative on measurement: a setpoint step with the measurement held
     * still must not produce a derivative spike. */
    ak_pid_init(&pid, 1.0f, 0.0f, 5.0f, 0.0f, 100.0f, 0.0f);
    ak_pid_update(&pid, 1.0f, 0.0f, 0.001f);
    out = ak_pid_update(&pid, 1.0f, 0.0f, 0.001f);
    expect("pid derivative ignores setpoint steps", fabsf(out - 1.0f) < 1e-5f);

    /* A moving measurement does produce one, with the right sign. */
    ak_pid_init(&pid, 0.0f, 0.0f, 1.0f, 0.0f, 100.0f, 0.0f);
    ak_pid_update(&pid, 0.0f, 0.0f, 0.001f);
    out = ak_pid_update(&pid, 0.0f, 0.1f, 0.001f);
    expect("pid derivative opposes the measurement's motion", out < 0.0f);

    /*
     * A wing held nose-up on the ground, armed, in angle mode.
     *
     * The angle loop is asked for zero pitch and the estimator reads 30 degrees
     * of it, so the rate setpoint it hands down is angle_kp * 0.524 = 3.14 rad/s
     * nose down, against a gyro reading of zero because somebody is holding the
     * aircraft still. These are the firmware's own defaults: rate_kp 0.25,
     * rate_ki 0.15, rate_i_limit 0.30, torque_limit 0.60.
     *
     * The proportional term alone is 0.25 * 3.14 = 0.79, which is past the
     * 0.60 output limit, so the loop is already doing everything it can before
     * the integral contributes anything at all. What the old code did under
     * that is the whole finding: it integrated anyway, to its own separate
     * limit, thirty times a second, and the aircraft was thrown with half its
     * torque authority already spent on a hand that had let go.
     *
     * Measured before the fix: integral -0.300 after one second, and still
     * -0.300 after twenty.
     */
    ak_pid_init(&pid, 0.25f, 0.15f, 0.0f, 0.30f, 0.60f, 0.0f);
    for (int i = 0; i < 1000; i++) { /* twenty seconds armed, at 50 Hz */
        out = ak_pid_update(&pid, -3.14f, 0.0f, 0.02f);
    }
    expect("an output already at its limit stores no integral to spend later",
           fabsf(pid.integral) < 1.0e-6f);
    expect("and the saturated output is the same either way", out < -0.599f);

    /* The other direction, so the check above cannot be satisfied by simply
     * never integrating. An error this loop can actually reach still moves the
     * integrator, at exactly ki * error * dt per step. */
    ak_pid_init(&pid, 0.25f, 0.15f, 0.0f, 0.30f, 0.60f, 0.0f);
    for (int i = 0; i < 100; i++) {
        out = ak_pid_update(&pid, 0.2f, 0.0f, 0.02f);
    }
    expect("a loop that is not saturated still integrates its error",
           fabsf(pid.integral - (100.0f * 0.15f * 0.2f * 0.02f)) < 1.0e-5f);
    expect("and the integral's own limit still bounds it",
           out > 0.0f && out < 0.6f);
}

static void test_estimator(void)
{
    ak_estimator_t est;
    ak_imu_sample_t imu = { .valid = 1 };

    /* Held at 20 degrees of roll with a matching accelerometer: the estimate
     * has to end up there, not at zero and not at twice it. */
    ak_estimator_init(&est, 0.5f);
    float want = ak_deg2rad(20.0f);
    for (int i = 1; i <= 3000; i++) {
        imu.accel[0] = 0.0f;
        imu.accel[1] = sinf(want);
        imu.accel[2] = cosf(want);
        imu.gyro[0] = 0.0f;
        imu.gyro[1] = 0.0f;
        imu.gyro[2] = 0.0f;
        imu.time_us = (uint32_t)i * 1000u;
        ak_estimator_update(&est, &imu, 0.001f);
    }
    expect("estimator tracks a held 20 degree roll", fabsf(est.roll - want) < 0.01f);
    expect("estimator reports converged", est.converged != 0);

    /* Accelerometer readings that are not gravity are ignored, so a hard
     * manoeuvre does not yank the attitude estimate around. */
    ak_estimator_init(&est, 0.5f);
    float before = est.roll;
    for (int i = 1; i <= 500; i++) {
        imu.accel[0] = 0.0f;
        imu.accel[1] = 3.0f; /* 3 g sideways: not gravity */
        imu.accel[2] = 0.4f;
        imu.time_us = (uint32_t)i * 1000u;
        ak_estimator_update(&est, &imu, 0.001f);
    }
    expect("estimator ignores accelerometer readings far from 1 g",
           fabsf(est.roll - before) < 0.01f);

    /*
     * Yaw from the ground track. This is what makes a magnetometer-less
     * aircraft able to hold a position: the estimate starts at whatever
     * direction the aircraft happened to be pointing when it was switched on,
     * and the GPS course is the only measurement of the world frame there is.
     *
     * Four things are worth pinning: it converges, it does not move when the
     * aircraft is not moving, it takes the short way round the circle, and it
     * does not claim to be aligned before it has actually been corrected.
     */
    ak_estimator_init(&est, 0.5f);
    est.yaw = ak_deg2rad(120.0f); /* a yaw that means nothing yet */
    for (int i = 0; i < 200; i++) {
        ak_estimator_aid_heading(&est, ak_deg2rad(10.0f), 0.5f, 0.01f);
    }
    expect("a stationary aircraft does not get its yaw moved by a course",
           fabsf(est.yaw - ak_deg2rad(120.0f)) < 0.001f &&
               est.track_aligned == 0);

    for (int i = 0; i < 3000; i++) {
        ak_estimator_aid_heading(&est, ak_deg2rad(10.0f), 8.0f, 0.01f);
    }
    expect("a moving one is pulled onto the track it is making",
           fabsf(est.yaw - ak_deg2rad(10.0f)) < 0.02f && /* 1 degree, 30 s */
               est.track_aligned == 1);

    /* Across north: a course of 5 degrees and a yaw of 355 are ten degrees
     * apart, not 350, and the estimate has to move the short way. */
    ak_estimator_init(&est, 0.5f);
    est.yaw = ak_deg2rad(355.0f);
    for (int i = 0; i < 3000; i++) {
        ak_estimator_aid_heading(&est, ak_deg2rad(5.0f), 8.0f, 0.01f);
    }
    expect("and it goes round the short way across north",
           fabsf(est.yaw - ak_deg2rad(365.0f)) < 0.05f);

    /*
     * 5 Hz GPS fixes delivered to the 1 kHz flight loop: a 1-degree jitter
     * between 200 ms fixes is 5 deg/s, well under the 35 deg/s straight-leg
     * gate. Dividing the 5 Hz step by the 1 ms loop dt would inflate it 200x
     * to 1000 deg/s and prevent alignment from ever completing.
     */
    ak_estimator_init(&est, 0.5f);
    est.yaw = ak_deg2rad(20.0f);
    for (int ms = 0; ms < 4000; ms++) {
        float jitter_deg = ((ms / 200) % 2 == 0) ? 20.0f : 21.0f;
        ak_estimator_aid_heading(&est, ak_deg2rad(jitter_deg), 5.0f, 0.001f);
    }
    expect("5 Hz course jitter at 1 kHz loop rate still earns heading alignment",
           est.track_aligned == 1);

    /* A genuinely swinging course (>35 deg/s across 5 Hz fixes) still does not
     * earn alignment. */
    ak_estimator_init(&est, 0.5f);
    est.yaw = 0.0f;
    for (int ms = 0; ms < 4000; ms++) {
        float fix_course_deg = (float)(ms / 200) * 10.0f; /* 50 deg/s */
        est.yaw = ak_deg2rad(fix_course_deg);
        ak_estimator_aid_heading(&est, ak_deg2rad(fix_course_deg), 5.0f, 0.001f);
    }
    expect("a course turning faster than 35 deg/s across 5 Hz fixes does not align",
           est.track_aligned == 0);

    /* Once aligned, a quadrotor braking or turning through >30 deg for >1 s
     * keeps track_aligned instead of dropping steering mid-manoeuvre, and
     * dropping below min speed keeps alignment while resetting course span. */
    ak_estimator_init(&est, 0.5f);
    est.yaw = 0.0f;
    for (int ms = 0; ms < 2500; ms++) {
        ak_estimator_aid_heading(&est, 0.0f, 5.0f, 0.001f);
    }
    for (int ms = 0; ms < 1500; ms++) {
        est.yaw = ak_deg2rad(120.0f);
        ak_estimator_aid_heading(&est, 0.0f, 5.0f, 0.001f);
    }
    ak_estimator_aid_heading(&est, 0.0f, 0.5f, 0.001f);
    expect("an aligned heading survives a turn and hover without dropping alignment",
           est.track_aligned == 1 && est.track_have_course == 0);

    /*
     * And what the caller feeds it: the module reports motion over the
     * *ground*, and the track the aircraft made through the air is that vector
     * minus the wind. The three cases that matter are the ones the raw ground
     * track gets wrong.
     */
    {
        float speed = 0.0f;
        float course = 0.0f;

        /* Drifting with a five-metre-a-second wind, from the west, with the
         * nose anywhere: the ground vector is the wind and nothing else, so
         * there is no air track at all - which is the answer that matters,
         * because a yaw aligned to *this* is a yaw aligned to the weather. */
        ak_estimator_air_track(5000, 9000000 /* due east */, 0.0f, -5.0f,
                               &speed, &course);
        expect("drifting in wind leaves no track through the air",
               speed < 0.05f);

        /* Flying north at six metres a second through the air with five of
         * tailwind from the south: the ground vector is the two added. */
        ak_estimator_air_track(7810 /* the length of (6, 5) */, 3980000,
                               0.0f, -5.0f, &speed, &course);
        expect("flying through a crosswind reports the way the nose is going",
               fabsf(speed - 6.0f) < 0.05f && fabsf(course) < 0.02f);

        /* And with no wind at all it is the module's own vector, untouched. */
        ak_estimator_air_track(4000, 9000000, 0.0f, 0.0f, &speed, &course);
        expect("in still air the track is simply the ground track",
               fabsf(speed - 4.0f) < 0.01f &&
                   fabsf(course - 1.5707963f) < 0.01f);
    }

    /* Non-finite IMU samples, dt, and heading aid must not poison attitude,
     * low-pass gates, yaw, or fixed-wing turn compensation. */
    {
        ak_estimator_t guard;
        ak_imu_sample_t bad_imu = imu;
        float bad_acc[3] = { nanf(""), 0.0f, 1.0f };
        float inf_acc[3] = { 0.0f, INFINITY, 1.0f };

        ak_estimator_init(&guard, 0.5f);
        guard.fixed_wing = 1;
        guard.in_flight = 1;
        bad_imu.accel[0] = 0.0f;
        bad_imu.accel[1] = 0.0f;
        bad_imu.accel[2] = 1.0f;
        bad_imu.gyro[0] = 0.0f;
        bad_imu.gyro[1] = 0.0f;
        bad_imu.gyro[2] = 0.2f;
        ak_estimator_update(&guard, &bad_imu, 0.01f);
        float yaw_before = guard.yaw;
        float lp_before = guard.accel_lp[2];

        bad_imu.accel[0] = nanf("");
        ak_estimator_update(&guard, &bad_imu, 0.01f);
        bad_imu.accel[0] = 0.0f;
        bad_imu.gyro[2] = INFINITY;
        ak_estimator_update(&guard, &bad_imu, 0.01f);
        bad_imu.gyro[2] = 0.2f;
        ak_estimator_update(&guard, &bad_imu, nanf(""));
        ak_estimator_update(&guard, &bad_imu, INFINITY);
        expect("estimator ignores NaN/Inf IMU samples and dt",
               guard.yaw == yaw_before && guard.accel_lp[2] == lp_before &&
                   isfinite(guard.roll) && isfinite(guard.pitch));

        ak_estimator_aid_heading(&guard, nanf(""), 10.0f, 0.01f);
        ak_estimator_aid_heading(&guard, 1.0f, INFINITY, 0.01f);
        ak_estimator_aid_heading(&guard, 1.0f, 10.0f, nanf(""));
        ak_estimator_aid_heading(&guard, 1.0f, 10.0f, INFINITY);
        ak_estimator_update(&guard, &bad_imu, 0.01f);
        expect("heading aid ignores NaN/Inf course, speed, and dt on wing",
               fabsf(guard.yaw - yaw_before) < 0.01f &&
                   isfinite(guard.accel_lp[1]) &&
                   guard.speed_m_s != INFINITY);

        expect("innovation_deg returns 180 on NaN/Inf accel",
               ak_estimator_innovation_deg(&guard, bad_acc) == 180.0f &&
                   ak_estimator_innovation_deg(&guard, inf_acc) == 180.0f);
    }

    /*
     * Yaw is the one published angle with nothing bounding it, and it has to
     * survive being carried a long way from zero.
     *
     * A steady half-radian-a-second turn for ten minutes, which is thirty-two
     * turns and 300 radians. Nothing else is happening: the accelerometer is
     * level and still and a yaw rotation does not move gravity, so the
     * accelerometer has no yaw information to contribute and the estimate's
     * yaw is the gyro's alone. It should therefore land exactly on the angle
     * the turn covered.
     *
     * What it did instead, measured before this: 3.19 degrees out at 160 rad
     * and 174.9 at 1000 - a heading wrong by half a turn, arrived at by flying
     * straight. The cause was not precision in the accumulation, as the audit
     * that found this assumed; it was `est_resync`'s fixed tolerance falling
     * below the float's own resolution once `|yaw|` grew past it, so the
     * quaternion was rebuilt from the euler angles on every single step for a
     * caller write that never happened. See ak_estimator.c.
     */
    ak_estimator_init(&est, 0.5f);
    imu.accel[0] = 0.0f;
    imu.accel[1] = 0.0f;
    imu.accel[2] = 1.0f;
    imu.gyro[0] = 0.0f;
    imu.gyro[1] = 0.0f;
    imu.gyro[2] = 0.5f;
    for (int i = 1; i <= 300000; i++) {
        imu.time_us = (uint32_t)i * 2000u;
        ak_estimator_update(&est, &imu, 0.002f);
    }
    expect("yaw survives thirty-two turns and stays the heading it is",
           fabsf(est.yaw - 300.0f) < 0.01f);

    /* The half the tolerance exists for, so the check above cannot be met by
     * ignoring a caller's write instead of comparing to it: a yaw written
     * directly still has to reach the quaternion. With the gyro still and the
     * aircraft level, a yaw that is discarded would come back as zero. */
    ak_estimator_init(&est, 0.5f);
    imu.gyro[2] = 0.0f;
    est.yaw = ak_deg2rad(90.0f);
    ak_estimator_update(&est, &imu, 0.002f);
    expect("and a yaw a caller writes is still folded into the quaternion",
           fabsf(est.yaw - ak_deg2rad(90.0f)) < 0.01f);
}

static ak_imu_sample_t imu_at(float roll, float pitch, uint32_t time_us)
{
    ak_imu_sample_t imu;
    imu.gyro[0] = 0.0f;
    imu.gyro[1] = 0.0f;
    imu.gyro[2] = 0.0f;
    imu.accel[0] = -sinf(pitch);
    imu.accel[1] = sinf(roll);
    imu.accel[2] = cosf(roll) * cosf(pitch);
    imu.time_us = time_us;
    imu.valid = 1;
    return imu;
}

static ak_rc_input_t rc_at(float roll, float throttle, int arm, int angle_mode,
                           uint32_t time_us)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);

    ak_rc_input_t rc;
    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.channel[AK_RC_ROLL] = roll >= 0.0f
        ? (uint16_t)((float)cfg.mid + roll * (float)(cfg.max - cfg.mid))
        : (uint16_t)((float)cfg.mid + roll * (float)(cfg.mid - cfg.min));
    rc.channel[AK_RC_THROTTLE] =
        (uint16_t)((float)cfg.min + throttle * (float)(cfg.max - cfg.min));
    rc.channel[AK_RC_ARM] = (uint16_t)(arm ? cfg.max : cfg.min);
    rc.channel[AK_RC_MODE] = (uint16_t)(angle_mode ? cfg.max : cfg.min);
    rc.last_update_ms = time_us / 1000u;
    rc.valid = 1;
    return rc;
}

/*
 * The gyro chain, and the cutoff in each stage's name.
 *
 * `gyro_lpf1_static_hz` and `gyro_lpf2_static_hz` are two first-order low
 * passes in series on the gyro, applied once per *sample* at the loop's own
 * period, before the estimator and the three rate loops see a rate. It was once
 * per integration piece, and that was wrong in a way this file's sibling in
 * oracle/test_timing.c caught: a piece is the estimator's step, not a
 * filter interval, so a long gap re-tuned the chain to the piece size. Each
 * stage's -3 dB is the frequency its own parameter names; the *composite* is
 * sharper, which is what
 * two sections in series are for and is also what the reference's two
 * separately-named filters mean. Nothing here corrects for the cascade -
 * Betaflight does not, and a correction would make "500" mean a different
 * frequency in this firmware than in the one the number came from.
 *
 * What is checked here is that the parameter means the frequency it names,
 * which is the property the *previous* single coefficient did not have: the
 * first version of `ak_lpf_alpha` was `w*dt/(1+w*dt)`, and at a kilohertz loop
 * that put a "250 Hz" filter's -3 dB at 163 Hz. The check drives the loop with
 * a sine and reads `flight->gyro`, so it measures the filter through the code
 * that uses it rather than the arithmetic beside it.
 */
/*
 * The gain the chain has at `hz`, measured by correlating the loop's own output
 * against the sine the loop was driven with.
 *
 * Peak picking cannot do this job, and getting that wrong is worth recording
 * because it cost a session. At a kilohertz loop a 250 Hz sine is four samples
 * per cycle, and a filter's phase shift moves every one of those samples off
 * the peak: the output of a *perfect* 250 Hz section - the two-point average
 * `0.5*x[n] + 0.5*x[n-1]` the arithmetic gives at that cutoff - samples as
 * 0.5, 0.5, -0.5, -0.5, whose peak is 0.5 rather than the 0.7071 its magnitude
 * response actually has, because 0.7071*cos(45 degrees) is 0.5. A peak-picking
 * test therefore reads a correct filter as a wrong one, and would read a filter
 * with the wrong *phase* as a filter with the wrong gain.
 *
 * The two correlations read amplitude and phase together, so neither can be
 * mistaken for the other. The measurement window is a whole number of cycles -
 * `hz` even, 1500 samples at a millisecond each - so the sums are exact rather
 * than leaked, and no windowing is needed.
 */
static float gyro_response(float hz, float lpf1_hz, float lpf2_hz)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    /* The bounds are pinned equal to the static value so that the chain is a
     * fixed filter whatever the throttle is: this measures the stages, and a
     * cutoff that moved with the stick would measure the curve as well. */
    flight.cfg.gyro_lpf1_static_hz = lpf1_hz;
    flight.cfg.gyro_lpf1_dyn_min_hz = lpf1_hz;
    flight.cfg.gyro_lpf1_dyn_max_hz = lpf1_hz;
    flight.cfg.gyro_lpf2_static_hz = lpf2_hz;

    /* The loop's period in seconds. The samples are stamped a millisecond
     * apart below, so this stays a millisecond whatever the core counts in -
     * it is the phase increment of the test's own sine. */
    const float dt = 1.0f / 1000.0f;
    const float w = 6.283185307f * hz * dt;
    const int settle = 500;
    const int total = 2000;
    float sum_c = 0.0f;
    float sum_s = 0.0f;
    uint32_t t = 0;

    for (int i = 0; i < total; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        /* One rad/s of sine, so the amplitude that comes back *is* the gain. */
        const float x = sinf(w * (float)i);
        imu.gyro[0] = x;
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        if (i >= settle) {
            float y = flight.gyro[0];
            sum_c += y * cosf(w * (float)i);
            sum_s += y * sinf(w * (float)i);
        }
    }

    const float n = (float)(total - settle);
    /* A unit-amplitude sine correlates to n/2 in each quadrature. */
    return 2.0f * sqrtf(sum_c * sum_c + sum_s * sum_s) / n;
}

static void test_the_gyro_filter(void)
{
    /* One stage at a time, first: with the second off, the first stage's own
     * -3 dB is the frequency it names. This is the claim the parameter's name
     * makes, and the one the *previous* single coefficient did not have - the
     * first version of `ak_lpf_alpha` was `w*dt/(1+w*dt)`, and at a kilohertz
     * loop that put a "250 Hz" filter's -3 dB at 163 Hz. */
    expect("a slow oscillation goes through one stage unharmed",
           gyro_response(20.0f, 250.0f, 0.0f) > 0.95f);
    expect("its -3 dB point is the frequency the parameter names",
           fabsf(gyro_response(250.0f, 250.0f, 0.0f) - 0.7071f) < 0.02f);
    expect("and a rate the gyro's noise lives at is attenuated",
           gyro_response(400.0f, 250.0f, 0.0f) < 0.5f);
    /* Monotone, so the section is a low pass and not something that happens to
     * pass one frequency. */
    expect("and it attenuates more the higher the rate goes",
           gyro_response(400.0f, 250.0f, 0.0f) <
               gyro_response(250.0f, 250.0f, 0.0f));

    /*
     * Then both stages, which is the shape the defaults fly, and the check
     * that matters most: what the two of them do together is what each does
     * alone, multiplied.
     *
     * That is worth measuring rather than asserting an expected number,
     * because it is the statement that the chain really is two independent
     * sections in series - the same shape the reference's two separately-named
     * filters have, and the one a reader will assume. It fails loudly if a
     * section is applied twice per sample, if the two sections turn out to be
     * one filter built twice, or if the second section's coefficients were
     * built for the first's cutoff: each of those leaves the single-stage
     * measurements above correct and breaks the product here. The frequencies
     * are all below Nyquist and an even number of half-cycles per window, so
     * the test's own sine is not degenerate; 500 Hz and 1 kHz are exactly
     * Nyquist at this loop rate and their sine is identically zero, which is
     * how the first version of this check came to measure nothing at all.
     */
    {
        const float freqs[] = { 100.0f, 250.0f, 400.0f };

        for (unsigned i = 0; i < sizeof freqs / sizeof freqs[0]; i++) {
            const float f = freqs[i];
            const float first = gyro_response(f, 250.0f, 0.0f);
            const float second = gyro_response(f, 0.0f, 500.0f);
            const float both = gyro_response(f, 250.0f, 500.0f);
            char msg[96];

            snprintf(msg, sizeof msg,
                     "the two sections in series multiply at %.0f Hz "
                     "(%.4f * %.4f vs %.4f)", (double)f, (double)first,
                     (double)second, (double)both);
            expect(msg, fabsf(both - first * second) < 0.02f);
        }
    }

    /* And with the parameters at zero it is the identity - sample for sample,
     * not "about right": a disabled filter that still smoothed would be a
     * filter nobody could switch off. */
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.gyro_lpf1_static_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_min_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_max_hz = 0.0f;
    flight.cfg.gyro_lpf2_static_hz = 0.0f;
    /* One priming step, because the first sample a loop ever sees has no
     * predecessor: the plan gives it no interval to integrate over, so the
     * filter does not run on it and there is nothing yet to be identical to.
     * The claim below is about the filter, not about the first call. */
    {
        ak_imu_sample_t first = imu_at(0.0f, 0.0f, 0u);
        ak_rc_input_t rc0 = rc_at(0.0f, 0.0f, 0, 1, 0u);
        ak_flight_step(&flight, &first, &rc0, 0u, (0u) / 1000u);
    }
    int identical = 1;
    for (int i = 1; i <= 20; i++) {
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, (uint32_t)i * 1000u);
        imu.gyro[0] = 0.1f * (float)i;
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, (uint32_t)i * 1000u);
        ak_flight_step(&flight, &imu, &rc, (uint32_t)i * 1000u, (uint32_t)i);
        if (flight.gyro[0] != imu.gyro[0]) {
            identical = 0;
        }
    }
    expect("while the filter is the identity when the parameter is zero",
           identical);

    /*
     * And what the chains are actually given at a loop rate the configuration
     * does not fit.
     *
     * The library clamps a first-order cutoff to a quarter of the sample rate,
     * and until phase 2.2 nothing in the firmware read the answer. Roadmap 2.2
     * is what made that matter: two of the default cutoffs are 500 Hz, which
     * needs a loop at 2 kHz or faster, and the two rates this tree runs at are
     * both below it - a kilohertz on the simulator, 1600 Hz over `pid_denom` 1
     * on the F405. A parameter that names a number the aircraft is not using is
     * a document describing another aircraft, so the flight core answers the
     * question and `main.c` prints the answer at boot. These checks are the
     * query half.
     *
     * The two loop rates are the two the firmware has, and the numbers are the
     * ones the boot sentence reads out: two cutoffs at 250 on the simulator,
     * two at 400 on the F405.
     */
    {
        static const struct {
            uint32_t period_us;
            unsigned count;
            float applied;
        } rates[] = { { 1000u, 3u, 250.0f }, { 625u, 2u, 400.0f } };

        for (unsigned r = 0; r < sizeof rates / sizeof rates[0]; r++) {
            ak_flight_t loop;
            ak_flight_filter_clamp_t clamps[AK_FLIGHT_FILTER_CLAMP_MAX];
            char msg[160];

            flight_with_outputs(&loop, &ak_mixer_quad_x);
            ak_flight_set_loop_period_us(&loop, rates[r].period_us);

            const unsigned n = ak_flight_filter_clamps(
                &loop, clamps, AK_FLIGHT_FILTER_CLAMP_MAX);

            snprintf(msg, sizeof msg,
                     "a %u us loop cannot give the 500 Hz defaults, and says "
                     "so (%u of them)", rates[r].period_us, n);
            expect(msg, n == rates[r].count);

            /* Named, not merely counted: the sentence this feeds is about
             * parameters, and a count with the wrong names under it would be
             * worse than no sentence at all. Both of the 500s are in the set at
             * both rates; the 250 is in it only at a kilohertz, and for a
             * reason worth writing down rather than rounding away. */
            int saw_500 = 0, saw_min = 0;
            for (unsigned i = 0; i < n && i < AK_FLIGHT_FILTER_CLAMP_MAX; i++) {
                saw_500 += strcmp(clamps[i].name, "gyro_lpf1_dyn_max_hz") == 0;
                saw_500 += strcmp(clamps[i].name, "gyro_lpf2_static_hz") == 0;
                saw_min += strcmp(clamps[i].name, "gyro_lpf1_dyn_min_hz") == 0;
                if (clamps[i].requested_hz == 500.0f &&
                    fabsf(clamps[i].applied_hz - rates[r].applied) > 1e-3f) {
                    snprintf(msg, sizeof msg,
                             "%s at %u us is given %.3f Hz, not the %.0f the "
                             "rate allows", clamps[i].name, rates[r].period_us,
                             (double)clamps[i].applied_hz,
                             (double)rates[r].applied);
                    expect(msg, 0);
                }
            }
            snprintf(msg, sizeof msg,
                     "and the 500 Hz defaults are the ones it names at %u us",
                     rates[r].period_us);
            expect(msg, saw_500 == 2);
            snprintf(msg, sizeof msg,
                     "250 Hz is on the ceiling at %u us, and only there", rates[r].period_us);
            expect(msg, saw_min == (rates[r].period_us == 1000u ? 1 : 0));

            /*
             * The third entry at a kilohertz is the interesting one and the
             * reason the console and the library answer differently.
             *
             * `gyro_lpf1_dyn_min_hz` asks for 250 and a millisecond loop's
             * ceiling is `0.25f / 0.001f`, which in single precision is a shade
             * *under* 250 - so the comparison is true, the library is right to
             * say it clamped, and what it clamped to is 250 to six decimal
             * places. The library's answer is exact and belongs to the library.
             * The sentence is a different question - is this parameter the
             * number it names, as anyone reading the console could check - and
             * `main.c` answers that one by rendering both ends the way it will
             * print them and dropping the pairs that come out identical. So
             * this test asserts the move is real and sub-visible at the same
             * time, and if the library ever starts reporting 250 as touched
             * when it is not, or the print precision changes, one of the two
             * assertions below fails.
             */
            if (rates[r].period_us == 1000u) {
                int found_min = -1;
                for (unsigned i = 0; i < n && i < AK_FLIGHT_FILTER_CLAMP_MAX; i++) {
                    if (strcmp(clamps[i].name, "gyro_lpf1_dyn_min_hz") == 0) {
                        found_min = (int)i;
                    }
                }
                expect("and the move it reports for 250 Hz is under a "
                       "thousandth of a hertz, which is why no console line "
                       "is printed for it",
                       found_min >= 0 &&
                       fabsf(clamps[found_min].applied_hz - 250.0f) < 1e-3f &&
                       clamps[found_min].applied_hz != 250.0f);
            }

            /* The static form is reported instead of the pair when a stage is
             * not running the dynamic rule, which is `ak_flight_chain_cutoff`'s
             * own rule and the thing that makes the names in the sentence names
             * of parameters somebody can find in the table. */
            ak_flight_config_t *c = &loop.cfg;
            c->gyro_lpf1_dyn_min_hz = 0.0f;
            c->gyro_lpf1_dyn_max_hz = 0.0f;
            c->gyro_lpf1_static_hz = 500.0f;
            const unsigned n2 = ak_flight_filter_clamps(
                &loop, clamps, AK_FLIGHT_FILTER_CLAMP_MAX);
            int saw_static = 0, saw_pair = 0;
            for (unsigned i = 0; i < n2 && i < AK_FLIGHT_FILTER_CLAMP_MAX; i++) {
                saw_static += strcmp(clamps[i].name, "gyro_lpf1_static_hz") == 0;
                saw_pair += strcmp(clamps[i].name, "gyro_lpf1_dyn_max_hz") == 0;
            }
            expect("a stage on its static cutoff is reported under the static "
                   "name, so the sentence names a parameter that is in charge",
                   saw_static == 1 && saw_pair == 0);

            /* A loop fast enough for the whole configuration reports nothing,
             * which is the ordinary answer and the one a caller prints no line
             * for. The ceiling is a quarter of the rate, so a 500 Hz cutoff
             * needs the loop at or under 500 us to survive untouched. */
            ak_flight_set_loop_period_us(&loop, 250u);
            expect("and a loop fast enough for the configuration reports "
                   "nothing at all",
                   ak_flight_filter_clamps(&loop, clamps,
                                           AK_FLIGHT_FILTER_CLAMP_MAX) == 0u);

            /* The count is what was *found*, not what was written: a caller
             * whose array is too small is told so rather than handed a short
             * list that reads like a complete one, which is how
             * `ak_params_overflow` answers the same question about the
             * parameter table. */
            /* Rebuilt rather than restored field by field: the check above
             * edited three parameters, and a test that puts them back by hand
             * is a test that quietly stops matching the defaults the moment
             * they move. */
            flight_with_outputs(&loop, &ak_mixer_quad_x);
            ak_flight_set_loop_period_us(&loop, rates[r].period_us);
            expect("a caller with no room is told how many there were",
                   ak_flight_filter_clamps(&loop, NULL, 0u) == rates[r].count &&
                   ak_flight_filter_clamps(&loop, clamps, 1u) == rates[r].count);
        }
    }
}

/* One parameter out of a table by name, or null. */
static const ak_param_t *param_named(const ak_param_t *items, unsigned n,
                                     const char *name)
{
    for (unsigned i = 0; i < n; i++) {
        if (strcmp(items[i].name, name) == 0) {
            return &items[i];
        }
    }
    return NULL;
}

/*
 * Drive the slow tier the way `task_dyn_notch` in main.c does.
 *
 * `ak_flight_step` pushes samples and never transforms them, and that is not
 * an omission: the transform is hundreds of trig calls and the loop-rate path
 * cannot carry it, which is the whole reason the notch has two halves running
 * at two rates. So a test that wants a notch to appear has to run the slow
 * task, exactly as the board's scheduler does - and doing it here rather than
 * teaching the core to transform keeps the split visible in the test as well
 * as in the firmware.
 */
static void run_the_notch_task(ak_flight_t *flight, uint32_t now_us)
{
    (void)ak_dyn_notch_update(&flight->dyn_notch, now_us);
}

/*
 * The dynamic notch at the level the aircraft sees it: the four parameters
 * that configure it, the four states its report can be in, and the one
 * property of the wiring that a measurement can actually catch.
 *
 * The transform, the floor and the tracking are tested in
 * tests/test_dyn_notch.c against a module driven directly. What is this file's
 * to check is the seam: whether the flight core registers those parameters
 * with the ranges it claims, whether it reports the module's state honestly at
 * each loop rate, and whether the module is handed the *raw* gyro.
 */
static void test_the_dynamic_notch(void)
{
    /* --- the four parameters ------------------------------------------- */
    {
        ak_param_t items[AK_PARAMS_MAX];
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        const unsigned n = ak_flight_param_table(&flight, items, AK_PARAMS_MAX);

        expect("the notch's table is as long as the constant beside it says",
               n == AK_FLIGHT_PARAM_COUNT);

        const ak_param_t *count = param_named(items, n, "dyn_notch_count");
        const ak_param_t *q     = param_named(items, n, "dyn_notch_q");
        const ak_param_t *lo    = param_named(items, n, "dyn_notch_min_hz");
        const ak_param_t *hi    = param_named(items, n, "dyn_notch_max_hz");

        expect("the notch's four tunables are all in the table",
               count != NULL && q != NULL && lo != NULL && hi != NULL);

        /* The names are the reference's, and so are the units and the
         * defaults: a number copied out of a Betaflight dump has to mean the
         * same thing here, which is the whole argument for Q in hundredths
         * (decision 11 in ak_dyn_notch.h). */
        expect("dyn_notch_count is a whole number of notches, 0 to 5",
               count && count->type == AK_PARAM_U32 && count->min.u == 0u &&
                   count->max.u == (uint32_t)AK_DYN_NOTCH_COUNT_MAX);
        expect("and it defaults to three, the reference's own default",
               count && count->def.u == 3u);
        expect("dyn_notch_q is in hundredths, 100 to 1000",
               q && q->type == AK_PARAM_FLOAT && q->min.f == 1.0f &&
                   q->max.f == 1000.0f);
        expect("and it defaults to 300, which is Q 3",
               q && q->def.f == 300.0f);
        expect("the search band defaults to the reference's 100-600 Hz",
               lo && hi && lo->def.f == AK_DYN_NOTCH_MIN_HZ_DEFAULT &&
                   hi->def.f == AK_DYN_NOTCH_MAX_HZ_DEFAULT);
        expect("and both bounds are refused outside what the module can use",
               lo && hi && lo->min.f == 20.0f && lo->max.f == 250.0f &&
                   hi->min.f == 200.0f && hi->max.f == 1000.0f);
        expect("all four are filed under rates, where a person would look",
               count && q && lo && hi &&
                   count->group == AK_PARAM_GROUP_RATES &&
                   q->group == AK_PARAM_GROUP_RATES &&
                   lo->group == AK_PARAM_GROUP_RATES &&
                   hi->group == AK_PARAM_GROUP_RATES);
    }

    /* --- what the report says, in each of its four states -------------- */
    {
        ak_flight_t flight;
        ak_flight_notch_report_t r;

        flight_with_outputs(&flight, &ak_mixer_quad_x);

        /*
         * The state every board in this tree boots in, and the reason the
         * report exists at all: a 1 kHz loop, `dyn_notch_count` at 3, and
         * nothing notched. A console that could only print the count would
         * describe an aircraft that does not exist.
         */
        ak_flight_dyn_notch_report(&flight, &r);
        expect("at the boot loop the notch names the loop as what stops it",
               r.off == AK_DYN_NOTCH_OFF_RATE);
        expect("and still says how many were asked for", r.asked == 3u);
        expect("and which band it would have searched",
               r.min_hz == AK_DYN_NOTCH_MIN_HZ_DEFAULT &&
                   r.max_hz == AK_DYN_NOTCH_MAX_HZ_DEFAULT);
        expect("and that nothing is filtering",
               r.engaged[0] == 0u && r.engaged[1] == 0u && r.engaged[2] == 0u &&
                   r.measured == 0u);
        expect("and reports no analysis numbers it did not compute",
               r.fs_hz == 0.0f && r.bin_hz == 0.0f && r.decimation == 0u);

        /* An 8 kHz loop, which is what the module needs and what the
         * acceptance test in 2.3d flies at. */
        ak_flight_set_loop_period_us(&flight, 125u);
        ak_flight_dyn_notch_report(&flight, &r);
        expect("at 8 kHz it runs", r.off == AK_DYN_NOTCH_RUNNING);
        expect("and Q is reported in real units, not the parameter's",
               r.q > 2.99f && r.q < 3.01f);
        /* The module's own decimation law, read back rather than recomputed:
         * truncate the loop's Nyquist by the top of the band. */
        expect("and the analysis rate is the decimated loop rate",
               r.decimation == 6u && r.fs_hz > 1332.0f && r.fs_hz < 1334.0f);
        expect("and a bin is a 64th of that",
               r.bin_hz > 20.8f && r.bin_hz < 20.9f);
        expect("and it has still measured nothing, because nothing has run",
               r.measured == 0u);

        /* Count zero is the caller's refusal, not the module's: the module
         * clamps a zero up to one, so only the configuration can mean "no
         * notches". */
        flight.cfg.dyn_notch_count = 0u;
        ak_flight_dyn_notch_report(&flight, &r);
        expect("a count of zero is reported as the configuration's own doing",
               r.off == AK_DYN_NOTCH_OFF_COUNT && r.asked == 0u);

        /* And a crossed band, which is refused in terms of the two numbers
         * that crossed - which is why both are reported even in a refusal. */
        flight.cfg.dyn_notch_count = 3u;
        flight.cfg.dyn_notch_min_hz = 250.0f;
        flight.cfg.dyn_notch_max_hz = 200.0f;
        ak_flight_dyn_notch_report(&flight, &r);
        expect("a band with no width is refused, and the band is named",
               r.off == AK_DYN_NOTCH_OFF_BAND && r.min_hz == 250.0f &&
                   r.max_hz == 200.0f);
    }

    /*
     * --- the wiring: the module is handed the raw gyro --------------------
     *
     * This is the only part of the chain's order a measurement can catch, and
     * it is worth catching because the two are not interchangeable: a notch
     * whose centre is searched for in its own output chases its own tail, and
     * one sitting on a resonance would remove the peak that put it there.
     *
     * So the chain is set to crush a 450 Hz tone - two first-order sections at
     * 100 Hz leave about a twentieth of it - and the tone is fed in raw. What
     * lands in the module's own window is the tone; what comes out of the
     * chain is nearly nothing. The numbers are printed rather than only
     * compared, because "nearly nothing" is exactly the kind of claim that
     * wants a measurement next to it.
     *
     * The *order* of the notch and the low passes is deliberately not tested.
     * It is not observable: a notch and a first-order low pass are both linear
     * and time-invariant, and two such sections in series have the same
     * steady-state response either way round. A test that claimed to prove the
     * order would be claiming a property they do not have.
     */
    {
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        ak_flight_set_loop_period_us(&flight, 125u);   /* 8 kHz: over the gate */

        flight.cfg.gyro_lpf1_static_hz = 100.0f;
        flight.cfg.gyro_lpf1_dyn_min_hz = 100.0f;
        flight.cfg.gyro_lpf1_dyn_max_hz = 100.0f;
        flight.cfg.gyro_lpf2_static_hz = 100.0f;

        /* 450 Hz at an 8 kHz loop, so the phase step is a float constant
         * rather than a double expression the flight core may not use. */
        const float w = 6.283185307f * 450.0f * 0.000125f;
        uint32_t t = 0;
        float in_window = 0.0f;
        float out_of_chain = 0.0f;

        for (int i = 0; i < 6000; i++) {
            t += 125u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            imu.gyro[0] = sinf(w * (float)i);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

            /* The task's own period, 5 ms - see AK_DYN_NOTCH_PERIOD_US. */
            if ((i % 40) == 0) {
                run_the_notch_task(&flight, t);
            }

            /* What the module has been handed, scanned as it fills: a window
             * is consumed by a transform, so it is never all present at the
             * end of the run. */
            for (uint16_t k = 0; k < flight.dyn_notch.fill[0]; k++) {
                const float v = fabsf(flight.dyn_notch.buf[0][k]);
                if (v > in_window) {
                    in_window = v;
                }
            }
            /* Past the first window, so this is the chain with the notch in
             * place rather than the chain before it engaged. */
            if (i > 2000) {
                const float v = fabsf(flight.gyro[0]);
                if (v > out_of_chain) {
                    out_of_chain = v;
                }
            }
        }

        char msg[128];
        snprintf(msg, sizeof msg,
                 "the notch measures the raw gyro: %.2f reached its window, "
                 "%.3f left the chain", (double)in_window,
                 (double)out_of_chain);
        expect(msg, in_window > 0.6f && out_of_chain < 0.2f);

        ak_flight_notch_report_t r;
        ak_flight_dyn_notch_report(&flight, &r);
        expect("and a real measurement engaged a notch on that axis",
               r.measured == 1u && r.engaged[0] >= 1u);
        expect("while the axes nothing was fed stayed unfiltered",
               r.engaged[1] == 0u && r.engaged[2] == 0u);
    }

    /*
     * --- and at the boot rate it is a parameter that changes nothing ------
     *
     * Every board here boots at 1 kHz, `dyn_notch_count` defaults to 3, and
     * 1 kHz is under the module's gate. The check is not that the report says
     * so - it does, above - but that the aircraft is identical with the
     * parameter at 3 and at 0, sample for sample. A parameter that changes
     * nothing at the rate the aircraft is actually flying is one nobody has to
     * think about; one that quietly did something would be the opposite.
     */
    {
        ak_flight_t three;
        ak_flight_t none;
        flight_with_outputs(&three, &ak_mixer_quad_x);
        flight_with_outputs(&none, &ak_mixer_quad_x);
        none.cfg.dyn_notch_count = 0u;

        const float w = 6.283185307f * 200.0f * 0.001f;
        uint32_t t = 0;
        int identical = 1;

        for (int i = 0; i < 500; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            imu.gyro[0] = sinf(w * (float)i);
            imu.gyro[1] = imu.gyro[0];
            ak_rc_input_t rc = rc_at(0.0f, 0.3f, 1, 0, t);
            ak_flight_step(&three, &imu, &rc, t, t / 1000u);
            ak_flight_step(&none, &imu, &rc, t, t / 1000u);
            if (three.gyro[0] != none.gyro[0] ||
                three.gyro[1] != none.gyro[1]) {
                identical = 0;
            }
        }
        expect("at the boot rate, three notches and none fly the same "
               "aircraft", identical);
    }
}

/* What the gyro chain did to one frequency: how much of it survived, and how
 * far behind the input it came out. */
typedef struct {
    float gain;
    float delay_ms;
} resp_t;

/* One frequency's gain and delay, out of the quadrature sums a correlation
 * leaves behind.
 *
 * A unit sine correlates to `n/2` in each quadrature, and the output is
 * `A*sin(w*i + phi)`, so the sine sum is `A*cos(phi)*n/2` and the cosine sum
 * `A*sin(phi)*n/2`: the gain is their hypotenuse and the phase their atan2, and
 * neither can be mistaken for the other. The phase is a lag, and a lag at a
 * known frequency is a delay.
 *
 * It is a function because there are now two tests that take this measurement -
 * 2.3's, of the chain, and 2.4's, of the log - and a second copy of this
 * arithmetic is a second answer to "how far behind did it come out".
 */
static resp_t resp_of(float cs, float ss, float w, float dt, float n)
{
    const float qs = 2.0f * ss / n;   /* A cos(phi) */
    const float qc = 2.0f * cs / n;   /* A sin(phi) */
    const float phi = atan2f(qc, qs);

    resp_t out;
    out.gain = sqrtf(qs * qs + qc * qc);
    out.delay_ms = (-phi / (6.283185307f * w / dt)) * 1000.0f;
    return out;
}

/*
 * The chain's response at three frequencies at once, with the aircraft
 * vibrating the way the acceptance criterion says: a 200 Hz and a 450 Hz tone
 * standing in for what the motors put into the frame, and a 20 Hz tone as the
 * probe for what the aircraft's own motion loses.
 *
 * One run measures all three because the correlation window is a whole number
 * of cycles of every one of them - 6000 samples at 2 kHz is 3 s, which is 60
 * cycles at 20 Hz, 600 at 200 and 1350 at 450 - so each term integrates the
 * other two to nothing rather than having to be filtered out first. A window
 * that is not a whole number of cycles leaks one tone into the others'
 * measurements, which is how a phase measurement comes out wrong without
 * looking wrong.
 *
 * `notch_count` is the whole of the difference between the two runs a caller
 * compares: with it at 0 the module is a wire and the numbers describe the
 * low-pass chain alone. That matters, because the two first-order sections are
 * also low passes and would take their own share out of a 450 Hz tone - so
 * "the notch removed 20 dB" would otherwise be a sentence about three filters
 * with the middle one left unnamed. Here the low-pass chain is switched off
 * entirely and the notch bank is the only thing in the signal's way.
 *
 * The measurement is a steady state, and the acceptance criterion asks for one
 * "on a rate step". A step has no phase, so what the criterion can actually
 * pin down is the small-signal delay the notches add to the gyro the rate loop
 * is already flying on; the loop is driven with a real roll command so the
 * signal it is measuring is the one the loop sees.
 */
static void chain_vibration(uint8_t notch_count, resp_t *at20, resp_t *at200,
                            resp_t *at450)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    ak_flight_set_loop_period_us(&flight, 500u);   /* 2 kHz */

    flight.cfg.gyro_lpf1_static_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_min_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_max_hz = 0.0f;
    flight.cfg.gyro_lpf2_static_hz = 0.0f;

    flight.cfg.dyn_notch_count  = (uint32_t)notch_count;
    flight.cfg.dyn_notch_min_hz = 100.0f;
    /* Under a quarter of the loop rate, which is as high as a biquad notch can
     * be built here - 450 Hz is what the acceptance case wants notched and it
     * has to be representable for the measurement to mean anything. */
    flight.cfg.dyn_notch_max_hz = 500.0f;

    /* The loop's own interval, as a float constant rather than a division. */
    const float dt   = 0.0005f;
    const float w20  = 6.283185307f * 20.0f * dt;
    const float w200 = 6.283185307f * 200.0f * dt;
    const float w450 = 6.283185307f * 450.0f * dt;

    const int total  = 8000;   /* four seconds at 2 kHz */
    const int settle = 2000;   /* a second, so the tracker has certainly locked */

    float c20 = 0.0f, s20 = 0.0f;
    float c200 = 0.0f, s200 = 0.0f;
    float c450 = 0.0f, s450 = 0.0f;
    uint32_t t = 0;

    for (int i = 0; i < total; i++) {
        t += 500u;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        /* The aircraft's own motion and the frame's vibration, in one signal,
         * which is what the gyro actually carries. */
        imu.gyro[0] = sinf(w20 * (float)i) + sinf(w200 * (float)i) +
                      sinf(w450 * (float)i);
        ak_rc_input_t rc = rc_at(0.0f, 0.3f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        /* The slow tier's own period - see AK_DYN_NOTCH_PERIOD_US. */
        if ((i % 10) == 0) {
            run_the_notch_task(&flight, t);
        }

        if (i >= settle) {
            const float y = flight.gyro[0];
            const float fi = (float)i;
            c20  += y * cosf(w20 * fi);   s20  += y * sinf(w20 * fi);
            c200 += y * cosf(w200 * fi);  s200 += y * sinf(w200 * fi);
            c450 += y * cosf(w450 * fi);  s450 += y * sinf(w450 * fi);
        }
    }

    const float n = (float)(total - settle);
    *at20  = resp_of(c20,  s20,  w20,  dt, n);
    *at200 = resp_of(c200, s200, w200, dt, n);
    *at450 = resp_of(c450, s450, w450, dt, n);
}

/*
 * Roadmap 2.3's acceptance test: the vibration the roadmap names, the
 * attenuation it asks for, and the delay ceiling it sets.
 *
 * Both halves are measured, not argued. The attenuation is the two runs'
 * difference, so it is the notch bank's own contribution and not the chain's;
 * the delay is the same difference at a frequency well below the notches, so
 * it is what the bank costs the aircraft's own motion rather than what it
 * costs the vibration.
 */
static void test_the_notch_acceptance(void)
{
    resp_t off20, off200, off450;
    resp_t on20, on200, on450;

    chain_vibration(0u, &off20, &off200, &off450);
    chain_vibration(3u, &on20, &on200, &on450);

    /* With the bank off the chain is a wire, which is the control: a chain
     * that had already removed the 450 Hz tone would make the number below a
     * claim about two things. */
    expect("with the bank off, the chain passes the vibration through",
           off200.gain > 0.97f && off450.gain > 0.97f);

    char msg[144];
    const float db200 = 20.0f * log10f(off200.gain / on200.gain);
    const float db450 = 20.0f * log10f(off450.gain / on450.gain);

    snprintf(msg, sizeof msg,
             "the bank takes 200 Hz down %.1f dB and 450 Hz down %.1f dB",
             (double)db200, (double)db450);
    expect(msg, db200 >= 20.0f && db450 >= 20.0f);

    /* And the other half: what that costs the motion the aircraft is trying to
     * control. 2 ms at 20 Hz is 14 degrees of phase - the criterion is a
     * ceiling on how far the notches may drag the control loop behind. */
    const float added_ms = on20.delay_ms - off20.delay_ms;

    snprintf(msg, sizeof msg,
             "and it delays a 20 Hz signal by %.3f ms (%.2f degrees)",
             (double)added_ms, (double)(-added_ms * 0.001f * 20.0f * 360.0f));
    expect(msg, added_ms < 2.0f);

    /* A notch that shifted the whole band would pass both numbers above; this
     * is the check that it is a notch and not a low pass. */
    expect("while the frequency it was told to leave alone keeps its gain",
           on20.gain > 0.95f);
}

/*
 * Roadmap 2.4's acceptance test, and it is 2.3's vibration with one thing
 * changed: nothing below reads `flight.gyro`. The attenuation and the delay are
 * measured out of the log records - the driver's reading and the chain's output,
 * side by side in one record, which is what a person reading a blackbox has.
 *
 * That difference is the whole milestone. A record that shows the vibration
 * without showing what was done about it cannot distinguish a working filter
 * from a quiet airframe, and the reason to put both columns in the record is
 * that the judgement can then be made from the file, afterwards, by somebody who
 * was not there. So this test builds the record the way the logging path builds
 * it - through ak_flight_log_gyro and ak_flight_log_notch, the firmware's own
 * arithmetic rather than a copy of it - sends it through the wire encoder and
 * decoder the log is read through, and correlates the two columns of the
 * *decoded* record. What it measures is the record's claim, not the chain's.
 *
 * The signals and the window are 2.3's, deliberately: the same 200 Hz and
 * 450 Hz tones and the same 20 Hz probe over the same 6000 samples, which is a
 * whole number of cycles of all three. Two milestones, one measurement, two
 * places it is taken from - that is what makes the pair comparable rather than
 * merely similar.
 */
/*
 * The receiver decode at its edges, each of which was a
 * plausible-looking number for a reading the code had not expected.
 */
static void test_rc_decode_edges(void)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);
    ak_rc_input_t rc;
    ak_rc_command_t cmd;

    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.valid = 1;
    rc.last_update_ms = 0;

    /* A throttle reading *below* rc_min - a radio set past 100 % travel, or a
     * raised rc_min - is the bottom of the stick. The unsigned subtraction
     * made it four billion counts, which clamped to full throttle. */
    rc.channel[AK_RC_THROTTLE] = (uint16_t)(cfg.min - 1u);
    ak_rc_decode(&rc, &cfg, &cmd);
    expect("a throttle one count below rc_min is zero, not full",
           cmd.throttle == 0.0f);
    rc.channel[AK_RC_THROTTLE] = 1u;
    ak_rc_decode(&rc, &cfg, &cmd);
    expect("and so is one count above nothing at all", cmd.throttle == 0.0f);

    /* Stick forward is the *high* count on a transmitter (EdgeTX, ELRS, the
     * custom radio), and forward is nose down: a negative pitch here. */
    rc.channel[AK_RC_THROTTLE] = (uint16_t)cfg.min;
    rc.channel[AK_RC_PITCH] = (uint16_t)cfg.max;
    ak_rc_decode(&rc, &cfg, &cmd);
    expect("elevator stick forward (the high count) commands nose down",
           cmd.pitch < -0.99f);
    rc.channel[AK_RC_PITCH] = (uint16_t)cfg.min;
    ak_rc_decode(&rc, &cfg, &cmd);
    expect("and stick back (the low count) nose up", cmd.pitch > 0.99f);

}

/*
 * Arming wants an edge on the switch, not a level (AK_ARM_SWITCH_HELD). Two
 * ways a board armed itself without one, both found by the audit: powered up
 * with the switch on, and a return that landed and disarmed with the switch
 * still on - which re-armed half a second later.
 */
/*
 * Manual: a wing armed in rate mode, the manual switch on CH7, a gyro reading
 * whatever `gyro_roll` says. Returns the outputs after `steps` armed steps with
 * the roll stick at `stick` and the switch at `manual`.
 */
static ak_rc_input_t rc_manual(float roll, float throttle, int manual,
                               uint32_t t)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);
    ak_rc_input_t rc = rc_at(roll, throttle, 1, 0, t);
    rc.channel[6] = (uint16_t)(manual ? cfg.max : cfg.min);
    return rc;
}

static void test_manual_mode(void)
{
    {
        ak_rc_config_t cfg;
        ak_rc_default_config(&cfg);
        ak_rc_command_t cmd;
        ak_rc_input_t rc = rc_manual(0.0f, 0.0f, 1, 1000u);
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("manual: no switch by default, whatever CH7 says", cmd.manual == 0);
        cfg.manual_channel = 7u;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        int on = cmd.manual;
        rc = rc_manual(0.0f, 0.0f, 0, 1000u);
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("on CH7 it reads the switch, high on and low off",
               on == 1 && cmd.manual == 0);
        rc = rc_manual(0.0f, 0.0f, 1, 1000u);
        cfg.manual_channel = cfg.arm_channel;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        int on_arm = cmd.manual;
        cfg.manual_channel = cfg.mode_channel;
        rc.channel[cfg.mode_channel - 1u] = (uint16_t)cfg.max;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("and refuses a channel the arm or mode switch is on",
               on_arm == 0 && cmd.manual == 0);
        cfg.manual_channel = 3u;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("or a stick channel", cmd.manual == 0);
    }

    /* The wing, flown: stabilised first with the gyro reading a roll the
     * stick did not ask for, then manual with the gyro spinning hard. */
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing);
    flight.airframe = 1u;
    flight.rc_cfg.manual_channel = 7u;
    ak_flight_apply_config(&flight);
    uint32_t t = 0;
    for (int i = 0; i < 1000; i++) {
        t += 1000u;
        ak_rc_input_t rc = rc_manual(0.0f, i < 900 ? 0.0f : 0.5f, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = i < 900 ? 0.0f : -0.5f; /* winds the roll integral */
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    const float wound = flight.rate[0].integral;
    float servo_still[2] = { 0.0f, 0.0f }, servo_spin[2] = { 0.0f, 0.0f };
    float torque = 0.0f, setpoint = 1.0f, integral_in = 1.0f;
    ak_flight_state_t st = AK_FLIGHT_DISARMED;
    for (int k = 0; k < 2; k++) {
        ak_flight_t f = flight;
        for (int i = 0; i < 20; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_manual(0.5f, 0.5f, 1, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            imu.gyro[0] = k == 0 ? 0.0f : 3.0f;
            imu.gyro[1] = k == 0 ? 0.0f : -2.0f;
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        float *dst = k == 0 ? servo_still : servo_spin;
        dst[0] = f.out.servo[0];
        dst[1] = f.out.servo[1];
        if (k == 0) {
            torque = f.torque[0];
            setpoint = f.rate_setpoint[0];
            integral_in = f.rate[0].integral;
            st = ak_flight_state(&f);
        }
        t -= 20000u;
    }
    printf("        manual, roll stick 0.5: servos %.3f %.3f with a still "
           "gyro, %.3f %.3f with it spinning; torque %.3f; roll integral "
           "%.4f before, %.4f in manual\n", (double)servo_still[0],
           (double)servo_still[1], (double)servo_spin[0], (double)servo_spin[1],
           (double)torque, (double)wound, (double)integral_in);
    expect("in manual the roll torque is the stick times manual_rate",
           st == AK_FLIGHT_ARMED && ak_absf(torque - 0.5f) < 0.02f);
    expect("and the gyro cannot reach the surfaces: the same servos spinning",
           ak_absf(servo_still[0]) > 0.1f &&
               servo_still[0] == servo_spin[0] && servo_still[1] == servo_spin[1]);
    expect("the rate loop is held reset: no setpoint, the wound integral gone",
           ak_absf(wound) > 0.001f && setpoint == 0.0f && integral_in == 0.0f);

    {
        /* A dropped link in manual is still a failsafe: the wing circles down
         * on its own command, not on the last stick. */
        ak_flight_t f = flight;
        ak_rc_input_t rc = rc_manual(0.5f, 0.5f, 1, t);
        for (int i = 0; i < 20; i++) {
            t += 1000u;
            rc = rc_manual(0.5f, 0.5f, 1, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        for (int i = 0; i < 400; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u); /* frozen stamp */
        }
        expect("a lost link in manual still circles the wing down",
               ak_flight_state(&f) == AK_FLIGHT_DESCEND &&
                   ak_absf(f.torque[0] - 0.5f) > 0.05f);
    }
}

/*
 * The wing's link-loss descent, and taking it back. A single-motor wing
 * (airframe 7, the Feather's) armed and flying; then the receiver goes quiet
 * the way ak_sbus_feed() leaves it - `valid` still 1, `last_update_ms` frozen -
 * for `outage_ms`; then the link is good again with the roll stick at
 * `stick` from `stick_from_ms` after it returned, for `after_ms`.
 * Returns the state at the end, and when the hand-back happened (ms after the
 * link returned, or -1).
 */
typedef struct {
    ak_flight_state_t state;
    int recovered_at;
    float torque_after;
} fs_run_t;

static fs_run_t fly_descent(uint32_t recover_ms, float threshold,
                            uint32_t outage_ms, float stick, int stick_from_ms,
                            int after_ms, int flicker)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing_single);
    flight.airframe = 7u;
    flight.cfg.fs_recover_ms = recover_ms;
    flight.cfg.fs_stick_threshold = threshold;
    ak_flight_apply_config(&flight);

    fs_run_t run = { AK_FLIGHT_DISARMED, -1, 0.0f };
    uint32_t t = 0;
    for (int i = 0; i < 1500; i++) {
        t += 1000u;
        ak_rc_input_t rc = rc_at(0.0f, i < 900 ? 0.0f : 0.6f, 1, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    ak_rc_input_t frozen = rc_at(0.0f, 0.6f, 1, 0, t);
    for (uint32_t i = 0; i < outage_ms; i++) {
        t += 1000u;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &frozen, t, t / 1000u);
    }
    for (int i = 0; i < after_ms; i++) {
        t += 1000u;
        float roll = i >= stick_from_ms ? stick : 0.0f;
        ak_rc_input_t rc = rc_at(roll, 0.6f, 1, 0, t);
        if (flicker && i >= 400 && i < 700) {
            rc = frozen;          /* a second dropout, 300 ms, mid-recovery */
        } else if (flicker) {
            frozen = rc;
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        if (run.recovered_at < 0 && ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
            i > 0) {
            run.recovered_at = i;
        }
    }
    run.state = ak_flight_state(&flight);
    run.torque_after = flight.torque[0];
    return run;
}

static void test_descent_takeback(void)
{
    fs_run_t centred = fly_descent(700u, 0.10f, 300u, 0.0f, 0, 3000, 0);
    fs_run_t moved = fly_descent(700u, 0.10f, 300u, 0.3f, 0, 2000, 0);
    fs_run_t late = fly_descent(700u, 0.10f, 300u, 0.3f, 1200, 2000, 0);
    fs_run_t latched = fly_descent(0u, 0.10f, 300u, 0.3f, 0, 3000, 0);
    fs_run_t no_stick_rule = fly_descent(700u, 0.0f, 300u, 0.0f, 0, 2000, 0);
    fs_run_t small = fly_descent(700u, 0.10f, 300u, 0.05f, 0, 2000, 0);
    fs_run_t flicker = fly_descent(700u, 0.10f, 300u, 0.3f, 0, 2000, 1);
    fs_run_t ride = fly_descent(700u, 0.10f, 200u, 0.0f, 0, 500, 0);
    printf("        descent take-back, ms after the link returned: centred "
           "%d, stick 0.3 %d, stick from 1200 ms %d, fs_recover_ms 0 %d, "
           "threshold 0 %d, stick 0.05 %d, a second dropout %d\n",
           centred.recovered_at, moved.recovered_at, late.recovered_at,
           latched.recovered_at, no_stick_rule.recovered_at,
           small.recovered_at, flicker.recovered_at);

    expect("a 200 ms dropout is still ridden through, never a descent",
           ride.state == AK_FLIGHT_ARMED && ride.recovered_at == 1);
    expect("centred sticks never take a descent back, however long",
           centred.state == AK_FLIGHT_DESCEND && centred.recovered_at < 0);
    expect("moved sticks take it back once the link has been good 700 ms",
           moved.state == AK_FLIGHT_ARMED && moved.recovered_at == 700);
    expect("and the stick moved later takes it back when it moves",
           late.state == AK_FLIGHT_ARMED && late.recovered_at == 1200);
    expect("after the hand-back the pilot's stick is flying it",
           moved.torque_after > 0.05f);
    expect("fs_recover_ms 0 is the old latch: no hand-back at all",
           latched.state == AK_FLIGHT_DESCEND && latched.recovered_at < 0);
    expect("fs_stick_threshold 0 hands back on the link alone",
           no_stick_rule.state == AK_FLIGHT_ARMED &&
               no_stick_rule.recovered_at == 700);
    expect("a stick inside the threshold does not",
           small.state == AK_FLIGHT_DESCEND);
    expect("a second dropout restarts the count: 700 ms after it, not before",
           flicker.recovered_at == 700 + 700 && flicker.state == AK_FLIGHT_ARMED);

    {
        /* The arm switch still ends a descent the old way. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_elevon_wing_single);
        flight.airframe = 7u;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        for (int i = 0; i < 1500; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(0.0f, i < 900 ? 0.0f : 0.6f, 1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        ak_rc_input_t frozen = rc_at(0.0f, 0.6f, 1, 0, t);
        for (int i = 0; i < 300; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &frozen, t, t / 1000u);
        }
        int was_descending = ak_flight_state(&flight) == AK_FLIGHT_DESCEND;
        for (int i = 0; i < 50; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        expect("and the arm switch off with the throttle down still disarms it",
               was_descending && ak_flight_state(&flight) == AK_FLIGHT_DISARMED);
    }
}

static void test_arming_needs_the_switch_cycled(void)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.arm_released = 0; /* power-up, before any frame */
    uint32_t t = 0;

    for (int i = 0; i < 2000; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    ak_rc_command_t cmd = flight.cmd;
    expect("a switch already on at power-up does not arm, however long",
           ak_flight_state(&flight) == AK_FLIGHT_DISARMED);
    expect("and the arm check names it",
           ak_flight_arm_check(&flight, &cmd, 0) == AK_ARM_SWITCH_HELD);

    for (int i = 0; i < 20; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    for (int i = 0; i < 800; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("off, then on: it arms", ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    /* Landed under a navigator, the switch still on (the usual case after a
     * lost link): disarmed, and it stays disarmed. */
    flight.state = AK_FLIGHT_RTH;
    flight.landed = 1;
    t += 1000;
    {
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    flight.landed = 0;
    expect("a landing disarms it", ak_flight_state(&flight) == AK_FLIGHT_DISARMED);
    for (int i = 0; i < 2000; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("and with the switch still on it does not re-arm itself",
           ak_flight_state(&flight) == AK_FLIGHT_DISARMED);
}

/*
 * Roadmap 4.1's controller columns, read out of the record the way a person
 * tuning from a log reads them: the setpoint beside the gyro, and the three
 * terms that should add up to the torque the record already carried. That sum
 * is the test - P + I - D is what `ak_pid_update` returns before its clamp, so
 * a column logged from the wrong place (the clamped output, the derivative
 * before its gain, the integral of a different axis) breaks it on some sample
 * of a flight that exercises all three terms, and a column that is simply zero
 * breaks the "each term moved" half.
 *
 * Built the way the logging path builds it (ak_flight_log_control, the same
 * call main.c makes) and sent through the wire encoder and back.
 */
static void test_the_log_explains_the_torque(void)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    uint32_t t = 0;

    for (int i = 0; i < 800; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("the controller-columns flight is armed",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    int sums_checked = 0, sums_ok = 0, setpoint_ok = 1, wire_ok = 1;
    int p_moved = 0, i_moved = 0, d_moved = 0, sp_moved = 0;
    for (int i = 0; i < 1500; i++) {
        t += 1000;
        /* A roll stick that steps every quarter second, and a roll gyro that
         * lags it with a wobble on top: P sees the error, I accumulates it,
         * D sees the wobble. */
        const float stick = ((i / 250) % 2) ? 0.3f : -0.2f;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = 0.5f * stick + 0.2f * sinf((float)i * 0.15f);
        imu.gyro[1] = 0.05f * cosf((float)i * 0.07f);
        ak_rc_input_t rc = rc_at(stick, 0.4f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        ak_log_record_t record;
        memset(&record, 0, sizeof record);
        for (int a = 0; a < 3; a++) {
            record.torque[a] = (int8_t)(flight.torque[a] * 100.0f);
        }
        ak_flight_log_control(&flight, record.rate_setpoint, record.pid_p,
                              record.pid_i, record.pid_d);

        uint8_t wire[AK_LOG_WIRE_BYTES];
        ak_log_record_t back;
        if (ak_log_encode_record(&record, wire, sizeof wire) !=
                AK_LOG_WIRE_BYTES ||
            ak_log_decode_record(wire, sizeof wire, &back) != 1) {
            wire_ok = 0;
            break;
        }

        for (int a = 0; a < 3; a++) {
            const float want = flight.rate_setpoint[a] * 572.957795f;
            if (fabsf((float)back.rate_setpoint[a] - want) > 0.51f) {
                setpoint_ok = 0;
            }
            const ak_pid_t *pid = &flight.rate[a];
            const float pre = pid->p_term + pid->integral -
                              pid->kd * pid->d_filtered;
            /* Only where nothing saturated: neither a term at +/-127 nor the
             * output at its clamp, where the sum is the honest pre-clamp
             * number and the torque is not. */
            if (fabsf(pre) < pid->out_limit &&
                abs(back.pid_p[a]) < 127 && abs(back.pid_i[a]) < 127 &&
                abs(back.pid_d[a]) < 127) {
                const int sum = back.pid_p[a] + back.pid_i[a] - back.pid_d[a];
                sums_checked++;
                /* Three roundings and the torque column's truncation. */
                if (abs(sum - back.torque[a]) <= 2) {
                    sums_ok++;
                }
            }
        }
        p_moved  |= back.pid_p[0] != 0;
        i_moved  |= back.pid_i[0] != 0;
        d_moved  |= back.pid_d[0] != 0;
        sp_moved |= back.rate_setpoint[0] != 0;
    }

    expect("every controller record survives the wire", wire_ok);
    expect("the setpoint column is the rate loop's target in 0.1 dps",
           setpoint_ok);
    expect("the roll setpoint and all three roll terms moved during the flight",
           sp_moved && p_moved && i_moved && d_moved);
    printf("        P + I - D matched the torque column on %d of %d samples\n",
           sums_ok, sums_checked);
    expect("P + I - D is the torque column, wherever nothing saturated",
           sums_checked > 3000 && sums_ok == sums_checked);

    /* And saturation reads as saturation: a term past full torque is +/-127,
     * not a wrapped byte that says the opposite. */
    flight.rate[1].p_term = 4.0f;
    flight.rate[1].integral = -4.0f;
    int16_t sp[3];
    int8_t p[3], ii[3], d[3];
    ak_flight_log_control(&flight, sp, p, ii, d);
    expect("a saturated term is logged at the rail, sign kept",
           p[1] == 127 && ii[1] == -127);
}

static void test_the_log_shows_the_chain(void)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    ak_flight_set_loop_period_us(&flight, 500u);   /* 2 kHz */

    /* The low-pass chain off entirely, as in 2.3's run: what is measured below
     * is the notch bank's contribution and not three filters' at once. */
    flight.cfg.gyro_lpf1_static_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_min_hz = 0.0f;
    flight.cfg.gyro_lpf1_dyn_max_hz = 0.0f;
    flight.cfg.gyro_lpf2_static_hz = 0.0f;

    flight.cfg.dyn_notch_count  = 3u;
    flight.cfg.dyn_notch_min_hz = 100.0f;
    flight.cfg.dyn_notch_max_hz = 500.0f;

    ak_log_t log;
    ak_log_init(&log);

    const float dt   = 0.0005f;
    const float w20  = 6.283185307f * 20.0f * dt;
    const float w200 = 6.283185307f * 200.0f * dt;
    const float w450 = 6.283185307f * 450.0f * dt;

    const int total  = 8000;
    const int settle = 2000;

    float cr20 = 0.0f, sr20 = 0.0f, cr200 = 0.0f, sr200 = 0.0f;
    float cr450 = 0.0f, sr450 = 0.0f;
    float cf20 = 0.0f, sf20 = 0.0f, cf200 = 0.0f, sf200 = 0.0f;
    float cf450 = 0.0f, sf450 = 0.0f;

    ak_log_record_t last;
    memset(&last, 0, sizeof last);
    int wire_ok = 1;
    uint32_t t = 0;

    for (int i = 0; i < total; i++) {
        t += 500u;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = sinf(w20 * (float)i) + sinf(w200 * (float)i) +
                      sinf(w450 * (float)i);
        ak_rc_input_t rc = rc_at(0.0f, 0.3f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        if ((i % 10) == 0) {
            run_the_notch_task(&flight, t);
        }

        /* The record as the logging path writes it. */
        ak_log_record_t record;
        memset(&record, 0, sizeof record);
        record.time_ms = t / 1000u;
        ak_flight_log_gyro(&flight, imu.gyro, record.gyro,
                           record.gyro_filtered);
        ak_flight_log_notch(&flight, record.notch_hz, record.notch_engaged);
        ak_log_push(&log, &record);

        /* And out through the wire and back, because that is the form a log
         * pulled off the aircraft arrives in: a record whose columns do not
         * survive the encoder is one nobody will ever measure with. */
        uint8_t wire[AK_LOG_WIRE_BYTES];
        ak_log_record_t back;
        memset(&back, 0, sizeof back);
        if (ak_log_encode_record(&record, wire, sizeof wire) !=
                AK_LOG_WIRE_BYTES ||
            ak_log_decode_record(wire, sizeof wire, &back) != 1) {
            wire_ok = 0;
            break;
        }
        last = back;

        if (i >= settle) {
            const float fi  = (float)i;
            const float raw = (float)back.gyro[0];
            const float filt = (float)back.gyro_filtered[0];

            cr20  += raw * cosf(w20 * fi);   sr20  += raw * sinf(w20 * fi);
            cr200 += raw * cosf(w200 * fi);  sr200 += raw * sinf(w200 * fi);
            cr450 += raw * cosf(w450 * fi);  sr450 += raw * sinf(w450 * fi);
            cf20  += filt * cosf(w20 * fi);  sf20  += filt * sinf(w20 * fi);
            cf200 += filt * cosf(w200 * fi); sf200 += filt * sinf(w200 * fi);
            cf450 += filt * cosf(w450 * fi); sf450 += filt * sinf(w450 * fi);
        }
    }

    expect("every record survives the wire a log is read through", wire_ok);

    const float n = (float)(total - settle);
    const resp_t raw20  = resp_of(cr20,  sr20,  w20,  dt, n);
    const resp_t raw200 = resp_of(cr200, sr200, w200, dt, n);
    const resp_t raw450 = resp_of(cr450, sr450, w450, dt, n);
    const resp_t f20    = resp_of(cf20,  sf20,  w20,  dt, n);
    const resp_t f200   = resp_of(cf200, sf200, w200, dt, n);
    const resp_t f450   = resp_of(cf450, sf450, w450, dt, n);

    /* The control, and it is the record's own: the column that is the driver's
     * reading still has all three tones in it. A log whose "unfiltered" column
     * had already been through the chain would make every number below a claim
     * about two filters with the first one unnamed. */
    expect("the unfiltered column carries the vibration whole",
           raw20.gain > 0.97f && raw200.gain > 0.97f && raw450.gain > 0.97f);

    char msg[176];
    const float db200 = 20.0f * log10f(raw200.gain / f200.gain);
    const float db450 = 20.0f * log10f(raw450.gain / f450.gain);

    snprintf(msg, sizeof msg,
             "the log shows the bank taking 200 Hz down %.1f dB and 450 Hz "
             "down %.1f dB", (double)db200, (double)db450);
    expect(msg, db200 >= 20.0f && db450 >= 20.0f);

    /* And what that cost the motion the aircraft is trying to control: the
     * filtered column against the raw one at a frequency well below the
     * notches. 2 ms at 20 Hz is 14 degrees of phase. */
    const float added_ms = f20.delay_ms - raw20.delay_ms;

    snprintf(msg, sizeof msg,
             "and the filtered column lags the raw one by %.3f ms at 20 Hz",
             (double)added_ms);
    expect(msg, added_ms < 2.0f);

    /* A notch bank that shifted the whole band would pass everything above;
     * this is the check that it is a notch. */
    expect("while the frequency it was told to leave alone keeps its gain",
           f20.gain > 0.95f);

    /*
     * And the record's other half: the centres, which are the field that says
     * *what* did the filtering rather than only that something did. One axis
     * was fed the vibration, so one axis has notches on it - and the two that
     * were fed nothing report no notch at all, which is a zero and not a
     * missing number: a slot with no measurement behind it is bypassed.
     */
    snprintf(msg, sizeof msg,
             "and the centre the record names follows the 200 Hz tone: %u Hz "
             "on axis 0, and none on the axes nothing was fed",
             (unsigned)last.notch_hz[0]);
    expect(msg, last.notch_hz[0] >= 195u && last.notch_hz[0] <= 205u &&
                    last.notch_engaged[0] >= 1u);
    expect("the axes that were fed nothing report no notch at all",
           last.notch_hz[1] == 0u && last.notch_hz[2] == 0u &&
               last.notch_engaged[1] == 0u && last.notch_engaged[2] == 0u);

    /* And the ring kept the record the wire carried, column for column - the
     * two paths a log leaves the aircraft by have to agree about it. */
    ak_log_record_t held;
    expect("and the RAM ring holds the record the wire carried",
           ak_log_get(&log, (uint16_t)(log.count - 1u), &held) == 1 &&
               memcmp(&held, &last, sizeof held) == 0);
}

/*
 * Rate feed-forward and I-term relax, each shown by its effect in a closed loop.
 *
 * The plant is a wing's roll axis: a
 * first-order lag from torque to roll rate, 8 rad/s per unit torque with a
 * 0.09 s time constant. The firmware's own flight step flies it in rate mode
 * from a real stick through ak_rc_decode; only the gyro is the plant's.
 *
 *   feed-forward    a roll stick stepped to half deflection; the measure is
 *                   the integrated tracking error |setpoint - rate| over the
 *                   half second after the step.
 *   I-term relax    the same step held for a second, then released; the
 *                   measure is the overshoot past zero after the release,
 *                   which is the integral the manoeuvre's lag wound up.
 */
typedef struct {
    float iae;        /* rad: |setpoint - rate| over the half second after the step */
    float after;      /* rad: the same over the half second after the release */
} roll_run_t;

/* A tenth of full stick: well inside what the torque limit can hold on this
 * plant, so the loop is linear and the comparison is about the control law
 * rather than about saturation. */
#define STEP_STICK 0.1f

static roll_run_t fly_roll_step(float ff, float relax_hz, int snap, float ki)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    if (ki >= 0.0f) {
        flight.cfg.rate_ki[0] = ki;
    }
    flight.cfg.rate_ff[0] = ff;
    flight.cfg.iterm_relax_hz = relax_hz;
    ak_flight_apply_config(&flight);

    uint32_t t = 0;
    float rate = 0.0f;
    roll_run_t run = { 0.0f, 0.0f };
    for (int i = 0; i < 3000; i++) {
        t += 1000u;
        /* armed for the first second, stick at half from 1.0 s to 2.0 s, then
         * centred again */
        float stick = (i >= 1000 && i < 2000) ? STEP_STICK : 0.0f;
        if (snap) {
            /* A snap: the stick thrown one way for 60 ms, then the other way
             * for 60 ms, then centred - the input I-term relax is for. */
            stick = (i >= 1000 && i < 1060)   ? 4.0f * STEP_STICK
                    : (i >= 1060 && i < 1120) ? -4.0f * STEP_STICK
                                              : 0.0f;
        }
        float throttle = i < 900 ? 0.0f : 0.5f;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_rc_input_t rc = rc_at(stick, throttle, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        float torque = flight.torque[0];
        rate += 0.001f * (8.0f * torque - rate) / 0.09f;

        if (i >= 1000 && i < 1500) {
            run.iae += ak_absf(flight.rate_setpoint[0] - rate) * 0.001f;
        }
        int after_from = snap ? 1120 : 2000;
        if (i >= after_from && i < after_from + 500) {
            run.after += ak_absf(flight.rate_setpoint[0] - rate) * 0.001f;
        }
    }
    return run;
}

static void test_feedforward_and_iterm_relax(void)
{
    roll_run_t base = fly_roll_step(0.0f, 0.0f, 0, -1.0f);
    /* The plant's inverse gain: a torque of 1/8 holds 1 rad/s. */
    roll_run_t ff = fly_roll_step(0.125f, 0.0f, 0, -1.0f);
    /* At this firmware's default I (0.15) the integral a snap winds up is
     * small, so relax's effect is too; at a stiff I (1.0) it is the term a
     * snap leaves behind. Both are printed, because the first is the honest
     * number for a default aircraft and the second is what the mechanism
     * does when there is something for it to do. */
    roll_run_t snap = fly_roll_step(0.0f, 0.0f, 1, -1.0f);
    roll_run_t relax = fly_roll_step(0.0f, 15.0f, 1, -1.0f);
    roll_run_t snap_stiff = fly_roll_step(0.0f, 0.0f, 1, 1.0f);
    roll_run_t relax_stiff = fly_roll_step(0.0f, 15.0f, 1, 1.0f);

    printf("        roll step: tracking error %.4f rad without feed-forward, "
           "%.4f with it\n", (double)base.iae, (double)ff.iae);
    printf("        roll snap, default I: error after it %.4f rad without I-term "
           "relax, %.4f with it\n", (double)snap.after, (double)relax.after);
    printf("        roll snap, I 1.0: error after it %.4f rad without I-term "
           "relax, %.4f with it\n", (double)snap_stiff.after,
           (double)relax_stiff.after);

    expect("defaults off: a configuration that does not ask flies as before",
           fly_roll_step(0.0f, 0.0f, 0, -1.0f).iae == base.iae);
    expect("feed-forward at the plant's inverse gain halves the tracking error",
           ff.iae < 0.5f * base.iae);
    expect("I-term relax never makes a snap worse at the default I",
           relax.after <= snap.after);
    /* Measured 0.0551 -> 0.0455 (-17 %); the bound is 10 % so a change of
     * integration order cannot flip it, and it still fails if relax is off. */
    expect("and at a stiff I it cuts the error a snap leaves behind by 10 %",
           relax_stiff.after < 0.9f * snap_stiff.after);
}

/*
 * A wing whose surfaces' authority follows its airspeed, and whose airspeed
 * follows the throttle: the roll plant's gain is 8 at the 0.5 cruise and
 * proportional to throttle either side of it. The tracking error of a 0.1
 * stick step over half a second, at one throttle, with TPA at `tpa_rate`.
 */
static float fly_wing_step(float throttle_hold, float tpa_rate)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing);
    flight.airframe = 1u; /* the elevon wing: apply_config picks the mixer */
    flight.cfg.tpa_rate = tpa_rate;
    flight.cfg.tpa_breakpoint = 0.5f;
    ak_flight_apply_config(&flight);

    uint32_t t = 0;
    float rate = 0.0f;
    float iae = 0.0f;
    const float gain = 8.0f * throttle_hold / 0.5f;
    for (int i = 0; i < 1500; i++) {
        t += 1000u;
        float stick = i >= 1000 ? STEP_STICK : 0.0f;
        float throttle = i < 900 ? 0.0f : throttle_hold;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_rc_input_t rc = rc_at(stick, throttle, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (gain * flight.torque[0] - rate) / 0.09f;
        if (i >= 1000) {
            iae += ak_absf(flight.rate_setpoint[0] - rate) * 0.001f;
        }
    }
    return iae;
}

static void test_tpa_and_rate_curve(void)
{
    float i_scale = 0.0f;

    /* INAV's fixed-wing form, by hand from its formula: idle 0, cruise 0.5. */
    expect("wing TPA: 1 at the cruise throttle",
           ak_absf(ak_flight_tpa(0.5f, 0.0f, 0.5f, 100.0f, 1, &i_scale) - 1.0f) <
               1e-6f && ak_absf(i_scale - 1.0f) < 1e-6f);
    expect("wing TPA: 0.75 at full throttle, I scaled alike",
           ak_absf(ak_flight_tpa(1.0f, 0.0f, 0.5f, 100.0f, 1, &i_scale) - 0.75f) <
               1e-6f && ak_absf(i_scale - 0.75f) < 1e-6f);
    expect("wing TPA: 1.5 at a quarter throttle",
           ak_absf(ak_flight_tpa(0.25f, 0.0f, 0.5f, 100.0f, 1, &i_scale) - 1.5f) <
               1e-6f);
    expect("wing TPA: 2 at idle and clamped to 2 just above it",
           ak_flight_tpa(0.0f, 0.0f, 0.5f, 100.0f, 1, &i_scale) == 2.0f &&
               ak_flight_tpa(0.1f, 0.0f, 0.5f, 100.0f, 1, &i_scale) == 2.0f);
    expect("wing TPA: rate 50 is half the deviation (0.875 at full)",
           ak_absf(ak_flight_tpa(1.0f, 0.0f, 0.5f, 50.0f, 1, &i_scale) - 0.875f) <
               1e-6f);
    expect("wing TPA: off at rate 0 and with the breakpoint at idle",
           ak_flight_tpa(1.0f, 0.0f, 0.5f, 0.0f, 1, &i_scale) == 1.0f &&
               ak_flight_tpa(1.0f, 0.05f, 0.05f, 100.0f, 1, &i_scale) == 1.0f);
    /* INAV's multirotor form: P and D only, above the breakpoint. */
    expect("quad TPA: 1 below the breakpoint, 0.8 at 0.75, 0.6 at full (rate 40)",
           ak_flight_tpa(0.3f, 0.05f, 0.5f, 40.0f, 0, &i_scale) == 1.0f &&
               ak_absf(ak_flight_tpa(0.75f, 0.05f, 0.5f, 40.0f, 0, &i_scale) -
                       0.8f) < 1e-6f &&
               ak_absf(ak_flight_tpa(1.0f, 0.05f, 0.5f, 40.0f, 0, &i_scale) -
                       0.6f) < 1e-6f &&
               i_scale == 1.0f);

    /* Betaflight's Actual rates, hand-computed: centre 70, max 670, expo 0.54
     * at half stick is 35 + 600 * 0.5 * (0.03125 * 0.54 + 0.5 * 0.46) =
     * 109.0625 deg/s. */
    expect("rate curve: Betaflight's Actual at half stick",
           ak_absf(ak_flight_rate_curve(0.5f, 70.0f, 670.0f, 0.54f) - 109.0625f) <
               1e-3f);
    expect("rate curve: full stick is exactly the maximum, either way",
           ak_absf(ak_flight_rate_curve(1.0f, 70.0f, 670.0f, 0.54f) - 670.0f) <
               1e-3f &&
               ak_absf(ak_flight_rate_curve(-1.0f, 70.0f, 670.0f, 0.54f) +
                       670.0f) < 1e-3f);
    expect("rate curve: the slope at the centre is the centre rate",
           ak_absf(ak_flight_rate_curve(0.001f, 70.0f, 670.0f, 0.54f) / 0.001f -
                   70.0f) < 0.5f);
    expect("rate curve: a centre of 0, or past the maximum, is the linear stick",
           ak_flight_rate_curve(0.5f, 0.0f, 700.0f, 0.5f) == 350.0f &&
               ak_flight_rate_curve(0.5f, 800.0f, 700.0f, 0.5f) == 350.0f);
    {
        int monotonic = 1;
        float prev = ak_flight_rate_curve(-1.0f, 70.0f, 670.0f, 1.0f);
        for (int k = -99; k <= 100; k++) {
            float r = ak_flight_rate_curve((float)k / 100.0f, 70.0f, 670.0f, 1.0f);
            monotonic = monotonic && r >= prev;
            prev = r;
        }
        expect("rate curve: monotonic over the throw even at expo 1", monotonic);
    }
    {
        /* And the loop flies it: a 0.1 stick in rate mode asks for the curve's
         * rate, not the linear one. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        flight.cfg.rate_center_dps = 70.0f;
        flight.cfg.max_rate_dps = 670.0f;
        flight.cfg.rate_expo = 0.54f;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        for (int i = 0; i < 1100; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(i >= 1000 ? 0.1f : 0.0f,
                                     i < 900 ? 0.0f : 0.5f, 1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        float want = ak_deg2rad(ak_flight_rate_curve(0.1f, 70.0f, 670.0f, 0.54f));
        expect("the rate loop's setpoint is the curve's",
               ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
                   /* 2 %: the stick's channel is quantised, and the
                    * linear answer (67 deg/s) is seven times this */
                   ak_absf(flight.rate_setpoint[0] - want) < 0.02f * want &&
                   ak_absf(flight.rate_setpoint[0] - ak_deg2rad(67.0f)) > 0.05f);
    }

    /* The closed loop: how far the step's error at a quarter and at full
     * throttle sits from the cruise's, without TPA and with INAV's form. */
    float cruise = fly_wing_step(0.5f, 0.0f);
    float low = fly_wing_step(0.25f, 0.0f), low_tpa = fly_wing_step(0.25f, 100.0f);
    float high = fly_wing_step(1.0f, 0.0f), high_tpa = fly_wing_step(1.0f, 100.0f);
    printf("        wing step error: cruise %.4f; quarter throttle %.4f without "
           "TPA, %.4f with; full %.4f without, %.4f with\n", (double)cruise,
           (double)low, (double)low_tpa, (double)high, (double)high_tpa);
    expect("TPA is 1 at the cruise throttle, to the stick's resolution",
           ak_absf(fly_wing_step(0.5f, 100.0f) - cruise) < 0.01f * cruise);
    /* Measured: 0.1017 from cruise -> 0.0405 at a quarter (-60 %), 0.0812 ->
     * 0.0508 at full (-37 %). The full-throttle side is the price: on this
     * first-order plant more gain only ever tracks better, so attenuating it
     * costs tracking, and what TPA buys there - margin against the flutter a
     * fast wing's high loop gain invites - is not in the model. */
    expect("at a quarter throttle TPA halves the step error's distance from cruise",
           ak_absf(low_tpa - cruise) < 0.5f * ak_absf(low - cruise));
    expect("and at full throttle it cuts that distance by a quarter",
           ak_absf(high_tpa - cruise) < 0.75f * ak_absf(high - cruise));
}

/*
 * A receiver at `link_hz`: the channels change only when a frame lands, and the
 * stamp is that frame's millisecond, as the parsers set `last_update_ms`. The
 * stick ramps from 0 to 0.5 over a second from t = 1 s, and the result is the
 * largest jump the roll setpoint makes between two loops, the mean lag of the
 * setpoint behind the ramp, and the total variation of the roll torque.
 */
typedef struct {
    float max_jump;
    float mean_lag;
    float torque_tv;
    float rate_hz;
    float cutoff_hz;
} link_run_t;

static link_run_t fly_link(float link_hz, uint32_t smooth)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.rc_smooth = smooth;
    ak_flight_apply_config(&flight);

    link_run_t run = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, 0u);
    uint32_t t = 0;
    int frame = 0;
    float rate = 0.0f, prev_sp = 0.0f, prev_torque = 0.0f;
    const float max_rate = ak_deg2rad(flight.cfg.max_rate_dps);
    for (int i = 0; i < 2200; i++) {
        t += 1000u;
        float now_s = (float)i * 0.001f;
        /* a frame is due: the next frame's time has passed */
        if ((float)frame / link_hz <= now_s) {
            float stick = now_s < 1.0f ? 0.0f
                        : (now_s < 2.0f ? 0.5f * (now_s - 1.0f) : 0.5f);
            rc = rc_at(stick, i < 900 ? 0.0f : 0.5f, 1, 0, t);
            frame++;
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
        if (i >= 1100 && i < 1900) {
            float jump = ak_absf(flight.rate_setpoint[0] - prev_sp);
            if (jump > run.max_jump) {
                run.max_jump = jump;
            }
            float ramp = 0.5f * (now_s - 1.0f) * max_rate;
            run.mean_lag += (ramp - flight.rate_setpoint[0]) / 800.0f;
            run.torque_tv += ak_absf(flight.torque[0] - prev_torque);
        }
        prev_sp = flight.rate_setpoint[0];
        prev_torque = flight.torque[0];
    }
    run.rate_hz = ak_flight_rc_link_rate_hz(&flight);
    run.cutoff_hz = ak_flight_rc_smoothing_hz(&flight);
    return run;
}

static void test_rc_smoothing(void)
{
    /* Betaflight's auto cutoff, by hand: 1.5 / (1 + 30 / 10) = 0.375. */
    expect("rc smoothing cutoff: 56.25 Hz on a 150 Hz link at factor 30",
           ak_absf(ak_flight_rc_smoothing_cutoff(150.0f, 0.0f, 30.0f) - 56.25f) <
               1e-3f);
    expect("and 18.75 Hz on a 50 Hz link",
           ak_absf(ak_flight_rc_smoothing_cutoff(50.0f, 0.0f, 30.0f) - 18.75f) <
               1e-3f);
    expect("never below Betaflight's 15 Hz floor",
           ak_flight_rc_smoothing_cutoff(20.0f, 0.0f, 30.0f) == 15.0f);
    expect("a fixed cutoff wins, and nothing measured is nothing named",
           ak_flight_rc_smoothing_cutoff(150.0f, 40.0f, 30.0f) == 40.0f &&
               ak_flight_rc_smoothing_cutoff(0.0f, 0.0f, 30.0f) == 0.0f);

    /* The link rate from millisecond stamps, including a 400 Hz link whose
     * frames land 2 and 3 ms apart: one interval reads them as 500 and 333 Hz,
     * and measured that way (tried, then reverted) the link read 500 Hz. */
    const float links[5] = { 50.0f, 150.0f, 333.0f, 400.0f, 500.0f };
    int all_close = 1;
    for (int k = 0; k < 5; k++) {
        link_run_t r = fly_link(links[k], 1u);
        printf("        link %.0f Hz measured as %.1f Hz, cutoff %.2f Hz\n",
               (double)links[k], (double)r.rate_hz, (double)r.cutoff_hz);
        all_close = all_close && ak_absf(r.rate_hz - links[k]) < 0.03f * links[k];
    }
    expect("the link rate is measured within 3 % at 50, 150, 333, 400 and 500 Hz",
           all_close);

    link_run_t raw = fly_link(50.0f, 0u);
    link_run_t smooth = fly_link(50.0f, 1u);
    printf("        50 Hz link, stick ramp: largest setpoint step %.4f rad/s "
           "raw, %.4f smoothed; lag %.4f / %.4f rad/s; torque variation "
           "%.3f / %.3f\n", (double)raw.max_jump, (double)smooth.max_jump,
           (double)raw.mean_lag, (double)smooth.mean_lag,
           (double)raw.torque_tv, (double)smooth.torque_tv);
    expect("off by default: the setpoint is the receiver's staircase",
           raw.max_jump > 0.05f);
    expect("on a 50 Hz link smoothing cuts the largest setpoint step by 4x",
           smooth.max_jump < 0.25f * raw.max_jump);
    expect("and the torque's variation by half",
           smooth.torque_tv < 0.5f * raw.torque_tv);

    {
        /* Primed, not ramped: an aircraft armed with the stick already off
         * centre flies that stick on its first armed step. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        flight.cfg.rc_smooth = 1u;
        flight.cfg.rc_smooth_hz = 20.0f;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        float first = 0.0f;
        int was_armed = 0;
        /* The step that arms returns before the loop flies, so the first
         * armed setpoint is the step after it. */
        int armed_steps = 0;
        for (int i = 0; i < 1500 && armed_steps < 2; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(0.2f, 0.0f, i >= 50, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
            if (ak_flight_state(&flight) == AK_FLIGHT_ARMED) {
                was_armed = 1;
                first = flight.rate_setpoint[0];
                armed_steps++;
            }
        }
        float want = flight.cmd.roll * ak_deg2rad(flight.cfg.max_rate_dps);
        expect("the filters are primed on arming, not ramped from zero",
               was_armed && want > 0.1f && ak_absf(first - want) < 1e-3f * want);
    }
}

/*
 * The stick feed-forward's flights: a receiver at `link_hz` whose roll stick
 * follows `shape` (0 a ramp 0 -> 1 over 100 ms from t = 1 s, 1 a 2 Hz sine of
 * amplitude 0.3, 2 a held 0.3 with a one-count dither), the quad and the
 * first-order roll plant of the earlier slices. Reports the tracking error
 * over 1.0-2.0 s, the feed-forward value at 1.05 s (mid-ramp), at 1.2 s
 * (after it), and its largest magnitude from 1.3 s on (after any step the
 * shape starts with).
 */
typedef struct {
    float iae;
    float mid;
    float near_end;
    float after;
    float peak;
} ff_run_t;

static float ff_stick(int shape, float t_s)
{
    if (shape == 0) {
        return t_s < 1.0f ? 0.0f : (t_s < 1.1f ? (t_s - 1.0f) * 10.0f : 1.0f);
    }
    if (shape == 1) {
        return t_s < 1.0f ? 0.0f : 0.3f * sinf(2.0f * 3.14159265f * 2.0f * (t_s - 1.0f));
    }
    /* one rc count is 1/500 of half the throw */
    static int flip;
    flip = !flip;
    return t_s < 1.0f ? 0.0f : 0.3f + (flip ? 0.002f : 0.0f);
}

static ff_run_t fly_ff(float link_hz, int shape, float kff, float kfd,
                       float jitter, uint32_t smooth)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.rate_ff[0] = kff;
    flight.cfg.rate_ffd[0] = kfd;
    flight.cfg.ff_jitter_factor = jitter;
    flight.cfg.rc_smooth = smooth;
    ak_flight_apply_config(&flight);

    ff_run_t run = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, 0u);
    uint32_t t = 0;
    int frame = 0;
    float rate = 0.0f;
    for (int i = 0; i < 2100; i++) {
        t += 1000u;
        float now_s = (float)i * 0.001f;
        if ((float)frame / link_hz <= now_s) {
            rc = rc_at(ff_stick(shape, now_s), i < 900 ? 0.0f : 0.5f, 1, 0, t);
            frame++;
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
        if (i >= 1000 && i < 2000) {
            run.iae += ak_absf(flight.rate_setpoint[0] - rate) * 0.001f;
        }
        float v = flight.stick_ff.value[0];
        if (i >= 1300 && ak_absf(v) > run.peak) {
            run.peak = ak_absf(v);
        }
        if (i == 1050) {
            run.mid = v;
        }
        if (i == 1098) {
            run.near_end = v;
        }
        if (i == 1200) {
            run.after = v;
        }
    }
    return run;
}

static void test_stick_feedforward(void)
{
    /* A ramp of the whole throw in 100 ms is max_rate / 0.1 s of setpoint
     * speed: 700 deg/s in 0.1 s, 122.17 rad/s^2. */
    const float ramp_speed = ak_deg2rad(700.0f) / 0.1f;
    ff_run_t ramp = fly_ff(250.0f, 0, 0.0f, 0.0f, 7.0f, 0u);
    printf("        stick ramp at 250 Hz: feed-forward %.2f rad/s^2 mid-ramp "
           "(setpoint speed %.2f), %.3f after it\n",
           (double)ramp.mid, (double)ramp_speed, (double)ramp.after);
    expect("mid-ramp the feed-forward is the setpoint's speed, within 10 %",
           ak_absf(ramp.mid - ramp_speed) < 0.1f * ramp_speed);
    /* What is left is the boost's negative tail as the stick stops; the
     * limit clips only a feed-forward pushing the way the stick points, as
     * Betaflight's does. */
    /* At 1.098 s the last frame's stick is 0.96: the limit is
     * (12.217 - 11.728) * 90 = 44 rad/s^2, a third of the speed. */
    printf("        near full stick: %.2f rad/s^2\n", (double)ramp.near_end);
    expect("near full stick the max-rate limit holds it to half the speed",
           ramp.near_end < 0.5f * ramp_speed);
    expect("and once the stick is at full almost nothing is left (< 1 %)",
           ak_absf(ramp.after) < 0.01f * ramp_speed);

    ff_run_t dither = fly_ff(250.0f, 2, 0.0f, 0.0f, 7.0f, 0u);
    ff_run_t dither_raw = fly_ff(250.0f, 2, 0.0f, 0.0f, 0.0f, 0u);
    printf("        one-count stick dither: peak feed-forward %.3f rad/s^2 "
           "with jitter reduction 7, %.3f with 0\n", (double)dither.peak,
           (double)dither_raw.peak);
    expect("jitter reduction 7 cuts a one-count dither's feed-forward to a quarter",
           dither.peak < 0.3f * dither_raw.peak);

    /* Closed loop on the 2 Hz sine: the static feed-forward at the plant's
     * inverse gain, then the stick feed-forward at the plant's lag over its
     * gain, 0.09 / 8 = 0.01125 torque per rad/s^2. */
    ff_run_t sine_p = fly_ff(250.0f, 1, 0.0f, 0.0f, 7.0f, 0u);
    ff_run_t sine_s = fly_ff(250.0f, 1, 0.125f, 0.0f, 7.0f, 0u);
    ff_run_t sine_d = fly_ff(250.0f, 1, 0.125f, 0.01125f, 7.0f, 0u);
    ff_run_t sine_ds = fly_ff(250.0f, 1, 0.125f, 0.01125f, 7.0f, 1u);
    printf("        2 Hz stick sine, tracking error: %.4f rad PID only, %.4f "
           "static FF, %.4f static + stick FF, %.4f with RC smoothing too\n",
           (double)sine_p.iae, (double)sine_s.iae, (double)sine_d.iae,
           (double)sine_ds.iae);
    expect("off by default: no gain, no stick feed-forward term",
           fly_ff(250.0f, 1, 0.125f, 0.0f, 7.0f, 0u).iae == sine_s.iae);
    expect("the stick feed-forward halves the error the static one leaves",
           sine_d.iae < 0.5f * sine_s.iae);

    {
        /* In angle mode the stick names an angle: no stick feed-forward. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        float peak = 0.0f;
        for (int i = 0; i < 1500; i++) {
            t += 1000u;
            float now_s = (float)i * 0.001f;
            ak_rc_input_t rc = rc_at(i % 4 == 0 ? ff_stick(0, now_s)
                                                 : ff_stick(0, now_s),
                                     i < 900 ? 0.0f : 0.5f, 1, 1, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
            if (ak_absf(flight.stick_ff.value[0]) > peak) {
                peak = ak_absf(flight.stick_ff.value[0]);
            }
        }
        expect("angle mode carries no stick feed-forward", peak == 0.0f);
    }
    {
        /* A wing whose link goes mid-ramp circles down on its own command,
         * and that command carries no stick feed-forward, though the last
         * frame's is still held. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_elevon_wing);
        flight.airframe = 1u;
        flight.cfg.rate_ffd[0] = 0.01f;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        int frame = 0;
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, 0u);
        float during = 0.0f;
        for (int i = 0; i < 2000; i++) {
            t += 1000u;
            float now_s = (float)i * 0.001f;
            if (i < 1050 && (float)frame / 250.0f <= now_s) {
                rc = rc_at(ff_stick(0, now_s), i < 900 ? 0.0f : 0.5f, 1, 0, t);
                frame++;
            }
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
            if (i == 1049) {
                during = flight.rate[0].ff_input;
            }
        }
        expect("a descending wing's loop is handed no stick feed-forward",
               ak_flight_state(&flight) == AK_FLIGHT_DESCEND &&
                   during > 1.0f && flight.stick_ff.value[0] > 1.0f &&
                   flight.rate[0].ff_input == 0.0f);
    }
}

/*
 * D_MAX through the flight loop: a quad holding still on a gyro with a
 * deterministic 0.02 rad/s dither (the noise D answers), then a 0.4 roll stick
 * snapped in at 1.2 s on a 250 Hz link. Reports the D term's RMS over the
 * quarter second before the snap, the largest multiplier during the snap, and the D term's peak.
 */
typedef struct {
    float d_rms;
    float mult_peak;
    float d_peak;
} dmax_run_t;

static dmax_run_t fly_dmax(float kd, float kd_max)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.rate_kd[0] = kd;
    flight.cfg.rate_kd_max[0] = kd_max;
    ak_flight_apply_config(&flight);

    dmax_run_t run = { 0.0f, 0.0f, 0.0f };
    ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 0, 0u);
    uint32_t t = 0;
    int frame = 0;
    float rate = 0.0f;
    double sq = 0.0;
    for (int i = 0; i < 1600; i++) {
        t += 1000u;
        float now_s = (float)i * 0.001f;
        if ((float)frame / 250.0f <= now_s) {
            rc = rc_at(now_s < 1.2f ? 0.0f : 0.4f, i < 900 ? 0.0f : 0.5f, 1, 0, t);
            frame++;
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate + ((i % 3) == 0 ? 0.02f : -0.01f);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
        if (i >= 950 && i < 1200) {
            sq += (double)(flight.rate[0].d_term * flight.rate[0].d_term);
        }
        if (i >= 1200) {
            if (flight.rate[0].d_max_mult > run.mult_peak) {
                run.mult_peak = flight.rate[0].d_max_mult;
            }
            if (ak_absf(flight.rate[0].d_term) > run.d_peak) {
                run.d_peak = ak_absf(flight.rate[0].d_term);
            }
        }
    }
    run.d_rms = (float)sqrt(sq / 250.0);
    return run;
}

static void test_d_max(void)
{
    /* The multiplier on its own, against Betaflight's arithmetic: a ratio of
     * 2, advance 35 (gain 0.00008 per deg/s^2 after the /35), and a steady
     * feed-forward of 6250 deg/s^2 is a boost of 0.5, so 1.5 once the 35 Hz
     * lowpass settles. */
    ak_pid_t pid;
    ak_pid_init(&pid, 0.1f, 0.0f, 0.002f, 0.3f, 1.0f, 0.0f);
    ak_pid_set_d_max(&pid, 2.0f, 0.0f, 0.00008f);
    (void)ak_pid_update(&pid, 0.0f, 0.0f, 0.001f);
    expect("D_MAX at rest: the multiplier is 1, primed rather than ramped",
           ak_absf(pid.d_max_mult - 1.0f) < 1e-6f);
    for (int i = 0; i < 300; i++) {
        ak_pid_set_ff_input(&pid, ak_deg2rad(6250.0f));
        (void)ak_pid_update(&pid, 0.0f, 0.0f, 0.001f);
    }
    expect("a feed-forward of 6250 deg/s^2 at advance 35 settles at 1.5",
           ak_absf(pid.d_max_mult - 1.5f) < 0.01f);
    for (int i = 0; i < 300; i++) {
        ak_pid_set_ff_input(&pid, ak_deg2rad(50000.0f));
        (void)ak_pid_update(&pid, 0.0f, 0.0f, 0.001f);
    }
    expect("and never past the ratio, however fast",
           pid.d_max_mult <= 2.0f + 1e-6f && pid.d_max_mult > 1.99f);

    /* The gyro's path: a measurement moving at a steady 6250 deg/s^2 with
     * d_max_gain 35 is the same boost. */
    ak_pid_init(&pid, 0.1f, 0.0f, 0.002f, 0.3f, 1.0f, 0.0f);
    ak_pid_set_d_max(&pid, 2.0f, 0.00008f, 0.0f);
    float meas = 0.0f;
    for (int i = 0; i < 400; i++) {
        meas += ak_deg2rad(6250.0f) * 0.001f;
        (void)ak_pid_update(&pid, 0.0f, meas, 0.001f);
    }
    expect("the D input moving at 6250 deg/s^2 with gain 35 settles at 1.5",
           ak_absf(pid.d_max_mult - 1.5f) < 0.01f);

    dmax_run_t lo = fly_dmax(0.0025f, 0.0f);
    dmax_run_t hi = fly_dmax(0.005f, 0.0f);
    dmax_run_t dm = fly_dmax(0.0025f, 0.005f);
    printf("        still, gyro dither: D term RMS %.6f at D 0.0025, %.6f at "
           "0.005, %.6f with D_MAX 0.0025 -> 0.005\n", (double)lo.d_rms,
           (double)hi.d_rms, (double)dm.d_rms);
    printf("        roll snap: multiplier peak %.3f, D term peak %.4f "
           "(%.4f at D 0.0025, %.4f at 0.005)\n", (double)dm.mult_peak,
           (double)dm.d_peak, (double)lo.d_peak, (double)hi.d_peak);
    expect("holding still, D_MAX's D noise is the low D's, exactly",
           dm.d_rms == lo.d_rms && dm.d_rms < 0.6f * hi.d_rms);
    expect("and a snapped stick takes the multiplier past 1.8 of 2",
           dm.mult_peak > 1.8f);
    expect("so the D term during the snap is well above the low D's",
           dm.d_peak > 1.5f * lo.d_peak);
}

/*
 * Anti-gravity's flight: a quad whose roll is pushed by a torque that grows
 * with the throttle (a centre of gravity off the thrust line), the throttle
 * punched from 0.3 to 0.9 over 50 ms at 1.2 s. Reports the roll rate error
 * integrated over the 0.6 s after the punch, the integral 150 ms into it,
 * and the largest throttle speed and I accelerator the loop saw.
 */
typedef struct {
    float iae;
    float d_peak;
    float i_accel_peak;
    float yaw_accel_peak;
    float i_at_150ms;
    float p_boost_30ms;
    float setpoint_30ms;
} ag_run_t;

static ag_run_t fly_ag(float gain, float stick)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.anti_gravity_gain = gain;
    ak_flight_apply_config(&flight);

    ag_run_t run = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    uint32_t t = 0;
    float rate = 0.0f;
    for (int i = 0; i < 1900; i++) {
        t += 1000u;
        float now_s = (float)i * 0.001f;
        float thr = i < 900 ? 0.0f
                  : (now_s < 1.2f ? 0.3f
                  : (now_s < 1.25f ? 0.3f + (now_s - 1.2f) * 12.0f : 0.9f));
        ak_rc_input_t rc = rc_at(i < 900 ? 0.0f : stick, thr, 1, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        if (i == 1230) {
            run.p_boost_30ms = flight.rate[0].ag_p_boost;
            run.setpoint_30ms = flight.rate_setpoint[0];
        }
        float push = i < 900 ? 0.0f : 0.05f * (flight.cmd.throttle - 0.3f);
        rate += 0.001f * (8.0f * (flight.torque[0] + push) - rate) / 0.09f;
        if (i >= 1200 && i < 1800) {
            run.iae += ak_absf(flight.rate_setpoint[0] - rate) * 0.001f;
        }
        if (i == 1350) {
            run.i_at_150ms = ak_absf(flight.rate[0].integral);
        }
        if (flight.ag.throttle_d > run.d_peak) {
            run.d_peak = flight.ag.throttle_d;
        }
        if (flight.rate[0].ag_i_accel > run.i_accel_peak) {
            run.i_accel_peak = flight.rate[0].ag_i_accel;
        }
        if (flight.rate[2].ag_i_accel > run.yaw_accel_peak) {
            run.yaw_accel_peak = flight.rate[2].ag_i_accel;
        }
    }
    return run;
}

static void test_anti_gravity(void)
{
    for (int rising = 0; rising <= 1; rising++) {
        /* The throttle speed against Betaflight's formula through 0.5 at
         * 0.2 per second: falling, d = 0.2 * (1 - 0.5)^2 = 0.05; rising, that
         * times (1 - 0.5) / 2 = 0.0125. Read once the 5 Hz PT2 has caught the
         * ramp (its lag of about 64 ms moves the throttle 0.013: 10 % covers
         * it). */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        flight.cfg.anti_gravity_gain = 80.0f;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        float d = 0.0f;
        for (int i = 0; i < 2000; i++) {
            t += 1000u;
            float now_s = (float)i * 0.001f;
            float ramp = now_s < 1.0f ? 0.0f : 0.2f * (now_s - 1.0f);
            float thr = i < 900 ? 0.0f : (rising ? 0.3f + ramp : 0.7f - ramp);
            ak_rc_input_t rc = rc_at(0.0f, thr, 1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
            d = flight.ag.throttle_d;
        }
        float inv = 1.0f - flight.cmd.throttle;
        float want = 0.2f * inv * inv * (rising ? inv * 0.5f : 1.0f);
        printf("        throttle %s 0.2/s through %.3f: anti-gravity input "
               "%.4f (formula %.4f)\n", rising ? "rising" : "falling",
               (double)flight.cmd.throttle, (double)d, (double)want);
        expect(rising ? "and rising, with Betaflight's extra low-throttle weight"
                      : "anti-gravity's input is Betaflight's throttle speed, "
                        "within 10 %",
               ak_absf(d - want) < 0.1f * want);
    }

    ag_run_t off = fly_ag(0.0f, 0.0f);
    ag_run_t on = fly_ag(80.0f, 0.0f);
    ag_run_t turning = fly_ag(80.0f, 0.3f);
    printf("        throttle punch 0.3 -> 0.9, roll pushed by the throttle: "
           "rate error %.4f rad without anti-gravity, %.4f at gain 80 "
           "(input peak %.3f, I gain +%.3f on 0.15); integral 150 ms in "
           "%.4f / %.4f\n", (double)off.iae, (double)on.iae,
           (double)on.d_peak, (double)on.i_accel_peak,
           (double)off.i_at_150ms, (double)on.i_at_150ms);
    expect("off by default: nothing added to I or P",
           off.i_accel_peak == 0.0f && off.d_peak == 0.0f);
    /* The mechanism: while the throttle moves, the integral winds faster -
     * measured 0.0011 -> 0.0025 at 150 ms. The effect on the error is small
     * on this plant (measured -5 %): its 90 ms lag puts most of the
     * throttle's push after the throttle has stopped moving and the
     * accelerator has decayed. A quad's faster rate response is where
     * Betaflight tuned it; that is not this plant. */
    expect("at Betaflight's gain 80 the integral winds twice as fast in a punch",
           on.i_at_150ms > 2.0f * off.i_at_150ms);
    expect("and the error the punch leaves is smaller (by at least 3 %)",
           on.iae < 0.97f * off.iae);
    /* P's boost, 30 ms into the punch: the same throttle speed either way,
     * attenuated by |setpoint| / 50 deg/s once the aircraft turns faster. */
    float att = ak_absf(ak_rad2deg(turning.setpoint_30ms)) / 50.0f;
    printf("        P boost 30 ms in: %.4f holding still, %.4f turning at "
           "%.0f deg/s (attenuation %.2f)\n", (double)on.p_boost_30ms,
           (double)turning.p_boost_30ms,
           (double)ak_rad2deg(turning.setpoint_30ms), (double)att);
    expect("P's boost is there holding still and fades by |setpoint| / 50 turning",
           on.p_boost_30ms > 1.001f && att > 1.0f &&
               ak_absf((turning.p_boost_30ms - 1.0f) * att -
                       (on.p_boost_30ms - 1.0f)) <
                   0.01f * (on.p_boost_30ms - 1.0f));
    expect("and yaw's I gets none, as Betaflight's does not",
           on.yaw_accel_peak == 0.0f && on.i_accel_peak > 0.0f);
}

/*
 * Manual wins: with every upgrade on, what reaches the motors and servos in
 * manual is what reaches them with every upgrade off. The sticks step and the
 * throttle punches, which is what feed-forward, RC smoothing, TPA and
 * anti-gravity each act on, and the gyro spins, which is what D_MAX acts on.
 */
static void manual_flight(int upgrades, float out[600][6])
{
    static ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing);
    flight.airframe = 1u;
    flight.rc_cfg.manual_channel = 7u;
    if (upgrades) {
        for (int i = 0; i < 3; i++) {
            flight.cfg.rate_ff[i] = 0.2f;
            flight.cfg.rate_ffd[i] = 0.01f;
            flight.cfg.rate_kd[i] = 0.002f;
            flight.cfg.rate_kd_max[i] = 0.006f;
        }
        flight.cfg.iterm_relax_hz = 15.0f;
        flight.cfg.tpa_rate = 60.0f;
        flight.cfg.rate_center_dps = 200.0f;
        flight.cfg.rate_expo = 0.5f;
        flight.cfg.rc_smooth = 1u;
        flight.cfg.anti_gravity_gain = 80.0f;
    }
    ak_flight_apply_config(&flight);

    uint32_t t = 0;
    for (int i = 0; i < 1600; i++) {
        t += 1000u;
        const int flying = i >= 1000;
        ak_rc_config_t cfg;
        ak_rc_default_config(&cfg);
        ak_rc_input_t rc =
            rc_at(flying && (i / 100) % 2 ? 0.8f : 0.0f,
                  flying ? ((i / 150) % 2 ? 0.9f : 0.2f) : 0.0f, 1, 0, t);
        rc.channel[6] = (uint16_t)(flying ? cfg.max : cfg.min);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = flying ? 2.0f * sinf((float)i * 0.05f) : 0.0f;
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        if (flying) {
            for (int k = 0; k < 4; k++) {
                out[i - 1000][k] = flight.out.motor[k];
            }
            out[i - 1000][4] = flight.out.servo[0];
            out[i - 1000][5] = flight.out.servo[1];
        }
    }
}

static void test_manual_ignores_upgrades(void)
{
    static float off[600][6], on[600][6];
    manual_flight(0, off);
    manual_flight(1, on);
    expect("manual drives the surfaces", off[150][4] != off[50][4]);
    expect("manual: every upgrade on changes nothing at the motors or servos",
           memcmp(off, on, sizeof off) == 0);
}

static void test_flight_angle_mode(void)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    uint32_t t = 0;

    /* Level, disarmed: nothing moves. */
    for (int i = 0; i < 200; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    const ak_outputs_t *o = ak_flight_outputs(&flight);
    expect("disarmed: no motor turns", o->motor[0] == 0.0f && o->motor[1] == 0.0f &&
                                        o->motor[2] == 0.0f && o->motor[3] == 0.0f);

    /* Arm. */
    for (int i = 0; i < 800; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("armed after the hold", ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    /* Angle mode, held at 15 degrees of roll, sticks centred: the controller
     * has to command a negative roll torque to bring it back to level, which
     * in this mixer means the right-hand motors go up. */
    for (int i = 0; i < 200; i++) {
        t += 1000;
        ak_imu_sample_t imu = imu_at(ak_deg2rad(15.0f), 0.0f, t);
        ak_rc_input_t rc = rc_at(0.0f, 0.4f, 1, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    o = ak_flight_outputs(&flight);
    printf("  roll torque %.3f, motors %.3f %.3f %.3f %.3f\n",
           (double)flight.torque[0], (double)o->motor[0], (double)o->motor[1],
           (double)o->motor[2], (double)o->motor[3]);
    expect("angle mode pushes back against an uncommanded roll",
           flight.torque[0] < 0.0f);
    expect("and the mixer leans the other way",
           o->motor[0] > o->motor[2] && o->motor[1] > o->motor[3]);

    /* One unusable sample is a glitch, not a lost sensor: the last good rate
     * is held through it and the aircraft keeps flying. It used to latch a
     * failsafe and stop the motors. */
    ak_imu_sample_t bad = imu_at(0.0f, 0.0f, t += 1000);
    bad.valid = 0;
    ak_rc_input_t rc = rc_at(0.0f, 0.4f, 1, 1, t);
    ak_flight_step(&flight, &bad, &rc, t, t / 1000u);
    expect("one unusable IMU sample is held through, still armed",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
           flight.out.motor[0] > 0.0f);
    for (int i = 0; i < 20; i++) {
        t += 1000;
        ak_imu_sample_t good = imu_at(0.0f, 0.0f, t);
        rc = rc_at(0.0f, 0.4f, 1, 1, t);
        ak_flight_step(&flight, &good, &rc, t, t / 1000u);
    }
    expect("and the next good samples carry on as if nothing happened",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    /* Sensor loss - a run of unusable samples past AK_IMU_LOSS_MS - is a
     * failsafe, even with the receiver still talking. */
    for (uint32_t i = 0; i <= AK_IMU_LOSS_MS; i++) {
        bad = imu_at(0.0f, 0.0f, t += 1000);
        bad.valid = 0;
        rc = rc_at(0.0f, 0.4f, 1, 1, t);
        ak_flight_step(&flight, &bad, &rc, t, t / 1000u);
    }
    expect("loss of the IMU stops the motors",
           ak_flight_state(&flight) == AK_FLIGHT_FAILSAFE &&
           flight.out.motor[0] == 0.0f);
}

/* The same channels with the mode switch thrown the other way: rate mode, which
 * is what a pilot flies a quadrotor with by hand. `rc_at` holds the roll stick
 * and the mode channel, and this sets the other two sticks on top of it. */
static ak_rc_input_t rc_mode(float roll, float pitch, float yaw, float throttle,
                             int arm, int angle_mode, uint32_t time_us)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);

    ak_rc_input_t rc = rc_at(roll, throttle, arm, angle_mode, time_us);
    /* A stick is set the way the receiver reports it: centred is the middle
     * count, and the two ends are the two ends. `pitch` is the command the
     * firmware should read, positive nose up - and a transmitter sends nose up
     * (stick back) as the *low* count, which is why it is negated here. */
    rc.channel[AK_RC_PITCH] =
        pitch <= 0.0f
            ? (uint16_t)((float)cfg.mid - pitch * (float)(cfg.max - cfg.mid))
            : (uint16_t)((float)cfg.mid - pitch * (float)(cfg.mid - cfg.min));
    rc.channel[AK_RC_YAW] =
        yaw >= 0.0f
            ? (uint16_t)((float)cfg.mid + yaw * (float)(cfg.max - cfg.mid))
            : (uint16_t)((float)cfg.mid + yaw * (float)(cfg.mid - cfg.min));
    return rc;
}

/*
 * Rate mode, which no test had ever flown.
 *
 * The mode channel selects one of two flight laws, and until this was written
 * every test passed `angle_mode` as 1 and every simulator session held the
 * mode channel high: the branch a pilot actually flies a quadrotor with - the
 * stick asks for a rotation *rate*, and nothing levels the aircraft - had no
 * evidence beyond the code compiling.
 *
 * What it should do is what the stick says: a full roll stick asks for the
 * configured rate and the mixer rolls the aircraft that way; centring the
 * stick asks for *zero* rate and leaves the attitude alone, which is the whole
 * difference from angle mode; and the pitch and yaw sticks do the same on their
 * own axes, in the direction they are pushed.
 */
static void test_flight_rate_mode(void)
{
    ak_flight_t flight;
    ak_imu_sample_t imu;
    ak_rc_input_t rc;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    uint32_t t = 0;

    /* Armed with the mode switch low, to show the law does not change what
     * arming means. */
    for (int i = 0; i < 1000; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(0, 0, 0, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("it arms in rate mode too",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    /* A full right roll stick: the rate the parameter asks for, and a torque
     * that rolls right. */
    for (int i = 0; i < 50; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(1.0f, 0.0f, 0.0f, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    float max_rate = ak_deg2rad(flight.cfg.max_rate_dps);
    expect("a full roll stick asks for the full rate",
           flight.rate_setpoint[0] > max_rate * 0.99f &&
               flight.rate_setpoint[0] < max_rate * 1.01f);
    expect("and the mixer rolls it that way", flight.torque[0] > 0.0f);

    /* Centred, with the aircraft *tilted*: the commanded rate is zero. That is
     * the difference between the two laws in the sentence a pilot would use -
     * angle mode with a centred stick asks for the rate that would level the
     * aircraft (the test above measures it pushing back), and rate mode asks
     * for nothing at all. The attitude does not enter this law anywhere else
     * either: it is a rate error and nothing more. */
    flight.est.roll = ak_deg2rad(20.0f);
    for (int i = 0; i < 50; i++) {
        t += 1000;
        imu = imu_at(ak_deg2rad(20.0f), 0.0f, t);
        rc = rc_mode(0, 0, 0, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("centring the stick asks for no rotation at all",
           ak_absf(flight.rate_setpoint[0]) < 0.001f);

    /* And a rotation nobody asked for is damped: the sticks are centred and
     * the gyro says the aircraft is rolling, so the loop's only business is to
     * stop it. (What it does *not* do is care where the wings are - the check
     * above, with a tilted aircraft and a zero command, is that half.) */
    for (int i = 0; i < 100; i++) {
        t += 1000;
        imu = imu_at(ak_deg2rad(20.0f), 0.0f, t);
        imu.gyro[0] = ak_deg2rad(100.0f);
        rc = rc_mode(0, 0, 0, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("and a rotation nobody asked for is damped",
           flight.torque[0] < 0.0f);

    /* Forward stick: nose down, which is a negative pitch rate. */
    for (int i = 0; i < 50; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(0, -1.0f, 0, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("a forward pitch stick asks for a nose-down rate",
           flight.rate_setpoint[1] < -max_rate * 0.99f);
    expect("and the mixer pitches it down", flight.torque[1] < 0.0f);

    /* Right stick on the rudder: a right yaw rate. */
    for (int i = 0; i < 50; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(0, 0, 1.0f, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    float yaw_rate = ak_deg2rad(flight.cfg.yaw_rate_dps);
    expect("a right yaw stick asks for a right yaw rate",
           flight.rate_setpoint[2] > yaw_rate * 0.5f);
    expect("and the mixer yaws it right", flight.torque[2] > 0.0f);
}

/*
 * The single-motor wing, flown - the airframe whose yaw column is empty because
 * there is nothing on the aircraft to fill it.
 *
 * `tests/test_mix.c` checks the table. This checks the *loop*, and the two are
 * not the same check, because the mixer already guarantees the output: the yaw
 * column is zero, so the torque is multiplied by zero whatever the control law
 * asks for. A flight core that ran the yaw PID anyway would produce **byte for
 * byte the same motor and servo pulses as one that does not** - every output
 * this file could look at would agree.
 *
 * What differs is the PID's state. A loop handed a demand it can never satisfy
 * does not return zero: it returns a discarded torque and keeps the error it
 * accumulated producing it, so a pilot holding rudder winds up an integral that
 * is invisible while the axis stays unauthorised. That is why these assertions
 * read the setpoint, the torque and the integral rather than the outputs, and
 * why the twin-motor wing is flown beside it: without that comparison, "no yaw
 * torque" cannot be told apart from a stick that was never moved.
 */
static void test_single_motor_wing_flies_without_yaw(void)
{
    ak_flight_t flight;
    ak_imu_sample_t imu;
    ak_rc_input_t rc;
    uint32_t t = 0;

    /* Selected the way the firmware selects it: by the parameter, not by
     * handing `ak_flight_init` a table it would then override. */
    ak_flight_init(&flight, &ak_mixer_quad_x);
    flight.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
    flight.airframe = 7u;
    ak_flight_apply_airframe(&flight);
    ak_flight_set_board_outputs(&flight, 1u, 2u);

    for (int i = 0; i < 1000; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(0, 0, 0, 0.0f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("the single-motor wing arms",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED);
    expect("and it flies the one-motor table, not the quadrotor's",
           flight.mixer == &ak_mixer_elevon_wing_single);

    /* Full right rudder, held for two seconds. On the twin this asks for a yaw
     * rate and gets one; here there is no actuator to ask. */
    for (int i = 0; i < 2000; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(0, 0, 1.0f, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("a rudderless wing is asked for no yaw rate at all",
           flight.rate_setpoint[2] == 0.0f);
    expect("and asks for no yaw torque, however long the stick is held",
           flight.torque[2] == 0.0f);
    expect("and the yaw loop has not wound up against nothing",
           flight.rate[2].integral == 0.0f);

    /* The two axes it does have still answer, which is what stops this test
     * passing for a control law that had stopped responding altogether. */
    for (int i = 0; i < 200; i++) {
        t += 1000;
        imu = imu_at(0.0f, 0.0f, t);
        rc = rc_mode(1.0f, 0.0f, 1.0f, 0.5f, 1, 0, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("a right roll stick still rolls it", flight.torque[0] > 0.0f);
    expect("and the rudder held beside it is still inert",
           flight.torque[2] == 0.0f && flight.rate[2].integral == 0.0f);

    /* The same held rudder on the airframe this one is a copy of. The stick
     * reaches the loop and the loop has an answer, so the silence above is this
     * aircraft's and not the test's. */
    {
        ak_flight_t twin;
        uint32_t tt = 0;

        ak_flight_init(&twin, &ak_mixer_quad_x);
        twin.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
        twin.airframe = 1u;
        ak_flight_apply_airframe(&twin);
        ak_flight_set_board_outputs(&twin, 2u, 2u);
        for (int i = 0; i < 1000; i++) {
            tt += 1000;
            imu = imu_at(0.0f, 0.0f, tt);
            rc = rc_mode(0, 0, 0, 0.0f, 1, 0, tt);
            ak_flight_step(&twin, &imu, &rc, tt, tt / 1000u);
        }
        for (int i = 0; i < 200; i++) {
            tt += 1000;
            imu = imu_at(0.0f, 0.0f, tt);
            rc = rc_mode(0, 0, 1.0f, 0.5f, 1, 0, tt);
            ak_flight_step(&twin, &imu, &rc, tt, tt / 1000u);
        }
        expect("the same rudder on the twin-motor wing is asked for, and yaws",
               twin.rate_setpoint[2] > 0.0f && twin.torque[2] > 0.0f);
    }
}

/*
 * The arming gates: the ones that were there, and the one that was not.
 *
 * An aircraft that is not the right way up must not arm. Betaflight refuses
 * with ARMING_DISABLED_ANGLE (fc/core.c, against its own small_angle) and INAV
 * calls the same condition ARMING_DISABLED_NOT_LEVEL (fc/fc_core.c); both
 * default to 25 degrees. AerialKit had the switch, the throttle and the
 * estimate and no tilt check at all, which on a bench means a board whose
 * alignment is wrong - or one somebody is holding on its side - arms and then
 * flies the correction.
 *
 * Every case here asks the same function the flight core and the console ask,
 * because a second copy of a gate list is a second answer.
 */
static void test_flight_arming_gates(void)
{
    ak_flight_t flight;
    ak_rc_command_t cmd;
    float detail = 0.0f;

    /* No receiver at all: the first gate, and the one the bare bench has. */
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    {
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, 0);
        ak_rc_decode(&rc, &flight.rc_cfg, &cmd);
    }
    expect("no link: the arm check says so",
           ak_flight_arm_check(&flight, &cmd, &detail) == AK_ARM_NO_LINK);

    /*
     * No IMU: the gate the step always had and the check did not.
     *
     * The step returns before its arm logic on an unusable sample, so an
     * aircraft with no IMU has never armed. But the console and the preflight
     * ask ak_flight_arm_check(), and that function did not know - so an IMU
     * that answered at boot, let the estimate converge and then stopped
     * answering read as "would arm" while the step refused. The first case is
     * a core that has never had a sample; the second is the one that had a
     * good estimate and lost its sensor, which is the one the old check got
     * wrong.
     */
    {
        ak_flight_t f;
        /* The Feather's airframe and outputs: the single-motor wing on a
         * board that drives two motors and two servos. */
        ak_flight_init(&f, &ak_mixer_quad_x);
        f.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
        f.airframe = 7u;
        ak_flight_apply_airframe(&f);
        ak_flight_set_board_outputs(&f, 2u, 2u);
        expect("a core that has never had a usable sample refuses for no IMU",
               ak_flight_arm_check(&f, &cmd, &detail) == AK_ARM_NO_IMU);

        uint32_t t = 0;
        for (int i = 0; i < 1500; i++) {
            t += 1000u;
            ak_imu_sample_t level = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t lo = rc_at(0.0f, 0.0f, 0, 1, t);
            ak_flight_step(&f, &level, &lo, t, t / 1000u);
        }
        ak_rc_command_t want;
        ak_rc_input_t up = rc_at(0.0f, 0.0f, 1, 1, t);
        ak_rc_decode(&up, &f.rc_cfg, &want);
        ak_arm_block_t before = ak_flight_arm_check(&f, &want, &detail);

        t += 1000u;
        ak_imu_sample_t dead = imu_at(0.0f, 0.0f, t);
        dead.valid = 0;
        up = rc_at(0.0f, 0.0f, 1, 1, t);
        ak_flight_step(&f, &dead, &up, t, t / 1000u);
        expect("an estimate that converged on a live IMU would arm",
               before == AK_ARM_OK);
        expect("and once the IMU stops, the check refuses for no IMU",
               ak_flight_arm_check(&f, &want, &detail) == AK_ARM_NO_IMU);
        expect("which is the same answer the step gives: it did not arm",
               ak_flight_state(&f) == AK_FLIGHT_DISARMED);
    }

    /*
     * The gate that is not about the aircraft at all: the board's outputs
     * against the airframe's mix.
     *
     * This is the wing's own board - the one whose two servos took the two
     * motors TMR2 was driving - with a quadrotor's mix selected. Every other
     * gate would pass: the link is up, the switch is on, the throttle is down
     * and the estimate is level. It must not arm, and it must say both numbers,
     * because the person reading it is looking at a firmware build and not at a
     * stick.
     */
    {
        uint32_t t = 0;
        ak_flight_t f;

        ak_flight_init(&f, &ak_mixer_quad_x);
        f.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
        /* Two motors and two servos: the wing's own board, which cannot drive a
         * quadrotor's four. */
        ak_flight_set_board_outputs(&f, 2u, 2u);
        for (int i = 0; i < 800; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        cmd = f.cmd;
        expect("a quadrotor's mix on a board with two motors does not arm",
               ak_flight_state(&f) == AK_FLIGHT_DISARMED);
        expect("and the reason is the outputs, not the aircraft",
               ak_flight_arm_check(&f, &cmd, &detail) == AK_ARM_OUTPUTS);
        expect("with both numbers in the flight core for the message",
               f.needed_motors == 4u && f.needed_servos == 0u &&
                   f.board_motors == 2u && f.board_servos == 2u);
    }

    /* And the same board with the mix it was built for: the gate is a
     * comparison, not a prohibition. */
    {
        uint32_t t = 0;
        ak_flight_t f;

        /* The airframe is the parameter that decides which mixer flies, so the
         * wing is selected the way the firmware selects it - not by handing
         * `ak_flight_init` a table it would then override. */
        ak_flight_init(&f, &ak_mixer_quad_x);
        f.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
        f.airframe = 1u;
        ak_flight_apply_airframe(&f);
        ak_flight_set_board_outputs(&f, 2u, 2u);
        for (int i = 0; i < 800; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        expect("and the wing's mix on that board arms",
               ak_flight_state(&f) == AK_FLIGHT_ARMED);
    }

    /*
     * And a board that has not said: the counts are zero and the answer is a
     * refusal rather than an assumption. A gate a board can skip by staying
     * quiet is not a gate.
     */
    {
        ak_flight_t f;

        ak_flight_init(&f, &ak_mixer_quad_x);
        f.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
        expect("a board that has not said what it drives does not arm",
               ak_flight_arm_check(&f, &cmd, &detail) == AK_ARM_OUTPUTS);
    }

    /* Level, switch on, throttle down: ready, and armed after the hold. */
    {
        uint32_t t = 0;
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 800; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        expect("level: it arms", ak_flight_state(&f) == AK_FLIGHT_ARMED);
    }

    /* The gate that was missing: 40 degrees of roll, which passes every other
     * gate - the estimate is converged, the throttle is down, the switch is on.
     * It must not arm, and it must be able to say how far out it is. */
    {
        uint32_t t = 0;
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 3000; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(ak_deg2rad(40.0f), 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        cmd = f.cmd;
        expect("40 degrees of roll: it does not arm",
               ak_flight_state(&f) == AK_FLIGHT_DISARMED);
        expect("and the reason is the tilt",
               ak_flight_arm_check(&f, &cmd, &detail) == AK_ARM_NOT_LEVEL);
        expect("and the number behind it is the tilt it read",
               detail > 39.0f && detail < 41.0f);
        printf("  a tilted aircraft: %d degrees from level, against a limit "
               "of %d\n",
               (int)(detail + 0.5f), (int)(f.cfg.arm_max_tilt_deg + 0.5f));
    }

    /*
     * And the hold that gate starts is a wall-clock delay, not a wait for the
     * filter. `converged` is fifty accelerometer updates - a count, with no
     * term for how wrong the estimate still is - so a 20 degree aircraft, well
     * inside the tilt limit, is cleared to arm while the angle between the
     * estimate's body-up and the accelerometer is still more than ten degrees.
     * The number that matters is the innovation at the millisecond the aircraft
     * actually arms, because that is the estimate the aircraft is flying on. It
     * has to be read from the state machine and not from ak_flight_arm_check():
     * that call is the predicate *beside* the gate, so a check built on it
     * measures the shipped gate no matter what the arming loop does.
     */
    {
        uint32_t t = 0;
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        int ready_ms = -1;
        float innov_at_ready = -1.0f;
        for (int i = 0; i < 3000; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(ak_deg2rad(20.0f), 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
            cmd = f.cmd;
            if (ready_ms < 0 && ak_flight_state(&f) == AK_FLIGHT_ARMED) {
                ready_ms = (int)(t / 1000u);
                innov_at_ready = ak_estimator_innovation_deg(&f.est, imu.accel);
            }
        }
        printf("  a 20 degree aircraft: it arms at %d ms with the estimate "
               "%.1f degrees out\n",
               ready_ms, (double)innov_at_ready);
        expect("20 degrees of roll, inside the tilt limit: it arms with the "
               "estimate under 2 degrees out", innov_at_ready <= 2.0f);
        expect("and the same aircraft still arms",
               ak_flight_state(&f) == AK_FLIGHT_ARMED);
    }

    /* The same aircraft with the check turned off, the way Betaflight's
     * small_angle of 180 turns it off: now it arms, which is what makes the
     * case above a gate rather than a permanent refusal. */
    {
        uint32_t t = 0;
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        f.cfg.arm_max_tilt_deg = 180.0f;
        for (int i = 0; i < 3000; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(ak_deg2rad(40.0f), 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        expect("the same tilt with the check off: it arms",
               ak_flight_state(&f) == AK_FLIGHT_ARMED);
    }

    /* And a gate that was already there still speaks in the same voice. */
    {
        uint32_t t = 0;
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 300; i++) {
            t += 1000;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.5f, 1, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        cmd = f.cmd;
        expect("throttle up: the check names the throttle",
               ak_flight_arm_check(&f, &cmd, &detail) == AK_ARM_THROTTLE);
        expect("and the number behind it is the stick",
               detail > 0.45f && detail < 0.55f);
    }
}

/*
 * The controller slot's own contract: what it answers, and the arming gate's
 * refusal of a family this build cannot fly.
 */
static void test_controller_slot(void)
{
    expect("the slot names the four families, and only pid is built",
           strcmp(ak_ctrl_name(AK_CTRL_PID), "pid") == 0 &&
               strcmp(ak_ctrl_name(AK_CTRL_LQR), "lqr") == 0 &&
               strcmp(ak_ctrl_name(AK_CTRL_MPC), "mpc") == 0 &&
               strcmp(ak_ctrl_name(AK_CTRL_RL), "rl") == 0 &&
               strcmp(ak_ctrl_name(99u), "unknown") == 0 &&
               ak_ctrl_built(AK_CTRL_PID) && !ak_ctrl_built(AK_CTRL_LQR) &&
               !ak_ctrl_built(AK_CTRL_MPC) && !ak_ctrl_built(AK_CTRL_RL));

    /* An armed quad with a roll stick: the slot's answer is what drove the
     * mixer, and it says it is valid. */
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    ak_flight_apply_config(&flight);
    uint32_t t = 0;
    float rate = 0.0f;
    for (int i = 0; i < 1100; i++) {
        t += 1000u;
        ak_rc_input_t rc = rc_at(i >= 1000 ? 0.2f : 0.0f, i < 900 ? 0.0f : 0.5f,
                                 1, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
    }
    expect("armed, the slot's PID answers valid, and its torque is the mixer's",
           ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
               flight.ctrl_out.valid == 1u &&
               flight.ctrl_out.torque[0] == flight.torque[0] &&
               flight.ctrl_out.torque[1] == flight.torque[1] &&
               flight.ctrl_out.torque[2] == flight.torque[2] &&
               ak_absf(flight.torque[0]) > 0.001f &&
               ak_absf(flight.ctrl_out.thrust - flight.cmd.throttle) < 1e-6f);

    /* ctrl_active selecting a family this build cannot fly: refused, with
     * its own reason, with or without a request - and the aircraft stays on
     * the ground. */
    for (uint32_t id = AK_CTRL_LQR; id < AK_CTRL_FAMILIES; id++) {
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        f.cfg.ctrl_active = id;
        ak_flight_apply_config(&f);
        uint32_t tt = 0;
        ak_rc_command_t cmd;
        ak_arm_state_t idle;
        for (int i = 0; i < 1500; i++) {
            tt += 1000u;
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, i >= 50, 0, tt);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, tt);
            ak_flight_step(&f, &imu, &rc, tt, tt / 1000u);
            if (i == 10) {
                ak_flight_arm_state(&f, &f.cmd, &idle);
            }
        }
        cmd = f.cmd;
        int refused = ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_CONTROLLER;
        char what[96];
        snprintf(what, sizeof what,
                 "ctrl_active %u (%s) is refused at the gate, switch off or on",
                 (unsigned)id, ak_ctrl_name(id));
        expect(what, refused && ak_flight_state(&f) == AK_FLIGHT_DISARMED &&
                         !idle.requested &&
                         (idle.flags & AK_ARM_FLAG(AK_ARM_CONTROLLER)) != 0u);
    }
    {
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        f.cfg.ctrl_active = AK_CTRL_LQR;
        ak_flight_apply_config(&f);
        uint32_t tt = 0;
        for (int i = 0; i < 1500; i++) {
            tt += 1000u;
            if (i == 700) {
                f.cfg.ctrl_active = AK_CTRL_PID;
            }
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, i >= 50, 0, tt);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, tt);
            ak_flight_step(&f, &imu, &rc, tt, tt / 1000u);
        }
        expect("and set back to pid, the same aircraft arms",
               ak_flight_state(&f) == AK_FLIGHT_ARMED);
    }
}

/*
 * The supervisor's checks on their own: each trip condition
 * from a synthetic sample, and the edges of each - a run that is exactly at
 * its limit, a run broken by one good sample, an unknown step time, an
 * attitude error in rate mode.
 */
static void test_supervisor_checks(void)
{
    const ak_sup_config_t cfg = { 0.95f, 500u, 3.49f, 300u, 0.785f, 500u };
    const float sp[3] = { 1.0f, 0.0f, 0.0f };
    const float rate[3] = { 1.0f, 0.0f, 0.0f };
    ak_ctrl_output_t good = { { 0.2f, 0.0f, 0.0f }, 0.5f, 1u };
    ak_supervisor_t sup;
    memset(&sup, 0, sizeof sup);
    ak_sup_sample_t s = { &good, sp, rate, -1.0f, 10u, 0, 1000u };

    expect("supervisor: a good step trips nothing",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE);

    ak_ctrl_output_t bad = good;
    const float nan = __builtin_nanf("");
    bad.torque[1] = nan;
    s.out = &bad;
    int nan_torque = ak_sup_check(&sup, &cfg, &s) == AK_SUP_NAN;
    bad = good;
    bad.thrust = __builtin_inff();
    expect("a NaN torque or an infinite thrust trips as nan",
           nan_torque && ak_sup_check(&sup, &cfg, &s) == AK_SUP_NAN);
    bad = good;
    bad.valid = 0u;
    expect("valid = 0 trips as invalid",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_INVALID);

    s.out = &good;
    s.step_us = 501u;
    int over = ak_sup_check(&sup, &cfg, &s) == AK_SUP_OVERRUN;
    s.step_us = 500u;
    int at = ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE;
    s.step_us = UINT32_MAX;
    expect("a step past the deadline trips; at it, or unmeasured, does not",
           over && at && ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE);
    s.step_us = 10u;

    ak_ctrl_output_t pinned = good;
    pinned.torque[0] = 0.96f;
    s.out = &pinned;
    int trips_at = -1;
    for (uint32_t t = 0; t <= 600u; t += 10u) {
        s.now_ms = 2000u + t;
        if (ak_sup_check(&sup, &cfg, &s) == AK_SUP_SATURATED && trips_at < 0) {
            trips_at = (int)t;
        }
    }
    expect("a torque held at the limit trips only once it is past sup_sat_ms",
           trips_at == 510);
    memset(&sup, 0, sizeof sup);
    int broken = -1;
    for (uint32_t t = 0; t <= 1200u; t += 10u) {
        s.now_ms = 4000u + t;
        s.out = (t == 400u) ? &good : &pinned; /* one good sample mid-run */
        if (ak_sup_check(&sup, &cfg, &s) == AK_SUP_SATURATED) {
            broken = (int)t;
            break;
        }
    }
    printf("        saturation run broken at 400 ms trips at %d ms\n", broken);
    expect("and one sample off the limit restarts the run",
           broken == 410 + 510);

    memset(&sup, 0, sizeof sup);
    s.out = &good;
    const float fast[3] = { 0.0f, 0.0f, 0.0f };
    s.rate = fast;                         /* asked for 1 rad/s, doing 0 */
    const ak_sup_config_t tight = { 0.95f, 500u, 0.5f, 300u, 0.785f, 500u };
    trips_at = -1;
    for (uint32_t t = 0; t <= 400u; t += 10u) {
        s.now_ms = 6000u + t;
        if (ak_sup_check(&sup, &tight, &s) == AK_SUP_RATE_ERROR && trips_at < 0) {
            trips_at = (int)t;
        }
    }
    expect("a rate error held past sup_rate_ms trips as rate error",
           trips_at == 310);
    s.rate = rate;

    memset(&sup, 0, sizeof sup);
    s.att_err = 0.9f;
    int att = ak_sup_check(&sup, &cfg, &s) == AK_SUP_ATT_ERROR;
    s.att_err = 0.7f;
    int under = ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE;
    s.att_err = -1.0f;
    expect("an attitude error past sup_att_err trips at once, and only in "
           "angle mode", att && under && ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE);
    s.kill = 1;
    expect("the pilot's switch low trips as kill switch",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_KILL);
    expect("every reason has a name",
           strcmp(ak_sup_reason_name(AK_SUP_RATE_ERROR), "rate error") == 0 &&
               strcmp(ak_sup_reason_name(AK_SUP_KILL), "kill switch") == 0 &&
               strcmp(ak_sup_state_name(AK_SUP_TRIPPED), "tripped") == 0);
}

/*
 * The fault injector (`chaos`, test builds only: it is defined
 * here and nowhere in the firmware). Until `fault_at` steps it flies the roll
 * axis properly - the plant's inverse gain and a little proportional - and
 * from then on it does the one wrong thing it was told to.
 */
enum {
    CHAOS_NONE, CHAOS_NAN, CHAOS_INVALID, CHAOS_OVERRUN, CHAOS_SATURATE,
    CHAOS_STALL, CHAOS_HEAL
};

typedef struct {
    int fault;
    int steps;
    int fault_at;
    int resets;
} chaos_t;

static uint32_t chaos_clock_us;

static uint32_t chaos_clock(void)
{
    return chaos_clock_us;
}

static void chaos_reset(ak_controller_t *c)
{
    /* Counted only once it has flown: a disarmed core resets the active
     * controller every step, and those are not the resets under test. */
    chaos_t *k = (chaos_t *)c->state;
    if (k->steps > 0) {
        k->resets++;
    }
}

static void chaos_step(ak_controller_t *c, const ak_ctrl_input_t *in,
                       const ak_ctrl_setpoint_t *sp, ak_ctrl_output_t *out)
{
    chaos_t *k = (chaos_t *)c->state;
    k->steps++;
    for (int i = 0; i < 3; i++) {
        out->torque[i] = 0.125f * sp->rate_sp[i] +
                         0.3f * (sp->rate_sp[i] - in->rate[i]);
    }
    out->thrust = sp->throttle;
    out->valid = 1u;
    if (k->steps < k->fault_at) {
        return;
    }
    switch (k->fault) {
    case CHAOS_NAN:
        out->torque[0] = __builtin_nanf("");
        break;
    case CHAOS_INVALID:
        out->valid = 0u;
        break;
    case CHAOS_OVERRUN:
        chaos_clock_us += 2000u;     /* a step that took 2 ms */
        break;
    case CHAOS_SATURATE:
        /* On yaw, which this plant does not model: pinned at the limit with
         * no rate error to trip first, so saturation is what is tested. */
        out->torque[2] = 1.0f;
        break;
    case CHAOS_STALL:
        out->torque[0] = 0.0f;       /* asked for a rate, does nothing */
        break;
    default:
        break;
    }
}

typedef struct {
    ak_sup_state_t  before;     /* the state just before the fault */
    ak_sup_state_t  state;      /* at the end */
    ak_sup_reason_t reason;
    int             trip_ms;    /* ms after the fault began, -1 never */
    float           jump;       /* largest torque step, trip to +50 ms */
    float           err_after;  /* |rate error| 500 ms after the trip */
    int             resets;
    uint32_t        trips;      /* the supervisor's trip count at the end */
    uint8_t         logged;     /* the record's supervisor byte at the end */
} chaos_run_t;

static chaos_run_t fly_chaos(int fault, float stick, int angle,
                             float att_err_deg, uint32_t ctrl_channel,
                             int switch_low_at, int switch_high_at,
                             int disarm_at)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.cfg.sup_att_err_deg = att_err_deg;
    flight.rc_cfg.ctrl_channel = ctrl_channel;
    ak_flight_apply_config(&flight);
    chaos_t k = { fault, 0, 1 << 30, 0 };
    ak_controller_t chaos = { "chaos", 0u, 0, chaos_reset, chaos_step, &k };
    ak_flight_set_controller(&flight, &chaos);
    ak_flight_clock_hook(chaos_clock);
    chaos_clock_us = 0u;

    chaos_run_t run = { AK_SUP_IDLE, AK_SUP_IDLE, AK_SUP_NONE, -1, 0.0f, 0.0f, 0, 0u, 0u };
    uint32_t t = 0;
    float rate = 0.0f, prev = 0.0f;
    int trip_step = -1;
    const int fault_ms = 1300;
    for (int i = 0; i < 2200; i++) {
        t += 1000u;
        if (i == 1000) {
            k.fault_at = k.steps + (fault_ms - 1000);
        }
        int high = !(switch_low_at >= 0 && i >= switch_low_at &&
                     (switch_high_at < 0 || i < switch_high_at));
        int arm = !(disarm_at >= 0 && i >= disarm_at && i < disarm_at + 20);
        ak_rc_input_t rc = rc_at(i >= 1000 ? stick : 0.0f, i < 900 ? 0.0f : 0.5f,
                                 arm, angle, t);
        if (disarm_at >= 0 && i >= disarm_at && i < disarm_at + 20) {
            rc = rc_at(0.0f, 0.0f, 0, angle, t);
        }
        if (ctrl_channel != 0u) {
            ak_rc_config_t cfg;
            ak_rc_default_config(&cfg);
            rc.channel[ctrl_channel - 1u] = (uint16_t)(high ? cfg.max : cfg.min);
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = rate;
        if (i == fault_ms - 1) {
            run.before = flight.sup.state;
        }
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
        if (trip_step < 0 && flight.sup.state == AK_SUP_TRIPPED) {
            trip_step = i;
            run.trip_ms = i - fault_ms + 1;
            run.reason = flight.sup.reason;
        }
        if (trip_step >= 0 && i >= trip_step && i <= trip_step + 50) {
            float jump = ak_absf(flight.torque[0] - prev);
            if (jump > run.jump) {
                run.jump = jump;
            }
        }
        if (trip_step >= 0 && i == trip_step + 500) {
            run.err_after = ak_absf(flight.rate_setpoint[0] - rate);
        }
        prev = flight.torque[0];
    }
    run.state = flight.sup.state;
    run.resets = k.resets;
    run.trips = flight.sup.trips;
    {
        uint8_t flags = 0u;
        int8_t shadow[3];
        ak_flight_log_supervisor(&flight, &run.logged, shadow, &flags);
    }
    ak_flight_clock_hook(0);
    return run;
}

static void test_supervisor_in_flight(void)
{
    /* Each fault, flown: a 0.2 roll stick on the quad, the fault 300 ms
     * after the stick moves. The bound on the trip's discontinuity is 0.02
     * of the mix: the transfer is designed to be exact (zero), and 0.02 is
     * what one step of the PID's own response may add on top. */
    const float bound = 0.02f;
    struct { int fault; float stick; int angle; float att; ak_sup_reason_t want;
             const char *name; } cases[] = {
        { CHAOS_NAN, 0.2f, 0, 45.0f, AK_SUP_NAN, "nan" },
        { CHAOS_INVALID, 0.2f, 0, 45.0f, AK_SUP_INVALID, "invalid" },
        { CHAOS_OVERRUN, 0.2f, 0, 45.0f, AK_SUP_OVERRUN, "overrun" },
        { CHAOS_SATURATE, 0.2f, 0, 45.0f, AK_SUP_SATURATED, "saturated" },
        { CHAOS_STALL, 0.3f, 0, 45.0f, AK_SUP_RATE_ERROR, "rate error" },
    };
    for (unsigned c = 0; c < sizeof cases / sizeof cases[0]; c++) {
        chaos_run_t r = fly_chaos(cases[c].fault, cases[c].stick, cases[c].angle,
                                  cases[c].att, 0u, -1, -1, -1);
        printf("        chaos %-10s supervising before: %d; tripped %d ms in as "
               "\"%s\"; largest torque step %.5f; rate error 500 ms later %.4f "
               "rad/s\n", cases[c].name, r.before == AK_SUP_ACTIVE, r.trip_ms,
               ak_sup_reason_name(r.reason), (double)r.jump,
               (double)r.err_after);
        char what[128];
        snprintf(what, sizeof what, "chaos %s: the PID takes over for the "
                 "right reason, bumpless (< %.2f), and recovers", cases[c].name,
                 (double)bound);
        expect(what, r.before == AK_SUP_ACTIVE && r.reason == cases[c].want &&
                         r.state == AK_SUP_TRIPPED && r.jump < bound &&
                         r.err_after < 0.15f);
    }
    {
        /* Attitude error, in angle mode: a full stick asks for more tilt
         * than sup_att_err_deg 20 allows (the IMU here holds level), so the
         * trip is the moment the stick moves - not a timed run. */
        chaos_run_t r = fly_chaos(CHAOS_NONE, 1.0f, 1, 20.0f, 0u, -1, -1, -1);
        printf("        chaos attitude   tripped as \"%s\"\n",
               ak_sup_reason_name(r.reason));
        expect("chaos attitude error: an angle-mode error past the bound trips",
               r.reason == AK_SUP_ATT_ERROR && r.state == AK_SUP_TRIPPED);
    }
    {
        /* The kill switch, and the pilot's re-enable: CH7 low at 1.5 s, high
         * again at 1.8 s; the controller never faults. */
        chaos_run_t r = fly_chaos(CHAOS_NONE, 0.2f, 0, 45.0f, 7u, 1500, 1800, -1);
        printf("        chaos kill switch tripped %d ms after its fault time as "
               "\"%s\"; at the end %s, %d reset(s)\n", r.trip_ms,
               ak_sup_reason_name(r.reason), ak_sup_state_name(r.state),
               r.resets);
        expect("the kill switch hands the mixer to the PID, bumpless",
               r.reason == AK_SUP_KILL && r.trip_ms == 201 && r.jump < bound);
        expect("and low then high again re-enables the controller, from a reset",
               r.state == AK_SUP_ACTIVE && r.resets == 1);
    }
    {
        /* A latch is a latch: a NaN trip with no switch configured stays on
         * the PID though the controller is healthy again... */
        chaos_run_t held = fly_chaos(CHAOS_NAN, 0.2f, 0, 45.0f, 0u, -1, -1, -1);
        /* ... and a disarm releases it. */
        chaos_run_t released = fly_chaos(CHAOS_NAN, 0.2f, 0, 45.0f, 0u, -1, -1, 1600);
        /* ... nor with the switch held high: re-enabling wants it to go
         * low and back, an edge, not a level. */
        chaos_run_t high = fly_chaos(CHAOS_NAN, 0.2f, 0, 45.0f, 7u, -1, -1, -1);
        expect("a trip latches with no switch to release it",
               held.state == AK_SUP_TRIPPED);
        expect("and the record's supervisor column says tripped, for a NaN",
               AK_LOG_SUP_STATE(held.logged) == AK_SUP_TRIPPED &&
                   AK_LOG_SUP_REASON(held.logged) == AK_SUP_NAN);
        expect("and with the switch held high it stays latched: an edge, not a level",
               high.state == AK_SUP_TRIPPED && high.reason == AK_SUP_NAN &&
                   high.trips == 1u && high.resets == 0);
        expect("and disarming releases it, the controller reset for its next "
               "flight", released.state != AK_SUP_TRIPPED && released.resets >= 1);
    }
    {
        /* The PID as the active controller: the supervisor stays idle and
         * the flight is the one the PID alone flies. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        for (int i = 0; i < 1200; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(i >= 1000 ? 0.2f : 0.0f, i < 900 ? 0.0f : 0.5f,
                                     1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        expect("with the PID active the supervisor is idle",
               ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
                   flight.sup.state == AK_SUP_IDLE && flight.sup.trips == 0u);
    }
}

/*
 * The shadow slot and the log's version 5 columns, through the
 * accessor main.c fills the record with. A quad flies the PID with a roll
 * stick; the shadow is the fault injector, healthy and then answering NaN.
 */
static void test_shadow_slot(void)
{
    struct {
        int with_shadow;
        float torque_end;
        float servo_end;
        int ran, valid;
        int8_t shadow_pct;
        uint8_t flags;
        int nan_ran, nan_valid;
        int8_t nan_pct;
    } r[2];
    for (int k = 0; k < 2; k++) {
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_quad_x);
        ak_flight_apply_config(&flight);
        chaos_t c = { CHAOS_NAN, 0, 1 << 30, 0 };
        ak_controller_t chaos = { "chaos", 0u, 0, chaos_reset, chaos_step, &c };
        if (k == 1) {
            ak_flight_set_shadow(&flight, &chaos);
        }
        uint32_t t = 0;
        float rate = 0.0f;
        for (int i = 0; i < 1400; i++) {
            t += 1000u;
            if (i == 1200) {
                c.fault_at = c.steps + 1;   /* the shadow starts answering NaN */
            }
            ak_rc_input_t rc = rc_at(i >= 1000 ? 0.2f : 0.0f, i < 900 ? 0.0f : 0.5f,
                                     1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            imu.gyro[0] = rate;
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
            rate += 0.001f * (8.0f * flight.torque[0] - rate) / 0.09f;
            if (i == 1100) {
                uint8_t sup = 0u, flags = 0u;
                int8_t shadow[3];
                ak_flight_log_supervisor(&flight, &sup, shadow, &flags);
                r[k].ran = flight.shadow_ran;
                r[k].valid = flight.shadow_valid;
                r[k].shadow_pct = shadow[0];
                r[k].flags = flags;
                /* what the chaos controller answers on this input */
                float want = 0.125f * flight.rate_setpoint[0] +
                             0.3f * (flight.rate_setpoint[0] - flight.gyro[0]);
                r[k].with_shadow = (int)(want * 100.0f + (want >= 0 ? 0.5f : -0.5f));
            }
        }
        uint8_t sup = 0u, flags = 0u;
        int8_t shadow[3] = { 1, 1, 1 };
        ak_flight_log_supervisor(&flight, &sup, shadow, &flags);
        r[k].nan_ran = (flags & AK_LOG_SHADOW) != 0;
        r[k].nan_valid = (flags & AK_LOG_SHADOW_VALID) != 0;
        r[k].nan_pct = shadow[0];
        r[k].torque_end = flight.torque[0];
        r[k].servo_end = flight.out.motor[0];
        expect(k == 0 ? "no shadow: the supervisor column packs idle, nothing tripped"
                      : "a shadow does not touch the supervisor either",
               AK_LOG_SUP_STATE(sup) == AK_SUP_IDLE &&
                   AK_LOG_SUP_REASON(sup) == AK_SUP_NONE);
    }
    printf("        shadow slot: chaos as shadow answered %d %% of roll, logged "
           "%d %% (flags 0x%02x); after its NaN, logged %d %% with valid %d; the "
           "roll torque %.6f with the shadow, %.6f without\n",
           r[1].with_shadow, r[1].shadow_pct, r[1].flags, r[1].nan_pct,
           r[1].nan_valid, (double)r[1].torque_end, (double)r[0].torque_end);
    expect("with no shadow, the record says so: no shadow flag, torque 0",
           !r[0].ran && (r[0].flags & (AK_LOG_SHADOW | AK_LOG_SHADOW_VALID)) == 0u &&
               r[0].shadow_pct == 0);
    expect("a shadow is stepped and its answer logged next to the active one",
           r[1].ran && r[1].valid &&
               (r[1].flags & (AK_LOG_SHADOW | AK_LOG_SHADOW_VALID)) ==
                   (AK_LOG_SHADOW | AK_LOG_SHADOW_VALID) &&
               r[1].shadow_pct == r[1].with_shadow && r[1].shadow_pct != 0);
    expect("a shadow's NaN is logged as invalid, 0, never as a number",
           r[1].nan_ran && !r[1].nan_valid && r[1].nan_pct == 0);
    expect("and the shadow never reaches the mixer: the flight is the same to the bit",
           r[1].torque_end == r[0].torque_end && r[1].servo_end == r[0].servo_end);

    {
        /* ctrl_shadow: the PID beside a supervised controller is the PID's
         * own fallback answer; a family the build lacks is no shadow. */
        ak_flight_t f;
        flight_with_outputs(&f, &ak_mixer_quad_x);
        f.cfg.ctrl_shadow = AK_CTRL_PID + 1u;
        ak_flight_apply_config(&f);
        chaos_t c = { CHAOS_NONE, 0, 1 << 30, 0 };
        ak_controller_t chaos = { "chaos", 0u, 0, chaos_reset, chaos_step, &c };
        ak_flight_set_controller(&f, &chaos);
        uint32_t t = 0;
        for (int i = 0; i < 1100; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(i >= 1000 ? 0.2f : 0.0f, i < 900 ? 0.0f : 0.5f,
                                     1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        int pid_shadow = f.shadow_ran && f.shadow_valid &&
                         f.shadow_out.torque[0] == f.pid_fallback_out.torque[0] &&
                         f.shadow_out.torque[0] != f.torque[0];
        f.cfg.ctrl_shadow = AK_CTRL_LQR + 1u;
        t += 1000u;
        ak_rc_input_t rc = rc_at(0.2f, 0.5f, 1, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        expect("ctrl_shadow 1 logs the PID beside a supervised controller",
               pid_shadow);
        expect("and a shadow family the build lacks is no shadow at all",
               !f.shadow_ran);
    }
}


/*
 * The gates as a list, not just as the first thing in the way.
 *
 * `ak_flight_arm_check` answers the gate's question - "would this request be
 * honoured, and if not, what is the first thing to fix" - and its order is
 * pinned by the console's own sentences. A bench needs the other question:
 * *everything* that is in the way, so a pilot is not sent round the loop one
 * switch at a time. `ak_flight_arm_state` answers that, and these cases hold it
 * to the same gates: the first flag it reports, in the enum's order, is exactly
 * what `ak_flight_arm_check` returns.
 *
 * The one gate that is not a flag is the one that is not a fault: a switch that
 * is off. `requested` carries that fact, and the mask must never contain
 * AK_ARM_NOT_REQUESTED - a mask that did would make "the pilot has not asked"
 * read as "the aircraft is not ready".
 */
static void test_flight_arm_flags(void)
{
    ak_flight_t f;
    ak_rc_command_t cmd;

    /* A request with no receiver: one hardware gate, and no stick gates at
     * all, because the request cannot be evaluated against a link that is not
     * there. */
    {
        ak_arm_state_t state;

        ak_flight_init(&f, &ak_mixer_quad_x);
        ak_flight_set_board_outputs(&f, 4u, 2u);
        f.imu_valid = 1;
        f.arm_released = 1;
        f.est.converged = 1; /* so the only gate left is the link itself */
        {
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, 0);
            ak_rc_decode(&rc, &f.rc_cfg, &cmd);
        }
        ak_flight_arm_state(&f, &cmd, &state);
        expect("no link: the mask names exactly that one gate",
               state.flags == AK_ARM_FLAG(AK_ARM_NO_LINK));
        expect("and the request is still recorded", state.requested == 1);
        expect("the check agrees",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NO_LINK);
        expect("NOT_REQUESTED is never a bit in the mask",
               (state.flags & AK_ARM_FLAG(AK_ARM_NOT_REQUESTED)) == 0u);
    }

    /* A converged, level aircraft with the switch off: nothing is disabled,
     * and nothing was asked. */
    {
        ak_arm_state_t state;
        uint32_t t = 0;

        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 800; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        cmd = f.cmd;
        ak_flight_arm_state(&f, &cmd, &state);
        expect("switch off on a healthy aircraft: the mask is empty",
               state.flags == 0u);
        expect("and the reason there is no request is recorded",
               state.requested == 0);
        expect("the check says the switch is off, not that something is wrong",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_REQUESTED);
    }

    /* Three things at once: the switch asks, has not been seen off since
     * power-up, the throttle is up, and the aircraft is 40 degrees over. The
     * old check could only name one of them; the mask names all three, and the
     * check still names the first one it always did. */
    {
        ak_arm_state_t state;
        uint32_t t = 0;

        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 2500; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(ak_deg2rad(40.0f), 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        {
            ak_rc_input_t rc = rc_at(0.0f, 0.5f, 1, 1, t);
            ak_rc_decode(&rc, &f.rc_cfg, &cmd);
        }
        f.arm_released = 0; /* the switch was already on at power-up */

        ak_flight_arm_state(&f, &cmd, &state);
        expect("three blockers are all reported",
               state.flags == (AK_ARM_FLAG(AK_ARM_SWITCH_HELD) |
                               AK_ARM_FLAG(AK_ARM_THROTTLE) |
                               AK_ARM_FLAG(AK_ARM_NOT_LEVEL)));
        expect("the throttle number comes with the throttle flag",
               state.throttle > 0.45f && state.throttle < 0.55f);
        expect("and the tilt with the tilt flag, as the angle it read",
               state.tilt_deg > 39.0f && state.tilt_deg < 41.0f);
        expect("the check keeps its order: the switch first",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_SWITCH_HELD);

        f.arm_released = 1;
        expect("with the switch seen off, the throttle is next",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_THROTTLE);

        {
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_rc_decode(&rc, &f.rc_cfg, &cmd);
        }
        expect("and with the throttle down, the tilt",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_LEVEL);
        ak_flight_arm_state(&f, &cmd, &state);
        expect("the mask now holds only the tilt",
               state.flags == AK_ARM_FLAG(AK_ARM_NOT_LEVEL));
    }

    /* An estimate that has never seen the accelerometer: convergence is the
     * blocker, and a tilt read from that estimate is not a reading, so the
     * mask must not also claim NOT_LEVEL. */
    {
        ak_arm_state_t state;

        flight_with_outputs(&f, &ak_mixer_quad_x);
        f.link_live = 1; /* a live link, so convergence is the only gate */
        {
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, 0);
            ak_rc_decode(&rc, &f.rc_cfg, &cmd);
        }
        ak_flight_arm_state(&f, &cmd, &state);
        expect("an unconverged estimate blocks for convergence alone",
               state.flags == AK_ARM_FLAG(AK_ARM_NOT_CONVERGED));
        expect("and the check says the same",
               ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_CONVERGED);
    }

    /* Ready: an armed request on a level, converged aircraft flags nothing.
     * This is the case a mask with a sticky bit would fail. */
    {
        ak_arm_state_t state;
        uint32_t t = 0;

        flight_with_outputs(&f, &ak_mixer_quad_x);
        for (int i = 0; i < 800; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 1, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        {
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
            ak_rc_decode(&rc, &f.rc_cfg, &cmd);
        }
        ak_flight_arm_state(&f, &cmd, &state);
        expect("a level aircraft with the throttle down flags nothing",
               state.flags == 0u && state.requested == 1);
        expect("and the check is ready", ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_OK);
    }

    /* The hardware gates are reported with or without a request - a bench asks
     * why it would not arm while the switch is still off. */
    {
        ak_arm_state_t state;
        ak_rc_input_t rc;
        ak_rc_command_t off;

        ak_flight_init(&f, &ak_mixer_quad_x);
        /* No outputs and no IMU either, deliberately: all three hardware gates
         * at once. A board that has said nothing is `known == 0`; the counts are
         * cleared too because `ak_flight_init` deliberately leaves them alone -
         * they are a board fact, not a core one. */
        f.board_outputs_known = 0;
        f.board_motors = 0;
        f.board_servos = 0;
        f.imu_valid = 0;
        rc = rc_at(0.0f, 0.0f, 0, 1, 0);
        ak_rc_decode(&rc, &f.rc_cfg, &off);
        ak_flight_arm_state(&f, &off, &state);
        expect("no outputs, no IMU and no link are all reported",
               state.flags == (AK_ARM_FLAG(AK_ARM_OUTPUTS) |
                               AK_ARM_FLAG(AK_ARM_NO_IMU) |
                               AK_ARM_FLAG(AK_ARM_NO_LINK)));
        expect("and a request was not needed to see them",
               state.requested == 0);
        expect("while the check still refuses, hardware first",
               ak_flight_arm_check(&f, &off, 0) == AK_ARM_OUTPUTS);
    }
}

/*
 * Drive a level, disarmed aircraft at `period_us` until the arming gate's hold
 * first moves off zero, then take one more step and return what that step added
 * to it.
 *
 * The number that comes back is the unit the gate counts in - microseconds of
 * accounted-for sensor time while the innovation is inside the band - and it is
 * the one thing phase 1.4 changed about the gate. Reading it here rather than
 * through the state machine is deliberate: the two rates differ in how long the
 * estimator takes to settle, so which *step* an aircraft arms on is a different
 * question from what the hold is measured in, and this asks the second one.
 */
static uint32_t gate_step_at(uint32_t period_us)
{
    uint32_t t = 0;
    ak_flight_t f;

    flight_with_outputs(&f, &ak_mixer_quad_x);
    ak_flight_set_loop_period_us(&f, period_us);

    for (int i = 0; i < 20000; i++) {
        ak_imu_sample_t imu;
        ak_rc_input_t   rc;
        uint32_t        before;

        t += period_us;
        imu = imu_at(0.0f, 0.0f, t);
        rc  = rc_at(0.0f, 0.0f, 0, 0, t);
        ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        if (f.arm_innov_us == 0u) {
            continue;
        }
        before = f.arm_innov_us;
        t += period_us;
        imu = imu_at(0.0f, 0.0f, t);
        rc  = rc_at(0.0f, 0.0f, 0, 0, t);
        ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        return f.arm_innov_us - before;
    }
    return 0u;
}

/*
 * Phase 1.4: the loop's period is a number the aircraft states rather than the
 * compile-time constant every part of the firmware used to read.
 *
 * Two consequences are checked here, and both of them are the kind that would
 * otherwise fail silently on a board nobody has:
 *
 * 1. **The arming gate's hold is a millisecond of time, not a count of steps.**
 *    It was `arm_innov_ms` and counted steps, which made the deadline a
 *    function of the loop's rate: at four kilohertz the same millisecond would
 *    have been four steps and the gate would have opened four times sooner,
 *    with nothing about the aircraft changed. The deadband comment in
 *    ak_flight.h says as much; this is the test that keeps it true.
 *
 * 2. **The catch-up budget scales with the period.** With `max_dt_ms` at zero -
 *    a configuration only a test can reach, since the table refuses one - the
 *    step bound falls back to the loop's own period, so the budget is sixteen
 *    periods however long a period is.
 */
static void test_the_loop_period_is_stated_not_assumed(void)
{
    ak_flight_t f;

    ak_flight_init(&f, &ak_mixer_quad_x);
    f.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
    expect("a core that has been told nothing runs at the compile-time period",
           f.loop_period_us == AK_FLIGHT_LOOP_US);

    ak_flight_set_loop_period_us(&f, 4000u);
    expect("a period is taken as given", f.loop_period_us == 4000u);
    ak_flight_set_loop_period_us(&f, 250u);
    expect("and a four-kilohertz one too", f.loop_period_us == 250u);
    ak_flight_set_loop_period_us(&f, 1u);
    expect("one below the core's floor is clamped up to it",
           f.loop_period_us == AK_FLIGHT_LOOP_MIN_US);
    ak_flight_set_loop_period_us(&f, 1000000u);
    expect("and one above its ceiling down to that",
           f.loop_period_us == AK_FLIGHT_LOOP_MAX_US);

    /* The gate, at the two rates. A step adds its own interval, so a
     * four-kilohertz loop needs four of them for the millisecond a
     * one-kilohertz loop gets in one. */
    expect("a one-kilohertz loop adds a millisecond of hold per step",
           gate_step_at(AK_FLIGHT_LOOP_US) == 1000u);
    expect("and a four-kilohertz loop adds a quarter of one",
           gate_step_at(250u) == 250u);

    {
        uint32_t t = 0;
        ak_flight_t g;
        uint32_t at_the_ceiling = 0u;
        int saw_zero = 0;

        flight_with_outputs(&g, &ak_mixer_quad_x);
        for (int i = 0; i < 2000; i++) {
            ak_imu_sample_t imu;
            ak_rc_input_t   rc;

            t += 1000u;
            imu = imu_at(0.0f, 0.0f, t);
            rc  = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_flight_step(&g, &imu, &rc, t, t / 1000u);
        }
        expect("a level aircraft has accumulated a hold", g.arm_innov_us > 0u);

        /* A step short of the second, so what happens next shows the ceiling
         * rather than the increment. The ceiling is "stop adding once a second
         * is accounted for", so the value lands somewhere in the last step's
         * interval and stays there - which is the property that matters: a hold
         * that only ever grew would answer "has this ever been still" rather
         * than "has this been still". */
        g.arm_innov_us = 999999u;
        for (int i = 0; i < 2; i++) {
            ak_imu_sample_t imu;
            ak_rc_input_t   rc;

            t += 1000u;
            imu = imu_at(0.0f, 0.0f, t);
            rc  = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_flight_step(&g, &imu, &rc, t, t / 1000u);
            if (i == 0) {
                expect("the hold stops at a second rather than counting for "
                       "ever", g.arm_innov_us >= 1000000u);
                at_the_ceiling = g.arm_innov_us;
            }
        }
        expect("and a step past it adds nothing", g.arm_innov_us == at_the_ceiling);

        /* And a disturbance the filter cannot hide starts it again. Read as
         * "was zero at some point during the upset" rather than as a final
         * value, because a long enough upset lets the estimate catch up and the
         * hold legitimately begin again. */
        for (int i = 0; i < 200; i++) {
            ak_imu_sample_t imu;
            ak_rc_input_t   rc;

            t += 1000u;
            imu = imu_at(ak_deg2rad(60.0f), 0.0f, t);
            rc  = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_flight_step(&g, &imu, &rc, t, t / 1000u);
            if (g.arm_innov_us == 0u) {
                saw_zero = 1;
            }
        }
        expect("and sixty degrees of upset starts it again from zero", saw_zero);
    }

    /* The catch-up budget, with the step bound falling back to the loop's own
     * period. Half a second of gap against a budget of sixteen periods: 496 000
     * microseconds dropped on the four-kilohertz loop and 484 000 on the
     * one-kilohertz one, which is the difference the fallback makes and is
     * arithmetic a reader can do without the firmware. */
    static const struct { uint32_t period_us; uint32_t dropped_us; } budget[] = {
        { 1000u, 484000u },
        {  250u, 496000u },
    };
    for (unsigned i = 0; i < sizeof budget / sizeof budget[0]; i++) {
        ak_flight_t g;
        uint32_t    t = 0;

        flight_with_outputs(&g, &ak_mixer_quad_x);
        g.cfg.max_dt_ms = 0u;
        ak_flight_set_loop_period_us(&g, budget[i].period_us);

        /* One sample to latch the interval's start, then the gap. */
        for (int n = 0; n < 2; n++) {
            ak_imu_sample_t imu;
            ak_rc_input_t   rc;

            t += (n == 0) ? budget[i].period_us : 500000u;
            imu = imu_at(0.0f, 0.0f, t);
            rc  = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_flight_step(&g, &imu, &rc, t, t / 1000u);
        }
        expect("the step bound falls back to the loop's own period",
               g.timing.dropped_us == budget[i].dropped_us);
        expect("and the surplus is counted as catch-up, not run",
               g.timing.catchup_steps == 15u);
    }
}

/* Pack 16 channels the way the receiver does, so the decoder is checked
 * against frames built from the wire description rather than from itself. */
static uint8_t pack_crsf(uint8_t *frame, const uint16_t channels[AK_CRSF_CHANNELS],
                         uint8_t address, uint8_t type)
{
    uint8_t payload[22];
    for (int i = 0; i < 22; i++) {
        payload[i] = 0;
    }
    /* Sixteen eleven-bit channels are twenty-two bytes exactly, and the last
     * one ends on the last bit of the last byte - so a byte-wise unpack (which
     * is what this was) writes a third byte past the end of the array for the
     * final channel. It wrote zero there every time, which is why nothing ever
     * noticed; running the suite under -fsanitize=undefined is what did. Bit by
     * bit cannot leave the payload: bit + 10 is 175 for the last channel. */
    for (int n = 0; n < AK_CRSF_CHANNELS; n++) {
        unsigned bit = (unsigned)n * 11u;
        uint32_t value = (uint32_t)channels[n] & 0x7FFu;
        for (unsigned b = 0; b < 11u; b++) {
            if ((value >> b) & 1u) {
                payload[(bit + b) / 8u] |= (uint8_t)(1u << ((bit + b) % 8u));
            }
        }
    }

    frame[0] = address;
    frame[1] = 2 + 22; /* type + payload + crc */
    frame[2] = type;
    for (int i = 0; i < 22; i++) {
        frame[3 + i] = payload[i];
    }
    frame[25] = ak_crsf_crc8(&frame[2], 23);
    return 26;
}

/* And a link-statistics frame the same way: from the ten bytes of the frame's
 * own layout, not from the struct the decoder fills in. It is shorter than a
 * channel frame - twelve bytes of length field rather than twenty-four - which
 * is the whole reason the decoder has to check the length as well as the type. */
static uint8_t pack_crsf_stats(uint8_t *frame, const uint8_t stats[10])
{
    frame[0] = 0xC8;
    frame[1] = 2 + 10; /* type + payload + crc */
    frame[2] = AK_CRSF_TYPE_LINK_STATISTICS;
    for (int i = 0; i < 10; i++) {
        frame[3 + i] = stats[i];
    }
    frame[13] = ak_crsf_crc8(&frame[2], 11);
    return 14;
}

static void test_crsf(void)
{
    uint16_t channels[AK_CRSF_CHANNELS];
    uint8_t frame[AK_CRSF_MAX_FRAME];

    /* The hand-checkable packing cases first: all ones packs to all 0xFF, and
     * channel n starts at bit 11n. */
    uint8_t payload[22];
    for (int i = 0; i < 16; i++) {
        channels[i] = 0x7FF;
    }
    pack_crsf(frame, channels, 0xC8, AK_CRSF_TYPE_RC_CHANNELS);
    for (int i = 0; i < 22; i++) {
        payload[i] = frame[3 + i];
    }
    int all_ones = 1;
    for (int i = 0; i < 22; i++) {
        all_ones = all_ones && payload[i] == 0xFF;
    }
    expect("all 16 channels at full scale pack to 0xFF", all_ones);

    for (int i = 0; i < 16; i++) {
        channels[i] = 0;
    }
    channels[0] = 1;
    pack_crsf(frame, channels, 0xC8, AK_CRSF_TYPE_RC_CHANNELS);
    expect("channel 0 is the low 11 bits", frame[3] == 0x01 && frame[4] == 0x00);

    channels[0] = 0;
    channels[1] = 1;
    pack_crsf(frame, channels, 0xC8, AK_CRSF_TYPE_RC_CHANNELS);
    expect("channel 1 starts at bit 11", frame[4] == 0x08 && frame[5] == 0x00);

    /* A real frame, fed one byte at a time the way a UART delivers it. */
    ak_crsf_t crsf;
    ak_crsf_init(&crsf);
    ak_rc_input_t rc;
    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = 0;
    }
    rc.valid = 0;

    for (int i = 0; i < 16; i++) {
        channels[i] = (uint16_t)(992 + i);
    }
    uint8_t length = pack_crsf(frame, channels, 0xC8, AK_CRSF_TYPE_RC_CHANNELS);
    int decoded = 0;
    for (uint8_t i = 0; i < length; i++) {
        decoded = ak_crsf_feed(&crsf, frame[i], &rc, 1000) || decoded;
    }
    expect("a clean frame decodes", decoded == 1 && rc.valid == 1);
    expect("channels come back in order",
           rc.channel[0] == 992 && rc.channel[1] == 993 && rc.channel[7] == 999);

    /* A corrupted byte must not decode, and must not stop the next frame. */
    uint32_t before = crsf.crc_errors;
    frame[10] ^= 0x40;
    for (uint8_t i = 0; i < length; i++) {
        ak_crsf_feed(&crsf, frame[i], &rc, 1100);
    }
    expect("a corrupted frame is rejected", crsf.crc_errors == before + 1);

    pack_crsf(frame, channels, 0xC8, AK_CRSF_TYPE_RC_CHANNELS);
    decoded = 0;
    for (uint8_t i = 0; i < length; i++) {
        decoded = ak_crsf_feed(&crsf, frame[i], &rc, 1200) || decoded;
    }
    expect("the parser recovers after a bad frame", decoded == 1);

    /* A truncated frame followed by noise then a good frame: the parser has to
     * resynchronise rather than stay stuck mid-frame. */
    for (uint8_t i = 0; i < 6; i++) {
        ak_crsf_feed(&crsf, frame[i], &rc, 1300);
    }
    for (int i = 0; i < 12; i++) {
        ak_crsf_feed(&crsf, (uint8_t)(0x91 + i), &rc, 1300);
    }
    decoded = 0;
    for (uint8_t i = 0; i < length; i++) {
        decoded = ak_crsf_feed(&crsf, frame[i], &rc, 1400) || decoded;
    }
    expect("a truncated frame does not wedge the parser", decoded == 1);

    /* A type the parser does not decode: accepted, counted as a frame, and
     * nothing else.
     *
     * This case used to feed a well-formed link-statistics frame under the name
     * "a non-RC frame is accepted but not decoded", and it held until 5.4a
     * taught the parser that frame. The change to this case *is* the record of
     * that decision: what it builds now is the wrong-*shaped* 0x14, so the
     * assertion survives on the narrower claim that a 0x14 of the wrong length
     * is still not decoded. The right shape is decoded below. */
    pack_crsf(frame, channels, 0xC8, 0x14);
    decoded = 0;
    for (uint8_t i = 0; i < length; i++) {
        decoded = ak_crsf_feed(&crsf, frame[i], &rc, 1500) || decoded;
    }
    expect("a 0x14 of the wrong length is not decoded", decoded == 0);
    expect("and is not taken for link statistics either",
           crsf.stats_frames == 0);

    /* Link statistics, the frame 5.4a added. Ten distinct bytes, so a field
     * read from the wrong offset shows up as a wrong number rather than as
     * another zero; the two SNRs are given as two's complement negatives, so a
     * field declared signed and read unsigned shows up too. */
    const uint8_t wire[10] = {
        70,         /* uplink rssi 1, dBm * -1 */
        72,         /* uplink rssi 2 */
        98,         /* uplink link quality, per cent */
        0xF9,       /* uplink snr, -7 dB */
        1,          /* active antenna */
        2,          /* rf mode */
        3,          /* uplink tx power */
        65,         /* downlink rssi, dBm * -1 */
        90,         /* downlink link quality */
        0xFD        /* downlink snr, -3 dB */
    };
    uint32_t stamp = rc.last_update_ms;
    uint8_t stats_length = pack_crsf_stats(frame, wire);
    decoded = 0;
    for (uint8_t i = 0; i < stats_length; i++) {
        decoded = ak_crsf_feed(&crsf, frame[i], &rc, 1600) || decoded;
    }
    expect("a link statistics frame is counted", crsf.stats_frames == 1);
    expect("and is not an RC update", decoded == 0 && rc.valid == 1);
    expect("and does not restamp the channels", rc.last_update_ms == stamp);
    expect("its arrival time is kept", crsf.last_stats_ms == 1600);
    expect("the uplink fields land where they belong",
           crsf.stats.uplink_rssi_1 == 70 && crsf.stats.uplink_rssi_2 == 72 &&
               crsf.stats.uplink_lq == 98 && crsf.stats.uplink_snr == -7);
    expect("and the enums beside them",
           crsf.stats.active_antenna == 1 && crsf.stats.rf_mode == 2 &&
               crsf.stats.uplink_tx_power == 3);
    expect("the downlink fields land where they belong",
           crsf.stats.downlink_rssi == 65 && crsf.stats.downlink_lq == 90 &&
               crsf.stats.downlink_snr == -3);

    /* The crc still guards it: a corrupted link statistics frame must leave the
     * last good reading standing rather than write half of a new one. */
    frame[7] ^= 0x20;
    for (uint8_t i = 0; i < stats_length; i++) {
        ak_crsf_feed(&crsf, frame[i], &rc, 1700);
    }
    expect("a corrupted link statistics frame is rejected",
           crsf.stats_frames == 1 && crsf.stats.uplink_lq == 98);

    /* Our own crc against a published check value: crc8/dvb-s2 of "123456789"
     * is 0xBC. */
    const uint8_t check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    expect("crc8/dvb-s2 check value", ak_crsf_crc8(check, sizeof check) == 0xBC);
}

static void test_output_encoding(void)
{
    /* Hand-derived vectors, not round-tripped through the implementation. The
     * crc covers (throttle << 1) | telemetry:
     *   throttle 0,    no telemetry: value 0x000 -> crc 0x0 -> 0x0000
     *   throttle 2047, telemetry:    value 0xFFF -> crc 0xF -> 0xFFFF
     *   throttle 1000, no telemetry: value 0x7D0 -> crc 0xA -> 0x7D0A
     *   throttle 1000, telemetry:    value 0x7D1 -> crc 0xB -> 0x7D1B */
    expect("dshot disarmed frame is 0x0000", ak_dshot_pack(0, 0) == 0x0000);
    expect("dshot full throttle with telemetry is 0xFFFF",
           ak_dshot_pack(2047, 1) == 0xFFFF);
    expect("dshot throttle 1000 packs to 0x7D0A",
           ak_dshot_pack(1000, 0) == 0x7D0A);
    expect("dshot throttle 1000 with telemetry packs to 0x7D1B",
           ak_dshot_pack(1000, 1) == 0x7D1B);

    /* The disarmed band is the interesting part of the mapping: 0 means off,
     * and anything above it has to clear the reserved 1..47. */
    expect("motor 0 is the disarmed command, not minimum thrust",
           ak_dshot_from_motor(0.0f) == 0);
    expect("motor 1.0 is full throttle",
           ak_dshot_from_motor(1.0f) == AK_DSHOT_MAX_THROTTLE);
    expect("the smallest nonzero motor value clears the reserved band",
           ak_dshot_from_motor(0.001f) >= AK_DSHOT_MIN_THROTTLE);

    expect("servo centre is 1500 us", ak_servo_pulse_us(0.0f, 1000, 1500, 2000) == 1500);
    expect("servo limits are 1000 and 2000 us",
           ak_servo_pulse_us(-1.0f, 1000, 1500, 2000) == 1000 &&
           ak_servo_pulse_us(1.0f, 1000, 1500, 2000) == 2000);
    expect("a servo command beyond full travel clamps",
           ak_servo_pulse_us(3.0f, 1000, 1500, 2000) == 2000);

    /* One whole frame, the way a board would hand it to its timers. */
    ak_outputs_t out;
    ak_output_frame_t frame;
    ak_mixer_apply(&ak_mixer_elevon_wing, 0.5f, 0.2f, 0.1f, 0.0f, &out);
    ak_output_encode(&out, 0, 0, &frame);
    /* Roll 0.2 right with 0.1 of nose up: the left elevon -0.2 + 0.1, the
     * right +0.2 + 0.1 - opposite sides of centre. */
    expect("the wing's elevons come out as opposite pulses",
           frame.servo_us[0] < 1500 && frame.servo_us[1] > 1500);
    expect("the wing's motors come out as DShot frames",
           frame.dshot[0] != 0 && frame.dshot[1] != 0);

    /*
     * And the plumbing a pilot adds on top, which is the half that decides
     * whether a wing turns: a reversed linkage, a centre that is not 1500, and
     * how far the linkage actually moves.
     */
    {
        ak_servo_trim_t trims[AK_MAX_SERVOS];

        ak_servo_trim_defaults(trims, AK_MAX_SERVOS);
        expect("the default linkage is the neutral one",
               trims[0].reversed == 0u && trims[0].trim_us == 0.0f &&
                   trims[0].travel_us == AK_SERVO_DEFAULT_TRAVEL_US);
        expect("and it encodes the way it did before there were trims",
               ak_servo_pulse_trimmed(0.0f, &trims[0]) == 1500u &&
                   ak_servo_pulse_trimmed(1.0f, &trims[0]) == 2000u &&
                   ak_servo_pulse_trimmed(-1.0f, &trims[0]) == 1000u);

        /* Reversed: the same command, the other way round - which is what a
         * servo arm on the other side of the surface does. */
        trims[1].reversed = 1u;
        expect("a reversed servo answers the other way",
               ak_servo_pulse_trimmed(1.0f, &trims[1]) == 1000u &&
                   ak_servo_pulse_trimmed(-1.0f, &trims[1]) == 2000u);
        expect("and it is still centred when the command is centred",
               ak_servo_pulse_trimmed(0.0f, &trims[1]) == 1500u);

        /* A trim moves the centre and nothing else. */
        trims[1].reversed = 0u;
        trims[1].trim_us = -30.0f;
        expect("a trim moves the centre, not the travel",
               ak_servo_pulse_trimmed(0.0f, &trims[1]) == 1470u &&
                   ak_servo_pulse_trimmed(1.0f, &trims[1]) == 1970u);

        /* And the travel is what makes two elevons deflect by the same amount:
         * a shorter linkage moves further, so it is given fewer microseconds. */
        trims[1].trim_us = 0.0f;
        trims[1].travel_us = 400u;
        expect("a shorter travel deflects less for the same stick",
               ak_servo_pulse_trimmed(1.0f, &trims[1]) == 1900u);

        /* And a parameter or an arithmetic mistake cannot drive a servo into
         * its stop: the mapping clamps at what the hardware survives. The
         * trim moves the whole range with it - 1500 + 600 +/- 900 is 1200 to
         * 3000, and the top end is not a pulse any servo wants. */
        trims[1].travel_us = 900u;
        trims[1].trim_us = (float)AK_SERVO_MAX_TRIM_US;
        expect("a travel and a trim together cannot exceed what a servo survives",
               ak_servo_pulse_trimmed(1.0f, &trims[1]) ==
                   AK_SERVO_HARD_MAX_US &&
                   ak_servo_pulse_trimmed(-1.0f, &trims[1]) == 1200u);
        trims[1].trim_us = (float)-AK_SERVO_MAX_TRIM_US;
        expect("nor the other way",
               ak_servo_pulse_trimmed(-1.0f, &trims[1]) ==
                   AK_SERVO_HARD_MIN_US);

        /* A trim and a travel that meet the limit leave uneven throw, and the
         * firmware has to be able to say how much. */
        unsigned down = 0;
        unsigned up = 0;
        trims[1].trim_us = -400.0f;
        trims[1].travel_us = 500u;
        expect("a cut side is reported with what is left each way",
               ak_servo_travel_cut(&trims[1], &down, &up) != 0 &&
                   down == 350u && up == 500u);
        trims[1].reversed = 1u;
        expect("the same for a reversed servo",
               ak_servo_travel_cut(&trims[1], &down, &up) != 0 &&
                   down == 350u && up == 500u);
        trims[1].trim_us = 400.0f;
        expect("and for a trim the other way",
               ak_servo_travel_cut(&trims[1], &down, &up) != 0 &&
                   down == 500u && up == 350u);
        trims[1].trim_us = -420.0f;
        trims[1].travel_us = 300u;
        expect("a travel that fits is not reported",
               ak_servo_travel_cut(&trims[1], &down, &up) == 0 &&
                   down == 300u && up == 300u);
        trims[1].reversed = 0u;

        /* And in a frame, which is where the flight loop reads it. */
        ak_servo_trim_defaults(trims, AK_MAX_SERVOS);
        trims[1].reversed = 1u;
        ak_output_encode(&out, trims, 0, &frame);
        expect("the frame carries the trim: a reversed elevon is the other way",
               frame.servo_us[0] < 1500 && frame.servo_us[1] < 1500);
    }

    ak_mixer_apply(&ak_mixer_quad_x, 0.0f, 0.0f, 0.0f, 0.0f, &out);
    ak_output_encode(&out, 0, 0, &frame);
    expect("zero throttle encodes as four disarmed frames",
           frame.dshot[0] == 0 && frame.dshot[1] == 0 &&
           frame.dshot[2] == 0 && frame.dshot[3] == 0);
}

/* A closed loop against a toy plant: the only test here that can tell a
 * stable loop from an unstable one. The plant is one number per axis - torque
 * becomes rate through a lag - which is crude, but a controller that cannot
 * hold 15 degrees of roll against it has no business on an aircraft.
 *
 * **Run at the loop rate the aircraft runs.** It was 250 Hz until roadmap 2.2,
 * and that mattered rather than being a detail: the filter library clamps a
 * cutoff to a quarter of the sample rate, so a "250 Hz" gyro filter at a 250 Hz
 * loop was really a 62.5 Hz one - four times the lag of 250 Hz at a kilohertz.
 * The check was measuring a filter four times sharper than the one it named,
 * and the default it talked this tree out of was justified by that reading. It
 * is the same plant and the same gains at 1 kHz now, so the number it prints is
 * about the filter the aircraft will actually fly. */
static void test_flight_closed_loop(void)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_quad_x);

    const float dt = 1.0f / 1000.0f;
    const float target = ak_deg2rad(15.0f);
    const float rate_per_torque = 10.0f; /* rad/s per unit of torque */
    const float actuator_tau = 0.03f;    /* s */
    const float alpha = dt / (actuator_tau + dt);

    float roll = 0.0f;
    float roll_rate = 0.0f;
    float torque_lag = 0.0f;
    uint32_t t = 0;

    /* Arm first: switch on, throttle down, estimator converged. The clock and
     * the plant share dt here, so the arm hold is measured the same way the
     * board would measure it. */
    for (int i = 0; i < 1200; i++) {   /* 1.2 s, as at 250 Hz */
        t += (uint32_t)(dt * 1000000.0f);
        ak_imu_sample_t imu = imu_at(roll, 0.0f, t);
        imu.gyro[0] = roll_rate;
        ak_rc_input_t rc = rc_at(0.0f, 0.0f, 1, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    expect("closed loop: armed", ak_flight_state(&flight) == AK_FLIGHT_ARMED);

    /* Then command a roll and let the plant move. */
    float command = target / ak_deg2rad(flight.cfg.max_tilt_deg);
    for (int i = 0; i < 3000; i++) {   /* 3 s, as at 250 Hz */
        t += (uint32_t)(dt * 1000000.0f);
        ak_imu_sample_t imu = imu_at(roll, 0.0f, t);
        imu.gyro[0] = roll_rate;
        ak_rc_input_t rc = rc_at(command, 0.5f, 1, 1, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);

        torque_lag += alpha * (flight.torque[0] - torque_lag);
        roll_rate = torque_lag * rate_per_torque;
        roll += roll_rate * dt;
    }

    printf("  closed loop: commanded %.1f deg, reached %.1f deg, rate %.2f rad/s\n",
           (double)ak_rad2deg(target), (double)ak_rad2deg(roll),
           (double)roll_rate);
    expect("closed loop: angle mode reaches the commanded roll",
           fabsf(roll - target) < ak_deg2rad(3.0f));
    expect("closed loop: and settles rather than oscillating",
           fabsf(roll_rate) < 0.5f);
}

/*
 * The groups. Each runs on its own, in this order when all of them run:
 *
 *   aerialkit-tests [GROUP...]
 *
 * The `registers` group runs the F405 port, the fault record and the board file
 * against blocks mapped at the part's own addresses. It comes before `system`,
 * which moves the clock that the port's tick checks expect to start at zero.
 */
static void group_flight(void)
{
    printf("\nmath\n");
    test_math_against_libm();
    printf("\npid\n");
    test_pid();
    printf("\nestimator\n");
    test_estimator();
    printf("\nflight loop\n");
    test_flight_angle_mode();
    test_flight_rate_mode();
    test_single_motor_wing_flies_without_yaw();
    test_flight_arming_gates();
    test_arming_needs_the_switch_cycled();
    test_manual_mode();
    test_manual_ignores_upgrades();
    test_descent_takeback();
    test_feedforward_and_iterm_relax();
    test_tpa_and_rate_curve();
    test_rc_smoothing();
    test_stick_feedforward();
    test_d_max();
    test_anti_gravity();
    test_flight_arm_flags();
    test_controller_slot();
    test_supervisor_checks();
    test_supervisor_in_flight();
    test_shadow_slot();
    test_the_loop_period_is_stated_not_assumed();
    printf("\nclosed loop against a toy plant\n");
    test_flight_closed_loop();
    printf("\nmixer\n");
    test_mixer_authority();
    test_mixer_parity();
    printf("\nheight, launch and navigation\n");
    test_altitude();
    test_launch();
    printf("\nflight-mode safety, supervisor, launch, and receiver guards\n");
    test_flight_safety();
    test_navigation();
}

static void group_filter(void)
{
    printf("\nthe gyro filter and the dynamic notch in the loop\n");
    test_the_gyro_filter();
    test_the_dynamic_notch();
    test_the_notch_acceptance();
    printf("\nwhat a sine comes out of each filter as\n");
    test_filter();
    printf("\nthe same gyro, transformed, against the transform's own definition\n");
    test_fft();
    printf("\nthe vibration peaks that transform is for\n");
    test_dyn_notch();
    printf("\nthe notches the motors say where to put\n");
    test_rpm_filter();
}

static void group_sensors(void)
{
    printf("\nimu driver against a fake bus\n");
    test_imu();
    printf("\nthe bmi270 and its configuration file\n");
    test_bmi270();
    printf("\nthe lsm6dso\n");
    test_lsm6dso();
    printf("\nthe bno055: raw sensors, not its own fusion\n");
    test_bno055();
    printf("\nboard alignment and gyro bias\n");
    test_align_and_calibration();
    printf("\nbarometers\n");
    test_barometer();
    test_bmp280();
    test_bmp388();
    printf("\nhow far the ground is\n");
    test_rangefinder();
    printf("\nthe gyro's bias, measured at arm\n");
    test_gyro_arm_calibration();
    printf("\nthe flight pack\n");
    test_battery();
    printf("\ngps and its configuration\n");
    test_gps();
    test_gps_config();
    printf("\naccelerometer calibration\n");
    test_accel_calibration();
    printf("\ni2c timing\n");
    test_i2c_timing();
    printf("\nsensor driver and bus fault injection\n");
    test_sensor_faults();
}

static void group_radio(void)
{
    printf("\ncrsf receive\n");
    test_crsf();
    printf("\nreceive path\n");
    test_receive_path();
    printf("\ncrsf telemetry out\n");
    test_crsf_telemetry();
    printf("\nreceiver calibration\n");
    test_rc_calibration();
    test_rc_decode_edges();
    printf("\nsbus\n");
    test_sbus();
}

static void group_console(void)
{
    printf("\ntext parsing and formatting\n");
    test_text();
    printf("\nparameters and console\n");
    test_params_and_cli();
    printf("\nconfig protocol\n");
    test_protocol();
    printf("\nprotocol, params, and cli hardening\n");
    test_proto_params_cli_hardening();
    printf("\nthe dshot console commands\n");
    test_dshot_console();
    test_dshot_edt_console();
}

static void group_log(void)
{
    printf("\nblackbox\n");
    test_blackbox();
    test_the_log_shows_the_chain();
    test_the_log_explains_the_torque();
    printf("\nthe delta encoder\n");
    test_logenc();
}

static void group_dshot(void)
{
    printf("\noutput encoding\n");
    test_output_encoding();
    printf("\ndshot bit timing\n");
    test_dshot_timing();
    printf("\ndshot bidirectional replies\n");
    test_dshot_gcr();
    printf("\nthe runs of the wire, sorted into those replies\n");
    test_dshot_capture();
    printf("\nextended telemetry\n");
    test_dshot_edt();
    printf("\nmotor health\n");
    test_motor_health();
    printf("\nbidirectional dshot chain\n");
    test_dshot_chain();
}

static void group_system(void)
{
    printf("\nport register encodings\n");
    test_register_encodings();
    printf("\nthe boot stage\n");
    test_boot();
    printf("\nwhere the loop's time goes\n");
    test_perf();
    printf("\nthe task table\n");
    test_sched();
}

static void group_registers(void)
{
    printf("\nthe port itself, running against a register block\n");
    test_arch();
    printf("\nthe fault record\n");
    test_fault();
    printf("\nthe Feather board file\n");
    test_board_feather();
    printf("\nthe fixed wing on that board\n");
    test_feather_fixed_wing();
    printf("\nthe custom radio frame\n");
    test_custom_radio();
    printf("\nthe AERIALKIT_F405 board file\n");
    test_board_f405();
    printf("\nthe AT32F435 port\n");
    test_arch_at32();
    printf("\nthe AERIALKIT_GHF435 board file\n");
    test_board_ghf435();
}

static void group_esp32(void)
{
    printf("\nthe ESP32 outputs\n");
    test_arch_esp32_output();
    test_arch_esp32_output_14bit();
    printf("\nits sensor buses\n");
    test_arch_esp32_bus();
    printf("\nits uarts\n");
    test_arch_esp32_uart();
    printf("\nits network\n");
    test_arch_esp32_net();
    printf("\nits pack's converter\n");
    test_arch_esp32_adc();
    printf("\nwhy it restarted, and the LED\n");
    test_arch_esp32_fault();
    printf("\nthe ESP32C3DEV board file\n");
    test_board_esp32c3();
}

/* The same self-test the board prints at boot. */
static void group_selftest(void)
{
    printf("\nselftest\n");
    int rc_selftest = ak_flight_selftest(printf_shim);
    expect("ak_flight_selftest passes", rc_selftest == 0);
}

static const struct {
    const char *name;
    void (*run)(void);
} groups[] = {
    { "flight", group_flight },
    { "filter", group_filter },
    { "sensors", group_sensors },
    { "radio", group_radio },
    { "console", group_console },
    { "log", group_log },
    { "dshot", group_dshot },
    { "registers", group_registers },
    { "system", group_system },
    { "esp32", group_esp32 },
    { "selftest", group_selftest },
};

#define GROUPS (sizeof groups / sizeof groups[0])

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        size_t g = 0;
        while (g < GROUPS && strcmp(argv[i], groups[g].name) != 0) {
            g++;
        }
        /* Refused rather than ignored: a mistyped name that selected nothing
         * would look like a pass. */
        if (g == GROUPS) {
            fprintf(stderr, "unknown group: %s\ngroups:", argv[i]);
            for (g = 0; g < GROUPS; g++) {
                fprintf(stderr, " %s", groups[g].name);
            }
            fprintf(stderr, "\n");
            return 2;
        }
    }

    printf("aerialkit host tests\n");
    for (size_t g = 0; g < GROUPS; g++) {
        int selected = argc < 2;
        for (int i = 1; i < argc; i++) {
            selected |= strcmp(argv[i], groups[g].name) == 0;
        }
        if (selected) {
            groups[g].run();
        }
    }

    printf("\n%d checks, %d failed\n", checks, failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
