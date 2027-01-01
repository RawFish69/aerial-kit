/*
 * What the control loop does with time it did not expect.
 *
 * A gap longer than max_dt_ms is integrated in pieces rather than discarded, a
 * duplicate sample integrates nothing, a timestamp that went backwards is told
 * apart from a long gap, an invalid sample does not consume the elapsed time,
 * and each of those is counted in `flight.timing`.
 *
 * The instrument is a ratio measured on yaw: with a constant gyro rate, the
 * advance across a gap of N milliseconds over the advance across one is N if
 * the elapsed time was believed, and the accelerometer cannot correct heading.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "ak_flight.h"
#include "ak_rc.h"

/* --- the measurements ---------------------------------------------------- */

static int failures;

static void expect(const char *name, int passed)
{
    printf("  %-6s %s\n", passed ? "ok" : "FAILED", name);
    if (!passed) {
        failures++;
    }
}

/* Degrees, for a report a person can read. */
static double deg(float rad)
{
    return (double)rad * 57.29577951308232;
}

/* --- the aircraft -------------------------------------------------------- */

static ak_flight_t flight;
static uint32_t    bound_ms;    /* the core's own max_dt_ms, not this file's */

/*
 * A fresh, level, disarmed aircraft. Nothing in the core is asked to do
 * anything except integrate the gyro: the throttle is shut, the arm switch is
 * down, the accelerometer says level. Every input but the timestamp is held
 * still, so the only thing that can move the estimate is the elapsed time the
 * core believes in - which is the quantity under test.
 */
static void reset(void)
{
    ak_flight_init(&flight, &ak_mixer_quad_x);
    ak_flight_set_board_outputs(&flight, 4u, 2u);
    bound_ms = flight.cfg.max_dt_ms;
}

/*
 * One step at time `t`, yawing at `rate_dps`, returning the estimate after it.
 * `valid` is the IMU's own validity flag, which is the assessment's "stale
 * sample": a reading the board could not use. See the header for why this axis
 * and not another.
 */
static float step_at(uint32_t t_ms, float rate_dps, int valid)
{
    ak_imu_sample_t imu;
    ak_rc_input_t   rc;
    ak_rc_config_t  cfg;

    ak_rc_default_config(&cfg);

    imu.gyro[0] = 0.0f;
    imu.gyro[1] = 0.0f;
    imu.gyro[2] = rate_dps * 0.017453292519943295f;     /* deg/s -> rad/s */
    imu.accel[0] = 0.0f;
    imu.accel[1] = 0.0f;
    imu.accel[2] = 1.0f;
    imu.time_us = t_ms * 1000u;
    imu.valid = valid;

    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.channel[AK_RC_THROTTLE] = (uint16_t)cfg.min;
    rc.channel[AK_RC_ARM] = (uint16_t)cfg.min;          /* disarmed */
    rc.channel[AK_RC_MODE] = (uint16_t)cfg.min;
    rc.last_update_ms = t_ms;
    rc.valid = 1;

    ak_flight_step(&flight, &imu, &rc, t_ms * 1000u, t_ms);
    return flight.est.yaw;
}

static float step_to(uint32_t t_ms, float rate_dps)
{
    return step_at(t_ms, rate_dps, 1);
}

/*
 * The same step with the timestamp in microseconds, which is what phase 1.5
 * made the sample carry. The millisecond reading is passed alongside it as
 * `t_us / 1000u` *because this probe never runs past the microsecond wrap* -
 * a whole test here is under a second of virtual time - and not because that
 * division is a safe way to get one in the firmware. It is not: see
 * ak_time.h, and see docs/29-timing.md for the run that measured it.
 */
static float step_at_us(uint32_t t_us, float rate_dps)
{
    ak_imu_sample_t imu;
    ak_rc_input_t   rc;
    ak_rc_config_t  cfg;

    ak_rc_default_config(&cfg);

    imu.gyro[0] = 0.0f;
    imu.gyro[1] = 0.0f;
    imu.gyro[2] = rate_dps * 0.017453292519943295f;
    imu.accel[0] = 0.0f;
    imu.accel[1] = 0.0f;
    imu.accel[2] = 1.0f;
    imu.time_us = t_us;
    imu.valid = 1;

    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.channel[AK_RC_THROTTLE] = (uint16_t)cfg.min;
    rc.channel[AK_RC_ARM] = (uint16_t)cfg.min;
    rc.channel[AK_RC_MODE] = (uint16_t)cfg.min;
    rc.last_update_ms = t_us / 1000u;
    rc.valid = 1;

    ak_flight_step(&flight, &imu, &rc, t_us, t_us / 1000u);
    return flight.est.yaw;
}

/* --- the probe ----------------------------------------------------------- */

#define RATE_DPS 100.0f
#define PER_MS   ((double)RATE_DPS / 1000.0)

int main(void)
{
    printf("B4 baseline: what the control loop does with time it did not expect\n");
    printf("yaw at a constant %.0f deg/s, so the advance is the time believed\n",
           (double)RATE_DPS);

    /*
     * A. The control, and it is the measurement everything below is a ratio of.
     *    If this does not move, the rest of the file is a ratio of two zeroes
     *    and would report a confident 0/0 as a pass.
     */
    reset();
    printf("\nthe core's own bound, from ak_flight_init: max_dt_ms = %u\n", bound_ms);

    float t0 = step_to(1000u, RATE_DPS);
    float per_ms = step_to(1001u, RATE_DPS) - t0;

    printf("\nA. one millisecond apart\n");
    printf("   yaw advances    %.6f deg\n", deg(per_ms));
    printf("   truth           %.6f deg\n", PER_MS);
    expect("a millisecond of rotation is measured at all", per_ms > 1e-5f);
    expect("and it is the rotation a millisecond is worth",
           fabs(deg(per_ms) - PER_MS) < 0.02);

    /*
     * A2. Below a millisecond, which is the whole of phase 1.5. A millisecond
     *     stamp cannot express this interval at all - it is nought or one - so
     *     at the four kilohertz the roadmap is aimed at the estimator would be
     *     handed a dt either zero (P-only, no integral, no derivative) or four
     *     times the truth, half the time each. The claim is that the interval
     *     comes from the sample's own stamp rather than from a nominal period,
     *     and the measurement is that a quarter-millisecond interval advances
     *     the attitude by a quarter of what a millisecond does.
     */
    reset();
    (void)step_at_us(1000000u, RATE_DPS);
    float q0 = flight.est.yaw;
    float s1 = step_at_us(1000250u, RATE_DPS);
    double per_250us = (double)(s1 - q0);
    double ratio_250 = per_250us / (double)per_ms;

    printf("\nA2. two hundred and fifty microseconds apart\n");
    printf("   yaw advances    %.6f deg\n", deg((float)per_250us));
    printf("   truth           %.6f deg\n", PER_MS / 4.0);
    printf("   ratio to a 1 ms step  %.4f  (0.2500 if the interval is the "
           "sample's, 0 if the interval is nought)\n", ratio_250);
    /*
     * Not 0.2500 exactly, and the residual is the gyro filter rather than the
     * interval: a first-order low-pass's per-step coefficient depends on the
     * dt it is given, so four short steps and one long one do not average to
     * the same filter output. Section A shows the same effect at -0.03%; this
     * one is -0.9% because a quarter of a millisecond is further from the
     * filter's time constant. It is a property of every discrete filter and it
     * is *small*, which is the point - before phase 1.5 the answer here was
     * not 0.2479, it was 0 or 1.
     */
    printf("   residual vs a quarter   %+.2f%%   (0 or 1 are the two answers a "
           "millisecond stamp\n", (ratio_250 - 0.25) * 100.0);
    printf("                                        can give; the small "
           "residual above is the gyro\n");
    printf("                                        filter's own dt "
           "dependence, not the interval)\n");
    expect("a quarter of a millisecond is not rounded to nothing",
           per_250us > 1e-5);
    expect("and it is the rotation a quarter of a millisecond is worth",
           fabs(deg((float)per_250us) - PER_MS / 4.0) < 0.01);

    /*
     * B. At the bound. The comparison in step_dt() is a strict `>`, so a gap of
     *    exactly max_dt_ms is still believed - the last value that is.
     */
    reset();
    float b0 = step_to(2000u, RATE_DPS);
    float b1 = step_to(2000u + bound_ms, RATE_DPS);
    double ratio_at = (double)(b1 - b0) / (double)per_ms;

    printf("\nB. a gap of exactly max_dt_ms (%u ms)\n", bound_ms);
    printf("   yaw advances    %.6f deg\n", deg(b1 - b0));
    printf("   truth           %.6f deg\n", PER_MS * (double)bound_ms);
    printf("   ratio to a 1 ms step  %.2f\n", ratio_at);
    expect("a gap at the core's own bound is believed",
           ratio_at > (double)bound_ms / 2.0);

    /*
     * C. One millisecond past it. This is the cliff: 2% more elapsed time and
     *    the estimator is told 51 times less happened.
     */
    reset();
    float c0 = step_to(3000u, RATE_DPS);
    float c1 = step_to(3000u + bound_ms + 1u, RATE_DPS);
    double ratio_over = (double)(c1 - c0) / (double)per_ms;

    printf("\nC. one millisecond past the bound (%u ms)\n", bound_ms + 1u);
    printf("   yaw advances    %.6f deg\n", deg(c1 - c0));
    printf("   truth           %.6f deg\n", PER_MS * (double)(bound_ms + 1u));
    printf("   ratio to a 1 ms step  %.2f  (%.0f if the time was believed, "
           "1 if clamped)\n", ratio_over, (double)(bound_ms + 1u));
    expect("one millisecond more of gap is not reported as one millisecond "
           "of flight",
           ratio_over > (double)bound_ms / 2.0);

    /*
     * D. A duplicate sample: the same timestamp twice, which is also what a
     *    frozen sensor looks like. Physically nothing happened between them, so
     *    the attitude must not advance. This is the assessment's "duplicate/
     *    stale samples" and it is the one fault that is wrong in the other
     *    direction - time is invented rather than discarded.
     */
    reset();
    (void)step_to(4000u, RATE_DPS);
    float d0 = flight.est.yaw;
    float d1 = step_to(4000u, RATE_DPS);
    double ratio_dup = (double)(d1 - d0) / (double)per_ms;

    printf("\nD. the same timestamp twice\n");
    printf("   yaw advances    %.6f deg\n", deg(d1 - d0));
    printf("   truth           0.000000 deg\n");
    printf("   ratio to a 1 ms step  %.2f  (0 if believed, 0.5 if clamped up)\n",
           ratio_dup);
    expect("a duplicate sample advances the attitude by nothing",
           fabs(ratio_dup) < 0.05);

    /*
     * E. An unusable reading. The old step_dt() ran before the `if (imu->valid)`
     *    gate, so this sample's timestamp was consumed and nothing integrated
     *    it: the second of flight between the two good samples was gone, and it
     *    did not even reach the clamp. Refusing to integrate a rate you do not
     *    have is still correct - an unusable reading is not evidence of
     *    anything - so the attitude does not advance. What B4 owes here is that
     *    the lost time is *counted*, and the first assertion below is the one
     *    that fails before the repair.
     */
    reset();
    float e0 = step_to(5000u, RATE_DPS);
    (void)step_at(6000u, RATE_DPS, 0);          /* unusable, one second later */
    float e1 = step_to(6001u, RATE_DPS);

    printf("\nE. an unusable sample landing inside a one-second gap\n");
    printf("   the aircraft turned   %.4f deg\n", PER_MS * 1001.0);
    printf("   yaw advances          %.4f deg\n", deg(e1 - e0));
    printf("   unusable samples      %u\n", flight.timing.unusable);
    printf("   dropped_ms            %u\n", flight.timing.dropped_us / 1000u);
    expect("the second with no usable reading is counted, not lost in silence",
           flight.timing.unusable == 1u &&
           flight.timing.dropped_us == 1000u * 1000u);

    /*
     * F. The consequence worth reading out loud. A bus that is simply too slow
     *    - every sample arriving over the bound, the gyro valid every time, so
     *    the rotation is perfectly knowable - puts the estimate permanently at
     *    1/max_dt of the true rate. Ten samples, each bound+1 ms apart.
     */
    reset();
    float f0 = step_to(7000u, RATE_DPS);
    uint32_t at = 7000u;
    const int n = 10;

    for (int i = 0; i < n; i++) {
        at += bound_ms + 1u;
        (void)step_to(at, RATE_DPS);
    }

    double f_truth = PER_MS * (double)(bound_ms + 1u) * (double)n;
    double f_got   = deg(flight.est.yaw - f0);

    printf("\nF. a bus slower than the bound: %d samples, %u ms apart\n",
           n, bound_ms + 1u);
    printf("   the aircraft turned   %.4f deg\n", f_truth);
    printf("   yaw advances          %.4f deg\n", f_got);
    printf("   ratio to the truth    %.3f   (1.000 if every sample was believed)\n",
           f_got / f_truth);
    expect("a slow bus still reports the rotation that happened",
           f_got > f_truth / 2.0);

    /*
     * G. A timestamp that goes backwards - a clock reset, a wrap, a second
     *    source. Unsigned subtraction turns it into nearly 2^32, which is
     *    caught by the same clamp; what must not happen is the attitude running
     *    away. This one already holds, and it is here as a guard rather than as
     *    a defect: a repair for C, D and F must not lose it.
     */
    reset();
    (void)step_to(9000u, RATE_DPS);
    float g0 = flight.est.yaw;
    float g1 = step_to(8900u, RATE_DPS);

    printf("\nG. a timestamp a hundred milliseconds backwards\n");
    printf("   yaw advances    %.6f deg\n", deg(g1 - g0));
    expect("a timestamp that goes backwards does not run the attitude away",
           fabsf(g1 - g0) < 0.5f);

    /*
     * H. The observable half, which is the point of the whole struct. Before
     *    the repair this section could only print `steps`: the ten slow-bus
     *    steps below were ten, and the ten faults inside them were nothing at
     *    all. Now the loop's own account of what happened to it survives the
     *    aircraft, which is the difference between a log that can be read and
     *    one that cannot.
     */
    reset();
    {
        /* Primed, because the first sample after a reset has no predecessor and
         * is therefore never a gap: without this the ten gaps would be nine and
         * the count would be right for the wrong reason. */
        (void)step_to(1000u, RATE_DPS);

        uint32_t h_at = 1000u;
        const int h_n = 10;

        for (int i = 0; i < h_n; i++) {
            h_at += bound_ms + 1u;
            (void)step_to(h_at, RATE_DPS);
        }

        printf("\nH. what the core reports about the ten slow samples in F\n");
        printf("   loops           %u\n", flight.steps);
        printf("   gap_steps       %u  (sensor intervals past the bound)\n",
               flight.timing.gap_steps);
        printf("   catchup_steps   %u  (extra integration pieces they cost)\n",
               flight.timing.catchup_steps);
        printf("   dropped_ms      %u\n", flight.timing.dropped_us / 1000u);
        printf("   max_loop_ms     %u  (the control loop's own longest period)\n",
               flight.timing.max_loop_us / 1000u);

        expect("the ten long gaps are counted, one per step",
               flight.timing.gap_steps == (uint32_t)h_n);
        expect("and each cost one extra integration piece, not fifty",
               flight.timing.catchup_steps == (uint32_t)h_n);
        expect("and nothing inside the budget was dropped",
               flight.timing.dropped_us == 0u);
        expect("and no duplicate or unusable sample was reported",
               flight.timing.duplicates == 0u && flight.timing.unusable == 0u);
    }

    /*
     * I. The budget, which is the "bounded" half. A gap far longer than one
     *    call may catch up on is integrated up to the budget and no further -
     *    integrating thirty seconds inside one iteration would make the
     *    iteration the stall - and the surplus is counted rather than hidden.
     *    This is the case the old clamp handled by pretending the gap was a
     *    millisecond; the difference is that nothing here is silent.
     */
    reset();
    {
        const uint32_t budget = bound_ms * 16u;     /* AK_FLIGHT_MAX_CATCHUP */
        const uint32_t jump = 30000u;               /* thirty seconds */

        (void)step_to(1000u, RATE_DPS);
        float i0 = flight.est.yaw;
        (void)step_to(1000u + jump, RATE_DPS);
        float i1 = flight.est.yaw;

        printf("\nI. a thirty-second gap, against a %u ms catch-up budget\n", budget);
        printf("   the aircraft turned   %.1f deg\n", PER_MS * (double)jump);
        printf("   yaw advances          %.1f deg  (%u ms of it)\n",
               deg(i1 - i0), budget);
        printf("   dropped_ms            %u  (the surplus, counted)\n",
               flight.timing.dropped_us / 1000u);

        expect("a long gap is integrated up to the budget, not clamped to "
               "one millisecond",
               fabs(deg(i1 - i0) - PER_MS * (double)budget) < 1.0);
        expect("and the time past the budget is counted, not silently dropped",
               flight.timing.dropped_us == (jump - budget) * 1000u);
    }

    /*
     * J. Each counter reaches the field it should, and none of them reaches a
     *    field it should not. The four faults are told apart because the four
     *    fallbacks are different, and a single "something went wrong" counter
     *    would not let an operator tell a slow bus from a rebooting one.
     */
    reset();
    {
        (void)step_to(1000u, RATE_DPS);
        (void)step_to(1000u, RATE_DPS);                 /* duplicate */
        (void)step_at(1001u, RATE_DPS, 0);              /* unusable */
        (void)step_to(500u, RATE_DPS);                  /* backwards */

        printf("\nJ. four faults, four counters\n");
        printf("   duplicates      %u\n", flight.timing.duplicates);
        printf("   unusable        %u\n", flight.timing.unusable);
        printf("   clock_resets    %u\n", flight.timing.clock_resets);
        printf("   gap_steps       %u\n", flight.timing.gap_steps);

        expect("a repeated timestamp counts as a duplicate",
               flight.timing.duplicates == 1u);
        expect("an invalid sample counts as unusable",
               flight.timing.unusable == 1u);
        expect("a timestamp that went backwards counts as a clock reset",
               flight.timing.clock_resets == 1u);
        expect("and none of the three is miscounted as a long gap",
               flight.timing.gap_steps == 0u);
    }

    printf("\n%d measurement(s) failed\n", failures);
    /* This file was written as a *baseline* - it asserts the behaviour B4 is
     * supposed to produce, so it failed against the tree it was written in.
     * That tree is gone and B4 is written, so the failing line no longer says
     * "this is not a regression". It says what a failure is now, which is a
     * failure. */
    printf("%s\n", failures == 0
           ? "the control loop's timing is observable and bounded"
           : "the control loop's timing is not what this file says it is");
    return failures == 0 ? 0 : 1;
}
