/* Rate-loop upgrades, each shown by its effect against a roll plant, and
 * each off unless a configuration asks for it. */
#include "flight_fixture.h"

/*
 * Feed-forward and I-term relax, each shown by its effect in a closed loop.
 *
 * The plant is the SIL wing's roll axis (a wing's): a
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

int main(void)
{
    test_feedforward_and_iterm_relax();
    test_tpa_and_rate_curve();
    test_rc_smoothing();
    test_stick_feedforward();
    test_d_max();
    test_anti_gravity();
    test_manual_ignores_upgrades();
    printf("rate upgrades: %s\n", failures ? "FAILED" : "all ok");
    return failures != 0;
}
