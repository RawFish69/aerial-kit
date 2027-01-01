#include "ak_pid.h"

#include "ak_math.h"

void ak_pid_init(ak_pid_t *pid, float kp, float ki, float kd,
                 float i_limit, float out_limit, float d_lpf1_hz)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_limit = i_limit;
    pid->out_limit = out_limit;

    pid->d_lpf1_hz = d_lpf1_hz;
    pid->d_lpf2_hz = 0.0f;
    /* No interval yet, so no coefficients: the first update builds them for
     * the dt it is actually called with. A `d_dt` of zero would be a real
     * interval and would let a wrong guess stand. */
    pid->d_dt = -1.0f;
    ak_filter_pt1_init(&pid->d_lpf1, d_lpf1_hz, 0.0f);
    ak_filter_pt1_init(&pid->d_lpf2, 0.0f, 0.0f);

    /* Off until asked for: the two 5.1 upgrades change nothing by default. */
    pid->kff = 0.0f;
    pid->relax_hz = 0.0f;
    pid->relax_dt = -1.0f;
    ak_filter_pt1_init(&pid->relax_lpf, 0.0f, 0.0f);
    pid->gain_scale = 1.0f;
    pid->i_scale = 1.0f;
    pid->kfd = 0.0f;
    pid->d_max_ratio = 1.0f;
    pid->d_max_gyro_gain = 0.0f;
    pid->d_max_sp_gain = 0.0f;
    pid->d_max_dt = -1.0f;
    ak_filter_pt2_init(&pid->d_max_range, 0.0f, 0.0f);
    ak_filter_pt2_init(&pid->d_max_lowpass, 0.0f, 0.0f);

    ak_pid_reset(pid);
}

void ak_pid_reset(ak_pid_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_meas = 0.0f;
    pid->d_filtered = 0.0f;
    pid->have_prev = 0;
    pid->p_term = 0.0f;
    pid->ff_term = 0.0f;
    pid->d_term = 0.0f;
    pid->ff_input = 0.0f;
    pid->d_max_mult = 1.0f;
    pid->ag_i_accel = 0.0f;
    pid->ag_p_boost = 1.0f;
    ak_filter_pt2_reset(&pid->d_max_range);
    /* Primed at 1, the multiplier at rest. Betaflight's lowpass starts from
     * zero, which is a D of nothing for the first few milliseconds after
     * every reset - an arming, here. */
    {
        const float s = pid->d_max_lowpass.b1 + pid->d_max_lowpass.p;
        pid->d_max_lowpass.s1 = s;
        pid->d_max_lowpass.s2 = s;
    }
    pid->relax_primed = 0;
    pid->relax_factor = 1.0f;
    ak_filter_pt1_reset(&pid->relax_lpf);
    ak_filter_pt1_reset(&pid->d_lpf1);
    ak_filter_pt1_reset(&pid->d_lpf2);
}

void ak_pid_set_d_max(ak_pid_t *pid, float ratio, float gyro_gain,
                      float sp_gain)
{
    pid->d_max_ratio = ratio > 1.0f ? ratio : 1.0f;
    pid->d_max_gyro_gain = gyro_gain;
    pid->d_max_sp_gain = sp_gain;
}

/*
 * Betaflight's D_MAX multiplier (src/main/flight/pid.c at the pinned 2026.6.1,
 * `USE_D_MAX`): 1 at rest, rising toward `d_max_ratio` while the D input or
 * the stick's feed-forward is moving fast. Betaflight's gyro is in deg/s, so
 * both speeds are converted before the gains, which are its own.
 */
static float d_max_multiplier(ak_pid_t *pid, float d_input, float dt)
{
    if (pid->d_max_ratio <= 1.0f) {
        pid->d_max_mult = 1.0f;
        return 1.0f;
    }
    if (dt != pid->d_max_dt) {
        const int first = pid->d_max_dt < 0.0f;
        (void)ak_filter_pt2_set(&pid->d_max_range, 85.0f, dt);
        (void)ak_filter_pt2_set(&pid->d_max_lowpass, 35.0f, dt);
        pid->d_max_dt = dt;
        if (first) {
            const float s = pid->d_max_lowpass.b1 + pid->d_max_lowpass.p;
            pid->d_max_lowpass.s1 = s;
            pid->d_max_lowpass.s2 = s;
        }
    }
    const float gyro = ak_filter_pt2_apply(&pid->d_max_range,
                                           ak_rad2deg(d_input));
    const float gyro_factor = (gyro < 0.0f ? -gyro : gyro) * pid->d_max_gyro_gain;
    const float sp = ak_rad2deg(pid->ff_input);
    const float sp_factor = (sp < 0.0f ? -sp : sp) * pid->d_max_sp_gain;
    const float boost = gyro_factor > sp_factor ? gyro_factor : sp_factor;
    float mult = 1.0f + (pid->d_max_ratio - 1.0f) * boost;
    mult = ak_filter_pt2_apply(&pid->d_max_lowpass, mult);
    if (mult > pid->d_max_ratio) {
        mult = pid->d_max_ratio;
    }
    pid->d_max_mult = mult;
    return mult;
}

void ak_pid_set_anti_gravity(ak_pid_t *pid, float i_accel, float p_boost)
{
    pid->ag_i_accel = i_accel;
    pid->ag_p_boost = p_boost;
}

void ak_pid_set_feedforward_speed(ak_pid_t *pid, float kfd)
{
    pid->kfd = kfd;
}

void ak_pid_set_ff_input(ak_pid_t *pid, float speed)
{
    pid->ff_input = speed;
}

void ak_pid_set_gain_scale(ak_pid_t *pid, float scale, float i_scale)
{
    pid->gain_scale = scale;
    pid->i_scale = i_scale;
}

void ak_pid_set_dterm_lpf(ak_pid_t *pid, float lpf1_hz, float lpf2_hz, float dt)
{
    if (lpf1_hz == pid->d_lpf1_hz && lpf2_hz == pid->d_lpf2_hz &&
        dt == pid->d_dt) {
        return;
    }
    ak_filter_pt1_set(&pid->d_lpf1, lpf1_hz, dt);
    ak_filter_pt1_set(&pid->d_lpf2, lpf2_hz, dt);
    pid->d_lpf1_hz = lpf1_hz;
    pid->d_lpf2_hz = lpf2_hz;
    pid->d_dt = dt;
}

void ak_pid_set_feedforward(ak_pid_t *pid, float kff)
{
    pid->kff = kff;
}

void ak_pid_set_iterm_relax(ak_pid_t *pid, float hz)
{
    if (hz != pid->relax_hz) {
        pid->relax_hz = hz;
        pid->relax_dt = -1.0f; /* rebuilt for the next update's interval */
        pid->relax_primed = 0;
    }
}

/* How much of this step's integration to keep, 0..1 (I-term relax). */
static float relax_factor(ak_pid_t *pid, float setpoint, float dt)
{
    if (pid->relax_hz <= 0.0f) {
        return 1.0f;
    }
    if (dt != pid->relax_dt) {
        ak_filter_pt1_set(&pid->relax_lpf, pid->relax_hz, dt);
        pid->relax_dt = dt;
    }
    if (!pid->relax_primed) {
        /* Started from where the setpoint is, not from zero: an aircraft
         * armed with the stick held over is not a stick that just moved. */
        ak_filter_pt1_prime(&pid->relax_lpf, setpoint);
        pid->relax_primed = 1;
    }
    float lagged = ak_filter_pt1_apply(&pid->relax_lpf, setpoint);
    float high = ak_absf(setpoint - lagged);
    return ak_clampf(1.0f - high / AK_PID_RELAX_THRESHOLD, 0.0f, 1.0f);
}

float ak_pid_update(ak_pid_t *pid, float setpoint, float measurement, float dt)
{
    if (dt <= 0.0f) {
        return 0.0f;
    }

    float error = setpoint - measurement;
    pid->p_term = pid->kp * pid->gain_scale * pid->ag_p_boost * error;
    pid->ff_term = (pid->kff * setpoint + pid->kfd * pid->ff_input) *
                   pid->gain_scale;
    pid->relax_factor = relax_factor(pid, setpoint, dt);

    /*
     * Conditional integration: the integral moves only while the loop still has
     * output left to spend on it.
     *
     * The clamp below bounds the integral, and that bound is not the same
     * number as the output's. At the defaults - rate_i_limit 0.30 against
     * torque_limit 0.60 - it is half of full torque, and the two are set in
     * different places by different arguments: one is "how much steady-state
     * error should this loop be willing to trim out", the other is "how much of
     * the mixer is this axis allowed". Nothing made them agree, and nothing
     * could have, because the right value of the first depends on the second.
     *
     * What that costs is not a tuning matter, it is stored energy. A wing held
     * nose-up on the ground while armed, in angle mode, hands this loop a
     * setpoint of several radians per second against a gyro reading zero,
     * because the angle loop is looking at an attitude error that the hand
     * holding the aircraft is not going to let it correct. The proportional
     * term alone is already past the output limit; the integral then runs to its
     * own limit underneath it, and it is still there, full and saturated, at the
     * instant of the throw. Measured: 0.30 stored after one second, and 0.30
     * after twenty.
     *
     * The fix is the standard one and it is a property rather than a number:
     * **the integral can never grow past the point where the controller is
     * already doing everything it can.** With it, the two limits stop having to
     * agree, because the output's limit now bounds the integral too.
     *
     * The test is on the proportional term plus the candidate rather than the
     * full output, so the derivative term is not consulted. That is deliberate
     * and it errs one way: the derivative opposes, so `p + i - d` can be inside
     * the limit while `p + i` is outside, and this refuses to integrate in that
     * case even though it could have. The cost is a step of integration forgone
     * on a transient; the alternative is an anti-windup rule whose behaviour
     * depends on the D-term chain's state, which is a much harder thing to
     * reason about than one step of lost integration.
     *
     * Note which way this is *not* symmetric, because it is the case the loop
     * is for: an error the loop can actually reach still integrates exactly as
     * it did, to exactly the same value and at exactly the same rate. Backing
     * off a saturated axis - the integral unwinding - is likewise untouched.
     * Only the accumulation further into a limit that is already reached is
     * refused.
     */
    /* The feed-forward is part of what the controller is already spending, so
     * it counts towards the limit the integral may not push past. */
    const float spent = pid->p_term + pid->ff_term;
    float candidate = ak_clampf(pid->integral +
                                    (pid->ki + pid->ag_i_accel) * pid->i_scale *
                                        error * dt *
                                        pid->relax_factor,
                                -pid->i_limit, pid->i_limit);
    if (!((spent + candidate > pid->out_limit && error > 0.0f) ||
          (spent + candidate < -pid->out_limit && error < 0.0f))) {
        pid->integral = candidate;
    }

    float d_term = 0.0f;
    if (pid->kd != 0.0f) {
        float rate = 0.0f;
        if (pid->have_prev) {
            rate = (measurement - pid->prev_meas) / dt;
        }
        /* Built for the interval this update is running at, whether or not
         * anybody moved the cutoff. Safe in any call order: a PID used on its
         * own gets its static coefficients on the first update, and one the
         * flight loop moves gets the numbers it was just given. */
        ak_pid_set_dterm_lpf(pid, pid->d_lpf1_hz, pid->d_lpf2_hz, dt);

        pid->d_filtered = ak_filter_pt1_apply(&pid->d_lpf1, rate);
        pid->d_filtered = ak_filter_pt1_apply(&pid->d_lpf2, pid->d_filtered);
        d_term = pid->kd * pid->gain_scale * pid->d_filtered *
                 d_max_multiplier(pid, pid->d_filtered, dt);
    }
    pid->d_term = d_term;
    pid->prev_meas = measurement;
    pid->have_prev = 1;

    float output = pid->p_term + pid->integral - d_term + pid->ff_term;
    return ak_clampf(output, -pid->out_limit, pid->out_limit);
}
