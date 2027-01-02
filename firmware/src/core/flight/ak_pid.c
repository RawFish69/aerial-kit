#include "ak_pid.h"

#include <float.h>

#include "ak_math.h"

static int is_finite_f(float x)
{
    return x >= -FLT_MAX && x <= FLT_MAX;
}

static float finite_or(float x, float fallback)
{
    return is_finite_f(x) ? x : fallback;
}

void ak_pid_init(ak_pid_t *pid, float kp, float ki, float kd,
                 float i_limit, float out_limit, float d_lpf1_hz)
{
    if (pid == 0) {
        return;
    }
    pid->kp = finite_or(kp, 0.0f);
    pid->ki = finite_or(ki, 0.0f);
    pid->kd = finite_or(kd, 0.0f);
    pid->i_limit = (i_limit >= 0.0f && i_limit <= FLT_MAX) ? i_limit : 0.0f;
    pid->out_limit = (out_limit >= 0.0f && out_limit <= FLT_MAX) ? out_limit : 0.0f;

    pid->d_lpf1_hz = (d_lpf1_hz > 0.0f && d_lpf1_hz <= FLT_MAX) ? d_lpf1_hz : 0.0f;
    pid->d_lpf2_hz = 0.0f;
    /* No interval yet, so no coefficients: the first update builds them for
     * the dt it is actually called with. A `d_dt` of zero would be a real
     * interval and would let a wrong guess stand. */
    pid->d_dt = -1.0f;
    ak_filter_pt1_init(&pid->d_lpf1, pid->d_lpf1_hz, 0.0f);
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
    if (pid == 0) {
        return;
    }
    pid->d_max_ratio = (ratio > 1.0f && ratio <= FLT_MAX) ? ratio : 1.0f;
    pid->d_max_gyro_gain = (gyro_gain >= 0.0f && gyro_gain <= FLT_MAX) ? gyro_gain : 0.0f;
    pid->d_max_sp_gain = (sp_gain >= 0.0f && sp_gain <= FLT_MAX) ? sp_gain : 0.0f;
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
    if (!is_finite_f(mult)) {
        mult = pid->d_max_ratio;
    }
    mult = ak_filter_pt2_apply(&pid->d_max_lowpass, mult);
    if (!is_finite_f(mult)) {
        ak_filter_pt2_reset(&pid->d_max_lowpass);
        const float s = pid->d_max_lowpass.b1 + pid->d_max_lowpass.p;
        pid->d_max_lowpass.s1 = s;
        pid->d_max_lowpass.s2 = s;
        mult = 1.0f;
    }
    mult = ak_clampf(mult, 1.0f, pid->d_max_ratio);
    pid->d_max_mult = mult;
    return mult;
}

void ak_pid_set_anti_gravity(ak_pid_t *pid, float i_accel, float p_boost)
{
    if (pid == 0) {
        return;
    }
    pid->ag_i_accel = finite_or(i_accel, 0.0f);
    pid->ag_p_boost = finite_or(p_boost, 1.0f);
}

void ak_pid_set_feedforward_speed(ak_pid_t *pid, float kfd)
{
    if (pid == 0) {
        return;
    }
    pid->kfd = finite_or(kfd, 0.0f);
}

void ak_pid_set_ff_input(ak_pid_t *pid, float speed)
{
    if (pid == 0) {
        return;
    }
    pid->ff_input = finite_or(speed, 0.0f);
}

void ak_pid_set_gain_scale(ak_pid_t *pid, float scale, float i_scale)
{
    if (pid == 0) {
        return;
    }
    pid->gain_scale = finite_or(scale, 1.0f);
    pid->i_scale = finite_or(i_scale, 1.0f);
}

void ak_pid_set_dterm_lpf(ak_pid_t *pid, float lpf1_hz, float lpf2_hz, float dt)
{
    if (pid == 0 || !is_finite_f(lpf1_hz) || !is_finite_f(lpf2_hz) ||
        !(dt > 0.0f && dt <= FLT_MAX)) {
        return;
    }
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
    if (pid == 0) {
        return;
    }
    pid->kff = finite_or(kff, 0.0f);
}

void ak_pid_set_iterm_relax(ak_pid_t *pid, float hz)
{
    if (pid == 0 || !is_finite_f(hz)) {
        return;
    }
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
    if (pid == 0 || !(dt > 0.0f && dt <= FLT_MAX) ||
        !is_finite_f(setpoint) || !is_finite_f(measurement)) {
        return 0.0f;
    }

    float error = finite_or(setpoint - measurement, 0.0f);
    pid->p_term = finite_or(pid->kp * pid->gain_scale * pid->ag_p_boost * error, 0.0f);
    pid->ff_term = finite_or((pid->kff * setpoint + pid->kfd * finite_or(pid->ff_input, 0.0f)) *
                                 pid->gain_scale,
                             0.0f);
    pid->relax_factor = finite_or(relax_factor(pid, setpoint, dt), 1.0f);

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
    const float spent = finite_or(pid->p_term + pid->ff_term, 0.0f);
    const float i_step = finite_or((pid->ki + pid->ag_i_accel) * pid->i_scale *
                                       error * dt * pid->relax_factor,
                                   0.0f);
    float raw_candidate = pid->integral + i_step;
    if (!is_finite_f(raw_candidate)) {
        raw_candidate = pid->integral;
    }
    float candidate = ak_clampf(raw_candidate, -pid->i_limit, pid->i_limit);
    /* Refuse growing the integral further into an already-saturated output,
     * while still allowing an opposite-signed integral to unwind toward 0. */
    const int winding_pos = candidate > pid->integral && candidate > 0.0f &&
                            spent + candidate > pid->out_limit;
    const int winding_neg = candidate < pid->integral && candidate < 0.0f &&
                            spent + candidate < -pid->out_limit;
    if (winding_pos) {
        if (pid->integral < 0.0f) {
            pid->integral = 0.0f;
        }
    } else if (winding_neg) {
        if (pid->integral > 0.0f) {
            pid->integral = 0.0f;
        }
    } else {
        pid->integral = candidate;
    }

    float d_term = 0.0f;
    if (pid->kd != 0.0f) {
        float rate = 0.0f;
        if (pid->have_prev) {
            rate = finite_or((measurement - pid->prev_meas) / dt, 0.0f);
        }
        /* Built for the interval this update is running at, whether or not
         * anybody moved the cutoff. Safe in any call order: a PID used on its
         * own gets its static coefficients on the first update, and one the
         * flight loop moves gets the numbers it was just given. */
        ak_pid_set_dterm_lpf(pid, pid->d_lpf1_hz, pid->d_lpf2_hz, dt);

        pid->d_filtered = ak_filter_pt1_apply(&pid->d_lpf1, rate);
        pid->d_filtered = ak_filter_pt1_apply(&pid->d_lpf2, pid->d_filtered);
        if (!is_finite_f(pid->d_filtered)) {
            ak_filter_pt1_reset(&pid->d_lpf1);
            ak_filter_pt1_reset(&pid->d_lpf2);
            pid->d_filtered = 0.0f;
        }
        d_term = finite_or(pid->kd * pid->gain_scale * pid->d_filtered *
                               d_max_multiplier(pid, pid->d_filtered, dt),
                           0.0f);
    }
    pid->d_term = d_term;
    pid->prev_meas = measurement;
    pid->have_prev = 1;

    float output = finite_or(pid->p_term + pid->integral - d_term + pid->ff_term, 0.0f);
    return ak_clampf(output, -pid->out_limit, pid->out_limit);
}
