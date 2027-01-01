#ifndef AK_FLIGHT_PID_H
#define AK_FLIGHT_PID_H

#include "../filter/ak_filter.h"

/*
 * PID with the two details that matter in a rate loop:
 *
 *  - the derivative acts on the measurement, not on the error, so a stick step
 *    does not produce a derivative spike (the setpoint kick that shows up as a
 *    twitch on a fast airframe);
 *  - the integral is clamped and the output is clamped after the sum, so a
 *    held-out condition cannot wind up the term that is meant to fix it.
 *
 * Two upgrades, both off by default (`kff` 0, `relax_hz` 0),
 * so a configuration that does not ask for them flies exactly as before:
 *
 *  - **feed-forward**, `kff * setpoint`, added to the output. The static form,
 *    the one INAV's fixed-wing controller leans on (`fw_ff_*`): a wing's
 *    surface deflection is very nearly proportional to the roll or pitch rate
 *    it produces, so the feed-forward carries the command and P is left to
 *    correct what the model got wrong - instead of P having to see an error
 *    before anything moves. The derivative-of-setpoint form Betaflight calls
 *    feedforward came in a later slice as `kfd * ff_input`: the flight loop
 *    shapes the setpoint's speed per receiver frame and hands it over.
 *  - **I-term relax**, Betaflight's: during a fast stick move the setpoint
 *    differs from its own low-passed copy, and the integral's growth is scaled
 *    down by how far (to nothing at AK_PID_RELAX_THRESHOLD), so the integral
 *    does not wind up on the lag of a manoeuvre and overshoot at its end.
 *
 * And D_MAX (Betaflight's): `kd` is the D at rest, raised toward `kd *
 * d_max_ratio` while the D input or the stick's feed-forward moves fast.
 *
 * And anti-gravity's two hand-overs from the flight loop: an addition to `ki`
 * and a multiplier on P while the throttle is moving.
 *
 * No gain scheduling, no autotune: those belong to the tuning milestone, which
 * needs an airframe to tune against.
 *
 * The derivative is filtered by the D-term chain from roadmap 2.2: two PT1
 * sections, the first with a cutoff that can follow the throttle. It is the
 * same shape as the gyro chain and it is here rather than in the flight loop
 * because the derivative is computed here - the raw difference of two samples
 * divided by dt is the noisiest signal on the aircraft, and it is noise the P
 * and I terms never see because they act on the error rather than on its
 * difference.
 */

typedef struct {
    float kp;
    float ki;
    float kd;
    float i_limit;     /* absolute clamp on the integral term */
    float out_limit;   /* absolute clamp on the output */

    /* The D-term chain's coefficients, and what they are currently built for.
     * `d_lpf1_hz` is betaflight's `dterm_lpf1_static_hz` unless the caller has
     * moved it with `ak_pid_set_dterm_lpf` to follow the throttle. `d_lpf2_hz`
     * is `dterm_lpf2_static_hz` and is never dynamic - the reference applies
     * the throttle curve to each chain's *first* section only, and this is that
     * shape rather than an approximation of it. `d_dt` is the sample interval
     * the coefficients were built for; a change of loop rate or of the
     * integration plan's subdivision changes it, so it is compared and not
     * assumed. */
    ak_filter_pt1_t d_lpf1;
    ak_filter_pt1_t d_lpf2;
    float d_lpf1_hz;
    float d_lpf2_hz;
    float d_dt;

    float integral;
    float prev_meas;
    float d_filtered;
    int   have_prev;
    /* The proportional term the last update produced, `kp * error`, kept for
     * the blackbox (roadmap 4.1): the integral and the filtered derivative are
     * state and were always readable, while P was a local and could not be
     * logged. Written by every update and cleared by a reset; nothing in the
     * control law reads it back. */
    float p_term;

    /* Feed-forward: torque per rad/s of setpoint, 0 for none. `ff_term` is the
     * last update's `kff * setpoint`, kept for the same reason `p_term` is. */
    float kff;
    float ff_term;
    /* The second feed-forward, Betaflight's: `kfd` torque per rad/s^2 of the
     * stick's own setpoint speed, which the flight loop computes per receiver
     * frame and hands over as `ff_input` before each update (0 when nobody
     * does). `ff_term` is the sum of both. */
    float kfd;
    float ff_input;

    /* D_MAX, Betaflight's: `kd` is the D at rest and
     * `d_max_ratio` how far above it a fast move may take it (1 = off). The
     * boost is the larger of the D input's and the feed-forward's speed, each
     * times its gain, through Betaflight's two PT2s (85 Hz on the input,
     * 35 Hz on the multiplier); `d_max_mult` is the last update's multiplier,
     * for a test or a log. */
    float d_max_ratio;
    float d_max_gyro_gain;
    float d_max_sp_gain;
    ak_filter_pt2_t d_max_range;
    ak_filter_pt2_t d_max_lowpass;
    float d_max_dt;
    float d_max_mult;

    /* Anti-gravity, handed over by the flight loop before each
     * update: an addition to `ki` while the throttle is moving, and a
     * multiplier on P. 0 and 1 when nobody sets them; state, cleared by a
     * reset. */
    float ag_i_accel;
    float ag_p_boost;

    /* I-term relax: the low-pass of the setpoint whose difference from the
     * setpoint gates integration, its cutoff (0 = off), and the interval its
     * coefficient was built for. */
    ak_filter_pt1_t relax_lpf;
    float relax_hz;
    float relax_dt;
    int   relax_primed;
    /* The last update's factor on the integral's growth, 0..1, for a test or a
     * log to read: 1 when relax is off or the setpoint is steady. */
    float relax_factor;

    /* TPA: what the flight loop multiplies the gains by this
     * update. `gain_scale` applies to P, D and FF, `i_scale` to the integral's
     * growth (never to what is already stored, so a throttle change does not
     * step the output). Both 1 unless somebody sets them, and kept across a
     * reset - the loop sets them before every update. */
    float gain_scale;
    float i_scale;
    /* The D term the last update subtracted, `kd * gain_scale * d_filtered`,
     * kept so the blackbox logs what was applied rather than recomputing it
     * without the scale. */
    float d_term;
} ak_pid_t;

/* Betaflight's ITERM_RELAX_SETPOINT_THRESHOLD, 40 deg/s, in rad/s: a setpoint
 * this far from its low-passed copy stops the integral growing altogether. */
#define AK_PID_RELAX_THRESHOLD 0.6981317f

/* `d_lpf1_hz` is the D-term chain's first section: 0 disables it. This is the
 * static configuration, and the one a PID used on its own keeps. */
void  ak_pid_init(ak_pid_t *pid, float kp, float ki, float kd,
                  float i_limit, float out_limit, float d_lpf1_hz);

/* Clears the integrator and the derivative's state. The chain's coefficients
 * are kept: a reset throws away what the aircraft has measured, not what
 * somebody configured, and re-deriving them would put a filter back at its
 * default cutoff behind a caller's back. */
void  ak_pid_reset(ak_pid_t *pid);

/*
 * Move the D-term chain's two cutoffs, keeping its state - which is what a
 * dynamic low pass does when the throttle changes, and what this is for.
 *
 * The flight loop calls this once per integration piece with the first cutoff
 * resolved from the throttle (see `ak_flight_dyn_cutoff`). Calling it with the
 * same numbers is free: the coefficients are only rebuilt when one of them or
 * the sample interval actually moved, and `ak_pid_update` does that check too,
 * so a PID that nobody moves still gets coefficients built for its own dt.
 */
void  ak_pid_set_dterm_lpf(ak_pid_t *pid, float lpf1_hz, float lpf2_hz, float dt);

/* Feed-forward gain, torque per rad/s of setpoint; 0 turns it off. Kept
 * across a reset - it is configuration, not state. */
void  ak_pid_set_feedforward(ak_pid_t *pid, float kff);

/* The setpoint-speed feed-forward's gain, torque per rad/s^2; 0 turns it off.
 * Configuration, kept across a reset. */
void  ak_pid_set_feedforward_speed(ak_pid_t *pid, float kfd);

/* This update's setpoint speed, rad/s^2, from the flight loop. State: a reset
 * clears it. */
void  ak_pid_set_ff_input(ak_pid_t *pid, float speed);

/* D_MAX: `ratio` is d_max / d (1 or less turns it off); the two gains are
 * Betaflight's `0.00008 * d_max_gain / 35` and `0.00008 * d_max_advance / 35`,
 * per deg/s^2 of D input and of feed-forward. Configuration, kept across a
 * reset. */
void  ak_pid_set_d_max(ak_pid_t *pid, float ratio, float gyro_gain,
                       float sp_gain);

/* Anti-gravity for the next update: `i_accel` is added to `ki` (in its
 * units), `p_boost` multiplies P. 0 and 1 are none. */
void  ak_pid_set_anti_gravity(ak_pid_t *pid, float i_accel, float p_boost);

/* I-term relax's setpoint low-pass cutoff in Hz; 0 turns it off. */
void  ak_pid_set_iterm_relax(ak_pid_t *pid, float hz);

/* TPA's gain multipliers for the next update: P, D and FF by `scale`, the
 * integral's growth by `i_scale`. 1 and 1 is no attenuation. */
void  ak_pid_set_gain_scale(ak_pid_t *pid, float scale, float i_scale);

float ak_pid_update(ak_pid_t *pid, float setpoint, float measurement, float dt);

#endif /* AK_FLIGHT_PID_H */
