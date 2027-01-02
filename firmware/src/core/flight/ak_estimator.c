#include "ak_estimator.h"

#include <float.h>

#include "ak_math.h"

/* Outside this band the accelerometer is measuring manoeuvre, not gravity. */
#define AK_ACCEL_TRUST_LOW  0.7f
#define AK_ACCEL_TRUST_HIGH 1.3f
#define AK_CONVERGE_UPDATES 50

/*
 * In flight. A correction this slow barely follows a manoeuvre, and the limit
 * on the error it acts on bounds what a sustained false "down" can do:
 * AK_FLIGHT_ERR_MAX / AK_FLIGHT_TAU = 0.5 deg/s of attitude, plus the walk of
 * the bias estimate (0.05 deg/s each second). Chosen by sweeping the host test:
 * faster follows the manoeuvres, slower lets the bias run further first.
 */
#define AK_FLIGHT_TAU      10.0f
#define AK_FLIGHT_ERR_MAX  0.0872665f /* 5 degrees, as the sine of the angle */
#define AK_FLIGHT_KI       (1.0f / (AK_FLIGHT_TAU * AK_FLIGHT_TAU))
/* Only near 1 g, only when the aircraft is not rotating much, and above all
 * only when it is not turning: a coordinated turn reads "level" while banked.
 * The turn gate is on the rate about the vertical, which is what makes the
 * centripetal acceleration. It has to be low, because a fast wing turns slowly:
 * 25 degrees of bank at 35 m/s is 7 deg/s. */
#define AK_FLIGHT_G_BAND   0.1f
#define AK_FLIGHT_RATE_MAX 0.1745329f /* 10 deg/s */
#define AK_FLIGHT_TURN_MAX 0.0523599f /* 3 deg/s */
#define AK_FLIGHT_LP_TAU   0.2f
/* On the ground the accelerometer is gravity, so the bias is learned faster,
 * but only from samples that show an aircraft actually at rest. */
/* A fixed wing takes its turns out with a speed instead of gating on them: the
 * measured one while it is fresh, else the one configured for the aircraft
 * (est->cruise_m_s). A guess is far better than none - angle mode holds the
 * estimate, so levelling on an uncorrected turn steepens the turn, and the
 * simulated wing flew into the ground that way. */
#define AK_SPEED_STALE_S   2.0f
#define AK_GRAVITY_M_S2    9.80665f
#define AK_GROUND_KI       0.4f
#define AK_GROUND_G_BAND   0.05f
/* No healthy, once-calibrated MEMS part drifts further than this. */
#define AK_BIAS_MAX        0.0872665f /* 5 deg/s */

/*
 * How far the published angles may sit from what the quaternion implies before
 * the quaternion is rebuilt from them.
 *
 * They should agree exactly: both come out of the same conversion applied to
 * the same quaternion, and nothing in this file writes one without the other.
 * A disagreement therefore means a *caller* wrote `est->roll` or `est->yaw`
 * directly - which is something this struct has always allowed and two things
 * still rely on: main.c's heading aid adds to `est->yaw`, and the tests set an
 * attitude before a step. A write like that has to be folded back into the
 * quaternion or it would be silently discarded by the next update, which is a
 * worse failure than the one F1 describes because it breaks working callers
 * rather than wrong ones.
 *
 * The threshold is well above the float noise of that round trip and far below
 * any attitude a caller could mean - for roll and pitch, which are always
 * inside (-pi, pi] and so have a fixed resolution. Yaw does not, and needs the
 * one below instead.
 */
#define AK_ATT_SYNC_EPS 1.0e-5f

/*
 * The same threshold for yaw, which is the one published angle with no bound on
 * it: `est->yaw` grows for as long as the aircraft keeps turning one way, and
 * so does the spacing between the floats that can hold it.
 *
 * A fixed epsilon stops being a test at all once that spacing is larger than
 * it. At AK_ATT_SYNC_EPS the crossover is around 140 rad, twenty-two turns -
 * and what it produces above there is not a small error. `est_resync` sees a
 * caller write on *every step*, rebuilds the quaternion from the euler angles,
 * and the round trip yaw -> sin/cos -> q -> atan2 -> yaw injects a bias every
 * time it runs. Measured, a pure yaw rotation at 500 Hz, against the angle it
 * should have reached:
 *
 *      60 rad    0.0002 deg        160 rad      3.19 deg
 *     100 rad    0.025  deg       1000 rad    174.9  deg
 *
 * which is a heading that is wrong by half a turn, arrived at by flying
 * straight. The audit that found this called it "loses precision after ~20
 * turns"; the turn count was about right and the consequence was much worse
 * than precision.
 *
 * So the tolerance is the resolution of the number being compared, plus the
 * fixed slack the small-angle case has always had. The slack term keeps the
 * behaviour at small yaw exactly as it was - a caller writing a yaw near zero
 * is still caught at 1e-5 - and the second is a few times the spacing between
 * the floats around `yaw`, which is the largest error this comparison can have
 * and still be about anything. Above the crossover it is the second term that
 * carries, and `est_resync` goes back to meaning "a caller wrote this", which
 * is the only thing it was ever supposed to mean.
 */
static float att_sync_eps_yaw(float yaw)
{
    return AK_ATT_SYNC_EPS + 4.0f * ak_absf(yaw) * FLT_EPSILON;
}

/*
 * Below this the gyro is reporting nothing worth calling a rotation, and the
 * exact step below divides by its magnitude. A gyro at rest is a real sample,
 * not a fault.
 */
#define AK_GYRO_DEADBAND 1.0e-3f

/*
 * Below this the course a module reports is noise: a hovering quad has no
 * direction of travel, and the module still reports one.
 *
 * Three metres a second, and a *lower* gate was tried and put back: the wind
 * correction above only helps once the navigator has learned the wind, and a
 * return spends its first seconds with the correction still at zero - so a
 * gate low enough to be cleared by the drift alone is a gate that aligns the
 * yaw to the weather, which is the failure this file exists to avoid.
 * Measured: at two metres a second the quadrotor's return held its station
 * 2.0 m from home against 0.5 m at three.
 */
#define AK_TRACK_MIN_SPEED 3.0f
/* The time constant of the pull toward the track, how close the residual has
 * to be before the aircraft may steer by it, and how long that agreement has
 * to hold. Time spent moving is not time spent aligned: a velocity-hold
 * controller flies along its current yaw estimate, so the ground track can
 * agree with an estimate that is still tens of degrees from the nose. */
#define AK_TRACK_TAU 3.0f
#define AK_TRACK_ACQUIRE_TAU 0.75f
#define AK_TRACK_ALIGNED_S 2.0f
#define AK_TRACK_ALIGNED_RAD 0.2094395f /* 12 degrees */
/* A course swinging faster than this is a turn or noise, not the straight leg
 * the alignment is allowed to learn from. */
#define AK_TRACK_MAX_COURSE_RATE 0.6108652f /* 35 degrees/s */

/*
 * ---------------------------------------------------------------------------
 * Attitude is a quaternion here, and that is the whole of F1's repair.
 *
 * The previous version added `gyro[0]*dt` to roll, `gyro[1]*dt` to pitch and
 * `gyro[2]*dt` to yaw. Those are body rates being used as if they were Euler
 * derivatives, and they are not: at a bank of phi with pitch theta the ZYX
 * relations are
 *
 *     roll'  = p + q sin(phi) tan(theta) + r cos(phi) tan(theta)
 *     pitch' = q cos(phi) - r sin(phi)
 *     yaw'   = (q sin(phi) + r cos(phi)) / cos(theta)
 *
 * so the three rates are coupled, and the factors run away as the pitch
 * approaches ninety degrees. At forty-five degrees of bank with a yaw rate of
 * one radian a second the old code moved yaw alone, and left pitch exactly
 * where it was, while the truth is zero roll, minus 0.707 pitch and plus 0.707
 * yaw. Measured, before this change: 36.5 degrees of error on a case the
 * existing 2,047 checks all passed, because every one of them held either a
 * decoupled attitude or a small angle.
 *
 * The repair is not to write those three lines out more carefully. It is to
 * stop carrying an attitude in the coordinates that have the singularity: the
 * quaternion has no gimbal lock, composes rotations exactly, and its
 * kinematics are one linear equation, q' = 0.5 q (x) (0, omega), which is what
 * makes the body-rate-to-attitude map correct by construction rather than by
 * three hand-derived coefficients.
 *
 * The Euler angles remain the published interface - the blackbox record, the
 * status telemetry and every controller in ak_flight.c read them - so they are
 * derived from the quaternion once per update instead of being integrated.
 * ---------------------------------------------------------------------------
 */

/* q <- q (x) exp(0.5 * omega * dt).
 *
 * The exact solution for a constant body rate over the step, which is the best
 * model of a gyro sample there is. RK4 was not used: for this equation the
 * closed form is both cheaper and exact, so the error it leaves is the gyro's
 * rather than the integrator's, and there is no step size to argue about. */
static void est_propagate(float *q, const float *gyro, float dt)
{
    float wx = gyro[0], wy = gyro[1], wz = gyro[2];
    float mag = ak_sqrtf(wx * wx + wy * wy + wz * wz);
    float c, s;
    float w, x, y, z;

    if (mag > AK_GYRO_DEADBAND) {
        c = ak_cosf(0.5f * mag * dt);
        s = ak_sinf(0.5f * mag * dt) / mag;
    } else {
        /* sin(h)/mag -> dt/2 as mag -> 0. */
        c = 1.0f;
        s = 0.5f * dt;
    }

    w = q[0]; x = q[1]; y = q[2]; z = q[3];
    q[0] = w * c       - x * (s * wx) - y * (s * wy) - z * (s * wz);
    q[1] = w * (s * wx) + x * c       + y * (s * wz) - z * (s * wy);
    q[2] = w * (s * wy) - x * (s * wz) + y * c       + z * (s * wx);
    q[3] = w * (s * wz) + x * (s * wy) - y * (s * wx) + z * c;
}

static void est_normalize(float *q)
{
    float n = ak_sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

    if (n > 1.0e-6f) {
        float inv = 1.0f / n;
        q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
    } else {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    }
}

/* The direction "up" points in the body frame, which is what a level
 * accelerometer measures. The third row of R = Rz(yaw) Ry(pitch) Rx(roll),
 * written out from q: the leading minus on the first component is what makes
 * atan2(-ax, hypot(ay,az)) come back as *plus* the pitch. */
static void est_body_up(const float *q, float *ux, float *uy, float *uz)
{
    float w = q[0], x = q[1], y = q[2], z = q[3];

    *ux = 2.0f * (x * z - w * y);
    *uy = 2.0f * (y * z + w * x);
    *uz = 1.0f - 2.0f * (x * x + y * y);
}

/* Roll and pitch out of the quaternion. The same two atan2 calls the old
 * accelerometer correction made, now asked of the estimate instead of the
 * sensor, so the published angles keep the convention every reader expects. */
static void est_euler_from_q(const float *q, float *roll, float *pitch)
{
    float ux, uy, uz;

    est_body_up(q, &ux, &uy, &uz);
    *roll  = ak_atan2f(uy, uz);
    *pitch = ak_atan2f(-ux, ak_sqrtf(uy * uy + uz * uz));
}

/* Yaw out of the quaternion, always inside (-pi, pi]. */
static float est_yaw_from_q(const float *q)
{
    float w = q[0], x = q[1], y = q[2], z = q[3];

    return ak_atan2f(2.0f * (x * y + w * z), 1.0f - 2.0f * (y * y + z * z));
}

/*
 * The angle between the two unit vectors, written as atan2(|a x b|, a . b)
 * rather than acos(a . b). There is no acos in ak_math.h, and that is not the
 * only reason: acos loses most of its precision exactly where this is read,
 * near zero, where the difference between half a degree and two degrees is the
 * whole question. atan2 keeps its resolution all the way down.
 */
float ak_estimator_innovation_deg(const ak_estimator_t *est, const float accel[3])
{
    float ux, uy, uz, n, d, cx, cy, cz, m;

    est_body_up(est->q, &ux, &uy, &uz);
    n = ak_sqrtf(accel[0] * accel[0] + accel[1] * accel[1] +
                 accel[2] * accel[2]);
    if (!(n >= 1.0e-6f && n <= FLT_MAX)) {
        return 180.0f;
    }
    d = (ux * accel[0] + uy * accel[1] + uz * accel[2]) / n;
    cx = uy * accel[2] - uz * accel[1];
    cy = uz * accel[0] - ux * accel[2];
    cz = ux * accel[1] - uy * accel[0];
    m = ak_sqrtf(cx * cx + cy * cy + cz * cz) / n;
    return ak_rad2deg(ak_atan2f(m, d));
}

static void est_q_from_euler(float *q, float roll, float pitch, float yaw)
{
    float cr = ak_cosf(roll * 0.5f),  sr = ak_sinf(roll * 0.5f);
    float cp = ak_cosf(pitch * 0.5f), sp = ak_sinf(pitch * 0.5f);
    /* The quaternion has no room for the turns est->yaw may have accumulated.
     * The sine and cosine of a heading do not care how many there were. */
    float hy = ak_wrap_pi(yaw) * 0.5f;
    float cy = ak_cosf(hy), sy = ak_sinf(hy);

    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

/* Fold any write a caller made to the published angles back into the
 * quaternion. See AK_ATT_SYNC_EPS. */
static void est_resync(ak_estimator_t *est)
{
    float roll, pitch;
    float psi = est_yaw_from_q(est->q);

    est_euler_from_q(est->q, &roll, &pitch);

    if (ak_absf(roll - est->roll) < AK_ATT_SYNC_EPS &&
        ak_absf(pitch - est->pitch) < AK_ATT_SYNC_EPS &&
        ak_absf(ak_wrap_pi(psi - est->yaw)) < att_sync_eps_yaw(est->yaw)) {
        return;
    }

    est_q_from_euler(est->q, est->roll, est->pitch, est->yaw);
}

/* Rotate the estimate a little way toward the direction gravity is actually
 * coming from. `ux,uy,uz` is the measured specific force as a unit vector and
 * `gain` is the fraction of the remaining error to take out this update.
 *
 * The rotation that would bring the predicted up onto the measured one, to
 * first order, is `measured x predicted` - its magnitude is the sine of the
 * angle between them and its direction is the axis to turn about. That it
 * cannot touch yaw is not an accident of the formula: two vectors that are
 * both "up-like" span a plane whose normal is horizontal in the body frame, so
 * the correction is a levelling and nothing else. Gravity has never been able
 * to say which way the nose is pointing and this does not pretend otherwise.
 *
 * The order of that product is the whole of the sign, and this file had it
 * backwards first time. A body-frame rotation of delta changes the up vector
 * the body sees to `up - delta x up`, so levelling to a measured `m` wants
 * `delta x up = up - m`, which `m x up` satisfies and `up x m` does not. The
 * check that settles it is one line: level, with the true roll at twenty
 * degrees, `m x up` has a positive body-x component and rolling further over
 * is what has to happen. `up x m` gives minus that, so the "correction" drove
 * the estimate away from gravity - invisible over one second and one hundred
 * and fifty degrees wrong over five. */
static void est_rotate(float *q, float dx, float dy, float dz)
{
    float w, x, y, z;

    /* q <- q (x) (1, d/2): a rotation of |d| about d, in body axes, which is
     * the side of the product a body-frame increment belongs on. */
    w = q[0]; x = q[1]; y = q[2]; z = q[3];
    q[0] = w - 0.5f * (x * dx + y * dy + z * dz);
    q[1] = x + 0.5f * (w * dx + y * dz - z * dy);
    q[2] = y + 0.5f * (w * dy - x * dz + z * dx);
    q[3] = z + 0.5f * (w * dz + x * dy - y * dx);
}

static void est_gravity_correct(float *q, float ux, float uy, float uz,
                                float gain)
{
    float px, py, pz;

    est_body_up(q, &px, &py, &pz);
    est_rotate(q, (uy * pz - uz * py) * gain, (uz * px - ux * pz) * gain,
               (ux * py - uy * px) * gain);
}

/* measured x predicted up: the levelling error, in body axes, whose length is
 * the sine of the angle for unit vectors. See est_gravity_correct(). */
static void est_error(const float *q, const float *u, float *e)
{
    float px, py, pz;

    est_body_up(q, &px, &py, &pz);
    e[0] = u[1] * pz - u[2] * py;
    e[1] = u[2] * px - u[0] * pz;
    e[2] = u[0] * py - u[1] * px;
}

static void est_learn_bias(ak_estimator_t *est, const float *e, float ki,
                           float dt)
{
    for (int i = 0; i < 3; i++) {
        est->bias[i] = ak_clampf(est->bias[i] - ki * e[i] * dt,
                                 -AK_BIAS_MAX, AK_BIAS_MAX);
    }
}

static float est_wing_speed(const ak_estimator_t *est)
{
    if (est->speed_age_s < AK_SPEED_STALE_S &&
        est->speed_m_s >= AK_TRACK_MIN_SPEED &&
        est->speed_m_s <= FLT_MAX) {
        return est->speed_m_s;
    }
    /* The parameter table refuses these; a caller writing the field directly
     * gets the default rather than a NaN attitude. NaN fails both tests. */
    return est->cruise_m_s > 0.0f && est->cruise_m_s <= FLT_MAX
               ? est->cruise_m_s
               : AK_WING_CRUISE_DEFAULT_M_S;
}

static void est_flight_correct(ak_estimator_t *est, float dt)
{
    const float *a = est->accel_lp;
    const float *w = est->rate_lp;
    float g = ak_sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float rate = ak_sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    float u[3], e[3], v[3];
    float ux, uy, uz, m, limit, gain;

    est_body_up(est->q, &ux, &uy, &uz);
    if (ak_absf(g - 1.0f) > AK_FLIGHT_G_BAND || rate > AK_FLIGHT_RATE_MAX ||
        (!est->fixed_wing &&
         ak_absf(w[0] * ux + w[1] * uy + w[2] * uz) > AK_FLIGHT_TURN_MAX)) {
        return;
    }
    for (int i = 0; i < 3; i++) {
        u[i] = a[i] / g;
    }
    est_error(est->q, u, e);

    /* Saturate rather than reject: a large real error must still be worked
     * off, just no faster than a small one at the limit. */
    m = ak_sqrtf(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
    limit = m > AK_FLIGHT_ERR_MAX ? AK_FLIGHT_ERR_MAX / m : 1.0f;
    gain = dt / (AK_FLIGHT_TAU + dt);
    for (int i = 0; i < 3; i++) {
        e[i] *= limit;
        v[i] = e[i] * gain;
    }
    est_learn_bias(est, e, AK_FLIGHT_KI, dt);
    est_rotate(est->q, v[0], v[1], v[2]);
}

/* The bias, only from an aircraft at rest that the estimate has already
 * nearly settled on. Judged on the low-passed signals, so that vibration does
 * not decide it. */
static void est_ground_learn(ak_estimator_t *est, float dt)
{
    const float *a = est->accel_lp;
    const float *w = est->rate_lp;
    float g = ak_sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float u[3], e[3];

    if (ak_absf(g - 1.0f) > AK_GROUND_G_BAND ||
        ak_sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) >
            AK_FLIGHT_RATE_MAX) {
        return;
    }
    for (int i = 0; i < 3; i++) {
        u[i] = a[i] / g;
    }
    est_error(est->q, u, e);
    if (ak_sqrtf(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]) <
        AK_FLIGHT_ERR_MAX) {
        est_learn_bias(est, e, AK_GROUND_KI, dt);
    }
}

static void est_publish(ak_estimator_t *est)
{
    float psi = est_yaw_from_q(est->q);

    est_euler_from_q(est->q, &est->roll, &est->pitch);
    /* est->yaw is carried unwrapped - see ak_estimator_aid_heading() - so the
     * quaternion's answer, which is always inside (-pi, pi], is moved to the
     * turn nearest the heading already published rather than replacing it. A
     * yaw of 365 degrees stays 365 and a yaw that has wound round three times
     * keeps its three turns. */
    est->yaw += ak_wrap_pi(psi - est->yaw);
}

void ak_estimator_init(ak_estimator_t *est, float tau)
{
    est->roll = 0.0f;
    est->pitch = 0.0f;
    est->yaw = 0.0f;
    est->q[0] = 1.0f;
    est->q[1] = 0.0f;
    est->q[2] = 0.0f;
    est->q[3] = 0.0f;
    est->tau = tau;
    est->in_flight = 0;
    est->hold_s = 0.0f;
    est->fixed_wing = 0;
    est->speed_m_s = 0.0f;
    est->speed_age_s = AK_SPEED_STALE_S;
    est->cruise_m_s = AK_WING_CRUISE_DEFAULT_M_S;
    ak_estimator_reset_bias(est);
    for (int i = 0; i < 3; i++) {
        est->accel_lp[i] = 0.0f;
        est->rate_lp[i] = 0.0f;
    }
    est->lp_primed = 0;
    est->converged = 0;
    est->accel_used = 0;
    est->track_aligned_s = 0.0f;
    est->track_aligned = 0;
    est->track_last_course = 0.0f;
    est->track_have_course = 0;
    est->track_course_dt = 0.0f;
}

void ak_estimator_reset_bias(ak_estimator_t *est)
{
    est->bias[0] = 0.0f;
    est->bias[1] = 0.0f;
    est->bias[2] = 0.0f;
}

void ak_estimator_aid_heading(ak_estimator_t *est, float course_rad,
                              float speed_m_s, float dt)
{
    float error;
    float alpha;

    if (!(dt > 0.0f && dt <= FLT_MAX) ||
        !(course_rad >= -FLT_MAX && course_rad <= FLT_MAX) ||
        !(speed_m_s >= -FLT_MAX && speed_m_s <= FLT_MAX)) {
        return;
    }
    est->speed_m_s = speed_m_s;
    est->speed_age_s = 0.0f;
    if (speed_m_s < AK_TRACK_MIN_SPEED) {
        /* Not moving in a direction worth believing. The alignment that was
         * earned while moving is kept - it does not rot in a hover - but a
         * hover cannot earn more of it, and the course-rate span restarts once
         * motion resumes. */
        est->track_have_course = 0;
        est->track_course_dt = 0.0f;
        return;
    }

    /* The shortest way round, which is what this is for: a course of five
     * degrees against a yaw of three hundred and fifty-five are ten degrees
     * apart, not three hundred and fifty. The yaw itself is carried unwrapped -
     * see ak_wrap_pi() - so the error can be any number of turns out and the
     * wrap has to cope with that. */
    error = ak_wrap_pi(course_rad - est->yaw);

    float tau = est->track_aligned ? AK_TRACK_TAU : AK_TRACK_ACQUIRE_TAU;
    alpha = dt / (tau + dt);
    est->yaw += error * alpha;

    /* The quaternion is not touched here. This adjusts the published heading,
     * and ak_estimator_update() folds that back into the attitude on its next
     * call (est_resync) - which is also what lets a caller set est->yaw by
     * hand and have it mean something. */
    /*
     * Alignment is permission to use the estimate for control, not merely a
     * duration. Until the residual is small the navigator keeps making the
     * deliberate forward alignment leg; once it is small, a straight course
     * has to agree for two seconds before the aircraft may translate on it.
     *
     * The estimate then flies along its own heading, so GPS course cannot
     * independently reveal a remaining offset: both agree by construction.
     * The residual at the moment this permission is granted is therefore the
     * evidence, and it is why the old "moving for two seconds" rule could
     * lock in a heading that was almost fifty degrees out.
     */
    /* Measure course rate across the elapsed time between actual GPS course
     * updates rather than dividing a 5 Hz course step by the 1 kHz loop dt. */
    float course_rate = 0.0f;
    if (!est->track_have_course) {
        est->track_last_course = course_rad;
        est->track_have_course = 1;
        est->track_course_dt = 0.0f;
    } else if (course_rad != est->track_last_course) {
        float span = est->track_course_dt + dt;
        course_rate = ak_absf(ak_wrap_pi(course_rad - est->track_last_course)) /
                      span;
        est->track_last_course = course_rad;
        est->track_course_dt = 0.0f;
    } else {
        est->track_course_dt += dt;
    }

    if (ak_absf(error) <= AK_TRACK_ALIGNED_RAD &&
        course_rate <= AK_TRACK_MAX_COURSE_RATE) {
        est->track_aligned_s += dt;
    } else {
        est->track_aligned_s = 0.0f;
    }

    if (!est->track_aligned &&
        est->track_aligned_s >= AK_TRACK_ALIGNED_S) {
        est->track_aligned = 1;
    }
}

void ak_estimator_air_track(int32_t speed_mm_s, int32_t course_e5,
                            float wind_n_m_s, float wind_e_m_s,
                            float *speed_m_s, float *course_rad)
{
    float course = ak_deg2rad((float)course_e5 / 100000.0f);
    float ground = (float)speed_mm_s / 1000.0f;
    float vn = ground * ak_cosf(course) + wind_n_m_s;
    float ve = ground * ak_sinf(course) + wind_e_m_s;

    *speed_m_s = ak_sqrtf(vn * vn + ve * ve);
    *course_rad = ak_atan2f(ve, vn);
}

void ak_estimator_update(ak_estimator_t *est, const ak_imu_sample_t *imu, float dt)
{
    float ax, ay, az, magnitude;
    float rate[3], level[3];

    if (!imu->valid || !(dt > 0.0f && dt <= FLT_MAX)) {
        return;
    }
    for (int i = 0; i < 3; i++) {
        if (!(imu->accel[i] >= -FLT_MAX && imu->accel[i] <= FLT_MAX) ||
            !(imu->gyro[i] >= -FLT_MAX && imu->gyro[i] <= FLT_MAX)) {
            return;
        }
    }

    /* Anything a caller wrote to est->roll / est->pitch / est->yaw since the
     * last update is taken as the new attitude, before the gyro moves it. */
    est_resync(est);

    ax = imu->accel[0];
    ay = imu->accel[1];
    az = imu->accel[2];
    magnitude = ak_sqrtf(ax * ax + ay * ay + az * az);

    for (int i = 0; i < 3; i++) {
        rate[i] = imu->gyro[i] - est->bias[i];
        level[i] = imu->accel[i];
    }
    /* Flying forward at speed V while turning at omega accelerates the
     * aircraft by omega x (V, 0, 0), which the accelerometer reports negated.
     * Adding it back leaves gravity. */
    if (est->in_flight && est->fixed_wing) {
        float k = est_wing_speed(est) / AK_GRAVITY_M_S2;

        level[1] += rate[2] * k;
        level[2] -= rate[1] * k;
    }
    if (est->speed_age_s < AK_SPEED_STALE_S) {
        est->speed_age_s += dt;
    }
    for (int i = 0; i < 3; i++) {
        /* Kept running on the ground too, so take-off starts from truth. */
        if (est->lp_primed) {
            float k = dt / (AK_FLIGHT_LP_TAU + dt);
            est->accel_lp[i] += (level[i] - est->accel_lp[i]) * k;
            est->rate_lp[i] += (rate[i] - est->rate_lp[i]) * k;
        } else {
            est->accel_lp[i] = level[i];
            est->rate_lp[i] = rate[i];
        }
    }
    est->lp_primed = 1;

    /* The gyro carries the estimate between accelerometer updates, exactly. */
    est_propagate(est->q, rate, dt);

    if (est->in_flight) {
        if (est->hold_s > 0.0f) {
            est->hold_s -= dt;
        } else {
            est_flight_correct(est, dt);
        }
    } else if (magnitude > AK_ACCEL_TRUST_LOW &&
               magnitude < AK_ACCEL_TRUST_HIGH) {
        float inv = 1.0f / magnitude;
        float u[3] = { ax * inv, ay * inv, az * inv };

        est_ground_learn(est, dt);

        /* The accel weight of the complementary filter, unchanged: the old
         * code used (1 - tau/(tau+dt)) on the angle error and this takes the
         * same fraction of it, just as a rotation about a cross product
         * instead of two independent scalar pulls. */
        est_gravity_correct(est->q, u[0], u[1], u[2], dt / (est->tau + dt));

        if (est->accel_used < AK_CONVERGE_UPDATES) {
            est->accel_used++;
            if (est->accel_used >= AK_CONVERGE_UPDATES) {
                est->converged = 1;
            }
        }
    }

    est_normalize(est->q);
    est_publish(est);
}
