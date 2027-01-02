#include "ak_launch.h"

#include <float.h>

#include "ak_math.h"

static int launch_finite(float value)
{
    return value >= -FLT_MAX && value <= FLT_MAX;
}

void ak_launch_init(ak_launch_t *launch)
{
    if (launch == 0) {
        return;
    }
    /*
     * The reference's numbers, and the reason for each is in the header: the
     * throttle and the climb angle are what INAV launches a wing with, the
     * timeout is its own limit on the manoeuvre, and the abort fraction is the
     * one this firmware already takes a mission back with.
     *
     * The climb is the one that is airframe. 18 degrees is INAV's default for
     * an aircraft that flies at ten to twenty metres a second on the wing; a
     * heavier wing, or a calm day with no wind to launch into, wants less. It is
     * a parameter for that reason, and nothing here has flown.
     */
    launch->cfg.throttle = 0.70f;
    launch->cfg.climb_deg = 18.0f;
    launch->cfg.abort_stick = 0.15f;
    launch->cfg.timeout_ms = 5000u;
    launch->active = 0;
    launch->started_ms = 0;
    launch->ended_because = AK_LAUNCH_REASON_NONE;
}

void ak_launch_start(ak_launch_t *launch, uint32_t now_ms)
{
    if (launch == 0 || launch->active) {
        return;
    }
    launch->active = 1;
    launch->started_ms = now_ms;
    launch->ended_because = AK_LAUNCH_REASON_NONE;
}

void ak_launch_stop(ak_launch_t *launch, ak_launch_reason_t why)
{
    if (launch == 0) {
        return;
    }
    if (launch->active) {
        launch->ended_because = (int)why;
    }
    launch->active = 0;
}

int ak_launch_active(const ak_launch_t *launch)
{
    return launch != 0 && launch->active;
}

int ak_launch_check_attitude(ak_launch_t *launch, float roll_rad,
                             float pitch_rad, float max_bank_deg,
                             float min_pitch_deg)
{
    if (launch == 0 || !launch->active) {
        return 0;
    }
    if (!launch_finite(roll_rad) || !launch_finite(pitch_rad) ||
        !launch_finite(max_bank_deg) || !launch_finite(min_pitch_deg) ||
        max_bank_deg <= 0.0f) {
        ak_launch_stop(launch, AK_LAUNCH_REASON_ATTITUDE);
        return 1;
    }
    if (ak_absf(roll_rad) > ak_deg2rad(max_bank_deg) ||
        pitch_rad < ak_deg2rad(min_pitch_deg)) {
        ak_launch_stop(launch, AK_LAUNCH_REASON_ATTITUDE);
        return 1;
    }
    return 0;
}

int ak_launch_step(ak_launch_t *launch, const ak_rc_command_t *pilot,
                   float max_tilt_rad, uint32_t now_ms, ak_rc_command_t *out)
{
    if (launch == 0 || !launch->active || pilot == 0 || out == 0) {
        return 0;
    }

    if (!launch_finite(launch->cfg.throttle) ||
        !launch_finite(launch->cfg.climb_deg) ||
        !launch_finite(launch->cfg.abort_stick) ||
        launch->cfg.abort_stick < 0.0f ||
        !(max_tilt_rad > 0.0f && max_tilt_rad <= FLT_MAX)) {
        ak_launch_stop(launch, AK_LAUNCH_REASON_OFF);
        return 0;
    }

    /*
     * The pilot's sticks end it, and this comes first: non-finite pilot input
     * also hands control back safely rather than bypassing the comparison.
     */
    float abort = launch->cfg.abort_stick;
    if (!launch_finite(pilot->roll) || !launch_finite(pilot->pitch) ||
        !launch_finite(pilot->yaw) ||
        ak_absf(pilot->roll) > abort || ak_absf(pilot->pitch) > abort ||
        ak_absf(pilot->yaw) > abort) {
        ak_launch_stop(launch, AK_LAUNCH_REASON_STICK);
        return 0;
    }

    if ((uint32_t)(now_ms - launch->started_ms) >= launch->cfg.timeout_ms) {
        ak_launch_stop(launch, AK_LAUNCH_REASON_TIMEOUT);
        return 0;
    }

    /*
     * The climb as a fraction of the travel the core scales by: the caller
     * passes the same limit the angle loop divides its stick input by, so "18
     * degrees" here is 18 degrees of attitude out of the loop. A climb angle
     * larger than the aircraft's own tilt limit is clamped rather than
     * commanded and then clipped by a second piece of code.
     */
    float climb_rad = ak_deg2rad(launch->cfg.climb_deg);
    float fraction = climb_rad / max_tilt_rad;

    out->roll = 0.0f;
    out->pitch = ak_clampf(fraction, 0.0f, 1.0f);
    out->yaw = 0.0f;
    out->throttle = ak_clampf(launch->cfg.throttle, 0.0f, 1.0f);
    /* Angle mode whatever the pilot's mode switch says: the launch is an
     * attitude to hold, and a rate command in the same two seconds would be an
     * aircraft rotating until somebody stops it. */
    out->angle_mode = 1;
    out->arm_request = pilot->arm_request;
    return 1;
}

const char *ak_launch_reason_name(ak_launch_reason_t why)
{
    switch (why) {
    case AK_LAUNCH_REASON_STICK:
        return "a stick";
    case AK_LAUNCH_REASON_TIMEOUT:
        return "the time";
    case AK_LAUNCH_REASON_OFF:
        return "the switch";
    case AK_LAUNCH_REASON_ATTITUDE:
        return "attitude";
    case AK_LAUNCH_REASON_NONE:
    default:
        return "nothing";
    }
}
