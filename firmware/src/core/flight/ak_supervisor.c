#include "ak_supervisor.h"

#include <string.h>

void ak_sup_reset(ak_supervisor_t *sup)
{
    if (sup == 0) {
        return;
    }
    sup->state = AK_SUP_IDLE;
    sup->sat_run = 0;
    sup->sat_since_ms = 0u;
    sup->rate_run = 0;
    sup->rate_since_ms = 0u;
}

static float absf(float x)
{
    return x < 0.0f ? -x : x;
}

/* A NaN or an infinity is an exponent of all ones. Read from the bits rather
 * than with isfinite(), which a -ffast-math build (Betaflight's, and any port
 * that copies its flags) is allowed to fold to "always" - and a supervisor
 * whose NaN check compiles away is the failure it exists to catch. */
static int finite(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof bits);
    return (bits & 0x7F800000u) != 0x7F800000u;
}

/*
 * A run: true for as long as `now_true` has held, and a trip once it has held
 * for longer than `ms`. A sample that does not meet it ends the run, so the
 * time is continuous, not accumulated.
 */
static int run_exceeds(int *run, uint32_t *since, int now_true, uint32_t now_ms,
                       uint32_t ms)
{
    if (!now_true) {
        *run = 0;
        return 0;
    }
    if (!*run) {
        *run = 1;
        *since = now_ms;
    }
    return (uint32_t)(now_ms - *since) > ms;
}

ak_sup_reason_t ak_sup_check(ak_supervisor_t *sup, const ak_sup_config_t *cfg,
                             const ak_sup_sample_t *s)
{
    if (sup == 0 || cfg == 0 || s == 0 || s->out == 0) {
        return AK_SUP_INVALID;
    }
    const ak_ctrl_output_t *out = s->out;

    /* The pilot first in effect, though it is checked in the enum's order:
     * every condition below returns, so the runs only advance on a sample
     * that has got that far, and that is deliberate - a NaN is not also a
     * saturation. */
    for (int i = 0; i < 3; i++) {
        if (!finite(out->torque[i]) ||
            (s->rate_sp != 0 && !finite(s->rate_sp[i])) ||
            (s->rate != 0 && !finite(s->rate[i]))) {
            return AK_SUP_NAN;
        }
    }
    if (!finite(out->thrust) || !finite(s->att_err)) {
        return AK_SUP_NAN;
    }
    if (!out->valid) {
        return AK_SUP_INVALID;
    }
    if (cfg->deadline_us != 0u && s->step_us != UINT32_MAX &&
        s->step_us > cfg->deadline_us) {
        return AK_SUP_OVERRUN;
    }

    int pinned = !finite(cfg->sat_level);
    int rate_bad = !finite(cfg->rate_err);
    float worst_rate = 0.0f;
    for (int i = 0; i < 3; i++) {
        if (!pinned && absf(out->torque[i]) >= cfg->sat_level) {
            pinned = 1;
        }
        if (s->rate_sp != 0 && s->rate != 0) {
            float e = absf(s->rate_sp[i] - s->rate[i]);
            if (!finite(e)) {
                return AK_SUP_NAN;
            }
            if (e > worst_rate) {
                worst_rate = e;
            }
        }
    }
    int sat = run_exceeds(&sup->sat_run, &sup->sat_since_ms, pinned, s->now_ms,
                          cfg->sat_ms);
    int rate = run_exceeds(&sup->rate_run, &sup->rate_since_ms,
                           rate_bad || worst_rate > cfg->rate_err, s->now_ms,
                           cfg->rate_ms);
    if (sat) {
        return AK_SUP_SATURATED;
    }
    if (rate) {
        return AK_SUP_RATE_ERROR;
    }
    if (s->att_err >= 0.0f && (!finite(cfg->att_err) || s->att_err > cfg->att_err)) {
        return AK_SUP_ATT_ERROR;
    }
    if (s->kill) {
        return AK_SUP_KILL;
    }
    return AK_SUP_NONE;
}

const char *ak_sup_reason_name(ak_sup_reason_t reason)
{
    switch (reason) {
    case AK_SUP_NONE:
        return "none";
    case AK_SUP_NAN:
        return "nan";
    case AK_SUP_INVALID:
        return "invalid";
    case AK_SUP_OVERRUN:
        return "overrun";
    case AK_SUP_SATURATED:
        return "saturated";
    case AK_SUP_RATE_ERROR:
        return "rate error";
    case AK_SUP_ATT_ERROR:
        return "attitude error";
    case AK_SUP_KILL:
        return "kill switch";
    default:
        return "unknown";
    }
}

const char *ak_sup_state_name(ak_sup_state_t state)
{
    switch (state) {
    case AK_SUP_IDLE:
        return "idle";
    case AK_SUP_ACTIVE:
        return "supervising";
    case AK_SUP_TRIPPED:
        return "tripped";
    default:
        return "unknown";
    }
}
