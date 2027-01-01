#ifndef AK_FLIGHT_SUPERVISOR_H
#define AK_FLIGHT_SUPERVISOR_H

#include <stdint.h>

#include "ak_controller.h"

/*
 * The supervisor: runtime assurance in
 * the simplex shape. While a controller other than the PID drives
 * the mixer, the PID is stepped beside it every step, and on any of the trip
 * conditions below the PID takes the mixer **in the same step**. The trip
 * latches until the aircraft is disarmed or the pilot re-enables it on the
 * controller switch (low, then high), and the reason is kept.
 *
 * While the PID itself is the active controller - the only case a real
 * aircraft can arm today, because the gate refuses any other - the
 * supervisor is idle: there is nothing to fall back *to*, and nothing changes.
 * What exercises it is a fault-injection controller in the host tests.
 *
 * This file is the trip logic alone, as pure functions on its state, so each
 * condition can be tested without a flight. ak_flight.c owns the stepping,
 * the bumpless transfer and the latch's release.
 */

typedef enum {
    AK_SUP_NONE = 0,
    AK_SUP_NAN,          /* a NaN or an infinity in the output */
    AK_SUP_INVALID,      /* the controller said `valid = 0` */
    AK_SUP_OVERRUN,      /* its step took longer than sup_deadline_us */
    AK_SUP_SATURATED,    /* a torque pinned at the limit past sup_sat_ms */
    AK_SUP_RATE_ERROR,   /* rate error past sup_rate_err for sup_rate_ms */
    AK_SUP_ATT_ERROR,    /* angle mode, attitude error past sup_att_err */
    AK_SUP_KILL,         /* the pilot's controller switch went low */
    AK_SUP_REASONS
} ak_sup_reason_t;

typedef enum {
    AK_SUP_IDLE = 0,     /* the PID is the active controller */
    AK_SUP_ACTIVE,       /* another controller drives, supervised */
    AK_SUP_TRIPPED,      /* it tripped: the PID drives, latched */
} ak_sup_state_t;

/* The thresholds, in the core's units (the parameters a pilot sets are in
 * degrees and milliseconds and are converted once by the flight core). */
typedef struct {
    float    sat_level;     /* |torque| at or above this is "at the limit" */
    uint32_t sat_ms;        /* ... for longer than this trips */
    float    rate_err;      /* rad/s, on any axis */
    uint32_t rate_ms;       /* ... for longer than this trips */
    float    att_err;       /* rad, angle mode only; trips at once */
    uint32_t deadline_us;   /* 0 = not checked */
} ak_sup_config_t;

typedef struct {
    ak_sup_state_t  state;
    ak_sup_reason_t reason;       /* why it last tripped; kept after a re-enable */
    uint32_t        trips;        /* since boot */
    uint32_t        tripped_ms;   /* when it last tripped */
    int             sat_run;      /* a saturation run is in progress */
    uint32_t        sat_since_ms;
    int             rate_run;     /* a rate-error run is in progress */
    uint32_t        rate_since_ms;
} ak_supervisor_t;

/* What one step of the active controller looked like, for the check. */
typedef struct {
    const ak_ctrl_output_t *out;
    const float *rate_sp;      /* [3], rad/s */
    const float *rate;         /* [3], rad/s */
    float        att_err;      /* rad, the larger of roll and pitch; < 0 when
                                * not in angle mode */
    uint32_t     step_us;      /* how long the step took; UINT32_MAX unknown */
    int          kill;         /* the pilot's switch says "PID" */
    uint32_t     now_ms;
} ak_sup_sample_t;

/* Clears the runs and the latch; the trip count and the last reason stay. */
void ak_sup_reset(ak_supervisor_t *sup);

/*
 * The first trip condition this sample meets, in the order of the enum, or
 * AK_SUP_NONE. Advances the saturation and rate-error runs. Changes neither
 * the state nor the latch: the caller decides what a trip does.
 */
ak_sup_reason_t ak_sup_check(ak_supervisor_t *sup, const ak_sup_config_t *cfg,
                             const ak_sup_sample_t *s);

/* The reason's name, as the console and the log print it. */
const char *ak_sup_reason_name(ak_sup_reason_t reason);
const char *ak_sup_state_name(ak_sup_state_t state);

#endif /* AK_FLIGHT_SUPERVISOR_H */
