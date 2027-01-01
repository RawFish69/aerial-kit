#ifndef AK_FLIGHT_CONTROLLER_H
#define AK_FLIGHT_CONTROLLER_H

#include <stdint.h>

/*
 * The controller slot.
 *
 * Everything between the setpoints and the mixer is one controller behind
 * this interface, so a second control family (LQR, MPC, a learned policy) can
 * be put in the same place as the PID without the flight loop knowing which it
 * is. The supervisor and the shadow slot are built on it.
 *
 * Units are the core's, not degrees: rates in rad/s, the attitude as the
 * estimator's own quaternion (w, x, y, z), so nothing converts at the one
 * boundary every controller shares.
 *
 * A controller other than the PID cannot be armed: none is built, and
 * selecting one is refused at the arming gate (AK_ARM_CONTROLLER), with its
 * own reason.
 */

/* The families, as `ctrl_active` numbers them. The numbers are the
 * parameter's identity and are appended to, never renumbered. Only PID is
 * built; the others are names a pilot can select and the gate refuses. */
typedef enum {
    AK_CTRL_PID = 0,
    AK_CTRL_LQR,
    AK_CTRL_MPC,
    AK_CTRL_RL,
    AK_CTRL_FAMILIES
} ak_ctrl_id_t;

typedef struct {
    float rate[3];       /* body rates, rad/s, after the gyro chain */
    float att_q[4];      /* attitude quaternion (w, x, y, z), the estimator's */
    float accel_g[3];    /* the gravity direction, g (the core's convention) */
    float motor_rpm[8];  /* 0 when unknown (no bidirectional DShot) */
    float vbat_v;        /* 0 when the board has no reading */
    float dt_s;          /* this controller's own period */
} ak_ctrl_input_t;

typedef struct {
    float   rate_sp[3];  /* rad/s: what the rate loop is asked for */
    float   att_sp_q[4]; /* attitude target; identity when the mode is rate */
    float   throttle;    /* 0..1 collective */
    uint8_t mode;        /* AK_CTRL_MODE_* */
} ak_ctrl_setpoint_t;

#define AK_CTRL_MODE_RATE  0u
#define AK_CTRL_MODE_ANGLE 1u

typedef struct {
    float   torque[3];   /* normalised -1..1, what ak_mixer_apply_limited takes */
    float   thrust;      /* 0..1 */
    uint8_t valid;       /* 0 = refuse this output */
} ak_ctrl_output_t;

typedef struct ak_controller {
    const char *name;    /* "pid", "lqr", "mpc", "rl" */
    uint16_t    rate_hz; /* requested; 0 = the loop's own rate */
    int  (*init)(struct ak_controller *c, const void *params);
    void (*reset)(struct ak_controller *c);
    void (*step)(struct ak_controller *c, const ak_ctrl_input_t *in,
                 const ak_ctrl_setpoint_t *sp, ak_ctrl_output_t *out);
    void       *state;
} ak_controller_t;

/* The name `ctrl_active` value `id` selects, or "unknown". */
const char *ak_ctrl_name(uint32_t id);

/* Whether this build carries a controller for `id`. Only AK_CTRL_PID today. */
int ak_ctrl_built(uint32_t id);

#endif /* AK_FLIGHT_CONTROLLER_H */
