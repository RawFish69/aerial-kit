/*
 * Host fault-injection and safety tests for flight-mode transitions, arming
 * gates, supervisor checks, hand-launch assist, self-test, and RC receiver.
 */

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_flight.h"
#include "ak_launch.h"
#include "ak_math.h"
#include "ak_mixer.h"
#include "ak_rc.h"
#include "ak_rc_receiver.h"
#include "ak_selftest.h"
#include "ak_supervisor.h"
#include "tests.h"

static ak_imu_sample_t level_imu(uint32_t time_us)
{
    ak_imu_sample_t imu;

    memset(&imu, 0, sizeof imu);
    imu.accel[2] = 1.0f;
    imu.time_us = time_us;
    imu.valid = 1;
    return imu;
}

static ak_rc_input_t make_rc(uint32_t now_ms, float roll, float pitch,
                             float yaw, float throttle, int arm, int manual,
                             int ctrl_sw)
{
    ak_rc_config_t cfg;
    ak_rc_input_t rc;

    ak_rc_default_config(&cfg);
    memset(&rc, 0, sizeof rc);
    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.channel[AK_RC_ROLL] = roll >= 0.0f
        ? (uint16_t)((float)cfg.mid + roll * (float)(cfg.max - cfg.mid))
        : (uint16_t)((float)cfg.mid + roll * (float)(cfg.mid - cfg.min));
    /* Pitch is negated by ak_rc_decode (high channel = stick forward = nose down). */
    rc.channel[AK_RC_PITCH] = pitch >= 0.0f
        ? (uint16_t)((float)cfg.mid - pitch * (float)(cfg.mid - cfg.min))
        : (uint16_t)((float)cfg.mid - pitch * (float)(cfg.max - cfg.mid));
    rc.channel[AK_RC_YAW] = yaw >= 0.0f
        ? (uint16_t)((float)cfg.mid + yaw * (float)(cfg.max - cfg.mid))
        : (uint16_t)((float)cfg.mid + yaw * (float)(cfg.mid - cfg.min));
    rc.channel[AK_RC_THROTTLE] =
        (uint16_t)((float)cfg.min + throttle * (float)(cfg.max - cfg.min));
    rc.channel[AK_RC_ARM] = (uint16_t)(arm ? cfg.max : cfg.min);
    rc.channel[6] = (uint16_t)(manual ? cfg.max : cfg.min);
    rc.channel[7] = (uint16_t)(ctrl_sw ? cfg.max : cfg.min);
    rc.last_update_ms = now_ms;
    rc.valid = 1;
    return rc;
}

static void converge_and_arm(ak_flight_t *f, uint32_t *t_us)
{
    for (int i = 0; i < 80; i++) {
        *t_us += 1000u;
        ak_imu_sample_t imu = level_imu(*t_us);
        ak_rc_input_t rc = make_rc(*t_us / 1000u, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 1);
        ak_flight_step(f, &imu, &rc, *t_us, *t_us / 1000u);
    }
    for (int i = 0; i < 600; i++) {
        *t_us += 1000u;
        ak_imu_sample_t imu = level_imu(*t_us);
        ak_rc_input_t rc = make_rc(*t_us / 1000u, 0.0f, 0.0f, 0.0f, 0.0f, 1, 0, 1);
        ak_flight_step(f, &imu, &rc, *t_us, *t_us / 1000u);
    }
}

static int dummy_ctrl_step_calls;

static void ok_hover_ctrl_step(ak_controller_t *c, const ak_ctrl_input_t *in,
                               const ak_ctrl_setpoint_t *sp,
                               ak_ctrl_output_t *out)
{
    (void)c;
    (void)in;
    dummy_ctrl_step_calls++;
    out->torque[0] = 0.0f;
    out->torque[1] = 0.0f;
    out->torque[2] = 0.0f;
    out->thrust = sp->throttle;
    out->valid = 1u;
}

static int all_finite_outputs(const ak_outputs_t *o)
{
    for (int i = 0; i < AK_MAX_MOTORS; i++) {
        if (!isfinite(o->motor[i])) {
            return 0;
        }
    }
    for (int i = 0; i < AK_MAX_SERVOS; i++) {
        if (!isfinite(o->servo[i])) {
            return 0;
        }
    }
    return 1;
}

static void test_arm_and_flight_safety(void)
{
    static ak_flight_t f;
    ak_arm_state_t st;
    ak_rc_command_t cmd;
    uint32_t t_us = 0u;

    /* Null pointer safety. */
    ak_flight_step(0, 0, 0, 0u, 0u);
    ak_flight_arm_state(0, 0, &st);
    expect("null flight arm state reports hardware blockers",
           st.flags == (AK_ARM_FLAG(AK_ARM_OUTPUTS) |
                        AK_ARM_FLAG(AK_ARM_NO_IMU) |
                        AK_ARM_FLAG(AK_ARM_NO_LINK)));
    expect("link_update rejects null flight and null rc",
           ak_flight_link_update(0, 0, 0u, &cmd) == 0 &&
               (flight_with_outputs(&f, &ak_mixer_quad_x),
                ak_flight_link_update(&f, 0, 0u, &cmd) == 0));

    /* NULL imu and NULL rc inside ak_flight_step must not crash. */
    flight_with_outputs(&f, &ak_mixer_quad_x);
    ak_flight_step(&f, 0, 0, 1000u, 1u);
    expect("step with null imu and null rc stays disarmed and counts unusable",
           ak_flight_state(&f) == AK_FLIGHT_DISARMED &&
               f.timing.unusable == 1u && !f.imu_valid && !f.link_live);

    /* Arming gates reject non-finite throttle, throttle_low, attitude, and bad airframe. */
    flight_with_outputs(&f, &ak_mixer_quad_x);
    converge_and_arm(&f, &t_us);
    expect("quad arms before safety checks", ak_flight_state(&f) == AK_FLIGHT_ARMED);

    /* Non-finite guidance or yaw_rate_ff must produce finite safe outputs. */
    ak_rc_command_t bad_guidance;
    memset(&bad_guidance, 0, sizeof bad_guidance);
    bad_guidance.roll = NAN;
    bad_guidance.pitch = INFINITY;
    bad_guidance.yaw = -INFINITY;
    bad_guidance.throttle = NAN;
    bad_guidance.angle_mode = 1;
    ak_flight_set_guidance(&f, &bad_guidance);
    ak_flight_set_managed(&f, 1);
    f.yaw_rate_ff = NAN;
    t_us += 1000u;
    {
        ak_imu_sample_t imu = level_imu(t_us);
        ak_rc_input_t rc = make_rc(t_us / 1000u, 0.0f, 0.0f, 0.0f, 0.2f, 1, 0, 1);
        ak_flight_step(&f, &imu, &rc, t_us, t_us / 1000u);
    }
    expect("non-finite guidance and yaw_rate_ff yield finite outputs",
           all_finite_outputs(ak_flight_outputs(&f)) &&
               isfinite(f.rate_setpoint[0]) &&
               isfinite(f.rate_setpoint[1]) &&
               isfinite(f.rate_setpoint[2]));
    ak_flight_set_managed(&f, 0);
    ak_flight_set_guidance(&f, 0);
    f.yaw_rate_ff = 0.0f;

    /* Manual mode with non-finite cfg.manual_rate yields finite outputs. */
    f.rc_cfg.manual_channel = 7u;
    f.cfg.manual_rate = NAN;
    t_us += 1000u;
    {
        ak_imu_sample_t imu = level_imu(t_us);
        ak_rc_input_t rc = make_rc(t_us / 1000u, 0.5f, 0.5f, 0.5f, 0.3f, 1, 1, 1);
        ak_flight_step(&f, &imu, &rc, t_us, t_us / 1000u);
    }
    expect("manual mode sanitizes non-finite manual_rate",
           all_finite_outputs(ak_flight_outputs(&f)) && f.torque[0] == 0.0f);
    f.cfg.manual_rate = 1.0f;
    f.rc_cfg.manual_channel = 0u;

    /* Disarm and test non-finite arming checks. */
    flight_with_outputs(&f, &ak_mixer_quad_x);
    f.link_live = 1;
    f.est.converged = 1;
    f.est.roll = 0.0f;
    f.est.pitch = 0.0f;
    memset(&cmd, 0, sizeof cmd);
    cmd.arm_request = 1;
    cmd.throttle = 0.0f;
    expect("baseline converged level quad passes arm check",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_OK);

    cmd.throttle = NAN;
    expect("NaN throttle blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_THROTTLE);
    cmd.throttle = -0.1f;
    expect("negative throttle blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_THROTTLE);
    cmd.throttle = 0.0f;
    f.cfg.throttle_low = NAN;
    expect("NaN throttle_low blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_THROTTLE);
    f.cfg.throttle_low = 0.05f;

    f.est.roll = NAN;
    expect("NaN roll blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_LEVEL);
    f.est.roll = 0.0f;
    f.est.pitch = INFINITY;
    expect("Inf pitch blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_LEVEL);
    f.est.pitch = 0.0f;
    f.cfg.arm_max_tilt_deg = NAN;
    expect("NaN arm_max_tilt_deg blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_NOT_LEVEL);
    f.cfg.arm_max_tilt_deg = 25.0f;

    f.airframe = 99u;
    expect("invalid airframe index blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_OUTPUTS);
    f.airframe = 0u;
    f.mixer = 0;
    expect("null mixer blocks arming",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_OUTPUTS);
    ak_flight_apply_airframe(&f);
    f.state = AK_FLIGHT_DESCEND;
    expect("wing descend state reports AK_ARM_FAILSAFE",
           ak_flight_arm_check(&f, &cmd, 0) == AK_ARM_FAILSAFE);

    /* descend_recovers rejects null and non-finite sticks. */
    f.link_was_live = 1;
    f.link_live_since_ms = 0u;
    f.cfg.fs_recover_ms = 700u;
    cmd.roll = INFINITY;
    expect("descend_recovers rejects null and Inf stick",
           ak_flight_descend_recovers(0, &cmd, 1000u) == 0 &&
               ak_flight_descend_recovers(&f, 0, 1000u) == 0 &&
               ak_flight_descend_recovers(&f, &cmd, 1000u) == 0);
    cmd.roll = NAN;
    expect("descend_recovers rejects NaN stick",
           ak_flight_descend_recovers(&f, &cmd, 1000u) == 0);

    /* Sustained non-finite IMU samples (with valid=1) must not poison gyro
     * filters and must latch failsafe after AK_IMU_LOSS_MS. */
    flight_with_outputs(&f, &ak_mixer_quad_x);
    t_us = 0u;
    converge_and_arm(&f, &t_us);
    expect("quad re-armed for non-finite IMU test",
           ak_flight_state(&f) == AK_FLIGHT_ARMED);
    for (int i = 0; i < (int)AK_IMU_LOSS_MS + 5; i++) {
        t_us += 1000u;
        ak_imu_sample_t imu = level_imu(t_us);
        imu.gyro[0] = NAN;
        ak_rc_input_t rc = make_rc(t_us / 1000u, 0.0f, 0.0f, 0.0f, 0.4f, 1, 0, 1);
        ak_flight_step(&f, &imu, &rc, t_us, t_us / 1000u);
    }
    expect("sustained NaN IMU latches failsafe without poisoning gyro",
           ak_flight_state(&f) == AK_FLIGHT_FAILSAFE &&
               isfinite(f.gyro[0]) && f.timing.unusable > 0u);

    /* Supervised controller on single-motor wing must not trip on unactuated yaw. */
    ak_flight_init(&f, &ak_mixer_elevon_wing_single);
    f.airframe = 7u;
    ak_flight_apply_airframe(&f);
    ak_flight_set_board_outputs(&f, 1u, 2u);
    f.rc_cfg.ctrl_channel = 8u;
    f.cfg.sup_rate_err_dps = 20.0f;
    f.cfg.sup_rate_ms = 50u;
    ak_controller_t ok_ctrl = {
        .name = "ok-ctrl",
        .rate_hz = 1000u,
        .init = 0,
        .reset = 0,
        .step = ok_hover_ctrl_step,
        .state = 0,
    };
    ak_flight_set_controller(&f, &ok_ctrl);
    dummy_ctrl_step_calls = 0;
    t_us = 0u;
    converge_and_arm(&f, &t_us);
    f.yaw_rate_ff = 5.0f;
    for (int i = 0; i < 120; i++) {
        t_us += 1000u;
        ak_imu_sample_t imu = level_imu(t_us);
        ak_rc_input_t rc = make_rc(t_us / 1000u, 0.0f, 0.0f, 1.0f, 0.4f, 1, 0, 1);
        ak_flight_step(&f, &imu, &rc, t_us, t_us / 1000u);
    }
    expect("single-motor wing does not false-trip supervisor on yaw axis",
           f.state == AK_FLIGHT_ARMED && f.sup.state == AK_SUP_ACTIVE &&
               dummy_ctrl_step_calls > 0 && f.rate_setpoint[2] == 0.0f);

    /* Supervised controller with null step callback trips cleanly to PID. */
    ak_controller_t null_step_ctrl = ok_ctrl;
    null_step_ctrl.step = 0;
    ak_flight_set_controller(&f, &null_step_ctrl);
    t_us += 1000u;
    {
        ak_imu_sample_t imu = level_imu(t_us);
        ak_rc_input_t rc = make_rc(t_us / 1000u, 0.0f, 0.0f, 0.0f, 0.4f, 1, 0, 1);
        ak_flight_step(&f, &imu, &rc, t_us, t_us / 1000u);
    }
    expect("null active controller step trips cleanly to PID",
           f.sup.state == AK_SUP_TRIPPED && f.sup.reason == AK_SUP_INVALID);
}

static void test_supervisor_faults(void)
{
    ak_supervisor_t sup;
    ak_sup_config_t cfg = {
        .sat_level = 0.95f,
        .sat_ms = 500u,
        .rate_err = 2.0f,
        .rate_ms = 300u,
        .att_err = 0.5f,
        .deadline_us = 500u,
    };
    ak_ctrl_output_t out = { { 0.1f, 0.0f, 0.0f }, 0.3f, 1u };
    float sp[3] = { 0.0f, 0.0f, 0.0f };
    float rate[3] = { 0.0f, 0.0f, 0.0f };
    ak_sup_sample_t s = {
        .out = &out,
        .rate_sp = sp,
        .rate = rate,
        .att_err = 0.1f,
        .step_us = 100u,
        .kill = 0,
        .now_ms = 1000u,
    };

    ak_sup_reset(0);
    ak_sup_reset(&sup);
    expect("supervisor rejects null arguments",
           ak_sup_check(0, &cfg, &s) == AK_SUP_INVALID &&
               ak_sup_check(&sup, 0, &s) == AK_SUP_INVALID &&
               ak_sup_check(&sup, &cfg, 0) == AK_SUP_INVALID);

    sp[0] = NAN;
    expect("supervisor catches NaN rate setpoint",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NAN);
    sp[0] = 0.0f;

    rate[1] = INFINITY;
    expect("supervisor catches Inf measured rate",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NAN);
    rate[1] = 0.0f;

    s.att_err = NAN;
    expect("supervisor catches NaN attitude error",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NAN);
    s.att_err = -1.0f;
    expect("supervisor accepts rate-mode sentinel att_err = -1",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE);

    s.att_err = 0.1f;
    cfg.att_err = NAN;
    expect("supervisor trips on NaN attitude threshold",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_ATT_ERROR);
    cfg.att_err = 0.5f;

    cfg.sat_level = NAN;
    s.now_ms = 1000u;
    expect("supervisor arms saturation run on NaN sat_level",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_NONE);
    s.now_ms = 1501u;
    expect("supervisor trips on sustained NaN sat_level",
           ak_sup_check(&sup, &cfg, &s) == AK_SUP_SATURATED);
}

static void test_launch_safety(void)
{
    ak_launch_t launch;
    ak_rc_command_t pilot;
    ak_rc_command_t out;

    ak_launch_init(0);
    ak_launch_start(0, 0u);
    ak_launch_stop(0, AK_LAUNCH_REASON_OFF);
    expect("launch null guards hold",
           ak_launch_active(0) == 0 &&
               ak_launch_step(0, &pilot, 0.5f, 0u, &out) == 0 &&
               ak_launch_check_attitude(0, 0.0f, 0.0f, 75.0f, -30.0f) == 0);

    memset(&pilot, 0, sizeof pilot);
    pilot.arm_request = 1;

    /* Non-finite pilot stick aborts and hands back. */
    ak_launch_init(&launch);
    ak_launch_start(&launch, 0u);
    pilot.roll = NAN;
    expect("NaN pilot stick aborts launch",
           ak_launch_step(&launch, &pilot, ak_deg2rad(35.0f), 10u, &out) == 0 &&
               launch.ended_because == AK_LAUNCH_REASON_STICK);
    pilot.roll = 0.0f;

    /* Non-finite throttle/climb/max_tilt_rad aborts safely without NaN output. */
    ak_launch_init(&launch);
    ak_launch_start(&launch, 0u);
    launch.cfg.throttle = NAN;
    expect("NaN launch throttle aborts safely",
           ak_launch_step(&launch, &pilot, ak_deg2rad(35.0f), 10u, &out) == 0 &&
               launch.ended_because == AK_LAUNCH_REASON_OFF);

    ak_launch_init(&launch);
    ak_launch_start(&launch, 0u);
    expect("NaN max_tilt_rad aborts safely",
           ak_launch_step(&launch, &pilot, NAN, 10u, &out) == 0 &&
               launch.ended_because == AK_LAUNCH_REASON_OFF);

    /* Attitude checks: nominal climb stays active, bank/dive/NaN abort. */
    ak_launch_init(&launch);
    ak_launch_start(&launch, 0u);
    expect("nominal climb attitude keeps launch active",
           ak_launch_check_attitude(&launch, ak_deg2rad(10.0f),
                                    ak_deg2rad(18.0f), 75.0f, -30.0f) == 0 &&
               ak_launch_active(&launch));
    expect("inverted bank aborts launch with attitude reason",
           ak_launch_check_attitude(&launch, ak_deg2rad(95.0f),
                                    ak_deg2rad(5.0f), 75.0f, -30.0f) == 1 &&
               !ak_launch_active(&launch) &&
               launch.ended_because == AK_LAUNCH_REASON_ATTITUDE &&
               strcmp(ak_launch_reason_name(AK_LAUNCH_REASON_ATTITUDE),
                      "attitude") == 0);

    ak_launch_start(&launch, 0u);
    expect("steep nose-dive/stall aborts launch",
           ak_launch_check_attitude(&launch, 0.0f, ak_deg2rad(-35.0f), 75.0f,
                                    -30.0f) == 1 &&
               launch.ended_because == AK_LAUNCH_REASON_ATTITUDE);

    ak_launch_start(&launch, 0u);
    expect("non-finite attitude aborts launch",
           ak_launch_check_attitude(&launch, NAN, 0.0f, 75.0f, -30.0f) == 1 &&
               launch.ended_because == AK_LAUNCH_REASON_ATTITUDE);
}

static void test_receiver_and_selftest_guards(void)
{
    ak_rc_receiver_t rx;
    ak_rc_command_t cmd;

    ak_rc_receiver_init(0);
    ak_rc_receiver_set_protocol(0, AK_RC_PROTOCOL_SBUS);
    ak_rc_receiver_report(0, 0, 0);
    expect("rc_receiver and rc_decode null guards hold",
           ak_rc_receiver_protocol(0) == AK_RC_PROTOCOL_CRSF &&
               ak_rc_receiver_feed(0, 0x0Fu, 0u) == 0 &&
               ak_rc_decode(0, 0, &cmd) == 0 &&
               ak_rc_decode(0, 0, 0) == 0);

    ak_rc_receiver_init(&rx);
    ak_rc_receiver_set_protocol(&rx, AK_RC_PROTOCOL_SBUS);
    ak_rc_receiver_set_protocol(&rx, 99u);
    expect("invalid protocol value is ignored without corrupting state",
           ak_rc_receiver_protocol(&rx) == AK_RC_PROTOCOL_SBUS);

    expect("ak_flight_selftest rejects null sink cleanly",
           ak_flight_selftest(0) < 0);
}

void test_flight_safety(void)
{
    test_arm_and_flight_safety();
    test_supervisor_faults();
    test_launch_safety();
    test_receiver_and_selftest_guards();
}
