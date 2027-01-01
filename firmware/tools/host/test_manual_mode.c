/* The manual switch: sticks straight to the mixer, whatever the gyro says. */
#include "flight_fixture.h"

/*
 * Manual: a wing armed in rate mode, the manual switch on CH7, a gyro reading
 * whatever `gyro_roll` says. Returns the outputs after `steps` armed steps with
 * the roll stick at `stick` and the switch at `manual`.
 */
static ak_rc_input_t rc_manual(float roll, float throttle, int manual,
                               uint32_t t)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);
    ak_rc_input_t rc = rc_at(roll, throttle, 1, 0, t);
    rc.channel[6] = (uint16_t)(manual ? cfg.max : cfg.min);
    return rc;
}

static void test_manual_mode(void)
{
    {
        ak_rc_config_t cfg;
        ak_rc_default_config(&cfg);
        ak_rc_command_t cmd;
        ak_rc_input_t rc = rc_manual(0.0f, 0.0f, 1, 1000u);
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("manual: no switch by default, whatever CH7 says", cmd.manual == 0);
        cfg.manual_channel = 7u;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        int on = cmd.manual;
        rc = rc_manual(0.0f, 0.0f, 0, 1000u);
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("on CH7 it reads the switch, high on and low off",
               on == 1 && cmd.manual == 0);
        rc = rc_manual(0.0f, 0.0f, 1, 1000u);
        cfg.manual_channel = cfg.arm_channel;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        int on_arm = cmd.manual;
        cfg.manual_channel = cfg.mode_channel;
        rc.channel[cfg.mode_channel - 1u] = (uint16_t)cfg.max;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("and refuses a channel the arm or mode switch is on",
               on_arm == 0 && cmd.manual == 0);
        cfg.manual_channel = 3u;
        (void)ak_rc_decode(&rc, &cfg, &cmd);
        expect("or a stick channel", cmd.manual == 0);
    }

    /* The wing, flown: stabilised first with the gyro reading a roll the
     * stick did not ask for, then manual with the gyro spinning hard. */
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing);
    flight.airframe = 1u;
    flight.rc_cfg.manual_channel = 7u;
    ak_flight_apply_config(&flight);
    uint32_t t = 0;
    for (int i = 0; i < 1000; i++) {
        t += 1000u;
        ak_rc_input_t rc = rc_manual(0.0f, i < 900 ? 0.0f : 0.5f, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        imu.gyro[0] = i < 900 ? 0.0f : -0.5f; /* winds the roll integral */
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    const float wound = flight.rate[0].integral;
    float servo_still[2] = { 0.0f, 0.0f }, servo_spin[2] = { 0.0f, 0.0f };
    float torque = 0.0f, setpoint = 1.0f, integral_in = 1.0f;
    ak_flight_state_t st = AK_FLIGHT_DISARMED;
    for (int k = 0; k < 2; k++) {
        ak_flight_t f = flight;
        for (int i = 0; i < 20; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_manual(0.5f, 0.5f, 1, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            imu.gyro[0] = k == 0 ? 0.0f : 3.0f;
            imu.gyro[1] = k == 0 ? 0.0f : -2.0f;
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        float *dst = k == 0 ? servo_still : servo_spin;
        dst[0] = f.out.servo[0];
        dst[1] = f.out.servo[1];
        if (k == 0) {
            torque = f.torque[0];
            setpoint = f.rate_setpoint[0];
            integral_in = f.rate[0].integral;
            st = ak_flight_state(&f);
        }
        t -= 20000u;
    }
    printf("        manual, roll stick 0.5: servos %.3f %.3f with a still "
           "gyro, %.3f %.3f with it spinning; torque %.3f; roll integral "
           "%.4f before, %.4f in manual\n", (double)servo_still[0],
           (double)servo_still[1], (double)servo_spin[0], (double)servo_spin[1],
           (double)torque, (double)wound, (double)integral_in);
    expect("in manual the roll torque is the stick times manual_rate",
           st == AK_FLIGHT_ARMED && ak_absf(torque - 0.5f) < 0.02f);
    expect("and the gyro cannot reach the surfaces: the same servos spinning",
           ak_absf(servo_still[0]) > 0.1f &&
               servo_still[0] == servo_spin[0] && servo_still[1] == servo_spin[1]);
    expect("the rate loop is held reset: no setpoint, the wound integral gone",
           ak_absf(wound) > 0.001f && setpoint == 0.0f && integral_in == 0.0f);

    {
        /* A dropped link in manual is still a failsafe: the wing circles down
         * on its own command, not on the last stick. */
        ak_flight_t f = flight;
        ak_rc_input_t rc = rc_manual(0.5f, 0.5f, 1, t);
        for (int i = 0; i < 20; i++) {
            t += 1000u;
            rc = rc_manual(0.5f, 0.5f, 1, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u);
        }
        for (int i = 0; i < 400; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&f, &imu, &rc, t, t / 1000u); /* frozen stamp */
        }
        expect("a lost link in manual still circles the wing down",
               ak_flight_state(&f) == AK_FLIGHT_DESCEND &&
                   ak_absf(f.torque[0] - 0.5f) > 0.05f);
    }
}

/* This firmware has one more switch than the one manual came from. */
static void test_manual_and_velocity(void)
{
    ak_rc_config_t cfg;
    ak_rc_command_t cmd;
    ak_rc_default_config(&cfg);
    cfg.manual_channel = 7u;
    cfg.velocity_channel = 8u;
    ak_rc_input_t rc = rc_manual(0.0f, 0.0f, 1, 1000u);
    rc.channel[7] = (uint16_t)cfg.max;
    (void)ak_rc_decode(&rc, &cfg, &cmd);
    expect("manual wins over velocity mode when both switches are on",
           cmd.manual == 1 && cmd.velocity_mode == 0);
    rc.channel[6] = (uint16_t)cfg.min;
    (void)ak_rc_decode(&rc, &cfg, &cmd);
    expect("and velocity mode is back when manual goes off",
           cmd.manual == 0 && cmd.velocity_mode == 1);
    cfg.manual_channel = 8u;
    (void)ak_rc_decode(&rc, &cfg, &cmd);
    expect("a channel the velocity switch is on is refused", cmd.manual == 0);
}

int main(void)
{
    test_manual_mode();
    test_manual_and_velocity();
    printf("manual mode: %s\n", failures ? "FAILED" : "all ok");
    return failures != 0;
}
