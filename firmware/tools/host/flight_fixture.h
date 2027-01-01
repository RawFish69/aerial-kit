/* A flight core armed with known outputs and ideal sensors, shared by the host
 * tests of the switches and the link. */
#ifndef AK_TEST_FLIGHT_FIXTURE_H
#define AK_TEST_FLIGHT_FIXTURE_H

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ak_flight.h"
#include "ak_math.h"
#include "ak_mixer.h"

static int failures;

static void expect(const char *what, int ok)
{
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

static ak_imu_sample_t imu_at(float roll, float pitch, uint32_t time_us)
{
    ak_imu_sample_t imu;
    imu.gyro[0] = 0.0f;
    imu.gyro[1] = 0.0f;
    imu.gyro[2] = 0.0f;
    imu.accel[0] = -sinf(pitch);
    imu.accel[1] = sinf(roll);
    imu.accel[2] = cosf(roll) * cosf(pitch);
    imu.time_us = time_us;
    imu.valid = 1;
    return imu;
}

static ak_rc_input_t rc_at(float roll, float throttle, int arm, int angle_mode,
                           uint32_t time_us)
{
    ak_rc_config_t cfg;
    ak_rc_default_config(&cfg);

    ak_rc_input_t rc;
    for (int i = 0; i < AK_RC_CHANNELS; i++) {
        rc.channel[i] = (uint16_t)cfg.mid;
    }
    rc.channel[AK_RC_ROLL] = roll >= 0.0f
        ? (uint16_t)((float)cfg.mid + roll * (float)(cfg.max - cfg.mid))
        : (uint16_t)((float)cfg.mid + roll * (float)(cfg.mid - cfg.min));
    rc.channel[AK_RC_THROTTLE] =
        (uint16_t)((float)cfg.min + throttle * (float)(cfg.max - cfg.min));
    rc.channel[AK_RC_ARM] = (uint16_t)(arm ? cfg.max : cfg.min);
    rc.channel[AK_RC_MODE] = (uint16_t)(angle_mode ? cfg.max : cfg.min);
    rc.last_update_ms = time_us / 1000u;
    rc.valid = 1;
    return rc;
}

static inline ak_flight_t *flight_with_outputs(ak_flight_t *flight,
                                               const ak_mixer_t *mixer)
{
    ak_flight_init(flight, mixer);
    ak_flight_set_board_outputs(flight, 4u, 2u);
    /* And an IMU, for the same reason: the arm check refuses a core whose last
     * step had no usable sample (AK_ARM_NO_IMU), and a test that asks the
     * check a question before flying a step is not asking about the IMU. A
     * test that flies sets this itself with every step it takes. */
    flight->imu_valid = 1;
    /* And the arm switch seen off since power-up, for the same reason: arming
     * wants the switch to go off and on (AK_ARM_SWITCH_HELD), and a test that
     * arms is not, unless it says so, a test of that edge. The tests that are
     * clear this and drive the switch themselves. */
    flight->arm_released = 1;
    return flight;
}

#endif
