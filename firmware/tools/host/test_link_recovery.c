/* A wing circling down from a lost link, and when the pilot gets it back. */
#include "flight_fixture.h"

/*
 * The wing's link-loss descent, and taking it back. A single-motor wing
 * (airframe 7, the Feather's) armed and flying; then the receiver goes quiet
 * the way ak_sbus_feed() leaves it - `valid` still 1, `last_update_ms` frozen -
 * for `outage_ms`; then the link is good again with the roll stick at
 * `stick` from `stick_from_ms` after it returned, for `after_ms`.
 * Returns the state at the end, and when the hand-back happened (ms after the
 * link returned, or -1).
 */
typedef struct {
    ak_flight_state_t state;
    int recovered_at;
    float torque_after;
} fs_run_t;

static fs_run_t fly_descent(uint32_t recover_ms, float threshold,
                            uint32_t outage_ms, float stick, int stick_from_ms,
                            int after_ms, int flicker)
{
    ak_flight_t flight;
    flight_with_outputs(&flight, &ak_mixer_elevon_wing_single);
    flight.airframe = 7u;
    flight.cfg.fs_recover_ms = recover_ms;
    flight.cfg.fs_stick_threshold = threshold;
    ak_flight_apply_config(&flight);

    fs_run_t run = { AK_FLIGHT_DISARMED, -1, 0.0f };
    uint32_t t = 0;
    for (int i = 0; i < 1500; i++) {
        t += 1000u;
        ak_rc_input_t rc = rc_at(0.0f, i < 900 ? 0.0f : 0.6f, 1, 0, t);
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
    }
    ak_rc_input_t frozen = rc_at(0.0f, 0.6f, 1, 0, t);
    for (uint32_t i = 0; i < outage_ms; i++) {
        t += 1000u;
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &frozen, t, t / 1000u);
    }
    for (int i = 0; i < after_ms; i++) {
        t += 1000u;
        float roll = i >= stick_from_ms ? stick : 0.0f;
        ak_rc_input_t rc = rc_at(roll, 0.6f, 1, 0, t);
        if (flicker && i >= 400 && i < 700) {
            rc = frozen;          /* a second dropout, 300 ms, mid-recovery */
        } else if (flicker) {
            frozen = rc;
        }
        ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
        ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        if (run.recovered_at < 0 && ak_flight_state(&flight) == AK_FLIGHT_ARMED &&
            i > 0) {
            run.recovered_at = i;
        }
    }
    run.state = ak_flight_state(&flight);
    run.torque_after = flight.torque[0];
    return run;
}

static void test_descent_takeback(void)
{
    fs_run_t centred = fly_descent(700u, 0.10f, 300u, 0.0f, 0, 3000, 0);
    fs_run_t moved = fly_descent(700u, 0.10f, 300u, 0.3f, 0, 2000, 0);
    fs_run_t late = fly_descent(700u, 0.10f, 300u, 0.3f, 1200, 2000, 0);
    fs_run_t latched = fly_descent(0u, 0.10f, 300u, 0.3f, 0, 3000, 0);
    fs_run_t no_stick_rule = fly_descent(700u, 0.0f, 300u, 0.0f, 0, 2000, 0);
    fs_run_t small = fly_descent(700u, 0.10f, 300u, 0.05f, 0, 2000, 0);
    fs_run_t flicker = fly_descent(700u, 0.10f, 300u, 0.3f, 0, 2000, 1);
    fs_run_t ride = fly_descent(700u, 0.10f, 200u, 0.0f, 0, 500, 0);
    printf("        descent take-back, ms after the link returned: centred "
           "%d, stick 0.3 %d, stick from 1200 ms %d, fs_recover_ms 0 %d, "
           "threshold 0 %d, stick 0.05 %d, a second dropout %d\n",
           centred.recovered_at, moved.recovered_at, late.recovered_at,
           latched.recovered_at, no_stick_rule.recovered_at,
           small.recovered_at, flicker.recovered_at);

    expect("a 200 ms dropout is still ridden through, never a descent",
           ride.state == AK_FLIGHT_ARMED && ride.recovered_at == 1);
    expect("centred sticks never take a descent back, however long",
           centred.state == AK_FLIGHT_DESCEND && centred.recovered_at < 0);
    expect("moved sticks take it back once the link has been good 700 ms",
           moved.state == AK_FLIGHT_ARMED && moved.recovered_at == 700);
    expect("and the stick moved later takes it back when it moves",
           late.state == AK_FLIGHT_ARMED && late.recovered_at == 1200);
    expect("after the hand-back the pilot's stick is flying it",
           moved.torque_after > 0.05f);
    expect("fs_recover_ms 0 is the old latch: no hand-back at all",
           latched.state == AK_FLIGHT_DESCEND && latched.recovered_at < 0);
    expect("fs_stick_threshold 0 hands back on the link alone",
           no_stick_rule.state == AK_FLIGHT_ARMED &&
               no_stick_rule.recovered_at == 700);
    expect("a stick inside the threshold does not",
           small.state == AK_FLIGHT_DESCEND);
    expect("a second dropout restarts the count: 700 ms after it, not before",
           flicker.recovered_at == 700 + 700 && flicker.state == AK_FLIGHT_ARMED);

    {
        /* The arm switch still ends a descent the old way. */
        ak_flight_t flight;
        flight_with_outputs(&flight, &ak_mixer_elevon_wing_single);
        flight.airframe = 7u;
        ak_flight_apply_config(&flight);
        uint32_t t = 0;
        for (int i = 0; i < 1500; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(0.0f, i < 900 ? 0.0f : 0.6f, 1, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        ak_rc_input_t frozen = rc_at(0.0f, 0.6f, 1, 0, t);
        for (int i = 0; i < 300; i++) {
            t += 1000u;
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &frozen, t, t / 1000u);
        }
        int was_descending = ak_flight_state(&flight) == AK_FLIGHT_DESCEND;
        for (int i = 0; i < 50; i++) {
            t += 1000u;
            ak_rc_input_t rc = rc_at(0.0f, 0.0f, 0, 0, t);
            ak_imu_sample_t imu = imu_at(0.0f, 0.0f, t);
            ak_flight_step(&flight, &imu, &rc, t, t / 1000u);
        }
        expect("and the arm switch off with the throttle down still disarms it",
               was_descending && ak_flight_state(&flight) == AK_FLIGHT_DISARMED);
    }
}

int main(void)
{
    test_descent_takeback();
    printf("link recovery: %s\n", failures ? "FAILED" : "all ok");
    return failures != 0;
}
