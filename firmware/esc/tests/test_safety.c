/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Arming, signal loss and each protection. */
#include "check.h"
#include "motors.h"

static void build(rig_t *r)
{
    ak_esc_config_t cfg;

    setup_config(&setups[0], &cfg);
    rig_init(r, &setups[0].motor, &cfg);
}

static void running(rig_t *r)
{
    build(r);
    rig_arm(r);
    rig_throttle(r, 30u);
    rig_run_ms(r, 1500u);
    CHECK(r->esc.state == AK_ESC_RUN, "setup did not reach RUN");
}

static void expect_fault(rig_t *r, ak_esc_fault_t fault)
{
    CHECK(r->esc.state == AK_ESC_FAULT && r->esc.fault == fault &&
              rig_bridge_off(r),
          "state %d fault %d, wanted fault %d", r->esc.state, r->esc.fault,
          fault);
}

/* Once the cause is gone, throttle held up must not restart the motor; zero
 * throttle for the arming time must allow it. */
static void expect_rearm(rig_t *r)
{
    rig_throttle(r, 30u);
    rig_run_ms(r, 1000u);
    CHECK(r->esc.state == AK_ESC_FAULT && rig_bridge_off(r),
          "restarted without re-arming");
    rig_throttle(r, 0u);
    rig_run_ms(r, 400u);
    CHECK(r->esc.state == AK_ESC_IDLE && r->esc.fault == AK_ESC_FAULT_NONE,
          "did not re-arm: state %d", r->esc.state);
    rig_throttle(r, 30u);
    rig_run_ms(r, 1500u);
    CHECK(r->esc.state == AK_ESC_RUN, "did not restart: state %d",
          r->esc.state);
}

static void arming(void)
{
    rig_t r;

    build(&r);
    CHECK(rig_bridge_off(&r) && r.esc.state == AK_ESC_DISARMED,
          "not off after init");

    /* Powered up with the stick raised. */
    r.link_on = 1;
    rig_throttle(&r, 50u);
    rig_run_ms(&r, 2000u);
    CHECK(r.esc.state == AK_ESC_DISARMED && rig_bridge_off(&r) && r.starts == 0u,
          "ran without arming");

    /* Zero throttle, interrupted before the time is up, does not count. */
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 200u);
    rig_throttle(&r, 1u);
    rig_run_ms(&r, 2u);
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 200u);
    CHECK(r.esc.state == AK_ESC_DISARMED, "armed early");
    rig_run_ms(&r, 120u);
    CHECK(r.esc.state == AK_ESC_IDLE, "did not arm");

    /* A link that drops out part way through starts over. */
    build(&r);
    r.link_on = 1;
    rig_run_ms(&r, 100u);
    r.link_on = 0;
    rig_run_ms(&r, 500u);
    r.link_on = 1;
    rig_run_ms(&r, 100u);
    CHECK(r.esc.state == AK_ESC_DISARMED, "a gap counted towards arming");
    rig_run_ms(&r, 250u);
    CHECK(r.esc.state == AK_ESC_IDLE, "did not arm after the gap");

    /* No measurements, no arming. */
    build(&r);
    r.sense_on = 0;
    r.link_on = 1;
    rig_run_ms(&r, 1000u);
    CHECK(r.esc.state == AK_ESC_DISARMED, "armed blind");

    /* Low battery, no arming. */
    build(&r);
    r.supply_v = 11.0;
    r.link_on = 1;
    rig_run_ms(&r, 1000u);
    CHECK(r.esc.state == AK_ESC_DISARMED, "armed on a flat pack");

    /* Frames with the wrong checksum sense arm nothing. */
    build(&r);
    r.link_on = 1;
    for (unsigned n = 0u; n < 1000u; n++) {
        uint32_t edges[AK_ESC_DSHOT_EDGES];

        /* 0x000F is zero throttle only with the inverted checksum. */
        rig_frame_edges(0x000Fu, 600u, r.now * 40u, edges);
        ak_esc_on_edges(&r.esc, r.now, edges, RIG_CAPTURE_HZ);
        r.link_on = 0;
        rig_run_ms(&r, 1u);
    }
    CHECK(r.esc.state == AK_ESC_DISARMED && r.esc.bad_frames == 1000u,
          "armed on bad frames: state %d bad %u", r.esc.state,
          (unsigned)r.esc.bad_frames);
}

static void signal_loss(void)
{
    rig_t r;

    running(&r);
    r.link_on = 0;
    rig_run_ms(&r, r.esc.cfg.signal_timeout_ms - 2u);
    CHECK(r.esc.state == AK_ESC_RUN, "tripped early");
    rig_run_ms(&r, 4u);
    CHECK(r.esc.state == AK_ESC_DISARMED &&
              r.esc.fault == AK_ESC_FAULT_SIGNAL_LOST && rig_bridge_off(&r),
          "signal loss: state %d fault %d", r.esc.state, r.esc.fault);

    /* The link returns with the throttle still up. */
    r.link_on = 1;
    rig_run_ms(&r, 1000u);
    CHECK(r.esc.state == AK_ESC_DISARMED && rig_bridge_off(&r),
          "resumed by itself");
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 400u);
    CHECK(r.esc.state == AK_ESC_IDLE, "re-arm");

    /* Lost during alignment too. */
    rig_throttle(&r, 30u);
    rig_run_ms(&r, 20u);
    CHECK(r.esc.state == AK_ESC_ALIGN, "not aligning");
    r.link_on = 0;
    rig_run_ms(&r, 120u);
    CHECK(r.esc.state == AK_ESC_DISARMED && rig_bridge_off(&r),
          "signal loss while aligning");
}

/* One frame with the given throttle, good or with a wrong checksum. */
static void one_frame(rig_t *r, uint16_t throttle, int good)
{
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint16_t word = (uint16_t)(throttle << 5);

    word |= (uint16_t)(((word >> 4) ^ (word >> 8) ^ (word >> 12)) & 0x0Fu);
    if (!good) {
        word ^= 1u;
    }
    rig_frame_edges(word, 600u, r->now * 40u, edges);
    ak_esc_on_edges(&r->esc, r->now, edges, RIG_CAPTURE_HZ);
}

/* A link that mostly fails its checksum is not trusted. */
static void bad_link(void)
{
    rig_t r;
    uint16_t held;

    /* After a rejected frame, a higher throttle needs three good ones; a
     * lower one is taken at once. */
    running(&r);
    r.link_on = 0;
    held = r.esc.throttle;
    one_frame(&r, 1500u, 0);
    one_frame(&r, 1500u, 1);
    one_frame(&r, 1500u, 1);
    CHECK(r.esc.throttle == held, "raised after %u good frames",
          r.esc.good_frames);
    one_frame(&r, 1500u, 1);
    CHECK(r.esc.throttle == 1500u, "not raised: %u", r.esc.throttle);
    one_frame(&r, 1500u, 0);
    one_frame(&r, 100u, 1);
    CHECK(r.esc.throttle == 100u, "not lowered: %u", r.esc.throttle);

    /* Two bad frames in three: tolerated. */
    running(&r);
    r.link_on = 0;
    for (unsigned i = 0u; i < 600u; i++) {
        one_frame(&r, 600u, i % 3u == 2u);
        rig_run_ms(&r, 1u);
    }
    CHECK(r.esc.state == AK_ESC_RUN && !r.esc.link_bad, "state %d score %u",
          r.esc.state, r.esc.link_errors);

    /* Seven in eight: the link is lost, although good frames keep coming, and
     * their throttle is not applied. */
    running(&r);
    r.link_on = 0;
    held = r.esc.throttle;
    for (unsigned i = 0u; i < 200u; i++) {
        one_frame(&r, i < 50u ? held : 2047u, i % 8u == 7u);
        rig_run_ms(&r, 1u);
    }
    CHECK(r.esc.state == AK_ESC_DISARMED &&
              r.esc.fault == AK_ESC_FAULT_SIGNAL_LOST && rig_bridge_off(&r),
          "state %d fault %d", r.esc.state, r.esc.fault);
    CHECK(r.esc.throttle == 0u, "throttle %u", r.esc.throttle);

    /* A clean link recovers and arms as usual. */
    rig_throttle(&r, 0u);
    r.link_on = 1;
    rig_run_ms(&r, 400u);
    CHECK(r.esc.state == AK_ESC_IDLE, "did not re-arm: state %d", r.esc.state);
}

static void protections(void)
{
    rig_t r;

    /* A short sag passes, a lasting one trips. */
    running(&r);
    r.supply_v = 11.5;
    rig_run_ms(&r, r.esc.cfg.undervoltage_ms - 10u);
    r.supply_v = 14.8;
    rig_run_ms(&r, 100u);
    CHECK(r.esc.state == AK_ESC_RUN, "tripped on a short sag");
    r.supply_v = 11.5;
    rig_run_ms(&r, r.esc.cfg.undervoltage_ms + 2u);
    expect_fault(&r, AK_ESC_FAULT_UNDERVOLTAGE);
    r.supply_v = 14.8;
    expect_rearm(&r);

    /* One spike passes, two samples over the limit trip at once. */
    running(&r);
    r.force_ma = 90000;
    rig_run_ms(&r, 0u);
    ak_esc_sense_t spike = {14800u, 90000u, 25};
    ak_esc_on_sense(&r.esc, r.now, &spike);
    CHECK(r.esc.state == AK_ESC_RUN, "tripped on one sample");
    ak_esc_on_sense(&r.esc, r.now, &spike);
    expect_fault(&r, AK_ESC_FAULT_OVERCURRENT);
    r.force_ma = RIG_TRUE_MA;
    expect_rearm(&r);

    /* Between the limit and the trip the duty is pulled back. */
    running(&r);
    rig_throttle(&r, 100u);
    rig_run_ms(&r, 500u);
    r.force_ma = 50000;
    rig_run_ms(&r, 30u);
    CHECK(r.esc.duty_ceiling < AK_ESC_DUTY_ONE / 2u, "ceiling %u",
          r.esc.duty_ceiling);
    CHECK(r.bridge.duty <= r.esc.duty_ceiling, "duty above ceiling");

    running(&r);
    r.temp_c = 111;
    rig_run_ms(&r, 3u);
    expect_fault(&r, AK_ESC_FAULT_OVERTEMPERATURE);
    r.temp_c = 95; /* under the trip, above the clear level */
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 800u);
    expect_fault(&r, AK_ESC_FAULT_OVERTEMPERATURE);
    r.temp_c = 80;
    expect_rearm(&r);

    running(&r);
    r.sense_on = 0;
    rig_run_ms(&r, r.esc.cfg.sense_timeout_ms + 3u);
    expect_fault(&r, AK_ESC_FAULT_SENSE_LOST);
    r.sense_on = 1;
    expect_rearm(&r);

    running(&r);
    ak_esc_on_hw_fault(&r.esc);
    expect_fault(&r, AK_ESC_FAULT_HARDWARE);
    expect_rearm(&r);
    CHECK(r.bridge_bad == 0u, "bridge contract");
}

static void zero_throttle_and_config(void)
{
    rig_t r;

    running(&r);
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 2u);
    CHECK(r.esc.state == AK_ESC_IDLE && rig_bridge_off(&r), "stop");
    /* Restarting while the rotor still spins stays within limits. */
    rig_throttle(&r, 30u);
    rig_run_ms(&r, 2500u);
    CHECK(r.esc.state == AK_ESC_RUN, "restart while coasting: state %d fault %d",
          r.esc.state, r.esc.fault);

    ak_esc_config_t cfg;
    rig_t bad;

    ak_esc_default_config(&cfg);
    cfg.advance_deg = 40;
    rig_init(&bad, &setups[0].motor, &cfg);
    rig_arm(&bad);
    rig_throttle(&bad, 50u);
    rig_run_ms(&bad, 500u);
    expect_fault(&bad, AK_ESC_FAULT_CONFIG);
    ak_esc_on_hw_fault(&bad.esc);
    expect_fault(&bad, AK_ESC_FAULT_CONFIG);

    ak_esc_t esc;
    CHECK(ak_esc_init(&esc, &cfg, 0) == -1 && esc.state == AK_ESC_FAULT,
          "null HAL");
}

int main(void)
{
    arming();
    signal_loss();
    bad_link();
    protections();
    zero_throttle_and_config();
    return check_result("test_safety");
}
