/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Bring-up safety & stress tests:
 *  - open-phase / phase-loss detection (phases A, B, C; start and running)
 *  - sudden load step and repeated locked-rotor desync recovery / forgiveness
 *  - supply voltage brownout, over-voltage (IDLE & RUN), stale/non-monotonic
 *    arming guards, and config min_erpm >= max_erpm rejection
 *  - DShot command storm and loss-of-signal failsafe timing (RUN/ALIGN/START)
 *  - mailbox burst overflow & ISR preemption ordering (prio 0 > prio 1 > prio 2)
 */
#include <math.h>
#include <string.h>

#include "ak_esc_mailbox.h"
#include "ak_output.h"
#include "check.h"
#include "motors.h"

static void build_motor(rig_t *r, unsigned idx)
{
    ak_esc_config_t cfg;

    setup_config(&setups[idx], &cfg);
    rig_init(r, &setups[idx].motor, &cfg);
}

static void start_running(rig_t *r, unsigned idx, unsigned percent)
{
    build_motor(r, idx);
    rig_arm(r);
    rig_throttle(r, percent);
    rig_run_ms(r, 1400u);
    CHECK(r->esc.state == AK_ESC_RUN && r->bridge_bad == 0u,
          "setup failed: motor %u at %u%% state %d fault %d", idx, percent,
          r->esc.state, r->esc.fault);
}

static void make_dshot_edges(uint16_t value, int tele, int bidir, int good,
                             uint32_t start_tick, uint32_t *edges)
{
    uint16_t word = ak_dshot_pack(value, tele);

    if (bidir) {
        word ^= 0x000Fu;
    }
    if (!good) {
        word ^= 0x0001u;
    }
    rig_frame_edges(word, 600u, start_tick, edges);
}

static void noop_bridge(void *ctx, const ak_esc_bridge_t *b)
{
    (void)ctx;
    (void)b;
}

static void noop_bemf(void *ctx, unsigned phase, int rising)
{
    (void)ctx;
    (void)phase;
    (void)rising;
}

static void noop_timer(void *ctx, uint32_t delay_us)
{
    (void)ctx;
    (void)delay_us;
}

/* --- 1. Phase-loss / open-phase detection -------------------------------- */

static void open_phase_detection(void)
{
    for (int phase = 1; phase <= 3; phase++) {
        rig_t r;

        /* Open phase present before start: retries spend and latch START. */
        build_motor(&r, 0u);
        r.open_phase = phase;
        rig_arm(&r);
        rig_throttle(&r, 40u);
        rig_run_ms(&r, 8000u);
        CHECK(r.esc.state == AK_ESC_FAULT &&
                  r.esc.fault == AK_ESC_FAULT_START && rig_bridge_off(&r) &&
                  r.starts == 1u + r.esc.cfg.max_restarts && r.bridge_bad == 0u,
              "start open phase %d: state=%d fault=%d starts=%u", phase,
              r.esc.state, r.esc.fault, r.starts);
        /* Reconnecting the wire with throttle held up must stay latched. */
        r.open_phase = 0;
        r.peak_duty = 0u;
        rig_run_ms(&r, 500u);
        CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r) &&
                  r.peak_duty == 0u,
              "start open phase %d did not stay latched", phase);

        /* Open phase while running at 50% throttle. */
        start_running(&r, 0u, 50u);
        r.peak_a = 0.0;
        r.open_phase = phase;
        rig_run_ms(&r, 8000u);
        CHECK(r.bridge_bad == 0u &&
                  r.peak_a <= 1.3 * setups[0].overcurrent_ma / 1000.0,
              "run open phase %d: bad=%u peak=%.1f A", phase, r.bridge_bad,
              r.peak_a);
        CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r) &&
                  (r.esc.fault == AK_ESC_FAULT_DESYNC ||
                   r.esc.fault == AK_ESC_FAULT_START ||
                   r.esc.fault == AK_ESC_FAULT_OVERCURRENT),
              "run open phase %d: state=%d fault=%d", phase, r.esc.state,
              r.esc.fault);
        /* Reconnecting while faulted stays latched until zero-throttle arm. */
        r.open_phase = 0;
        rig_run_ms(&r, 400u);
        CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r),
              "run open phase %d cleared without re-arm", phase);
        rig_throttle(&r, 0u);
        rig_run_ms(&r, 400u);
        CHECK(r.esc.state == AK_ESC_IDLE && r.esc.fault == AK_ESC_FAULT_NONE,
              "run open phase %d failed to re-arm", phase);
    }
}

/* --- 2. Load step & locked-rotor desync recovery ------------------------- */

static void load_step_and_desync_recovery(void)
{
    rig_t r;

    /* Sudden 3x load step while running at 50%, then release. */
    start_running(&r, 0u, 50u);
    const double base_load =
        r.m.friction_nm + r.m.prop_nm * r.w * r.w;
    r.peak_a = 0.0;
    r.extra_nm = 2.0 * base_load;
    rig_run_ms(&r, 500u);
    CHECK(r.bridge_bad == 0u && r.esc.state == AK_ESC_RUN &&
              r.peak_a <= 1.2 * setups[0].overcurrent_ma / 1000.0,
          "load step: state=%d fault=%d peak=%.1f A", r.esc.state, r.esc.fault,
          r.peak_a);
    r.extra_nm = 0.0;
    rig_run_ms(&r, 500u);
    CHECK(r.esc.state == AK_ESC_RUN && ak_esc_erpm(&r.esc) > 20000u,
          "load step release: state=%d erpm=%u", r.esc.state,
          ak_esc_erpm(&r.esc));

    /* Brief rotor jam recovers and clears retry counter after STABLE_MS. */
    r.locked = 1;
    rig_run_ms(&r, 30u);
    CHECK(r.esc.state == AK_ESC_RETRY_WAIT && rig_bridge_off(&r) &&
              r.esc.restarts == 1u,
          "first jam: state=%d restarts=%u", r.esc.state, r.esc.restarts);
    r.locked = 0;
    rig_run_ms(&r, 2500u);
    CHECK(r.esc.state == AK_ESC_RUN && r.esc.restarts == 0u,
          "retry counter not forgiven after STABLE_MS: state=%d restarts=%u",
          r.esc.state, r.esc.restarts);

    /* Consecutive jams inside STABLE_MS exhaust max_restarts and latch. */
    unsigned jams = 0u;
    for (unsigned k = 0u; k < r.esc.cfg.max_restarts + 2u &&
                         r.esc.state != AK_ESC_FAULT;
         k++) {
        if (r.esc.state == AK_ESC_RUN) {
            jams++;
            r.locked = 1;
            rig_run_ms(&r, 30u);
            r.locked = 0;
        }
        /* Wait long enough to restart and re-enter RUN, but < STABLE_MS. */
        for (unsigned ms = 0u; ms < 1800u && r.esc.state != AK_ESC_RUN &&
                               r.esc.state != AK_ESC_FAULT;
             ms += 10u) {
            rig_run_ms(&r, 10u);
        }
    }
    CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r) &&
              r.esc.fault == AK_ESC_FAULT_DESYNC &&
              jams == r.esc.cfg.max_restarts + 1u,
          "consecutive jams: state=%d fault=%d jams=%u", r.esc.state,
          r.esc.fault, jams);
}

/* --- 3. Brownout, over-voltage, stale sense & config edge cases ---------- */

static void supply_and_arming_edges(void)
{
    rig_t r;

    /* Brief brownout below undervoltage_mv recovers; lasting one latches. */
    start_running(&r, 0u, 40u);
    r.supply_v = (r.esc.cfg.undervoltage_mv - 1000u) / 1000.0;
    rig_run_ms(&r, r.esc.cfg.undervoltage_ms - 5u);
    CHECK(r.esc.state == AK_ESC_RUN, "brownout tripped early");
    r.supply_v = r.m.supply_v;
    rig_run_ms(&r, 100u);
    CHECK(r.esc.state == AK_ESC_RUN, "failed to ride through brief brownout");

    r.supply_v = (r.esc.cfg.undervoltage_mv - 1500u) / 1000.0;
    rig_run_ms(&r, r.esc.cfg.undervoltage_ms + 2u);
    CHECK(r.esc.state == AK_ESC_FAULT &&
              r.esc.fault == AK_ESC_FAULT_UNDERVOLTAGE && rig_bridge_off(&r),
          "sustained brownout: state=%d fault=%d", r.esc.state, r.esc.fault);
    rig_throttle(&r, 0u);
    rig_run_ms(&r, 400u);
    CHECK(r.esc.state == AK_ESC_FAULT, "re-armed while brownout active");
    r.supply_v = r.m.supply_v;
    rig_run_ms(&r, 400u);
    CHECK(r.esc.state == AK_ESC_IDLE && r.esc.fault == AK_ESC_FAULT_NONE,
          "did not re-arm after brownout cleared");

    /* Over-voltage while IDLE refuses to energize bridge on throttle > 0. */
    r.force_mv = r.esc.cfg.overvoltage_mv + 2000u;
    rig_run_ms(&r, 5u);
    rig_throttle(&r, 50u);
    r.peak_duty = 0u;
    rig_run_ms(&r, 50u);
    CHECK(r.esc.state == AK_ESC_IDLE && rig_bridge_off(&r) &&
              r.peak_duty == 0u,
          "started bridge during overvoltage: state=%d duty=%u", r.esc.state,
          r.peak_duty);
    r.force_mv = 0u;
    rig_run_ms(&r, 1400u);
    CHECK(r.esc.state == AK_ESC_RUN, "failed to start once OV cleared");

    /* Over-voltage in RUN latches after brake_fault_ms and stays latched. */
    r.force_mv = r.esc.cfg.overvoltage_mv + 2000u;
    rig_run_ms(&r, r.esc.cfg.brake_fault_ms - 5u);
    CHECK(r.esc.state == AK_ESC_RUN, "OV in RUN tripped early");
    rig_run_ms(&r, 10u);
    CHECK(r.esc.state == AK_ESC_FAULT &&
              r.esc.fault == AK_ESC_FAULT_OVERVOLTAGE && rig_bridge_off(&r),
          "OV in RUN: state=%d fault=%d", r.esc.state, r.esc.fault);
    r.force_mv = 0u;
    rig_run_ms(&r, 400u);
    CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r),
          "OV cleared without zero throttle");

    /* Stale sense sample must NOT allow arming from DISARMED. */
    ak_esc_t esc;
    ak_esc_config_t cfg;
    const ak_esc_hal_t hal = {NULL, noop_bridge, noop_bemf, noop_timer, NULL};
    const ak_esc_sense_t calm = {16000u, 0, 25};
    const ak_esc_frame_t zero = {0u, 0u};

    ak_esc_default_config(&cfg);
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
    ak_esc_on_sense(&esc, 1000u, &calm);
    /* Advance past sense_timeout_ms without sending more sense samples. */
    for (unsigned i = 0u; i < 15u; i++) {
        ak_esc_apply_frame(&esc, 100000u + i * 35000u, &zero, 1);
    }
    CHECK(esc.state == AK_ESC_DISARMED, "armed on stale sense sample");

    /* Non-monotonic frame timestamp must NOT wrap and arm early. */
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init 2");
    uint32_t t = 500000u;
    ak_esc_on_sense(&esc, t, &calm);
    ak_esc_apply_frame(&esc, t, &zero, 1);
    for (unsigned i = 1u; i < 12u; i++) {
        ak_esc_on_sense(&esc, t - i * 100u, &calm);
        ak_esc_apply_frame(&esc, t - i * 100u, &zero, 1);
    }
    CHECK(esc.state == AK_ESC_DISARMED, "non-monotonic timestamp armed early");

    /* min_erpm >= max_erpm must be rejected by config_ok(). */
    cfg.min_erpm = cfg.max_erpm;
    CHECK(ak_esc_init(&esc, &cfg, &hal) == -1 &&
              esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_CONFIG,
          "accepted min_erpm == max_erpm");
}

/* --- 4. DShot command storm & loss-of-signal failsafe timing ------------- */

static void dshot_command_storm_and_failsafe(void)
{
    rig_t r;

    /* Alternating command storm stops motor immediately and never toggles
     * direction/EDT without 6 identical telemetry=1 frames. */
    start_running(&r, 0u, 40u);
    r.telemetry_bit = 1;
    for (unsigned i = 0u; i < 40u; i++) {
        r.throttle = (uint16_t)((i & 1u) ? 13u : 21u);
        rig_run_ms(&r, 1u);
        CHECK(r.esc.state == AK_ESC_IDLE && rig_bridge_off(&r) &&
                  r.esc.reversed == 0u && r.esc.edt == 0u,
              "alternating cmd storm applied at %u: state=%d rev=%u edt=%u", i,
              r.esc.state, r.esc.reversed, r.esc.edt);
    }
    /* Last frame was 13u; 5 identical 21u frames must not apply, 6th must. */
    r.throttle = 21u;
    rig_run_ms(&r, 5u);
    CHECK(r.esc.reversed == 0u, "cmd applied after 5 frames");
    rig_run_ms(&r, 1u);
    CHECK(r.esc.reversed == 1u, "cmd did not apply on 6th frame");

    /* Command storm while faulted never changes settings or clears fault. */
    ak_esc_on_hw_fault(&r.esc);
    r.throttle = 20u;
    rig_run_ms(&r, 20u);
    r.throttle = 13u;
    rig_run_ms(&r, 20u);
    CHECK(r.esc.state == AK_ESC_FAULT && r.esc.fault == AK_ESC_FAULT_HARDWARE &&
              r.esc.reversed == 1u && r.esc.edt == 0u,
          "cmd storm affected faulted ESC");

    /* Loss-of-signal failsafe timing across START, ALIGN, and RUN. */
    for (unsigned phase = 0u; phase < 3u; phase++) {
        build_motor(&r, 0u);
        rig_arm(&r);
        rig_throttle(&r, 40u);
        if (phase == 0u) {
            rig_run_ms(&r, 15u); /* ALIGN */
            CHECK(r.esc.state == AK_ESC_ALIGN, "expected ALIGN");
        } else if (phase == 1u) {
            rig_run_ms(&r, r.esc.cfg.align_ms + 30u); /* START */
            CHECK(r.esc.state == AK_ESC_START, "expected START");
        } else {
            rig_run_ms(&r, 1400u); /* RUN */
            CHECK(r.esc.state == AK_ESC_RUN, "expected RUN");
        }
        r.link_on = 0;
        rig_run_ms(&r, r.esc.cfg.signal_timeout_ms - 1u);
        CHECK(r.esc.state != AK_ESC_DISARMED,
              "phase %u signal loss tripped early", phase);
        rig_run_ms(&r, 3u);
        CHECK(r.esc.state == AK_ESC_DISARMED &&
                  r.esc.fault == AK_ESC_FAULT_SIGNAL_LOST &&
                  rig_bridge_off(&r),
              "phase %u signal loss failed: state=%d fault=%d", phase,
              r.esc.state, r.esc.fault);
        /* Returning link with non-zero throttle must not auto-resume. */
        r.link_on = 1;
        rig_run_ms(&r, 300u);
        CHECK(r.esc.state == AK_ESC_DISARMED && rig_bridge_off(&r),
              "phase %u resumed without zero throttle", phase);
    }
}

/* --- 5. Mailbox burst & ISR preemption ordering -------------------------- */

static void mailbox_burst_and_preemption(void)
{
    ak_esc_t esc;
    ak_esc_config_t cfg;
    ak_esc_mailbox_t mbox;
    const ak_esc_hal_t hal = {NULL, noop_bridge, noop_bemf, noop_timer, NULL};
    const ak_esc_sense_t calm = {16000u, 0, 25};
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint32_t t = 100000u;

    ak_esc_default_config(&cfg);
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
    ak_esc_mailbox_init(&mbox, &esc);

    /* Burst of 32 mixed frames before Fast polls: first 16 preserved in FIFO
     * order, remaining 16 dropped cleanly. */
    for (unsigned i = 0u; i < 32u; i++) {
        const int good = (i & 1u) == 0u;
        const uint16_t val = (uint16_t)(100u + i);

        make_dshot_edges(val, 0, 0, good, (t + i * 50u) * 40u, edges);
        (void)ak_esc_dshot_on_edges(&mbox, t + i * 50u, edges, RIG_CAPTURE_HZ,
                                    NULL, NULL);
    }
    CHECK(mbox.cmd_dropped == 16u && mbox.dropped_bad_seq == 8u,
          "burst drops mismatch: total=%u bad=%u", (unsigned)mbox.cmd_dropped,
          (unsigned)mbox.dropped_bad_seq);
    for (unsigned i = 0u; i < AK_ESC_MBOX_CMD_CAP; i++) {
        ak_esc_mbox_cmd_t cmd;

        CHECK(ak_esc_mailbox_pop_cmd(&mbox, &cmd) == 1 &&
                  cmd.valid == (((i & 1u) == 0u) ? 1u : 0u) &&
                  cmd.frame_us == t + i * 50u &&
                  (!cmd.valid || cmd.value == (uint16_t)(100u + i)),
              "FIFO mismatch at %u", i);
    }

    /* Fast poll must drain dropped_bad_seq (8 rejects). */
    ak_esc_on_sense(&esc, t + 2000u, &calm);
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, t + 2000u) == 0u &&
              esc.bad_frames == 8u,
          "dropped bad frames not scored: bad=%u", (unsigned)esc.bad_frames);

    /* Mid-drain prio-0 break preempts Fast consumer after slot 0 is popped
     * (before remaining buffered frames run): remaining slots are flushed and
     * hardware fault latches immediately with bridge off. */
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc re-init");
    ak_esc_mailbox_init(&mbox, &esc);
    for (unsigned i = 0u; i < 12u; i++) {
        t += 35000u;
        ak_esc_on_sense(&esc, t, &calm);
        make_dshot_edges(0u, 0, 0, 1, t * 40u, edges);
        (void)ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL,
                                    NULL);
        (void)ak_esc_poll_mailbox(&esc, &mbox, t);
    }
    CHECK(esc.state == AK_ESC_IDLE, "did not arm for mid-drain test");

    /* Buffer throttle > 0 followed by prio-0 fault request before poll. */
    t += 1000u;
    make_dshot_edges(700u, 0, 0, 1, t * 40u, edges);
    (void)ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    /* Inject a stale dropped reject before break: break must flush it too. */
    mbox.dropped_bad_seq++;
    ak_esc_mailbox_request_hw_fault(&mbox);
    const unsigned old_bad = esc.bad_frames;
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, t + 100u) == 0u &&
              esc.state == AK_ESC_FAULT &&
              esc.fault == AK_ESC_FAULT_HARDWARE &&
              esc.bad_frames == old_bad &&
              mbox.dropped_bad_ack == mbox.dropped_bad_seq &&
              esc.bridge.duty == 0u,
          "prio-0 break did not supersede throttle/rejects");

    /* DShot burst of 12 invalid + 12 valid frames cannot raise link back while
     * link_bad is active until >= 8 consecutive good frames clear error score. */
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc re-init 2");
    ak_esc_mailbox_init(&mbox, &esc);
    for (unsigned i = 0u; i < 36u; i++) {
        t += 1000u;
        make_dshot_edges(0u, 0, 0, 0, t * 40u, edges);
        (void)ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL,
                                    NULL);
    }
    (void)ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.link_bad == 1u && esc.link_errors == 32u,
          "expected link_bad after burst: bad=%u err=%u", esc.link_bad,
          esc.link_errors);
    for (unsigned i = 0u; i < 7u; i++) {
        t += 1000u;
        ak_esc_on_sense(&esc, t, &calm);
        make_dshot_edges(0u, 0, 0, 1, t * 40u, edges);
        (void)ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL,
                                    NULL);
        (void)ak_esc_poll_mailbox(&esc, &mbox, t);
        CHECK(esc.link_bad == 1u, "link_bad cleared too early at %u", i);
    }
    t += 1000u;
    ak_esc_on_sense(&esc, t, &calm);
    make_dshot_edges(0u, 0, 0, 1, t * 40u, edges);
    (void)ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    (void)ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.link_bad == 0u, "link_bad did not clear on 8th good frame");
}

int main(void)
{
    open_phase_detection();
    load_step_and_desync_recovery();
    supply_and_arming_edges();
    dshot_command_storm_and_failsafe();
    mailbox_burst_and_preemption();
    return check_result("test_stress");
}
