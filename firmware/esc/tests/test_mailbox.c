/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Priority-split SPSC mailbox, torn-read immunity, preemption interleaving,
 * link-parity with ak_esc_on_edges(), and STM32G431/STM32G071 port contracts.
 */
#include <math.h>
#include <string.h>
#include <threads.h>

#include "ak_dshot_edt.h"
#include "ak_esc_mailbox.h"
#include "ak_esc_port.h"
#include "ak_esc_port_g071.h"
#include "ak_esc_port_g431.h"
#include "ak_output.h"
#include "check.h"
#include "motors.h"

/* --- helpers ------------------------------------------------------------- */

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

typedef struct {
    uint32_t levels;
    uint32_t bit_hz;
    unsigned count;
} reply_cap_t;

static void cap_reply(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    reply_cap_t *c = ctx;

    c->levels = levels;
    c->bit_hz = bit_hz;
    c->count++;
}

static void make_edges(uint16_t value, int tele, int bidir, int good,
                       unsigned khz, uint32_t start_tick, uint32_t *edges)
{
    uint16_t word = ak_dshot_pack(value, tele);

    if (bidir) {
        word ^= 0x000Fu;
    }
    if (!good) {
        word ^= 0x0001u;
    }
    rig_frame_edges(word, khz, start_tick, edges);
}

static void init_pair(ak_esc_t *direct, ak_esc_t *split,
                      ak_esc_mailbox_t *mbox, reply_cap_t *cap_direct,
                      reply_cap_t *cap_split, int bidir)
{
    ak_esc_config_t cfg;
    ak_esc_hal_t hal_d = {cap_direct, noop_bridge, noop_bemf, noop_timer,
                          cap_reply};
    ak_esc_hal_t hal_s = {cap_split, noop_bridge, noop_bemf, noop_timer, NULL};

    memset(cap_direct, 0, sizeof(*cap_direct));
    memset(cap_split, 0, sizeof(*cap_split));
    ak_esc_default_config(&cfg);
    cfg.bidirectional = bidir;
    CHECK(ak_esc_init(direct, &cfg, &hal_d) == 0, "direct init");
    CHECK(ak_esc_init(split, &cfg, &hal_s) == 0, "split init");
    ak_esc_mailbox_init(mbox, split);
}

/* --- deterministic & concurrent preemption / torn-read tests ------------- */

typedef struct {
    ak_esc_mailbox_t mbox;
    volatile int stop;
    unsigned torn_reads;
    unsigned cmds_checked;
} stress_ctx_t;

static const ak_esc_telem_snapshot_t regime_a = {
    .revolution_us = 600u,
    .bus_mv = 16200u,
    .phase_ma = 24500,
    .temp_c = 41,
    .edt = 0u,
    .have_sense = 1u,
    .bidirectional = 1u,
    .running = 1u,
    .status_events = 0u,
};

static const ak_esc_telem_snapshot_t regime_b = {
    .revolution_us = 186u,
    .bus_mv = 24100u,
    .phase_ma = -11200,
    .temp_c = 89,
    .edt = 1u,
    .have_sense = 1u,
    .bidirectional = 1u,
    .running = 1u,
    .status_events = AK_ESC_DIAG_LOCK_OVERVOLTAGE,
};

static int snap_eq(const ak_esc_telem_snapshot_t *x,
                   const ak_esc_telem_snapshot_t *y)
{
    return x->revolution_us == y->revolution_us && x->bus_mv == y->bus_mv &&
           x->phase_ma == y->phase_ma && x->temp_c == y->temp_c &&
           x->edt == y->edt && x->have_sense == y->have_sense &&
           x->bidirectional == y->bidirectional && x->running == y->running &&
           x->status_events == y->status_events;
}

static int fast_writer_thread(void *arg)
{
    stress_ctx_t *ctx = arg;
    ak_esc_t esc;
    ak_esc_config_t cfg;
    const ak_esc_hal_t hal = {NULL, noop_bridge, noop_bemf, noop_timer, NULL};
    uint32_t expected_seq = 0u;

    ak_esc_default_config(&cfg);
    cfg.bidirectional = 1;
    (void)ak_esc_init(&esc, &cfg, &hal);
    esc.state = AK_ESC_RUN;
    esc.have_sense = 1u;
    esc.interval_count = 6u;

    for (unsigned iter = 0u; iter < 150000u; iter++) {
        const ak_esc_telem_snapshot_t *r = (iter & 1u) ? &regime_b : &regime_a;
        const uint32_t sector = r->revolution_us / 6u;

        for (unsigned k = 0u; k < 6u; k++) {
            esc.interval_us[k] = sector;
        }
        esc.sense.bus_mv = r->bus_mv;
        esc.sense.phase_ma = r->phase_ma;
        esc.sense.temp_c = r->temp_c;
        esc.edt = r->edt;
        esc.brake_ov_guarded =
            (r->status_events & AK_ESC_DIAG_LOCK_OVERVOLTAGE) != 0u ? 1u : 0u;
        ak_esc_mailbox_publish_telem(&esc, &ctx->mbox);

        ak_esc_mbox_cmd_t cmd;
        while (ak_esc_mailbox_pop_cmd(&ctx->mbox, &cmd)) {
            const uint32_t got_seq =
                ((uint32_t)(cmd.value - 48u)) | ((uint32_t)cmd.telemetry << 11);
            if (cmd.valid != 1u || cmd.frame_us != expected_seq ||
                got_seq != (expected_seq & 0xFFFu)) {
                ctx->torn_reads++;
            }
            expected_seq++;
            ctx->cmds_checked++;
        }
    }
    __atomic_store_n(&ctx->stop, 1, __ATOMIC_RELEASE);
    /* Drain any remaining commands after stop is signalled. */
    thrd_yield();
    ak_esc_mbox_cmd_t cmd;
    while (ak_esc_mailbox_pop_cmd(&ctx->mbox, &cmd)) {
        const uint32_t got_seq =
            ((uint32_t)(cmd.value - 48u)) | ((uint32_t)cmd.telemetry << 11);
        if (cmd.valid != 1u || cmd.frame_us != expected_seq ||
            got_seq != (expected_seq & 0xFFFu)) {
            ctx->torn_reads++;
        }
        expected_seq++;
        ctx->cmds_checked++;
    }
    return 0;
}

static void preemption_and_torn_reads(void)
{
    /* 1. Deterministic preemption before cmd_head commit & overflow safety. */
    ak_esc_t esc;
    ak_esc_config_t cfg;
    const ak_esc_hal_t hal = {NULL, noop_bridge, noop_bemf, noop_timer, NULL};
    ak_esc_mailbox_t mbox;

    ak_esc_default_config(&cfg);
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
    ak_esc_mailbox_init(&mbox, &esc);

    /* Simulate DShot domain writing the slot before publishing cmd_head. */
    mbox.cmd_ring[0] = (ak_esc_mbox_cmd_t){
        .frame_us = 1000u, .value = 777u, .telemetry = 0u, .valid = 1u};
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, 1000u) == 0u &&
              esc.throttle == 0u && esc.bad_frames == 0u,
          "consumer observed uncommitted ring slot");
    __atomic_store_n(&mbox.cmd_head, 1u, __ATOMIC_RELEASE);
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, 1000u) == 1u &&
              esc.bad_frames == 0u,
          "committed slot not consumed");

    /* Ring capacity & overflow: CAP items fit, extra drops cleanly. */
    for (unsigned i = 0u; i < AK_ESC_MBOX_CMD_CAP + 4u; i++) {
        const ak_esc_frame_t f = {.value = (uint16_t)(100u + i), .telemetry = 0u};
        const int ok = ak_esc_mailbox_push_cmd(&mbox, 2000u + i, &f, 1);

        CHECK(ok == (i < AK_ESC_MBOX_CMD_CAP ? 1 : 0),
              "push %u returned %d", i, ok);
    }
    CHECK(mbox.cmd_dropped == 4u, "expected 4 drops, got %u",
          (unsigned)mbox.cmd_dropped);
    for (unsigned i = 0u; i < AK_ESC_MBOX_CMD_CAP; i++) {
        ak_esc_mbox_cmd_t out;
        CHECK(ak_esc_mailbox_pop_cmd(&mbox, &out) == 1 &&
                  out.value == (uint16_t)(100u + i) &&
                  out.frame_us == 2000u + i,
              "FIFO corruption at %u", i);
    }
    CHECK(ak_esc_mailbox_pop_cmd(&mbox, &(ak_esc_mbox_cmd_t){0}) == 0,
          "ring not empty");

    /* 2. Concurrent C11 thread stress: zero torn telemetry reads & zero SPSC
     *    command corruption across 150k writer publishes + reader polls. */
    stress_ctx_t ctx;
    thrd_t writer;
    uint32_t send_seq = 0u;
    unsigned reads = 0u;

    memset(&ctx, 0, sizeof(ctx));
    ak_esc_mailbox_init(&ctx.mbox, NULL);
    ctx.mbox.telem = regime_a;
    ctx.mbox.bidirectional = 1u;

    CHECK(thrd_create(&writer, fast_writer_thread, &ctx) == thrd_success,
          "thread create");
    while (!__atomic_load_n(&ctx.stop, __ATOMIC_ACQUIRE)) {
        ak_esc_telem_snapshot_t snap;

        ak_esc_mailbox_read_telem(&ctx.mbox, &snap);
        reads++;
        if (!snap_eq(&snap, &regime_a) && !snap_eq(&snap, &regime_b)) {
            ctx.torn_reads++;
            break;
        }
        if (send_seq < 50000u) {
            const ak_esc_frame_t f = {
                .value = (uint16_t)(48u + (send_seq & 0x7FFu)),
                .telemetry = (uint8_t)((send_seq >> 11) & 1u),
            };
            if (ak_esc_mailbox_push_cmd(&ctx.mbox, send_seq, &f, 1)) {
                send_seq++;
            }
        }
    }
    thrd_join(writer, NULL);
    CHECK(ctx.torn_reads == 0u, "observed %u torn reads/commands",
          ctx.torn_reads);
    CHECK(reads > 1000u && ctx.cmds_checked == send_seq,
          "stress coverage too low: reads=%u cmds=%u/%u", reads,
          ctx.cmds_checked, (unsigned)send_seq);
}

/* --- lockstep parity with ak_esc_on_edges() ------------------------------ */

static void assert_esc_parity(const ak_esc_t *a, const ak_esc_t *b,
                              const char *ctx)
{
    CHECK(a->state == b->state && a->fault == b->fault &&
              a->throttle == b->throttle && a->bad_frames == b->bad_frames &&
              a->link_errors == b->link_errors && a->link_bad == b->link_bad &&
              a->good_frames == b->good_frames && a->arming == b->arming &&
              a->arm_frames == b->arm_frames && a->reversed == b->reversed &&
              a->edt == b->edt && a->last_frame_us == b->last_frame_us,
          "%s parity mismatch: state %d/%d fault %d/%d thr %u/%u bad %u/%u "
          "err %u/%u link_bad %u/%u good %u/%u",
          ctx, a->state, b->state, a->fault, b->fault, a->throttle, b->throttle,
          (unsigned)a->bad_frames, (unsigned)b->bad_frames, a->link_errors,
          b->link_errors, a->link_bad, b->link_bad, a->good_frames,
          b->good_frames);
}

static void step_both(ak_esc_t *direct, ak_esc_t *split, ak_esc_mailbox_t *mbox,
                      reply_cap_t *cap_s, uint32_t now_us, uint16_t value,
                      int tele, int good)
{
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    const ak_esc_sense_t calm = {16000u, 500, 30};

    ak_esc_on_sense(direct, now_us, &calm);
    ak_esc_on_sense(split, now_us, &calm);
    ak_esc_mailbox_publish_telem(split, mbox);

    make_edges(value, tele, direct->cfg.bidirectional, good, 600u,
               now_us * 40u, edges);
    ak_esc_on_edges(direct, now_us, edges, RIG_CAPTURE_HZ);
    ak_esc_dshot_on_edges(mbox, now_us, edges, RIG_CAPTURE_HZ, cap_reply,
                          cap_s);
    ak_esc_poll_mailbox(split, mbox, now_us);

    ak_esc_tick(direct, now_us);
    ak_esc_tick(split, now_us);
}

static void link_and_timeout_parity(void)
{
    ak_esc_t direct, split;
    ak_esc_mailbox_t mbox;
    reply_cap_t cap_d, cap_s;
    uint32_t t = 0xFFF00000u;

    init_pair(&direct, &split, &mbox, &cap_d, &cap_s, 1);

    /* 1. Arming over 350 ms. */
    for (unsigned ms = 0u; ms < 350u; ms++) {
        t += 1000u;
        step_both(&direct, &split, &mbox, &cap_s, t, 0u, 0, 1);
    }
    assert_esc_parity(&direct, &split, "armed");
    CHECK(split.state == AK_ESC_IDLE && cap_s.count == cap_d.count,
          "did not arm: state %d replies %u/%u", split.state, cap_s.count,
          cap_d.count);

    /* 2. LINK_TRUST=3 after a rejected frame: first 2 good frames hold, 3rd
     *    raises throttle; lower throttle takes immediately. */
    t += 1000u;
    step_both(&direct, &split, &mbox, &cap_s, t, 1000u, 0, 1);
    t += 1000u;
    step_both(&direct, &split, &mbox, &cap_s, t, 1500u, 0, 0);
    assert_esc_parity(&direct, &split, "rejected");
    for (unsigned i = 0u; i < 3u; i++) {
        t += 1000u;
        step_both(&direct, &split, &mbox, &cap_s, t, 1500u, 0, 1);
        assert_esc_parity(&direct, &split, "link trust");
    }
    CHECK(split.throttle == 1500u, "LINK_TRUST=3 did not raise");

    t += 1000u;
    step_both(&direct, &split, &mbox, &cap_s, t, 1500u, 0, 0);
    t += 1000u;
    step_both(&direct, &split, &mbox, &cap_s, t, 400u, 0, 1);
    assert_esc_parity(&direct, &split, "lower throttle");
    CHECK(split.throttle == 400u, "lower throttle not taken immediately");

    /* 3. 7-in-8 bad frames -> link_bad & AK_ESC_FAULT_SIGNAL_LOST parity. */
    for (unsigned i = 0u; i < 200u; i++) {
        t += 1000u;
        step_both(&direct, &split, &mbox, &cap_s, t, 2000u, 0, i % 8u == 7u);
        assert_esc_parity(&direct, &split, "bad link");
    }
    CHECK(split.state == AK_ESC_DISARMED &&
              split.fault == AK_ESC_FAULT_SIGNAL_LOST,
          "expected signal lost on bad link");

    /* 4. Re-arm, raise throttle, then go silent -> signal_timeout_ms parity. */
    for (unsigned ms = 0u; ms < 350u; ms++) {
        t += 1000u;
        step_both(&direct, &split, &mbox, &cap_s, t, 0u, 0, 1);
    }
    t += 1000u;
    step_both(&direct, &split, &mbox, &cap_s, t, 800u, 0, 1);
    for (unsigned ms = 0u; ms < direct.cfg.signal_timeout_ms + 5u; ms++) {
        const ak_esc_sense_t calm = {16000u, 500, 30};

        t += 1000u;
        ak_esc_on_sense(&direct, t, &calm);
        ak_esc_on_sense(&split, t, &calm);
        ak_esc_poll_mailbox(&split, &mbox, t);
        ak_esc_tick(&direct, t);
        ak_esc_tick(&split, t);
        assert_esc_parity(&direct, &split, "silence timeout");
    }
    CHECK(split.state == AK_ESC_DISARMED &&
              split.fault == AK_ESC_FAULT_SIGNAL_LOST,
          "expected signal lost on silence");
    CHECK(cap_s.count == cap_d.count, "reply count parity %u vs %u",
          cap_s.count, cap_d.count);
}

/* --- full motor simulation using split-priority DShot + mailbox ---------- */

typedef struct {
    rig_t rig;
    ak_esc_mailbox_t mbox;
    uint32_t dshot_replies;
    uint32_t dshot_reply_errors;
    uint32_t reply_erpm;
    uint32_t reply_celsius;
    uint32_t reply_millivolts;
    uint32_t reply_milliamps;
    uint8_t last_edt;
} split_rig_t;

static void split_reply_cb(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    split_rig_t *sr = ctx;
    uint16_t value;
    ak_dshot_edt_value_t out;

    (void)bit_hz;
    sr->dshot_replies++;
    if (!rig_decode_reply(levels, &value)) {
        sr->dshot_reply_errors++;
        return;
    }
    switch (ak_dshot_edt_decode(value, sr->last_edt, &out)) {
    case AK_DSHOT_EDT_OK:
        if (out.type == AK_DSHOT_EDT_ERPM) {
            sr->reply_erpm = out.erpm;
        } else if (out.type == AK_DSHOT_EDT_TEMPERATURE) {
            sr->reply_celsius = out.celsius;
        } else if (out.type == AK_DSHOT_EDT_VOLTAGE) {
            sr->reply_millivolts = out.millivolts;
        } else {
            sr->reply_milliamps = out.milliamps;
        }
        break;
    case AK_DSHOT_EDT_STOPPED:
        sr->reply_erpm = 0u;
        break;
    case AK_DSHOT_EDT_NO_UNIT:
        break;
    default:
        sr->dshot_reply_errors++;
        break;
    }
}

/* Intercept rig's send_frame via frame_hook so edges go into the DShot
 * domain mailbox instead of ak_esc_on_edges(), and poll mailbox at tick. */
static split_rig_t *active_sr;

static int hook_to_dshot_domain(rig_t *r, uint32_t *edges)
{
    split_rig_t *sr = active_sr;

    sr->last_edt = r->esc.edt;
    (void)ak_esc_dshot_on_edges(&sr->mbox, r->now, edges, RIG_CAPTURE_HZ,
                                split_reply_cb, sr);
    return 0; /* suppress direct ak_esc_on_edges() */
}

static void split_run_ms(split_rig_t *sr, unsigned ms)
{
    active_sr = sr;
    for (unsigned m = 0u; m < ms; m++) {
        rig_run_ms(&sr->rig, 1u);
        ak_esc_poll_mailbox(&sr->rig.esc, &sr->mbox, sr->rig.now);
    }
}

static void bidir_transitions_with_motor(void)
{
    split_rig_t sr;
    ak_esc_config_t cfg;

    memset(&sr, 0, sizeof(sr));
    setup_config(&setups[0], &cfg);
    cfg.bidirectional = 1;
    rig_init(&sr.rig, &setups[0].motor, &cfg);
    sr.rig.frame_hook = hook_to_dshot_domain;
    ak_esc_mailbox_init(&sr.mbox, &sr.rig.esc);

    /* Arm via split mailbox. */
    sr.rig.link_on = 1;
    sr.rig.throttle = 0u;
    split_run_ms(&sr, cfg.arm_ms + 30u);
    CHECK(sr.rig.esc.state == AK_ESC_IDLE, "split arm failed");

    /* Direction command without telemetry bit while stopped is ignored. */
    sr.rig.telemetry_bit = 0;
    sr.rig.throttle = 21u;
    split_run_ms(&sr, 10u);
    CHECK(sr.rig.esc.reversed == 0u, "reversed without telemetry bit");

    /* Toggle direction (command 21 = reversed, 20 = normal) and EDT (13). */
    sr.rig.telemetry_bit = 1;
    sr.rig.throttle = 21u;
    split_run_ms(&sr, 10u);
    CHECK(sr.rig.esc.reversed == 1u, "direction reverse failed");
    sr.rig.throttle = 20u;
    split_run_ms(&sr, 10u);
    CHECK(sr.rig.esc.reversed == 0u, "direction normal failed");
    sr.rig.throttle = 13u;
    split_run_ms(&sr, 10u);
    CHECK(sr.rig.esc.edt == 1u, "EDT enable failed");

    /* Run up to 60% throttle and verify coherent eRPM + EDT replies. */
    sr.rig.temp_c = 54;
    rig_throttle(&sr.rig, 60u);
    split_run_ms(&sr, 1200u);
    CHECK(sr.rig.esc.state == AK_ESC_RUN, "split motor did not reach RUN");
    CHECK(sr.dshot_reply_errors == 0u, "reply decode errors: %u",
          (unsigned)sr.dshot_reply_errors);
    const double truth = rig_true_erpm(&sr.rig);
    const double err = fabs((double)sr.reply_erpm - truth);
    CHECK(err < truth * 0.03 + 200.0, "eRPM %u vs truth %.0f",
          (unsigned)sr.reply_erpm, truth);
    CHECK(sr.reply_celsius == 54u && sr.reply_millivolts >= 14500u &&
              sr.reply_milliamps > 0u,
          "EDT fields missing: C=%u mV=%u mA=%u", (unsigned)sr.reply_celsius,
          (unsigned)sr.reply_millivolts, (unsigned)sr.reply_milliamps);

    /* First command frame arrives while in RUN (ignored by command_frame,
     * drops throttle to IDLE); 5 more in IDLE reach count 5 (still not
     * reversed), and the 6th stopped frame reverses direction. */
    sr.rig.telemetry_bit = 1;
    sr.rig.throttle = 21u;
    split_run_ms(&sr, 6u);
    CHECK(sr.rig.esc.state == AK_ESC_IDLE && sr.rig.esc.reversed == 0u &&
              sr.rig.esc.command_count == 5u,
          "reversed too early: state %d rev %u count %u", sr.rig.esc.state,
          sr.rig.esc.reversed, sr.rig.esc.command_count);
    split_run_ms(&sr, 1u);
    CHECK(sr.rig.esc.reversed == 1u, "did not reverse on 6th stopped frame");

    /* Priority-0 hardware break request handled cleanly in Fast domain. */
    ak_esc_mailbox_request_hw_fault(&sr.mbox);
    ak_esc_poll_mailbox(&sr.rig.esc, &sr.mbox, sr.rig.now);
    CHECK(sr.rig.esc.state == AK_ESC_FAULT &&
              sr.rig.esc.fault == AK_ESC_FAULT_HARDWARE &&
              rig_bridge_off(&sr.rig),
          "hw fault request ignored");
}

/* Regression: pre-fault zero-throttle frames already buffered in cmd_ring must
 * be discarded when ak_esc_mailbox_request_hw_fault() fires, so polling cannot
 * replay them and clear AK_ESC_FAULT_HARDWARE back to AK_ESC_IDLE. A fresh
 * post-fault zero-throttle sequence over arm_ms must still re-arm normally. */
static void hw_fault_flushes_prefault_zero_frames(void)
{
    ak_esc_t esc;
    ak_esc_config_t cfg;
    ak_esc_mailbox_t mbox;
    const ak_esc_hal_t hal = {NULL, noop_bridge, noop_bemf, noop_timer, NULL};
    const ak_esc_sense_t calm = {16000u, 500, 30};
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint32_t t = 100000u;

    ak_esc_default_config(&cfg);
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
    ak_esc_mailbox_init(&mbox, &esc);

    /* Arm, then enter AK_ESC_ALIGN via a valid throttle frame. */
    for (unsigned i = 0u; i < 12u; i++) {
        t += 35000u;
        ak_esc_on_sense(&esc, t, &calm);
        make_edges(0u, 0, 0, 1, 600u, t * 40u, edges);
        ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
        ak_esc_poll_mailbox(&esc, &mbox, t);
    }
    CHECK(esc.state == AK_ESC_IDLE, "expected IDLE after arming, got %d",
          esc.state);

    t += 1000u;
    ak_esc_on_sense(&esc, t, &calm);
    make_edges(600u, 0, 0, 1, 600u, t * 40u, edges);
    ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.state == AK_ESC_ALIGN, "expected ALIGN, got %d", esc.state);

    /* Buffer 12 pre-fault zero-throttle frames spanning > arm_ms in cmd_ring,
     * then raise hardware fault before Fast domain polls. */
    for (unsigned i = 0u; i < 12u; i++) {
        t += 35000u;
        make_edges(0u, 0, 0, 1, 600u, t * 40u, edges);
        ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    }
    ak_esc_mailbox_request_hw_fault(&mbox);
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, t) == 0u,
          "expected 0 processed commands on fault flush");
    CHECK(esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE &&
              mbox.cmd_head == mbox.cmd_tail && esc.bridge.duty == 0u &&
              esc.bridge.leg[0] == AK_ESC_LEG_FLOAT &&
              esc.bridge.leg[1] == AK_ESC_LEG_FLOAT &&
              esc.bridge.leg[2] == AK_ESC_LEG_FLOAT,
          "pre-fault zero frames cleared hw fault: state=%d fault=%d",
          esc.state, esc.fault);

    /* Post-fault non-zero throttle must NOT clear the latched fault. */
    t += 1000u;
    ak_esc_on_sense(&esc, t, &calm);
    make_edges(600u, 0, 0, 1, 600u, t * 40u, edges);
    ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE,
          "throttle cleared hw fault");

    /* Fresh post-fault zero-throttle frames over arm_ms still re-arm cleanly. */
    for (unsigned i = 0u; i < 12u; i++) {
        t += 35000u;
        ak_esc_on_sense(&esc, t, &calm);
        make_edges(0u, 0, 0, 1, 600u, t * 40u, edges);
        ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
        ak_esc_poll_mailbox(&esc, &mbox, t);
    }
    CHECK(esc.state == AK_ESC_IDLE && esc.fault == AK_ESC_FAULT_NONE,
          "post-fault zero sequence failed to re-arm: state=%d fault=%d",
          esc.state, esc.fault);

    /* Case-C preemption race: DShot stages a pre-fault zero-throttle slot
     * (fault_seq = 0) before committing cmd_head; prio-0 break fires
     * (hw_fault_seq = 1); Fast polls, acknowledges break and flushes tail;
     * DShot resumes and commits cmd_head. The stale slot MUST be discarded. */
    t += 1000u;
    ak_esc_on_sense(&esc, t, &calm);
    make_edges(600u, 0, 0, 1, 600u, t * 40u, edges);
    ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.state == AK_ESC_ALIGN, "expected ALIGN before Case-C test");

    const uint32_t stale_epoch = mbox.hw_fault_seq;
    const uint32_t staged_head = mbox.cmd_head;
    mbox.cmd_ring[staged_head & AK_ESC_MBOX_CMD_MASK] = (ak_esc_mbox_cmd_t){
        .frame_us = t + 500u,
        .fault_seq = stale_epoch,
        .value = 0u,
        .telemetry = 0u,
        .valid = 1u,
    };
    /* Break + Fast flush occur before DShot advances cmd_head. */
    ak_esc_mailbox_request_hw_fault(&mbox);
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, t + 600u) == 0u &&
              esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE,
          "break flush failed before delayed cmd_head commit");
    /* DShot resumes and publishes the pre-fault slot. */
    const uint32_t old_arm_frames = esc.arm_frames;
    __atomic_store_n(&mbox.cmd_head, staged_head + 1u, __ATOMIC_RELEASE);
    CHECK(ak_esc_poll_mailbox(&esc, &mbox, t + 700u) == 0u &&
              esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE &&
              esc.arming == 0u && esc.arm_frames == old_arm_frames,
          "stale pre-fault slot survived break flush: state=%d arming=%u "
          "arm_frames=%u/%u",
          esc.state, esc.arming, (unsigned)esc.arm_frames,
          (unsigned)old_arm_frames);

    /* Reject-storm overflow accounting: > CAP rejected frames arriving before
     * Fast polls must still increment bad_frames/link_errors -> link_bad. */
    ak_esc_mailbox_init(&mbox, &esc);
    for (unsigned i = 0u; i < 40u; i++) {
        t += 1000u;
        make_edges(600u, 0, 0, 0, 600u, t * 40u, edges);
        ak_esc_dshot_on_edges(&mbox, t, edges, RIG_CAPTURE_HZ, NULL, NULL);
    }
    CHECK(mbox.cmd_dropped == 24u && mbox.dropped_bad_seq == 24u,
          "expected 24 dropped rejects, got %u/%u", (unsigned)mbox.cmd_dropped,
          (unsigned)mbox.dropped_bad_seq);
    const unsigned old_bad = esc.bad_frames;
    (void)ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.bad_frames == old_bad + 40u && esc.link_bad == 1u,
          "reject overflow lost bad-frame accounting: bad=%u link_bad=%u",
          (unsigned)(esc.bad_frames - old_bad), esc.link_bad);
}

/* --- STM32G431 and STM32G071 port contract verification ------------------ */

static void port_profiles(void)
{
    const ak_esc_port_profile_t *g431 =
        ak_esc_port_profile(AK_ESC_TARGET_STM32G431);
    const ak_esc_port_profile_t *g071 =
        ak_esc_port_profile(AK_ESC_TARGET_STM32G071);

    CHECK(g431 != NULL && g071 != NULL, "missing port profile");
    CHECK(ak_esc_port_valid(g431) && ak_esc_port_valid(g071),
          "port profile invalid");
    CHECK(ak_esc_port_profile((ak_esc_target_t)99) == NULL, "bad target");

    CHECK(g431->core == AK_ESC_CORE_CORTEX_M4 && g431->sysclk_hz == 170000000u &&
              g431->has_hw_idiv == 1u && g431->nvic.prio_bits == 4u &&
              g431->nvic.prigroup == 5u &&
              g431->periph.dshot_capture_hz >= 8000000u &&
              g431->periph.adc_trigger == AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME &&
              g431->periph.comp_blanking_tim1 == 1u &&
              g431->pwm.break_clears_moe == 1u &&
              g431->pwm.break_aoe_disabled == 1u &&
              g431->pwm.idle_safe_off == 1u &&
              ak_esc_port_deadtime_ns(g431->pwm.timer_clk_hz,
                                      g431->pwm.dtg_reg) == 400u,
          "G431 profile mismatch");
    CHECK(g071->core == AK_ESC_CORE_CORTEX_M0PLUS &&
              g071->sysclk_hz == 64000000u && g071->has_hw_idiv == 0u &&
              g071->nvic.prio_bits == 2u && g071->nvic.prigroup == 0u &&
              g071->periph.dshot_capture_hz >= 8000000u &&
              g071->periph.adc_trigger == AK_ESC_ADC_TRIG_TIM1_TRGO2_ON_TIME &&
              g071->periph.comp_blanking_tim1 == 1u &&
              g071->pwm.break_clears_moe == 1u &&
              g071->pwm.break_aoe_disabled == 1u &&
              g071->pwm.idle_safe_off == 1u &&
              ak_esc_port_deadtime_ns(g071->pwm.timer_clk_hz,
                                      g071->pwm.dtg_reg) == 406u,
          "G071 profile mismatch");

    /* TIM1_BDTR.DTG decoder across all four STM32 piecewise ranges. */
    CHECK(ak_esc_port_deadtime_ns(0u, 68u) == 0u, "zero clk deadtime");
    CHECK(ak_esc_port_deadtime_ns(170000000u, 0x7Fu) == 747u, "DTG range 0");
    CHECK(ak_esc_port_deadtime_ns(170000000u, 0x80u) == 752u, "DTG range 1 lo");
    CHECK(ak_esc_port_deadtime_ns(64000000u, 0x80u) == 2000u, "DTG range 1 64M");
    CHECK(ak_esc_port_deadtime_ns(170000000u, 0xC0u) == 1505u, "DTG range 2");
    CHECK(ak_esc_port_deadtime_ns(170000000u, 0xE0u) == 3011u, "DTG range 3");

    /* Negative contract checks: NVIC split, capture rate, TIM1 break/MOE/AOE,
     * dead-time/ARR consistency, ADC/COMP trigger alignment, timer clash. */
    ak_esc_port_profile_t bad = *g071;

    bad.nvic.dshot_prio = bad.nvic.fast_prio;
    CHECK(!ak_esc_port_valid(&bad), "allowed dshot == fast prio");

    bad = *g071;
    bad.nvic.prigroup = 1u;
    CHECK(!ak_esc_port_valid(&bad), "allowed non-zero M0+ prigroup");

    bad = *g431;
    bad.nvic.prigroup = 6u; /* only 1 preemption bit (0..1), bg_prio=3 invalid */
    CHECK(!ak_esc_port_valid(&bad), "allowed G431 prio exceeding prigroup");

    bad = *g431;
    bad.nvic.prigroup = 4u; /* only 1 sub bit (0..1), sub_tick=3 invalid */
    CHECK(!ak_esc_port_valid(&bad), "allowed G431 sub exceeding prigroup");

    bad = *g431;
    bad.periph.dshot_capture_hz = 4000000u;
    CHECK(!ak_esc_port_valid(&bad), "allowed coarse dshot timer");

    bad = *g431;
    bad.pwm.hw_break_required = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed missing hw break");

    bad = *g431;
    bad.pwm.break_clears_moe = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed break without MOE clear");

    bad = *g431;
    bad.pwm.break_aoe_disabled = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed AOE auto re-enable after break");

    bad = *g071;
    bad.pwm.idle_safe_off = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed unsafe idle state");

    bad = *g071;
    bad.pwm.iwdg_required = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed missing IWDG");

    bad = *g431;
    bad.pwm.dtg_reg = 40u; /* mismatches 400 ns */
    CHECK(!ak_esc_port_valid(&bad), "allowed DTG/deadtime mismatch");

    bad = *g431;
    bad.pwm.deadtime_ns = 100u;
    bad.pwm.dtg_reg = 17u;
    CHECK(!ak_esc_port_valid(&bad), "allowed deadtime < 150 ns");

    bad = *g071;
    bad.pwm.deadtime_ns = 3000u;
    bad.pwm.dtg_reg = 0xA0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed deadtime > 2000 ns");

    bad = *g431;
    bad.pwm.arr = 1500u; /* wrong center-aligned ARR */
    CHECK(!ak_esc_port_valid(&bad), "allowed ARR/frequency mismatch");

    bad = *g431;
    bad.pwm.timer_clk_hz = 200000000u;
    CHECK(!ak_esc_port_valid(&bad), "allowed timer_clk > sysclk");

    bad = *g431;
    bad.periph.adc_trigger = AK_ESC_ADC_TRIG_NONE;
    CHECK(!ak_esc_port_valid(&bad), "allowed missing ADC trigger alignment");

    bad = *g071;
    bad.periph.comp_blanking_tim1 = 0u;
    CHECK(!ak_esc_port_valid(&bad), "allowed missing COMP TIM1 blanking");

    bad = *g071;
    bad.periph.dshot_timer = bad.periph.pwm_timer;
    CHECK(!ak_esc_port_valid(&bad), "allowed timer collision");

    CHECK(!ak_esc_port_valid(NULL), "null profile");
}

int main(void)
{
    preemption_and_torn_reads();
    link_and_timeout_parity();
    bidir_transitions_with_motor();
    hw_fault_flushes_prefault_zero_frames();
    port_profiles();
    return check_result("test_mailbox");
}
