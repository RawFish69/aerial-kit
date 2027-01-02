/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_mailbox.h"

#include <stddef.h>

static uint32_t mbox_load_u32(const volatile uint32_t *p)
{
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static void mbox_store_u32(volatile uint32_t *p, uint32_t v)
{
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}

static void mbox_fence(void)
{
    __atomic_thread_fence(__ATOMIC_ACQ_REL);
    __atomic_signal_fence(__ATOMIC_ACQ_REL);
}

static uint32_t magnitude_u32(int32_t x)
{
    if (x == INT32_MIN) {
        return (uint32_t)INT32_MAX + 1u;
    }
    return x < 0 ? (uint32_t)(-x) : (uint32_t)x;
}

void ak_esc_mailbox_init(ak_esc_mailbox_t *mbox, const ak_esc_t *esc)
{
    if (mbox == NULL) {
        return;
    }
    *mbox = (ak_esc_mailbox_t){0};
    if (esc != NULL) {
        mbox->bidirectional = (uint8_t)(esc->cfg.bidirectional != 0);
        ak_esc_mailbox_publish_telem(esc, mbox);
    }
}

static int push_cmd_epoch(ak_esc_mailbox_t *mbox, uint32_t frame_us,
                          uint32_t fault_seq, const ak_esc_frame_t *frame,
                          int valid)
{
    const uint32_t head = mbox->cmd_head;
    const uint32_t tail = mbox_load_u32(&mbox->cmd_tail);

    if ((uint32_t)(head - tail) >= AK_ESC_MBOX_CMD_CAP) {
        mbox_store_u32(&mbox->cmd_dropped, mbox->cmd_dropped + 1u);
        if (!valid) {
            mbox_store_u32(&mbox->dropped_bad_seq,
                           mbox->dropped_bad_seq + 1u);
        }
        return 0;
    }
    mbox->cmd_ring[head & AK_ESC_MBOX_CMD_MASK] = (ak_esc_mbox_cmd_t){
        .frame_us = frame_us,
        .fault_seq = fault_seq,
        .value = (valid && frame != NULL) ? frame->value : 0u,
        .telemetry = (valid && frame != NULL) ? frame->telemetry : 0u,
        .valid = valid ? 1u : 0u,
    };
    mbox_store_u32(&mbox->cmd_head, head + 1u);
    return 1;
}

int ak_esc_mailbox_push_cmd(ak_esc_mailbox_t *mbox, uint32_t frame_us,
                            const ak_esc_frame_t *frame, int valid)
{
    return push_cmd_epoch(mbox, frame_us, mbox_load_u32(&mbox->hw_fault_seq),
                          frame, valid);
}

int ak_esc_mailbox_pop_cmd(ak_esc_mailbox_t *mbox, ak_esc_mbox_cmd_t *out)
{
    const uint32_t tail = mbox->cmd_tail;
    const uint32_t head = mbox_load_u32(&mbox->cmd_head);

    if (head == tail) {
        return 0;
    }
    *out = mbox->cmd_ring[tail & AK_ESC_MBOX_CMD_MASK];
    mbox_fence();
    mbox_store_u32(&mbox->cmd_tail, tail + 1u);
    return 1;
}

void ak_esc_mailbox_publish_telem(const ak_esc_t *esc, ak_esc_mailbox_t *mbox)
{
    uint32_t revolution = 0u;
    const uint32_t seq = mbox->telem_seq;

    if (esc->state == AK_ESC_RUN && esc->interval_count == 6u) {
        for (unsigned i = 0u; i < 6u; i++) {
            revolution += esc->interval_us[i];
        }
    }

    /* Odd sequence marks write-in-progress before touching snapshot fields. */
    mbox_store_u32(&mbox->telem_seq, seq + 1u);
    mbox_fence();
    mbox->telem = (ak_esc_telem_snapshot_t){
        .revolution_us = revolution,
        .bus_mv = esc->sense.bus_mv,
        .phase_ma = esc->sense.phase_ma,
        .temp_c = esc->sense.temp_c,
        .edt = esc->edt,
        .have_sense = esc->have_sense,
        .bidirectional = (uint8_t)(esc->cfg.bidirectional != 0),
        .running = esc->state == AK_ESC_RUN ? 1u : 0u,
        .status_events = ak_esc_status_events(esc),
    };
    mbox_fence();
    mbox_store_u32(&mbox->telem_seq, seq + 2u);
}

void ak_esc_mailbox_read_telem(const ak_esc_mailbox_t *mbox,
                               ak_esc_telem_snapshot_t *out)
{
    uint32_t s1, s2;

    for (;;) {
        s1 = mbox_load_u32(&mbox->telem_seq);
        if ((s1 & 1u) != 0u) {
            continue;
        }
        *out = mbox->telem;
        mbox_fence();
        s2 = mbox_load_u32(&mbox->telem_seq);
        if (s1 == s2) {
            return;
        }
    }
}

uint16_t ak_esc_mailbox_reply_value(const ak_esc_telem_snapshot_t *snap,
                                    uint32_t reply_seq)
{
    const ak_esc_edt_frame_in_t in = {
        .revolution_us = snap->revolution_us,
        .bus_mv = snap->bus_mv,
        .phase_ma_abs = magnitude_u32(snap->phase_ma),
        .temp_c = snap->temp_c,
        .edt = snap->edt,
        .have_sense = snap->have_sense,
        .running = snap->running,
        .status_events = snap->status_events,
    };

    return ak_esc_diag_edt_value(&in, reply_seq);
}

unsigned ak_esc_dshot_on_edges(ak_esc_mailbox_t *mbox, uint32_t now_us,
                               const uint32_t *edges, uint32_t timer_hz,
                               ak_esc_dshot_reply_fn dshot_reply,
                               void *reply_ctx)
{
    uint16_t word;
    ak_esc_frame_t frame;
    const uint32_t fault_seq = mbox_load_u32(&mbox->hw_fault_seq);
    const unsigned rate = ak_esc_dshot_decode_edges(edges, timer_hz, &word);
    const int valid = rate != 0u &&
                      ak_esc_dshot_parse(word, mbox->bidirectional, &frame);

    (void)push_cmd_epoch(mbox, now_us, fault_seq, &frame, valid);
    if (!valid) {
        return 0u;
    }
    if (mbox_load_u32(&mbox->hw_fault_seq) != fault_seq) {
        return 0u;
    }
    if (mbox->bidirectional && dshot_reply != NULL) {
        ak_esc_telem_snapshot_t snap;
        const uint32_t n = ++mbox->reply_count;
        uint16_t value;

        ak_esc_mailbox_read_telem(mbox, &snap);
        value = ak_esc_mailbox_reply_value(&snap, n);
        dshot_reply(reply_ctx, ak_esc_dshot_reply_levels(value), rate * 1250u);
    }
    return rate;
}

void ak_esc_mailbox_request_hw_fault(ak_esc_mailbox_t *mbox)
{
    const uint32_t seq = mbox_load_u32(&mbox->hw_fault_seq);

    mbox_store_u32(&mbox->hw_fault_seq, seq + 1u);
}

unsigned ak_esc_poll_mailbox(ak_esc_t *esc, ak_esc_mailbox_t *mbox,
                             uint32_t now_us)
{
    ak_esc_mbox_cmd_t cmd;
    unsigned processed = 0u;
    const uint32_t fault_seq = mbox_load_u32(&mbox->hw_fault_seq);
    int faulted = 0;

    if (fault_seq != mbox->hw_fault_ack) {
        const uint32_t head = mbox_load_u32(&mbox->cmd_head);

        mbox->hw_fault_ack = fault_seq;
        mbox->dropped_bad_ack = mbox_load_u32(&mbox->dropped_bad_seq);
        mbox_store_u32(&mbox->cmd_tail, head);
        ak_esc_on_hw_fault(esc);
        esc->now_us = now_us;
        ak_esc_mailbox_publish_telem(esc, mbox);
        return 0u;
    }
    while (ak_esc_mailbox_pop_cmd(mbox, &cmd)) {
        const uint32_t cur_fault_seq = mbox_load_u32(&mbox->hw_fault_seq);

        if (cur_fault_seq != mbox->hw_fault_ack) {
            const uint32_t head = mbox_load_u32(&mbox->cmd_head);

            mbox->hw_fault_ack = cur_fault_seq;
            mbox->dropped_bad_ack = mbox_load_u32(&mbox->dropped_bad_seq);
            mbox_store_u32(&mbox->cmd_tail, head);
            ak_esc_on_hw_fault(esc);
            faulted = 1;
            break;
        }
        /* Discard stale pre-fault slot committed after a break flush. */
        if (cmd.fault_seq != mbox->hw_fault_ack) {
            continue;
        }
        {
            const ak_esc_frame_t frame = {
                .value = cmd.value,
                .telemetry = cmd.telemetry,
            };

            ak_esc_apply_frame(esc, cmd.frame_us, &frame, cmd.valid);
            processed++;
        }
    }
    if (!faulted) {
        const uint32_t bad_seq = mbox_load_u32(&mbox->dropped_bad_seq);

        if (bad_seq != mbox->dropped_bad_ack) {
            uint32_t delta = bad_seq - mbox->dropped_bad_ack;

            mbox->dropped_bad_ack = bad_seq;
            if (delta > AK_ESC_MBOX_CMD_CAP * 2u) {
                delta = AK_ESC_MBOX_CMD_CAP * 2u;
            }
            while (delta-- > 0u) {
                ak_esc_apply_frame(esc, now_us, NULL, 0);
            }
        }
    }
    esc->now_us = now_us;
    ak_esc_mailbox_publish_telem(esc, mbox);
    return processed;
}
