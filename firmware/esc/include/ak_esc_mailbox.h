/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_MAILBOX_H
#define AK_ESC_MAILBOX_H

#include <stdint.h>

#include "ak_esc.h"

/*
 * Lock-free Single-Producer Single-Consumer (SPSC) priority-split mailbox.
 *
 * Splits the ESC into two non-blocking interrupt priority domains so DShot
 * edge decoding and bidirectional reply encoding never delay commutation:
 *
 * - DShot domain (lower IRQ priority, e.g. DMA / input capture):
 *   calls ak_esc_dshot_on_edges() to decode/parse frames, enqueue command
 *   items into the SPSC ring buffer, read the latest consistent telemetry
 *   snapshot, and fire dshot_reply() inside the ~30 us turnaround gap.
 *
 * - Fast / commutation domain (higher IRQ priority: Fault/Break > COMP/Timer >
 *   Sense > Tick, sharing serialization over ak_esc_t):
 *   calls ak_esc_poll_mailbox() to drain queued DShot frames into ak_esc_t and
 *   publishes updated telemetry snapshots via ak_esc_mailbox_publish_telem().
 */

#define AK_ESC_MBOX_CMD_CAP 16u /* must remain a power of two */
#define AK_ESC_MBOX_CMD_MASK (AK_ESC_MBOX_CMD_CAP - 1u)

typedef struct {
    uint32_t frame_us;
    uint32_t fault_seq; /* hw_fault_seq snapshot when DShot produced slot */
    uint16_t value;
    uint8_t telemetry;
    uint8_t valid;
} ak_esc_mbox_cmd_t;

typedef struct {
    uint32_t revolution_us; /* sum of 6 sectors when running, else 0 */
    uint32_t bus_mv;
    int32_t phase_ma;
    int16_t temp_c;
    uint8_t edt;
    uint8_t have_sense;
    uint8_t bidirectional;
    uint8_t running;
    uint8_t status_events; /* AK_ESC_DIAG_LOCK_* / active alert bits */
} ak_esc_telem_snapshot_t;

typedef void (*ak_esc_dshot_reply_fn)(void *ctx, uint32_t levels,
                                      uint32_t bit_hz);

typedef struct {
    /* DShot (low priority) -> Fast (high priority) SPSC command ring */
    ak_esc_mbox_cmd_t cmd_ring[AK_ESC_MBOX_CMD_CAP];
    volatile uint32_t cmd_head;        /* written only by DShot producer */
    volatile uint32_t cmd_tail;        /* written only by Fast consumer */
    volatile uint32_t cmd_dropped;     /* written only by DShot producer */
    volatile uint32_t dropped_bad_seq; /* rejected frames lost to full ring */
    uint32_t dropped_bad_ack;          /* written only by Fast consumer */

    /* Fast (high priority) -> DShot (low priority) SPSC telemetry seqlock */
    volatile uint32_t telem_seq; /* odd while Fast producer is writing */
    ak_esc_telem_snapshot_t telem;

    /* Break / hardware trip (optional highest-priority) -> Fast domain */
    volatile uint32_t hw_fault_seq; /* written only by Break / fault ISR */
    uint32_t hw_fault_ack;          /* written only by Fast consumer */

    /* DShot-domain exclusive state */
    uint32_t reply_count;
    uint8_t bidirectional;
} ak_esc_mailbox_t;

/* Initialize mailbox and seed telemetry snapshot from `esc` (if non-null). */
void ak_esc_mailbox_init(ak_esc_mailbox_t *mbox, const ak_esc_t *esc);

/* DShot producer -> Fast consumer primitives. */
int ak_esc_mailbox_push_cmd(ak_esc_mailbox_t *mbox, uint32_t frame_us,
                            const ak_esc_frame_t *frame, int valid);
int ak_esc_mailbox_pop_cmd(ak_esc_mailbox_t *mbox, ak_esc_mbox_cmd_t *out);

/* Fast producer -> DShot consumer telemetry seqlock primitives. */
void ak_esc_mailbox_publish_telem(const ak_esc_t *esc,
                                  ak_esc_mailbox_t *mbox);
void ak_esc_mailbox_read_telem(const ak_esc_mailbox_t *mbox,
                               ak_esc_telem_snapshot_t *out);

/* Select the 12-bit DShot reply value (eRPM or EDT) from a snapshot. */
uint16_t ak_esc_mailbox_reply_value(const ak_esc_telem_snapshot_t *snap,
                                    uint32_t reply_seq);

/* DShot priority-domain entry point: decodes edges, pushes command/reject to
 * the mailbox, and sends the bidirectional reply using the latest telemetry
 * snapshot. Returns the DShot rate (150/300/600) or 0 if invalid. */
unsigned ak_esc_dshot_on_edges(ak_esc_mailbox_t *mbox, uint32_t now_us,
                               const uint32_t *edges, uint32_t timer_hz,
                               ak_esc_dshot_reply_fn dshot_reply,
                               void *reply_ctx);

/* Signal a hardware break trip from a higher-priority fault ISR without
 * touching ak_esc_t directly. Consumed on the next ak_esc_poll_mailbox(). */
void ak_esc_mailbox_request_hw_fault(ak_esc_mailbox_t *mbox);

/* Fast priority-domain consumer: drains all pending mailbox commands (and any
 * pending hardware fault signal) into `esc` and publishes an updated telemetry
 * snapshot. Returns the number of command frames applied. */
unsigned ak_esc_poll_mailbox(ak_esc_t *esc, ak_esc_mailbox_t *mbox,
                             uint32_t now_us);

#endif /* AK_ESC_MAILBOX_H */
