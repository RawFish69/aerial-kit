/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_DIAG_H
#define AK_ESC_DIAG_H

#include <stdint.h>

#include "ak_esc_dshot.h"
#include "ak_esc_hal.h"

/*
 * Freestanding power-on diagnostics, saturating fault-history counters,
 * zero-current offset calibration check, DShot CRC error-rate tracking, and
 * unified Extended DShot Telemetry (EDT) scheduling.
 *
 * No heap allocation and no libc/CMSIS dependencies.
 */

#define AK_ESC_DIAG_HISTORY_CAP 8u /* must remain a power of two */
#define AK_ESC_DIAG_HISTORY_MASK (AK_ESC_DIAG_HISTORY_CAP - 1u)
#define AK_ESC_DIAG_TEMP_MIN_C (-40)
#define AK_ESC_DIAG_TEMP_MAX_C 150
#define AK_ESC_DIAG_CURR_OFFSET_CAP_MA 2000
#define AK_ESC_DIAG_CURR_CAL_SAMPLES 16u
#define AK_ESC_DIAG_DSHOT_WIN_CAP 1024u

/* Pre-arm lockout / EDT STATE_EVENTS status bitmask. */
#define AK_ESC_DIAG_LOCK_NONE 0x00u
#define AK_ESC_DIAG_LOCK_NO_SENSE (1u << 0)
#define AK_ESC_DIAG_LOCK_UNDERVOLTAGE (1u << 1)
#define AK_ESC_DIAG_LOCK_OVERVOLTAGE (1u << 2)
#define AK_ESC_DIAG_LOCK_TEMP_RANGE (1u << 3)
#define AK_ESC_DIAG_LOCK_CURR_OFFSET (1u << 4)
#define AK_ESC_DIAG_LOCK_HW_FAULT (1u << 5)
#define AK_ESC_DIAG_LOCK_LINK_BAD (1u << 6)
#define AK_ESC_DIAG_LOCK_CONFIG (1u << 7)

/* Zero-current calibration states. */
#define AK_ESC_DIAG_CAL_IDLE 0u
#define AK_ESC_DIAG_CAL_PASS 1u
#define AK_ESC_DIAG_CAL_FAIL 2u

/* Mirror of ak_esc_fault_t values used for fault-counter bucketing (avoids
 * circular header include between ak_esc.h and ak_esc_diag.h). */
typedef enum {
    AK_ESC_DIAG_FAULT_NONE = 0,
    AK_ESC_DIAG_FAULT_SIGNAL_LOST = 1,
    AK_ESC_DIAG_FAULT_UNDERVOLTAGE = 2,
    AK_ESC_DIAG_FAULT_OVERCURRENT = 3,
    AK_ESC_DIAG_FAULT_OVERTEMPERATURE = 4,
    AK_ESC_DIAG_FAULT_DESYNC = 5,
    AK_ESC_DIAG_FAULT_START = 6,
    AK_ESC_DIAG_FAULT_SENSE_LOST = 7,
    AK_ESC_DIAG_FAULT_HARDWARE = 8,
    AK_ESC_DIAG_FAULT_CONFIG = 9,
    AK_ESC_DIAG_FAULT_BRAKING = 10,
    AK_ESC_DIAG_FAULT_OVERVOLTAGE = 11
} ak_esc_diag_fault_t;

typedef struct {
    uint32_t undervoltage_mv;
    uint32_t overvoltage_mv;
    int32_t current_limit_ma;
    int16_t overtemp_clear_c;
} ak_esc_diag_limits_t;

typedef struct {
    uint32_t timestamp_us;
    uint8_t fault;
    uint8_t state;
    uint16_t reserved;
} ak_esc_fault_entry_t;

typedef struct {
    /* Saturating fault counters (never wrap past UINT16_MAX). */
    uint16_t desync_count;
    uint16_t stall_count;
    uint16_t overcurrent_count;
    uint16_t overtemp_count;
    uint16_t hw_trip_count;
    uint16_t uv_count;
    uint16_t ov_count;
    uint16_t brake_count;
    uint16_t signal_lost_count;
    uint16_t sense_lost_count;

    /* DShot CRC error rate tracking (monotonic totals + halving window). */
    uint32_t dshot_ok_total;
    uint32_t dshot_err_total;
    uint16_t dshot_win_ok;
    uint16_t dshot_win_err;

    /* Zero-current offset calibration state (preserved on counter reset). */
    int32_t cal_sum_ma;
    int32_t cal_offset_ma;
    uint8_t cal_samples;
    uint8_t cal_state;         /* AK_ESC_DIAG_CAL_* */
    uint8_t hw_fault_asserted; /* live external break/hardware lockout */
    uint8_t lock_flags;        /* latest AK_ESC_DIAG_LOCK_* bitmask */

    /* Fault-history ring buffer (newest overwrites oldest). */
    ak_esc_fault_entry_t history[AK_ESC_DIAG_HISTORY_CAP];
    uint8_t hist_head;
    uint8_t hist_count;
    uint8_t last_fault;
    uint8_t reserved;
} ak_esc_diag_t;

typedef struct {
    uint32_t revolution_us;
    uint32_t bus_mv;
    uint32_t phase_ma_abs;
    int16_t temp_c;
    uint8_t edt;
    uint8_t have_sense;
    uint8_t running;
    uint8_t status_events;
} ak_esc_edt_frame_in_t;

/* Initialize diagnostic state to clean zeros. */
void ak_esc_diag_init(ak_esc_diag_t *diag);

/* Clear fault counters, history ring, and DShot CRC statistics while
 * preserving zero-current calibration verdict and live lockout flags. */
void ak_esc_diag_reset_counters(ak_esc_diag_t *diag);

/* Reset zero-current offset calibration back to AK_ESC_DIAG_CAL_IDLE. */
void ak_esc_diag_cal_reset(ak_esc_diag_t *diag);

/* Maximum allowed stopped zero-current offset error for a given current limit:
 * min(AK_ESC_DIAG_CURR_OFFSET_CAP_MA, current_limit_ma / 8). */
int32_t ak_esc_diag_max_curr_offset_ma(int32_t current_limit_ma);

/* Feed one stopped zero-current calibration sample. After
 * AK_ESC_DIAG_CURR_CAL_SAMPLES samples, latches CAL_PASS or CAL_FAIL. */
uint8_t ak_esc_diag_cal_sample(ak_esc_diag_t *diag, int32_t phase_ma,
                               int32_t current_limit_ma);

/* Set or clear the live external hardware break lockout flag. */
void ak_esc_diag_set_hw_fault_active(ak_esc_diag_t *diag, int active);

/* Evaluate all pre-arm lockouts, update diag->lock_flags, and return it. */
uint8_t ak_esc_diag_eval_prearm(ak_esc_diag_t *diag,
                                const ak_esc_diag_limits_t *lim,
                                const ak_esc_sense_t *sense, int sense_fresh,
                                int link_bad, int config_faulted);

/* Log one fault event into history ring and increment matching counter. */
void ak_esc_diag_record_fault(ak_esc_diag_t *diag, uint32_t timestamp_us,
                              uint8_t fault, uint8_t state);

/* Increment saturating stall counter without logging a latched trip. */
void ak_esc_diag_record_stall(ak_esc_diag_t *diag);

/* Record one DShot frame decode verdict (1 = good, 0 = rejected/CRC error). */
void ak_esc_diag_record_dshot(ak_esc_diag_t *diag, int good);

/* Windowed DShot CRC error rate in basis points (0..10000), or -1 if empty. */
int32_t ak_esc_diag_dshot_err_per_10k(const ak_esc_diag_t *diag);

/* Read fault history entry by recency (0 = newest). Returns 1 if present. */
int ak_esc_diag_get_history(const ak_esc_diag_t *diag, unsigned age_idx,
                            ak_esc_fault_entry_t *out);

/* Unified EDT reply scheduler shared by single-priority and mailbox paths:
 *   slot  0: temperature (when have_sense)
 *   slot 16: voltage     (when have_sense)
 *   slot 32: current     (when have_sense)
 *   slot 48: STATE_EVENTS (always when edt enabled)
 *   slots 4,12,20,28,36,44,52,60: promoted STATE_EVENTS if status_events != 0
 *   all other slots: eRPM (0x0FFF when stopped). */
uint16_t ak_esc_diag_edt_value(const ak_esc_edt_frame_in_t *in,
                               uint32_t reply_seq);

#endif /* AK_ESC_DIAG_H */
