/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_diag.h"

#include <limits.h>
#include <stddef.h>

static void sat_inc_u16(uint16_t *v)
{
    if (*v < UINT16_MAX) {
        (*v)++;
    }
}

static void sat_inc_u32(uint32_t *v)
{
    if (*v < UINT32_MAX) {
        (*v)++;
    }
}

static int32_t abs_ma(int32_t x)
{
    if (x == INT32_MIN) {
        return INT32_MAX;
    }
    return x < 0 ? -x : x;
}

void ak_esc_diag_init(ak_esc_diag_t *diag)
{
    if (diag == NULL) {
        return;
    }
    *diag = (ak_esc_diag_t){0};
}

void ak_esc_diag_reset_counters(ak_esc_diag_t *diag)
{
    if (diag == NULL) {
        return;
    }
    diag->desync_count = 0u;
    diag->stall_count = 0u;
    diag->overcurrent_count = 0u;
    diag->overtemp_count = 0u;
    diag->hw_trip_count = 0u;
    diag->uv_count = 0u;
    diag->ov_count = 0u;
    diag->brake_count = 0u;
    diag->signal_lost_count = 0u;
    diag->sense_lost_count = 0u;
    diag->dshot_ok_total = 0u;
    diag->dshot_err_total = 0u;
    diag->dshot_win_ok = 0u;
    diag->dshot_win_err = 0u;
    for (unsigned i = 0u; i < AK_ESC_DIAG_HISTORY_CAP; i++) {
        diag->history[i] = (ak_esc_fault_entry_t){0};
    }
    diag->hist_head = 0u;
    diag->hist_count = 0u;
    diag->last_fault = AK_ESC_DIAG_FAULT_NONE;
}

void ak_esc_diag_cal_reset(ak_esc_diag_t *diag)
{
    if (diag == NULL) {
        return;
    }
    diag->cal_sum_ma = 0;
    diag->cal_offset_ma = 0;
    diag->cal_samples = 0u;
    diag->cal_state = AK_ESC_DIAG_CAL_IDLE;
}

int32_t ak_esc_diag_max_curr_offset_ma(int32_t current_limit_ma)
{
    int32_t scaled;

    if (current_limit_ma <= 0) {
        return 0;
    }
    scaled = current_limit_ma >> 3;
    return scaled < AK_ESC_DIAG_CURR_OFFSET_CAP_MA
               ? scaled
               : AK_ESC_DIAG_CURR_OFFSET_CAP_MA;
}

uint8_t ak_esc_diag_cal_sample(ak_esc_diag_t *diag, int32_t phase_ma,
                               int32_t current_limit_ma)
{
    int32_t clamped;

    if (diag == NULL) {
        return AK_ESC_DIAG_CAL_FAIL;
    }
    if (diag->cal_state != AK_ESC_DIAG_CAL_IDLE) {
        return diag->cal_state;
    }
    /* Clamp per-sample contribution so 16 extreme readings cannot overflow
     * int32_t cal_sum_ma (INT32_MAX / 16 = 134,217,727 mA). */
    clamped = phase_ma;
    if (clamped > 1000000) {
        clamped = 1000000;
    } else if (clamped < -1000000) {
        clamped = -1000000;
    }
    diag->cal_sum_ma += clamped;
    diag->cal_samples++;
    if (diag->cal_samples >= AK_ESC_DIAG_CURR_CAL_SAMPLES) {
        const int32_t mean = diag->cal_sum_ma / (int32_t)AK_ESC_DIAG_CURR_CAL_SAMPLES;
        const int32_t limit = ak_esc_diag_max_curr_offset_ma(current_limit_ma);

        diag->cal_offset_ma = mean;
        diag->cal_state = abs_ma(mean) <= limit ? AK_ESC_DIAG_CAL_PASS
                                                : AK_ESC_DIAG_CAL_FAIL;
    }
    return diag->cal_state;
}

void ak_esc_diag_set_hw_fault_active(ak_esc_diag_t *diag, int active)
{
    if (diag == NULL) {
        return;
    }
    diag->hw_fault_asserted = active ? 1u : 0u;
    if (active) {
        diag->lock_flags |= AK_ESC_DIAG_LOCK_HW_FAULT;
    } else {
        diag->lock_flags &= (uint8_t)~AK_ESC_DIAG_LOCK_HW_FAULT;
    }
}

uint8_t ak_esc_diag_eval_prearm(ak_esc_diag_t *diag,
                                const ak_esc_diag_limits_t *lim,
                                const ak_esc_sense_t *sense, int sense_fresh,
                                int link_bad, int config_faulted)
{
    uint8_t flags = AK_ESC_DIAG_LOCK_NONE;

    if (diag == NULL || lim == NULL) {
        return AK_ESC_DIAG_LOCK_CONFIG;
    }
    if (config_faulted) {
        flags |= AK_ESC_DIAG_LOCK_CONFIG;
    }
    if (diag->hw_fault_asserted != 0u) {
        flags |= AK_ESC_DIAG_LOCK_HW_FAULT;
    }
    if (link_bad) {
        flags |= AK_ESC_DIAG_LOCK_LINK_BAD;
    }
    if (!sense_fresh || sense == NULL) {
        flags |= AK_ESC_DIAG_LOCK_NO_SENSE;
    } else {
        const int32_t max_off =
            ak_esc_diag_max_curr_offset_ma(lim->current_limit_ma);

        if (sense->bus_mv < lim->undervoltage_mv) {
            flags |= AK_ESC_DIAG_LOCK_UNDERVOLTAGE;
        }
        if (sense->bus_mv > lim->overvoltage_mv) {
            flags |= AK_ESC_DIAG_LOCK_OVERVOLTAGE;
        }
        if (sense->temp_c < AK_ESC_DIAG_TEMP_MIN_C ||
            sense->temp_c > AK_ESC_DIAG_TEMP_MAX_C ||
            sense->temp_c >= lim->overtemp_clear_c) {
            flags |= AK_ESC_DIAG_LOCK_TEMP_RANGE;
        }
        if (diag->cal_state == AK_ESC_DIAG_CAL_FAIL ||
            abs_ma(sense->phase_ma) > max_off) {
            flags |= AK_ESC_DIAG_LOCK_CURR_OFFSET;
        }
    }
    diag->lock_flags = flags;
    return flags;
}

void ak_esc_diag_record_fault(ak_esc_diag_t *diag, uint32_t timestamp_us,
                              uint8_t fault, uint8_t state)
{
    if (diag == NULL || fault == AK_ESC_DIAG_FAULT_NONE) {
        return;
    }
    diag->history[diag->hist_head] = (ak_esc_fault_entry_t){
        .timestamp_us = timestamp_us,
        .fault = fault,
        .state = state,
        .reserved = 0u,
    };
    diag->hist_head =
        (uint8_t)((diag->hist_head + 1u) & AK_ESC_DIAG_HISTORY_MASK);
    if (diag->hist_count < AK_ESC_DIAG_HISTORY_CAP) {
        diag->hist_count++;
    }
    diag->last_fault = fault;

    switch (fault) {
    case AK_ESC_DIAG_FAULT_SIGNAL_LOST:
        sat_inc_u16(&diag->signal_lost_count);
        break;
    case AK_ESC_DIAG_FAULT_UNDERVOLTAGE:
        sat_inc_u16(&diag->uv_count);
        break;
    case AK_ESC_DIAG_FAULT_OVERCURRENT:
        sat_inc_u16(&diag->overcurrent_count);
        break;
    case AK_ESC_DIAG_FAULT_OVERTEMPERATURE:
        sat_inc_u16(&diag->overtemp_count);
        break;
    case AK_ESC_DIAG_FAULT_DESYNC:
        sat_inc_u16(&diag->desync_count);
        break;
    case AK_ESC_DIAG_FAULT_START:
        sat_inc_u16(&diag->stall_count);
        break;
    case AK_ESC_DIAG_FAULT_SENSE_LOST:
        sat_inc_u16(&diag->sense_lost_count);
        break;
    case AK_ESC_DIAG_FAULT_HARDWARE:
        sat_inc_u16(&diag->hw_trip_count);
        break;
    case AK_ESC_DIAG_FAULT_BRAKING:
        sat_inc_u16(&diag->brake_count);
        break;
    case AK_ESC_DIAG_FAULT_OVERVOLTAGE:
        sat_inc_u16(&diag->ov_count);
        break;
    case AK_ESC_DIAG_FAULT_CONFIG:
        diag->lock_flags |= AK_ESC_DIAG_LOCK_CONFIG;
        break;
    default:
        break;
    }
}

void ak_esc_diag_record_stall(ak_esc_diag_t *diag)
{
    if (diag == NULL) {
        return;
    }
    sat_inc_u16(&diag->stall_count);
}

void ak_esc_diag_record_dshot(ak_esc_diag_t *diag, int good)
{
    if (diag == NULL) {
        return;
    }
    if (good) {
        sat_inc_u32(&diag->dshot_ok_total);
        diag->dshot_win_ok++;
    } else {
        sat_inc_u32(&diag->dshot_err_total);
        diag->dshot_win_err++;
    }
    if ((uint32_t)diag->dshot_win_ok + (uint32_t)diag->dshot_win_err >=
        AK_ESC_DIAG_DSHOT_WIN_CAP) {
        diag->dshot_win_ok >>= 1;
        diag->dshot_win_err >>= 1;
    }
}

int32_t ak_esc_diag_dshot_err_per_10k(const ak_esc_diag_t *diag)
{
    uint32_t total;

    if (diag == NULL) {
        return -1;
    }
    total = (uint32_t)diag->dshot_win_ok + (uint32_t)diag->dshot_win_err;
    if (total == 0u) {
        return -1;
    }
    return (int32_t)(((uint32_t)diag->dshot_win_err * 10000u) / total);
}

int ak_esc_diag_get_history(const ak_esc_diag_t *diag, unsigned age_idx,
                            ak_esc_fault_entry_t *out)
{
    uint8_t idx;

    if (diag == NULL || out == NULL || age_idx >= diag->hist_count) {
        return 0;
    }
    idx = (uint8_t)((diag->hist_head - 1u - age_idx) & AK_ESC_DIAG_HISTORY_MASK);
    *out = diag->history[idx];
    return 1;
}

uint16_t ak_esc_diag_edt_value(const ak_esc_edt_frame_in_t *in,
                               uint32_t reply_seq)
{
    if (in == NULL) {
        return AK_ESC_REPLY_STOPPED;
    }
    if (in->edt) {
        const uint32_t slot = reply_seq & 63u;

        /* Fixed 16-slot cadence keeps T/V/I/status unstarved; active lockouts
         * or alerts also promote STATE_EVENTS on (slot & 7) == 4. */
        if (slot == 48u || (in->status_events != 0u && (slot & 7u) == 4u)) {
            return ak_esc_dshot_edt_state_events(in->status_events);
        }
        if (in->have_sense) {
            if (slot == 0u) {
                return ak_esc_dshot_edt_temperature(in->temp_c);
            }
            if (slot == 16u) {
                return ak_esc_dshot_edt_voltage(in->bus_mv);
            }
            if (slot == 32u) {
                return ak_esc_dshot_edt_current(in->phase_ma_abs);
            }
        }
    }
    return ak_esc_dshot_erpm_value(in->running ? in->revolution_us : 0u);
}
