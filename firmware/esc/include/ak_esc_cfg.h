/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_CFG_H
#define AK_ESC_CFG_H

#include <stddef.h>
#include <stdint.h>

#include "ak_esc.h"

/*
 * Freestanding, CRC-32-protected persistent ESC configuration contract.
 *
 * Canonical storage/wire format is 104 bytes, little-endian, naturally aligned
 * with zero implicit padding and an explicit reserved byte that must be zero.
 * IEEE 802.3 CRC-32 (polynomial 0xEDB88320) covers bytes [0..99].
 *
 * No heap allocation and no libc/CMSIS dependencies. Applying a config block
 * to a running ESC in priority-split mode must be followed by re-initializing
 * the mailbox while disarmed so bidirectional mode stays synchronized.
 */

#define AK_ESC_CFG_MAGIC 0x434B4145u /* "EAKC" in little-endian byte order */
#define AK_ESC_CFG_VERSION 1u
#define AK_ESC_CFG_BLOCK_SIZE 104u
#define AK_ESC_CFG_CRC_OFFSET 100u

/* Strict validation bounds for persistent settings blocks. */
#define AK_ESC_CFG_MIN_POLE_PAIRS 1u
#define AK_ESC_CFG_MAX_POLE_PAIRS 32u
#define AK_ESC_CFG_MAX_ADVANCE_DEG 25u
#define AK_ESC_CFG_MIN_HANDOVER_CROSSINGS 6u
#define AK_ESC_CFG_MAX_HANDOVER_CROSSINGS 64u
#define AK_ESC_CFG_MIN_ZC_SAMPLES 1u
#define AK_ESC_CFG_MAX_ZC_SAMPLES 16u

#define AK_ESC_CFG_MIN_ARM_MS 50u
#define AK_ESC_CFG_MAX_ARM_MS 5000u
#define AK_ESC_CFG_MIN_SIGNAL_TIMEOUT_MS 20u
#define AK_ESC_CFG_MAX_SIGNAL_TIMEOUT_MS 2000u
#define AK_ESC_CFG_MIN_SENSE_TIMEOUT_MS 5u
#define AK_ESC_CFG_MAX_SENSE_TIMEOUT_MS 500u
#define AK_ESC_CFG_MIN_BLANK_US 1u
#define AK_ESC_CFG_MAX_BLANK_US 200u

#define AK_ESC_CFG_MIN_ALIGN_MS 20u
#define AK_ESC_CFG_MAX_ALIGN_MS 2000u
#define AK_ESC_CFG_MIN_ALIGN_DUTY 100u
#define AK_ESC_CFG_MAX_ALIGN_DUTY (AK_ESC_DUTY_ONE / 4u)
#define AK_ESC_CFG_MIN_START_DUTY 200u
#define AK_ESC_CFG_MAX_START_DUTY (AK_ESC_DUTY_ONE / 2u)
#define AK_ESC_CFG_MIN_START_TIMEOUT_MS 100u
#define AK_ESC_CFG_MAX_START_TIMEOUT_MS 10000u
#define AK_ESC_CFG_MIN_START_ERPM 100u
#define AK_ESC_CFG_MAX_START_ERPM 50000u
#define AK_ESC_CFG_MIN_START_ACCEL 1u
#define AK_ESC_CFG_MAX_START_ACCEL 500u
#define AK_ESC_CFG_MAX_START_END_ERPM 100000u
#define AK_ESC_CFG_MIN_LISTEN_ERPM 100u

#define AK_ESC_CFG_MIN_ERPM 100u
#define AK_ESC_CFG_MAX_MIN_ERPM 50000u
#define AK_ESC_CFG_MAX_ERPM 1000000u
#define AK_ESC_CFG_MIN_DUTY 100u
#define AK_ESC_CFG_MIN_DUTY_RATE 1u
#define AK_ESC_CFG_MAX_DUTY_RATE 2000u
#define AK_ESC_CFG_MIN_RESTART_DELAY_MS 50u
#define AK_ESC_CFG_MAX_RESTART_DELAY_MS 5000u
#define AK_ESC_CFG_MAX_RESTARTS 10u

#define AK_ESC_CFG_MIN_UV_MV 2500u
#define AK_ESC_CFG_MAX_UV_MV 60000u
#define AK_ESC_CFG_MAX_OV_MV 65000u
#define AK_ESC_CFG_MIN_BRAKE_OV_MARGIN_MV 50u
#define AK_ESC_CFG_MAX_BRAKE_OV_MARGIN_MV 5000u
#define AK_ESC_CFG_MIN_UV_MS 1u
#define AK_ESC_CFG_MAX_UV_MS 5000u
#define AK_ESC_CFG_MIN_BRAKE_FAULT_MS 10u
#define AK_ESC_CFG_MAX_BRAKE_FAULT_MS 5000u
#define AK_ESC_CFG_MIN_CURRENT_LIMIT_MA 100
#define AK_ESC_CFG_MAX_CURRENT_LIMIT_MA 250000
#define AK_ESC_CFG_MIN_BRAKE_LIMIT_MA 100
#define AK_ESC_CFG_MAX_OVERCURRENT_MA 300000
#define AK_ESC_CFG_MIN_OVERTEMP_C 40
#define AK_ESC_CFG_MAX_OVERTEMP_C 150
#define AK_ESC_CFG_MIN_OVERTEMP_CLEAR_C 20
#define AK_ESC_CFG_MAX_OVERTEMP_CLEAR_C 140

typedef enum {
    AK_ESC_CFG_OK = 0,
    AK_ESC_CFG_ERR_NULL,
    AK_ESC_CFG_ERR_SIZE,
    AK_ESC_CFG_ERR_MAGIC,
    AK_ESC_CFG_ERR_VERSION,
    AK_ESC_CFG_ERR_LENGTH,
    AK_ESC_CFG_ERR_CRC,
    AK_ESC_CFG_ERR_RESERVED,
    AK_ESC_CFG_ERR_RANGE,
    AK_ESC_CFG_ERR_BUSY /* refused while armed, spinning, or faulted */
} ak_esc_cfg_status_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t length;

    uint8_t pole_pairs;
    uint8_t direction;          /* ak_esc_dir_t */
    uint8_t dshot_mode;         /* ak_esc_dshot_mode_t */
    uint8_t edt_enabled;        /* 0 or 1 (requires bidirectional dshot_mode) */
    uint8_t brake_mode;         /* ak_esc_brake_mode_t */
    uint8_t advance_deg;        /* 0..25 electrical degrees */
    uint8_t handover_crossings; /* 6..64 consecutive crossings */
    uint8_t zc_samples;         /* 1..16 consecutive samples */

    uint16_t arm_ms;
    uint16_t signal_timeout_ms;
    uint16_t sense_timeout_ms;
    uint16_t blank_min_us;
    uint16_t align_ms;
    uint16_t align_duty;
    uint16_t start_duty;
    uint16_t start_timeout_ms;

    uint32_t start_erpm;
    uint32_t start_accel_erpm_per_ms;
    uint32_t start_end_erpm;
    uint32_t listen_erpm;
    uint32_t min_erpm;
    uint32_t max_erpm;

    uint16_t min_duty;
    uint16_t max_duty;
    uint16_t duty_up_per_ms;
    uint16_t duty_down_per_ms;
    uint16_t restart_delay_ms;
    uint8_t max_restarts;
    uint8_t reserved0; /* must be 0 */

    uint32_t undervoltage_mv;
    uint32_t overvoltage_mv;
    uint32_t brake_ov_margin_mv;
    uint16_t undervoltage_ms;
    uint16_t brake_fault_ms;
    int32_t current_limit_ma;
    int32_t brake_limit_ma;
    int32_t overcurrent_ma;
    int16_t overtemp_c;
    int16_t overtemp_clear_c;

    uint32_t crc32;
} ak_esc_cfg_block_t;

_Static_assert(sizeof(ak_esc_cfg_block_t) == AK_ESC_CFG_BLOCK_SIZE,
               "ak_esc_cfg_block_t layout must match canonical wire size");

/* IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320). */
uint32_t ak_esc_cfg_crc32(const uint8_t *data, size_t len);

/* Populate deterministic defaults with valid header and computed CRC-32. */
void ak_esc_cfg_defaults(ak_esc_cfg_block_t *blk);

/* Validate reserved byte and all parameter bounds (ignores header and CRC). */
ak_esc_cfg_status_t ak_esc_cfg_validate_fields(const ak_esc_cfg_block_t *blk);

/* Validate fields, then stamp magic/version/length and recompute CRC-32.
 * Leaves `blk` unchanged if validation fails. */
ak_esc_cfg_status_t ak_esc_cfg_seal(ak_esc_cfg_block_t *blk);

/* Validate header, canonical CRC-32, reserved byte, and all bounds. */
ak_esc_cfg_status_t ak_esc_cfg_validate(const ak_esc_cfg_block_t *blk);

/* Validate `blk` fields and encode canonical little-endian bytes with CRC-32. */
ak_esc_cfg_status_t ak_esc_cfg_encode(const ak_esc_cfg_block_t *blk,
                                      uint8_t *buf, size_t cap,
                                      size_t *out_len);

/* Decode and strictly validate canonical little-endian bytes. Leaves `*out`
 * untouched unless AK_ESC_CFG_OK is returned. */
ak_esc_cfg_status_t ak_esc_cfg_decode(const uint8_t *buf, size_t len,
                                      ak_esc_cfg_block_t *out);

/* Convert a validated config block to runtime `ak_esc_config_t`. */
void ak_esc_cfg_to_runtime(const ak_esc_cfg_block_t *blk, ak_esc_config_t *cfg);

/* Validate `blk` and apply it to `esc` only when disarmed, zero-throttle, and
 * bridge-off. Leaves `esc` unchanged on any error. */
ak_esc_cfg_status_t ak_esc_apply_cfg_block(ak_esc_t *esc,
                                           const ak_esc_cfg_block_t *blk);

#endif /* AK_ESC_CFG_H */
