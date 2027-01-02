/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_cfg.h"

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

uint32_t ak_esc_cfg_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    if (data == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (unsigned bit = 0u; bit < 8u; bit++) {
            const uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);

            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static void pack_body(const ak_esc_cfg_block_t *blk, uint8_t *buf)
{
    put_le32(&buf[0], AK_ESC_CFG_MAGIC);
    put_le16(&buf[4], AK_ESC_CFG_VERSION);
    put_le16(&buf[6], AK_ESC_CFG_BLOCK_SIZE);

    buf[8] = blk->pole_pairs;
    buf[9] = blk->direction;
    buf[10] = blk->dshot_mode;
    buf[11] = blk->edt_enabled;
    buf[12] = blk->brake_mode;
    buf[13] = blk->advance_deg;
    buf[14] = blk->handover_crossings;
    buf[15] = blk->zc_samples;

    put_le16(&buf[16], blk->arm_ms);
    put_le16(&buf[18], blk->signal_timeout_ms);
    put_le16(&buf[20], blk->sense_timeout_ms);
    put_le16(&buf[22], blk->blank_min_us);
    put_le16(&buf[24], blk->align_ms);
    put_le16(&buf[26], blk->align_duty);
    put_le16(&buf[28], blk->start_duty);
    put_le16(&buf[30], blk->start_timeout_ms);

    put_le32(&buf[32], blk->start_erpm);
    put_le32(&buf[36], blk->start_accel_erpm_per_ms);
    put_le32(&buf[40], blk->start_end_erpm);
    put_le32(&buf[44], blk->listen_erpm);
    put_le32(&buf[48], blk->min_erpm);
    put_le32(&buf[52], blk->max_erpm);

    put_le16(&buf[56], blk->min_duty);
    put_le16(&buf[58], blk->max_duty);
    put_le16(&buf[60], blk->duty_up_per_ms);
    put_le16(&buf[62], blk->duty_down_per_ms);
    put_le16(&buf[64], blk->restart_delay_ms);
    buf[66] = blk->max_restarts;
    buf[67] = blk->reserved0;

    put_le32(&buf[68], blk->undervoltage_mv);
    put_le32(&buf[72], blk->overvoltage_mv);
    put_le32(&buf[76], blk->brake_ov_margin_mv);
    put_le16(&buf[80], blk->undervoltage_ms);
    put_le16(&buf[82], blk->brake_fault_ms);
    put_le32(&buf[84], (uint32_t)blk->current_limit_ma);
    put_le32(&buf[88], (uint32_t)blk->brake_limit_ma);
    put_le32(&buf[92], (uint32_t)blk->overcurrent_ma);
    put_le16(&buf[96], (uint16_t)blk->overtemp_c);
    put_le16(&buf[98], (uint16_t)blk->overtemp_clear_c);
}

static void unpack_block(const uint8_t *buf, ak_esc_cfg_block_t *blk)
{
    blk->magic = get_le32(&buf[0]);
    blk->version = get_le16(&buf[4]);
    blk->length = get_le16(&buf[6]);

    blk->pole_pairs = buf[8];
    blk->direction = buf[9];
    blk->dshot_mode = buf[10];
    blk->edt_enabled = buf[11];
    blk->brake_mode = buf[12];
    blk->advance_deg = buf[13];
    blk->handover_crossings = buf[14];
    blk->zc_samples = buf[15];

    blk->arm_ms = get_le16(&buf[16]);
    blk->signal_timeout_ms = get_le16(&buf[18]);
    blk->sense_timeout_ms = get_le16(&buf[20]);
    blk->blank_min_us = get_le16(&buf[22]);
    blk->align_ms = get_le16(&buf[24]);
    blk->align_duty = get_le16(&buf[26]);
    blk->start_duty = get_le16(&buf[28]);
    blk->start_timeout_ms = get_le16(&buf[30]);

    blk->start_erpm = get_le32(&buf[32]);
    blk->start_accel_erpm_per_ms = get_le32(&buf[36]);
    blk->start_end_erpm = get_le32(&buf[40]);
    blk->listen_erpm = get_le32(&buf[44]);
    blk->min_erpm = get_le32(&buf[48]);
    blk->max_erpm = get_le32(&buf[52]);

    blk->min_duty = get_le16(&buf[56]);
    blk->max_duty = get_le16(&buf[58]);
    blk->duty_up_per_ms = get_le16(&buf[60]);
    blk->duty_down_per_ms = get_le16(&buf[62]);
    blk->restart_delay_ms = get_le16(&buf[64]);
    blk->max_restarts = buf[66];
    blk->reserved0 = buf[67];

    blk->undervoltage_mv = get_le32(&buf[68]);
    blk->overvoltage_mv = get_le32(&buf[72]);
    blk->brake_ov_margin_mv = get_le32(&buf[76]);
    blk->undervoltage_ms = get_le16(&buf[80]);
    blk->brake_fault_ms = get_le16(&buf[82]);
    blk->current_limit_ma = (int32_t)get_le32(&buf[84]);
    blk->brake_limit_ma = (int32_t)get_le32(&buf[88]);
    blk->overcurrent_ma = (int32_t)get_le32(&buf[92]);
    blk->overtemp_c = (int16_t)get_le16(&buf[96]);
    blk->overtemp_clear_c = (int16_t)get_le16(&buf[98]);
    blk->crc32 = get_le32(&buf[AK_ESC_CFG_CRC_OFFSET]);
}

ak_esc_cfg_status_t ak_esc_cfg_validate_fields(const ak_esc_cfg_block_t *blk)
{
    if (blk == NULL) {
        return AK_ESC_CFG_ERR_NULL;
    }
    if (blk->reserved0 != 0u) {
        return AK_ESC_CFG_ERR_RESERVED;
    }
    if (blk->pole_pairs < AK_ESC_CFG_MIN_POLE_PAIRS ||
        blk->pole_pairs > AK_ESC_CFG_MAX_POLE_PAIRS ||
        blk->direction > AK_ESC_DIR_REVERSED ||
        blk->dshot_mode > AK_ESC_DSHOT_MODE_BIDIR_AUTO ||
        blk->edt_enabled > 1u ||
        (blk->edt_enabled != 0u &&
         blk->dshot_mode < AK_ESC_DSHOT_MODE_BIDIR_300) ||
        blk->brake_mode > AK_ESC_BRAKE_DAMPED_LIGHT ||
        blk->advance_deg > AK_ESC_CFG_MAX_ADVANCE_DEG ||
        blk->handover_crossings < AK_ESC_CFG_MIN_HANDOVER_CROSSINGS ||
        blk->handover_crossings > AK_ESC_CFG_MAX_HANDOVER_CROSSINGS ||
        blk->zc_samples < AK_ESC_CFG_MIN_ZC_SAMPLES ||
        blk->zc_samples > AK_ESC_CFG_MAX_ZC_SAMPLES) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->arm_ms < AK_ESC_CFG_MIN_ARM_MS ||
        blk->arm_ms > AK_ESC_CFG_MAX_ARM_MS ||
        blk->signal_timeout_ms < AK_ESC_CFG_MIN_SIGNAL_TIMEOUT_MS ||
        blk->signal_timeout_ms > AK_ESC_CFG_MAX_SIGNAL_TIMEOUT_MS ||
        blk->sense_timeout_ms < AK_ESC_CFG_MIN_SENSE_TIMEOUT_MS ||
        blk->sense_timeout_ms > AK_ESC_CFG_MAX_SENSE_TIMEOUT_MS ||
        blk->blank_min_us < AK_ESC_CFG_MIN_BLANK_US ||
        blk->blank_min_us > AK_ESC_CFG_MAX_BLANK_US) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->align_ms < AK_ESC_CFG_MIN_ALIGN_MS ||
        blk->align_ms > AK_ESC_CFG_MAX_ALIGN_MS ||
        blk->align_duty < AK_ESC_CFG_MIN_ALIGN_DUTY ||
        blk->align_duty > AK_ESC_CFG_MAX_ALIGN_DUTY ||
        blk->start_duty < AK_ESC_CFG_MIN_START_DUTY ||
        blk->start_duty > AK_ESC_CFG_MAX_START_DUTY ||
        blk->start_timeout_ms < AK_ESC_CFG_MIN_START_TIMEOUT_MS ||
        blk->start_timeout_ms > AK_ESC_CFG_MAX_START_TIMEOUT_MS) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->start_erpm < AK_ESC_CFG_MIN_START_ERPM ||
        blk->start_erpm > AK_ESC_CFG_MAX_START_ERPM ||
        blk->start_accel_erpm_per_ms < AK_ESC_CFG_MIN_START_ACCEL ||
        blk->start_accel_erpm_per_ms > AK_ESC_CFG_MAX_START_ACCEL ||
        blk->start_end_erpm < blk->start_erpm ||
        blk->start_end_erpm > AK_ESC_CFG_MAX_START_END_ERPM ||
        blk->listen_erpm < AK_ESC_CFG_MIN_LISTEN_ERPM ||
        blk->listen_erpm > blk->start_end_erpm ||
        blk->min_erpm < AK_ESC_CFG_MIN_ERPM ||
        blk->min_erpm > AK_ESC_CFG_MAX_MIN_ERPM ||
        blk->max_erpm <= blk->start_end_erpm ||
        blk->min_erpm >= blk->max_erpm ||
        blk->max_erpm > AK_ESC_CFG_MAX_ERPM) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->min_duty < AK_ESC_CFG_MIN_DUTY ||
        blk->min_duty > blk->max_duty ||
        blk->max_duty > AK_ESC_DUTY_ONE ||
        blk->duty_up_per_ms < AK_ESC_CFG_MIN_DUTY_RATE ||
        blk->duty_up_per_ms > AK_ESC_CFG_MAX_DUTY_RATE ||
        blk->duty_down_per_ms < AK_ESC_CFG_MIN_DUTY_RATE ||
        blk->duty_down_per_ms > AK_ESC_CFG_MAX_DUTY_RATE ||
        blk->restart_delay_ms < AK_ESC_CFG_MIN_RESTART_DELAY_MS ||
        blk->restart_delay_ms > AK_ESC_CFG_MAX_RESTART_DELAY_MS ||
        blk->max_restarts > AK_ESC_CFG_MAX_RESTARTS) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->undervoltage_mv < AK_ESC_CFG_MIN_UV_MV ||
        blk->undervoltage_mv > AK_ESC_CFG_MAX_UV_MV ||
        blk->overvoltage_mv <= blk->undervoltage_mv ||
        blk->overvoltage_mv > AK_ESC_CFG_MAX_OV_MV ||
        blk->brake_ov_margin_mv < AK_ESC_CFG_MIN_BRAKE_OV_MARGIN_MV ||
        blk->brake_ov_margin_mv > AK_ESC_CFG_MAX_BRAKE_OV_MARGIN_MV ||
        blk->brake_ov_margin_mv >=
            (blk->overvoltage_mv - blk->undervoltage_mv) ||
        blk->undervoltage_ms < AK_ESC_CFG_MIN_UV_MS ||
        blk->undervoltage_ms > AK_ESC_CFG_MAX_UV_MS ||
        blk->brake_fault_ms < AK_ESC_CFG_MIN_BRAKE_FAULT_MS ||
        blk->brake_fault_ms > AK_ESC_CFG_MAX_BRAKE_FAULT_MS) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    if (blk->current_limit_ma < AK_ESC_CFG_MIN_CURRENT_LIMIT_MA ||
        blk->current_limit_ma > AK_ESC_CFG_MAX_CURRENT_LIMIT_MA ||
        blk->brake_limit_ma < AK_ESC_CFG_MIN_BRAKE_LIMIT_MA ||
        blk->brake_limit_ma > blk->current_limit_ma ||
        blk->overcurrent_ma <= blk->current_limit_ma ||
        blk->overcurrent_ma <= blk->brake_limit_ma ||
        blk->overcurrent_ma > AK_ESC_CFG_MAX_OVERCURRENT_MA ||
        blk->overtemp_c < AK_ESC_CFG_MIN_OVERTEMP_C ||
        blk->overtemp_c > AK_ESC_CFG_MAX_OVERTEMP_C ||
        blk->overtemp_clear_c < AK_ESC_CFG_MIN_OVERTEMP_CLEAR_C ||
        blk->overtemp_clear_c > AK_ESC_CFG_MAX_OVERTEMP_CLEAR_C ||
        blk->overtemp_clear_c >= blk->overtemp_c) {
        return AK_ESC_CFG_ERR_RANGE;
    }
    return AK_ESC_CFG_OK;
}

void ak_esc_cfg_defaults(ak_esc_cfg_block_t *blk)
{
    if (blk == NULL) {
        return;
    }
    *blk = (ak_esc_cfg_block_t){
        .magic = AK_ESC_CFG_MAGIC,
        .version = AK_ESC_CFG_VERSION,
        .length = AK_ESC_CFG_BLOCK_SIZE,
        .pole_pairs = 7u,
        .direction = AK_ESC_DIR_NORMAL,
        .dshot_mode = AK_ESC_DSHOT_MODE_UNI_AUTO,
        .edt_enabled = 0u,
        .brake_mode = AK_ESC_BRAKE_DAMPED_LIGHT,
        .advance_deg = 15u,
        .handover_crossings = 12u,
        .zc_samples = 3u,
        .arm_ms = 300u,
        .signal_timeout_ms = 100u,
        .sense_timeout_ms = 20u,
        .blank_min_us = 6u,
        .align_ms = 120u,
        .align_duty = 600u,
        .start_duty = 900u,
        .start_timeout_ms = 1200u,
        .start_erpm = 400u,
        .start_accel_erpm_per_ms = 8u,
        .start_end_erpm = 6000u,
        .listen_erpm = 1500u,
        .min_erpm = 1200u,
        .max_erpm = 500000u,
        .min_duty = 700u,
        .max_duty = AK_ESC_DUTY_ONE,
        .duty_up_per_ms = 50u,
        .duty_down_per_ms = 25u,
        .restart_delay_ms = 300u,
        .max_restarts = 3u,
        .reserved0 = 0u,
        .undervoltage_mv = 12000u,
        .overvoltage_mv = 29000u,
        .brake_ov_margin_mv = 1000u,
        .undervoltage_ms = 50u,
        .brake_fault_ms = 200u,
        .current_limit_ma = 40000,
        .brake_limit_ma = 15000,
        .overcurrent_ma = 70000,
        .overtemp_c = 110,
        .overtemp_clear_c = 90,
    };
    (void)ak_esc_cfg_seal(blk);
}

ak_esc_cfg_status_t ak_esc_cfg_seal(ak_esc_cfg_block_t *blk)
{
    uint8_t buf[AK_ESC_CFG_CRC_OFFSET];
    ak_esc_cfg_status_t st;

    st = ak_esc_cfg_validate_fields(blk);
    if (st != AK_ESC_CFG_OK) {
        return st;
    }
    pack_body(blk, buf);
    blk->magic = AK_ESC_CFG_MAGIC;
    blk->version = AK_ESC_CFG_VERSION;
    blk->length = AK_ESC_CFG_BLOCK_SIZE;
    blk->crc32 = ak_esc_cfg_crc32(buf, AK_ESC_CFG_CRC_OFFSET);
    return AK_ESC_CFG_OK;
}

ak_esc_cfg_status_t ak_esc_cfg_validate(const ak_esc_cfg_block_t *blk)
{
    uint8_t buf[AK_ESC_CFG_CRC_OFFSET];
    uint32_t expected_crc;

    if (blk == NULL) {
        return AK_ESC_CFG_ERR_NULL;
    }
    if (blk->magic != AK_ESC_CFG_MAGIC) {
        return AK_ESC_CFG_ERR_MAGIC;
    }
    if (blk->version != AK_ESC_CFG_VERSION) {
        return AK_ESC_CFG_ERR_VERSION;
    }
    if (blk->length != AK_ESC_CFG_BLOCK_SIZE) {
        return AK_ESC_CFG_ERR_LENGTH;
    }
    pack_body(blk, buf);
    expected_crc = ak_esc_cfg_crc32(buf, AK_ESC_CFG_CRC_OFFSET);
    if (blk->crc32 != expected_crc) {
        return AK_ESC_CFG_ERR_CRC;
    }
    return ak_esc_cfg_validate_fields(blk);
}

ak_esc_cfg_status_t ak_esc_cfg_encode(const ak_esc_cfg_block_t *blk,
                                      uint8_t *buf, size_t cap,
                                      size_t *out_len)
{
    ak_esc_cfg_status_t st;
    uint32_t crc;

    if (blk == NULL || buf == NULL) {
        return AK_ESC_CFG_ERR_NULL;
    }
    if (cap < AK_ESC_CFG_BLOCK_SIZE) {
        return AK_ESC_CFG_ERR_SIZE;
    }
    st = ak_esc_cfg_validate_fields(blk);
    if (st != AK_ESC_CFG_OK) {
        return st;
    }
    pack_body(blk, buf);
    crc = ak_esc_cfg_crc32(buf, AK_ESC_CFG_CRC_OFFSET);
    put_le32(&buf[AK_ESC_CFG_CRC_OFFSET], crc);
    if (out_len != NULL) {
        *out_len = AK_ESC_CFG_BLOCK_SIZE;
    }
    return AK_ESC_CFG_OK;
}

ak_esc_cfg_status_t ak_esc_cfg_decode(const uint8_t *buf, size_t len,
                                      ak_esc_cfg_block_t *out)
{
    ak_esc_cfg_block_t tmp;
    ak_esc_cfg_status_t st;
    uint32_t expected_crc;

    if (buf == NULL || out == NULL) {
        return AK_ESC_CFG_ERR_NULL;
    }
    if (len != AK_ESC_CFG_BLOCK_SIZE) {
        return AK_ESC_CFG_ERR_SIZE;
    }
    if (get_le32(&buf[0]) != AK_ESC_CFG_MAGIC) {
        return AK_ESC_CFG_ERR_MAGIC;
    }
    if (get_le16(&buf[4]) != AK_ESC_CFG_VERSION) {
        return AK_ESC_CFG_ERR_VERSION;
    }
    if (get_le16(&buf[6]) != AK_ESC_CFG_BLOCK_SIZE) {
        return AK_ESC_CFG_ERR_LENGTH;
    }
    expected_crc = ak_esc_cfg_crc32(buf, AK_ESC_CFG_CRC_OFFSET);
    if (get_le32(&buf[AK_ESC_CFG_CRC_OFFSET]) != expected_crc) {
        return AK_ESC_CFG_ERR_CRC;
    }
    unpack_block(buf, &tmp);
    st = ak_esc_cfg_validate_fields(&tmp);
    if (st != AK_ESC_CFG_OK) {
        return st;
    }
    *out = tmp;
    return AK_ESC_CFG_OK;
}

void ak_esc_cfg_to_runtime(const ak_esc_cfg_block_t *blk, ak_esc_config_t *cfg)
{
    if (blk == NULL || cfg == NULL) {
        return;
    }
    *cfg = (ak_esc_config_t){
        .bidirectional = blk->dshot_mode >= AK_ESC_DSHOT_MODE_BIDIR_300 ? 1 : 0,
        .pole_pairs = blk->pole_pairs,
        .default_reversed = blk->direction,
        .dshot_mode = blk->dshot_mode,
        .edt_default = blk->edt_enabled,
        .brake_mode = blk->brake_mode,
        .arm_ms = blk->arm_ms,
        .signal_timeout_ms = blk->signal_timeout_ms,
        .align_ms = blk->align_ms,
        .align_duty = blk->align_duty,
        .start_duty = blk->start_duty,
        .start_erpm = blk->start_erpm,
        .start_accel_erpm_per_ms = blk->start_accel_erpm_per_ms,
        .start_end_erpm = blk->start_end_erpm,
        .listen_erpm = blk->listen_erpm,
        .start_timeout_ms = blk->start_timeout_ms,
        .handover_crossings = blk->handover_crossings,
        .advance_deg = blk->advance_deg,
        .zc_samples = blk->zc_samples,
        .blank_min_us = blk->blank_min_us,
        .min_erpm = blk->min_erpm,
        .max_erpm = blk->max_erpm,
        .min_duty = blk->min_duty,
        .max_duty = blk->max_duty,
        .duty_up_per_ms = blk->duty_up_per_ms,
        .duty_down_per_ms = blk->duty_down_per_ms,
        .restart_delay_ms = blk->restart_delay_ms,
        .max_restarts = blk->max_restarts,
        .undervoltage_mv = blk->undervoltage_mv,
        .undervoltage_ms = blk->undervoltage_ms,
        .current_limit_ma = blk->current_limit_ma,
        .brake_limit_ma = blk->brake_limit_ma,
        .overvoltage_mv = blk->overvoltage_mv,
        .brake_ov_margin_mv = blk->brake_ov_margin_mv,
        .brake_fault_ms = blk->brake_fault_ms,
        .overcurrent_ma = blk->overcurrent_ma,
        .overtemp_c = blk->overtemp_c,
        .overtemp_clear_c = blk->overtemp_clear_c,
        .sense_timeout_ms = blk->sense_timeout_ms,
    };
}

ak_esc_cfg_status_t ak_esc_apply_cfg_block(ak_esc_t *esc,
                                           const ak_esc_cfg_block_t *blk)
{
    ak_esc_cfg_status_t st;
    ak_esc_config_t rt;

    if (esc == NULL || blk == NULL) {
        return AK_ESC_CFG_ERR_NULL;
    }
    st = ak_esc_cfg_validate(blk);
    if (st != AK_ESC_CFG_OK) {
        return st;
    }
    ak_esc_cfg_to_runtime(blk, &rt);
    if (ak_esc_apply_config(esc, &rt) != 0) {
        return AK_ESC_CFG_ERR_BUSY;
    }
    return AK_ESC_CFG_OK;
}
