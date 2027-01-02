/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Persistent CRC-protected ESC config contract, apply safety, and active
 * freewheeling / regenerative braking bus-voltage overshoot guards. */
#include <string.h>

#include "ak_esc_cfg.h"
#include "ak_output.h"
#include "check.h"
#include "motors.h"

static void test_crc_and_defaults(void)
{
    static const uint8_t vec[] = "123456789";
    ak_esc_cfg_block_t a, b;
    uint8_t wire[AK_ESC_CFG_BLOCK_SIZE];
    uint8_t wire2[AK_ESC_CFG_BLOCK_SIZE];
    size_t out_len = 0u;

    /* Standard IEEE 802.3 CRC-32 check vector. */
    CHECK(ak_esc_cfg_crc32(vec, 9u) == 0xCBF43926u, "crc32 vector mismatch");
    CHECK(ak_esc_cfg_crc32(NULL, 4u) == 0u, "crc32 null");

    ak_esc_cfg_defaults(&a);
    ak_esc_cfg_defaults(&b);
    CHECK(a.magic == AK_ESC_CFG_MAGIC, "magic");
    CHECK(a.version == AK_ESC_CFG_VERSION, "version");
    CHECK(a.length == AK_ESC_CFG_BLOCK_SIZE, "length");
    CHECK(a.reserved0 == 0u, "reserved0");
    CHECK(ak_esc_cfg_validate(&a) == AK_ESC_CFG_OK, "defaults validate");
    CHECK(memcmp(&a, &b, sizeof(a)) == 0, "defaults deterministic");

    CHECK(ak_esc_cfg_encode(&a, wire, sizeof(wire), &out_len) == AK_ESC_CFG_OK,
          "encode defaults");
    CHECK(out_len == AK_ESC_CFG_BLOCK_SIZE, "encoded size");

    /* Modify non-default settings, seal, encode, and decode round-trip. */
    b.pole_pairs = 11u;
    b.direction = AK_ESC_DIR_REVERSED;
    b.dshot_mode = AK_ESC_DSHOT_MODE_BIDIR_600;
    b.edt_enabled = 1u;
    b.brake_mode = AK_ESC_BRAKE_ACTIVE_FREEWHEEL;
    b.advance_deg = 22u;
    b.handover_crossings = 16u;
    b.zc_samples = 4u;
    b.align_duty = 1200u;
    b.start_duty = 1800u;
    b.start_erpm = 600u;
    b.start_accel_erpm_per_ms = 20u;
    b.start_end_erpm = 9000u;
    b.listen_erpm = 2000u;
    b.undervoltage_mv = 18000u;
    b.overvoltage_mv = 26500u;
    b.brake_ov_margin_mv = 1500u;
    b.current_limit_ma = 35000;
    b.brake_limit_ma = 12000;
    b.overcurrent_ma = 60000;
    b.overtemp_c = 105;
    b.overtemp_clear_c = 85;
    CHECK(ak_esc_cfg_seal(&b) == AK_ESC_CFG_OK, "seal custom");
    CHECK(ak_esc_cfg_validate(&b) == AK_ESC_CFG_OK, "validate custom");
    CHECK(ak_esc_cfg_encode(&b, wire2, sizeof(wire2), &out_len) ==
              AK_ESC_CFG_OK,
          "encode custom");
    CHECK(memcmp(wire, wire2, sizeof(wire)) != 0, "encoded changed");

    ak_esc_cfg_block_t dec;
    memset(&dec, 0xA5, sizeof(dec));
    CHECK(ak_esc_cfg_decode(wire2, sizeof(wire2), &dec) == AK_ESC_CFG_OK,
          "decode custom");
    CHECK(memcmp(&b, &dec, sizeof(b)) == 0, "round-trip mismatch");

    /* Runtime conversion maps direction/dshot/edt/brake fields accurately. */
    ak_esc_config_t rt;
    ak_esc_cfg_to_runtime(&dec, &rt);
    CHECK(rt.bidirectional == 1 && rt.dshot_mode == AK_ESC_DSHOT_MODE_BIDIR_600,
          "bidir mapping");
    CHECK(rt.pole_pairs == 11u && rt.default_reversed == AK_ESC_DIR_REVERSED &&
              rt.edt_default == 1u &&
              rt.brake_mode == AK_ESC_BRAKE_ACTIVE_FREEWHEEL &&
              rt.brake_ov_margin_mv == 1500u,
          "runtime mapping");
}

static void test_crc_header_and_corruption(void)
{
    ak_esc_cfg_block_t blk, sentinel, out;
    uint8_t wire[AK_ESC_CFG_BLOCK_SIZE];
    uint8_t bad[AK_ESC_CFG_BLOCK_SIZE];
    size_t out_len = 0u;

    ak_esc_cfg_defaults(&blk);
    CHECK(ak_esc_cfg_encode(&blk, wire, sizeof(wire), &out_len) ==
              AK_ESC_CFG_OK,
          "encode");
    memset(&sentinel, 0x5A, sizeof(sentinel));

    /* NULL and buffer size errors. */
    CHECK(ak_esc_cfg_validate(NULL) == AK_ESC_CFG_ERR_NULL, "validate null");
    CHECK(ak_esc_cfg_validate_fields(NULL) == AK_ESC_CFG_ERR_NULL,
          "validate_fields null");
    CHECK(ak_esc_cfg_encode(NULL, wire, sizeof(wire), &out_len) ==
              AK_ESC_CFG_ERR_NULL,
          "encode null blk");
    CHECK(ak_esc_cfg_encode(&blk, NULL, sizeof(wire), &out_len) ==
              AK_ESC_CFG_ERR_NULL,
          "encode null buf");
    CHECK(ak_esc_cfg_encode(&blk, wire, sizeof(wire) - 1u, &out_len) ==
              AK_ESC_CFG_ERR_SIZE,
          "encode short cap");
    out = sentinel;
    CHECK(ak_esc_cfg_decode(NULL, sizeof(wire), &out) == AK_ESC_CFG_ERR_NULL,
          "decode null buf");
    CHECK(ak_esc_cfg_decode(wire, sizeof(wire), NULL) == AK_ESC_CFG_ERR_NULL,
          "decode null out");
    CHECK(ak_esc_cfg_decode(wire, sizeof(wire) - 1u, &out) ==
              AK_ESC_CFG_ERR_SIZE,
          "decode truncated");
    CHECK(ak_esc_cfg_decode(wire, sizeof(wire) + 1u, &out) ==
              AK_ESC_CFG_ERR_SIZE,
          "decode oversized");
    CHECK(memcmp(&out, &sentinel, sizeof(out)) == 0, "out modified on size err");

    /* Header mismatches. */
    memcpy(bad, wire, sizeof(bad));
    bad[0] ^= 0x01u;
    CHECK(ak_esc_cfg_decode(bad, sizeof(bad), &out) == AK_ESC_CFG_ERR_MAGIC,
          "bad magic");
    memcpy(bad, wire, sizeof(bad));
    bad[4] = (uint8_t)(AK_ESC_CFG_VERSION + 1u);
    CHECK(ak_esc_cfg_decode(bad, sizeof(bad), &out) == AK_ESC_CFG_ERR_VERSION,
          "bad version");
    memcpy(bad, wire, sizeof(bad));
    bad[6] ^= 0x04u;
    CHECK(ak_esc_cfg_decode(bad, sizeof(bad), &out) == AK_ESC_CFG_ERR_LENGTH,
          "bad length");
    CHECK(memcmp(&out, &sentinel, sizeof(out)) == 0, "out modified on header");

    /* Flip every single byte past the header (payload + CRC): all must fail. */
    for (size_t i = 8u; i < sizeof(wire); i++) {
        memcpy(bad, wire, sizeof(bad));
        bad[i] ^= 0x80u;
        CHECK(ak_esc_cfg_decode(bad, sizeof(bad), &out) == AK_ESC_CFG_ERR_CRC,
              "byte %u corruption passed CRC", (unsigned)i);
        CHECK(memcmp(&out, &sentinel, sizeof(out)) == 0,
              "out modified on byte %u corruption", (unsigned)i);
    }

    /* Non-zero reserved byte fails even with a recomputed CRC. */
    memcpy(bad, wire, sizeof(bad));
    bad[67] = 1u;
    {
        const uint32_t crc =
            ak_esc_cfg_crc32(bad, AK_ESC_CFG_CRC_OFFSET);

        bad[100] = (uint8_t)(crc & 0xFFu);
        bad[101] = (uint8_t)((crc >> 8) & 0xFFu);
        bad[102] = (uint8_t)((crc >> 16) & 0xFFu);
        bad[103] = (uint8_t)((crc >> 24) & 0xFFu);
    }
    CHECK(ak_esc_cfg_decode(bad, sizeof(bad), &out) == AK_ESC_CFG_ERR_RESERVED,
          "reserved0 != 0 accepted");

    /* Struct validation rejects header/CRC corruption directly too. */
    ak_esc_cfg_defaults(&blk);
    blk.crc32 ^= 1u;
    CHECK(ak_esc_cfg_validate(&blk) == AK_ESC_CFG_ERR_CRC, "struct bad crc");
    ak_esc_cfg_defaults(&blk);
    blk.magic ^= 1u;
    CHECK(ak_esc_cfg_validate(&blk) == AK_ESC_CFG_ERR_MAGIC,
          "struct bad magic");
    ak_esc_cfg_defaults(&blk);
    blk.version = 99u;
    CHECK(ak_esc_cfg_validate(&blk) == AK_ESC_CFG_ERR_VERSION,
          "struct bad version");
    ak_esc_cfg_defaults(&blk);
    blk.length = 64u;
    CHECK(ak_esc_cfg_validate(&blk) == AK_ESC_CFG_ERR_LENGTH,
          "struct bad length");
}

#define EXPECT_RANGE(field, bad_val)                                          \
    do {                                                                      \
        ak_esc_cfg_block_t tmp;                                               \
        ak_esc_cfg_block_t saved;                                             \
        ak_esc_cfg_defaults(&tmp);                                            \
        tmp.field = (bad_val);                                                \
        saved = tmp;                                                          \
        CHECK(ak_esc_cfg_seal(&tmp) == AK_ESC_CFG_ERR_RANGE,                  \
              #field " = %ld accepted", (long)(bad_val));                     \
        CHECK(memcmp(&tmp, &saved, sizeof(tmp)) == 0,                         \
              #field " mutated on failed seal");                              \
    } while (0)

static void test_out_of_bounds_rejection(void)
{
    /* Pole pairs, direction, DShot mode, EDT, braking, timing advance. */
    EXPECT_RANGE(pole_pairs, 0u);
    EXPECT_RANGE(pole_pairs, 33u);
    EXPECT_RANGE(direction, 2u);
    EXPECT_RANGE(dshot_mode, 7u);
    EXPECT_RANGE(edt_enabled, 2u);
    EXPECT_RANGE(edt_enabled, 1u); /* default dshot_mode is unidirectional */
    EXPECT_RANGE(brake_mode, 3u);
    EXPECT_RANGE(advance_deg, 26u);
    EXPECT_RANGE(handover_crossings, 5u);
    EXPECT_RANGE(handover_crossings, 65u);
    EXPECT_RANGE(zc_samples, 0u);
    EXPECT_RANGE(zc_samples, 17u);

    /* Arming & timeouts. */
    EXPECT_RANGE(arm_ms, 49u);
    EXPECT_RANGE(arm_ms, 5001u);
    EXPECT_RANGE(signal_timeout_ms, 19u);
    EXPECT_RANGE(signal_timeout_ms, 2001u);
    EXPECT_RANGE(sense_timeout_ms, 4u);
    EXPECT_RANGE(sense_timeout_ms, 501u);
    EXPECT_RANGE(blank_min_us, 0u);
    EXPECT_RANGE(blank_min_us, 201u);

    /* Startup duty & ramp. */
    EXPECT_RANGE(align_ms, 19u);
    EXPECT_RANGE(align_ms, 2001u);
    EXPECT_RANGE(align_duty, 99u);
    EXPECT_RANGE(align_duty, 2501u);
    EXPECT_RANGE(start_duty, 199u);
    EXPECT_RANGE(start_duty, 5001u);
    EXPECT_RANGE(start_timeout_ms, 99u);
    EXPECT_RANGE(start_timeout_ms, 10001u);
    EXPECT_RANGE(start_erpm, 99u);
    EXPECT_RANGE(start_erpm, 50001u);
    EXPECT_RANGE(start_accel_erpm_per_ms, 0u);
    EXPECT_RANGE(start_accel_erpm_per_ms, 501u);
    EXPECT_RANGE(start_end_erpm, 399u); /* below start_erpm 400 */
    EXPECT_RANGE(start_end_erpm, 100001u);
    EXPECT_RANGE(listen_erpm, 99u);
    EXPECT_RANGE(listen_erpm, 6001u); /* above start_end_erpm 6000 */

    /* Running speed, duty, and restarts. */
    EXPECT_RANGE(min_erpm, 99u);
    EXPECT_RANGE(min_erpm, 50001u);
    EXPECT_RANGE(max_erpm, 6000u); /* must exceed start_end_erpm */
    EXPECT_RANGE(max_erpm, 1000001u);
    EXPECT_RANGE(min_duty, 99u);
    EXPECT_RANGE(max_duty, 699u); /* below min_duty 700 */
    EXPECT_RANGE(max_duty, 10001u);
    EXPECT_RANGE(duty_up_per_ms, 0u);
    EXPECT_RANGE(duty_up_per_ms, 2001u);
    EXPECT_RANGE(duty_down_per_ms, 0u);
    EXPECT_RANGE(duty_down_per_ms, 2001u);
    EXPECT_RANGE(restart_delay_ms, 49u);
    EXPECT_RANGE(restart_delay_ms, 5001u);
    EXPECT_RANGE(max_restarts, 11u);

    /* Voltage, braking, current, and temperature limits. */
    EXPECT_RANGE(undervoltage_mv, 2499u);
    EXPECT_RANGE(undervoltage_mv, 60001u);
    EXPECT_RANGE(overvoltage_mv, 12000u); /* must exceed undervoltage_mv */
    EXPECT_RANGE(overvoltage_mv, 65001u);
    EXPECT_RANGE(brake_ov_margin_mv, 49u);
    EXPECT_RANGE(brake_ov_margin_mv, 5001u);
    EXPECT_RANGE(undervoltage_ms, 0u);
    EXPECT_RANGE(undervoltage_ms, 5001u);
    EXPECT_RANGE(brake_fault_ms, 9u);
    EXPECT_RANGE(brake_fault_ms, 5001u);
    EXPECT_RANGE(current_limit_ma, 99);
    EXPECT_RANGE(current_limit_ma, 250001);
    EXPECT_RANGE(brake_limit_ma, 99);
    EXPECT_RANGE(brake_limit_ma, 40001); /* above current_limit_ma */
    EXPECT_RANGE(overcurrent_ma, 40000); /* must exceed current_limit_ma */
    EXPECT_RANGE(overcurrent_ma, 300001);
    EXPECT_RANGE(overtemp_c, 39);
    EXPECT_RANGE(overtemp_c, 151);
    EXPECT_RANGE(overtemp_clear_c, 19);
    EXPECT_RANGE(overtemp_clear_c, 110); /* must be < overtemp_c */

    /* brake_ov_margin_mv must be strictly smaller than (OV - UV) span. */
    {
        ak_esc_cfg_block_t tmp;

        ak_esc_cfg_defaults(&tmp);
        tmp.undervoltage_mv = 12000u;
        tmp.overvoltage_mv = 13000u;
        tmp.brake_ov_margin_mv = 1000u;
        CHECK(ak_esc_cfg_seal(&tmp) == AK_ESC_CFG_ERR_RANGE,
              "brake_ov_margin_mv >= OV-UV accepted");
    }

    /* Reserved byte rejected by seal too. */
    {
        ak_esc_cfg_block_t tmp;

        ak_esc_cfg_defaults(&tmp);
        tmp.reserved0 = 0xFFu;
        CHECK(ak_esc_cfg_seal(&tmp) == AK_ESC_CFG_ERR_RESERVED,
              "reserved0 rejected in seal");
    }
}

static void test_armed_and_spinning_config_refusal(void)
{
    ak_esc_cfg_block_t good, custom, corrupt;
    ak_esc_config_t rt;
    rig_t r;

    ak_esc_cfg_defaults(&good);
    ak_esc_cfg_defaults(&custom);
    custom.pole_pairs = 11u;
    custom.direction = AK_ESC_DIR_REVERSED;
    custom.dshot_mode = AK_ESC_DSHOT_MODE_BIDIR_600;
    custom.edt_enabled = 1u;
    custom.brake_mode = AK_ESC_BRAKE_ACTIVE_FREEWHEEL;
    custom.advance_deg = 20u;
    CHECK(ak_esc_cfg_seal(&custom) == AK_ESC_CFG_OK, "seal custom");

    corrupt = custom;
    corrupt.crc32 ^= 0xDEADu;

    /* Disarmed + zero throttle + bridge off: apply succeeds and resets arming. */
    ak_esc_cfg_to_runtime(&good, &rt);
    rig_init(&r, &setups[0].motor, &rt);
    r.link_on = 1;
    r.throttle = 0u;
    rig_run_ms(&r, 150u); /* halfway through arming */
    CHECK(r.esc.state == AK_ESC_DISARMED && r.esc.arming == 1u, "arming");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &corrupt) == AK_ESC_CFG_ERR_CRC,
          "corrupt apply");
    CHECK(r.esc.cfg.advance_deg == 15u && r.esc.reversed == 0u,
          "corrupt mutated esc");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_OK,
          "disarmed apply failed");
    CHECK(r.esc.cfg.pole_pairs == 11u && r.esc.reversed == 1u &&
              r.esc.edt == 1u && r.esc.cfg.bidirectional == 1 &&
              r.esc.cfg.advance_deg == 20u &&
              r.esc.cfg.brake_mode == AK_ESC_BRAKE_ACTIVE_FREEWHEEL &&
              r.esc.arming == 0u && r.esc.arm_frames == 0u &&
              rig_bridge_off(&r),
          "applied fields or arming reset mismatch");

    /* Restore default normal unidirectional config before arming/running. */
    CHECK(ak_esc_apply_cfg_block(&r.esc, &good) == AK_ESC_CFG_OK,
          "restore defaults");

    /* Disarmed with non-zero throttle: refused. */
    r.esc.throttle = 200u;
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied with non-zero throttle");
    r.esc.throttle = 0u;

    /* Disarmed with non-off bridge: refused. */
    r.esc.bridge.leg[0] = AK_ESC_LEG_LOW;
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied with active bridge");
    r.esc.bridge.leg[0] = AK_ESC_LEG_FLOAT;

    /* Armed IDLE: refused. */
    rig_arm(&r);
    CHECK(r.esc.state == AK_ESC_IDLE, "did not reach IDLE");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while IDLE");
    CHECK(r.esc.cfg.advance_deg == 15u && r.esc.reversed == 0u,
          "IDLE refusal mutated esc");

    /* ALIGN: refused. */
    rig_throttle(&r, 30u);
    rig_run_ms(&r, 20u);
    CHECK(r.esc.state == AK_ESC_ALIGN, "did not reach ALIGN");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while ALIGN");

    /* START: refused. */
    rig_run_ms(&r, 120u);
    CHECK(r.esc.state == AK_ESC_START, "did not reach START");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while START");

    /* RUN: refused. */
    rig_run_ms(&r, 1500u);
    CHECK(r.esc.state == AK_ESC_RUN, "did not reach RUN");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while RUN");
    CHECK(r.esc.cfg.advance_deg == 15u && r.esc.reversed == 0u,
          "RUN refusal mutated esc");

    /* RETRY_WAIT: refused. */
    r.esc.state = AK_ESC_RETRY_WAIT;
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while RETRY_WAIT");
    r.esc.state = AK_ESC_RUN;

    /* FAULT (hardware): refused until cleared via re-arm/disarm. */
    ak_esc_on_hw_fault(&r.esc);
    CHECK(r.esc.state == AK_ESC_FAULT, "did not enter FAULT");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_ERR_BUSY,
          "applied while FAULT");

    /* Signal loss drops to DISARMED + zero throttle -> config allowed again. */
    r.esc.state = AK_ESC_DISARMED;
    r.esc.fault = AK_ESC_FAULT_SIGNAL_LOST;
    r.esc.throttle = 0u;
    CHECK(ak_esc_apply_cfg_block(&r.esc, &custom) == AK_ESC_CFG_OK,
          "apply after signal loss failed");
    CHECK(r.esc.cfg.advance_deg == 20u && r.esc.reversed == 1u,
          "apply after signal loss did not stick");

    /* Permanent config fault stays refused. */
    rt.advance_deg = 40u;
    CHECK(ak_esc_init(&r.esc, &rt, &r.esc.hal) == -1 &&
              r.esc.state == AK_ESC_FAULT &&
              r.esc.fault == AK_ESC_FAULT_CONFIG,
          "config fault init");
    CHECK(ak_esc_apply_cfg_block(&r.esc, &good) == AK_ESC_CFG_ERR_BUSY,
          "overwrote permanent config fault");
}

static void test_dshot_mode_rate_filter(void)
{
    ak_esc_cfg_block_t blk;
    ak_esc_config_t rt;
    rig_t r;
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint16_t word;

    /* Fixed UNI_300 accepts 300 and rejects 600. */
    ak_esc_cfg_defaults(&blk);
    blk.dshot_mode = AK_ESC_DSHOT_MODE_UNI_300;
    CHECK(ak_esc_cfg_seal(&blk) == AK_ESC_CFG_OK, "seal uni300");
    ak_esc_cfg_to_runtime(&blk, &rt);
    rig_init(&r, &setups[0].motor, &rt);
    word = ak_dshot_pack(0u, 0);
    rig_frame_edges(word, 600u, r.now * 40u, edges);
    ak_esc_on_edges(&r.esc, r.now, edges, RIG_CAPTURE_HZ);
    CHECK(r.esc.bad_frames == 1u, "UNI_300 accepted DShot600");
    rig_frame_edges(word, 300u, r.now * 40u, edges);
    ak_esc_on_edges(&r.esc, r.now, edges, RIG_CAPTURE_HZ);
    CHECK(r.esc.bad_frames == 1u && r.esc.good_frames == 1u,
          "UNI_300 rejected DShot300");

    /* Fixed BIDIR_600 accepts 600 inverted and rejects 300 inverted. */
    blk.dshot_mode = AK_ESC_DSHOT_MODE_BIDIR_600;
    blk.edt_enabled = 1u;
    CHECK(ak_esc_cfg_seal(&blk) == AK_ESC_CFG_OK, "seal bidir600");
    ak_esc_cfg_to_runtime(&blk, &rt);
    rig_init(&r, &setups[0].motor, &rt);
    word = (uint16_t)(ak_dshot_pack(0u, 0) ^ 0x000Fu);
    rig_frame_edges(word, 300u, r.now * 40u, edges);
    ak_esc_on_edges(&r.esc, r.now, edges, RIG_CAPTURE_HZ);
    CHECK(r.esc.bad_frames == 1u && r.replies == 0u,
          "BIDIR_600 accepted DShot300");
    rig_frame_edges(word, 600u, r.now * 40u, edges);
    ak_esc_on_edges(&r.esc, r.now, edges, RIG_CAPTURE_HZ);
    CHECK(r.esc.bad_frames == 1u && r.replies == 1u,
          "BIDIR_600 rejected DShot600");
}

static void test_active_freewheel_and_regen_ov_guards(void)
{
    ak_esc_config_t cfg;
    rig_t r;

    /* 1. COAST mode always emits DIODE_FREEWHEEL while running. */
    setup_config(&setups[0], &cfg);
    cfg.brake_mode = AK_ESC_BRAKE_COAST;
    rig_init(&r, &setups[0].motor, &cfg);
    rig_arm(&r);
    rig_throttle(&r, 40u);
    rig_run_ms(&r, 1500u);
    CHECK(r.esc.state == AK_ESC_RUN &&
              r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL &&
              r.bridge_bad == 0u,
          "COAST mode pwm_mode=%u", r.bridge.pwm_mode);

    /* 2. ACTIVE_FREEWHEEL uses COMPLEMENTARY on steady/accel, switches to
     *    DIODE_FREEWHEEL during deceleration, and returns once settled. */
    setup_config(&setups[0], &cfg);
    cfg.brake_mode = AK_ESC_BRAKE_ACTIVE_FREEWHEEL;
    rig_init(&r, &setups[0].motor, &cfg);
    rig_arm(&r);
    rig_throttle(&r, 60u);
    rig_run_ms(&r, 1500u);
    CHECK(r.esc.state == AK_ESC_RUN &&
              r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
          "ACTIVE_FREEWHEEL steady pwm_mode=%u", r.bridge.pwm_mode);
    rig_throttle(&r, 15u);
    rig_run_ms(&r, 15u);
    CHECK(r.esc.state == AK_ESC_RUN && r.esc.decel == 1u &&
              r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL,
          "ACTIVE_FREEWHEEL decel pwm_mode=%u decel=%u", r.bridge.pwm_mode,
          r.esc.decel);
    rig_run_ms(&r, 1000u);
    CHECK(r.esc.state == AK_ESC_RUN && r.esc.decel == 0u &&
              r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
          "ACTIVE_FREEWHEEL post-decel pwm_mode=%u decel=%u",
          r.bridge.pwm_mode, r.esc.decel);

    /* 3. DAMPED_LIGHT keeps COMPLEMENTARY during normal decel, disengages
     *    immediately inside the OV guard band [OV - margin, OV] with
     *    hysteresis, and pauses duty pullback without falsely faulting. */
    setup_config(&setups[0], &cfg);
    cfg.brake_mode = AK_ESC_BRAKE_DAMPED_LIGHT;
    cfg.overvoltage_mv = 29000u;
    cfg.brake_ov_margin_mv = 1000u; /* guard at 28000 mV, release <= 27500 mV */
    rig_init(&r, &setups[0].motor, &cfg);
    rig_arm(&r);
    rig_throttle(&r, 80u);
    rig_run_ms(&r, 1500u);
    CHECK(r.esc.state == AK_ESC_RUN &&
              r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
          "DAMPED_LIGHT steady pwm_mode=%u", r.bridge.pwm_mode);
    rig_throttle(&r, 10u);
    rig_run_ms(&r, 15u);
    CHECK(r.esc.state == AK_ESC_RUN && r.esc.decel == 1u &&
              r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
          "DAMPED_LIGHT normal decel lost active freewheel");
    {
        const uint16_t held_duty = r.bridge.duty;
        const ak_esc_sense_t guard_hit = {28100u, 5000, 30};
        const ak_esc_sense_t inside_hyst = {27700u, 5000, 30};
        const ak_esc_sense_t below_rel = {27400u, 5000, 30};

        /* Immediate single-sample guard disengagement on sense update. */
        ak_esc_on_sense(&r.esc, r.now, &guard_hit);
        CHECK(r.esc.brake_ov_guarded == 1u &&
                  r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL,
              "OV guard did not drop active freewheel on first sample");

        /* Hold inside guard band (28100 < 29000): duty pauses, no OV fault. */
        r.force_mv = 28100u;
        rig_run_ms(&r, 250u);
        CHECK(r.esc.state == AK_ESC_RUN && r.bridge.duty >= held_duty &&
                  r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL,
              "guard band state=%d duty=%u held=%u mode=%u", r.esc.state,
              r.bridge.duty, held_duty, r.bridge.pwm_mode);

        /* Inside hysteresis band (27500 < 27700 < 28000): stays guarded. */
        r.force_mv = 27700u;
        ak_esc_on_sense(&r.esc, r.now, &inside_hyst);
        CHECK(r.esc.brake_ov_guarded == 1u &&
                  r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL,
              "released early inside hysteresis band");

        /* Below release threshold (27400 <= 27500): active freewheel resumes. */
        r.force_mv = 0u;
        ak_esc_on_sense(&r.esc, r.now, &below_rel);
        CHECK(r.esc.brake_ov_guarded == 0u &&
                  r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
              "did not resume active freewheel below release threshold");

        /* Sustained hard overshoot (> overvoltage_mv) faults & shuts off. */
        r.force_mv = 30500u;
        rig_run_ms(&r, cfg.brake_fault_ms + 10u);
        CHECK(r.esc.state == AK_ESC_FAULT &&
                  r.esc.fault == AK_ESC_FAULT_OVERVOLTAGE &&
                  rig_bridge_off(&r),
              "hard OV did not trip: state=%d fault=%d", r.esc.state,
              r.esc.fault);
    }

    /* 4. Regenerative braking current limit drops active freewheeling immediately
     *    and recovers only below half the limit. */
    setup_config(&setups[0], &cfg);
    cfg.brake_mode = AK_ESC_BRAKE_DAMPED_LIGHT;
    rig_init(&r, &setups[0].motor, &cfg);
    rig_arm(&r);
    rig_throttle(&r, 50u);
    rig_run_ms(&r, 1500u);
    CHECK(r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY, "setup comp");
    {
        const ak_esc_sense_t regen_hi = {14800u, -(cfg.brake_limit_ma + 500),
                                         30};
        const ak_esc_sense_t regen_mid = {14800u, -(cfg.brake_limit_ma - 1000),
                                          30};
        const ak_esc_sense_t regen_ok = {14800u, -(cfg.brake_limit_ma / 3), 30};

        ak_esc_on_sense(&r.esc, r.now, &regen_hi);
        CHECK(r.esc.brake_ov_guarded == 1u &&
                  r.bridge.pwm_mode == AK_ESC_PWM_DIODE_FREEWHEEL,
              "regen current did not drop active freewheel");
        ak_esc_on_sense(&r.esc, r.now, &regen_mid);
        CHECK(r.esc.brake_ov_guarded == 1u,
              "regen guard released before half-limit hysteresis");
        ak_esc_on_sense(&r.esc, r.now, &regen_ok);
        CHECK(r.esc.brake_ov_guarded == 0u &&
                  r.bridge.pwm_mode == AK_ESC_PWM_COMPLEMENTARY,
              "regen guard did not restore active freewheel");
    }
    CHECK(r.bridge_bad == 0u, "bridge contract violations: %u", r.bridge_bad);
}

int main(void)
{
    test_crc_and_defaults();
    test_crc_header_and_corruption();
    test_out_of_bounds_rejection();
    test_armed_and_spinning_config_refusal();
    test_dshot_mode_rate_filter();
    test_active_freewheel_and_regen_ov_guards();
    return check_result("test_cfg");
}
