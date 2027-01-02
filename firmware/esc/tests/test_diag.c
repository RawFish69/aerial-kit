/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Power-on diagnostics, pre-arm lockouts, zero-current offset calibration,
 * saturating fault-history ring counters, DShot CRC error rate, and EDT
 * scheduling priority (verified against the FC's ak_dshot_edt_decode()). */
#include <limits.h>
#include <string.h>

#include "ak_dshot_edt.h"
#include "ak_esc_diag.h"
#include "ak_esc_mailbox.h"
#include "check.h"
#include "motors.h"

static void test_prearm_lockouts(void)
{
    const ak_esc_diag_limits_t lim = {
        .undervoltage_mv = 12000u,
        .overvoltage_mv = 29000u,
        .current_limit_ma = 40000,
        .overtemp_clear_c = 90,
    };
    const ak_esc_sense_t good = {16000u, 0, 25};
    ak_esc_diag_t d;

    ak_esc_diag_init(&d);

    /* Healthy reading clears every lockout. */
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &good, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_NONE,
          "healthy prearm locked: 0x%x", d.lock_flags);

    /* Missing/stale sense. */
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &good, 0, 0, 0) ==
              AK_ESC_DIAG_LOCK_NO_SENSE,
          "stale sense unlocked");
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, NULL, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_NO_SENSE,
          "null sense unlocked");

    /* Supply voltage window: undervoltage and overvoltage lockouts. */
    {
        ak_esc_sense_t uv = good;
        ak_esc_sense_t ov = good;

        uv.bus_mv = 11999u;
        ov.bus_mv = 29001u;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &uv, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_UNDERVOLTAGE,
              "UV lockout failed");
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &ov, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_OVERVOLTAGE,
              "OV lockout failed");
        uv.bus_mv = 12000u;
        ov.bus_mv = 29000u;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &uv, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_NONE &&
                  ak_esc_diag_eval_prearm(&d, &lim, &ov, 1, 0, 0) ==
                      AK_ESC_DIAG_LOCK_NONE,
              "exact voltage window boundaries locked");
    }

    /* Temperature sensor sanity (< -40 C, > 150 C, >= overtemp_clear_c). */
    {
        ak_esc_sense_t cold = good;
        ak_esc_sense_t hot = good;
        ak_esc_sense_t absurd = good;
        ak_esc_sense_t edge_ok = good;

        cold.temp_c = -41;
        hot.temp_c = 90;
        absurd.temp_c = 151;
        edge_ok.temp_c = -40;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &cold, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_TEMP_RANGE,
              "open-NTC cold temp unlocked");
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &hot, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_TEMP_RANGE,
              "overtemp_clear_c temp unlocked");
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &absurd, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_TEMP_RANGE,
              "short-NTC high temp unlocked");
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &edge_ok, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_NONE,
              "-40 C boundary rejected");
    }

    /* Live zero-current offset check scales with current_limit_ma. */
    {
        ak_esc_sense_t offset = good;

        CHECK(ak_esc_diag_max_curr_offset_ma(40000) == 2000,
              "40A offset cap wrong");
        CHECK(ak_esc_diag_max_curr_offset_ma(6000) == 750,
              "6A offset scale wrong");
        offset.phase_ma = 2001;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &offset, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_CURR_OFFSET,
              "+2001 mA stopped offset unlocked");
        offset.phase_ma = -2001;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &offset, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_CURR_OFFSET,
              "-2001 mA stopped offset unlocked");
        offset.phase_ma = 2000;
        CHECK(ak_esc_diag_eval_prearm(&d, &lim, &offset, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_NONE,
              "2000 mA boundary rejected");
    }

    /* External BKIN/hardware fault, bad link, and config fault lockouts. */
    ak_esc_diag_set_hw_fault_active(&d, 1);
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &good, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_HW_FAULT,
          "hw fault lockout failed");
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &good, 1, 1, 1) ==
              (AK_ESC_DIAG_LOCK_HW_FAULT | AK_ESC_DIAG_LOCK_LINK_BAD |
               AK_ESC_DIAG_LOCK_CONFIG),
          "combined lockout bits mismatch: 0x%x", d.lock_flags);
    ak_esc_diag_set_hw_fault_active(&d, 0);
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &good, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_NONE,
          "hw fault lockout did not clear");

    /* NULL guard. */
    CHECK(ak_esc_diag_eval_prearm(NULL, &lim, &good, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_CONFIG,
          "null diag");
    CHECK(ak_esc_diag_eval_prearm(&d, NULL, &good, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_CONFIG,
          "null lim");
}

static void test_zero_current_calibration_and_reset(void)
{
    const ak_esc_diag_limits_t lim = {12000u, 29000u, 6000, 90};
    const ak_esc_sense_t calm = {14800u, 0, 25};
    ak_esc_diag_t d;

    /* 16-sample pass within 6000/8 = 750 mA. */
    ak_esc_diag_init(&d);
    for (unsigned i = 0u; i < AK_ESC_DIAG_CURR_CAL_SAMPLES - 1u; i++) {
        CHECK(ak_esc_diag_cal_sample(&d, 400, 6000) == AK_ESC_DIAG_CAL_IDLE,
              "cal latched early at %u", i);
    }
    CHECK(ak_esc_diag_cal_sample(&d, 400, 6000) == AK_ESC_DIAG_CAL_PASS &&
              d.cal_offset_ma == 400,
          "cal pass failed: state=%u off=%d", d.cal_state, d.cal_offset_ma);
    /* Subsequent samples do not alter latched calibration. */
    CHECK(ak_esc_diag_cal_sample(&d, 90000, 6000) == AK_ESC_DIAG_CAL_PASS &&
              d.cal_offset_ma == 400,
          "latched cal changed");

    /* 16-sample fail locks out pre-arm even when current returns to 0. */
    ak_esc_diag_cal_reset(&d);
    for (unsigned i = 0u; i < AK_ESC_DIAG_CURR_CAL_SAMPLES; i++) {
        (void)ak_esc_diag_cal_sample(&d, -900, 6000);
    }
    CHECK(d.cal_state == AK_ESC_DIAG_CAL_FAIL && d.cal_offset_ma == -900,
          "cal fail not latched");
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &calm, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_CURR_OFFSET,
          "failed cal did not lock pre-arm");

    /* Resetting fault counters must preserve failed calibration verdict. */
    ak_esc_diag_record_fault(&d, 1000u, AK_ESC_DIAG_FAULT_OVERCURRENT, 4u);
    ak_esc_diag_reset_counters(&d);
    CHECK(d.overcurrent_count == 0u && d.hist_count == 0u,
          "counters did not reset");
    CHECK(d.cal_state == AK_ESC_DIAG_CAL_FAIL && d.cal_offset_ma == -900,
          "counter reset wiped calibration verdict");
    CHECK(ak_esc_diag_eval_prearm(&d, &lim, &calm, 1, 0, 0) ==
              AK_ESC_DIAG_LOCK_CURR_OFFSET,
          "failed cal unlocked after counter reset");

    /* Explicit cal_reset allows clean recalibration. */
    ak_esc_diag_cal_reset(&d);
    for (unsigned i = 0u; i < AK_ESC_DIAG_CURR_CAL_SAMPLES; i++) {
        (void)ak_esc_diag_cal_sample(&d, 50, 6000);
    }
    CHECK(d.cal_state == AK_ESC_DIAG_CAL_PASS &&
              ak_esc_diag_eval_prearm(&d, &lim, &calm, 1, 0, 0) ==
                  AK_ESC_DIAG_LOCK_NONE,
          "recalibration did not unlock");

    /* Extreme INT32_MIN/INT32_MAX samples must clamp cleanly without overflow. */
    ak_esc_diag_cal_reset(&d);
    for (unsigned i = 0u; i < AK_ESC_DIAG_CURR_CAL_SAMPLES; i++) {
        (void)ak_esc_diag_cal_sample(&d, INT32_MAX, 40000);
    }
    CHECK(d.cal_state == AK_ESC_DIAG_CAL_FAIL && d.cal_offset_ma == 1000000,
          "extreme sample overflowed");
}

static void test_fault_history_saturation_and_dshot_rate(void)
{
    ak_esc_diag_t d;
    ak_esc_fault_entry_t e;

    ak_esc_diag_init(&d);
    CHECK(ak_esc_diag_dshot_err_per_10k(&d) == -1, "empty rate must be -1");
    CHECK(ak_esc_diag_get_history(&d, 0u, &e) == 0, "empty history");

    /* Record > HISTORY_CAP faults: newest overwrites oldest cleanly. */
    for (unsigned i = 0u; i < 12u; i++) {
        const uint8_t f = (uint8_t)(AK_ESC_DIAG_FAULT_SIGNAL_LOST + (i % 10u));

        ak_esc_diag_record_fault(&d, 1000u + i, f, 4u);
    }
    CHECK(d.hist_count == AK_ESC_DIAG_HISTORY_CAP, "hist_count=%u",
          d.hist_count);
    for (unsigned age = 0u; age < AK_ESC_DIAG_HISTORY_CAP; age++) {
        const unsigned i = 11u - age;

        CHECK(ak_esc_diag_get_history(&d, age, &e) == 1 &&
                  e.timestamp_us == 1000u + i &&
                  e.fault == (uint8_t)(AK_ESC_DIAG_FAULT_SIGNAL_LOST + (i % 10u)),
              "history mismatch at age=%u", age);
    }
    CHECK(ak_esc_diag_get_history(&d, AK_ESC_DIAG_HISTORY_CAP, &e) == 0,
          "out-of-range age succeeded");

    /* Verify uint16_t counter saturation (never wraps to 0). */
    d.desync_count = UINT16_MAX - 1u;
    d.stall_count = UINT16_MAX;
    d.overcurrent_count = UINT16_MAX;
    d.overtemp_count = UINT16_MAX;
    d.hw_trip_count = UINT16_MAX;
    ak_esc_diag_record_fault(&d, 1u, AK_ESC_DIAG_FAULT_DESYNC, 4u);
    ak_esc_diag_record_fault(&d, 2u, AK_ESC_DIAG_FAULT_DESYNC, 4u);
    ak_esc_diag_record_fault(&d, 3u, AK_ESC_DIAG_FAULT_START, 3u);
    ak_esc_diag_record_stall(&d);
    ak_esc_diag_record_fault(&d, 4u, AK_ESC_DIAG_FAULT_OVERCURRENT, 4u);
    ak_esc_diag_record_fault(&d, 5u, AK_ESC_DIAG_FAULT_OVERTEMPERATURE, 4u);
    ak_esc_diag_record_fault(&d, 6u, AK_ESC_DIAG_FAULT_HARDWARE, 4u);
    CHECK(d.desync_count == UINT16_MAX && d.stall_count == UINT16_MAX &&
              d.overcurrent_count == UINT16_MAX &&
              d.overtemp_count == UINT16_MAX && d.hw_trip_count == UINT16_MAX,
          "counter wrapped past UINT16_MAX");

    /* DShot CRC error rate tracking + halving window stays bounded & accurate. */
    ak_esc_diag_reset_counters(&d);
    CHECK(d.desync_count == 0u && d.stall_count == 0u &&
              d.overcurrent_count == 0u && d.overtemp_count == 0u &&
              d.hw_trip_count == 0u && d.dshot_ok_total == 0u &&
              d.dshot_err_total == 0u && ak_esc_diag_dshot_err_per_10k(&d) == -1,
          "reset failed");
    for (unsigned i = 0u; i < 2500u; i++) {
        ak_esc_diag_record_dshot(&d, (i % 10u) != 0u); /* 10% CRC error rate */
    }
    CHECK(d.dshot_ok_total == 2250u && d.dshot_err_total == 250u,
          "dshot totals wrong: ok=%u err=%u", d.dshot_ok_total,
          d.dshot_err_total);
    CHECK(d.dshot_win_ok + d.dshot_win_err < AK_ESC_DIAG_DSHOT_WIN_CAP,
          "dshot window did not halve");
    {
        const int32_t rate = ak_esc_diag_dshot_err_per_10k(&d);

        CHECK(rate >= 950 && rate <= 1050, "rate=%d (expected ~1000)", rate);
    }
    /* uint32_t saturation check. */
    d.dshot_ok_total = UINT32_MAX;
    d.dshot_err_total = UINT32_MAX;
    ak_esc_diag_record_dshot(&d, 1);
    ak_esc_diag_record_dshot(&d, 0);
    CHECK(d.dshot_ok_total == UINT32_MAX && d.dshot_err_total == UINT32_MAX,
          "dshot u32 totals wrapped");
}

static void test_edt_scheduling_priority_and_core_integration(void)
{
    ak_esc_edt_frame_in_t in = {
        .revolution_us = 600u,
        .bus_mv = 16000u,
        .phase_ma_abs = 23000u,
        .temp_c = 63,
        .edt = 1u,
        .have_sense = 1u,
        .running = 1u,
        .status_events = 0u,
    };
    ak_dshot_edt_value_t out;
    unsigned n_erpm = 0u, n_temp = 0u, n_volt = 0u, n_curr = 0u, n_stat = 0u;

    /* Healthy 64-frame cycle: 60 eRPM, 1 T (0), 1 V (16), 1 I (32), 1 S (48). */
    for (uint32_t seq = 0u; seq < 64u; seq++) {
        const uint16_t raw = ak_esc_diag_edt_value(&in, seq);
        const ak_dshot_edt_status_t st = ak_dshot_edt_decode(raw, 1, &out);

        if (st == AK_DSHOT_EDT_OK) {
            if (out.type == AK_DSHOT_EDT_ERPM) {
                n_erpm++;
            } else if (out.type == AK_DSHOT_EDT_TEMPERATURE) {
                CHECK(seq == 0u && out.celsius == 63u, "temp slot");
                n_temp++;
            } else if (out.type == AK_DSHOT_EDT_VOLTAGE) {
                CHECK(seq == 16u && out.millivolts == 16000u, "volt slot");
                n_volt++;
            } else if (out.type == AK_DSHOT_EDT_CURRENT) {
                CHECK(seq == 32u && out.milliamps == 23000u, "curr slot");
                n_curr++;
            }
        } else {
            CHECK(st == AK_DSHOT_EDT_NO_UNIT &&
                      out.type == AK_DSHOT_EDT_STATE_EVENTS && seq == 48u &&
                      out.payload == 0u,
                  "status slot seq=%u st=%d payload=0x%x", seq, st,
                  out.payload);
            n_stat++;
        }
    }
    CHECK(n_erpm == 60u && n_temp == 1u && n_volt == 1u && n_curr == 1u &&
              n_stat == 1u,
          "healthy cadence mismatch: e=%u t=%u v=%u c=%u s=%u", n_erpm, n_temp,
          n_volt, n_curr, n_stat);

    /* Active alert promotes STATE_EVENTS to 9/64 slots without starving T/V/I. */
    in.status_events =
        AK_ESC_DIAG_LOCK_OVERVOLTAGE | AK_ESC_DIAG_LOCK_LINK_BAD;
    n_erpm = n_temp = n_volt = n_curr = n_stat = 0u;
    for (uint32_t seq = 0u; seq < 64u; seq++) {
        const uint16_t raw = ak_esc_diag_edt_value(&in, seq);
        const ak_dshot_edt_status_t st = ak_dshot_edt_decode(raw, 1, &out);

        if (st == AK_DSHOT_EDT_OK) {
            if (out.type == AK_DSHOT_EDT_ERPM) {
                n_erpm++;
            } else if (out.type == AK_DSHOT_EDT_TEMPERATURE) {
                n_temp++;
            } else if (out.type == AK_DSHOT_EDT_VOLTAGE) {
                n_volt++;
            } else if (out.type == AK_DSHOT_EDT_CURRENT) {
                n_curr++;
            }
        } else {
            CHECK(st == AK_DSHOT_EDT_NO_UNIT &&
                      out.type == AK_DSHOT_EDT_STATE_EVENTS &&
                      out.payload == in.status_events,
                  "alert payload mismatch");
            n_stat++;
        }
    }
    CHECK(n_erpm == 52u && n_temp == 1u && n_volt == 1u && n_curr == 1u &&
              n_stat == 9u,
          "alert cadence mismatch: e=%u t=%u v=%u c=%u s=%u", n_erpm, n_temp,
          n_volt, n_curr, n_stat);

    /* Without sense, STATE_EVENTS still reports NO_SENSE immediately. */
    in.have_sense = 0u;
    in.running = 0u;
    in.status_events = AK_ESC_DIAG_LOCK_NO_SENSE;
    CHECK(ak_dshot_edt_decode(ak_esc_diag_edt_value(&in, 4u), 1, &out) ==
                  AK_DSHOT_EDT_NO_UNIT &&
              out.type == AK_DSHOT_EDT_STATE_EVENTS &&
              out.payload == AK_ESC_DIAG_LOCK_NO_SENSE,
          "no-sense urgent status missing");
    CHECK(ak_dshot_edt_decode(ak_esc_diag_edt_value(&in, 0u), 1, &out) ==
              AK_DSHOT_EDT_STOPPED,
          "missing sense emitted bogus temperature");

    /* Core + mailbox parity: status_events propagates through snapshot, and
     * pre-arm lockouts block arming inside ak_esc_t end-to-end. */
    {
        ak_esc_config_t cfg;
        ak_esc_mailbox_t mbox;
        ak_esc_telem_snapshot_t snap;
        rig_t r;

        setup_config(&setups[0], &cfg);
        cfg.bidirectional = 1;
        rig_init(&r, &setups[0].motor, &cfg);
        r.temp_c = -50; /* open NTC sensor */
        r.link_on = 1;
        rig_run_ms(&r, 500u);
        CHECK(r.esc.state == AK_ESC_DISARMED &&
                  (ak_esc_status_events(&r.esc) & AK_ESC_DIAG_LOCK_TEMP_RANGE) !=
                      0u,
              "open NTC did not lock arming: state=%d status=0x%x", r.esc.state,
              ak_esc_status_events(&r.esc));

        r.temp_c = 25;
        rig_run_ms(&r, 400u);
        CHECK(r.esc.state == AK_ESC_IDLE && ak_esc_status_events(&r.esc) == 0u,
              "did not arm once temp recovered: state=%d status=0x%x",
              r.esc.state, ak_esc_status_events(&r.esc));

        /* Hardware trip logs counter + history entry and propagates to mbox. */
        ak_esc_on_hw_fault(&r.esc);
        CHECK(r.esc.diag.hw_trip_count == 1u && r.esc.diag.hist_count == 1u,
              "hw trip not recorded");
        ak_esc_diag_set_hw_fault_active(&r.esc.diag, 1);
        rig_run_ms(&r, 400u);
        CHECK(r.esc.state == AK_ESC_FAULT &&
                  (ak_esc_status_events(&r.esc) & AK_ESC_DIAG_LOCK_HW_FAULT) !=
                      0u,
              "active hw fault did not lock re-arm");
        ak_esc_mailbox_init(&mbox, &r.esc);
        ak_esc_mailbox_read_telem(&mbox, &snap);
        CHECK(snap.status_events == ak_esc_status_events(&r.esc),
              "mailbox snapshot lost status_events");
        CHECK(ak_esc_mailbox_reply_value(&snap, 48u) ==
                  ak_esc_dshot_edt_state_events(snap.status_events) ||
                  !snap.edt,
              "mailbox reply mismatch");
        ak_esc_diag_set_hw_fault_active(&r.esc.diag, 0);
        rig_run_ms(&r, 400u);
        CHECK(r.esc.state == AK_ESC_IDLE, "did not re-arm after hw fault clear");
    }
}

int main(void)
{
    test_prearm_lockouts();
    test_zero_current_calibration_and_reset();
    test_fault_history_saturation_and_dshot_rate();
    test_edt_scheduling_priority_and_core_integration();
    return check_result("test_diag");
}
