/*
 * End-to-end host integration tests for the bidirectional DShot reply chain:
 * GCR wire edges -> ak_dshot_bidir_decode -> ak_dshot_telem_update /
 * ak_dshot_edt_update -> ak_rpm_filter -> ak_motor_health, plus edge-case
 * hardening checks for overflow, non-finite inputs, stale/wrapped clocks, and
 * pole counts.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/filter/ak_rpm_filter.h"
#include "../src/core/flight/ak_dshot_bidir.h"
#include "../src/core/flight/ak_dshot_edt.h"
#include "../src/core/flight/ak_dshot_gcr.h"
#include "../src/core/flight/ak_motor_health.h"
#include "../src/core/flight/ak_output.h"

#define CHAIN_PI      3.14159265358979323846
#define CHAIN_FS      4000.0f
#define CHAIN_TIMER   84000000u
#define CHAIN_KHZ     300u
#define CHAIN_POLES   14u
#define CHAIN_NSAMP   2048

static const char *const gcr_sym[16] = {
    "11001", "11011", "10010", "10011", "11101", "10101", "10110", "10111",
    "11010", "01001", "01010", "01011", "11110", "01101", "01110", "01111",
};

/* Encode a 12-bit reply payload into 21 NRZI edge transitions (starting near a
 * 16-bit timer wrap when `start_tick` is high) so capture exercises wrap too. */
static unsigned encode_reply_edges(uint16_t value12, int corrupt_crc,
                                   int corrupt_symbol, uint16_t start_tick,
                                   uint32_t bit_ticks, uint16_t *edges)
{
    uint16_t word = (uint16_t)(value12 << 4);
    uint8_t crc = (uint8_t)(ak_dshot_gcr_fold(word) ^ AK_DSHOT_GCR_FOLD_OK);
    uint8_t gcr_bits[AK_DSHOT_GCR_BITS];
    uint8_t wire[AK_DSHOT_GCR_BITS];
    uint8_t prev = 1u; /* idle high */
    uint16_t tick = start_tick;
    unsigned count = 0u;

    if (corrupt_crc) {
        crc ^= 0x01u;
    }
    word = (uint16_t)(word | crc);

    gcr_bits[0] = 1u;
    for (unsigned s = 0u; s < 4u; s++) {
        uint8_t nibble = (uint8_t)((word >> (12u - 4u * s)) & 0x0Fu);
        for (unsigned k = 0u; k < 5u; k++) {
            gcr_bits[1u + 5u * s + k] = (uint8_t)(gcr_sym[nibble][k] - '0');
        }
    }
    if (corrupt_symbol) {
        /* 00000 is not a valid GCR code. */
        for (unsigned k = 0u; k < 5u; k++) {
            gcr_bits[6u + k] = 0u;
        }
    }

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        uint8_t level = (uint8_t)(prev ^ gcr_bits[i]);
        wire[i] = level;
        prev = level;
    }

    prev = 1u;
    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        if (wire[i] != prev) {
            edges[count++] = tick;
            prev = wire[i];
        }
        tick = (uint16_t)(tick + (uint16_t)bit_ticks);
    }
    if (prev == 0u) {
        edges[count++] = tick;
    }
    return count;
}

/* Pack an electrical RPM into the nearest legal 12-bit DShot period field. */
static uint16_t encode_erpm_value(uint32_t erpm)
{
    uint32_t period;
    unsigned exp = 0u;

    if (erpm == 0u) {
        return 0x0FFFu;
    }
    period = (60000000u + erpm / 2u) / erpm;
    if (period == 0u) {
        period = 1u;
    }
    while (period > 511u && exp < 7u) {
        period = (period + 1u) >> 1;
        exp++;
    }
    if (exp == 7u && period >= 511u) {
        period = 510u; /* 511 << 7 is the stopped sentinel 0x0fff */
    }
    return (uint16_t)((exp << 9) | (period & 0x01FFu));
}

static void refresh_bank(ak_rpm_filter_t *r)
{
    const unsigned notches = (unsigned)r->motors * (unsigned)r->harmonics;
    const unsigned calls =
        (notches + r->updates_per_call - 1u) / r->updates_per_call;

    for (unsigned i = 0u; i < calls; i++) {
        (void)ak_rpm_filter_update(r);
    }
}

static double notch_gain_db(ak_rpm_filter_t *r, double hz)
{
    double sum_s = 0.0;
    double sum_c = 0.0;

    for (int i = 0; i < 2 * CHAIN_NSAMP; i++) {
        double w = 2.0 * CHAIN_PI * hz * (double)i / (double)CHAIN_FS;
        float g[3] = { (float)sin(w), 0.0f, 0.0f };

        (void)ak_rpm_filter_update(r);
        ak_rpm_filter_apply(r, g);
        if (i >= CHAIN_NSAMP) {
            sum_s += (double)g[0] * sin(w);
            sum_c += (double)g[0] * cos(w);
        }
    }
    return 20.0 * log10(2.0 * sqrt(sum_s * sum_s + sum_c * sum_c) /
                        (double)CHAIN_NSAMP);
}

static int feed_chain_frame(const uint16_t *edges, unsigned count,
                            uint32_t bit_ticks, ak_dshot_telem_t *telem,
                            ak_dshot_edt_t *edt, ak_rpm_filter_t *rpm,
                            ak_motor_health_t *health, uint8_t motor,
                            float command, uint32_t now_ms,
                            ak_dshot_edt_value_t *decoded_out)
{
    uint16_t value = 0u;
    ak_dshot_reply_t reply =
        ak_dshot_bidir_decode(edges, count, bit_ticks, &value);
    ak_dshot_edt_status_t est;
    ak_dshot_edt_value_t ev;
    ak_motor_health_reply_t hr;

    memset(&ev, 0, sizeof ev);
    memset(&hr, 0, sizeof hr);

    if (reply == AK_DSHOT_REPLY_OK) {
        int edt_on = ak_dshot_edt_enabled(edt, motor);

        est = ak_dshot_edt_update(edt, motor, value, 1, now_ms);
        (void)ak_dshot_edt_decode(value, edt_on, &ev);
        if (ev.type == AK_DSHOT_EDT_ERPM) {
            ak_dshot_telem_update(telem, reply, value, now_ms);
            if (est == AK_DSHOT_EDT_OK || est == AK_DSHOT_EDT_STOPPED) {
                ak_rpm_filter_set_erpm(rpm, motor, ev.erpm, 1);
            } else {
                ak_rpm_filter_set_erpm(rpm, motor, 0u, 0);
            }
        }
        hr.replied = 1u;
        hr.status = est;
        hr.type = ev.type;
        hr.erpm = ev.erpm;
    } else {
        (void)ak_dshot_edt_update(edt, motor, 0u, 0, now_ms);
        ak_dshot_telem_update(telem, reply, 0u, now_ms);
        ak_rpm_filter_set_erpm(rpm, motor, 0u, 0);
        hr.replied = (uint8_t)(reply != AK_DSHOT_REPLY_MISSING);
        hr.status = AK_DSHOT_EDT_BAD_FRAME;
    }

    (void)ak_motor_health_update(health, motor, command, &hr, now_ms);
    if (decoded_out != 0) {
        *decoded_out = ev;
    }
    return (int)reply;
}

static void test_end_to_end_chain(void)
{
    const uint32_t bit_ticks =
        ak_dshot_bidir_reply_bit_ticks(CHAIN_TIMER, CHAIN_KHZ);
    const uint16_t cmd_frame = ak_dshot_bidir_frame(ak_dshot_pack(1000u, 1));
    ak_dshot_telem_t telem;
    ak_dshot_edt_t edt;
    ak_rpm_filter_t rpm;
    ak_motor_health_t health;
    uint16_t edges[AK_DSHOT_BIDIR_EDGES];
    uint32_t now_ms = 1000u;
    ak_dshot_edt_value_t ev;

    /* 500 Hz mechanical on 14 poles -> 210 000 eRPM (exact FFT bin on 4 kHz/2048). */
    const uint16_t val_500hz = encode_erpm_value(210000u);
    const uint16_t val_temp0 = 0x0200u;   /* 0 C */
    const uint16_t val_temp72 = 0x0248u;  /* 72 C */
    const uint16_t val_vbat = 0x0460u;    /* 96 * 250 mV = 24.0 V */
    const uint16_t val_curr = 0x061Eu;    /* 30 * 1000 mA = 30.0 A */
    const uint16_t val_debug = 0x08ABu;   /* ESC-defined */
    const uint16_t val_stopped = 0x0FFFu;
    const uint16_t val_desync = encode_erpm_value(630000u); /* 3x speed */

    expect("bidir command frame inverts checksum fold to 0xF",
           ak_dshot_gcr_fold(cmd_frame) == AK_DSHOT_GCR_FOLD_OK);
    expect("bidir reply bit ticks are exact at 84 MHz / DShot300",
           bit_ticks == 224u);

    ak_dshot_telem_reset(&telem);
    ak_dshot_edt_init(&edt, 4u, 1);
    ak_rpm_filter_init(&rpm, CHAIN_FS, 4u, CHAIN_POLES, 2u, 100.0f, 100.0f,
                       3.0f, 0.0f);
    ak_motor_health_init(&health, 4u);

    /* 1. Learn healthy baseline over 2 s across a 16-bit timer wrap. */
    {
        int all_ok = 1;
        for (int i = 0; i < 2000; i++) {
            uint16_t start = (uint16_t)(0xFF00u + (uint16_t)i);
            unsigned n = encode_reply_edges(val_500hz, 0, 0, start, bit_ticks,
                                            edges);
            now_ms += 1u;
            if (feed_chain_frame(edges, n, bit_ticks, &telem, &edt, &rpm,
                                 &health, 0u, 0.5f, now_ms, &ev) !=
                AK_DSHOT_REPLY_OK) {
                all_ok = 0;
            }
        }
        expect("all 2000 healthy eRPM replies decode cleanly across timer wrap",
               all_ok);
    }
    refresh_bank(&rpm);

    expect("telemetry reports valid high eRPM (>65535) whole",
           ak_dshot_telem_state(&telem, now_ms) == AK_DSHOT_TELEM_VALID &&
               telem.erpm > 200000u &&
               edt.motor[0].value[AK_DSHOT_EDT_ERPM] == telem.erpm);
    expect("RPM notch fundamental tracks decoded GCR eRPM (~500 Hz)",
           fabs((double)ak_rpm_filter_notch_hz(&rpm, 0u, 0u) - 500.0) < 1.5);
    expect("RPM notch second harmonic tracks 2x decoded eRPM (~1000 Hz)",
           fabs((double)ak_rpm_filter_notch_hz(&rpm, 0u, 1u) - 1000.0) < 3.0);
    expect("fundamental notch nulls 500 Hz tone",
           notch_gain_db(&rpm, 500.0) < -40.0);
    expect("second harmonic notch nulls 1000 Hz tone",
           notch_gain_db(&rpm, 1000.0) < -40.0);
    expect("motor health is OK with learned gain near 420k eRPM/unit",
           ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_OK &&
               fabs((double)ak_motor_health_gain(&health, 0u) - 420000.0) <
                   5000.0);

    /* 2. Interleave EDT temp/voltage/current/debug frames through GCR decode. */
    {
        uint16_t edt_frames[] = {
            val_temp0, val_temp72, val_vbat, val_curr, val_debug
        };
        for (unsigned i = 0u; i < 5u; i++) {
            unsigned n = encode_reply_edges(edt_frames[i], 0, 0, 100u,
                                            bit_ticks, edges);
            now_ms += 1u;
            (void)feed_chain_frame(edges, n, bit_ticks, &telem, &edt, &rpm,
                                   &health, 0u, 0.5f, now_ms, &ev);
        }
        expect("EDT temperature/voltage/current/debug decode via GCR wire edges",
               (edt.motor[0].seen & (1u << AK_DSHOT_EDT_TEMPERATURE)) != 0u &&
                   edt.motor[0].value[AK_DSHOT_EDT_TEMPERATURE] == 72u &&
                   edt.motor[0].max_temp == 72u &&
                   edt.motor[0].value[AK_DSHOT_EDT_VOLTAGE] == 0x60u &&
                   edt.motor[0].value[AK_DSHOT_EDT_VOLTAGE] *
                           AK_DSHOT_EDT_MV_PER_COUNT ==
                       24000u &&
                   edt.motor[0].value[AK_DSHOT_EDT_CURRENT] *
                           AK_DSHOT_EDT_MA_PER_COUNT ==
                       30000u &&
                   edt.motor[0].value[AK_DSHOT_EDT_DEBUG1] == 0xABu);
        expect("EDT non-eRPM frames leave health OK and notch frequency intact",
               ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_OK &&
                   fabs((double)ak_rpm_filter_notch_hz(&rpm, 0u, 0u) - 500.0) <
                       1.5);
    }

    /* 3. Single missed reply keeps telemetry VALID; CRC/bad-symbol surface then hold notch. */
    {
        float held_hz = ak_rpm_filter_notch_hz(&rpm, 0u, 0u);
        uint16_t edges_crc[AK_DSHOT_BIDIR_EDGES];
        uint16_t edges_sym[AK_DSHOT_BIDIR_EDGES];
        unsigned n_crc = encode_reply_edges(val_500hz, 1, 0, 200u, bit_ticks,
                                            edges_crc);
        unsigned n_sym = encode_reply_edges(val_500hz, 0, 1, 200u, bit_ticks,
                                            edges_sym);

        now_ms += 1u;
        (void)feed_chain_frame(edges, 0u, bit_ticks, &telem, &edt, &rpm,
                               &health, 0u, 0.5f, now_ms, &ev);
        expect("single missing reply leaves current telemetry VALID",
               ak_dshot_telem_state(&telem, now_ms) == AK_DSHOT_TELEM_VALID);

        now_ms += 1u;
        (void)feed_chain_frame(edges_crc, n_crc, bit_ticks, &telem, &edt, &rpm,
                               &health, 0u, 0.5f, now_ms, &ev);
        expect("single bad CRC surfaces BAD_CHECKSUM",
               ak_dshot_telem_state(&telem, now_ms) ==
                   AK_DSHOT_TELEM_BAD_CHECKSUM);

        now_ms += 1u;
        (void)feed_chain_frame(edges_sym, n_sym, bit_ticks, &telem, &edt, &rpm,
                               &health, 0u, 0.5f, now_ms, &ev);
        expect("bad GCR symbol surfaces BAD_FRAME and holds notch center",
               ak_dshot_telem_state(&telem, now_ms) ==
                       AK_DSHOT_TELEM_BAD_FRAME &&
                   rpm.invalid[0] == 3u &&
                   ak_rpm_filter_notch_hz(&rpm, 0u, 0u) == held_hz);
    }

    /* 4. Sustained dropped frames (>1 s EDT window) flag NO_TELEMETRY and STALE. */
    for (int i = 0; i < 1100; i++) {
        now_ms += 1u;
        (void)feed_chain_frame(edges, 0u, bit_ticks, &telem, &edt, &rpm,
                               &health, 0u, 0.5f, now_ms, &ev);
    }
    expect("sustained dropped frames flag NO_TELEMETRY and STALE",
           ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_NO_TELEMETRY &&
               ak_dshot_telem_state(&telem, now_ms) == AK_DSHOT_TELEM_STALE &&
               ak_dshot_edt_quality_per_10k(&edt.motor[0].quality) == 10000);

    /* 5. Desync / thrown-propeller racing eRPM flags OFF_MODEL without chasing gain. */
    {
        float baseline_gain = ak_motor_health_gain(&health, 0u);
        unsigned n = encode_reply_edges(val_desync, 0, 0, 300u, bit_ticks,
                                        edges);
        for (int i = 0; i < 600; i++) {
            now_ms += 1u;
            (void)feed_chain_frame(edges, n, bit_ticks, &telem, &edt, &rpm,
                                   &health, 0u, 0.5f, now_ms, &ev);
        }
        expect("3x desync eRPM flags OFF_MODEL and preserves learned gain",
               ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_OFF_MODEL &&
                   fabs((double)ak_motor_health_gain(&health, 0u) -
                        (double)baseline_gain) < 1.0);
    }

    /* 6. Commanded stopped sentinel (0x0fff) flags STALLED and fades notch out. */
    {
        unsigned n = encode_reply_edges(val_stopped, 0, 0, 400u, bit_ticks,
                                        edges);
        for (int i = 0; i < 600; i++) {
            now_ms += 1u;
            (void)feed_chain_frame(edges, n, bit_ticks, &telem, &edt, &rpm,
                                   &health, 0u, 0.5f, now_ms, &ev);
        }
        refresh_bank(&rpm);
        expect("stopped sentinel flags STALLED over OFF_MODEL and fades notch",
               ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_STALLED &&
                   ak_rpm_filter_notch_weight(&rpm, 0u, 0u) == 0.0f &&
                   telem.erpm == 0u);
    }

    /* 7. Recovery via idle -> healthy eRPM restores OK and tracks notch again. */
    {
        unsigned n = encode_reply_edges(val_500hz, 0, 0, 500u, bit_ticks,
                                        edges);
        for (int i = 0; i < 100; i++) {
            now_ms += 1u;
            (void)ak_motor_health_update(&health, 0u, 0.0f, 0, now_ms);
        }
        for (int i = 0; i < 200; i++) {
            now_ms += 1u;
            (void)feed_chain_frame(edges, n, bit_ticks, &telem, &edt, &rpm,
                                   &health, 0u, 0.5f, now_ms, &ev);
        }
        refresh_bank(&rpm);
        expect("recovery restores VALID telemetry, OK health, and ~500 Hz notch",
               ak_dshot_telem_state(&telem, now_ms) == AK_DSHOT_TELEM_VALID &&
                   ak_motor_health_of(&health, 0u) == AK_MOTOR_HEALTH_OK &&
                   fabs((double)ak_rpm_filter_notch_hz(&rpm, 0u, 0u) - 500.0) <
                       1.5);
    }
}

static void test_dshot_edge_hardening(void)
{
    /* 1. ak_dshot_rpm overflow & pole-count boundary cases. */
    expect("ak_dshot_rpm avoids uint32 overflow above UINT32_MAX / 2",
           ak_dshot_rpm(0xFFFFFFFFu, 2u) == 0xFFFFFFFFu &&
               ak_dshot_rpm(0x80000000u, 3u) == 1431655765u &&
               ak_dshot_rpm(0xFFFFFFFFu, 0xFFFFFFFFu) == 2u &&
               ak_dshot_rpm(10000u, 0u) == 0u &&
               ak_dshot_rpm(10000u, 1u) == 0u);

    /* 2. EDT refuses >12-bit values even when edt_enabled is 1. */
    {
        ak_dshot_edt_value_t val;

        expect("EDT refuses 16-bit word when extended mode is enabled",
               ak_dshot_edt_decode(0x1234u, 1, &val) == AK_DSHOT_EDT_BAD_ERPM &&
                   val.erpm == 0u && val.celsius == 0u && val.payload == 0u);
    }

    /* 3. EDT quality_per_10k avoids uint32 overflow past 429496 packets. */
    {
        ak_dshot_edt_quality_t q;

        ak_dshot_edt_quality_init(&q);
        q.packet_sum = 1000000u;
        q.invalid_sum = 500000u;
        expect("EDT quality_per_10k handles 1M packet sum without wrap",
               ak_dshot_edt_quality_per_10k(&q) == 5000);
        q.invalid_sum = 1000000u;
        expect("EDT quality_per_10k returns 10000 for 100% invalid at 1M",
               ak_dshot_edt_quality_per_10k(&q) == 10000);
    }

    /* 4. Telemetry stale check across 32-bit millisecond clock wrap. */
    {
        ak_dshot_telem_t t;

        ak_dshot_telem_reset(&t);
        ak_dshot_telem_update(&t, AK_DSHOT_REPLY_OK, 0x5F4u, 0xFFFFFFF0u);
        expect("telemetry valid across 32-bit wrap inside stale window",
               ak_dshot_telem_state(&t, 0x00000010u) == AK_DSHOT_TELEM_VALID);
        expect("telemetry stale across 32-bit wrap past stale window",
               ak_dshot_telem_state(&t, 0x00000060u) == AK_DSHOT_TELEM_STALE);
    }

    /* 5. RPM filter refuses bad Q, non-finite fade/loop_hz, and handles +Inf lpf. */
    {
        ak_rpm_filter_t r;
        float g[3] = { 1.0f, -0.5f, 0.25f };

        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, 100.0f,
                           0.0f, 0.0f);
        expect("RPM filter refuses Q=0",
               r.enabled == 0u && r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, 100.0f,
                           -2.0f, 0.0f);
        expect("RPM filter refuses negative Q",
               r.enabled == 0u && r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, 100.0f,
                           nanf(""), 0.0f);
        expect("RPM filter refuses NaN Q",
               r.enabled == 0u && r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, 100.0f,
                           INFINITY, 0.0f);
        expect("RPM filter refuses +Inf Q",
               r.enabled == 0u && r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, INFINITY,
                           3.0f, 0.0f);
        expect("RPM filter refuses +Inf fade_hz",
               r.enabled == 0u && r.off == (uint8_t)AK_RPM_FILTER_OFF_BAND);
        ak_rpm_filter_init(&r, 1.0e-30f, 1u, CHAIN_POLES, 1u, 1.0e-32f, 0.0f,
                           3.0f, 0.0f);
        expect("RPM filter handles tiny loop_hz without overflow UB",
               r.enabled == 1u && r.updates_per_call == 1u);
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, CHAIN_POLES, 1u, 100.0f, 100.0f,
                           3.0f, INFINITY);
        expect("RPM filter treats +Inf lpf_hz as pass-through",
               r.enabled == 1u && r.freq_lpf[0].p == 0.0f);
        ak_rpm_filter_apply(&r, g);
        expect("RPM filter leaves gyro finite",
               isfinite(g[0]) && isfinite(g[1]) && isfinite(g[2]));
        ak_rpm_filter_init(&r, CHAIN_FS, 1u, 0xFFFFFFFFu, 1u, 100.0f, 100.0f,
                           3.0f, 0.0f);
        ak_rpm_filter_set_erpm(&r, 0u, 60000000u, 1);
        refresh_bank(&r);
        expect("RPM filter handles huge pole count cleanly",
               r.enabled == 1u && isfinite(ak_rpm_filter_notch_hz(&r, 0u, 0u)) &&
                   ak_rpm_filter_notch_weight(&r, 0u, 0u) == 0.0f);
    }

    /* 6. Motor health rejects NaN/+Inf commands and long gap / backwards clock wrap. */
    {
        ak_motor_health_t h;
        ak_motor_health_reply_t r;

        memset(&r, 0, sizeof r);
        r.replied = 1u;
        r.status = AK_DSHOT_EDT_OK;
        r.type = AK_DSHOT_EDT_ERPM;
        r.erpm = 20000u;

        ak_motor_health_init(&h, 1u);
        expect("motor health treats NaN command as IDLE",
               ak_motor_health_update(&h, 0u, nanf(""), &r, 100u) ==
                   AK_MOTOR_HEALTH_IDLE);
        expect("motor health treats +Inf command as IDLE",
               ak_motor_health_update(&h, 0u, INFINITY, &r, 101u) ==
                   AK_MOTOR_HEALTH_IDLE);
        (void)ak_motor_health_update(&h, 0u, 0.5f, &r, 200u);
        (void)ak_motor_health_update(&h, 0u, 0.5f, &r, 3000u);
        expect("motor health does not mature gain_valid across a >500 ms stall",
               ak_motor_health_gain(&h, 0u) == 0.0f);
        (void)ak_motor_health_update(&h, 0u, 0.5f, &r, 2900u);
        expect("motor health ignores backwards clock wrap for gain_valid",
               ak_motor_health_gain(&h, 0u) == 0.0f);
    }
}

void test_dshot_chain(void)
{
    test_end_to_end_chain();
    test_dshot_edge_hardening();
}
