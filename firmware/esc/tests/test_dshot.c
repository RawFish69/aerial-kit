/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DShot frames in and replies out, against the flight controller's own code. */
#include <stdlib.h>

#include "ak_dshot_edt.h"
#include "ak_dshot_gcr.h"
#include "ak_output.h"
#include "check.h"
#include "rig.h"

static void frames(void)
{
    static const unsigned rates[3] = {150u, 300u, 600u};
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    ak_esc_frame_t frame;
    uint16_t word;

    /* Worked by hand: throttle 1046 without telemetry is 0x82C6, and 0x82C9
     * with the bidirectional (inverted) checksum. */
    CHECK(ak_esc_dshot_parse(0x82C6u, 0, &frame) && frame.value == 1046u &&
              frame.telemetry == 0u,
          "known frame");
    CHECK(ak_esc_dshot_parse(0x82C9u, 1, &frame) && frame.value == 1046u,
          "known inverted frame");
    CHECK(!ak_esc_dshot_parse(0x82C6u, 1, &frame), "wrong checksum sense");
    CHECK(!ak_esc_dshot_parse(0x82C9u, 0, &frame), "wrong checksum sense");

    for (unsigned r = 0u; r < 3u; r++) {
        unsigned bad = 0u;

        for (unsigned value = 0u; value <= 2047u; value++) {
            for (int tele = 0; tele < 2; tele++) {
                const uint16_t sent = ak_dshot_pack((uint16_t)value, tele);

                /* Start near the top so the capture counter wraps. */
                rig_frame_edges(sent, rates[r], 0xFFFFFF00u, edges);
                if (ak_esc_dshot_decode_edges(edges, RIG_CAPTURE_HZ, &word) !=
                        rates[r] ||
                    word != sent || !ak_esc_dshot_parse(word, 0, &frame) ||
                    frame.value != value || frame.telemetry != tele) {
                    bad++;
                }
            }
        }
        CHECK(bad == 0u, "DShot%u: %u frames wrong", rates[r], bad);
    }

    /* Every single bit error in a frame is caught by the checksum. */
    for (unsigned bit = 0u; bit < 16u; bit++) {
        const uint16_t sent = ak_dshot_pack(1234u, 0);

        CHECK(!ak_esc_dshot_parse((uint16_t)(sent ^ (1u << bit)), 0, &frame),
              "bit %u", bit);
    }

    /* Pulses that are not DShot. */
    rig_frame_edges(ak_dshot_pack(500u, 0), 600u, 100u, edges);
    edges[9] += 20u; /* stretched pulse */
    edges[9] = edges[10] - 1u;
    CHECK(ak_esc_dshot_decode_edges(edges, RIG_CAPTURE_HZ, &word) == 0u,
          "bad pulse width");
    rig_frame_edges(ak_dshot_pack(500u, 0), 600u, 100u, edges);
    edges[12] += 30u; /* a late bit */
    edges[13] += 30u;
    CHECK(ak_esc_dshot_decode_edges(edges, RIG_CAPTURE_HZ, &word) == 0u,
          "bad bit period");
    rig_frame_edges(ak_dshot_pack(500u, 0), 600u, 100u, edges);
    CHECK(ak_esc_dshot_decode_edges(edges, 4u * RIG_CAPTURE_HZ, &word) == 0u,
          "wrong rate");
    CHECK(ak_esc_dshot_decode_edges(edges, 1000000u, &word) == 0u,
          "timer too coarse");

    /* Random edge soup must never get through decode and checksum often. */
    unsigned accepted = 0u;
    srand(1);
    for (unsigned n = 0u; n < 20000u; n++) {
        uint32_t t = 0u;

        for (unsigned i = 0u; i < AK_ESC_DSHOT_EDGES; i++) {
            t += 5u + (uint32_t)(rand() % 100);
            edges[i] = t;
        }
        if (ak_esc_dshot_decode_edges(edges, RIG_CAPTURE_HZ, &word) != 0u &&
            ak_esc_dshot_parse(word, 0, &frame)) {
            accepted++;
        }
    }
    CHECK(accepted == 0u, "%u random captures accepted", accepted);
}

static void replies(void)
{
    unsigned bad = 0u;
    uint16_t back;

    for (unsigned value = 0u; value <= 0x0FFFu; value++) {
        if (!rig_decode_reply(ak_esc_dshot_reply_levels((uint16_t)value),
                              &back) ||
            back != value) {
            bad++;
        }
    }
    CHECK(bad == 0u, "%u of 4096 reply values did not round trip", bad);

    /* Periods: what the flight controller reads is within the format's own
     * resolution, and stays an eRPM once extended telemetry is on. */
    bad = 0u;
    for (uint32_t period = 20u; period < 65000u; period++) {
        const uint16_t value = ak_esc_dshot_erpm_value(period);
        const uint32_t got = ak_dshot_period_us(value);
        const uint32_t error = got > period ? got - period : period - got;

        if (error * 512u > period + 512u ||
            !ak_dshot_edt_is_erpm(value, 1)) {
            bad++;
        }
    }
    CHECK(bad == 0u, "%u periods wrong", bad);

    uint32_t erpm = 0u;
    CHECK(ak_dshot_erpm_from_value(ak_esc_dshot_erpm_value(600u), &erpm) ==
                  AK_DSHOT_ERPM_TURNING &&
              erpm == 100000u,
          "600 us is 100000 eRPM, got %u", erpm);
    CHECK(ak_dshot_erpm_from_value(ak_esc_dshot_erpm_value(0u), &erpm) ==
              AK_DSHOT_ERPM_STOPPED,
          "stopped");
    CHECK(ak_esc_dshot_erpm_value(1000000u) == AK_ESC_REPLY_STOPPED,
          "too slow to say");

    ak_dshot_edt_value_t out;
    CHECK(ak_dshot_edt_decode(ak_esc_dshot_edt_temperature(63), 1, &out) ==
                  AK_DSHOT_EDT_OK &&
              out.type == AK_DSHOT_EDT_TEMPERATURE && out.celsius == 63u,
          "temperature");
    CHECK(ak_dshot_edt_decode(ak_esc_dshot_edt_voltage(16000u), 1, &out) ==
                  AK_DSHOT_EDT_OK &&
              out.type == AK_DSHOT_EDT_VOLTAGE && out.millivolts == 16000u,
          "voltage");
    CHECK(ak_dshot_edt_decode(ak_esc_dshot_edt_current(23000u), 1, &out) ==
                  AK_DSHOT_EDT_OK &&
              out.type == AK_DSHOT_EDT_CURRENT && out.milliamps == 23000u,
          "current");
    CHECK(ak_dshot_edt_decode(ak_esc_dshot_edt_temperature(-10), 1, &out) ==
                  AK_DSHOT_EDT_OK &&
              out.celsius == 0u,
          "negative temperature clamps");
}

int main(void)
{
    frames();
    replies();
    return check_result("test_dshot");
}
