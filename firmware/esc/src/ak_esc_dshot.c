/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_dshot.h"

unsigned ak_esc_dshot_decode_edges(const uint32_t *edges, uint32_t timer_hz,
                                   uint16_t *word)
{
    /* Fifteen bit times, first pulse to last pulse, identify the rate. */
    const uint32_t span = edges[30] - edges[0];
    const uint32_t t16 = timer_hz >> 4;
    unsigned rate;

    /* Nominal span >= 120 ticks implies span >= 108; the longest valid span
     * (1.1 * timer_hz / 10000 for DShot150) is strictly below timer_hz / 8192.
     * Bounding span here also guarantees span * 6250 fits in uint32_t. */
    if (span < 108u || span > (timer_hz >> 13)) {
        return 0u;
    }

    /* Compare span against timer_hz / (r * 1000 / 15) +/- 10 % without
     * dividing: for r = 150, expect = t16 / 625, so +/- 10 % is
     * 9 * t16 <= 6250 * span <= 11 * t16. Doubling the rate halves the span. */
    {
        const uint32_t s = span * 6250u;
        const uint32_t lo = t16 * 9u;
        const uint32_t hi = t16 * 11u;

        if (t16 >= 300000u && s >= (lo >> 2) && s <= (hi >> 2)) {
            rate = 600u;
        } else if (t16 >= 150000u && s >= (lo >> 1) && s <= (hi >> 1)) {
            rate = 300u;
        } else if (t16 >= 75000u && s >= lo && s <= hi) {
            rate = 150u;
        } else {
            return 0u;
        }
    }

    /* bit = span / 15 via reciprocal multiply (65536 / 15 = 4369.07). */
    const uint32_t bit = (span * 4369u + 2184u) >> 16;
    const uint32_t quarter = bit >> 2;
    const uint32_t period_min = bit - quarter;
    const uint32_t period_range = 2u * quarter;
    /* A 0 is 37.5 % of the bit and a 1 is 75 %; accept 20 %..90 %. */
    const uint32_t fifth = (bit * 51u) >> 8;
    const uint32_t high_min = fifth;
    const uint32_t high_range = bit - (fifth >> 1) - fifth;
    const uint32_t high_mid = (bit * 9u + 15u) >> 4;

    uint32_t value = 1u << 16;
    const uint32_t *e = edges;
    uint32_t start = e[0];

    do {
        const uint32_t high = e[1] - start;
        const uint32_t next = e[2];
        const uint32_t period = next - start;

        if (period - period_min > period_range ||
            high - high_min > high_range) {
            return 0u;
        }
        value <<= 1;
        if (high >= high_mid) {
            value |= 1u;
        }
        start = next;
        e += 2;
    } while ((int32_t)value >= 0);

    {
        const uint32_t high = e[1] - start;

        if (high - high_min > high_range) {
            return 0u;
        }
        value <<= 1;
        if (high >= high_mid) {
            value |= 1u;
        }
    }

    *word = (uint16_t)value;
    return rate;
}

int ak_esc_dshot_parse(uint16_t word, int bidirectional, ak_esc_frame_t *frame)
{
    const unsigned data = (unsigned)word >> 4;
    unsigned crc = (data ^ (data >> 4) ^ (data >> 8)) & 0x0Fu;

    if (bidirectional) {
        crc ^= 0x0Fu;
    }
    if (crc != (word & 0x0Fu)) {
        return 0;
    }
    frame->value = (uint16_t)(data >> 1);
    frame->telemetry = (uint8_t)(data & 1u);
    return 1;
}

uint16_t ak_esc_dshot_erpm_value(uint32_t period_us)
{
    /* eee mmmmmmmmm: period = mantissa << exponent. Using the smallest
     * exponent keeps bit 8 set whenever the exponent is not zero, which is how
     * extended telemetry tells an eRPM from another type. */
    unsigned exponent = 0u;
    uint32_t mantissa = period_us;

    if (period_us == 0u || period_us >= (511u << 7)) {
        return AK_ESC_REPLY_STOPPED;
    }
    while (mantissa > 511u) {
        exponent++;
        mantissa = (period_us + (1u << (exponent - 1u))) >> exponent;
    }
    return (uint16_t)((exponent << 9) | mantissa);
}

static uint16_t edt_value(unsigned type, uint32_t payload)
{
    return (uint16_t)((type << 8) | (payload > 255u ? 255u : payload));
}

uint16_t ak_esc_dshot_edt_temperature(int16_t temp_c)
{
    return edt_value(0x2u, temp_c < 0 ? 0u : (uint32_t)temp_c);
}

/* Exact x / 250 for 0 <= x < 63750 (255 * 250); clamps above that. */
static uint32_t div250_clamped(uint32_t x)
{
    if (x >= 255u * 250u) {
        return 255u;
    }
    return (x * 67109u) >> 24;
}

uint16_t ak_esc_dshot_edt_voltage(uint32_t bus_mv)
{
    return edt_value(0x4u, div250_clamped(bus_mv));
}

uint16_t ak_esc_dshot_edt_current(uint32_t current_ma)
{
    return edt_value(0x6u, div250_clamped(current_ma >> 2));
}

uint16_t ak_esc_dshot_edt_state_events(uint8_t events)
{
    return edt_value(0xEu, events);
}

uint32_t ak_esc_dshot_reply_levels(uint16_t value)
{
    /* 5-bit GCR symbols, bit-reversed so bit 0 is transmitted first. */
    static const uint8_t gcr_rev[16] = {0x13, 0x1B, 0x09, 0x19, 0x17, 0x15,
                                        0x0D, 0x1D, 0x0B, 0x12, 0x0A, 0x1A,
                                        0x0F, 0x16, 0x0E, 0x1E};
    const unsigned data = value & 0x0FFFu;
    const unsigned crc = (~(data ^ (data >> 4) ^ (data >> 8))) & 0x0Fu;
    uint32_t s = (uint32_t)gcr_rev[data >> 8] |
                 ((uint32_t)gcr_rev[(data >> 4) & 0x0Fu] << 5) |
                 ((uint32_t)gcr_rev[data & 0x0Fu] << 10) |
                 ((uint32_t)gcr_rev[crc] << 15);

    /* A 1 in the symbol stream is a change of level (prefix XOR). The start
     * bit is the first fall from the idle high, so bit 0 is always low. */
    s ^= s << 1;
    s ^= s << 2;
    s ^= s << 4;
    s ^= s << 8;
    s ^= s << 16;
    return (s << 1) & 0x1FFFFEu;
}
