/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_dshot.h"

unsigned ak_esc_dshot_decode_edges(const uint32_t *edges, uint32_t timer_hz,
                                   uint16_t *word)
{
    /* Fifteen bit times, first pulse to last pulse, identify the rate. */
    const uint32_t span = edges[30] - edges[0];
    unsigned rate = 0u;
    uint32_t nominal = 0u;

    for (unsigned r = 150u; r <= 600u; r *= 2u) {
        const uint32_t expect = timer_hz / (r * 1000u / 15u);
        if (span >= expect - expect / 10u && span <= expect + expect / 10u) {
            rate = r;
            nominal = expect;
        }
    }
    if (rate == 0u || nominal < 15u * 8u) {
        return 0u; /* not DShot, or too coarse a timer to tell the bits apart */
    }

    const uint32_t bit = span / 15u;
    uint16_t value = 0u;

    for (unsigned i = 0u; i < 16u; i++) {
        const uint32_t high = edges[2u * i + 1u] - edges[2u * i];

        if (i < 15u) {
            const uint32_t period = edges[2u * i + 2u] - edges[2u * i];
            if (period < bit - bit / 4u || period > bit + bit / 4u) {
                return 0u;
            }
        }
        /* A 0 is 37.5 % of the bit and a 1 is 75 %. */
        if (high < bit / 5u || high > bit - bit / 10u) {
            return 0u;
        }
        value = (uint16_t)(((uint32_t)value << 1) |
                           (high * 16u >= bit * 9u ? 1u : 0u));
    }

    *word = value;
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

uint16_t ak_esc_dshot_edt_voltage(uint32_t bus_mv)
{
    return edt_value(0x4u, bus_mv / 250u);
}

uint16_t ak_esc_dshot_edt_current(uint32_t current_ma)
{
    return edt_value(0x6u, current_ma / 1000u);
}

uint32_t ak_esc_dshot_reply_levels(uint16_t value)
{
    static const uint8_t gcr[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15,
                                    0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B,
                                    0x1E, 0x0D, 0x0E, 0x0F};
    const unsigned data = value & 0x0FFFu;
    const unsigned crc = (~(data ^ (data >> 4) ^ (data >> 8))) & 0x0Fu;
    const unsigned word = (data << 4) | crc;
    uint32_t symbols = 0u;

    for (unsigned i = 0u; i < 4u; i++) {
        symbols = (symbols << 5) | gcr[(word >> (12u - 4u * i)) & 0x0Fu];
    }

    /* A 1 in the symbol stream is a change of level. The start bit is the
     * first fall from the idle high, so level 0 is always low. */
    uint32_t levels = 0u;
    unsigned level = 0u;

    for (unsigned i = 1u; i < AK_ESC_REPLY_BITS; i++) {
        level ^= (unsigned)((symbols >> (20u - i)) & 1u);
        levels |= (uint32_t)level << i;
    }
    return levels;
}
