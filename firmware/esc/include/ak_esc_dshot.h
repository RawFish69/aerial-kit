/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_DSHOT_H
#define AK_ESC_DSHOT_H

#include <stdint.h>

/*
 * The ESC half of DShot: frames in, bidirectional replies out.
 *
 * Reference for the wire format: Brushless Whoop, "DSHOT - the missing
 * handbook" (https://brushlesswhoop.com/dshot-and-bidirectional-dshot/), and
 * for what the flight controller accepts, the decoder in
 * firmware/src/core/flight/ (ak_dshot_gcr.c, ak_dshot_edt.c).
 */

#define AK_ESC_DSHOT_EDGES 32u /* two per bit */
#define AK_ESC_DSHOT_THROTTLE_MIN 48u
#define AK_ESC_DSHOT_THROTTLE_MAX 2047u
#define AK_ESC_REPLY_BITS 21u
#define AK_ESC_REPLY_STOPPED 0x0FFFu

typedef struct {
    uint16_t value;    /* 0 stop, 1..47 command, 48..2047 throttle */
    uint8_t telemetry; /* the telemetry request bit */
} ak_esc_frame_t;

/*
 * `edges` are the timestamps of all 32 transitions of one frame, in ticks of a
 * capture timer at `timer_hz` (8 MHz or faster; wrapping is fine). Polarity
 * does not matter, so the same call serves normal and inverted DShot. Returns
 * the rate (150, 300 or 600) and the 16-bit word, or 0 if the pulses are not a
 * DShot frame.
 */
unsigned ak_esc_dshot_decode_edges(const uint32_t *edges, uint32_t timer_hz,
                                   uint16_t *word);

/* Checks the checksum (inverted in bidirectional DShot) and splits the word.
 * Returns 1 on success. */
int ak_esc_dshot_parse(uint16_t word, int bidirectional, ak_esc_frame_t *frame);

/* The 12-bit reply value for an electrical revolution period; 0 or a period
 * too long to encode reads as stopped. */
uint16_t ak_esc_dshot_erpm_value(uint32_t period_us);

/* Extended telemetry values. */
uint16_t ak_esc_dshot_edt_temperature(int16_t temp_c);
uint16_t ak_esc_dshot_edt_voltage(uint32_t bus_mv);
uint16_t ak_esc_dshot_edt_current(uint32_t current_ma);
uint16_t ak_esc_dshot_edt_state_events(uint8_t events);

/* A 12-bit value to 21 line levels, bit 0 first on the wire. */
uint32_t ak_esc_dshot_reply_levels(uint16_t value);

#endif /* AK_ESC_DSHOT_H */
