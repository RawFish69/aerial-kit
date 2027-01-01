#ifndef AK_FLIGHT_DSHOT_BIDIR_H
#define AK_FLIGHT_DSHOT_BIDIR_H

#include <stdint.h>

/*
 * The flight controller's half of bidirectional DShot, apart from the pins:
 * the inverted checksum on the way out, a captured reply on the way back, and
 * what is known about each motor's speed.
 *
 * In this mode the line idles high, each bit is a low pulse, the frame's
 * checksum is inverted, and after every frame the ESC answers on the same wire
 * with 21 bits at five quarters of the command's bit rate. Inverting the line
 * is the port's job; everything here is arithmetic and is checked on a host
 * against the ESC core in firmware/esc (tools/host/test_dshot_bidir.c).
 *
 * The reply is decoded by ak_dshot_capture.c and ak_dshot_gcr.c, the same two
 * the console's `dshot` command reads by hand.
 *
 * Extended telemetry is never asked for, so every reply is read as an eRPM.
 *
 * The result is for reporting. Nothing here feeds the control loop or the
 * filters.
 */

/* Room for one captured reply's edge timestamps. A reply has at most 22; the
 * spare room lets a noisy line be told apart from a full one. */
#define AK_DSHOT_BIDIR_EDGES 32u
#define AK_DSHOT_BIDIR_EDGES_MAX 22u

/* The longest an ESC is waited for between the end of the frame and the start
 * of its reply. ESCs take about 30 us. */
#define AK_DSHOT_BIDIR_TURNAROUND_US 50u

/* A speed older than this is no longer reported as current. */
#define AK_DSHOT_TELEM_STALE_MS 100u

/* A normal DShot frame with its checksum inverted. */
uint16_t ak_dshot_bidir_frame(uint16_t frame);

/* One reply bit in ticks of a timer at `tick_hz`, for a command rate of 150,
 * 300 or 600 kbit/s. 0 for any other rate. */
uint32_t ak_dshot_bidir_reply_bit_ticks(uint32_t tick_hz, uint32_t khz);

/* How long after the end of a frame the line must be left alone for a whole
 * reply, and the same counted from the start of the frame. A control loop
 * shorter than the second cuts replies short. 0 for a rate DShot lacks. */
uint32_t ak_dshot_bidir_listen_us(uint32_t khz);
uint32_t ak_dshot_bidir_window_us(uint32_t khz);

/* What one reply window held. */
typedef enum {
    AK_DSHOT_REPLY_OK = 0,
    AK_DSHOT_REPLY_MISSING,      /* the line never moved */
    AK_DSHOT_REPLY_BAD_FRAME,    /* edges that are not a reply */
    AK_DSHOT_REPLY_BAD_CHECKSUM, /* four legal symbols, wrong checksum */
} ak_dshot_reply_t;

/*
 * `edges` are the timestamps of every transition seen in one window, the first
 * being the fall from idle that starts the reply. They are ticks of a free
 * running 16-bit timer and may wrap; `bit_ticks` is one reply bit on the same
 * timer, at least 6. `count` may be AK_DSHOT_BIDIR_EDGES when the buffer
 * filled. On AK_DSHOT_REPLY_OK `*value` is the 12-bit telemetry value;
 * otherwise it is left alone.
 */
ak_dshot_reply_t ak_dshot_bidir_decode(const uint16_t *edges, unsigned count,
                                       uint32_t bit_ticks, uint16_t *value);

/* One motor. Zero it, or call the reset, before first use. */
typedef struct {
    uint32_t erpm;    /* the last good reply's; 0 is a stopped motor */
    uint32_t erpm_ms; /* and when it arrived */
    uint32_t good;
    uint32_t missing;
    uint32_t bad_frame;
    uint32_t bad_checksum;
    uint8_t have_erpm;
    uint8_t last; /* ak_dshot_reply_t of the latest window */
} ak_dshot_telem_t;

typedef enum {
    AK_DSHOT_TELEM_NONE = 0,     /* no speed has ever arrived */
    AK_DSHOT_TELEM_VALID,        /* `erpm` is current */
    AK_DSHOT_TELEM_STALE,        /* `erpm` is older than the limit */
    AK_DSHOT_TELEM_BAD_CHECKSUM, /* the latest reply failed its checksum */
    AK_DSHOT_TELEM_BAD_FRAME,    /* the latest reply was not a reply */
} ak_dshot_telem_state_t;

void ak_dshot_telem_reset(ak_dshot_telem_t *telem);

/* One window's outcome. `value` is read only when `reply` is
 * AK_DSHOT_REPLY_OK; a value that carries no speed counts as a bad frame. */
void ak_dshot_telem_update(ak_dshot_telem_t *telem, ak_dshot_reply_t reply,
                           uint16_t value, uint32_t now_ms);

/* A single missed reply leaves a current speed VALID; a single refused one is
 * reported until the next window. STALE outranks both. */
ak_dshot_telem_state_t ak_dshot_telem_state(const ak_dshot_telem_t *telem,
                                            uint32_t now_ms);

const char *ak_dshot_telem_state_name(ak_dshot_telem_state_t state);

#endif /* AK_FLIGHT_DSHOT_BIDIR_H */
