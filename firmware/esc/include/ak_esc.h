/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_H
#define AK_ESC_H

#include <stdint.h>

#include "ak_esc_diag.h"
#include "ak_esc_dshot.h"
#include "ak_esc_hal.h"

/*
 * Six-step sensorless brushless ESC core. See docs/design.md.
 *
 * Simulated only: this has never driven a motor.
 *
 * Every entry point must run at one interrupt priority (or with the others
 * masked); nothing here is reentrant. Times are microseconds from a free
 * running 32-bit counter.
 */

typedef enum {
    AK_ESC_DISARMED = 0, /* bridge off, waiting for steady zero throttle */
    AK_ESC_IDLE,         /* armed, bridge off */
    AK_ESC_ALIGN,        /* holding the rotor at a known angle */
    AK_ESC_START,        /* forced commutation, listening for crossings */
    AK_ESC_RUN,          /* commutating from back-EMF crossings */
    AK_ESC_RETRY_WAIT,   /* bridge off before another start attempt */
    AK_ESC_FAULT         /* bridge off until re-armed */
} ak_esc_state_t;

typedef enum {
    AK_ESC_FAULT_NONE = 0,
    AK_ESC_FAULT_SIGNAL_LOST,
    AK_ESC_FAULT_UNDERVOLTAGE,
    AK_ESC_FAULT_OVERCURRENT,
    AK_ESC_FAULT_OVERTEMPERATURE,
    AK_ESC_FAULT_DESYNC,     /* lost the rotor while running, retries spent */
    AK_ESC_FAULT_START,      /* never found the rotor, retries spent */
    AK_ESC_FAULT_SENSE_LOST, /* measurements stopped arriving */
    AK_ESC_FAULT_HARDWARE,   /* the port's own trip */
    AK_ESC_FAULT_CONFIG,     /* rejected configuration; permanent */
    AK_ESC_FAULT_BRAKING,    /* braking current that would not stop */
    AK_ESC_FAULT_OVERVOLTAGE
} ak_esc_fault_t;

typedef enum {
    AK_ESC_DIR_NORMAL = 0,
    AK_ESC_DIR_REVERSED = 1
} ak_esc_dir_t;

typedef enum {
    AK_ESC_DSHOT_MODE_UNI_AUTO = 0,
    AK_ESC_DSHOT_MODE_UNI_150 = 1,
    AK_ESC_DSHOT_MODE_UNI_300 = 2,
    AK_ESC_DSHOT_MODE_UNI_600 = 3,
    AK_ESC_DSHOT_MODE_BIDIR_300 = 4,
    AK_ESC_DSHOT_MODE_BIDIR_600 = 5,
    AK_ESC_DSHOT_MODE_BIDIR_AUTO = 6
} ak_esc_dshot_mode_t;

typedef enum {
    AK_ESC_BRAKE_COAST = 0,            /* diode freewheeling only */
    AK_ESC_BRAKE_ACTIVE_FREEWHEEL = 1, /* complementary on drive, diode on decel */
    AK_ESC_BRAKE_DAMPED_LIGHT = 2      /* complementary on drive and decel */
} ak_esc_brake_mode_t;

typedef struct {
    int bidirectional;         /* inverted checksum, and reply to each frame */
    uint8_t pole_pairs;        /* 1..32 rotor magnetic pole pairs */
    uint8_t default_reversed;  /* ak_esc_dir_t applied on init/config apply */
    uint8_t dshot_mode;        /* ak_esc_dshot_mode_t */
    uint8_t edt_default;       /* initial extended telemetry enable (0/1) */
    uint8_t brake_mode;        /* ak_esc_brake_mode_t */
    uint16_t arm_ms;           /* steady zero throttle needed to arm */
    uint16_t signal_timeout_ms;

    uint16_t align_ms;         /* split over two alignment steps */
    uint16_t align_duty;
    uint16_t start_duty;
    uint32_t start_erpm;       /* forced commutation begins here */
    uint32_t start_accel_erpm_per_ms;
    uint32_t start_end_erpm;   /* and stops accelerating here */
    uint32_t listen_erpm;      /* below this back-EMF is too small to trust */
    uint16_t start_timeout_ms;
    uint8_t handover_crossings; /* consecutive clean crossings to run */

    uint8_t advance_deg;        /* 0..25 electrical degrees */
    uint8_t zc_samples;         /* consecutive samples that confirm a crossing */
    uint16_t blank_min_us;      /* least blanking after commutation */
    uint32_t min_erpm;          /* slower than this while running is a stall */
    uint32_t max_erpm;

    uint16_t min_duty;          /* duty at throttle 48 */
    uint16_t max_duty;          /* duty at throttle 2047 */
    uint16_t duty_up_per_ms;
    uint16_t duty_down_per_ms;

    uint16_t restart_delay_ms;
    uint8_t max_restarts;

    uint32_t undervoltage_mv;
    uint16_t undervoltage_ms;
    int32_t current_limit_ma;   /* duty is pulled back above this */
    int32_t brake_limit_ma;     /* and held up beyond this much braking */
    uint32_t overvoltage_mv;    /* or above this supply voltage */
    uint32_t brake_ov_margin_mv;/* drop active freewheel this far below OV */
    uint16_t brake_fault_ms;    /* either one lasting this long is a fault */
    int32_t overcurrent_ma;     /* the bridge is cut beyond this, either way */
    int16_t overtemp_c;
    int16_t overtemp_clear_c;
    uint16_t sense_timeout_ms;
} ak_esc_config_t;

typedef struct {
    ak_esc_config_t cfg;
    ak_esc_hal_t hal;
    ak_esc_bridge_t bridge;
    ak_esc_sense_t sense;

    ak_esc_state_t state;
    ak_esc_fault_t fault;
    uint32_t now_us;
    uint32_t state_ms; /* ticks spent in this state */

    /* command link */
    uint16_t throttle; /* 0 or 48..2047 */
    uint32_t last_frame_us;
    uint32_t arm_since_us;
    uint32_t arm_frames;
    uint8_t arming; /* a run of zero throttle is in progress */
    uint8_t command;
    uint8_t command_count;
    uint8_t reversed;
    uint8_t edt;
    uint32_t reply_count;
    uint32_t bad_frames;
    uint8_t link_errors; /* rises on rejected frames, falls on good ones */
    uint8_t link_bad;    /* mostly rejects: throttle is not believed */
    uint8_t good_frames; /* accepted in a row, needed to raise throttle */

    /* measurements */
    uint32_t last_sense_us;
    uint8_t have_sense;
    uint8_t oc_samples;
    uint16_t uv_ms;

    /* commutation */
    uint8_t sector;
    uint8_t wait_crossing; /* else waiting to commutate */
    uint8_t seen_pre;
    uint8_t post_count;
    uint8_t pre_run;
    uint16_t samples; /* comparator samples since blanking */
    uint8_t edges_seen;
    uint8_t last_level;
    uint32_t commutated_us;
    uint32_t blank_until_us;
    uint32_t post_since_us;
    uint32_t deadline_us;
    uint32_t listen_us; /* sector length assumed while starting */
    uint32_t last_crossing_us;
    uint8_t have_crossing;
    uint8_t good_crossings;
    uint8_t trouble; /* rises on misses, falls on good crossings */
    uint8_t misses;  /* consecutive */
    uint32_t interval_us[6]; /* last six crossing intervals */
    uint8_t interval_index;
    uint8_t interval_count;
    uint32_t period_us; /* one 60 degree sector */
    uint32_t ramp_erpm;

    uint16_t duty;         /* slewed demand */
    uint16_t duty_ceiling; /* current limiting */
    uint16_t brake_duty;   /* what the motor was last running at, */
    uint32_t brake_period_us; /* and how fast that was */
    uint32_t slowest_us;   /* longest sector since then */
    uint16_t settled_ms;   /* time at the demanded duty without braking */
    uint16_t brake_ms;     /* how long braking has been too hard */
    uint8_t restarts;
    uint8_t brake_ov_guarded; /* active freewheel paused near OV / brake limit */
    uint8_t decel;            /* slewing down toward lower target duty */

    uint32_t desync_events;
    ak_esc_diag_t diag;
} ak_esc_t;

/* Defaults sized for a 5 inch class motor on 4S. Every motor needs its own
 * start and limit figures checked before it is powered. */
void ak_esc_default_config(ak_esc_config_t *cfg);

/* Turns the bridge off first. Returns 0, or -1 and stays faulted if the
 * configuration or the required HAL functions are not usable. */
int ak_esc_init(ak_esc_t *esc, const ak_esc_config_t *cfg,
                const ak_esc_hal_t *hal);

/* Apply a validated configuration only while disarmed, zero-throttle, and
 * with the bridge off. Returns 0 on success or -1 without modifying `esc`
 * if armed, spinning, faulted, or if `cfg` is out of bounds. */
int ak_esc_apply_config(ak_esc_t *esc, const ak_esc_config_t *cfg);

/* Call at 1 kHz. */
void ak_esc_tick(ak_esc_t *esc, uint32_t now_us);

/* A captured DShot frame, as 32 edge timestamps. */
void ak_esc_on_edges(ak_esc_t *esc, uint32_t now_us, const uint32_t *edges,
                     uint32_t timer_hz);

/* Apply one already-decoded DShot frame (or a rejected-frame notice when
 * `valid` is zero) in the core's priority domain. Used by ak_esc_on_edges()
 * and by the priority-split mailbox consumer ak_esc_poll_mailbox(). */
void ak_esc_apply_frame(ak_esc_t *esc, uint32_t frame_us,
                        const ak_esc_frame_t *frame, int valid);

/* A comparator sample of the selected phase: `above` is non-zero when the
 * floating phase is above the virtual neutral. Call as often as the hardware
 * allows, at moments when the reading is valid (PWM on time). */
void ak_esc_on_bemf(ak_esc_t *esc, uint32_t now_us, int above);

void ak_esc_on_timer(ak_esc_t *esc, uint32_t now_us);

/* Call at 1 kHz or faster; the faster, the faster overcurrent acts. */
void ak_esc_on_sense(ak_esc_t *esc, uint32_t now_us,
                     const ak_esc_sense_t *sense);

/* The port's hardware trip (overcurrent comparator, gate driver fault). The
 * hardware must already have disabled the gates by itself. */
void ak_esc_on_hw_fault(ak_esc_t *esc);

/* Electrical revolutions per minute, 0 unless running. */
uint32_t ak_esc_erpm(const ak_esc_t *esc);

/* Current EDT STATE_EVENTS / lockout status byte for telemetry reporting. */
uint8_t ak_esc_status_events(const ak_esc_t *esc);

#endif /* AK_ESC_H */
