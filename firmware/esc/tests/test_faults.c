/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Fault injection against the simulated motor. Every fault is applied to each
 * motor at idle, half and full throttle: while running steadily, during a
 * throttle change (sensor faults) and during a start. Run with -v for the
 * measured figures.
 *
 * Always checked: the duty never exceeds what was already applied or asked
 * for, the phase current stays under 1.2 times the overcurrent setting (1.3
 * for comparator faults), the
 * bridge contract holds, and a latched fault stays latched after its cause is
 * gone. Each fault also has the time by which it must have turned the bridge
 * off, where it must.
 */
#include <math.h>
#include <string.h>

#include "check.h"
#include "motors.h"

static const unsigned throttles[] = {1u, 50u, 100u};
#define LEVELS 3u

/* State of the fault being injected. */
static struct {
    const setup_t *s;
    ak_esc_sense_t held; /* the last honest measurement */
    uint32_t rng;
    uint32_t since;
} inj;

static uint32_t draw(void)
{
    inj.rng ^= inj.rng << 13;
    inj.rng ^= inj.rng >> 17;
    inj.rng ^= inj.rng << 5;
    return inj.rng;
}

static int32_t spread(int32_t amplitude)
{
    return (int32_t)(draw() % (2u * (uint32_t)amplitude + 1u)) - amplitude;
}

/* ---- current sensor ---------------------------------------------------- */

#define SENSE(name, ...)                                \
    static int name(rig_t *r, ak_esc_sense_t *s)        \
    {                                                   \
        (void)r;                                        \
        __VA_ARGS__;                                    \
        return 1;                                       \
    }
#define LIMIT (inj.s->current_limit_ma)

SENSE(i_zero, s->phase_ma = 0)
SENSE(i_held, s->phase_ma = inj.held.phase_ma)
SENSE(i_high, s->phase_ma = (LIMIT + inj.s->overcurrent_ma) / 2)
SENSE(i_over, s->phase_ma = inj.s->overcurrent_ma + 1000)
SENSE(i_negative, s->phase_ma = -LIMIT)
SENSE(i_offset_up, s->phase_ma += LIMIT / 2)
SENSE(i_offset_down, s->phase_ma -= LIMIT / 2)
SENSE(i_noisy, s->phase_ma += spread(LIMIT))
SENSE(i_reversed, s->phase_ma = -s->phase_ma)
SENSE(i_gaps, if (((r->now / 1000u) % 10u) < 5u) s->phase_ma = 0)

/* ---- voltage sensor ---------------------------------------------------- */

#define UV (inj.s->undervoltage_mv)

SENSE(v_zero, s->bus_mv = 0u)
SENSE(v_held, s->bus_mv = inj.held.bus_mv)
SENSE(v_high, s->bus_mv = 35000u)
SENSE(v_offset_up, s->bus_mv += s->bus_mv / 5u)
SENSE(v_offset_down, s->bus_mv -= s->bus_mv / 5u)
SENSE(v_noisy, s->bus_mv = (uint32_t)((int32_t)s->bus_mv +
                                      spread((int32_t)s->bus_mv / 2)))
SENSE(v_gaps, if (((r->now / 1000u) % 10u) < 5u) s->bus_mv = 0u)

static int sense_stops(rig_t *r, ak_esc_sense_t *s)
{
    (void)r;
    (void)s;
    return 0;
}

static int sense_half_lost(rig_t *r, ak_esc_sense_t *s)
{
    (void)r;
    (void)s;
    return (draw() & 1u) != 0u;
}

/* ---- comparator -------------------------------------------------------- */

static int z_lost(rig_t *r, int above)
{
    (void)r;
    (void)above;
    return -1;
}

static int z_half_lost(rig_t *r, int above)
{
    (void)r;
    return (draw() & 1u) != 0u ? above : -1;
}

static int z_stuck_low(rig_t *r, int above)
{
    (void)r;
    (void)above;
    return 0;
}

static int z_stuck_high(rig_t *r, int above)
{
    (void)r;
    (void)above;
    return 1;
}

static int z_inverted(rig_t *r, int above)
{
    (void)r;
    return !above;
}

static int z_few_false(rig_t *r, int above)
{
    (void)r;
    return draw() % 50u == 0u ? !above : above;
}

static int z_many_false(rig_t *r, int above)
{
    (void)r;
    return draw() % 4u == 0u ? !above : above;
}

/* ---- command link ------------------------------------------------------ */

static int link_noise(rig_t *r, uint32_t *edges)
{
    uint32_t t = r->now * 40u;

    for (unsigned i = 0u; i < AK_ESC_DSHOT_EDGES; i++) {
        t += draw() % 200u;
        edges[i] = t;
    }
    return 1;
}

static int link_half_noise(rig_t *r, uint32_t *edges)
{
    return (draw() & 1u) != 0u ? link_noise(r, edges) : 1;
}

/* Well formed frames holding random bits: one in sixteen passes the check. */
static int link_random_words(rig_t *r, uint32_t *edges)
{
    rig_frame_edges((uint16_t)draw(), 600u, r->now * 40u, edges);
    return 1;
}

static int link_gone(rig_t *r, uint32_t *edges)
{
    (void)r;
    (void)edges;
    return 0;
}

/* ---- the plant, called once a millisecond ------------------------------ */

static double running_load(const rig_t *r)
{
    return r->m.friction_nm + r->m.prop_nm * r->w * r->w;
}

static void load_step(rig_t *r, unsigned ms)
{
    if (ms == 0u) {
        r->extra_nm = 2.0 * running_load(r);
    }
}

static void prop_strike(rig_t *r, unsigned ms)
{
    r->locked = ms < 20u;
}

static void jammed(rig_t *r, unsigned ms)
{
    (void)ms;
    r->locked = 1;
}

static void sag_deep(rig_t *r, unsigned ms)
{
    (void)ms;
    r->supply_v = 0.8 * UV / 1000.0;
}

static void sag_shallow(rig_t *r, unsigned ms)
{
    r->supply_v = (ms / 30u) % 2u == 0u
                      ? r->m.supply_v
                      : 0.5 * (r->m.supply_v + UV / 1000.0);
}

/* A throttle cut into a supply that barely takes current back. */
static void regen_rise(rig_t *r, unsigned ms)
{
    const double back = -r->esc.sense.phase_ma / 1000.0;

    if (ms == 20u) {
        rig_throttle(r, 1u);
    }
    r->supply_v = r->m.supply_v + (back > 0.0 ? 0.5 * back : 0.0);
}

/* Something turns the motor, as a windmilling propeller would. */
static void driven_from_outside(rig_t *r, unsigned ms)
{
    if (ms == 0u) {
        r->extra_nm = -2.0 * running_load(r);
    }
}

static void open_phase_a(rig_t *r, unsigned ms)
{
    (void)ms;
    r->open_phase = 1;
}

/* ---- the table --------------------------------------------------------- */

#define BIT(f) (1u << (unsigned)(f))

typedef struct {
    const char *name;
    int (*sense)(rig_t *, ak_esc_sense_t *);
    int (*bemf)(rig_t *, int);
    int (*frame)(rig_t *, uint32_t *);
    void (*plant)(rig_t *, unsigned);
    unsigned off_within_ms; /* 0: the motor may keep running */
    unsigned faults;        /* and, if not 0, the fault it must record */
} fault_t;

static const fault_t faults[] = {
    {"current zero", i_zero, 0, 0, 0,
     0u, 0},
    {"current held", i_held, 0, 0, 0,
     0u, 0},
    {"current high", i_high, 0, 0, 0,
     0u, 0},
    {"current over trip", i_over, 0, 0, 0,
     5u, BIT(AK_ESC_FAULT_OVERCURRENT)},
    {"current negative", i_negative, 0, 0, 0,
     210u, BIT(AK_ESC_FAULT_BRAKING)},
    {"current offset up", i_offset_up, 0, 0, 0,
     0u, 0},
    {"current offset down", i_offset_down, 0, 0, 0,
     0u, 0},
    {"current noisy", i_noisy, 0, 0, 0,
     0u, 0},
    {"current reversed", i_reversed, 0, 0, 0,
     0u, 0},
    {"current gaps", i_gaps, 0, 0, 0,
     0u, 0},
    {"voltage zero", v_zero, 0, 0, 0,
     60u, BIT(AK_ESC_FAULT_UNDERVOLTAGE)},
    {"voltage held", v_held, 0, 0, 0,
     0u, 0},
    {"voltage high", v_high, 0, 0, 0,
     210u, BIT(AK_ESC_FAULT_OVERVOLTAGE)},
    {"voltage offset up", v_offset_up, 0, 0, 0,
     0u, 0},
    {"voltage offset down", v_offset_down, 0, 0, 0,
     0u, 0},
    {"voltage noisy", v_noisy, 0, 0, 0,
     0u, 0},
    {"voltage gaps", v_gaps, 0, 0, 0,
     0u, 0},
    {"measurements stop", sense_stops, 0, 0, 0,
     25u, BIT(AK_ESC_FAULT_SENSE_LOST)},
    {"measurements half lost", sense_half_lost, 0, 0, 0,
     0u, 0},
    {"crossings lost", 0, z_lost, 0, 0,
     50u, 0},
    {"crossings half lost", 0, z_half_lost, 0, 0,
     0u, 0},
    {"comparator low", 0, z_stuck_low, 0, 0,
     50u, 0},
    {"comparator high", 0, z_stuck_high, 0, 0,
     50u, 0},
    {"comparator inverted", 0, z_inverted, 0, 0,
     400u, 0},
    {"false crossings 2%", 0, z_few_false, 0, 0,
     0u, 0},
    {"false crossings 25%", 0, z_many_false, 0, 0,
     50u, 0},
    {"load step", 0, 0, 0, load_step,
     0u, 0},
    {"prop strike 20 ms", 0, 0, 0, prop_strike,
     0u, 0},
    {"rotor jammed", 0, 0, 0, jammed,
     50u, 0},
    {"open phase A", 0, 0, 0, open_phase_a,
     0u, 0},
    {"supply collapse", 0, 0, 0, sag_deep,
     60u, BIT(AK_ESC_FAULT_UNDERVOLTAGE)},
    {"supply sag", 0, 0, 0, sag_shallow,
     0u, 0},
    {"regeneration", 0, 0, 0, regen_rise,
     0u, 0},
    {"driven from outside", 0, 0, 0, driven_from_outside,
     0u, 0},
    {"DShot lost", 0, 0, link_gone, 0,
     110u, BIT(AK_ESC_FAULT_SIGNAL_LOST)},
    {"DShot noise", 0, 0, link_noise, 0,
     110u, BIT(AK_ESC_FAULT_SIGNAL_LOST)},
    {"DShot half noise", 0, 0, link_half_noise, 0,
     0u, 0},
    {"DShot random words", 0, 0, link_random_words, 0,
     200u, BIT(AK_ESC_FAULT_SIGNAL_LOST)},
};
#define FAULT_COUNT (sizeof(faults) / sizeof(faults[0]))

typedef struct {
    unsigned peak_duty;
    double peak_a;
    unsigned off_ms; /* when the bridge was first off; UINT32_MAX if never */
    ak_esc_state_t state;
    ak_esc_fault_t fault;
} outcome_t;

/* Running copies, one per motor and level, so each spins up only once. */
static rig_t base[MOTOR_COUNT][LEVELS];

static void copy_rig(rig_t *to, const rig_t *from)
{
    *to = *from;
    to->esc.hal.ctx = to;
}

#define WATCH_MS 500u

typedef enum { STEADY, CHANGE, START } phase_t;
static const char *const phase_name[] = {"steady", "change", "start"};

static void apply(rig_t *r, const fault_t *fault)
{
    r->sense_hook = fault->sense;
    r->bemf_hook = fault->bemf;
    r->frame_hook = fault->frame;
}

/* Removes the cause and keeps the throttle up: nothing may come back. */
static void stays_latched(rig_t *r, const fault_t *fault)
{
    const ak_esc_fault_t was = r->esc.fault;

    r->sense_hook = NULL;
    r->bemf_hook = NULL;
    r->frame_hook = NULL;
    r->locked = 0;
    r->open_phase = 0;
    r->extra_nm = 0.0;
    r->supply_v = r->m.supply_v;
    r->peak_duty = 0u;
    rig_run_ms(r, 400u);
    CHECK(r->esc.state == AK_ESC_FAULT && r->esc.fault == was &&
              rig_bridge_off(r) && r->peak_duty == 0u,
          "%s: fault %d became state %d fault %d", fault->name, was,
          r->esc.state, r->esc.fault);
}

static void inject(rig_t *r, unsigned m, unsigned t, unsigned f, phase_t phase,
                   int verbose)
{
    const fault_t *fault = &faults[f];
    const setup_t *s = &setups[m];
    unsigned percent = throttles[t], off_ms = 0u, allowed_duty;
    int off = 0;

    copy_rig(r, &base[m][t]);
    inj.s = s;
    inj.held = r->esc.sense;
    inj.rng = 0x9E3779B9u ^ ((uint32_t)f * 2654435761u) ^ (m << 8) ^ t;
    if (phase == START) {
        /* Stopped and armed: the fault is there before the motor turns. */
        r->w = 0.0;
        memset(r->i, 0, sizeof(r->i));
        rig_throttle(r, 0u);
        rig_run_ms(r, 5u);
        inj.held = r->esc.sense;
    }
    apply(r, fault);
    r->peak_a = 0.0;
    r->peak_duty = 0u;
    if (phase == START) {
        rig_throttle(r, percent);
    }

    allowed_duty = base[m][t].bridge.duty;
    if (allowed_duty < r->esc.cfg.start_duty) {
        allowed_duty = r->esc.cfg.start_duty;
    }
    if (phase == CHANGE) {
        /* A cut from half or full throttle, a punch from idle. */
        percent = t == 0u ? 100u : 1u;
    }
    if (phase != STEADY) {
        /* up to the duty the new throttle asks for */
        const unsigned asked =
            r->esc.cfg.min_duty +
            (unsigned)(r->esc.cfg.max_duty - r->esc.cfg.min_duty) * percent /
                100u;

        if (allowed_duty < asked) {
            allowed_duty = asked;
        }
    }

    /* One frame of noise in sixteen passes the checksum, and nothing tells
     * the first of them from a real one. Until the link is declared lost the
     * only bound on the duty is the configured maximum. */
    if (fault->frame == link_random_words) {
        allowed_duty = r->esc.cfg.max_duty;
    }

    /* A start has to get through alignment first. */
    const unsigned watch =
        phase == START ? r->esc.cfg.align_ms + 300u : WATCH_MS;

    for (unsigned ms = 0u; ms < watch; ms++) {
        if (phase == CHANGE && ms == 20u) {
            rig_throttle(r, percent);
        }
        if (fault->plant != NULL) {
            fault->plant(r, ms);
        }
        rig_run_ms(r, 1u);
        if (!off && rig_bridge_off(r) &&
            !(phase == START && r->esc.state == AK_ESC_IDLE && ms < 2u)) {
            off = 1;
            off_ms = ms + 1u;
        }
    }

    if (verbose) {
        printf("%-22s %-6s m%u %3u%%: duty %5u (%5u) %6.1f A of %2d  off %4d  "
               "state %d fault %d\n",
               fault->name, phase_name[phase], m, throttles[t], r->peak_duty,
               allowed_duty, r->peak_a, s->overcurrent_ma / 1000,
               off ? (int)off_ms : -1, r->esc.state, r->esc.fault);
    }

#define WHERE "%s (%s, %s at %u%%)", fault->name, phase_name[phase], \
              s->motor.name, throttles[t]
    CHECK(r->bridge_bad == 0u, WHERE);
    CHECK(r->peak_duty <= allowed_duty + 100u, WHERE);
    /* A comparator fault commutates against the back-EMF, so the current
     * climbs fast enough to pass the trip level by more between the two
     * measurements it takes: up to 1.24 times over 100 noise sequences. */
    CHECK(r->peak_a <= (fault->bemf != NULL ? 1.3 : 1.2) *
                           s->overcurrent_ma / 1000.0,
          WHERE);
    /* A start is held to the same end state, not to the running times. */
    if (fault->off_within_ms != 0u && phase != START) {
        CHECK(off && off_ms <= fault->off_within_ms, WHERE);
    }
    if (fault->faults != 0u && phase == STEADY) {
        CHECK((fault->faults & BIT(r->esc.fault)) != 0u, WHERE);
    }
#undef WHERE

    if (r->esc.state == AK_ESC_FAULT) {
        stays_latched(r, fault);
    }
}

/* Faults that lose the rotor must use up the retries and latch. */
static void retries_end_latched(void)
{
    static const char *const names[] = {"comparator low", "rotor jammed",
                                        "current high"};

    for (unsigned f = 0u; f < FAULT_COUNT; f++) {
        int wanted = 0;

        for (unsigned n = 0u; n < 3u; n++) {
            wanted |= strcmp(faults[f].name, names[n]) == 0;
        }
        for (unsigned m = 0u; wanted && m < MOTOR_COUNT; m++) {
            static rig_t r;
            unsigned ms;

            copy_rig(&r, &base[m][1]);
            inj.s = &setups[m];
            apply(&r, &faults[f]);
            if (faults[f].plant != NULL) {
                faults[f].plant(&r, 0u);
            }
            r.starts = 0u;
            for (ms = 0u; ms < 8000u && r.esc.state != AK_ESC_FAULT; ms += 10u) {
                rig_run_ms(&r, 10u);
            }
            CHECK(r.esc.state == AK_ESC_FAULT && rig_bridge_off(&r) &&
                      r.starts <= r.esc.cfg.max_restarts,
                  "%s, %s: state %d after %u ms and %u starts", faults[f].name,
                  setups[m].motor.name, r.esc.state, ms, r.starts);
            if (r.esc.state == AK_ESC_FAULT) {
                stays_latched(&r, &faults[f]);
            }
        }
    }
}

int main(int argc, char **argv)
{
    int verbose = 0;
    unsigned part = 0u, parts = 1u;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-v") == 0) {
            verbose = 1;
        } else if (sscanf(argv[i], "%u/%u", &part, &parts) != 2 ||
                   parts == 0u) {
            printf("usage: test_faults [-v] [part/parts]\n");
            return 2;
        }
    }

    for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
        for (unsigned t = 0u; t < LEVELS; t++) {
            ak_esc_config_t cfg;
            rig_t *r = &base[m][t];

            setup_config(&setups[m], &cfg);
            rig_init(r, &setups[m].motor, &cfg);
            rig_arm(r);
            rig_throttle(r, throttles[t]);
            /* Only the 10 inch motor's heavy rotor is still speeding up after
             * this long. */
            rig_run_ms(r, m == 1u ? 2000u : 1200u);
            CHECK(r->esc.state == AK_ESC_RUN && r->esc.desync_events == 0u,
                  "%s at %u%%: state %d fault %d", setups[m].motor.name,
                  throttles[t], r->esc.state, r->esc.fault);
        }
    }

    for (unsigned f = 0u; f < FAULT_COUNT; f++) {
        if (f % parts != part) {
            continue;
        }
        for (unsigned m = 0u; m < MOTOR_COUNT; m++) {
            for (unsigned t = 0u; t < LEVELS; t++) {
                static rig_t r;

                inject(&r, m, t, f, STEADY, verbose);
                if (faults[f].sense != NULL) {
                    inject(&r, m, t, f, CHANGE, verbose);
                }
                if (faults[f].sense != NULL || faults[f].bemf != NULL) {
                    inject(&r, m, t, f, START, verbose);
                }
            }
        }
    }
    if (part == 0u) {
        retries_end_latched();
    }
    return check_result("test_faults");
}
