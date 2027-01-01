/*
 * Motor health: whether a motor that has been asked to turn is turning the way
 * this aircraft's own experience says it should.
 *
 * The boundary first, and it is the same one tests/test_dshot_edt.c draws.
 * There is no ESC on this bench that answers a frame, no capture of one
 * anywhere on this machine, and no motor is spun by it.
 * Nothing below came off a wire. The replies this file feeds in are the shapes
 * `ak_dshot_edt_decode` produces and nothing else, and every number that is
 * asserted is asserted about the module's own arithmetic.
 *
 * What that leaves unmeasured is worth naming, because it is most of what a
 * person would want to know: whether a real motor's `eRPM / command` is steady
 * enough over a flight for a factor of two to be a departure rather than a
 * Tuesday, whether a real ESC reports "not turning" for as long as this
 * module's window needs, and whether the gain this module learns at 0.1 Hz
 * tracks a pack's sag without tracking a fault. Those are bench and flight
 * questions, and this file does not measure them.
 *
 * The case that is not about arithmetic is
 * `the_model_does_not_chase_the_fault`. It exists because the obvious
 * implementation of a learned model clears its own flag - see the module
 * header's decision 2 - and a test that only ever fed a *step* fault would pass
 * against that implementation for as long as the fault was short.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/flight/ak_motor_health.h"

/* --- the shapes a reply arrives in ------------------------------------- */

static ak_motor_health_reply_t replied_erpm(uint32_t erpm)
{
    ak_motor_health_reply_t r;

    memset(&r, 0, sizeof(r));
    r.replied = 1u;
    r.status = AK_DSHOT_EDT_OK;
    r.type = AK_DSHOT_EDT_ERPM;
    r.erpm = erpm;
    return r;
}

/* 0x0fff in the eRPM field: the ESC saying, in the reply's own bits, that the
 * motor is not turning. */
static ak_motor_health_reply_t replied_stopped(void)
{
    ak_motor_health_reply_t r;

    memset(&r, 0, sizeof(r));
    r.replied = 1u;
    r.status = AK_DSHOT_EDT_STOPPED;
    r.type = AK_DSHOT_EDT_ERPM;
    r.erpm = 0u;
    return r;
}

/* A reply that arrived and carried something that is not a speed. */
static ak_motor_health_reply_t replied_temperature(void)
{
    ak_motor_health_reply_t r;

    memset(&r, 0, sizeof(r));
    r.replied = 1u;
    r.status = AK_DSHOT_EDT_OK;
    r.type = AK_DSHOT_EDT_TEMPERATURE;
    r.erpm = 0u;
    return r;
}

static ak_motor_health_reply_t nothing_arrived(void)
{
    ak_motor_health_reply_t r;

    memset(&r, 0, sizeof(r));
    return r;
}

/* --- driving ----------------------------------------------------------- */

/* The loop this module is written for: one call per millisecond per motor. A
 * millisecond and not a microsecond because every decision that depends on the
 * interval - the gain's filter, the buckets - is stated in milliseconds. */
#define STEP_MS 1u

static void feed(ak_motor_health_t *h, unsigned motor, float command,
                 ak_motor_health_reply_t reply, unsigned samples,
                 uint32_t *now_ms)
{
    unsigned i;

    for (i = 0u; i < samples; i++) {
        *now_ms += STEP_MS;
        (void)ak_motor_health_update(h, motor, command, &reply, *now_ms);
    }
}

/* Feed `samples` where every `nth` reply is the bad one and the rest are good.
 * `nth` of zero means all good. */
static void feed_pattern(ak_motor_health_t *h, unsigned motor, float command,
                         uint32_t good_erpm, ak_motor_health_reply_t bad,
                         unsigned nth, unsigned samples, uint32_t *now_ms)
{
    unsigned i;

    for (i = 0u; i < samples; i++) {
        ak_motor_health_reply_t r =
            (nth != 0u && (i % nth) == 0u) ? bad : replied_erpm(good_erpm);

        *now_ms += STEP_MS;
        (void)ak_motor_health_update(h, motor, command, &r, *now_ms);
    }
}

static int near(float a, float b, float tol)
{
    float d = a - b;

    if (d < 0.0f) {
        d = -d;
    }
    return d <= tol;
}

/* A gain the test has established: at `command`, a reply of `erpm` is what this
 * motor does. Returns the timestamp to carry on from. */
static uint32_t learn_gain(ak_motor_health_t *h, unsigned motor, float command,
                           uint32_t erpm, uint32_t now_ms)
{
    ak_motor_health_reply_t r = replied_erpm(erpm);

    feed(h, motor, command, r, AK_MOTOR_HEALTH_GAIN_MS + 500u, &now_ms);
    return now_ms;
}

/* --- decision 1: idle is not asked ------------------------------------ */

static int the_floor_separates_idle_from_being_asked(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    ak_motor_health_reply_t turning = replied_erpm(500u);
    ak_motor_health_reply_t stopped = replied_stopped();
    uint32_t answers = 0u, stopped_n = 0u, off_model = 0u;

    ak_motor_health_init(&h, 4u);

    /* Below the floor: the answer is IDLE however the motor behaves, and
     * nothing is counted - the motor is not being asked, so its answer is not
     * evidence about it. */
    feed(&h, 0u, AK_MOTOR_HEALTH_COMMAND_FLOOR - 0.01f, stopped, 100u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        printf("    a motor below the floor was not idle\n");
        bad++;
    }
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers != 0u || stopped_n != 0u || off_model != 0u) {
        printf("    an idle motor's window was counted: %u answers\n", answers);
        bad++;
    }

    /* A motor below the floor reporting not-turning is the ordinary state of a
     * wing in a glide. It must not reach STALLED. */
    if (ak_motor_health_of(&h, 0u) == AK_MOTOR_HEALTH_STALLED) {
        printf("    an idle motor reporting not-turning was called stalled\n");
        bad++;
    }

    /* At the floor itself it *is* asked, and its answer counts. The comparison
     * is `>=`, so the floor is inside the band - a boundary that excludes the
     * number the header names would be a different floor from the documented
     * one. */
    feed(&h, 0u, AK_MOTOR_HEALTH_COMMAND_FLOOR, turning, 100u, &now);
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers == 0u) {
        printf("    a motor at the floor itself was not asked\n");
        bad++;
    }

    /* And a turning motor in the band is not a fault. */
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    a motor turning in the band was flagged %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    return bad == 0;
}

/* --- decision 7: not judged before it is asked ------------------------ */

static int a_motor_is_not_judged_before_it_is_asked(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    uint32_t answers = 0u, stopped_n = 0u, off_model = 0u;
    ak_motor_health_reply_t stopped = replied_stopped();
    ak_motor_health_reply_t turning = replied_erpm(500u);

    ak_motor_health_init(&h, 1u);

    /* A motor that is commanded and reports not turning, for a full window. */
    feed(&h, 0u, 0.5f, stopped, 500u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_STALLED) {
        printf("    a sustained stall was not flagged\n");
        bad++;
    }

    /* Commanded to idle: below the floor, so the flag goes to IDLE and the
     * window stops being fed. */
    feed(&h, 0u, 0.0f, stopped, 200u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        printf("    going to idle did not report idle\n");
        bad++;
    }

    /* Asked to turn again. Without decision 7 this is judged on the window
     * from before it was idle - which is a window of stalls - and every launch
     * would flag. */
    feed(&h, 0u, 0.5f, turning, 5u, &now);
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers != 5u || stopped_n != 0u) {
        printf("    the window survived the idle: %u answers, %u stopped\n",
               answers, stopped_n);
        bad++;
    }
    if (ak_motor_health_of(&h, 0u) == AK_MOTOR_HEALTH_STALLED) {
        printf("    a launch was judged on the idleness before it\n");
        bad++;
    }

    return bad == 0;
}

/* --- decision 5: no speed is not "not turning" ------------------------ */

static int no_speed_arriving_is_not_the_motor_stopping(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    ak_motor_health_reply_t silent = nothing_arrived();
    ak_motor_health_reply_t temp = replied_temperature();
    ak_motor_health_reply_t stopped = replied_stopped();
    uint32_t answers = 0u, stopped_n = 0u, off_model = 0u;

    ak_motor_health_init(&h, 4u);

    /* Not one reply for a window and a half: the wire's failure, and it is
     * NO_TELEMETRY rather than STALLED. The module was told no speed; it was
     * not told the motor stopped. */
    feed(&h, 0u, 0.5f, silent, 750u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_NO_TELEMETRY) {
        printf("    a silent wire was reported as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers != 0u) {
        printf("    silence was counted as an answer\n");
        bad++;
    }

    /* A reply that carried a temperature is not a speed either, and a motor
     * answering only with those is the same claim about the same wire. This is
     * the case a decoder wired to `status == OK` alone would get wrong: OK means
     * "stored, and the type has a unit", and eRPM is only one of the types that
     * has one. */
    ak_motor_health_init(&h, 4u);
    now = 1000u;
    feed(&h, 0u, 0.5f, temp, 750u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_NO_TELEMETRY) {
        printf("    a motor answering only temperatures read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* And the contrast, in the same hand: the ESC saying not-turning is a
     * speed - zero of them - and it is STALLED. */
    ak_motor_health_init(&h, 4u);
    now = 1000u;
    feed(&h, 0u, 0.5f, stopped, 750u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_STALLED) {
        printf("    a sustained stop was not flagged as stalled\n");
        bad++;
    }

    return bad == 0;
}

/* --- decision 6: a verdict is a window, not a sample ------------------ */

static int a_verdict_needs_a_window(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now;

    /* One stopped reply among a window of good ones is not a stall. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    feed(&h, 0u, 0.5f, replied_erpm(500u), 200u, &now);
    feed(&h, 0u, 0.5f, replied_stopped(), 1u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    one stopped sample flagged a motor\n");
        bad++;
    }

    /* The same single sample, sustained, is. */
    feed(&h, 0u, 0.5f, replied_stopped(), 500u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_STALLED) {
        printf("    a sustained stop was not flagged\n");
        bad++;
    }

    /* A gap longer than the window empties it (decision 6). A loop that
     * stalls does not get to report its own history as the present. */
    now += AK_MOTOR_HEALTH_BUCKET_MS * (AK_MOTOR_HEALTH_BUCKETS + 2u);
    feed(&h, 0u, 0.5f, replied_erpm(500u), 1u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    the window survived a gap longer than itself: %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    return bad == 0;
}

/* --- decisions 2 and 3: the model, and being far from it --------------- */

static int the_model_is_the_motors_own_gain(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;

    ak_motor_health_init(&h, 1u);

    /* Before it has been fed, there is no model and the readout says so with a
     * zero rather than with a number nothing divided by. */
    if (ak_motor_health_gain(&h, 0u) != 0.0f) {
        printf("    a gain existed before anything was fed\n");
        bad++;
    }

    /* Fed 1000 eRPM per unit of command at half command. */
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    if (!near(ak_motor_health_gain(&h, 0u), 1000.0f, 1.0f)) {
        printf("    the learned gain is %.1f, not 1000\n",
               (double)ak_motor_health_gain(&h, 0u));
        bad++;
    }

    /* A motor doing what it has been doing is OK, at a command it has never
     * seen. The model is in eRPM per unit command, so this is the same motor at
     * a different throttle and not a departure. */
    feed(&h, 0u, 0.25f, replied_erpm(250u), 200u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    a motor at a new throttle was flagged %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    return bad == 0;
}

static int far_from_the_model_is_two_sided(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now;

    /* Racing: the desync, the thrown propeller, the motor whose load went
     * away. This is the case the roadmap sentence is about. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    feed(&h, 0u, 0.5f, replied_erpm(3000u), 800u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OFF_MODEL) {
        printf("    a motor at three times its gain read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* Dragging: still turning, so not the ESC's own stopped word, but far
     * below what this motor does for this command. A one-sided test written
     * only for the racing case misses it. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    feed(&h, 0u, 0.5f, replied_erpm(150u), 800u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OFF_MODEL) {
        printf("    a motor at a third of its gain read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* Inside the band: the sag of a pack over a flight, and the noise on a
     * single reply, are both smaller than the factor the header names. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    feed(&h, 0u, 0.5f, replied_erpm(600u), 800u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    1.2x the gain was flagged as off model\n");
        bad++;
    }

    return bad == 0;
}

/* The case that exists because the obvious implementation is wrong. */
static int the_model_does_not_chase_the_fault(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    float frozen;

    ak_motor_health_init(&h, 1u);
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    frozen = ak_motor_health_gain(&h, 0u);

    /* A sustained fault at three times the gain, for far longer than the
     * filter's time constant (1.6 s at 0.1 Hz). A model that keeps learning
     * while the motor is wrong adopts the fault: the gain walks from 1000 to
     * 3000, the ratio returns to one, and the module clears its own flag by
     * having agreed with the thing it was measuring. */
    feed(&h, 0u, 0.5f, replied_erpm(3000u), 5000u, &now);

    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OFF_MODEL) {
        printf("    a five-second fault cleared its own flag: %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }
    if (!near(ak_motor_health_gain(&h, 0u), frozen, frozen * 0.02f)) {
        printf("    the model chased the fault: gain %.1f was %.1f\n",
               (double)ak_motor_health_gain(&h, 0u), (double)frozen);
        bad++;
    }

    /* And it is not permanent. Commanded from idle, the window clears
     * (decision 7), the model is fed again, and a motor that is right is
     * reported right without anyone resetting anything. */
    feed(&h, 0u, 0.0f, nothing_arrived(), 100u, &now);
    feed(&h, 0u, 0.5f, replied_erpm(500u), 500u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    the motor was not believed again: %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    return bad == 0;
}

/* --- decision 8: two thresholds, and no latch ------------------------- */

static int the_flag_sets_high_and_clears_low(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    ak_motor_health_reply_t racing = replied_erpm(3000u);

    ak_motor_health_init(&h, 1u);
    now = learn_gain(&h, 0u, 0.5f, 500u, now);

    /* Every sample wrong: set. */
    feed(&h, 0u, 0.5f, racing, 800u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OFF_MODEL) {
        printf("    a wholly bad window did not set the flag\n");
        bad++;
    }

    /* Then a window that is a tenth wrong, fed for longer than the window is
     * long, so the whole window is a tenth wrong. That is below the clearing
     * threshold and the flag goes by itself. */
    feed_pattern(&h, 0u, 0.5f, 500u, racing, 10u, 600u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    a tenth-bad window held the flag: %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* And half wrong does not set it from clear, because the setting threshold
     * is the higher of the two. Without two thresholds this would either
     * flicker at the setting one or never set at the clearing one. */
    feed_pattern(&h, 0u, 0.5f, 500u, racing, 2u, 600u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    a half-bad window set the flag from clear\n");
        bad++;
    }

    return bad == 0;
}

/* --- decision 9: the window names its worst kind ---------------------- */

static int the_worst_kind_in_the_window_is_named(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now;
    ak_motor_health_flag_t first, second;
    uint32_t a1 = 0u, s1 = 0u, o1 = 0u;
    uint32_t a2 = 0u, s2 = 0u, o2 = 0u;

    /* A window that holds both kinds, in one order, and then in the other. A
     * verdict that depended on which sample landed last would answer
     * differently for the two, and the caller cannot see the order. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    feed(&h, 0u, 0.5f, replied_stopped(), 400u, &now);
    feed(&h, 0u, 0.5f, replied_erpm(3000u), 60u, &now);
    first = ak_motor_health_of(&h, 0u);
    ak_motor_health_counts(&h, 0u, &a1, &s1, &o1);

    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    feed(&h, 0u, 0.5f, replied_erpm(3000u), 60u, &now);
    feed(&h, 0u, 0.5f, replied_stopped(), 400u, &now);
    second = ak_motor_health_of(&h, 0u);
    ak_motor_health_counts(&h, 0u, &a2, &s2, &o2);

    if (first != AK_MOTOR_HEALTH_STALLED || second != AK_MOTOR_HEALTH_STALLED) {
        printf("    the worst kind was not named: %s then %s\n",
               ak_motor_health_flag_name(first),
               ak_motor_health_flag_name(second));
        bad++;
    }
    if (a1 != a2 || s1 != s2 || o1 != o2) {
        printf("    the counts depend on the order\n");
        bad++;
    }

    return bad == 0;
}

/* --- decision 11: the refusal, checked so it stays a refusal ---------- */

static int a_runaway_is_not_flagged(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    uint32_t answers = 0u, stopped_n = 0u, off_model = 0u;

    /* A motor turning with nothing commanded. This is the fault a pilot would
     * most want flagged and the twelve bits cannot carry it: a gliding wing's
     * windmilling propeller produces exactly this, and flagging it would flag
     * every descent. The header records the refusal; this holds it in place, so
     * that adding the check without a way to tell the two apart fails here
     * rather than in the air. */
    ak_motor_health_init(&h, 1u);
    feed(&h, 0u, 0.0f, replied_erpm(5000u), 1000u, &now);

    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        printf("    a runaway was flagged %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers != 0u || off_model != 0u) {
        printf("    a runaway fed the window or the model\n");
        bad++;
    }
    if (ak_motor_health_gain(&h, 0u) != 0.0f) {
        printf("    a runaway taught the model a gain\n");
        bad++;
    }

    return bad == 0;
}

/* --- the module's edges ------------------------------------------------ */

static int the_edges_are_answers_and_not_crashes(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    uint32_t answers = 1u, stopped_n = 1u, off_model = 1u;
    unsigned i;

    /* A board with no motors, and an index past the ones it has. Both answer
     * IDLE rather than reading past the array. */
    ak_motor_health_init(&h, 0u);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        bad++;
    }
    if (ak_motor_health_update(&h, 0u, 0.5f, NULL, now) != AK_MOTOR_HEALTH_IDLE) {
        bad++;
    }

    ak_motor_health_init(&h, 2u);
    if (ak_motor_health_of(&h, AK_MAX_MOTORS) != AK_MOTOR_HEALTH_IDLE) {
        printf("    an index past the motors was not idle\n");
        bad++;
    }
    if (ak_motor_health_update(&h, 99u, 0.5f, NULL, now) != AK_MOTOR_HEALTH_IDLE) {
        printf("    an index past the motors was updated\n");
        bad++;
    }
    if (ak_motor_health_gain(&h, 99u) != 0.0f) {
        bad++;
    }
    ak_motor_health_counts(&h, 99u, &answers, &stopped_n, &off_model);
    if (answers != 0u || stopped_n != 0u || off_model != 0u) {
        printf("    an index past the motors reported counts\n");
        bad++;
    }
    ak_motor_health_forget(&h, 99u); /* must not write anything */

    /* The motor count is clamped, not trusted. */
    ak_motor_health_init(&h, 40u);
    if (h.motors != AK_MAX_MOTORS) {
        printf("    the motor count was not clamped: %u\n", h.motors);
        bad++;
    }

    /* A null health pointer is an answer too. */
    if (ak_motor_health_update(NULL, 0u, 0.5f, NULL, now) != AK_MOTOR_HEALTH_IDLE) {
        bad++;
    }
    if (ak_motor_health_of(NULL, 0u) != AK_MOTOR_HEALTH_IDLE) {
        bad++;
    }

    /* A null reply with a command in the band is "asked and nothing came
     * back", which is NO_TELEMETRY once the window is long enough - a caller
     * that has no reply to hand does not have to invent an empty struct. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    for (i = 0u; i < 500u; i++) {
        now += STEP_MS;
        (void)ak_motor_health_update(&h, 0u, 0.5f, NULL, now);
    }
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_NO_TELEMETRY) {
        printf("    a null reply read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* Forgetting a motor that exists clears its window and its model, and
     * leaves it idle. */
    ak_motor_health_init(&h, 1u);
    now = 1000u;
    now = learn_gain(&h, 0u, 0.5f, 500u, now);
    ak_motor_health_forget(&h, 0u);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE ||
        ak_motor_health_gain(&h, 0u) != 0.0f) {
        printf("    forgetting left something behind\n");
        bad++;
    }
    ak_motor_health_counts(&h, 0u, &answers, &stopped_n, &off_model);
    if (answers != 0u) {
        printf("    forgetting left a window\n");
        bad++;
    }

    /* Every flag has a name, and a value outside the enum reads as unknown
     * rather than past the end of the table. */
    for (i = 0u; i <= (unsigned)AK_MOTOR_HEALTH_STALLED; i++) {
        const char *name = ak_motor_health_flag_name((ak_motor_health_flag_t)i);
        if (!name || !name[0]) {
            printf("    flag %u has no name\n", i);
            bad++;
        }
    }
    if (strcmp(ak_motor_health_flag_name((ak_motor_health_flag_t)99), "unknown") != 0) {
        printf("    an out-of-range flag was not reported as unknown\n");
        bad++;
    }

    return bad == 0;
}

/* --- the whole thing, once through ------------------------------------- */

static int a_launch_a_flight_and_a_thrown_propeller(void)
{
    int bad = 0;
    ak_motor_health_t h;
    uint32_t now = 1000u;
    ak_motor_health_reply_t nothing = nothing_arrived();

    /* A wing: idle on the ground, a launch, a climb, a prop that lets go.
     * Every stage asserted as the stage a pilot would recognise. */
    ak_motor_health_init(&h, 1u);

    /* On the ground. Nothing commanded and nothing answering. */
    feed(&h, 0u, 0.0f, nothing, 2000u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        printf("    the ground was not idle\n");
        bad++;
    }

    /* Launched to half command. The motor is turning, and the first half
     * second has no model to compare against - so it says OK, not off model. */
    feed(&h, 0u, 0.5f, replied_erpm(500u), 2000u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    the launch read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }
    if (ak_motor_health_gain(&h, 0u) == 0.0f) {
        printf("    the model never became available\n");
        bad++;
    }

    /* Climbing. The aircraft throttles up and the motor answers in
     * proportion, which is what a model in eRPM per unit command buys: a new
     * throttle is not a fault. */
    feed(&h, 0u, 0.8f, replied_erpm(800u), 1000u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OK) {
        printf("    a climb read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* The propeller lets go. The motor unloads and races for the same
     * command. */
    feed(&h, 0u, 0.8f, replied_erpm(2400u), 800u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_OFF_MODEL) {
        printf("    a thrown propeller read as %s\n",
               ak_motor_health_flag_name(ak_motor_health_of(&h, 0u)));
        bad++;
    }

    /* Throttled back to idle on the way down. Below the floor this is IDLE
     * again, whatever the motor is doing. */
    feed(&h, 0u, 0.0f, nothing, 200u, &now);
    if (ak_motor_health_of(&h, 0u) != AK_MOTOR_HEALTH_IDLE) {
        printf("    the descent was not idle\n");
        bad++;
    }

    return bad == 0;
}

void test_motor_health(void)
{
    expect("motor health: a motor below the floor is not asked",
           the_floor_separates_idle_from_being_asked());
    expect("motor health: a motor is not judged on the idleness before a launch",
           a_motor_is_not_judged_before_it_is_asked());
    expect("motor health: a silent wire is not a stopped motor",
           no_speed_arriving_is_not_the_motor_stopping());
    expect("motor health: one sample is not a verdict",
           a_verdict_needs_a_window());
    expect("motor health: the model is the motor's own gain, in its own units",
           the_model_is_the_motors_own_gain());
    expect("motor health: far from the model is two-sided",
           far_from_the_model_is_two_sided());
    expect("motor health: the model does not chase the fault",
           the_model_does_not_chase_the_fault());
    expect("motor health: the flag sets high and clears low, and is not latched",
           the_flag_sets_high_and_clears_low());
    expect("motor health: the window names its worst kind, in either order",
           the_worst_kind_in_the_window_is_named());
    expect("motor health: a runaway is refused, deliberately",
           a_runaway_is_not_flagged());
    expect("motor health: the edges answer rather than crash",
           the_edges_are_answers_and_not_crashes());
    expect("motor health: a launch, a climb and a thrown propeller",
           a_launch_a_flight_and_a_thrown_propeller());
}
