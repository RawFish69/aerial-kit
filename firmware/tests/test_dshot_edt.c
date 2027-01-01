/*
 * Extended DShot telemetry: what a reply is when it is not an eRPM, and how
 * often the replies are wrong.
 *
 * The boundary first, because it is the same one tests/test_dshot_capture.c
 * draws and for the same reason. There is no ESC on this bench that answers a
 * frame, no capture of one here, and no motor is spun by it. Nothing below
 * came off a wire. What can be checked
 * on a host is that this module is a faithful transcription of the reference's
 * `dshot_decode_telemetry_value`, and that is checked the way a transcription
 * is checked: by writing it a second time from the reference's text and holding
 * the two answers against each other over every one of the field's 4096 values,
 * with and without extended telemetry in play. `decode_oracle` below is that
 * second transcription, arithmetic included.
 *
 * One thing in this file is *not* a transcription and the case says so where it
 * is: the rolling quality window. The reference defines
 * `updateDshotTelemetryQuality` and the archived tree has no call site for it,
 * so its arbitration - which replies count as invalid - is not settled there at
 * all. The window's *shape* (ten 100 ms buckets, a rolling second) is the
 * reference's; the divergence in `test_the_window_forgets_what_it_left_behind`
 * is deliberate and has a reason written into the module header.
 *
 * What none of it can tell you is whether an ESC sends these frames, what its
 * DEBUG1 means, or whether a real reply's temperature is in Celsius at all -
 * that last one resting on the reference's own comment ("in degree Celsius,
 * just like Blheli_32 and KISS") and on no document this machine has.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/flight/ak_dshot_edt.h"

/*
 * The reference's `dshot_decode_telemetry_value`, transcribed a second time.
 * Types are the reference's own numbering (0 eRPM .. 7 state/events) rather
 * than this module's enum, so that a reordering of the enum cannot make this
 * agree with a bug. `invalid` is the reference's DSHOT_TELEMETRY_INVALID - the
 * one value it refuses to store - and `value` is the reference's own scale,
 * which for an eRPM is a hundred times this module's.
 */
typedef struct {
    unsigned type;
    uint32_t value;
    int      invalid;
} decode_oracle_t;

static decode_oracle_t decode_oracle(uint16_t value, int edt_enabled)
{
    unsigned telemetryType = (unsigned)((value & 0x0f00u) >> 8);
    int is_erpm = (!edt_enabled) || (telemetryType & 1u) != 0u || telemetryType == 0u;
    decode_oracle_t out;

    if (is_erpm) {
        out.type = 0u;
        if (value == 0x0fffu) {
            out.value = 0u;
            out.invalid = 0;
        } else {
            /* `(value & 0x01ff) << ((value & 0xfe00) >> 9)`, the reference's
             * own conversion out of the GCR format (eeem mmmm mmmm). */
            uint32_t period = (uint32_t)(value & 0x01ffu) << ((value & 0xfe00u) >> 9);

            if (period == 0u) {
                out.value = 0xffffu;
                out.invalid = 1;
            } else {
                out.value = (1000000u * 60u / 100u + period / 2u) / period;
                out.invalid = 0;
            }
        }
    } else {
        out.type = telemetryType >> 1; /* the marker is the low bit, so it goes */
        out.value = (uint32_t)(value & 0x00ffu);
        out.invalid = 0;
    }

    return out;
}

/* Every value of the field, which is the whole domain a reply can carry. */
#define FIELD_VALUES 4096u

static int field_masks_are_the_four_bits(void)
{
    int bad = 0;
    unsigned v;

    if (AK_DSHOT_EDT_TYPE_MASK != 0x0f00u) { bad++; }
    if (AK_DSHOT_EDT_MARKER != 0x0100u) { bad++; }
    if (AK_DSHOT_EDT_PAYLOAD_MASK != 0x00ffu) { bad++; }

    /* Decision 1's consequence: the decoded type is the four-bit field halved,
     * so the field's top half reaches indices four to seven. A three-bit field
     * with a separate marker bit reaches four by a different route and is wrong
     * here - (field >> 1) & 3 gives 0..3, and 8, 10, 12 and 14 all land on a
     * type this module must not call them. */
    for (v = 0u; v < 16u; v++) {
        uint16_t word = (uint16_t)(v << 8);
        if ((unsigned)ak_dshot_edt_type_of(word) != (unsigned)(v >> 1)) {
            bad++;
        }
    }

    return bad == 0;
}

static int the_marker_or_zero_rule_holds(void)
{
    int bad = 0;
    unsigned field;
    unsigned extended = 0u;
    unsigned lowest_extended_field = 16u;

    for (field = 0u; field < 16u; field++) {
        uint16_t word = (uint16_t)(field << 8);
        int want = (field & 1u) != 0u || field == 0u;
        int got = ak_dshot_edt_is_erpm(word, 1);
        ak_dshot_edt_value_t value;
        ak_dshot_edt_status_t status;

        if (got != want) {
            bad++;
        }

        /* Dropping the `field == 0` clause alone: zero has the marker clear, so
         * a rule written as `field & 1` calls it extended and reads type 0 -
         * eRPM by the table - which would look right and be right by accident
         * everywhere except the value, where the period would not be read. */
        status = ak_dshot_edt_decode(word, 1, &value);
        if (got == 0) {
            extended++;
            if (field < lowest_extended_field) {
                lowest_extended_field = field;
            }
            if (status == AK_DSHOT_EDT_OK || status == AK_DSHOT_EDT_NO_UNIT) {
                /* fine: an extended type decoded */
            } else {
                bad++;
            }
        }
    }

    /* Decision 2's plain consequence, asserted rather than described: seven of
     * the sixteen fields reach an extended type, and the lowest of them is 2 -
     * never 1, because 1 has the marker set and the marker means "this is a
     * period". */
    if (extended != 7u) { bad++; }
    if (lowest_extended_field != 2u) { bad++; }

    return bad == 0;
}

static int the_two_widths_of_one_field(void)
{
    ak_dshot_edt_value_t value;

    /* Decision 3, both directions, on the same bit. 0x0200 read as an extended
     * type is a temperature whose payload is the low *eight* bits - so zero,
     * not 256 - and 0x0100 read as an eRPM is a period whose low *nine* bits
     * include that same bit 8, giving 256 us and 234400 eRPM. A reader who
     * reused one mask for both would answer 256 degrees and 117200 eRPM, and
     * both of those are numbers rather than refusals. */
    if (ak_dshot_edt_decode(0x0200u, 1, &value) != AK_DSHOT_EDT_OK) { return 0; }
    if (value.type != AK_DSHOT_EDT_TEMPERATURE) { return 0; }
    if (value.payload != 0u || value.celsius != 0u) { return 0; }

    if (ak_dshot_edt_decode(0x0100u, 1, &value) != AK_DSHOT_EDT_OK) { return 0; }
    if (value.type != AK_DSHOT_EDT_ERPM) { return 0; }
    if (value.payload != 0u) { return 0; }
    if (value.erpm != 234400u) { return 0; }

    return 1;
}

static int every_type_is_reachable_by_its_own_field(void)
{
    /* The field value that reaches each type, in the module's own order. eRPM
     * is the odd one out - it is reached by a marker-set field, not by index 0
     * of the table - so its row is field 1 and its reply is exercised below. */
    static const unsigned fields[AK_DSHOT_EDT_TYPE_COUNT] = { 1u, 2u, 4u, 6u, 8u, 10u, 12u, 14u };
    int bad = 0;
    unsigned i;

    for (i = 0u; i < AK_DSHOT_EDT_TYPE_COUNT; i++) {
        uint16_t word = (uint16_t)((fields[i] << 8) | 0x01u); /* payload 1, or the marker */
        ak_dshot_edt_value_t value;
        ak_dshot_edt_status_t status = ak_dshot_edt_decode(word, 1, &value);

        if (value.type != (ak_dshot_edt_type_t)i) { bad++; }

        if (i == 0u) {
            /* 0x0101: field 1, so a period - 257 us, 233500 eRPM. */
            if (status != AK_DSHOT_EDT_OK || value.erpm != 233500u) { bad++; }
        } else if (i == 1u) {
            if (status != AK_DSHOT_EDT_OK || value.celsius != 1u) { bad++; }
        } else if (i == 2u) {
            if (status != AK_DSHOT_EDT_OK || value.millivolts != 250u) { bad++; }
        } else if (i == 3u) {
            if (status != AK_DSHOT_EDT_OK || value.milliamps != 1000u) { bad++; }
        } else {
            /* Decision 5: no unit is invented for these, and the byte is still
             * handed over. */
            if (status != AK_DSHOT_EDT_NO_UNIT) { bad++; }
            if (value.payload != 1u) { bad++; }
            if (ak_dshot_edt_units_of(value.type) != AK_DSHOT_EDT_ESC_DEFINED) { bad++; }
        }
    }

    /* The two unit-bearing scales at their full byte, which is where a wrong
     * multiplier is largest: 255 counts is 63.75 V and 255 A. */
    {
        ak_dshot_edt_value_t value;

        if (ak_dshot_edt_decode(0x04ffu, 1, &value) != AK_DSHOT_EDT_OK) { bad++; }
        if (value.millivolts != 63750u) { bad++; }
        if (ak_dshot_edt_decode(0x06ffu, 1, &value) != AK_DSHOT_EDT_OK) { bad++; }
        if (value.milliamps != 255000u) { bad++; }
        if (ak_dshot_edt_decode(0x02c8u, 1, &value) != AK_DSHOT_EDT_OK) { bad++; }
        if (value.celsius != 200u) { bad++; }
    }

    /* A name for each of the eight, and a refusal rather than a read past the
     * end of the table for anything else. */
    if (strcmp(ak_dshot_edt_type_name(AK_DSHOT_EDT_TEMPERATURE), "temperature") != 0) { bad++; }
    if (strcmp(ak_dshot_edt_type_name(AK_DSHOT_EDT_STATE_EVENTS), "state/events") != 0) { bad++; }
    if (strcmp(ak_dshot_edt_type_name((ak_dshot_edt_type_t)AK_DSHOT_EDT_TYPE_COUNT), "unknown") != 0) { bad++; }

    return bad == 0;
}

static int a_temperature_of_zero_is_not_no_temperature(void)
{
    ak_dshot_edt_t edt;
    ak_dshot_edt_motor_t *motor;
    int bad = 0;

    ak_dshot_edt_init(&edt, 4u, 1);
    motor = &edt.motor[0];

    /* Nothing yet: the stored byte is zero and the bit is clear. */
    if (motor->value[AK_DSHOT_EDT_TEMPERATURE] != 0u) { bad++; }
    if ((motor->seen & (1u << AK_DSHOT_EDT_TEMPERATURE)) != 0u) { bad++; }

    /* A temperature frame carrying zero: same byte, and now the bit is set -
     * which is the whole of the difference between the two readings. */
    if (ak_dshot_edt_update(&edt, 0u, 0x0200u, 1, 0u) != AK_DSHOT_EDT_OK) { bad++; }
    if (motor->value[AK_DSHOT_EDT_TEMPERATURE] != 0u) { bad++; }
    if ((motor->seen & (1u << AK_DSHOT_EDT_TEMPERATURE)) == 0u) { bad++; }

    /* Decision 6's maximum: a session peak of the raw byte, and a later cooler
     * reading does not lower it. */
    if (ak_dshot_edt_update(&edt, 0u, 0x02ffu, 1, 10u) != AK_DSHOT_EDT_OK) { bad++; }
    if (motor->max_temp != 255u) { bad++; }
    if (ak_dshot_edt_update(&edt, 0u, 0x0214u, 1, 20u) != AK_DSHOT_EDT_OK) { bad++; }
    if (motor->max_temp != 255u) { bad++; }
    if (motor->value[AK_DSHOT_EDT_TEMPERATURE] != 20u) { bad++; }

    return bad == 0;
}

/*
 * Decision 7, and the finding this milestone did not go looking for.
 *
 * The reference's per-motor EDT flag is `edtAlwaysDecode || (telemetryTypes &
 * EXTENDED_MASK) != 0`, and `telemetryTypes` is written only with the type the
 * decoder produced - which is an extended type only when that flag was already
 * true. So the second clause can only be satisfied by a state it is itself a
 * precondition for: **on the reference's own law, a motor can never turn
 * extended telemetry on by sending an extended frame.** The only way in is
 * `edtAlwaysDecode`, which comes from the configuration
 * (`useDshotEdt == DSHOT_EDT_FORCE`).
 *
 * That is asserted here rather than described: every one of the field's 4096
 * values is driven through a fresh state that was not told to expect extended
 * telemetry, and the seen mask is checked after each one. It can be zero or
 * eRPM and nothing else, for ever.
 */
static int extended_telemetry_cannot_switch_itself_on(void)
{
    ak_dshot_edt_t edt;
    unsigned v;
    int bad = 0;

    ak_dshot_edt_init(&edt, 4u, 0);

    for (v = 0u; v < FIELD_VALUES; v++) {
        (void)ak_dshot_edt_update(&edt, 0u, (uint16_t)v, 1, (uint32_t)v);
        if ((edt.motor[0].seen & AK_DSHOT_EDT_EXTENDED_MASK) != 0u) {
            bad++;
        }
        if (ak_dshot_edt_enabled(&edt, 0u) != 0) {
            bad++;
        }
    }

    /* The same value, twice, once on each side of the flag - which is the
     * decision stated as a difference rather than as a rule. 0x0200 as a
     * temperature carrying zero, and as a period that is not one. */
    {
        ak_dshot_edt_t off;
        ak_dshot_edt_t on;
        ak_dshot_edt_value_t value;

        ak_dshot_edt_init(&off, 4u, 0);
        ak_dshot_edt_init(&on, 4u, 1);

        if (ak_dshot_edt_update(&off, 0u, 0x0200u, 1, 0u) != AK_DSHOT_EDT_BAD_ERPM) { bad++; }
        if (off.motor[0].seen != 0u) { bad++; }
        if (off.motor[0].last_type != 0xFFu) { bad++; }

        if (ak_dshot_edt_update(&on, 0u, 0x0200u, 1, 0u) != AK_DSHOT_EDT_OK) { bad++; }
        if (on.motor[0].last_type != (uint8_t)AK_DSHOT_EDT_TEMPERATURE) { bad++; }

        /* And the flag itself, as a function: a value that is an eRPM when off
         * is a temperature when on. */
        if (ak_dshot_edt_decode(0x02c8u, 0, &value) != AK_DSHOT_EDT_OK) { bad++; }
        if (value.type != AK_DSHOT_EDT_ERPM) { bad++; }
        if (ak_dshot_edt_decode(0x02c8u, 1, &value) != AK_DSHOT_EDT_OK) { bad++; }
        if (value.type != AK_DSHOT_EDT_TEMPERATURE || value.celsius != 200u) { bad++; }
    }

    return bad == 0;
}

static int the_store_gate_is_the_references_asymmetry(void)
{
    ak_dshot_edt_t edt;
    ak_dshot_edt_motor_t *motor;
    int bad = 0;

    ak_dshot_edt_init(&edt, 4u, 0);
    motor = &edt.motor[0];

    /* "Not turning" is stored, as the zero the reference's decoder returns for
     * it, and it sets the eRPM bit. */
    if (ak_dshot_edt_update(&edt, 0u, 0x0fffu, 1, 0u) != AK_DSHOT_EDT_STOPPED) { bad++; }
    if (motor->value[AK_DSHOT_EDT_ERPM] != 0u) { bad++; }
    if ((motor->seen & 1u) == 0u) { bad++; }
    if (motor->last_type != (uint8_t)AK_DSHOT_EDT_ERPM) { bad++; }

    /* A reply carrying no period is stored nowhere and leaves the mask alone -
     * which is decision 11, and the reason the two are separate statuses. */
    {
        ak_dshot_edt_t fresh;
        ak_dshot_edt_init(&fresh, 4u, 0);
        if (ak_dshot_edt_update(&fresh, 0u, 0x0200u, 1, 0u) != AK_DSHOT_EDT_BAD_ERPM) { bad++; }
        if (fresh.motor[0].seen != 0u) { bad++; }
        if (fresh.motor[0].last_type != 0xFFu) { bad++; }
    }

    /* A motor that is not on this state is not counted, because the rate is
     * about a wire and this is not on it. */
    {
        ak_dshot_edt_t two;
        ak_dshot_edt_init(&two, 2u, 0);
        if (ak_dshot_edt_update(&two, 2u, 0x0001u, 1, 0u) != AK_DSHOT_EDT_BAD_MOTOR) { bad++; }
        if (two.motor[2].quality.packet_sum != 0u) { bad++; }
        if (ak_dshot_edt_enabled(&two, 2u) != 0) { bad++; }
        /* And the motors past the count are cleared, not left from a previous
         * aircraft. */
        if (two.motor[3].seen != 0u || two.motor[3].value[0] != 0u) { bad++; }
    }

    return bad == 0;
}

static int a_speed_above_sixty_five_thousand_is_stored_whole(void)
{
    ak_dshot_edt_t edt;
    int bad = 0;

    /* Decision 12: the reference stores this in a uint16_t and hands on 34560 -
     * a plausible wrong speed. 0x0001 is a one-microsecond period, 60 000 000
     * eRPM, and the field can carry it. */
    ak_dshot_edt_init(&edt, 4u, 0);
    if (ak_dshot_edt_update(&edt, 0u, 0x0001u, 1, 0u) != AK_DSHOT_EDT_OK) { bad++; }

    {
        uint32_t stored = edt.motor[0].value[AK_DSHOT_EDT_ERPM];
        uint32_t narrow = stored & 0xFFFFu; /* what a sixteen-bit store keeps */

        if (stored != 60000000u) { bad++; }
        /* Equal to its own truncation exactly when it fits in sixteen bits, so
         * this is the case failing if the array is narrowed back. */
        if (stored == narrow) { bad++; }
    }

    return bad == 0;
}

/*
 * The counters. What counts as invalid is the caller's arbitration (decision
 * 10) - here it is "the GCR law refused it" - and every reply is counted,
 * refused or not.
 */
static int the_counters_count_replies_not_values(void)
{
    ak_dshot_edt_t edt;
    ak_dshot_edt_motor_t *motor;
    unsigned i;
    int bad = 0;

    ak_dshot_edt_init(&edt, 4u, 0);
    motor = &edt.motor[0];

    /* Five good and five refused, inside one bucket. */
    for (i = 0u; i < 10u; i++) {
        int valid = i < 5u;
        (void)ak_dshot_edt_update(&edt, 0u, 0x0101u, valid, 0u);
    }

    if (motor->quality.packet_sum != 10u) { bad++; }
    if (motor->quality.invalid_sum != 5u) { bad++; }
    if (ak_dshot_edt_quality_per_10k(&motor->quality) != 5000) { bad++; }

    /* A frame that folds and carries no period is a valid packet carrying a
     * fact about the motor, so it must not move the invalid count - which is
     * the arbitration, and the case fails if `valid` is ignored. */
    if (ak_dshot_edt_update(&edt, 0u, 0x0000u, 1, 0u) != AK_DSHOT_EDT_BAD_ERPM) { bad++; }
    if (ak_dshot_edt_update(&edt, 0u, 0x0fffu, 1, 0u) != AK_DSHOT_EDT_STOPPED) { bad++; }
    if (motor->quality.packet_sum != 12u) { bad++; }
    if (motor->quality.invalid_sum != 5u) { bad++; }

    /* The rate's resolution is where the acceptance threshold is: one bad
     * reply in two hundred is 50, and one in a hundred is 100, which is the
     * one percent phase 3 asks about. */
    {
        ak_dshot_edt_quality_t window;

        ak_dshot_edt_quality_init(&window);
        for (i = 0u; i < 200u; i++) {
            ak_dshot_edt_quality_update(&window, i != 0u, 0u);
        }
        if (ak_dshot_edt_quality_per_10k(&window) != 50) { bad++; }

        ak_dshot_edt_quality_init(&window);
        for (i = 0u; i < 100u; i++) {
            ak_dshot_edt_quality_update(&window, i != 0u, 0u);
        }
        if (ak_dshot_edt_quality_per_10k(&window) != 100) { bad++; }
    }

    return bad == 0;
}

static int no_replies_is_not_a_rate_of_zero(void)
{
    ak_dshot_edt_quality_t window;
    int bad = 0;

    ak_dshot_edt_quality_init(&window);
    if (ak_dshot_edt_quality_per_10k(&window) != -1) { bad++; }
    if (window.packet_sum != 0u || window.invalid_sum != 0u) { bad++; }

    /* One good reply is a rate of zero, and it is a different answer. */
    ak_dshot_edt_quality_update(&window, 1, 0u);
    if (ak_dshot_edt_quality_per_10k(&window) != 0) { bad++; }

    return bad == 0;
}

/*
 * The window: ten buckets, a rolling second, and the one place this module
 * deliberately does not do what the reference does.
 *
 * The reference clears only the bucket it is about to enter. Everything below
 * is arranged so that the difference is visible: three refused replies in
 * bucket 0, then a stall of a whole window, then one good reply. The reference's
 * version would answer 75 % - three bad replies in a window of four, when three
 * of those four are a second old and the window is a second long. This module
 * answers 0, because one reply arrived inside the window and it was good.
 */
static int the_window_forgets_what_it_left_behind(void)
{
    ak_dshot_edt_quality_t window;
    unsigned i;
    int bad = 0;

    ak_dshot_edt_quality_init(&window);

    for (i = 0u; i < 3u; i++) {
        ak_dshot_edt_quality_update(&window, 0, 0u); /* all refused, bucket 0 */
    }
    if (window.packet_sum != 3u || window.invalid_sum != 3u) { bad++; }

    /* Exactly a whole window later: the >= branch, and every bucket goes. */
    ak_dshot_edt_quality_update(&window, 1, 1000u);
    if (window.packet_sum != 1u) { bad++; }
    if (window.invalid_sum != 0u) { bad++; }
    if (ak_dshot_edt_quality_per_10k(&window) != 0) { bad++; }

    /* A partial rotation keeps what is still inside the second and drops the
     * rest, bucket by bucket rather than all at once. */
    ak_dshot_edt_quality_init(&window);
    for (i = 0u; i < 5u; i++) {
        ak_dshot_edt_quality_update(&window, 1, 0u); /* bucket 0 */
    }
    ak_dshot_edt_quality_update(&window, 1, 300u); /* bucket 3 */
    if (window.packet_sum != 6u) { bad++; }

    /* Bucket 0's five are 1100 ms old and the window is 1000: they leave on
     * the next call, and only they do. */
    ak_dshot_edt_quality_update(&window, 1, 1100u); /* bucket 11 */
    if (window.packet_sum != 2u) { bad++; }

    /* Nothing else moves it inside the same bucket. */
    for (i = 0u; i < 4u; i++) {
        ak_dshot_edt_quality_update(&window, 1, 1199u);
    }
    if (window.packet_sum != 6u) { bad++; }

    return bad == 0;
}

/*
 * The transcription check. Every value the field can carry, decoded by the
 * module and by the reference's own arithmetic, with extended telemetry off and
 * on - and the store gate held against the reference's DSHOT_TELEMETRY_INVALID
 * so that "which replies are remembered" is checked too, not just "what they
 * decode to".
 */
static int the_module_agrees_with_the_reference(void)
{
    unsigned v;
    unsigned edt;
    long checked = 0;
    int bad = 0;

    for (edt = 0u; edt < 2u; edt++) {
        for (v = 0u; v < FIELD_VALUES; v++) {
            decode_oracle_t want = decode_oracle((uint16_t)v, (int)edt);
            ak_dshot_edt_value_t got;
            ak_dshot_edt_status_t status = ak_dshot_edt_decode((uint16_t)v, (int)edt, &got);

            checked++;

            if ((unsigned)got.type != want.type) {
                bad++;
                continue;
            }

            if (want.type == 0u) {
                if (want.invalid) {
                    /* The reference refuses to store it and returns INVALID. */
                    if (status != AK_DSHOT_EDT_BAD_ERPM) { bad++; }
                } else if (want.value == 0u) {
                    if (status != AK_DSHOT_EDT_STOPPED) { bad++; }
                    if (got.erpm != 0u) { bad++; }
                } else {
                    if (status != AK_DSHOT_EDT_OK) { bad++; }
                    /* The reference's scale is a hundred times this one's. */
                    if (got.erpm / 100u != want.value) { bad++; }
                }
            } else {
                if (status != AK_DSHOT_EDT_OK && status != AK_DSHOT_EDT_NO_UNIT) { bad++; }
                if (got.payload != (uint8_t)want.value) { bad++; }
                if (got.type == AK_DSHOT_EDT_TEMPERATURE && got.celsius != want.value) { bad++; }
                if (got.type == AK_DSHOT_EDT_VOLTAGE &&
                    got.millivolts != want.value * AK_DSHOT_EDT_MV_PER_COUNT) { bad++; }
                if (got.type == AK_DSHOT_EDT_CURRENT &&
                    got.milliamps != want.value * AK_DSHOT_EDT_MA_PER_COUNT) { bad++; }
            }
        }
    }

    /* Printed as a measured sentence rather than as a bare count, and it is the
     * number this file's header claims. */
    printf("  ....     %ld replies decoded, both ways, and %d disagreed\n",
           checked, bad);
    return bad == 0;
}

void test_dshot_edt(void);

void test_dshot_edt(void)
{
    expect("edt: the type field is the four bits 11..8, halved",
           field_masks_are_the_four_bits());
    expect("edt: eRPM is the marker set or the field zero, and never type 1",
           the_marker_or_zero_rule_holds());
    expect("edt: the same bit 8 is a payload in one branch and a period in the other",
           the_two_widths_of_one_field());
    expect("edt: every type arrives by its own field value, and the four with no unit say so",
           every_type_is_reachable_by_its_own_field());
    expect("edt: a temperature of zero and no temperature are told apart",
           a_temperature_of_zero_is_not_no_temperature());
    expect("edt: a motor cannot switch extended telemetry on by sending it",
           extended_telemetry_cannot_switch_itself_on());
    expect("edt: not turning is stored and no period is not",
           the_store_gate_is_the_references_asymmetry());
    expect("edt: a speed above 65535 is stored whole",
           a_speed_above_sixty_five_thousand_is_stored_whole());
    expect("edt: the counters count replies, refused ones included",
           the_counters_count_replies_not_values());
    expect("edt: no replies is a rate of no replies, not a rate of zero",
           no_replies_is_not_a_rate_of_zero());
    expect("edt: the window forgets what it claims to have dropped",
           the_window_forgets_what_it_left_behind());
    expect("edt: all 4096 replies agree with the reference's arithmetic",
           the_module_agrees_with_the_reference());
}
