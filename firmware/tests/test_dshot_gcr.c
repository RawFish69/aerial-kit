/*
 * The reply half of bidirectional DShot, on a host: twenty-one levels in, an
 * eRPM out.
 *
 * What makes this file worth its length is that the module has no hardware
 * under it yet - there is no ESC on this bench that answers a frame, and no
 * capture of one anywhere on this machine (roadmap 3.1's "include real captures
 * in tests/fixtures/" is owed, not done). Everything here is therefore built
 * from two things that can be checked against each other: the reference's
 * arithmetic, and a second, independent transcription of its table.
 *
 * The cases that matter most are the ones a plausible-looking implementation
 * fails:
 *
 *   - **The bit order.** The reference shifts the *first* level it receives
 *     into the highest position of its word and reads each group of five from
 *     the top. Take the five levels in the order they arrive and shift them the
 *     other way - the obvious thing to write - and every group becomes a
 *     different table entry, most frames are refused, and the rest decode to a
 *     wrong number. `test_the_table` walks all thirty-two groups and would pass
 *     either way; the hand-derived frames below are what pin the direction.
 *   - **The fold's constant.** A frame this firmware *sends* is good when the
 *     fold is 0, and a reply it receives is good when the fold is 0xF. The two
 *     halves of the project's DShot code therefore disagree about the constant
 *     while agreeing about the function, and `test_the_fold_is_inverted` holds
 *     both to vectors that predate this module.
 *   - **What the check does not catch.** The fold is four bits of parity over a
 *     sixteen-bit word, so its guaranteed detection is a single level, and
 *     `test_error_detection` measures what that means rather than implying it is
 *     a guarantee: every one of the 81920 single-level errors over all 4096
 *     payloads is refused, and a measurable fraction of two-level ones are not.
 *     The acceptance criterion's "GCR CRC error rate < 1% over 5 minutes" is a
 *     property of a real wire and is not measurable here; what *is* measurable
 *     is on which errors the check is silent, and that is what is printed.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/flight/ak_dshot_gcr.h"
#include "../src/core/flight/ak_output.h"

/* The sixteen codes, transcribed a second time from the same reference line as
 * the table in src/core/flight/ak_dshot_gcr.c. Written here in wire order: the
 * first character is the first level that arrives, which is the top bit of the
 * group's index.
 *
 * Two transcriptions of one line catch a transposition and nothing else. They
 * cannot catch a misreading, and neither can any assertion in this file: what
 * catches that is a real capture read beside the ESC's own number, which this
 * bench cannot produce. The table is here because a test that reads the table
 * through the code it is testing would agree with any table at all. */
static const char *const code_of[16] = {
    "11001", "11011", "10010", "10011", "11101", "10101", "10110", "10111",
    "11010", "01001", "01010", "01011", "11110", "01101", "01110", "01111",
};

/* A reply carrying `value`, built the way an ESC sends it: the value in the top
 * twelve bits of the word, and a low nibble chosen so that the whole word folds
 * to 0xF.
 *
 * The low nibble comes from the module's own fold, so this is not an
 * independent check of the arithmetic - the hand-derived frames below are what
 * pin that. It is here to give those two frames company: it can build a frame
 * for any of the 4096 values, which no hand wants to work out. */
static void encode(uint16_t value, uint8_t *bits)
{
    uint16_t word = (uint16_t)(value << 4);

    word = (uint16_t)(word | (uint8_t)(ak_dshot_gcr_fold(word) ^ AK_DSHOT_GCR_FOLD_OK));

    bits[0] = 1u; /* the start bit; anything nonzero is a start bit to a reader */
    for (unsigned s = 0u; s < 4u; s++) {
        uint8_t nibble = (uint8_t)((word >> (12u - 4u * s)) & 0x0Fu);

        for (unsigned k = 0u; k < 5u; k++) {
            bits[1u + 5u * s + k] = (uint8_t)(code_of[nibble][k] - '0');
        }
    }
}

/* One group of five levels, read back as the nibble the module makes of it.
 * The other fifteen levels are zeros, which is a group that is not a code, so
 * only the first nibble means anything. */
static uint8_t nibble_of_group(uint8_t index)
{
    uint8_t bits[AK_DSHOT_GCR_BITS];
    ak_dshot_gcr_frame_t frame;

    bits[0] = 1u;
    for (unsigned k = 0u; k < 5u; k++) {
        bits[1u + k] = (uint8_t)((index >> (4u - k)) & 1u);
    }
    for (unsigned i = 6u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = 0u;
    }

    ak_dshot_gcr_read(bits, &frame);
    return frame.nibbles[0];
}

/* Does this group of five levels contain three zeros in a row, or begin or end
 * with two? The property the codebook nearly has; see the test below. */
static int has_a_long_zero_run(const char *five)
{
    for (unsigned i = 0u; i + 2u < 5u; i++) {
        if (five[i] == '0' && five[i + 1u] == '0' && five[i + 2u] == '0') {
            return 1;
        }
    }
    return (five[0] == '0' && five[1] == '0') || (five[3] == '0' && five[4] == '0');
}

static void test_the_table(void)
{
    unsigned seen[16];
    unsigned codes_found = 0u;
    unsigned agree = 0u;
    unsigned invalid_with_the_property = 0u;

    for (unsigned i = 0u; i < 16u; i++) {
        seen[i] = 0u;
    }

    for (unsigned index = 0u; index < 32u; index++) {
        char group[6];
        uint8_t nibble;

        for (unsigned k = 0u; k < 5u; k++) {
            group[k] = (char)('0' + ((index >> (4u - k)) & 1u));
        }
        group[5] = '\0';

        nibble = nibble_of_group((uint8_t)index);

        if (nibble == AK_DSHOT_GCR_BAD) {
            /* The one thing every refused group must be is *sayable*: it either
             * breaks the zero-run property or it is the single exception the
             * module's comment names. */
            if (has_a_long_zero_run(group) || strcmp(group, "11111") == 0) {
                invalid_with_the_property++;
            }
        } else {
            codes_found++;
            seen[nibble]++;
            /* And the code that carries this nibble is the one written down
             * above, level for level. */
            if (strcmp(group, code_of[nibble]) == 0) {
                agree++;
            }
        }
    }

    int one_each = 1;

    for (unsigned i = 0u; i < 16u; i++) {
        one_each = one_each && seen[i] == 1u;
    }

    expect("sixteen of the thirty-two groups are codes", codes_found == 16u);
    expect("every nibble is carried by exactly one group", one_each);
    expect("each code is the one written down for its nibble", agree == 16u);
    expect("every refused group is refused for a stated reason",
           invalid_with_the_property == 16u);

    /* The shape: no code has three zeros in a row and none begins or ends with
     * two, which is what makes a run of zeros a boundary a receiver can count.
     * Fifteen of the sixteen codes are exactly the groups with that property
     * and `11111` has it and is not a code - so the check above is "sixteen of
     * sixteen refused groups have a stated reason", not "the property is the
     * table", and the difference is the exception named in the module. */
    unsigned has_property = 0u;

    for (unsigned index = 0u; index < 32u; index++) {
        char group[6];

        for (unsigned k = 0u; k < 5u; k++) {
            group[k] = (char)('0' + ((index >> (4u - k)) & 1u));
        }
        group[5] = '\0';
        if (!has_a_long_zero_run(group)) {
            has_property++;
        }
    }
    expect("seventeen groups have the property and sixteen of them are codes",
           has_property == 17u && codes_found == 16u);
}

static void test_hand_derived_frames(void)
{
    /* Two frames worked out with a pen, so that the decoder is held to
     * arithmetic that was not produced by running it.
     *
     * (a) "not turning", the value 0x0fff. As a word: 0x0fff << 4 = 0xfff0.
     *     fold: 0xfff0 ^ 0x00ff = 0xff0f; 0xff0f ^ 0x0ff0 = 0xf0ff -> 0xf, so
     *     the low nibble is 0xf ^ 0xf = 0 and the word is already right.
     *     Symbols, most significant first: f, f, f, 0 ->
     *     "01111" "01111" "01111" "11001", so the frame is
     *     1 01111 01111 01111 11001 = 101111011110111111001.
     *
     * (b) 30000 eRPM, which a 14-pole motor turns at 4285 rpm. The ESC sends
     *     the commutation *period*: 2000 us = 0x7d0, and the field packs it as
     *     a 9-bit mantissa with a 7-bit exponent, 0x7d0 = 500 << 2, so
     *     exponent 2, mantissa 500, value = (2 << 9) | 500 = 0x5f4.
     *     As a word: 0x5f4 << 4 = 0x5f40. fold: 0x5f40 ^ 0x005f = 0x5f1f;
     *     0x5f1f ^ 0x05f1 = 0x5aee -> 0xe, so the low nibble is 0xe ^ 0xf = 1
     *     and the word is 0x5f41. Symbols: 5, f, 4, 1 ->
     *     "10101" "01111" "11101" "11011", so the frame is
     *     1 10101 01111 11101 11011 = 110101011111110111011.
     *
     * The second one is the frame a decoding error would most likely produce a
     * plausible wrong answer for: it is a real number from a real motor, not a
     * corner of the field. */
    static const char *const stopped_frame = "101111011110111111001";
    static const char *const turning_frame = "110101011111110111011";

    uint8_t bits[AK_DSHOT_GCR_BITS];
    uint8_t built[AK_DSHOT_GCR_BITS];
    ak_dshot_gcr_frame_t frame;
    uint16_t value = 0u;
    uint32_t erpm = 0u;

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(stopped_frame[i] - '0');
    }

    ak_dshot_gcr_read(bits, &frame);
    expect("the stopped frame is four codes and no bad group", frame.bad == 4u);
    expect("the stopped frame reads as the word that was worked out by hand",
           frame.word == 0xFFF0u && frame.fold == 0xFu);
    expect("the frame encoder builds the same levels",
           (encode(0x0FFFu, built),
            memcmp(built, bits, AK_DSHOT_GCR_BITS) == 0));
    expect("and it decodes to 0x0fff",
           ak_dshot_gcr_decode(bits, &value) == AK_DSHOT_GCR_OK && value == 0x0FFFu);
    expect("which is the one value that means not turning",
           ak_dshot_erpm_from_value(value, &erpm) == AK_DSHOT_ERPM_STOPPED && erpm == 0u);
    expect("and reports no period rather than its bits, which are 65408 us",
           ak_dshot_period_us(0x0FFFu) == 0u);

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(turning_frame[i] - '0');
    }

    ak_dshot_gcr_read(bits, &frame);
    expect("the turning frame is four codes and no bad group", frame.bad == 4u);
    expect("the turning frame reads as the word that was worked out by hand",
           frame.word == 0x5F41u && frame.fold == 0xFu);
    expect("the frame encoder builds the same levels",
           (encode(0x5F4u, built),
            memcmp(built, bits, AK_DSHOT_GCR_BITS) == 0));
    value = 0u;
    expect("and it decodes to 0x5f4",
           ak_dshot_gcr_decode(bits, &value) == AK_DSHOT_GCR_OK && value == 0x5F4u);
    expect("0x5f4 is a 2000 us commutation period", ak_dshot_period_us(value) == 2000u);
    expect("which is 30000 eRPM",
           ak_dshot_erpm_from_value(value, &erpm) == AK_DSHOT_ERPM_TURNING &&
           erpm == 30000u);
    expect("and 4285 rpm on a 14-pole motor", ak_dshot_rpm(erpm, 14u) == 4285u);

    /* The group order, which this check does *not* cover, and which was written
     * here as "swapping two groups is refused" until the test said otherwise.
     *
     * Swapping two adjacent 4-bit groups leaves the fold exactly where it was,
     * for every pair of nibbles and at every one of the three positions - the
     * delta is one nibble repeated twice, and a repeated nibble folds to zero
     * wherever it sits. So a reader that takes the four groups in the wrong
     * order produces a frame that passes and carries a different number, and
     * nothing in this module can catch it. What catches it is a real capture
     * read beside the ESC's own figure, which is the acceptance criterion's
     * "matching a tachometer or the ESC's own telemetry within 2%" and is still
     * owed. */
    uint8_t swapped[AK_DSHOT_GCR_BITS];
    unsigned invisible = 0u;

    for (unsigned a = 0u; a < 16u; a++) {
        for (unsigned b = 0u; b < 16u; b++) {
            for (unsigned shift = 0u; shift < 3u; shift++) {
                uint16_t pair = (uint16_t)((uint16_t)(a << 4) | b);
                uint16_t backwards = (uint16_t)((uint16_t)(b << 4) | a);

                if (ak_dshot_gcr_fold((uint16_t)((uint16_t)(pair << (4u * shift)) ^
                                                 (uint16_t)(backwards << (4u * shift)))) == 0u) {
                    invisible++;
                }
            }
        }
    }
    expect("a swap of two adjacent groups is invisible to the fold, 768 in 768",
           invisible == 768u);

    memcpy(swapped, bits, AK_DSHOT_GCR_BITS);
    for (unsigned k = 0u; k < 5u; k++) {
        swapped[1u + k] = bits[6u + k];
        swapped[6u + k] = bits[1u + k];
    }
    value = 0u;
    expect("so a frame with two groups swapped is refused by nothing",
           ak_dshot_gcr_decode(swapped, &value) == AK_DSHOT_GCR_OK);
    expect("and it decodes to a different number: 0xf54, not 0x5f4", value == 0xF54u);

    /* A frame off by one level at the front: the levels are what a capture
     * gives, so this is the mistake a port makes, not a decoder bug. It is
     * refused - here. That it is refused *here* is not a guarantee it is
     * refused in general, which is the point of test_error_detection. */
    memcpy(swapped, bits, AK_DSHOT_GCR_BITS);
    for (unsigned i = 1u; i < AK_DSHOT_GCR_BITS; i++) {
        swapped[i - 1u] = bits[i];
    }
    swapped[AK_DSHOT_GCR_BITS - 1u] = 1u;
    expect("a frame sliced one level early is refused, this time",
           ak_dshot_gcr_decode(swapped, &value) != AK_DSHOT_GCR_OK);
}

static void test_the_fold_is_inverted(void)
{
    /* The three frames tests/test_aerialkit.c has pinned by hand since before
     * this module existed, plus the packer's own crc: what this firmware sends
     * is good when the fold is zero. */
    expect("the disarmed frame folds to 0", ak_dshot_gcr_fold(ak_dshot_pack(0, 0)) == 0u);
    expect("full throttle with telemetry folds to 0",
           ak_dshot_gcr_fold(ak_dshot_pack(2047, 1)) == 0u);
    expect("throttle 1000 without telemetry folds to 0",
           ak_dshot_gcr_fold(ak_dshot_pack(1000, 0)) == 0u);
    /* The crc covers the frame's top twelve bits - eleven of throttle and the
     * telemetry bit - so the value below is (1000 << 1) | 0, which is what the
     * packer takes and what the reply's fold has to agree with. */
    uint16_t value12 = (uint16_t)(1000u << 1);

    expect("and its low nibble is the packer's crc, not its complement",
           ak_dshot_pack(1000, 0) ==
               (uint16_t)((uint16_t)(value12 << 4) | ak_dshot_crc(value12)) &&
           ak_dshot_pack(1000, 0) == 0x7D0Au);

    /* And the same payload both ways: the frame this firmware would send folds
     * to 0, the reply carrying that payload folds to 0xF, and the two low
     * nibbles are complements. This is docs/03-attribution.md's "the crc is
     * inverted when bidirectional telemetry is in use", checked over the whole
     * twelve-bit field rather than at one point. */
    unsigned inverted = 0u;

    for (unsigned payload = 0u; payload < 4096u; payload++) {
        uint8_t bits[AK_DSHOT_GCR_BITS];
        uint16_t word = 0u;
        ak_dshot_gcr_frame_t frame;

        encode((uint16_t)payload, bits);
        ak_dshot_gcr_read(bits, &frame);
        word = (uint16_t)(payload << 4);
        if (frame.word == (uint16_t)(word | (uint8_t)(ak_dshot_gcr_fold(word) ^ AK_DSHOT_GCR_FOLD_OK)) &&
            ak_dshot_gcr_fold(word) == ak_dshot_crc((uint16_t)payload) &&
            ak_dshot_gcr_fold(ak_dshot_pack((uint16_t)(payload >> 1),
                                            (int)(payload & 1u))) == 0u) {
            inverted++;
        }
    }
    expect("for every payload, the reply's nibble is the frame's complement",
           inverted == 4096u);
}

static void test_error_detection(void)
{
    /* What the fold catches, measured rather than asserted.
     *
     * The fold is a linear map from the 16-bit word onto 4 bits, so a
     * uniformly random word error is caught 15 times in 16 whatever it was,
     * and single-level errors are caught always - which is the guarantee, and
     * the reason the reference gets away with four bits. Over *real frames* and
     * *real error patterns* the numbers are these, and they are printed so that
     * a later change to the table or the fold has to show itself here.
     *
     * The 0x0fff marker is left out of the sweep: its value is refused before
     * the fold is consulted, so including it would measure a path no caller
     * takes. */
    unsigned long single_seen = 0u,
                  single_refused = 0u,
                  double_seen = 0u,
                  double_refused = 0u,
                  double_wrong = 0u,
                  quad_seen = 0u,
                  quad_refused = 0u,
                  quad_wrong = 0u;
    unsigned kernel[16];
    int kernel_ok = 1;
    unsigned random_caught = 0u;

    for (unsigned i = 0u; i < 16u; i++) {
        kernel[i] = 0u;
    }

    for (unsigned payload = 0u; payload < 4096u; payload++) {
        uint8_t sent[AK_DSHOT_GCR_BITS];

        encode((uint16_t)payload, sent);

        for (unsigned i = 1u; i < AK_DSHOT_GCR_BITS; i++) {
            uint8_t flipped[AK_DSHOT_GCR_BITS];
            uint16_t got = 0u;

            memcpy(flipped, sent, AK_DSHOT_GCR_BITS);
            flipped[i] ^= 1u;
            single_seen++;
            if (ak_dshot_gcr_decode(flipped, &got) != AK_DSHOT_GCR_OK ||
                got != (uint16_t)payload) {
                single_refused++;
            }
        }

        for (unsigned i = 1u; i < AK_DSHOT_GCR_BITS; i++) {
            for (unsigned j = i + 1u; j < AK_DSHOT_GCR_BITS; j++) {
                uint8_t flipped[AK_DSHOT_GCR_BITS];
                uint16_t got = 0u;

                memcpy(flipped, sent, AK_DSHOT_GCR_BITS);
                flipped[i] ^= 1u;
                flipped[j] ^= 1u;
                double_seen++;
                if (ak_dshot_gcr_decode(flipped, &got) == AK_DSHOT_GCR_OK) {
                    if (got != (uint16_t)payload) {
                        double_wrong++;
                    }
                } else {
                    double_refused++;
                }
            }
        }

        /* One level wrong in each of the four symbols, which is the shape of
         * error a single noisy edge cannot produce but a mis-sliced frame can. */
        for (unsigned a = 0u; a < 5u; a++) {
            for (unsigned b = 0u; b < 5u; b++) {
                for (unsigned c = 0u; c < 5u; c++) {
                    for (unsigned d = 0u; d < 5u; d++) {
                        unsigned pos[4] = { a, b, c, d };
                        uint8_t flipped[AK_DSHOT_GCR_BITS];
                        uint16_t got = 0u;

                        memcpy(flipped, sent, AK_DSHOT_GCR_BITS);
                        for (unsigned s = 0u; s < 4u; s++) {
                            flipped[1u + 5u * s + pos[s]] ^= 1u;
                        }
                        quad_seen++;
                        if (ak_dshot_gcr_decode(flipped, &got) == AK_DSHOT_GCR_OK) {
                            if (got != (uint16_t)payload) {
                                quad_wrong++;
                            }
                        } else {
                            quad_refused++;
                        }
                    }
                }
            }
        }
    }

    printf("    single level flipped: %lu of %lu refused (%.2f%%)\n",
           single_refused, single_seen,
           100.0 * (double)single_refused / (double)single_seen);
    printf("    two levels flipped:   %lu of %lu refused (%.2f%%), %lu decoded wrong (%.2f%%)\n",
           double_refused, double_seen,
           100.0 * (double)double_refused / (double)double_seen,
           double_wrong, 100.0 * (double)double_wrong / (double)double_seen);
    printf("    four levels, one per symbol: %lu of %lu refused (%.2f%%), %lu decoded wrong (%.2f%%)\n",
           quad_refused, quad_seen,
           100.0 * (double)quad_refused / (double)quad_seen,
           quad_wrong, 100.0 * (double)quad_wrong / (double)quad_seen);

    expect("every single-level error is refused", single_refused == single_seen);
    expect("and none of them decodes to a wrong value",
           single_seen == 81920u && single_refused == 81920u);

    /* The negative result, stated as one: the check is not a guarantee against
     * more than one level, and a test that only asserted the line above would
     * let a reader believe it was. Both of these are the *expected* outcome -
     * they fail if the fold is changed into something stronger than the
     * reference's, which would be a deviation, not a fix. */
    expect("two-level errors are not all caught", double_wrong > 0u);
    expect("four-level errors are not all caught", quad_wrong > 0u);
    expect("and most of both are still refused",
           double_refused * 10u > double_seen * 9u && quad_refused * 10u > quad_seen * 9u);

    /* The start bit is discarded, which is the reference's behaviour and a real
     * limit on what a port can get wrong silently: a capture that is one level
     * late is not caught by this function at all when the levels happen to line
     * up. Flipping it changes nothing, and saying so is the point. */
    uint8_t sent[AK_DSHOT_GCR_BITS];
    uint8_t flipped[AK_DSHOT_GCR_BITS];
    uint16_t got = 0u;

    encode(0x5F4u, sent);
    memcpy(flipped, sent, AK_DSHOT_GCR_BITS);
    flipped[0] ^= 1u;
    expect("the start bit is read as a start bit and nothing else",
           memcmp(flipped, sent, AK_DSHOT_GCR_BITS) != 0 &&
           ak_dshot_gcr_decode(flipped, &got) == AK_DSHOT_GCR_OK && got == 0x5F4u);

    /* The fold as a map: sixteen values, 4096 words each, and 61440 of the
     * 65536 possible word errors caught. Both numbers come out of the
     * arithmetic above rather than being assumed. */
    for (unsigned word = 0u; word < 65536u; word++) {
        kernel[ak_dshot_gcr_fold((uint16_t)word)]++;
        if (ak_dshot_gcr_fold((uint16_t)word) != 0u) {
            random_caught++;
        }
    }
    for (unsigned i = 0u; i < 16u; i++) {
        kernel_ok = kernel_ok && kernel[i] == 4096u;
    }
    expect("the fold has 4096 words per value: four bits of parity", kernel_ok);
    expect("a uniformly random word error is caught 15 times in 16",
           random_caught == 61440u);

    /* And the group-by-group refusals a caller has to be able to describe. */
    ak_dshot_gcr_frame_t frame;

    encode(0x5F4u, sent);
    memcpy(flipped, sent, AK_DSHOT_GCR_BITS);
    flipped[1u + 5u] = (uint8_t)(sent[1u + 5u] ^ 1u); /* the second symbol's top level */
    ak_dshot_gcr_read(flipped, &frame);
    expect("a frame with a group that is not a code names the group",
           frame.bad == 1u && frame.nibbles[0] == 5u && frame.word == 0u &&
           frame.fold == 0u);
    expect("and the groups after it read as refusals, not as leftovers",
           frame.nibbles[2] == AK_DSHOT_GCR_BAD && frame.nibbles[3] == AK_DSHOT_GCR_BAD);
    expect("the first group is still reported, because it arrived",
           frame.nibbles[0] == 5u);
    expect("a group that is not a code is refused by the decoder",
           ak_dshot_gcr_decode(flipped, &got) == AK_DSHOT_GCR_BAD_SYMBOL);
}

static void test_erpm_conversion(void)
{
    uint32_t erpm = 0u;

    /* The field is a period, so the arithmetic has three shapes of answer:
     * turning, stopped, and not a number. Each is checked at the edge where it
     * starts and at one place either side of the cap. */
    struct {
        uint16_t value;
        uint32_t period;
        ak_dshot_erpm_t verdict;
        uint32_t erpm;
        const char *why;
    } const cases[] = {
        { 0x001u, 1u,       AK_DSHOT_ERPM_TURNING, 60000000u, "one microsecond per electrical revolution" },
        { 0x002u, 2u,       AK_DSHOT_ERPM_TURNING, 30000000u, "and two" },
        { 0x100u, 256u,     AK_DSHOT_ERPM_TURNING, 234400u,   "mantissa 256 at exponent 0" },
        { 0x5F4u, 2000u,    AK_DSHOT_ERPM_TURNING, 30000u,    "the frame worked out by hand" },
        { 0x0FFFu, 0u,      AK_DSHOT_ERPM_STOPPED, 0u,        "the not-turning marker" },
        { 0x0000u, 0u,      AK_DSHOT_ERPM_INVALID, 0u,        "mantissa zero is not a period" },
        { 0x0600u, 0u,      AK_DSHOT_ERPM_INVALID, 0u,        "exponent 3, mantissa zero, ditto" },
    };

    /* `erpm` starts at zero for each case, which is also what the two invalid
     * rows expect: from this alone they cannot tell a function that wrote a
     * zero from one that wrote nothing. That difference is a promise of the
     * module and gets its own case below. */
    for (unsigned i = 0u; i < sizeof cases / sizeof cases[0]; i++) {
        erpm = 0u;
        expect(cases[i].why,
               ak_dshot_period_us(cases[i].value) == cases[i].period &&
               ak_dshot_erpm_from_value(cases[i].value, &erpm) == cases[i].verdict &&
               erpm == cases[i].erpm);
    }

    /* And the promise: a value that is not a period leaves the caller's number
     * alone, so a caller that ignores the verdict reads back its own number
     * rather than a zero it could mistake for a stopped motor. */
    uint32_t untouched = 0x12345678u;

    expect("an invalid value writes nothing",
           ak_dshot_erpm_from_value(0x0000u, &untouched) == AK_DSHOT_ERPM_INVALID &&
           untouched == 0x12345678u);
    expect("a stopped one writes, because zero is its answer",
           ak_dshot_erpm_from_value(0x0FFFu, &untouched) == AK_DSHOT_ERPM_STOPPED &&
           untouched == 0u);

    /* The field is twelve bits - three of exponent, nine of mantissa - and that
     * is not a detail of the arithmetic but the thing that decides what a reply
     * can say at all. It is written down here because the reference's masks are
     * written for a *sixteen*-bit variable and reading them that way is how the
     * first version of this file came to assert a case no wire can produce. */
    expect("the field a reply carries is twelve bits", AK_DSHOT_VALUE_MASK == 0x0FFFu);

    /* The widest period the field can describe, and the slowest eRPM that
     * therefore exists: 510 << 7 = 65280 us for the largest value that is a
     * period at all (0x0ffe; 0x0fff, the marker, would be 511 << 7 = 65408 us
     * if it were one, which is why it has to be caught by name). Reporting this
     * period as 900 eRPM - the coarsest figure the arithmetic gives - is what
     * makes the module's "too slow to report" branch unreachable. */
    expect("the widest period the field can carry is exponent 7's mantissa 510",
           ak_dshot_period_us(0x0FFEu) == 65280u); /* 510 << 7 */
    expect("and it is still reportable, at 900 eRPM",
           ak_dshot_erpm_from_value(0x0FFEu, &erpm) == AK_DSHOT_ERPM_TURNING &&
           erpm == 900u);
    expect("the marker's own bits are the period just past it",
           /* 511 << 7, which the arithmetic would read as 900 eRPM too - the
            * reason "not turning" is a special case and not a large period */
           ((uint32_t)511u << 7) == 65408u);

    /* Swept rather than argued, over the whole field: every one of its 4096
     * values is either the not-turning marker or a period this arithmetic
     * reports, and the eight that are neither are the eight with a mantissa of
     * zero - the ones the reference refuses with `if (!value)`. */
    unsigned turning = 0u;
    unsigned stopped = 0u;
    unsigned invalid = 0u;

    for (unsigned value = 0u; value <= (unsigned)AK_DSHOT_VALUE_MASK; value++) {
        switch (ak_dshot_erpm_from_value((uint16_t)value, &erpm)) {
        case AK_DSHOT_ERPM_TURNING: turning++; break;
        case AK_DSHOT_ERPM_STOPPED: stopped++; break;
        default:                    invalid++; break;
        }
    }
    expect("the field's 4096 values are one marker, 4087 periods and 8 nothing",
           stopped == 1u && invalid == 8u && turning == 4087u);
    expect("and the eight with no period are the ones with a zero mantissa",
           ak_dshot_period_us(0x0000u) == 0u && ak_dshot_period_us(0x0E00u) == 0u &&
           ak_dshot_period_us(0x0201u) != 0u);

    /* And the guard that makes the sweep above a property of the field rather
     * than of the arithmetic: a number wider than twelve bits is refused, not
     * converted. Reading the reference's masks off a sixteen-bit variable is the
     * specific mistake this catches - a caller that hands in the whole decoded
     * word, whose top nibble is the frame's check rather than part of the number
     * - and it is worth catching because the answer it produces is *plausible*:
     * 0x1234 read that way is 26624 us per electrical revolution, which is 2300
     * eRPM. Nothing about that number would look wrong to a reader. */
    expect("a value wider than the field is refused as not a reply's",
           ak_dshot_period_us(0x1234u) == 0u && ak_dshot_period_us(0x5F41u) == 0u &&
           ak_dshot_period_us(0xFFFFu) == 0u &&
           ak_dshot_erpm_from_value(0x1234u, &erpm) == AK_DSHOT_ERPM_INVALID);
    expect("and the answer it would have given is one a motor could have",
           /* The reference's arithmetic on 0x1234 read as a sixteen-bit value:
            * mantissa 0x34 shifted by exponent 9. */
           ((uint32_t)(0x1234u & 0x01FFu) << ((0x1234u & 0xFE00u) >> 9)) == 26624u &&
           (600000u + 26624u / 2u) / 26624u * 100u == 2300u);

    /* A smaller number is a faster motor, so the ordering a filter needs is
     * over the *period*: eRPM must never rise while the period rises. It is
     * written that way, per exponent, because the field itself is not sorted -
     * and this was written here as a sweep of the field until the sweep failed,
     * which is the failure mode a caller would have: exponent 0's largest
     * mantissa is 511 microseconds and the very next field value is exponent 1
     * with a mantissa of 0, so a larger field value can be a much faster
     * motor. */
    int ordered = 1;

    for (unsigned exponent = 0u; exponent <= 4u; exponent++) {
        uint32_t previous = 0u;

        for (unsigned mantissa = 1u; mantissa <= 511u; mantissa++) {
            uint16_t value = (uint16_t)((exponent << 9) | mantissa);
            uint32_t this_one = 0u;

            if (ak_dshot_erpm_from_value(value, &this_one) != AK_DSHOT_ERPM_TURNING) {
                continue;
            }
            if (previous != 0u && this_one > previous) {
                ordered = 0;
            }
            previous = this_one;
        }
    }
    expect("within an exponent, eRPM never rises as the period rises", ordered);

    /* And the statement that costs a caller the most if it is assumed instead:
     * the largest mantissa of one exponent is the slowest of its block and the
     * smallest of the next block is the fastest of the whole field. */
    uint32_t slowest = 0u;
    uint32_t fastest = 0u;

    expect("the largest period in exponent 0 is 511 us of 117400 eRPM",
           ak_dshot_period_us(0x01FFu) == 511u &&
           ak_dshot_erpm_from_value(0x01FFu, &slowest) == AK_DSHOT_ERPM_TURNING &&
           slowest == 117400u);
    expect("the next field value is 2 us of 30000000 eRPM",
           ak_dshot_period_us(0x0201u) == 2u &&
           ak_dshot_erpm_from_value(0x0201u, &fastest) == AK_DSHOT_ERPM_TURNING &&
           fastest == 30000000u);
    expect("so a larger field value is a much faster motor, not a slower one",
           0x0201u > 0x01FFu && fastest > slowest);

    /* And to rpm, which is the number the acceptance criterion measures against
     * a tachometer. Two poles are one electrical revolution per turn, and a
     * count below two is not a motor. */
    expect("two poles turn once per electrical revolution",
           ak_dshot_rpm(30000u, 2u) == 30000u);
    expect("fourteen poles turn seven times per fourteen electrical ones",
           ak_dshot_rpm(30000u, 14u) == 4285u);
    expect("twelve poles of the same motor", ak_dshot_rpm(30000u, 12u) == 5000u);
    expect("a pole count below two is not a motor, not a division",
           ak_dshot_rpm(30000u, 1u) == 0u && ak_dshot_rpm(30000u, 0u) == 0u);
    expect("a stopped motor turns at no rpm", ak_dshot_rpm(0u, 14u) == 0u);
}

void test_dshot_gcr(void)
{
    printf("\n  the GCR codebook\n");
    test_the_table();

    printf("  frames worked out by hand\n");
    test_hand_derived_frames();

    printf("  the fold, and which way round it is\n");
    test_the_fold_is_inverted();

    printf("  what the fold catches, and what it does not\n");
    test_error_detection();

    printf("  the telemetry value: a period, and a speed\n");
    test_erpm_conversion();
}
