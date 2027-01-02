/*
 * The blackbox's delta encoder.
 *
 * Phase 4's acceptance clause for this half is one sentence - "host test
 * round-trips encoder -> decoder bit-exactly" - and that sentence is the easy
 * case here. A round trip that is bit-exact on a smooth flight passes just as
 * happily on an encoder whose deltas are wrong, because a wrong delta that is
 * wrong the same way twice still adds up: the decoder subtracts what the
 * encoder added, and both are consistently wrong. So the cases below are
 * arranged around the things a round trip cannot see.
 *
 *   - **The I-frame is the fixed-width record, byte for byte.** Asserted
 *     against `ak_log_encode_record` and not against a description of it: this
 *     is what lets a reader that predates this module read a log's keyframes,
 *     and it is the property that would silently stop being true the first time
 *     a field was added to one of the two tables and not the other.
 *   - **The size bound holds for every input, including the ones that are not
 *     a flight.** A log of pure noise is the case a codec with no fallback
 *     loses on, so it is generated here explicitly and the bound asserted on
 *     it - no frame in this file, on any input, may exceed the fixed record
 *     plus its type byte.
 *   - **The limits of every width.** INT16_MIN and INT32_MIN are the two
 *     values a sign extension gets wrong, and they are also the two that a
 *     zigzag written as `v >> 63` gets wrong. Three of the four defects this
 *     milestone put back deliberately were caught by exactly this case.
 *   - **Every refusal.** A delta with no keyframe before it, a type byte that
 *     is not a type, a varint that does not end, a map bit for a field the log
 *     does not carry. A codec's failures in the field are all of this shape -
 *     bytes that were not what the reader expected - and the requirement is
 *     that each one stops the walk rather than producing a number.
 *
 * The records are compared with `memcmp` over a struct that is `memset` to
 * zero on both sides. That is not tidiness: `ak_log_record_t` has padding
 * between `flags` and `lat_e7`, the codec never writes it, and a test that
 * compared two records built by two different functions would be comparing
 * uninitialised bytes and failing on one build in ten.
 */

#include <stdio.h>
#include <string.h>

#include "ak_logenc.h"
#include "tests.h"

#define FRAMES 512u

/* A deterministic generator, so that "this flight" means the same bytes on
 * every machine and a size printed by one run can be compared with another. */
static uint32_t g_rng;

static uint32_t rnd(void)
{
    g_rng = g_rng * 1664525u + 1013904223u;
    return g_rng >> 9;
}

static int rnd_between(int lo, int hi)
{
    return lo + (int)(rnd() % (uint32_t)(hi - lo + 1));
}

/*
 * A flight that behaves the way a flight behaves: smooth where a real one is
 * smooth, and noisy where it is noisy.
 *
 * `noise` is the whole point of the parameter. At 0 the record is a clean
 * trajectory and the deltas are small, which is the case the format is for. At
 * 1 the gyro and the motors are jittered across most of their range, which is
 * the case the format must not lose on.
 */
static void make_record(ak_log_record_t *r, unsigned i, int noise)
{
    memset(r, 0, sizeof *r);

    r->time_ms = i; /* 1 kHz: one millisecond per record */
    for (int a = 0; a < 3; a++) {
        /* A 100-frame triangle wave of +/-300 tenths of a degree per second,
         * which is a hand-held airframe being nudged rather than a hover. */
        int phase = (int)((i + (unsigned)a * 33u) % 100u);
        int tri = (phase < 50 ? phase : 100 - phase) * 6 - 150;

        r->gyro[a] = (int16_t)(tri + (noise ? rnd_between(-400, 400) : 0));
        r->gyro_filtered[a] = (int16_t)(r->gyro[a] / 2);
    }
    r->accel[0] = (int16_t)(noise ? rnd_between(-50, 50) : 12);
    r->accel[1] = (int16_t)(noise ? rnd_between(-50, 50) : -8);
    r->accel[2] = (int16_t)(1000 + (noise ? rnd_between(-300, 300) : 0));
    r->attitude[0] = (int16_t)((int)(i / 8u) - 30);
    r->attitude[1] = (int16_t)(20 - (int)(i / 10u));
    r->yaw = (int16_t)((int)(i / 4u) % 1800 - 900);
    r->alt_mm = (int32_t)(i * 5u);
    r->stick[0] = (int16_t)((int)(i % 200u) * 10 - 1000);
    r->stick[1] = (int16_t)(1000 - (int)(i % 200u) * 10);
    r->stick[2] = 0;
    r->stick[3] = (int16_t)((int)(i % 200u) * 5);
    for (int a = 0; a < 3; a++) {
        r->torque[a] = (int8_t)(noise ? rnd_between(-100, 100) : 20 - a * 10);
    }
    for (int m = 0; m < 4; m++) {
        r->motor[m] = (uint8_t)(noise ? rnd_between(0, 254)
                                      : 120 + (int)(i % 40u) - m * 5);
    }
    r->state = 3u; /* whatever the loop says; constant here on purpose */
    r->flags = AK_LOG_RC_LIVE | AK_LOG_IMU_VALID;
    r->lat_e7 = 400000000;
    r->lon_e7 = -750000000;
    for (int a = 0; a < 3; a++) {
        r->notch_hz[a] = (uint16_t)(180 + a * 40 + (noise ? rnd_between(0, 2) : 0));
        r->notch_engaged[a] = 1u;
    }
    /* Version 4's columns, filled the way the loop fills them, so the ratios
     * below are measured on a record that carries them rather than on zeros:
     * a microsecond clock that moves 1000 per record (and jitters by a few
     * when noisy), a setpoint that follows the sticks, P that follows the
     * gyro error, an I term that drifts, a D term that is the noisiest of the
     * three, and a pack sagging one millivolt every eight records. */
    r->time_us = 5000000u + i * 1000u + (noise ? (uint32_t)rnd_between(0, 6) : 0u);
    for (int a = 0; a < 3; a++) {
        r->rate_setpoint[a] = (int16_t)(r->stick[a] * 2);
        r->pid_p[a] = (int8_t)((r->rate_setpoint[a] - r->gyro[a]) / 64);
        r->pid_i[a] = (int8_t)((int)(i / 32u) % 20 - 10 + a);
        r->pid_d[a] = (int8_t)(noise ? rnd_between(-60, 60) : (r->gyro[a] / 60));
    }
    r->vbat_mv = (uint16_t)(16400u - i / 8u);
    r->flags |= AK_LOG_VBAT_VALID;
    /* Version 5's, the way a supervised flight fills them: the supervisor
     * supervising and tripping once a third of the way in, and a shadow that
     * follows the torque with an offset of its own, so the ratios are not
     * measured on four columns of constants. */
    r->supervisor = AK_LOG_SUP_PACK(i < 170u ? 1u : 2u, i < 170u ? 0u : 5u);
    for (int a = 0; a < 3; a++) {
        r->shadow_torque[a] = (int8_t)(r->torque[a] / 2 + a -
                                       (noise ? rnd_between(-3, 3) : 0));
    }
    r->flags |= AK_LOG_SHADOW | AK_LOG_SHADOW_VALID;
}

/* Encodes `count` records and returns the bytes written. When `out_records` is
 * not null the decoded records land in it. */
static unsigned round_trip(unsigned count, int noise, uint64_t mask,
                           uint32_t keyframe_every, ak_log_record_t *decoded,
                           unsigned *frames_out, unsigned *largest_out,
                           unsigned *keyframes_out)
{
    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    unsigned total = 0;
    unsigned frames = 0;
    unsigned keyframes = 0;
    unsigned largest = 0;

    g_rng = 12345u;
    ak_logenc_encoder_init(&enc, mask, keyframe_every);
    ak_logenc_decoder_init(&dec, mask);

    for (unsigned i = 0; i < count; i++) {
        ak_log_record_t src;

        make_record(&src, i, noise);
        unsigned n = ak_logenc_encode(&enc, &src, frame, sizeof frame);

        if (n == 0) {
            return 0; /* the caller's expect will say so */
        }
        if (n > largest) {
            largest = n;
        }
        if (frame[0] == (uint8_t)AK_LOGENC_I) {
            keyframes++;
        }
        total += n;

        if (decoded != 0) {
            memset(&decoded[i], 0, sizeof decoded[i]);
            unsigned used = ak_logenc_decode(&dec, frame, n, &decoded[i]);

            if (used != n) {
                return 0;
            }
        } else {
            ak_log_record_t sink;

            memset(&sink, 0, sizeof sink);
            if (ak_logenc_decode(&dec, frame, n, &sink) != n) {
                return 0;
            }
        }
        frames++;
    }

    if (frames_out != 0) {
        *frames_out = frames;
    }
    if (largest_out != 0) {
        *largest_out = largest;
    }
    if (keyframes_out != 0) {
        *keyframes_out = keyframes;
    }
    return total;
}

/* Every field of two records, with the padding out of the argument. */
static int same_record(const ak_log_record_t *a, const ak_log_record_t *b)
{
    return memcmp(a, b, sizeof *a) == 0;
}

static uint64_t mask_of(unsigned first, unsigned count)
{
    uint64_t m = 0;

    for (unsigned i = first; i < first + count; i++) {
        m |= (uint64_t)1 << i;
    }
    return m;
}

/* --- the keyframe is the fixed-width record ------------------------------ */

static void test_le_the_keyframe_is_the_wire_record(void)
{
    ak_logenc_enc_t enc;
    uint8_t mine[AK_LOGENC_MAX_FRAME_BYTES];
    uint8_t wire[AK_LOG_WIRE_BYTES];
    ak_log_record_t record;

    make_record(&record, 7u, 0);
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);

    unsigned n = ak_logenc_encode(&enc, &record, mine, sizeof mine);

    expect("the first frame is a keyframe", n >= 1u && mine[0] == (uint8_t)AK_LOGENC_I);
    expect("a keyframe is the type byte plus the record", n == 1u + AK_LOG_WIRE_BYTES);

    unsigned w = ak_log_encode_record(&record, wire, sizeof wire);

    expect("the fixed encoder wrote a whole record", w == AK_LOG_WIRE_BYTES);
    expect("an all-fields keyframe is byte for byte the wire record",
           n == 1u + w && memcmp(mine + 1, wire, w) == 0);

    /* And the decoder reads that same frame back into the same record, which
     * is what makes the equality useful rather than decorative. */
    ak_logenc_dec_t dec;
    ak_log_record_t back;

    memset(&back, 0, sizeof back);
    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);
    expect("the keyframe decodes", ak_logenc_decode(&dec, mine, n, &back) == n);
    expect("and decodes to the record it was made from", same_record(&record, &back));
}

/* --- the round trip ------------------------------------------------------ */

static void test_le_round_trip_is_bit_exact(void)
{
    static ak_log_record_t decoded[FRAMES];
    unsigned largest = 0;

    unsigned total = round_trip(FRAMES, 0, AK_LOGENC_MASK_ALL, 0u, decoded, 0,
                                &largest, 0);

    expect("a clean flight encodes", total > 0u);
    expect("and no frame exceeded the fixed record plus a type byte",
           largest <= AK_LOGENC_MAX_FRAME_BYTES);

    /* Re-run the generator identically and compare record by record: the
     * decoder's output against the source, not against itself. */
    g_rng = 12345u;
    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    unsigned bad = 0;

    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);
    for (unsigned i = 0; i < FRAMES; i++) {
        ak_log_record_t src;
        ak_log_record_t got;

        make_record(&src, i, 0);
        unsigned n = ak_logenc_encode(&enc, &src, frame, sizeof frame);

        memset(&got, 0, sizeof got);
        ak_logenc_decode(&dec, frame, n, &got);
        if (!same_record(&src, &got)) {
            bad++;
        }
    }
    expect("every record of a clean flight round-trips bit-exactly", bad == 0u);
}

/* --- the size bound, on the input that has no structure ------------------ */

static void test_le_noise_does_not_grow_the_log(void)
{
    unsigned largest = 0;
    unsigned keyframes = 0;

    unsigned total = round_trip(FRAMES, 1, AK_LOGENC_MASK_ALL, 0u, 0, 0, &largest,
                                &keyframes);

    const unsigned fixed = FRAMES * AK_LOG_WIRE_BYTES;

    expect("a noisy flight encodes", total > 0u);
    expect("no frame of a noisy flight exceeded the bound",
           largest <= AK_LOGENC_MAX_FRAME_BYTES);
    /* The guaranteed statement is the per-frame bound above. This one is
     * narrower and is a fact about *this* data rather than about the format: a
     * flight with a noisy gyro still repeats itself in most of its other fields,
     * so the deltas still pay. The record that does not repeat itself at all is
     * the next test, and there the fallback is what holds the size. */
    expect("and a flight with a noisy gyro is still smaller than the fixed format",
           total < fixed);
    expect("for which the deltas were worth taking, so it is one keyframe",
           keyframes == 1u);

    printf("        noisy flight: %u bytes for %u records (fixed format %u,"
           " %.1f%%), %u keyframes, largest frame %u\n",
           total, FRAMES, fixed, 100.0 * (double)total / (double)fixed,
           keyframes, largest);
}

/*
 * A record whose every scalar is a fresh random number, which is the input the
 * format has no answer for. It is not a flight and it is not meant to be one:
 * it is the case that decides whether the fallback exists, because here an I
 * frame and a P frame carry the same number of bits and the P frame also pays
 * seven bytes of map.
 */
static void make_hostile_record(ak_log_record_t *r)
{
    memset(r, 0, sizeof *r);

    r->time_ms = rnd();
    for (int a = 0; a < 3; a++) {
        r->gyro[a] = (int16_t)rnd();
        r->accel[a] = (int16_t)rnd();
        r->gyro_filtered[a] = (int16_t)rnd();
        r->notch_hz[a] = (uint16_t)rnd();
        r->notch_engaged[a] = (uint8_t)rnd();
    }
    r->attitude[0] = (int16_t)rnd();
    r->attitude[1] = (int16_t)rnd();
    r->yaw = (int16_t)rnd();
    r->alt_mm = (int32_t)rnd();
    for (int s = 0; s < 4; s++) {
        r->stick[s] = (int16_t)rnd();
    }
    for (int t = 0; t < 3; t++) {
        r->torque[t] = (int8_t)rnd();
    }
    for (int m = 0; m < 4; m++) {
        r->motor[m] = (uint8_t)rnd();
    }
    r->state = (uint8_t)rnd();
    r->flags = (uint8_t)rnd();
    r->lat_e7 = (int32_t)rnd();
    r->lon_e7 = (int32_t)rnd();
    r->time_us = rnd();
    for (int a = 0; a < 3; a++) {
        r->rate_setpoint[a] = (int16_t)rnd();
        r->pid_p[a] = (int8_t)rnd();
        r->pid_i[a] = (int8_t)rnd();
        r->pid_d[a] = (int8_t)rnd();
    }
    r->vbat_mv = (uint16_t)rnd();
    r->supervisor = (uint8_t)rnd();
    for (int a = 0; a < 3; a++) {
        r->shadow_torque[a] = (int8_t)rnd();
    }
}

static void test_le_a_log_that_never_repeats_falls_back(void)
{
    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    const unsigned count = 256u;
    const unsigned fixed = count * AK_LOG_WIRE_BYTES;
    unsigned total = 0;
    unsigned keyframes = 0;
    unsigned largest = 0;
    unsigned bad = 0;

    g_rng = 777u;
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);
    for (unsigned i = 0; i < count; i++) {
        ak_log_record_t src;
        ak_log_record_t got;

        make_hostile_record(&src);
        unsigned n = ak_logenc_encode(&enc, &src, frame, sizeof frame);

        if (n == 0u || n > AK_LOGENC_MAX_FRAME_BYTES) {
            bad++;
            continue;
        }
        if (frame[0] == (uint8_t)AK_LOGENC_I) {
            keyframes++;
        }
        total += n;
        if (n > largest) {
            largest = n;
        }

        memset(&got, 0, sizeof got);
        if (ak_logenc_decode(&dec, frame, n, &got) != n || !same_record(&src, &got)) {
            bad++;
        }
    }

    expect("every frame of a log that never repeats encodes and round-trips",
           bad == 0u);
    expect("and none of them exceeds the bound",
           largest <= AK_LOGENC_MAX_FRAME_BYTES);
    /* This is the assertion the noisy test could not make. Frame 0 is a
     * keyframe by construction, so `keyframes > 0` would pass on a codec with
     * no fallback at all. Requiring a keyframe *after* the first is requiring
     * the fallback itself, because a forced interval is 0 here. */
    expect("and the codec gives up on deltas when they stop paying",
           keyframes > 1u);

    printf("        hostile flight: %u bytes for %u records (fixed format %u,"
           " %.1f%%), %u keyframes, largest frame %u\n",
           total, count, fixed, 100.0 * (double)total / (double)fixed, keyframes,
           largest);
}

/* --- the compression the milestone exists for ---------------------------- */

static void test_le_a_flight_compresses(void)
{
    unsigned largest = 0;
    unsigned keyframes = 0;

    unsigned total = round_trip(FRAMES, 0, AK_LOGENC_MASK_ALL, 0u, 0, 0, &largest,
                                &keyframes);
    const unsigned fixed = FRAMES * AK_LOG_WIRE_BYTES;

    printf("        clean flight: %u bytes for %u records (fixed format %u,"
           " %.1f%%), %u keyframes, largest frame %u\n",
           total, FRAMES, fixed, 100.0 * (double)total / (double)fixed,
           keyframes, largest);

    /* The bar is deliberately loose. This file's job is to catch a codec that
     * has stopped compressing at all, not to pin a ratio that a change of
     * trajectory would move - and the measured ratio is in the evidence file
     * where a number that describes a flight belongs. */
    expect("a clean flight costs well under half the fixed format",
           total * 2u < fixed);
    expect("and it is one keyframe at the start and no more", keyframes == 1u);
}

/* --- the keyframe interval ------------------------------------------------ */

static void test_le_a_forced_keyframe_arrives_on_schedule(void)
{
    ak_logenc_enc_t enc;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    unsigned keyframes = 0;
    unsigned failed = 0;

    g_rng = 999u;
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 8u);
    for (unsigned i = 0; i < 40u; i++) {
        ak_log_record_t r;

        make_record(&r, i, 0);
        unsigned n = ak_logenc_encode(&enc, &r, frame, sizeof frame);

        /* Counted rather than asserted per frame: forty identical "ok" lines
         * hide nothing, but they do bury the one line that would say which
         * frame failed. */
        if (n == 0u) {
            failed++;
        } else if (frame[0] == (uint8_t)AK_LOGENC_I) {
            keyframes++;
        }
    }
    expect("every frame of a forced-interval log encodes", failed == 0u);
    /* Frame 0 is the first, and then one every 8: frames 0, 8, 16, 24, 32. */
    expect("a keyframe interval of 8 gives 5 keyframes in 40 frames",
           keyframes == 5u);
}

/* --- the widths ---------------------------------------------------------- */

static void test_le_the_limits_of_every_width_survive(void)
{
    static const ak_log_record_t sources[3] = {
        /* Deliberately not a flight: every field at a limit, which is where a
         * sign extension and a zigzag both go wrong. */
        {.time_ms = 0xFFFFFFFFu,
         .gyro = {INT16_MIN, INT16_MAX, 0},
         .accel = {INT16_MIN, INT16_MAX, -1},
         .attitude = {INT16_MIN, INT16_MAX},
         .yaw = INT16_MIN,
         .alt_mm = INT32_MIN,
         .stick = {INT16_MIN, INT16_MAX, 0, -1},
         .torque = {INT8_MIN, INT8_MAX, 0},
         .motor = {0u, 254u, 255u, 1u},
         .state = 255u,
         .flags = 255u,
         .lat_e7 = INT32_MIN,
         .lon_e7 = INT32_MAX,
         .gyro_filtered = {INT16_MIN, INT16_MAX, 1},
         .notch_hz = {0u, 65535u, 1u},
         .notch_engaged = {255u, 0u, 1u}},
        {.time_ms = 0u,
         .gyro = {INT16_MAX, INT16_MIN, 0},
         .accel = {0, 0, 0},
         .attitude = {INT16_MAX, INT16_MIN},
         .yaw = INT16_MAX,
         .alt_mm = INT32_MAX,
         .stick = {0, 0, 0, 0},
         .torque = {0, 0, 0},
         .motor = {0u, 0u, 0u, 0u},
         .state = 0u,
         .flags = 0u,
         .lat_e7 = INT32_MAX,
         .lon_e7 = INT32_MIN,
         .gyro_filtered = {0, 0, 0},
         .notch_hz = {65535u, 0u, 65535u},
         .notch_engaged = {0u, 255u, 0u}},
        /* And a pair that forces a delta in each direction across the boundary:
         * INT16_MIN to INT16_MAX is a delta of 65535, which is not a number any
         * 16-bit field can hold and must still be exact. */
        {.time_ms = 1u,
         .gyro = {INT16_MAX, INT16_MIN, 1},
         .accel = {1, -1, 1},
         .attitude = {1, -1},
         .yaw = 1,
         .alt_mm = -1,
         .stick = {1, -1, 1, -1},
         .torque = {1, -1, 1},
         .motor = {1u, 2u, 3u, 4u},
         .state = 1u,
         .flags = 2u,
         .lat_e7 = -1,
         .lon_e7 = 1,
         .gyro_filtered = {1, -1, 1},
         .notch_hz = {1u, 2u, 3u},
         .notch_engaged = {1u, 1u, 1u}},
    };

    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];

    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);
    for (unsigned i = 0; i < 3u; i++) {
        ak_log_record_t got;

        unsigned n = ak_logenc_encode(&enc, &sources[i], frame, sizeof frame);

        memset(&got, 0, sizeof got);
        expect("a limit-valued record decodes",
               n > 0u && ak_logenc_decode(&dec, frame, n, &got) == n);
        expect("and every field at its limit survives the round trip",
               same_record(&sources[i], &got));
    }
}

/* --- a subset of the fields ---------------------------------------------- */

static void test_le_a_log_can_carry_some_of_the_fields(void)
{
    /* time_ms, the three gyro axes and `state`: field indices 0..3 and 22. */
    const uint64_t mask = mask_of(0u, 4u) | ((uint64_t)1 << 22);

    static ak_log_record_t decoded[FRAMES];

    unsigned total = round_trip(64u, 0, mask, 0u, decoded, 0, 0, 0);

    expect("a partial log encodes", total > 0u);
    expect("it names five fields", ak_logenc_mask_count(mask) == 5u);

    g_rng = 12345u;
    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    unsigned carried_ok = 0;
    unsigned absent_zero = 0;

    ak_logenc_encoder_init(&enc, mask, 0u);
    ak_logenc_decoder_init(&dec, mask);
    for (unsigned i = 0; i < 64u; i++) {
        ak_log_record_t src;
        ak_log_record_t got;

        make_record(&src, i, 0);
        unsigned n = ak_logenc_encode(&enc, &src, frame, sizeof frame);

        memset(&got, 0xFF, sizeof got);
        ak_logenc_decode(&dec, frame, n, &got);

        if (got.time_ms == src.time_ms && got.gyro[0] == src.gyro[0] &&
            got.gyro[1] == src.gyro[1] && got.gyro[2] == src.gyro[2] &&
            got.state == src.state) {
            carried_ok++;
        }
        if (got.motor[0] == 0u && got.accel[0] == 0 && got.alt_mm == 0 &&
            got.notch_hz[0] == 0u) {
            absent_zero++;
        }
    }
    expect("every carried field of a partial log round-trips", carried_ok == 64u);
    /* And a field the log does not carry decodes to zero rather than to
     * whatever the caller's struct happened to hold - the memset above fills
     * it with 0xFF, so a decoder that left it alone fails this. */
    expect("a field the log does not carry decodes to zero", absent_zero == 64u);

    printf("        partial log (5 of %u fields): %u bytes for 64 records"
           " (fixed format %u)\n",
           AK_LOGENC_FIELDS, total, 64u * AK_LOG_WIRE_BYTES);
}

/* --- the refusals -------------------------------------------------------- */

static void test_le_every_refusal_is_a_refusal(void)
{
    ak_logenc_dec_t dec;
    ak_logenc_dec_t fresh;
    ak_logenc_enc_t enc;
    ak_log_record_t record;
    ak_log_record_t got;
    ak_log_record_t sentinel;
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    uint8_t bad[AK_LOGENC_MAX_FRAME_BYTES];

    make_record(&record, 0u, 0);
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    unsigned n = ak_logenc_encode(&enc, &record, frame, sizeof frame);

    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);
    memset(&got, 0, sizeof got);
    expect("the keyframe is accepted", ak_logenc_decode(&dec, frame, n, &got) == n);

    /* 1. A delta frame with no keyframe before it. A zeroed previous record is
     *    a plausible flight - level, stationary, at the origin - so decoding
     *    into it produces a log that reads as real data. */
    {
        ak_log_record_t second;

        make_record(&second, 1u, 0);
        unsigned m = ak_logenc_encode(&enc, &second, frame, sizeof frame);

        ak_logenc_decoder_init(&fresh, AK_LOGENC_MASK_ALL);
        memset(&sentinel, 0x5A, sizeof sentinel);
        got = sentinel;
        expect("a P-frame with no keyframe before it is refused",
               m > 0u && frame[0] == (uint8_t)AK_LOGENC_P &&
                   ak_logenc_decode(&fresh, frame, m, &got) == 0u);
        expect("and the caller's record is left as it was",
               memcmp(&got, &sentinel, sizeof got) == 0);
    }

    /* 2. A type byte that is not a type. There is no bit pattern in the
     *    reserved space of this byte, and a reader that treated one as a
     *    delta would be reading a stream it had already lost. */
    bad[0] = 0x42u;
    bad[1] = 0u;
    expect("an unknown frame type is refused",
           ak_logenc_decode(&dec, bad, 2u, &got) == 0u);
    bad[0] = 0xFFu;
    expect("and so is 0xFF",
           ak_logenc_decode(&dec, bad, 2u, &got) == 0u);

    /* 3. A map that runs past the buffer, and a varint that does not end. */
    {
        uint8_t short_frame[AK_LOGENC_MAP_BYTES + 2u];

        memset(short_frame, 0, sizeof short_frame);
        short_frame[0] = (uint8_t)AK_LOGENC_P;
        expect("a delta frame with no room for its map is refused",
               ak_logenc_decode(&dec, short_frame, 3u, &got) == 0u);

        /* A full map, one changed field, and a varint whose continuation bit
         * is set on the last byte there is. */
        uint8_t unterminated[1u + AK_LOGENC_MAP_BYTES + 1u];

        memset(unterminated, 0, sizeof unterminated);
        unterminated[0] = (uint8_t)AK_LOGENC_P;
        unterminated[1] = 0x01u; /* time_ms changed */
        unterminated[1u + AK_LOGENC_MAP_BYTES] = 0x80u;
        expect("a varint that does not end is refused",
               ak_logenc_decode(&dec, unterminated, sizeof unterminated, &got) == 0u);
    }

    /* 4. A map bit for a field the log does not carry. */
    {
        const uint64_t mask = mask_of(0u, 4u);
        ak_logenc_dec_t partial;
        ak_logenc_enc_t partial_enc;
        ak_log_record_t r;

        make_record(&r, 0u, 0);
        ak_logenc_encoder_init(&partial_enc, mask, 0u);
        unsigned k = ak_logenc_encode(&partial_enc, &r, frame, sizeof frame);

        ak_logenc_decoder_init(&partial, mask);
        memset(&got, 0, sizeof got);
        expect("a partial keyframe is accepted",
               ak_logenc_decode(&partial, frame, k, &got) == k);

        /* Now a delta frame claiming field 22 - `state` - which this log does
         * not carry. */
        uint8_t frame2[1u + AK_LOGENC_MAP_BYTES];

        memset(frame2, 0, sizeof frame2);
        frame2[0] = (uint8_t)AK_LOGENC_P;
        frame2[1u + (22u / 8u)] = (uint8_t)(1u << (22u % 8u));
        expect("a map bit for a field the log does not carry is refused",
               ak_logenc_decode(&partial, frame2, sizeof frame2, &got) == 0u);
    }

    /* 5. A map bit for a field that does not exist. The map is seven bytes for
     *    forty-nine fields, so seven of its bits name nothing; the decode walk
     *    stops at the last real field, which would leave those seven read by
     *    nobody. This is the case a walk that ends where the table does cannot
     *    see on its own. */
    {
        uint8_t frame3[1u + AK_LOGENC_MAP_BYTES];

        memset(frame3, 0, sizeof frame3);
        frame3[0] = (uint8_t)AK_LOGENC_P;
        frame3[1u + (AK_LOGENC_FIELDS / 8u)] =
            (uint8_t)(1u << (AK_LOGENC_FIELDS % 8u));
        expect("a map bit naming no field at all is refused",
               ak_logenc_decode(&dec, frame3, sizeof frame3, &got) == 0u);
    }

    /* 6. A truncated keyframe. */
    make_record(&record, 3u, 0);
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    n = ak_logenc_encode(&enc, &record, frame, sizeof frame);
    ak_logenc_decoder_init(&fresh, AK_LOGENC_MASK_ALL);
    expect("a keyframe cut short is refused",
           ak_logenc_decode(&fresh, frame, n - 1u, &got) == 0u);
    expect("and an empty buffer is refused",
           ak_logenc_decode(&fresh, frame, 0u, &got) == 0u);
}

/* --- the header ---------------------------------------------------------- */

static void test_le_the_header_says_what_the_log_is(void)
{
    uint8_t hdr[AK_LOGENC_HEADER_BYTES];
    uint8_t small[AK_LOGENC_HEADER_BYTES - 1u];
    uint8_t copy[AK_LOGENC_HEADER_BYTES];
    ak_logenc_header_t h;

    unsigned n = ak_logenc_write_header(AK_LOGENC_MASK_ALL, 1000u, 1u, 0xDEADBEEFu,
                                        hdr, sizeof hdr);

    expect("a header is written", n == AK_LOGENC_HEADER_BYTES);
    expect("and read back", ak_logenc_read_header(hdr, n, &h) == 1);
    expect("with the rate it was given", h.rate_hz == 1000u);
    expect("the decimation", h.decimation == 1u);
    expect("the caller's parameter hash", h.config_hash == 0xDEADBEEFu);
    expect("the field set", h.field_mask == AK_LOGENC_MASK_ALL);
    expect("its own field count", h.field_count == (uint8_t)AK_LOGENC_FIELDS);

    expect("a header with no room is not written",
           ak_logenc_write_header(AK_LOGENC_MASK_ALL, 1000u, 1u, 0u, small,
                                  sizeof small) == 0u);
    expect("and a mask naming a field this build does not have is refused",
           /* Bit 60: past the 49 fields log version 4 has. */
           ak_logenc_write_header(AK_LOGENC_MASK_ALL | ((uint64_t)1 << 60), 1000u,
                                  1u, 0u, hdr, sizeof hdr) == 0u);

    /* Re-write for the corruptions below. */
    ak_logenc_write_header(AK_LOGENC_MASK_ALL, 1000u, 1u, 0, hdr, sizeof hdr);

    memcpy(copy, hdr, sizeof copy);
    copy[0] ^= 0xFFu;
    expect("a wrong magic is refused", ak_logenc_read_header(copy, sizeof copy, &h) == 0);

    memcpy(copy, hdr, sizeof copy);
    copy[4] = (uint8_t)(AK_LOGENC_VERSION + 1u);
    expect("a version this build does not know is refused",
           ak_logenc_read_header(copy, sizeof copy, &h) == 0);

    /* The one that matters: a log written by a build with a field this one has
     * never heard of. Skipping the unknown field would put every byte after it
     * at an offset this build guessed, which is a log of the wrong numbers. */
    memcpy(copy, hdr, sizeof copy);
    copy[5] = (uint8_t)(AK_LOGENC_FIELDS + 1u);
    expect("a log with more fields than this build has is refused",
           ak_logenc_read_header(copy, sizeof copy, &h) == 0);

    memcpy(copy, hdr, sizeof copy);
    copy[5] = 3u; /* declares three fields... */
    expect("and a mask naming a field past the declared count is refused",
           ak_logenc_read_header(copy, sizeof copy, &h) == 0);

    /* ...but a log with fewer fields than this build has is readable, which is
     * the compatibility the append-only rule is for. */
    n = ak_logenc_write_header(mask_of(0u, 4u), 500u, 2u, 7u, hdr, sizeof hdr);
    expect("a log from an older, smaller build is readable",
           ak_logenc_read_header(hdr, n, &h) == 1);
    expect("and reports the field set it actually carries",
           h.field_mask == mask_of(0u, 4u));
    expect("with its own count", h.field_count == (uint8_t)AK_LOGENC_FIELDS);
}

/* --- the trim of the size claim ------------------------------------------ */

static void test_le_no_frame_ever_beats_the_bound(void)
{
    /* The bound in the header is a claim about every input, so it is checked
     * against a sweep of inputs rather than against one flight: keyframe
     * intervals from "never" to "every frame", and both noise levels. */
    static const uint32_t intervals[] = {0u, 1u, 2u, 7u, 100u};
    unsigned worst = 0;

    for (unsigned k = 0; k < sizeof intervals / sizeof intervals[0]; k++) {
        for (int noise = 0; noise < 2; noise++) {
            unsigned largest = 0;

            unsigned total = round_trip(128u, noise, AK_LOGENC_MASK_ALL,
                                        intervals[k], 0, 0, &largest, 0);

            expect("the sweep encodes", total > 0u);
            if (largest > worst) {
                worst = largest;
            }
        }
    }
    expect("no frame of any sweep exceeded the bound",
           worst <= AK_LOGENC_MAX_FRAME_BYTES);
    expect("and the bound is the keyframe's, which the sweep reaches",
           worst == AK_LOGENC_MAX_FRAME_BYTES);
}

static void test_le_hardening(void)
{
    uint8_t hdr[AK_LOGENC_HEADER_BYTES];
    uint8_t frame[AK_LOGENC_MAX_FRAME_BYTES];
    ak_logenc_header_t h;
    ak_logenc_enc_t enc;
    ak_logenc_dec_t dec;
    ak_log_record_t src;
    ak_log_record_t got;
    ak_log_record_t sentinel;

    make_record(&src, 1u, 0);
    ak_logenc_encoder_init(0, AK_LOGENC_MASK_ALL, 0u);
    ak_logenc_decoder_init(0, AK_LOGENC_MASK_ALL);
    ak_logenc_encoder_init(&enc, AK_LOGENC_MASK_ALL, 0u);
    ak_logenc_decoder_init(&dec, AK_LOGENC_MASK_ALL);

    expect("logenc refuses NULL pointers across header and frame APIs",
           ak_logenc_write_header(AK_LOGENC_MASK_ALL, 1000u, 1u, 0u, 0,
                                  sizeof hdr) == 0u &&
               ak_logenc_read_header(0, sizeof hdr, &h) == 0 &&
               ak_logenc_read_header(hdr, sizeof hdr, 0) == 0 &&
               ak_logenc_encode(0, &src, frame, sizeof frame) == 0u &&
               ak_logenc_encode(&enc, 0, frame, sizeof frame) == 0u &&
               ak_logenc_encode(&enc, &src, 0, sizeof frame) == 0u &&
               ak_logenc_decode(0, frame, sizeof frame, &got) == 0u &&
               ak_logenc_decode(&dec, 0, sizeof frame, &got) == 0u &&
               ak_logenc_decode(&dec, frame, sizeof frame, 0) == 0u);

    /* Prime the decoder with a valid keyframe, then feed a P-frame carrying a
     * 10-byte varint whose 64th bit overflows (byte 0x02 at shift 63). */
    unsigned n = ak_logenc_encode(&enc, &src, frame, sizeof frame);
    memset(&got, 0, sizeof got);
    expect("keyframe primes decoder before varint overflow check",
           n > 0u && ak_logenc_decode(&dec, frame, n, &got) == n);

    uint8_t bad_varint[1u + AK_LOGENC_MAP_BYTES + 10u];
    memset(bad_varint, 0, sizeof bad_varint);
    bad_varint[0] = (uint8_t)AK_LOGENC_P;
    bad_varint[1] = 0x01u; /* time_ms changed */
    for (unsigned i = 0u; i < 9u; i++) {
        bad_varint[1u + AK_LOGENC_MAP_BYTES + i] = 0x80u;
    }
    bad_varint[1u + AK_LOGENC_MAP_BYTES + 9u] = 0x02u;
    memset(&sentinel, 0x3C, sizeof sentinel);
    got = sentinel;
    expect("varint overflowing 64 bits is refused without touching output",
           ak_logenc_decode(&dec, bad_varint, sizeof bad_varint, &got) == 0u &&
               memcmp(&got, &sentinel, sizeof got) == 0);
}

void test_logenc(void)
{
    test_le_the_keyframe_is_the_wire_record();
    test_le_round_trip_is_bit_exact();
    test_le_a_flight_compresses();
    test_le_noise_does_not_grow_the_log();
    test_le_a_log_that_never_repeats_falls_back();
    test_le_a_forced_keyframe_arrives_on_schedule();
    test_le_the_limits_of_every_width_survive();
    test_le_a_log_can_carry_some_of_the_fields();
    test_le_every_refusal_is_a_refusal();
    test_le_the_header_says_what_the_log_is();
    test_le_no_frame_ever_beats_the_bound();
    test_le_hardening();
}
