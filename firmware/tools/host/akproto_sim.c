/*
 * akproto_sim - the firmware's half of the config protocol, on stdin/stdout.
 *
 *   build-host/aerialkit-sim [stream] [disarmed] < frames.bin > replies.bin
 *
 * With no argument its one link is the console's shape and its one aircraft is
 * armed - see `can_stream` and `sim_armed` in `main` for why those are the
 * defaults and what each word changes. The two are independent, so `stream
 * disarmed` is a thing a check can ask for.
 *
 * It links the real parameter table and the real flight-config defaults, so a
 * client driving this simulator is looking at the same names, the same ranges
 * and the same text as it would over a serial line to a board. That is the
 * point: the client can be tested here, end to end, instead of being tested
 * separately at each end and hoped to fit in the middle.
 *
 * The status reply is filled with fixed plausible numbers, because there is no
 * flight here to report.
 */

#include <stdio.h>
#include <string.h>

#include "ak_flight.h"
#include "ak_flashlog.h"
#include "ak_log.h"
#include "ak_mixer.h"
#include "ak_proto.h"

static ak_flight_t  flight;
static ak_param_t   items[AK_PARAMS_MAX];
static ak_params_t  params;
static uint32_t     saves;
static ak_log_t     blackbox;

/* Version 3's tail: the filtered gyro, the dynamic notch's centres
 * and which axes engaged it. Filled rather than left zero for the reason the
 * fields above `yaw` are filled - a client's own decoder is checked against
 * these bytes - and because a tail of zeros passes against a reader that
 * skipped the last fifteen bytes, which is the one mistake the app's `log_get_0`
 * fixture exists to catch. Every slot is non-zero and none is a copy of the
 * field beside it, so a decoder that shifted the tail by fifteen is caught too.
 *
 * Both synthetic logs fill it: which one a client reads depends on the source it
 * selected, and a log that answered zeros would be a weaker fixture than the
 * other for no reason a reader could see. */
static void fill_filtering(ak_log_record_t *record, uint32_t i)
{
    record->gyro_filtered[0] = (int16_t)(90 + i);
    record->gyro_filtered[1] = (int16_t)(-70 - (int16_t)i);
    record->gyro_filtered[2] = (int16_t)(11 + i);
    record->notch_hz[0] = (uint16_t)(211u + i);
    record->notch_hz[1] = (uint16_t)(233u + i);
    record->notch_hz[2] = (uint16_t)(257u + i);
    record->notch_engaged[0] = 1u;
    record->notch_engaged[1] = 1u;
    record->notch_engaged[2] = 1u;
    /* Version 4's columns, on the same rule: every one distinct,
     * signed ones negative somewhere, and the clock past 2^16 so a decoder that
     * reads it as 16 bits is wrong by a lot rather than by nothing. */
    record->time_us = 4000123u + i * 4000u;
    record->rate_setpoint[0] = (int16_t)(-1234 - (int16_t)i);
    record->rate_setpoint[1] = (int16_t)(567 + i);
    record->rate_setpoint[2] = 8;
    record->pid_p[0] = 12;
    record->pid_p[1] = -34;
    record->pid_p[2] = 56;
    record->pid_i[0] = -7;
    record->pid_i[1] = 9;
    record->pid_i[2] = -11;
    record->pid_d[0] = 3;
    record->pid_d[1] = -127;
    record->pid_d[2] = 127;
    record->vbat_mv = (uint16_t)(15987u + i);
    record->flags |= AK_LOG_VBAT_VALID;
    /* Version 5's, on the same rule: the supervisor packed so
     * its two halves are different numbers (tripped, reason 6), and a shadow
     * with each torque distinct and one at each saturation. */
    record->supervisor = AK_LOG_SUP_PACK(2u, 6u);
    record->shadow_torque[0] = -128;
    record->shadow_torque[1] = 127;
    record->shadow_torque[2] = (int8_t)(-21 - (int8_t)i);
    record->flags |= AK_LOG_SHADOW | AK_LOG_SHADOW_VALID;
}

/* A short synthetic log, so a client has something real to pull. Time counts
 * up and the gyro with it, which makes a row-for-row check easy to read. */
static void fill_log(void)
{
    ak_log_init(&blackbox);
    for (uint32_t i = 0; i < 6; i++) {
        ak_log_record_t record;
        memset(&record, 0, sizeof record);
        record.time_ms = 1000u + i * 4u;
        record.gyro[0] = (int16_t)(100 + i);
        record.accel[2] = 1000;
        record.attitude[0] = (int16_t)(i * 10);
        /* The two fields the record grew last, at values a client can check
         * its own offsets against: a yaw that is negative and a height that is
         * not a plausible other field. */
        record.yaw = (int16_t)(-900 - (int16_t)i);
        record.alt_mm = (int32_t)(23000 + (int32_t)i * 10);
        /* And the position, the field after that: distinctive in both signs,
         * because a client that reads it as unsigned gets a longitude in the
         * Pacific. */
        record.lat_e7 = (int32_t)(521234500 + (int32_t)i);
        record.lon_e7 = (int32_t)(-49876500 + (int32_t)i);
        record.stick[3] = 500;
        record.motor[0] = 40;
        record.motor[1] = 40;
        record.motor[2] = (uint8_t)(60 + i);
        record.motor[3] = 60;
        record.state = 1;
        record.flags = 3;
        fill_filtering(&record, i);
        ak_log_push(&blackbox, &record);
    }
}

/*
 * Two logs on this side of the test, which is what makes the source selector
 * worth having: the fast ring in RAM, filled by fill_log() above, and a log in
 * flash - a region of ordinary memory here, written by the same code the board
 * runs. A source this simulator does not have (the long ring) answers -1,
 * which is how the protocol says "not here" rather than "empty", and the
 * client's checks look at both answers.
 */
#define SIM_FLASH_SECTORS 2u
#define SIM_FLASH_SECTOR_BYTES 512u

static uint8_t sim_flash[SIM_FLASH_SECTORS][SIM_FLASH_SECTOR_BYTES];
static ak_flashlog_region_t sim_flash_regions[SIM_FLASH_SECTORS];
static ak_flashlog_t sim_flash_log;
static int sim_flash_state = AK_FLASHLOG_NO_STORAGE;

/* The region is flat with sectors inside it, so the accesses go through a byte
 * pointer into the whole array: `sim_flash[0][offset]` with `offset` past the
 * first sector is an index out of bounds of that sub-array even though the
 * bytes are there, which is what the sanitizer run named in this file, in
 * tools/fw_sim.c and in tests/test_log.c. */
static uint8_t *const sim_flash_bytes = &sim_flash[0][0];

static uint32_t sim_flash_read(uint32_t address)
{
    uint32_t offset = address - (uint32_t)(uintptr_t)sim_flash_bytes;
    uint32_t word = 0u;

    if ((offset + 4u) > sizeof sim_flash) {
        return 0xFFFFFFFFu; /* outside the part, which reads as erased */
    }
    for (unsigned i = 0u; i < 4u; i++) {
        word |= (uint32_t)sim_flash_bytes[offset + i] << (8u * i);
    }
    return word;
}

static int sim_flash_erase(unsigned index)
{
    if (index >= SIM_FLASH_SECTORS) {
        return -1;
    }
    memset(sim_flash[index], 0xFF, SIM_FLASH_SECTOR_BYTES);
    return 0;
}

static int sim_flash_write(uint32_t address, const void *bytes, unsigned len)
{
    const uint8_t *source = bytes;
    uint32_t offset = address - (uint32_t)(uintptr_t)sim_flash_bytes;

    if ((offset + len) > sizeof sim_flash) {
        return -1;
    }
    for (unsigned i = 0u; i < len; i++) {
        uint8_t *cell = &sim_flash_bytes[offset + i];

        if (*cell != 0xFFu && *cell != source[i]) {
            return -1;
        }
        *cell = (uint8_t)(*cell & source[i]);
    }
    return 0;
}

static const ak_flashlog_store_t sim_flash_store = {
    .regions = sim_flash_regions,
    .count = SIM_FLASH_SECTORS,
    .read = sim_flash_read,
    .read_block = 0, /* memory, and the check here is about the protocol */
    .erase = sim_flash_erase,
    .write = sim_flash_write,
};

/* Three records in the flash log, written the way the firmware writes them:
 * through the real log, into a store that happens to be memory. */
static void fill_flash_log(void)
{
    for (unsigned i = 0u; i < SIM_FLASH_SECTORS; i++) {
        sim_flash_regions[i].base = (uint32_t)(uintptr_t)&sim_flash[i][0];
        sim_flash_regions[i].bytes = SIM_FLASH_SECTOR_BYTES;
        (void)sim_flash_erase(i);
    }
    sim_flash_state = ak_flashlog_resume(&sim_flash_log, &sim_flash_store);
    for (uint32_t i = 0u; i < 3u; i++) {
        ak_log_record_t record;

        memset(&record, 0, sizeof record);
        record.time_ms = 2000u + i * 5u;
        record.gyro[1] = (int16_t)(200 + i);
        record.motor[3] = 60;
        record.state = 2;
        fill_filtering(&record, i);
        (void)ak_flashlog_push(&sim_flash_log, &record);
    }
}

static int32_t sim_log_count(void *ctx, uint8_t source)
{
    (void)ctx;
    if (source == AK_PROTO_LOG_FAST) {
        return blackbox.count;
    }
    if (source == AK_PROTO_LOG_FLASH) {
        return sim_flash_state == AK_FLASHLOG_OK
                   ? (int32_t)ak_flashlog_count(&sim_flash_log)
                   : -1;
    }
    return -1;
}

static unsigned sim_log_record(void *ctx, uint8_t source, uint16_t index,
                               uint8_t *out, unsigned capacity)
{
    (void)ctx;
    ak_log_record_t record;

    if (source == AK_PROTO_LOG_FLASH) {
        if (sim_flash_state != AK_FLASHLOG_OK ||
            ak_flashlog_record_at(&sim_flash_log, index, &record) != 1) {
            return 0;
        }
        return ak_log_encode_record(&record, out, capacity);
    }
    if (source != AK_PROTO_LOG_FAST) {
        return 0;
    }
    if (!ak_log_get(&blackbox, index, &record)) {
        return 0;
    }
    return ak_log_encode_record(&record, out, capacity);
}

/* Whether the fiction this binary reports is armed.
 *
 * One variable, read by two places, and that is the point of it: `sim_status`
 * reports it and `sim_output_test` gates on it, so a check cannot be shown a
 * board that says it is armed and drives an output anyway. It defaults to armed
 * because that is what this simulator has always reported and `akproto_check.py`
 * asserts it; `disarmed` on the command line is how a check gets the other
 * answer, which is the one the output test's gate is about. */
static int sim_armed = 1;

/* This binary's outputs, as a fiction it states rather than one it derives.
 *
 * There is no board here, so there is no timer and no pad to ask. What a check
 * needs is a list that is neither all-zero nor all-symmetric, because the two
 * fields a client renders are the two a descriptor read from the wrong offset
 * would lose: one servo is reversed and both have a neutral that is not the
 * frame's centre. The counts are named once and used by both the list and the
 * range check below, so a descriptor the test will refuse cannot be a
 * descriptor the list offers. */
#define SIM_MOTORS 4u
#define SIM_SERVOS 2u

static unsigned sim_outputs(void *ctx, ak_proto_output_t *out, unsigned capacity)
{
    (void)ctx;
    static const ak_proto_output_t shape[SIM_MOTORS + SIM_SERVOS] = {
        {AK_PROTO_OUTPUT_MOTOR, 0, 0, 0, 0},
        {AK_PROTO_OUTPUT_MOTOR, 1, 0, 0, 0},
        {AK_PROTO_OUTPUT_MOTOR, 2, 0, 0, 0},
        {AK_PROTO_OUTPUT_MOTOR, 3, 0, 0, 0},
        {AK_PROTO_OUTPUT_SERVO, 0, 0, 0, 500},
        {AK_PROTO_OUTPUT_SERVO, 1, 1, -25, 480},
    };
    unsigned total = SIM_MOTORS + SIM_SERVOS;
    for (unsigned i = 0; i < total && i < capacity; i++) {
        out[i] = shape[i];
    }
    return total;
}

/* The wire's output test, held for as long as a client keeps asking.
 *
 * The arming gate and the level clamp are modelled here because both are the
 * opcode rather than a convenience: a check has to be able to arm the fiction
 * and watch the hold be refused, and to ask for more than the cap and read the
 * cap back. The timeout is *not* modelled - there is no clock in this binary,
 * the same absence the stream has - so a hold here lasts until a stop or an
 * arming. That is written down rather than left to be discovered, so a check
 * cannot read its absence as a working timeout. */
static int      sim_test_active;
static uint8_t  sim_test_level_pct;

static int sim_output_test(void *ctx, uint8_t op, uint8_t kind, uint8_t index,
                           uint8_t level_pct, ak_proto_output_test_t *out)
{
    (void)ctx;

    if (op == AK_PROTO_OUTPUT_TEST_STOP) {
        sim_test_active = 0;
        return AK_PROTO_OUTPUT_TEST_STOPPED;
    }

    if (kind != AK_PROTO_OUTPUT_MOTOR && kind != AK_PROTO_OUTPUT_SERVO) {
        return AK_PROTO_OUTPUT_TEST_NO_OUTPUT;
    }
    unsigned limit = kind == AK_PROTO_OUTPUT_MOTOR ? SIM_MOTORS : SIM_SERVOS;
    if (index >= limit) {
        return AK_PROTO_OUTPUT_TEST_NO_OUTPUT;
    }

    if (sim_armed) {
        sim_test_active = 0;
        return AK_PROTO_OUTPUT_TEST_ARMED;
    }

    if (level_pct > AK_PROTO_OUTPUT_TEST_MAX_PCT) {
        level_pct = AK_PROTO_OUTPUT_TEST_MAX_PCT;
    }

    sim_test_active = 1;
    sim_test_level_pct = level_pct;
    out->level_pct = level_pct;
    out->remaining_ms = AK_PROTO_OUTPUT_TEST_MAX_MS;
    return AK_PROTO_OUTPUT_TEST_OK;
}

static void sim_status(void *ctx, ak_proto_status_t *out)
{
    (void)ctx;
    out->flight_state = sim_armed ? 1u : 0u;
    out->link_live = 1;
    out->gps_fix_type = 3;
    out->gps_satellites = 11;
    out->roll_ddeg = 125;
    out->pitch_ddeg = -40;
    out->yaw_ddeg = 900;
    out->lat_e7 = 521234567;
    out->lon_e7 = 49876543;
    out->motor[0] = 40;
    out->motor[1] = 40;
    out->motor[2] = 60;
    out->motor[3] = 60;
}

static int sim_save(void *ctx)
{
    (void)ctx;
    saves++;
    return 0;
}

int main(int argc, char **argv)
{
    ak_flight_init(&flight, &ak_mixer_elevon_wing);
    flight.arm_released = 1; /* switch seen off at power-up (AK_ARM_SWITCH_HELD) */
    unsigned count = ak_flight_param_table(&flight, items, AK_PARAMS_MAX);
    ak_params_init(&params, items, count);
    fill_log();
    fill_flash_log();

    ak_proto_io_t io = {
        .params = &params,
        /* A reading of this build, not a plan: `ak_proto.c` has a `case` for
         * AK_PROTO_CMD_PARAM_INFO and for AK_PROTO_CMD_PARAM_HELP, so this
         * simulator answers them, and a capability word that left the bit clear
         * would under-report — the same class of lie in the other direction as
         * a board claiming a command it does not have.
         *
         * The other bits are deliberately absent, and each for its own reason.
         * APPLIES_ON_WRITE is not set because there is no `on_change` here and
         * nothing to re-apply: this is a table with a flight model beside it,
         * not an aircraft. GATES_ON_ARMED is not set because there is no
         * `writable` callback and no configuration to re-apply — the simulator
         * spends its whole run in whatever state `sim_status` reports, which is
         * a variable here rather than a policy.
         *
         * OUTPUT_INFO and OUTPUT_TEST are set for PARAM_INFO's reason: the
         * callbacks below implement both, so the two bits are a reading of this
         * binary. They are set *together* even though the opcodes are separate,
         * because this file's `sim_output_test` refuses nothing that
         * `sim_outputs` lists - the pair is one fiction about one aircraft.
         *
         * The rest of the AK_PROTO_FEATURE_* bits name commands ak_proto.c has
         * no `case` for, so setting one would be a promise this binary cannot
         * keep.
         *
         * LOG_STREAM is the exception, and it is set for PARAM_INFO's reason:
         * the loop below drives `ak_proto_log_stream_frame`, so this binary
         * answers the command and the bit is a reading of the build. It is a
         * claim about the *build*, which is what the firmware's word is too -
         * whether the link in front of it can carry a stream is `can_stream`'s
         * answer and not this field's. What this binary does not have is a
         * clock - see where the stream is drained. */
        .features = AK_PROTO_FEATURE_PARAM_INFO | AK_PROTO_FEATURE_LOG_STREAM |
                    AK_PROTO_FEATURE_OUTPUT_INFO | AK_PROTO_FEATURE_OUTPUT_TEST,
        .status = sim_status,
        .save = sim_save,
        .log_count = sim_log_count,
        .log_record = sim_log_record,
        .outputs = sim_outputs,
        .output_test = sim_output_test,
        .ctx = 0,
    };
    ak_proto_t proto;
    ak_proto_init(&proto);
    /* Which of the firmware's two links this one is standing in for.
     *
     * The board has both and they answer a subscribe differently - a console is
     * a wire somebody types at, where pushed frames arriving among their
     * keystrokes are a console nobody can use, and the network link is the one
     * that streams. This simulator has one link, so it has to say which. The
     * default is the console's, because that is the shape a pipe a client
     * writes requests into actually is, and because it is the shape the other
     * checks in this suite - `akconfig_check.py`, `akproto_cli_check.py` - are
     * driving when they assert that a subscribe comes back as a zero.
     *
     * `stream` makes it the network's. That is the only link `LOG_STREAM` means
     * anything on, so the check that reassembles a pushed range into the same
     * records `log get` returns starts its own simulator in this mode rather
     * than putting the whole file on a link the rest of it does not describe.
     *
     * `disarmed` makes the fiction the other one. It is a word of its own
     * rather than a second mode of `stream` because the two are independent -
     * the link a client is on has nothing to do with whether the aircraft it is
     * talking to is armed - and the check that drives the output test's gate
     * needs the combination `stream disarmed`, which a single mode word could
     * not express. */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "stream") == 0) {
            proto.can_stream = 1u;
        } else if (strcmp(argv[i], "disarmed") == 0) {
            sim_armed = 0;
        }
    }

    uint32_t now_ms = 0;
    int c;
    while ((c = getchar()) != EOF) {
        now_ms++;
        uint8_t response[AK_PROTO_FRAME_MAX];
        unsigned written = ak_proto_feed(&proto, &io, (uint8_t)c, now_ms, response,
                                         sizeof response);
        if (written > 0) {
            fwrite(response, 1, written, stdout);
            fflush(stdout);
        }

        /* The stream, drained in one go after whatever the last byte produced.
         *
         * This simulator's clock is its byte count, which is not a rate and
         * cannot be made into one: a client that asked for 50 Hz would wait a
         * second and a half of wall time for the three records in its ring if
         * this ran at the rate the protocol names. So it delivers the whole
         * accepted range at once, and what a check therefore tests here is that
         * the records and their indices are right - not the spacing. The
         * spacing is `test_log_stream`'s business, against the parser's own
         * state, where it can be checked without a clock.
         *
         * It is drained *after* the reply, so a client sees the answer to its
         * request and then the frames: the same order the board produces, and
         * the order a client that read frames before its reply would fail on. */
        while (proto.log_stream_hz > 0u) {
            uint8_t frame[AK_PROTO_FRAME_MAX];
            unsigned length = ak_proto_log_stream_frame(&proto, &io, frame,
                                                        sizeof frame);
            if (length == 0u) {
                break;
            }
            fwrite(frame, 1, length, stdout);
            fflush(stdout);
        }
    }

    /* The counters go to stderr so they do not confuse a client reading the
     * protocol from stdout. */
    fprintf(stderr, "sim: %u bytes, %u frames, %u responses, %u bad crc, "
                    "%u bad length, %u unknown, %u saves\n",
            proto.bytes, proto.frames, proto.responses, proto.bad_crc,
            proto.bad_length, proto.unknown_commands, saves);
    return 0;
}
