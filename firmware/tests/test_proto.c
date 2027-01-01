/*
 * The config protocol: framing, and every command's reply.
 *
 * The interesting cases are the ugly ones - a corrupted byte, a frame that
 * stops half way, a parameter index past the end, a command that does not
 * exist - because those are what a serial line and a hurried script produce.
 * A protocol that answers a good frame and hangs on a bad one is worse than no
 * protocol at all.
 *
 * The frames here are built and parsed by this file from the wire description,
 * so the implementation is not being checked against itself.
 */

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_cli.h"
#include "ak_console_link.h"
#include "ak_proto.h"
#include "ak_baro.h"
#include "ak_imu.h"
#include "ak_log.h"
#include "ak_perf.h"   /* AK_PERF_SECTIONS: the wire's copy is checked against it */
#include "ak_types.h"  /* AK_MAX_MOTORS: the wire's copy is checked against it */
#include "ak_rangefinder.h"
#include "ak_version.h"
#include "tests.h"

static unsigned build_request(uint8_t *frame, uint8_t command,
                              const uint8_t *args, unsigned args_length)
{
    unsigned at = 5;
    frame[0] = AK_PROTO_SYNC1;
    frame[1] = AK_PROTO_SYNC2;
    frame[2] = AK_PROTO_VERSION;
    frame[3] = command;
    for (unsigned i = 0; i < args_length; i++) {
        frame[at++] = args[i];
    }
    frame[4] = (uint8_t)(at - 5u);
    uint16_t crc = ak_proto_crc16(&frame[2], at - 2u);
    frame[at++] = (uint8_t)(crc & 0xFFu);
    frame[at++] = (uint8_t)(crc >> 8);
    return at;
}

typedef struct {
    uint8_t  command;
    uint8_t  payload[AK_PROTO_MAX_PAYLOAD];
    unsigned length;
    int      valid;
} parsed_t;

static parsed_t parse_reply(const uint8_t *frame, unsigned length)
{
    parsed_t out;
    memset(&out, 0, sizeof out);

    if (length < 7u || frame[0] != AK_PROTO_SYNC1 || frame[1] != AK_PROTO_SYNC2) {
        return out;
    }
    unsigned payload = frame[4];
    if (payload > sizeof out.payload || length != 5u + payload + 2u) {
        return out;
    }
    uint16_t crc = ak_proto_crc16(&frame[2], 3u + payload);
    if (crc != (uint16_t)(frame[5 + payload] |
                          ((uint16_t)frame[6 + payload] << 8))) {
        return out;
    }
    out.command = frame[3];
    out.length = payload;
    for (unsigned i = 0; i < payload; i++) {
        out.payload[i] = frame[5 + i];
    }
    out.valid = 1;
    return out;
}

static ak_param_t        items[8];
static ak_params_t       params;
static ak_proto_t        proto;
static ak_proto_io_t     io;
static ak_proto_status_t status_out;
static int               saves;
/* How many times the protocol has told the aircraft that a parameter moved.
 * Before B3 there was nowhere to put this callback and the count was always
 * zero - a wire `set` reached the table and stopped. */
static unsigned          changes;
static ak_log_record_t   log_records[4];
static uint16_t          log_records_count;

static void fill_status(void *ctx, ak_proto_status_t *out)
{
    (void)ctx;
    *out = status_out;
}

static int fake_save(void *ctx)
{
    (void)ctx;
    saves++;
    return 0;
}

static void fake_on_change(void)
{
    changes++;
}

static int32_t fake_log_count(void *ctx, uint8_t source)
{
    (void)ctx;
    /* The long log is not here either, and neither is the flash one: -1 for
     * both, which is the answer the tests below are about. */
    return source == AK_PROTO_LOG_FAST ? log_records_count : -1;
}

static unsigned fake_log_record(void *ctx, uint8_t source, uint16_t index,
                                uint8_t *out, unsigned capacity)
{
    (void)ctx;
    if (source != AK_PROTO_LOG_FAST || index >= log_records_count) {
        return 0;
    }
    return ak_log_encode_record(&log_records[index], out, capacity);
}

static void setup(void)
{
    static float roll_kp = 0.25f;
    static float alt_kp = 1.5f;
    static uint32_t rate = 300u;
    unsigned n = 0;

    n = ak_params_add_float(items, n, "roll_kp", "test float", &roll_kp, 3,
                            0.0f, 2.0f, AK_PARAM_GROUP_NONE);
    n = ak_params_add_float(items, n, "alt_kp", "test float", &alt_kp, 2, 0.0f,
                            5.0f, AK_PARAM_GROUP_NONE);
    n = ak_params_add_u32(items, n, "dshot_khz", "test int", &rate, 150u, 600u, AK_PARAM_GROUP_OUTPUTS);
    ak_params_init(&params, items, n);

    memset(&status_out, 0, sizeof status_out);
    status_out.flight_state = 1;
    status_out.link_live = 1;
    status_out.gps_fix_type = 3;
    status_out.gps_satellites = 11;
    status_out.roll_ddeg = -125;
    status_out.pitch_ddeg = 40;
    status_out.yaw_ddeg = 900;
    status_out.lat_e7 = 521234567;
    status_out.lon_e7 = -1224194300;
    status_out.motor[0] = 200;
    /* Three blockers at once, a request, and the two details - the shape a
     * bench sees, and the one where a lost field would be least obvious. */
    status_out.arm_flags = (1u << 9) | (1u << 5) | (1u << 7);
    /* SWITCH_HELD | THROTTLE | NOT_LEVEL */
    status_out.arm_requested = 1;
    status_out.arm_throttle_pct = 50;
    status_out.arm_tilt_deg = 40;

    io.params = &params;
    io.status = fill_status;
    io.on_change = fake_on_change;
    io.save = fake_save;
    /* Cleared here rather than only left to the zero of a static, so a test
     * that installs a guard cannot leak it into the ones that follow - which is
     * how "every other check runs against an ungated board" would quietly stop
     * being true. */
    io.writable = 0;
    io.log_count = fake_log_count;
    io.log_record = fake_log_record;
    io.ctx = 0;

    ak_proto_init(&proto);
    saves = 0;
    changes = 0;

    log_records_count = 4;
    for (unsigned i = 0; i < 4; i++) {
        memset(&log_records[i], 0, sizeof log_records[i]);
        log_records[i].time_ms = 1000u + i;
        log_records[i].gyro[2] = (int16_t)(i * 10);
        log_records[i].state = 1;
    }
}

/* Sends a request byte by byte and parses whatever reply came out of it. */
static int exchange(const uint8_t *request, unsigned request_length,
                    parsed_t *reply, uint32_t now_ms)
{
    uint8_t response[AK_PROTO_FRAME_MAX];
    unsigned written = 0;

    for (unsigned i = 0; i < request_length; i++) {
        unsigned got = ak_proto_feed(&proto, &io, request[i], now_ms, response,
                                     sizeof response);
        if (got > 0) {
            written = got;
        }
    }
    if (written == 0) {
        if (reply != 0) {
            memset(reply, 0, sizeof *reply);
        }
        return 0;
    }
    if (reply != 0) {
        *reply = parse_reply(response, written);
    }
    return (int)written;
}

/*
 * Which log a client is talking about.
 *
 * The three logs on the aircraft are the same interface from a tool's side -
 * ask for one, then read records by index - and this is the asking: a source
 * that exists is selected and reported with its count, a source that does not
 * exist is refused, and LOG_INFO and LOG_GET follow whatever was selected.
 */
static void test_log_sources(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();

    uint8_t fast[] = { AK_PROTO_LOG_FAST };
    expect("a source that exists is selected and counted",
           exchange(request,
                    build_request(request, AK_PROTO_CMD_LOG_SOURCE, fast, 1),
                    &reply, 1000) > 0 &&
               reply.valid && reply.payload[0] == 0 &&
               reply.payload[1] == AK_PROTO_LOG_FAST &&
               reply.payload[2] == 4 && reply.payload[3] == 0);

    /* The flash log is not on this fake device, and the answer says so rather
     * than reporting an empty log: a tool that cannot tell the two apart
     * reports "the crash left nothing" when the truth is "you are asking the
     * wrong device". */
    uint8_t flash[] = { AK_PROTO_LOG_FLASH };
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_SOURCE, flash, 1),
             &reply, 1000);
    expect("a source that does not exist is refused",
           reply.valid && reply.payload[0] != 0);
    expect("and the one that did is still selected",
           reply.payload[1] == AK_PROTO_LOG_FAST);

    /* With no payload at all the command still answers, which is how a client
     * asks "what is selected now". */
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_SOURCE, 0, 0),
             &reply, 1000);
    expect("asking with no source reports the current one",
           reply.valid && reply.payload[0] == 0 &&
               reply.payload[1] == AK_PROTO_LOG_FAST);

    /* And LOG_INFO reads the selection: the same count, from the same log. */
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_INFO, 0, 0),
             &reply, 1000);
    expect("the record count is the selected log's",
           reply.valid && reply.payload[0] == 4 && reply.payload[1] == 0);
}

/*
 * Streaming a range, rather than asking for it one record at a time.
 *
 * `log get` costs a round trip per record, which is fine for a ring of 384 and
 * is 6 552 round trips for the flash log - and the flash log is the one a
 * person reads after a crash. Two records do not fit in a 96-byte frame and
 * `log get` carries no sequence number, so batching the existing opcode is not
 * available; the answer is to push, which is what this command is.
 *
 * Four properties are what make a pushed stream readable rather than merely
 * fast, and each of them is checked below:
 *
 *   - every frame names its own index and source, so a client is never
 *     inferring which record it is holding from how many arrived;
 *   - a record the board will not produce is named as a hole rather than
 *     skipped, so a gap in the log is a fact and not a miscount;
 *   - the range ends with a frame that says so, so "finished" and "the link
 *     died" are different things;
 *   - the reply is what will actually be sent, not an echo of what was asked.
 */
static void test_log_stream(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    uint8_t frame[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    proto.can_stream = 1u;

    /* source, start (u16le), count (u16le), rate. */
    uint8_t ask[] = { AK_PROTO_LOG_FAST, 1, 0, 2, 0, 10 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, ask, sizeof ask),
             &reply, 1000);
    expect("a range and a rate are accepted",
           reply.valid && reply.payload[0] == 0);
    expect("and the source it will stream comes back",
           reply.payload[1] == AK_PROTO_LOG_FAST);
    expect("with the first index",
           reply.payload[2] == 1 && reply.payload[3] == 0);
    expect("the count", reply.payload[4] == 2 && reply.payload[5] == 0);
    expect("and the rate", reply.payload[6] == 10);
    expect("and the parser holds exactly that stream",
           proto.log_stream_hz == 10 && proto.log_stream_index == 1 &&
               proto.log_stream_end == 3);
    expect("and starting a stream did not move the ring LOG_GET reads",
           proto.log_source == AK_PROTO_LOG_FAST);

    /* The frames themselves, against the same records read one at a time. The
     * stream is worth nothing if it says something different from `log get`, so
     * this compares them byte for byte rather than checking that a frame
     * arrived. */
    uint8_t one_at_a_time[AK_LOG_WIRE_BYTES];
    for (unsigned i = 0; i < 2; i++) {
        unsigned length = ak_proto_log_stream_frame(&proto, &io, frame,
                                                    sizeof frame);
        parsed_t pushed = parse_reply(frame, length);
        expect("a pushed frame is framed like every other message",
               length > 0 && pushed.valid);
        expect("it carries the log command and no response bit",
               pushed.command == AK_PROTO_CMD_LOG_STREAM);
        expect("it names its own status, source and index",
               pushed.payload[0] == AK_PROTO_LOG_STREAM_RECORD &&
                   pushed.payload[1] == AK_PROTO_LOG_FAST &&
                   pushed.payload[2] == (uint8_t)(1u + i) &&
                   pushed.payload[3] == 0);
        expect("and the record is the whole record",
               pushed.length == 4u + AK_LOG_WIRE_BYTES);

        uint8_t get[] = { (uint8_t)(1u + i), 0 };
        exchange(request, build_request(request, AK_PROTO_CMD_LOG_GET, get, 2),
                 &reply, 1000);
        memcpy(one_at_a_time, &reply.payload[1], AK_LOG_WIRE_BYTES);
        expect("and it is the same record log get returns, byte for byte",
               reply.valid && reply.payload[0] == 0 &&
                   memcmp(&pushed.payload[4], one_at_a_time,
                          AK_LOG_WIRE_BYTES) == 0);
    }

    /* The end of the range is a frame, not a silence. A stream that stopped
     * without saying so looks exactly like a link that died, and a client
     * cannot tell a finished read from a broken one - which is the whole
     * question a blackbox viewer is asking. */
    unsigned length = ak_proto_log_stream_frame(&proto, &io, frame,
                                                sizeof frame);
    parsed_t done = parse_reply(frame, length);
    expect("the range ends with a frame saying it is over",
           length > 0 && done.valid &&
               done.payload[0] == AK_PROTO_LOG_STREAM_DONE);
    expect("and that frame names the index it stopped at",
           done.payload[2] == 3 && done.payload[3] == 0);
    expect("and the stream is off", proto.log_stream_hz == 0);
    expect("so the next call has nothing to send",
           ak_proto_log_stream_frame(&proto, &io, frame, sizeof frame) == 0);

    /* A record the board will not produce gets a hole, not a skip. The ring
     * recycling under a reader is the ordinary way this happens, and a client
     * that counted frames instead of reading indices would report the records
     * after the gap against the wrong timestamps - which is worse than
     * reporting a gap. */
    uint8_t whole[] = { AK_PROTO_LOG_FAST, 0, 0, 4, 0, 10 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, whole,
                           sizeof whole),
             &reply, 1000);
    expect("the whole ring is accepted while it is all there",
           reply.valid && reply.payload[4] == 4 && reply.payload[5] == 0);
    log_records_count = 2; /* the ring recycled: 2 and 3 are gone */
    for (unsigned i = 0; i < 4; i++) {
        length = ak_proto_log_stream_frame(&proto, &io, frame, sizeof frame);
        parsed_t pushed = parse_reply(frame, length);
        uint8_t want = i < 2u ? AK_PROTO_LOG_STREAM_RECORD
                              : AK_PROTO_LOG_STREAM_HOLE;
        expect("a record that is gone is named as a hole, in its own frame",
               pushed.valid && pushed.payload[0] == want &&
                   pushed.payload[2] == (uint8_t)i);
        expect("and a hole carries no record",
               want == AK_PROTO_LOG_STREAM_RECORD
                   ? pushed.length == 4u + AK_LOG_WIRE_BYTES
                   : pushed.length == 4u);
    }
    log_records_count = 4;

    /* What will actually be sent, not what was asked for. */
    uint8_t too_much[] = { AK_PROTO_LOG_FAST, 1, 0, 99, 0, 200 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, too_much,
                           sizeof too_much),
             &reply, 1000);
    expect("a count past the end of the ring is brought down to what is there",
           reply.valid && reply.payload[0] == 0 && reply.payload[4] == 3 &&
               reply.payload[5] == 0);
    expect("and a rate it will not send is brought down to one it will",
           reply.payload[6] == AK_PROTO_LOG_STREAM_MAX_HZ &&
               proto.log_stream_hz == AK_PROTO_LOG_STREAM_MAX_HZ);

    /* A range that names no records is answered, not refused: "there is
     * nothing there" is a fact about the ring, and a client that gets a
     * refusal will go looking for a firmware problem instead. */
    uint8_t past_the_end[] = { AK_PROTO_LOG_FAST, 10, 0, 4, 0, 10 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, past_the_end,
                           sizeof past_the_end),
             &reply, 1000);
    expect("a range starting past the end is answered with nothing to send",
           reply.valid && reply.payload[0] == 0 && reply.payload[4] == 0 &&
               reply.payload[5] == 0 && reply.payload[6] == 0);
    expect("and no stream is left running", proto.log_stream_hz == 0);

    /* Zero is a stop, said the same way. */
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, ask, sizeof ask),
             &reply, 1000);
    expect("a stream can be started", proto.log_stream_hz == 10);
    uint8_t stop[] = { AK_PROTO_LOG_FAST, 1, 0, 2, 0, 0 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, stop, sizeof stop),
             &reply, 1000);
    expect("and a rate of zero stops it, saying nothing will be sent",
           reply.valid && reply.payload[0] == 0 && reply.payload[6] == 0 &&
               proto.log_stream_hz == 0);

    /* A log this device does not have is refused, the way LOG_SOURCE refuses
     * it: "you are asking the wrong device" and "the crash left nothing" are
     * different sentences and a tool that conflates them sends somebody
     * looking in the wrong place. */
    uint8_t flash[] = { AK_PROTO_LOG_FLASH, 0, 0, 4, 0, 10 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, flash,
                           sizeof flash),
             &reply, 1000);
    expect("a log that is not on this device is refused",
           reply.valid && reply.payload[0] != 0);
    expect("and the refusal names the log that was asked for",
           reply.payload[1] == AK_PROTO_LOG_FLASH);

    /* A short frame is refused rather than defaulted. Every default available
     * here is harmful: no range would become "the whole log", and no rate would
     * become one this firmware picked. It is PARAM_DEFAULT's rule - a bare
     * request is not a request for everything. */
    uint8_t short_ask[] = { AK_PROTO_LOG_FAST, 0, 0 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, short_ask,
                           sizeof short_ask),
             &reply, 1000);
    expect("a request that names no rate is refused, not defaulted",
           reply.valid && reply.payload[0] != 0);

    /* And the link that cannot push says so, exactly as TELEMETRY's does. The
     * console is a wire somebody types at; a stream there would arrive among
     * their keystrokes. */
    uint8_t small[] = { AK_PROTO_LOG_FAST, 0, 0, 1, 0, 10 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, small,
                           sizeof small),
             &reply, 1000);
    expect("a link that can stream accepts it", proto.log_stream_hz == 10);
    proto.can_stream = 0u;
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, small,
                           sizeof small),
             &reply, 1000);
    expect("a link that cannot stream answers with no rate at all",
           reply.valid && reply.payload[0] == 0 && reply.payload[6] == 0 &&
               proto.log_stream_hz == 0);
    proto.can_stream = 1u;

    /* A buffer too small for a whole record gets nothing rather than a record
     * with its tail cut off. The `append_*` helpers write what fits and report
     * where they stopped, so a truncated record would still carry a valid CRC
     * over its short self and decode as a complete record whose last bytes are
     * the next field's. */
    exchange(request,
             build_request(request, AK_PROTO_CMD_LOG_STREAM, ask, sizeof ask),
             &reply, 1000);
    expect("a stream is running", proto.log_stream_hz == 10);
    uint16_t before = proto.log_stream_index;
    expect("a buffer too small for a record produces nothing",
           ak_proto_log_stream_frame(&proto, &io, frame, 4u +
                                     AK_LOG_WIRE_BYTES + 5u - 1u) == 0);
    expect("and the record is not skipped for it",
           proto.log_stream_index == before);
}

static void test_hello(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    unsigned length = build_request(request, AK_PROTO_CMD_HELLO, 0, 0);
    expect("a hello gets a reply",
           exchange(request, length, &reply, 1000) > 0 && reply.valid);
    expect("the reply carries the command it answers",
           reply.command == (AK_PROTO_CMD_HELLO | AK_PROTO_RESPONSE_BIT));
    expect("with the protocol version", reply.payload[0] == AK_PROTO_VERSION);
    /* The product this binary was built as, not a literal: the same tests now
     * run for three targets, and a hardcoded one is a test that passes on the
     * first and fails on the second - which is how these two were found. */
    expect("the product name",
           strcmp((char *)&reply.payload[1], AK_PRODUCT_STR) == 0);
    expect("and the parameter count",
           reply.payload[1 + strlen((char *)&reply.payload[1]) + 1] == 3);
    expect("every reply is counted", proto.responses == 1);
}

/*
 * The capability word and the configuration hash.
 *
 * The walk below is the point of the test rather than an implementation
 * detail. It reads the four fields a client written against the *old* HELLO
 * reads, and then looks for the two new ones wherever that walk left off - so
 * a change that interleaved them, or that made the product string's length
 * depend on the new fields, fails here rather than on someone's bench.
 */
static void test_hello_capability_word(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    io.features = AK_PROTO_FEATURE_APPLIES_ON_WRITE | AK_PROTO_FEATURE_RC_CHANNELS;
    unsigned length = build_request(request, AK_PROTO_CMD_HELLO, 0, 0);
    exchange(request, length, &reply, 1000);

    unsigned at = 1u + (unsigned)strlen((char *)&reply.payload[1]) + 1u + 2u;
    at += (unsigned)strlen((char *)&reply.payload[at]) + 1u;

    expect("the capability word is appended, not interleaved",
           at + 8u <= reply.length);
    if (at + 8u > reply.length) {
        return;
    }

    uint32_t features = 0;
    uint32_t hash = 0;
    for (unsigned i = 0; i < 4u; i++) {
        features |= (uint32_t)reply.payload[at + i] << (8u * i);
        hash |= (uint32_t)reply.payload[at + 4u + i] << (8u * i);
    }

    expect("it carries the bits this board was told it has",
           features == (AK_PROTO_FEATURE_APPLIES_ON_WRITE |
                        AK_PROTO_FEATURE_RC_CHANNELS));
    /* The other direction, and the one that matters more: a bit the board did
     * not set must not appear. A word that reported capabilities nobody asked
     * it to have is the failure this field exists to make impossible. */
    expect("and no bit this board did not set",
           (features & AK_PROTO_FEATURE_OUTPUT_TEST) == 0u &&
           (features & AK_PROTO_FEATURE_GATES_ON_ARMED) == 0u);
    expect("the hash is of the table the same reply just described",
           hash == ak_params_hash(&params));
    expect("and the whole reply is still inside one frame",
           reply.length <= AK_PROTO_MAX_PAYLOAD);

    /* A board with nothing optional on it says zero, which is a claim, and it
     * is a different payload from a board that says nothing at all. */
    setup();
    io.features = 0u;
    length = build_request(request, AK_PROTO_CMD_HELLO, 0, 0);
    exchange(request, length, &reply, 1000);
    at = 1u + (unsigned)strlen((char *)&reply.payload[1]) + 1u + 2u;
    at += (unsigned)strlen((char *)&reply.payload[at]) + 1u;
    expect("a board with no optional commands still sends the word",
           at + 8u <= reply.length && reply.payload[at] == 0u &&
           reply.payload[at + 1u] == 0u && reply.payload[at + 2u] == 0u &&
           reply.payload[at + 3u] == 0u);
}

static void test_parameters(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    uint8_t get0[] = { 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_GET, get0, 1),
             &reply, 1000);
    expect("getting a parameter returns its name and its value",
           reply.valid && reply.payload[0] == 0 &&
           strcmp((char *)&reply.payload[1], "roll_kp") == 0 &&
           strcmp((char *)&reply.payload[9], "0.250") == 0);

    uint8_t get9[] = { 9 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_GET, get9, 1),
             &reply, 1000);
    expect("an index past the end is refused rather than read",
           reply.valid && reply.payload[0] == 1);

    /* Setting takes text and goes through the same range check the console
     * uses, so a value the console would refuse is refused here too. */
    uint8_t set_ok[] = { 0, '0', '.', '5' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set_ok,
                                    sizeof set_ok), &reply, 1000);
    float value = *(float *)items[0].value;
    expect("setting a parameter reaches the live value",
           reply.valid && reply.payload[0] == 0 && value > 0.49f && value < 0.51f);
    expect("and an accepted value has nothing to add to it",
           reply.valid && reply.payload[1] == '\0');
    /* And it reaches the aircraft, not only the table. The console has always
     * called its change callback after an accepted `set`; the wire had nowhere
     * to put one, so a client could read back a value the hardware was not
     * running. This is the check that says the two links do the same thing
     * when a parameter moves - see oracle/test_config_policy.c for the
     * measurement that showed they did not. */
    expect("and an accepted set tells the aircraft", changes == 1u);

    uint8_t set_bad[] = { 0, '9' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set_bad,
                                    sizeof set_bad), &reply, 1000);
    expect("a value out of range is refused, not clamped",
           reply.valid && reply.payload[0] == 2 && *(float *)items[0].value < 0.51f);
    /* And the refusal carries the board's own words about it, which is what the
     * configurator shows in place of a status code: the table already wrote
     * this message for the console, and the wire carries it now. */
    expect("and the refusal says why, in the table's own words",
           reply.valid && strstr((char *)&reply.payload[1], "out of") != 0);
    expect("and a refused set tells the aircraft nothing, because nothing moved",
           changes == 1u);

    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SAVE, 0, 0),
             &reply, 1000);
    expect("saving asks the board to write",
           reply.valid && reply.payload[0] == 0 && saves == 1);
}

/* The armed write gate, and the reset that is only safe because of it.
 *
 * The gate is the fifth status byte's whole reason for existing, so what these
 * checks are about is not "does the board refuse" but *which* refusals it
 * reports and whether the answer is taken at the moment of the request. A gate
 * latched when a client connected would pass a check that flipped the flag once
 * before the first call and never again, which is the shape of check that would
 * have let the bug through - so the flag is moved *between* two otherwise
 * identical requests below. */
static int writable_now;

static int fake_writable(void *ctx)
{
    (void)ctx;
    return writable_now;
}

static void test_write_gate(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    io.writable = fake_writable;

    /* Read rather than assume: `setup()` re-registers a `static` float whose
     * value a test above has already moved, so "the default is 0.25" is true
     * only on the first run of the suite and the check would pass for the wrong
     * reason on any run after it. What this test is about is that a value does
     * not move, so the value it starts at is captured here. */
    const float before0 = *(float *)items[0].value;
    const float before1 = *(float *)items[1].value;
    const uint32_t before2 = *(uint32_t *)items[2].value;

    /* Armed. Every write route refuses, and refuses *before* looking at what
     * was asked for. */
    writable_now = 0;

    uint8_t set_ok[] = { 0, '0', '.', '5' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set_ok,
                                    sizeof set_ok), &reply, 1000);
    expect("while armed a set is refused as a policy, not as a bad value",
           reply.valid && reply.payload[0] == 5);
    expect("and it says which policy, in words a screen can show",
           reply.valid && strstr((char *)&reply.payload[1], "armed") != 0);
    expect("and the value did not move, because the refusal came first",
           *(float *)items[0].value == before0);
    /* Every entry, not just the named one. The claim is that the guard runs
     * *before* the index is looked up, so a table where one row moved and the
     * rest did not would be the guard running after it - and checking the row
     * the request named is exactly the check that would not notice. */
    expect("nor did any other row, since the refusal came before the index "
           "was read",
           *(float *)items[1].value == before1 &&
               *(uint32_t *)items[2].value == before2);
    expect("and the aircraft was not told anything", changes == 0u);

    /* And the refusal is not the index check wearing a different number: a
     * request naming a parameter that does not exist is refused for the armed
     * reason too, because that answer does not depend on the index. */
    uint8_t set_bad_index[] = { 200, '1' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET,
                                    set_bad_index, sizeof set_bad_index),
             &reply, 1000);
    expect("and a set naming no parameter is refused as armed, not as absent - "
           "naming a real one would not have worked either",
           reply.valid && reply.payload[0] == 5);

    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SAVE, 0, 0),
             &reply, 1000);
    expect("while armed a save is refused with the same status",
           reply.valid && reply.payload[0] == 5 && saves == 0);

    uint8_t default_all[] = { 2 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_all, sizeof default_all),
             &reply, 1000);
    expect("while armed a reset is refused, which is the one that matters most",
           reply.valid && reply.payload[0] == 5);

    /* Disarmed - and the answer changes with no reconnect, which is the
     * property a connect-time latch would not have. */
    writable_now = 1;

    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set_ok,
                                    sizeof set_ok), &reply, 1000);
    expect("the same request a moment later is accepted, so the gate is asked "
           "per request rather than remembered from the connection",
           reply.valid && reply.payload[0] == 0 && changes == 1u);

    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SAVE, 0, 0),
             &reply, 1000);
    expect("and saving is allowed again", reply.valid && saves == 1);
}

static void test_param_default(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    io.writable = fake_writable;
    writable_now = 1;

    /* What the table will restore, read from the table rather than typed: the
     * registered defaults are whatever this run registered, and `setup()` is
     * called once per test. */
    const float def0 = *(float *)items[0].value;
    const float def1 = *(float *)items[1].value;
    const uint32_t def2 = *(uint32_t *)items[2].value;

    /* A request that names nothing is refused rather than read as "everything".
     * This is the check the mode byte exists for: a frame truncated in transit
     * and a deliberate bare request are the same bytes, and one of the two
     * meanings would be a factory reset. */
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT, 0, 0),
             &reply, 1000);
    expect("a reset that names nothing is refused, not read as 'everything'",
           reply.valid && reply.payload[0] == 2);
    expect("and it says what a request has to name",
           reply.valid && strstr((char *)&reply.payload[1], "reset") != 0);

    /* Mode 0 is not a synonym for 2 either - it is the same request as a bare
     * one, and gets the same answer. */
    uint8_t default_zero[] = { 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_zero, sizeof default_zero),
             &reply, 1000);
    expect("and mode 0 is that same request, not a third meaning",
           reply.valid && reply.payload[0] == 2);

    /* Move two parameters off their defaults, then put one back. */
    uint8_t set0[] = { 0, '1', '.', '5' };
    uint8_t set1[] = { 1, '3', '.', '0' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set0,
                                    sizeof set0), &reply, 1000);
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set1,
                                    sizeof set1), &reply, 1000);
    expect("two parameters are moved off their defaults to start with",
           *(float *)items[0].value != def0 && *(float *)items[1].value != def1);

    uint8_t default_one[] = { 1, 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_one, sizeof default_one),
             &reply, 1000);
    expect("resetting one row restores the value it was registered with",
           reply.valid && reply.payload[0] == 0 &&
           *(float *)items[0].value == def0);
    expect("and leaves every other row alone",
           *(float *)items[1].value != def1);
    expect("and the single-row reset tells the aircraft, as a set does",
           changes == 3u);

    uint8_t default_bad[] = { 1, 200 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_bad, sizeof default_bad),
             &reply, 1000);
    expect("naming a row that does not exist is refused as absent",
           reply.valid && reply.payload[0] == 1);

    uint8_t default_all[] = { 2 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_all, sizeof default_all),
             &reply, 1000);
    expect("reset everything restores every row",
           reply.valid && reply.payload[0] == 0 &&
           *(float *)items[0].value == def0 &&
           *(float *)items[1].value == def1 &&
           *(uint32_t *)items[2].value == def2);
    expect("and it tells the aircraft once", changes == 4u);

    /* A row of every type, because the three-way switch inside is exactly the
     * kind of thing that gets a copy and then drifts. */
    uint8_t set2[] = { 2, '4', '0', '0' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set2,
                                    sizeof set2), &reply, 1000);
    expect("an integer parameter can be moved too",
           *(uint32_t *)items[2].value == 400u);
    uint8_t default_int[] = { 1, 2 };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_DEFAULT,
                                    default_int, sizeof default_int),
             &reply, 1000);
    expect("and resetting it restores an integer, not a float read as one",
           reply.valid && *(uint32_t *)items[2].value == def2);
}

/* A board with no `writable` at all is not gated - a device with no aircraft to
 * arm is not a device that is permanently disarmed. Every check above
 * `test_write_gate` runs with it null, so this is the assertion that says the
 * rest of the suite is exercising that path on purpose rather than by
 * accident. */
static void test_no_gate_without_a_board(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    expect("a board that does not answer the question is not refused",
           io.writable == 0);
    uint8_t set_ok[] = { 0, '0', '.', '5' };
    exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, set_ok,
                                    sizeof set_ok), &reply, 1000);
    expect("and its writes go through", reply.valid && reply.payload[0] == 0);
}

static void test_status(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    exchange(request, build_request(request, AK_PROTO_CMD_STATUS, 0, 0), &reply,
             1000);
    expect("status answers", reply.valid);
    expect("with the flight state, the link, the fix type and the satellites",
           reply.payload[0] == 1 && reply.payload[1] == 1 &&
           reply.payload[2] == 3 && reply.payload[3] == 11);

    int16_t roll = (int16_t)(reply.payload[4] | ((uint16_t)reply.payload[5] << 8));
    int16_t yaw = (int16_t)(reply.payload[8] | ((uint16_t)reply.payload[9] << 8));
    expect("roll comes back signed, in tenths of a degree", roll == -125);
    expect("and yaw likewise", yaw == 900);

    int32_t lat = (int32_t)((uint32_t)reply.payload[10] |
                            ((uint32_t)reply.payload[11] << 8) |
                            ((uint32_t)reply.payload[12] << 16) |
                            ((uint32_t)reply.payload[13] << 24));
    int32_t lon = (int32_t)((uint32_t)reply.payload[14] |
                            ((uint32_t)reply.payload[15] << 8) |
                            ((uint32_t)reply.payload[16] << 16) |
                            ((uint32_t)reply.payload[17] << 24));
    expect("position survives the round trip, sign included",
           lat == 521234567 && lon == -1224194300);
    expect("and the motor outputs are in there", reply.payload[18] == 200);


    /* The arming gate's answer is the last thing in the body, so that a board
     * without AK_PROTO_FEATURE_ARM_FLAGS ends before it rather than through it.
     * Everything here is read where it was written - a field that moved one
     * byte would be wrong in a way a reader of the console could not see. */
    uint32_t flags = (uint32_t)reply.payload[22] |
                     ((uint32_t)reply.payload[23] << 8) |
                     ((uint32_t)reply.payload[24] << 16) |
                     ((uint32_t)reply.payload[25] << 24);
    expect("the arming flags come back as the board's own bits",
           flags == ((1u << 9) | (1u << 5) | (1u << 7)));
    expect("with the request and the two details beside them",
           reply.payload[26] == 1 && reply.payload[27] == 50 &&
           (int16_t)(reply.payload[28] |
                     ((uint16_t)reply.payload[29] << 8)) == 40);
    expect("and nothing beyond them", reply.length == 30u);
}

static void test_bad_frames(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    /* One corrupted byte, anywhere in the body, must be caught. Corrupting the
     * *length* is a different case and deliberately not this test: a length
     * that disagrees with the bytes makes the parser wait for bytes that never
     * come, which the gap timeout handles, not the checksum. */
    setup();
    unsigned length = build_request(request, AK_PROTO_CMD_STATUS, 0, 0);
    request[3] ^= 0x01; /* the command byte */
    expect("a corrupted frame gets no reply",
           exchange(request, length, &reply, 1000) == 0);
    expect("and is counted as a bad checksum",
           proto.bad_crc == 1 && proto.responses == 0);

    /* Noise, a frame that stops half way, then a real one: the parser has to
     * find the sync pair again rather than staying lost. */
    setup();
    for (int i = 0; i < 20; i++) {
        ak_proto_feed(&proto, &io, (uint8_t)(0x10 + i), 1000, 0, 0);
    }
    length = build_request(request, AK_PROTO_CMD_STATUS, 0, 0);
    for (unsigned i = 0; i < 6; i++) {
        ak_proto_feed(&proto, &io, request[i], 1000, 0, 0);
    }
    expect("a truncated frame is abandoned after a gap, and the next one decodes",
           exchange(request, length, &reply, 1200) > 0 && reply.valid);

    /* A length larger than the payload buffer is refused by length. */
    setup();
    uint8_t long_frame[] = { AK_PROTO_SYNC1, AK_PROTO_SYNC2, AK_PROTO_VERSION,
                             AK_PROTO_CMD_STATUS, 200, 0x00 };
    for (unsigned i = 0; i < sizeof long_frame; i++) {
        ak_proto_feed(&proto, &io, long_frame[i], 1000, 0, 0);
    }
    expect("an over-long frame is refused by length", proto.bad_length == 1);

    /* A stray 0xAA straight before a frame is not the frame's loss: the
     * second AA is the start of the sync pair. It used to send the parser
     * back to looking for the first byte, and `AA AA 55 ...` got no reply. */
    setup();
    ak_proto_feed(&proto, &io, AK_PROTO_SYNC1, 1000, 0, 0);
    length = build_request(request, AK_PROTO_CMD_STATUS, 0, 0);
    expect("a stray sync byte before a frame does not cost the frame",
           exchange(request, length, &reply, 1000) > 0 && reply.valid);

    /* A value longer than the protocol's text buffer is refused, not cut to
     * fit: cut, this one is a valid number and was stored as if it were the
     * value that was sent. */
    setup();
    {
        uint8_t args[1 + 72];
        args[0] = 0; /* roll_kp */
        args[1] = '0';
        args[2] = '.';
        args[3] = '1';
        for (unsigned i = 4; i < sizeof args; i++) {
            args[i] = '0';
        }
        exchange(request, build_request(request, AK_PROTO_CMD_PARAM_SET, args,
                                        sizeof args), &reply, 1000);
        expect("a value longer than the text buffer is refused, not truncated",
               reply.valid && reply.payload[0] == AK_PROTO_WRITE_REJECTED);
    }

    /* An unknown command is answered rather than ignored: a client that gets
     * silence cannot tell a missing feature from a broken wire. */
    setup();
    exchange(request, build_request(request, 0x55, 0, 0), &reply, 1000);
    expect("an unknown command is answered with a refusal",
           reply.valid && reply.payload[0] == 0x7F && proto.unknown_commands == 1);
}

static void test_log(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_INFO, 0, 0), &reply,
             1000);
    expect("the log reports how many records it holds",
           reply.valid && (reply.payload[0] | (reply.payload[1] << 8)) == 4);

    uint8_t index0[] = { 0, 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_GET, index0, 2),
             &reply, 1000);
    expect("a record comes back with a status byte and a whole record",
           reply.valid && reply.payload[0] == 0 &&
           reply.length == 1u + AK_LOG_WIRE_BYTES);

    /* The record's own bytes, parsed the way a client would: little-endian, in
     * the layout written down in ak_log.h. */
    const uint8_t *wire = &reply.payload[1];
    uint32_t time = (uint32_t)wire[0] | ((uint32_t)wire[1] << 8) |
                    ((uint32_t)wire[2] << 16) | ((uint32_t)wire[3] << 24);
    int16_t gyro_z = (int16_t)(wire[8] | ((uint16_t)wire[9] << 8));
    expect("the first record is the oldest, with its own timestamp",
           time == 1000u && gyro_z == 0);
    expect("and its state is where the layout puts it",
           wire[41] == 1);

    uint8_t index1[] = { 1, 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_GET, index1, 2),
             &reply, 1000);
    time = (uint32_t)reply.payload[1] | ((uint32_t)reply.payload[2] << 8);
    gyro_z = (int16_t)(reply.payload[9] | ((uint16_t)reply.payload[10] << 8));
    expect("the next record follows it", time == 1001u && gyro_z == 10);

    uint8_t index9[] = { 9, 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_LOG_GET, index9, 2),
             &reply, 1000);
    expect("an index past the end is refused rather than wrapped",
           reply.valid && reply.payload[0] == 1);
}

/*
 * Telemetry: the same body the STATUS reply carries, pushed rather than
 * answered, with an uptime in front of it.
 *
 * Two things here are the whole design. The pushed frame's command has no
 * response bit, which is what lets a client tell a stream from its own replies
 * on one connection - so a client can parse both ends of a conversation with
 * one piece of code. And the body is *built by the same function* as the
 * STATUS reply: a stream and a poll that could disagree about where the
 * aircraft is would be worse than no stream.
 */
static void test_telemetry(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    uint8_t frame[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    setup();

    /* This parser stands in for the network link, because that is the one that
     * pushes: the console's answers 0 to a subscribe, and the check for that is
     * just below the rates. */
    proto.can_stream = 1u;

    uint8_t status_frame[AK_PROTO_FRAME_MAX];
    exchange(request, build_request(request, AK_PROTO_CMD_STATUS, 0, 0), &reply,
             1000);
    memcpy(status_frame, reply.payload, reply.length);
    unsigned status_length = reply.length;

    /* Nothing is streamed until somebody asks. */
    expect("a fresh parser streams nothing", proto.telemetry_hz == 0);

    uint8_t wanted[] = { 20 };
    exchange(request, build_request(request, AK_PROTO_CMD_TELEMETRY, wanted, 1),
             &reply, 1000);
    expect("asking for a rate is answered with the rate that will be sent",
           reply.valid && reply.payload[0] == 20 && proto.telemetry_hz == 20);

    /* More than the firmware will send is clamped rather than refused: a client
     * that asks for 200 Hz gets told 50, not silence. */
    uint8_t too_fast[] = { 200 };
    exchange(request,
             build_request(request, AK_PROTO_CMD_TELEMETRY, too_fast, 1),
             &reply, 1000);
    expect("and a rate it will not send is brought down to one it will",
           reply.valid && reply.payload[0] == AK_PROTO_TELEMETRY_MAX_HZ &&
           proto.telemetry_hz == AK_PROTO_TELEMETRY_MAX_HZ);

    uint8_t stop[] = { 0 };
    exchange(request, build_request(request, AK_PROTO_CMD_TELEMETRY, stop, 1),
             &reply, 1000);
    expect("and zero stops it", reply.valid && reply.payload[0] == 0 &&
           proto.telemetry_hz == 0);

    /* And the link that cannot push says so, rather than agreeing to a rate no
     * frame will ever arrive at: the console is a wire somebody types at, so
     * its parser has can_stream clear and a subscribe gets 0 back. A client
     * that waited for frames on that answer would wait for ever, which is what
     * this check exists to make impossible. */
    proto.can_stream = 0u;
    exchange(request, build_request(request, AK_PROTO_CMD_TELEMETRY, wanted, 1),
             &reply, 1000);
    expect("a link that cannot stream answers with no rate at all",
           reply.valid && reply.payload[0] == 0 && proto.telemetry_hz == 0);
    proto.can_stream = 1u;

    /* The frame itself. */
    unsigned length = ak_proto_telemetry_frame(&io, 12345u, frame,
                                               sizeof frame);
    expect("a telemetry frame is built", length > 0);
    {
        uint8_t small[16];
        expect("and a buffer too small for it gets no frame, not one with no crc",
               ak_proto_telemetry_frame(&io, 12345u, small, sizeof small) == 0u);
    }

    parsed_t pushed = parse_reply(frame, length);
    expect("and it frames the way every other message does", pushed.valid);
    expect("with the command, and no response bit on it",
           pushed.command == AK_PROTO_CMD_TELEMETRY);
    expect("the uptime comes first",
           (pushed.payload[0] | (pushed.payload[1] << 8) |
            (pushed.payload[2] << 16) | ((uint32_t)pushed.payload[3] << 24)) ==
               12345u);
    expect("and the rest is the status body, byte for byte",
           pushed.length == 4u + status_length &&
           memcmp(&pushed.payload[4], status_frame, status_length) == 0);
}

/*
 * A parser that has been initialised is a parser whose every byte this code
 * decided.
 *
 * This group exists because that was once false. `ak_proto_init` set its fields
 * one by one from a list, the struct later grew a `can_stream`, and the list did
 * not grow with it - so the field kept whatever the memory held. The flight
 * firmware never noticed, because its parser is `static` and BSS arrives zeroed,
 * but `tools/akproto_sim.c` declares one on the stack. There a subscribe could
 * answer with a rate the simulator has no way to send, and a client waited for
 * frames that were never coming: a test that passed or failed on what the stack
 * happened to contain.
 *
 * A list of field names cannot be checked by reading it. The property can, and
 * this is it, stated without naming a single field: three parsers that arrive at
 * `ak_proto_init` holding three different things must leave holding the same
 * thing. Whatever the defaults are, and whatever the struct grows next, that
 * holds only if the initialiser defines the whole of it - so a field added and
 * forgotten shows up here rather than on somebody's bench.
 */
static void test_parser_initialisation(void)
{
    ak_proto_t zeroed;
    ak_proto_t patterned;
    ak_proto_t saturated;

    /* Three contents no default could produce, so agreeing afterwards cannot be
     * a coincidence of the pattern. */
    memset(&zeroed, 0x00, sizeof zeroed);
    memset(&patterned, 0xA5, sizeof patterned);
    memset(&saturated, 0xFF, sizeof saturated);

    ak_proto_init(&zeroed);
    ak_proto_init(&patterned);
    ak_proto_init(&saturated);

    expect("parsers initialised from different memory agree byte for byte",
           memcmp(&zeroed, &patterned, sizeof zeroed) == 0 &&
           memcmp(&zeroed, &saturated, sizeof zeroed) == 0);

    /* And the two answers a caller depends on before it sends anything: a fresh
     * parser is between frames, and it has not been told it may stream. */
    expect("a fresh parser is waiting for a sync byte",
           patterned.state != 0xFFu && saturated.state != 0xFFu);
    expect("and a fresh parser does not stream", saturated.can_stream == 0u);
    expect("and a fresh parser has asked for no rate",
           patterned.telemetry_hz == 0u);
    expect("and a fresh parser has counted nothing",
           patterned.frames == 0u && patterned.bytes == 0u);
}

/* --- parameter metadata: what a parameter is ----------------------------- */

/*
 * PARAM_INFO pages the table's description of itself, and PARAM_HELP hands over
 * the prose beside one row.
 *
 * Both exist because the wire carried values and nothing else. A client that
 * wanted to show a range had to invent one, and the app in this repository did
 * exactly that: a thirty-two row snapshot of a ninety-two parameter board,
 * joined by name, which is a claim about the board dressed as a reading of it.
 *
 * The entries below are decoded by this file from the wire description in
 * docs/16-protocol.md rather than by the builder that wrote them, so the
 * encoding is checked against something other than itself. The table they run
 * against is the worst case the constants allow: the table full, every name as
 * long as the board's longest, every help longer than one frame, all three
 * types, one secret and one text default long enough that a page has to say it
 * cannot carry it.
 */

#define META_COUNT     AK_PARAMS_MAX  /* the most the table holds */
#define META_HELP_LEN  150u           /* longer than a frame, so it walks */
/* The rows whose default is text: every seventh, which is what meta_is_text()
 * says. Derived from META_COUNT rather than written down, because the last time
 * this was a literal it was 16 and the table grew to 128 - nineteen text rows
 * into a sixteen-row array, a write past the end that only the sanitizer reads.
 * Raising AK_PARAMS_MAX must not be able to do that again. */
#define META_TEXT_ROWS (((META_COUNT) + 6u) / 7u)
#define META_TEXT_MAX  32u
#define META_LONG_DEF  50u            /* the text default that will not fit a
                                       * page at 60 bytes of buffer */

static ak_param_t    meta_items[AK_PARAMS_MAX];
static ak_params_t   meta_params;
static ak_proto_t    meta_proto;
static ak_proto_io_t meta_io;
static float         meta_float[AK_PARAMS_MAX];
static uint32_t      meta_u32[AK_PARAMS_MAX];
static char          meta_text[META_TEXT_ROWS][AK_PARAM_VALUE_MAX];
static char          meta_def[META_TEXT_ROWS][AK_PARAM_VALUE_MAX];
static char          meta_name[AK_PARAMS_MAX][AK_PARAM_NAME_MAX];
static char          meta_help[AK_PARAMS_MAX][META_HELP_LEN + 1u];
/* What each entry should carry, computed here rather than with the firmware's
 * own formatter: a test that spells a bound with the function under test is
 * checking that function against itself. */
static char          meta_low[AK_PARAMS_MAX][16];
static char          meta_high[AK_PARAMS_MAX][16];
static char          meta_def_text[AK_PARAMS_MAX][AK_PARAM_VALUE_MAX];

/* Which rows are text, and which of those is the secret and the long default.
 * Stated as constants because the test below reads them. */
#define META_SECRET_ROW 7u
#define META_LONG_ROW   84u

static int meta_is_text(unsigned row)
{
    return (row % 7u) == 0u;
}

static void meta_setup(void)
{
    unsigned n = 0;
    unsigned slot = 0;

    for (unsigned i = 0; i < META_COUNT; i++) {
        /* Twenty-two characters, which is the longest name the board has today
         * (`wing_descend_pitch_deg`), and different at the end - two rows that
         * differ only past the sixteenth byte are exactly what the name-length
         * bug was made of. */
        snprintf(meta_name[i], sizeof meta_name[i], "wing_descend_pitch_%03u", i);

        for (unsigned j = 0; j < META_HELP_LEN; j++) {
            meta_help[i][j] = (char)('a' + (char)((i + j) % 26u));
        }
        meta_help[i][META_HELP_LEN] = '\0';

        uint8_t group = (uint8_t)((i % (unsigned)(AK_PARAM_GROUP_COUNT - 1u)) + 1u);

        if (meta_is_text(i)) {
            unsigned len = (i == META_LONG_ROW) ? META_LONG_DEF : 3u;
            for (unsigned j = 0; j < len; j++) {
                meta_def[slot][j] = (char)('d' + (char)(j % 20u));
            }
            meta_def[slot][len] = '\0';

            uint8_t flags = (i == META_SECRET_ROW) ? (uint8_t)AK_PARAM_SECRET
                                                   : (uint8_t)0u;
            n = ak_params_add_text(meta_items, n, meta_name[i], meta_help[i],
                                   meta_text[slot], META_TEXT_MAX, flags,
                                   meta_def[slot], group);
            /* A secret's default is served the way its value is: the marker the
             * console prints, never the string. The long row is not the secret
             * one, so it keeps its text. */
            if (flags != 0u) {
                snprintf(meta_def_text[i], sizeof meta_def_text[i], "***");
            } else {
                snprintf(meta_def_text[i], sizeof meta_def_text[i], "%s",
                         meta_def[slot]);
            }
            slot++;
        } else if ((i % 3u) == 0u) {
            meta_u32[i] = (uint32_t)(i * 7u);
            n = ak_params_add_u32(meta_items, n, meta_name[i], meta_help[i],
                                  &meta_u32[i], 0u, 1000u, group);
            snprintf(meta_low[i], sizeof meta_low[i], "%u", 0u);
            snprintf(meta_high[i], sizeof meta_high[i], "%u", 1000u);
            snprintf(meta_def_text[i], sizeof meta_def_text[i], "%u",
                     meta_u32[i]);
        } else {
            meta_float[i] = (float)(i % 10u) * 0.125f;
            n = ak_params_add_float(meta_items, n, meta_name[i], meta_help[i],
                                    &meta_float[i], 3u, 0.0f, 100.0f, group);
            snprintf(meta_low[i], sizeof meta_low[i], "%.3f", 0.0);
            snprintf(meta_high[i], sizeof meta_high[i], "%.3f", 100.0);
            snprintf(meta_def_text[i], sizeof meta_def_text[i], "%.3f",
                     (double)meta_float[i]);
        }
    }

    ak_params_init(&meta_params, meta_items, n);

    memset(&meta_io, 0, sizeof meta_io);
    meta_io.params = &meta_params;
    meta_io.ctx = 0;
    ak_proto_init(&meta_proto);
}

static int meta_exchange(const uint8_t *request, unsigned request_length,
                         parsed_t *reply, unsigned capacity)
{
    uint8_t response[AK_PROTO_FRAME_MAX];
    unsigned written = 0;

    if (capacity > sizeof response) {
        capacity = sizeof response;
    }
    for (unsigned i = 0; i < request_length; i++) {
        unsigned got = ak_proto_feed(&meta_proto, &meta_io, request[i], 1000u,
                                     response, capacity);
        if (got > 0) {
            written = got;
        }
    }
    if (written == 0) {
        if (reply != 0) {
            memset(reply, 0, sizeof *reply);
        }
        return 0;
    }
    if (reply != 0) {
        *reply = parse_reply(response, written);
    }
    return (int)written;
}

typedef struct {
    const char *name;
    uint8_t     type;
    uint8_t     group;
    uint8_t     decimals;
    uint8_t     flags;
    uint8_t     max_len;
    const char *low;
    const char *high;
    const char *def;
} meta_entry_t;

static const char *meta_take_string(const parsed_t *reply, unsigned *at)
{
    const char *start = (const char *)&reply->payload[*at];

    while (*at < reply->length && reply->payload[*at] != 0u) {
        (*at)++;
    }
    if (*at >= reply->length) {
        return 0; /* ran off the end: not a terminated string */
    }
    (*at)++;
    return start;
}

/* One entry, read the way a client reads it - never a struct copy, because the
 * entry is what the wire says it is and not what this build happens to hold. */
static int meta_read_entry(const parsed_t *reply, unsigned *at, meta_entry_t *out)
{
    memset(out, 0, sizeof *out);

    out->name = meta_take_string(reply, at);
    if (out->name == 0 || *at + 4u > reply->length) {
        return 0;
    }
    out->type = reply->payload[(*at)++];
    out->group = reply->payload[(*at)++];
    out->decimals = reply->payload[(*at)++];
    out->flags = reply->payload[(*at)++];

    if (out->type == AK_PARAM_TEXT) {
        if (*at + 1u > reply->length) {
            return 0;
        }
        out->max_len = reply->payload[(*at)++];
    } else {
        out->low = meta_take_string(reply, at);
        out->high = meta_take_string(reply, at);
        if (out->low == 0 || out->high == 0) {
            return 0;
        }
    }
    out->def = meta_take_string(reply, at);
    return out->def != 0;
}

/*
 * The walk a configurator does on connect, and the two invariants that make it
 * safe: no page is longer than a frame may be, and the entries agree index by
 * index with what PARAM_GET answers for the same index.
 *
 * The second is the one that matters most, because a page and a value are two
 * enumeration paths and this table has already shipped a build where two
 * enumerations of it disagreed.
 */
static void test_parameter_metadata(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;
    unsigned index = 0;
    unsigned seen = 0;
    unsigned pages = 0;
    unsigned length = 0;

    meta_setup();

    while (index < META_COUNT && pages < 4u * META_COUNT) {
        uint8_t args[] = { (uint8_t)index };
        length = build_request(request, AK_PROTO_CMD_PARAM_INFO, args,
                               sizeof args);
        meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
        pages++;

        expect("a metadata page is a valid frame", reply.valid);
        expect("and its payload is inside the protocol's maximum",
               reply.valid && reply.length <= AK_PROTO_MAX_PAYLOAD);
        if (!reply.valid || reply.length < 3u) {
            break;
        }
        expect("a page answers from the index it was asked for",
               reply.payload[1] == (uint8_t)index);

        unsigned status = reply.payload[0];
        unsigned carried = reply.payload[2];
        /* Nothing in this table is too big for a frame, so a stop here would be
         * the walk failing, not the table ending. */
        expect("a page of this table is never refused", status == 0u);
        expect("and never comes back empty before the last row", carried > 0u);
        if (status != 0u || carried == 0u) {
            break;
        }

        unsigned at = 3u;
        for (unsigned k = 0; k < carried; k++) {
            meta_entry_t entry;
            unsigned row = index + k;
            int ok = meta_read_entry(&reply, &at, &entry);

            expect("an entry decodes to the end of the page", ok);
            if (!ok) {
                break;
            }
            expect("the entry is the row the walk is on",
                   strcmp(entry.name, meta_name[row]) == 0);
            expect("and it is the row's index that PARAM_GET answers for",
                   entry.group == meta_items[row].group &&
                   entry.flags == meta_items[row].flags);

            if (entry.type == AK_PARAM_TEXT) {
                expect("a text entry says how long its text may be",
                       entry.type == meta_items[row].type &&
                       entry.max_len == META_TEXT_MAX);
                expect("and carries the default `defaults` would restore",
                       strcmp(entry.def, meta_def_text[row]) == 0);
                expect("with no numeric bounds, which it does not have",
                       entry.low == 0 && entry.high == 0);
            } else {
                expect("a numeric entry spells its bounds the way its value is "
                       "spelled",
                       strcmp(entry.low, meta_low[row]) == 0 &&
                       strcmp(entry.high, meta_high[row]) == 0);
                expect("and its default, the same way",
                       strcmp(entry.def, meta_def_text[row]) == 0);
                expect("and says which of the two numeric types it is",
                       entry.type == meta_items[row].type);
            }
            seen++;
        }
        expect("the page is exactly as long as its entries",
               at == reply.length || carried == 0u);
        index += carried;
    }

    expect("the walk reaches every parameter in the table", seen == META_COUNT);
    expect("and it took more than one page, which is why it is paged",
           pages > 2u);

    /* A secret's default is the marker, not the string. A default is a value,
     * and the one value this table never prints is the Wi-Fi password - a
     * screen that could read it here could read it without asking for the
     * parameter at all. */
    expect("a secret's default is not served",
           strcmp(meta_def_text[META_SECRET_ROW], "***") == 0 &&
           strstr(meta_def[META_SECRET_ROW / 7u], "***") == 0);

    /* The two enumeration paths, row by row. PARAM_GET answers a value and
     * PARAM_INFO answers a description, and both name the same index - which is
     * what a client joins on, and what a stale build-time table got wrong. */
    unsigned mismatches = 0;
    for (unsigned row = 0; row < META_COUNT; row++) {
        uint8_t args[] = { (uint8_t)row };
        length = build_request(request, AK_PROTO_CMD_PARAM_GET, args,
                               sizeof args);
        meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
        if (!reply.valid || reply.payload[0] != 0u ||
            strcmp((char *)&reply.payload[1], meta_name[row]) != 0) {
            mismatches++;
        }
    }
    expect("PARAM_INFO and PARAM_GET name the same parameter at every index",
           mismatches == 0u);

    /* A request that names no index is refused rather than answered from zero:
     * the answer would look exactly like a complete table. */
    length = build_request(request, AK_PROTO_CMD_PARAM_INFO, 0, 0);
    meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
    expect("a page asked for from nowhere is refused",
           reply.valid && reply.payload[0] == 1u);
}

/*
 * A page that cannot hold even one entry says so, and one that can says which.
 *
 * This is the case the design has to answer rather than hang on. A client that
 * read `carried == 0` as "the table ends here" would stop early and never learn
 * the row exists; one that re-asked from the same index would ask forever. A
 * caller with a smaller array than a frame is not hypothetical - it is what
 * `ak_proto_feed`'s capacity argument is for - and a long text default is the
 * row that shows it, because a text entry is the longest one there is.
 */
static void test_metadata_page_that_cannot_fit(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;

    meta_setup();

    uint8_t long_args[] = { (uint8_t)META_LONG_ROW };
    unsigned length = build_request(request, AK_PROTO_CMD_PARAM_INFO, long_args,
                                    sizeof long_args);
    meta_exchange(request, length, &reply, 60u);
    expect("a page too small for the row it is on refuses rather than truncates",
           reply.valid && reply.payload[0] == 2u && reply.payload[1] == META_LONG_ROW &&
           reply.payload[2] == 0u);
    expect("and the refusal is distinguishable from the end of the table",
           reply.payload[1] < META_COUNT);

    /* The next row is a numeric one, and it does fit the same small page - so
     * the refusal above is about the entry and not about the capacity. */
    uint8_t next_args[] = { (uint8_t)(META_LONG_ROW + 1u) };
    length = build_request(request, AK_PROTO_CMD_PARAM_INFO, next_args,
                           sizeof next_args);
    meta_exchange(request, length, &reply, 60u);
    expect("and the row after it is carried by the same small page",
           reply.valid && reply.payload[0] == 0u && reply.payload[2] == 1u);
    expect("with its name intact", reply.valid &&
           strcmp((char *)&reply.payload[3], meta_name[META_LONG_ROW + 1u]) == 0);
}

/*
 * The walk again, at every frame size a caller might hand the builder.
 *
 * `capacity` is a caller's argument - `ak_proto_feed`'s, and behind it the array
 * the console link, the network link and the simulator each declare. A page that
 * is right at 104 bytes and wrong at 60 is a page that is wrong, because the
 * size is not the builder's to assume, and a page whose entries are right at one
 * size and cut at another is the same failure wearing a different number.
 *
 * This is where the boundary is hit on purpose. The whole table is walked once
 * per capacity, and at every size the same two things have to hold: each entry
 * arrives terminated, and the page is exactly as long as the entries it carried.
 * The failure this exists to keep out wrote a string's characters and not its
 * terminator when the string ended exactly at the end of the room - a page whose
 * length and CRC were both correct, its last entry reading a bound out of the
 * next entry's bytes. It was unreachable while every reply stopped well short of
 * capacity; the board's own `arm_accel_lpf_hz` reached it the first time a
 * builder filled a frame, and the synthetic table reaches it here the moment the
 * entry happens to land on the boundary for one of these ninety-five sizes.
 */
static void test_metadata_across_every_frame_size(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;
    unsigned previous = 0;

    meta_setup();

    for (unsigned capacity = 10u; capacity <= AK_PROTO_FRAME_MAX; capacity++) {
        unsigned index = 0;
        unsigned pages = 0;
        const char *fault = 0;

        while (index < META_COUNT && pages <= META_COUNT && fault == 0) {
            uint8_t args[] = { (uint8_t)index };
            unsigned length = build_request(request, AK_PROTO_CMD_PARAM_INFO,
                                            args, sizeof args);
            int written = meta_exchange(request, length, &reply, capacity);
            pages++;

            if (!reply.valid) {
                fault = "the reply is not a valid frame";
                break;
            }
            /* The invariant the capacity argument *is*: a builder handed an
             * array never writes past the end of it. */
            if ((unsigned)written > capacity) {
                fault = "the reply is longer than the array given";
                break;
            }
            if (reply.length > AK_PROTO_MAX_PAYLOAD) {
                fault = "the payload is over the protocol's maximum";
                break;
            }
            if (reply.payload[1] != (uint8_t)index) {
                fault = "the page answers from the wrong index";
                break;
            }

            unsigned status = reply.payload[0];
            unsigned carried = reply.payload[2];
            if (status != 0u) {
                /* The one refusal a page has, and it has to carry nothing: the
                 * walk stops here rather than being told a shorter truth. */
                if (status != 2u || carried != 0u) {
                    fault = "a page was refused without saying so";
                }
                break;
            }
            if (carried == 0u) {
                break;
            }

            unsigned at = 3u;
            for (unsigned k = 0; k < carried; k++) {
                meta_entry_t entry;
                if (!meta_read_entry(&reply, &at, &entry)) {
                    fault = "an entry is not terminated";
                    break;
                }
                if (strcmp(entry.name, meta_name[index + k]) != 0) {
                    fault = "an entry is not the row the walk is on";
                    break;
                }
            }
            if (fault != 0) {
                break;
            }
            if (at != reply.length) {
                fault = "the page is not exactly its entries";
                break;
            }
            index += carried;
        }

        if (fault == 0 && index < previous) {
            fault = "a larger array served fewer rows than a smaller one";
        }
        previous = index;

        char name[128];
        snprintf(name, sizeof name, "capacity %u serves whole entries "
                 "(%u rows, %s)", capacity, index,
                 fault ? fault : "no fault");
        expect(name, fault == 0);
    }

    /* And the top of the range is the whole table: the sweep's floor is a
     * property of the frame size, not of the table. */
    char whole[96];
    snprintf(whole, sizeof whole, "the full table arrives at the protocol's "
             "own frame size (%u of %u rows)", previous, (unsigned)META_COUNT);
    expect(whole, previous == META_COUNT);
}

/*
 * The prose, walked by offset.
 *
 * Offset and not a page number, which is what makes "the text was longer than a
 * frame" not a case at all: a client is done when offset + len == total, and
 * there is no path through this command that loses the tail of a help string
 * quietly. The help strings here are longer than a frame on purpose.
 */
static void test_parameter_help(void)
{
    uint8_t request[AK_PROTO_FRAME_MAX];
    parsed_t reply;
    char got[META_HELP_LEN + 1u];
    unsigned row = 3u;
    unsigned offset = 0;
    unsigned rounds = 0;
    unsigned total;

    meta_setup();
    total = (unsigned)strlen(meta_help[row]);
    memset(got, 0, sizeof got);

    while (rounds < 32u) {
        uint8_t args[] = { (uint8_t)row, (uint8_t)(offset & 0xFFu),
                           (uint8_t)(offset >> 8) };
        unsigned length = build_request(request, AK_PROTO_CMD_PARAM_HELP, args,
                                        sizeof args);
        meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
        rounds++;

        expect("a help page is a valid frame", reply.valid);
        expect("and its payload is inside the protocol's maximum",
               reply.valid && reply.length <= AK_PROTO_MAX_PAYLOAD);
        if (!reply.valid || reply.length < 7u) {
            break;
        }

        unsigned back = (unsigned)(reply.payload[2] |
                                   ((unsigned)reply.payload[3] << 8));
        unsigned said = (unsigned)(reply.payload[4] |
                                   ((unsigned)reply.payload[5] << 8));
        unsigned len = reply.payload[6];

        expect("the help is for the row that was asked for",
               reply.payload[1] == (uint8_t)row);
        expect("the offset answered is the offset asked for", back == offset);
        expect("and the total is the whole text, not this page of it",
               said == total);
        expect("the page is exactly as long as it says it is",
               reply.length == 7u + len);
        expect("no page is empty while there is text left",
               len > 0u || offset == total);
        if (7u + len > reply.length) {
            break;
        }
        if (offset + len <= META_HELP_LEN) {
            memcpy(&got[offset], &reply.payload[7], len);
        }
        offset += len;
        if (offset >= total) {
            break;
        }
    }

    expect("walking the help by offset returns the whole text, unaltered",
           offset == total && strcmp(got, meta_help[row]) == 0);
    expect("and it took more than one frame, which is why it is a walk",
           rounds > 1u);

    /* Past the end is an empty tail rather than an error: a client that asks
     * once too often gets the same answer as one that stops, and neither has to
     * know which it is. */
    uint8_t past[] = { (uint8_t)row, (uint8_t)((total + 5u) & 0xFFu),
                       (uint8_t)((total + 5u) >> 8) };
    unsigned length = build_request(request, AK_PROTO_CMD_PARAM_HELP, past,
                                    sizeof past);
    meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
    expect("an offset past the end is an empty tail, not an error",
           reply.valid && reply.payload[0] == 0u && reply.payload[6] == 0u);

    uint8_t short_args[] = { 0u, 0u };
    length = build_request(request, AK_PROTO_CMD_PARAM_HELP, short_args,
                           sizeof short_args);
    meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
    expect("a help request that names no offset is refused",
           reply.valid && reply.payload[0] == 1u);

    uint8_t past_end[] = { (uint8_t)META_COUNT, 0u, 0u };
    length = build_request(request, AK_PROTO_CMD_PARAM_HELP, past_end,
                           sizeof past_end);
    meta_exchange(request, length, &reply, AK_PROTO_FRAME_MAX);
    expect("and a row past the end is refused rather than read",
           reply.valid && reply.payload[0] == 1u);
}

/* --- the console link: two readers on one wire --------------------------- */

/*
 * The config protocol and the human console share the port the console is on,
 * told apart only by a frame's first byte. Neither reader can recognise the
 * other's bytes, so the arbitration between them is the one place in the
 * firmware where a byte can be handed to the wrong reader - and it was, in two
 * directions at once, for as long as the rule was written out by hand inside
 * main.c's receive loop.
 *
 * Both directions are driven here through the same entry point that loop calls,
 * so this is a test of the firmware's actual dispatch and not of a copy of it.
 */

static char     console_text[2048];
static size_t   console_used;
static ak_cli_t console_cli;
static ak_flight_t console_flight;

static int console_out(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int written = vsnprintf(console_text + console_used,
                            sizeof console_text - console_used, fmt, ap);
    va_end(ap);
    if (written > 0 && console_used + (size_t)written < sizeof console_text) {
        console_used += (size_t)written;
    }
    return written;
}

static void console_setup(void)
{
    ak_cli_io_t cli_io;

    memset(&cli_io, 0, sizeof cli_io);
    cli_io.out = console_out;
    memset(&console_flight, 0, sizeof console_flight);
    ak_cli_init(&console_cli, &cli_io, &params, &console_flight);
    console_text[0] = '\0';
    console_used = 0;
}

static int console_said(const char *needle)
{
    console_text[sizeof console_text - 1u] = '\0';
    return strstr(console_text, needle) != 0;
}

static void console_forget_output(void)
{
    console_text[0] = '\0';
    console_used = 0;
}

/* Every byte of `bytes` arriving on the shared port, in order, at one instant -
 * the way a port hands over a burst it has already buffered. */
static void feed_all(const uint8_t *bytes, unsigned length, uint32_t now_ms)
{
    uint8_t response[AK_PROTO_FRAME_MAX];

    for (unsigned i = 0; i < length; i++) {
        (void)ak_console_link_feed(&proto, &io, &console_cli, bytes[i], now_ms,
                                   response, sizeof response);
    }
}

static void type_line(const char *line, uint32_t now_ms)
{
    feed_all((const uint8_t *)line, (unsigned)strlen(line), now_ms);
}

static void test_console_link(void)
{
    uint8_t   request[AK_PROTO_FRAME_MAX];
    unsigned  length;
    uint32_t  after_gap = 1000u + AK_PROTO_GAP_MS + 1u;

    /* A command typed straight after a well-formed frame. Every byte of that
     * frame belonged to the parser, so nothing of it is in the line buffer and
     * the command runs normally. This half already worked; it is here because
     * the fix for the other half must not cost it. */
    setup();
    console_setup();
    length = build_request(request, AK_PROTO_CMD_HELLO, 0, 0);
    feed_all(request, length, 1000u);
    expect("a well-formed frame is counted and leaves no half-typed line",
           proto.frames == 1u && console_cli.len == 0u &&
           console_cli.overflow == 0u);
    console_forget_output();
    type_line("version\r", 1100u);
    expect("a command typed after a frame is still answered",
           console_said("product:"));

    /* A frame the parser abandons over a bad length. It gives up on the length
     * byte, before the sender has finished, so the rest of that frame is still
     * arriving - and those bytes are not somebody typing. They used to be: the
     * printable ones went into the line buffer, and a 0x0D or 0x0A among them
     * printed a prompt. That prompt is what a script reads to mean "the last
     * command has finished" (bench_check.py's read_until), so a prompt nobody
     * asked for is a script that stops reading in the middle of an answer. */
    setup();
    console_setup();
    {
        static const uint8_t abandoned[] = {
            AK_PROTO_SYNC1, AK_PROTO_SYNC2, AK_PROTO_VERSION,
            AK_PROTO_CMD_STATUS, 200u, /* past AK_PROTO_MAX_PAYLOAD */
            'j', 'u', 'n', 'k', '\r', '\n', 0x41u, 0x42u
        };
        feed_all(abandoned, sizeof abandoned, 1000u);
    }
    expect("the tail of a frame abandoned over a bad length is not typed at "
           "the console", !console_said("junk"));
    expect("and it prints no prompt nobody asked for", !console_said("ak> "));
    expect("while the parser still records the bad length",
           proto.bad_length == 1u);

    /* The wire is the frame's until it goes quiet for longer than the gap. A
     * line arriving inside that window belongs to the frame, not to a person -
     * so this must stay unanswered, or the firmware would be guessing. */
    console_forget_output();
    type_line("version\r", 1000u);
    expect("a line sent while the wire is still draining is not run",
           !console_said("product:"));

    console_forget_output();
    type_line("version\r", after_gap);
    expect("and once the gap has passed the console answers again",
           console_said("product:"));

    /* The other direction: a frame that stops part way. Until the gap expires
     * the parser reports itself busy, and a text byte handed to it there is
     * discarded - so a command typed into that window lost its first character
     * and ran as "unknown command: ersion". */
    setup();
    console_setup();
    length = build_request(request, AK_PROTO_CMD_STATUS, 0, 0);
    feed_all(request, 6u, 1000u);        /* the frame, cut off mid-checksum */
    expect("the cut-off frame is not a frame", proto.frames == 0u);
    console_forget_output();
    type_line("version\r", after_gap);
    expect("a command after a half-frame keeps its first character",
           console_said("version"));
    expect("and it runs rather than being called unknown",
           console_said("product:"));
}

/* The receiver's state as the tests hand it to the protocol, and the reply as
 * this file parses it back out of the wire description. */
static ak_proto_rc_t rc_out;

static void fake_rc_state(void *ctx, ak_proto_rc_t *out)
{
    (void)ctx;
    *out = rc_out;
}

typedef struct {
    int      ok;
    uint8_t  status;
    uint8_t  flags;
    uint8_t  protocol;
    uint8_t  count;
    uint16_t raw[AK_PROTO_RC_MAX];
    int16_t  sticks[4];
    uint8_t  switches;
    uint32_t bytes;
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t rejected;
    uint32_t lost;
    uint32_t failsafe_frames;
    uint32_t dropped;
} rc_reply_t;

/* Parses an RC_CHANNELS reply strictly: `ok` means the payload was exactly the
 * size its own `count` implies, which is the property the clamp below exists to
 * keep. A parser that walked off the end of a short payload would be reading
 * the sticks out of the counters. */
static rc_reply_t parse_rc(const parsed_t *reply)
{
    rc_reply_t out;
    memset(&out, 0, sizeof out);

    if (!reply->valid || reply->length < 1u) {
        return out;
    }
    out.status = reply->payload[0];
    if (out.status != AK_PROTO_RC_OK || reply->length < 4u) {
        return out;
    }

    unsigned at = 1;
    out.flags = reply->payload[at++];
    out.protocol = reply->payload[at++];
    out.count = reply->payload[at++];
    if (out.count > AK_PROTO_RC_MAX) {
        return out;
    }
    /* Four header bytes, two per channel, four sticks, the switches, and seven
     * counters. */
    unsigned expected = 4u + (unsigned)out.count * 2u + 8u + 1u + 28u;
    if (reply->length != expected) {
        return out;
    }

    for (unsigned i = 0; i < out.count; i++) {
        out.raw[i] = (uint16_t)(reply->payload[at] |
                                ((uint16_t)reply->payload[at + 1] << 8));
        at += 2;
    }
    for (unsigned i = 0; i < 4; i++) {
        out.sticks[i] = (int16_t)(reply->payload[at] |
                                  ((uint16_t)reply->payload[at + 1] << 8));
        at += 2;
    }
    out.switches = reply->payload[at++];

    uint32_t *counters[7] = { &out.bytes,      &out.frames, &out.crc_errors,
                              &out.rejected,   &out.lost,   &out.failsafe_frames,
                              &out.dropped };
    for (unsigned i = 0; i < 7; i++) {
        *counters[i] = (uint32_t)reply->payload[at] |
                       ((uint32_t)reply->payload[at + 1] << 8) |
                       ((uint32_t)reply->payload[at + 2] << 16) |
                       ((uint32_t)reply->payload[at + 3] << 24);
        at += 4;
    }

    out.ok = 1;
    return out;
}

/* A live frame, as a board that has one would describe it. */
static void rc_frame(uint16_t base)
{
    memset(&rc_out, 0, sizeof rc_out);
    rc_out.flags = AK_PROTO_RC_LINK | AK_PROTO_RC_DECODED | AK_PROTO_RC_TELEMETRY;
    rc_out.protocol = 0;
    rc_out.count = 8;
    for (unsigned i = 0; i < 8; i++) {
        rc_out.raw[i] = (uint16_t)(base + i);
    }
    rc_out.sticks[0] = 125;
    rc_out.sticks[1] = -250;
    rc_out.sticks[2] = 0;
    rc_out.sticks[3] = 1000;
    rc_out.switches = AK_PROTO_RC_ANGLE;
    rc_out.bytes = 4000000000u; /* past 2^31, so a u32 read as i32 shows up */
    rc_out.frames = 12345678u;
    rc_out.crc_errors = 7;
    rc_out.rejected = 3;
    rc_out.dropped = 65537u; /* past 2^16, so a u16 slip shows up */
}

static void test_rc_channels(void)
{
    uint8_t request[8];
    parsed_t reply;
    rc_reply_t rc;

    /* A board with no receiver at all. One byte and no more: a frame of zeros
     * here would be a claim about a receiver this board does not have. */
    io.rc_state = 0;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    expect("a board with no receiver input says so, rather than answering "
           "zeros that would read as a receiver with no link",
           reply.valid && reply.length == 1u &&
           reply.payload[0] == AK_PROTO_RC_NONE);

    io.rc_state = fake_rc_state;

    /* No frame yet: the counters are real and the sticks are not. */
    memset(&rc_out, 0, sizeof rc_out);
    rc_out.protocol = 1;
    rc_out.count = 8;
    rc_out.dropped = 12u;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("a receiver that has never framed answers with the link clear",
           rc.ok && rc.status == AK_PROTO_RC_OK &&
           (rc.flags & AK_PROTO_RC_LINK) == 0);
    expect("and with the sticks flagged as not decoded",
           (rc.flags & AK_PROTO_RC_DECODED) == 0);
    expect("and its counters are still reported, so a silent receiver is not "
           "the same answer as an absent one",
           rc.dropped == 12u && rc.frames == 0u);

    /* The distinction the flag exists for, and the only one that separates two
     * replies whose sticks are both all zero: a frame the decode would not use,
     * and a handset sitting centred. Same bytes below the flag, different
     * meaning, and a screen that drew them the same way would be telling a
     * person their sticks are centred when the board has no idea. */
    rc_out.flags = AK_PROTO_RC_LINK;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc_reply_t undecoded = parse_rc(&reply);

    rc_out.flags = AK_PROTO_RC_LINK | AK_PROTO_RC_DECODED;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc_reply_t centred = parse_rc(&reply);

    expect("zeroed sticks with the decode flag clear and zeroed sticks with it "
           "set are told apart by that flag alone",
           undecoded.ok && centred.ok && undecoded.flags != centred.flags &&
           undecoded.sticks[0] == centred.sticks[0] &&
           undecoded.sticks[3] == centred.sticks[3]);

    /* A real frame. */
    rc_frame(172u);
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("a live frame answers with the link and the decode both set",
           rc.ok && (rc.flags & AK_PROTO_RC_LINK) != 0 &&
           (rc.flags & AK_PROTO_RC_DECODED) != 0);
    expect("the counts come back in order, little-endian, as they arrived",
           rc.count == 8u && rc.raw[0] == 172u && rc.raw[7] == 179u);

    /* The sticks are the firmware's numbers, forwarded. If the protocol ever
     * started recomputing them this is where it would show: these values are
     * not derivable from the counts above at any deadband. */
    expect("the sticks are the firmware's own per-mille numbers, passed "
           "through and not recomputed from the counts",
           rc.sticks[0] == 125 && rc.sticks[1] == -250 && rc.sticks[2] == 0 &&
           rc.sticks[3] == 1000);
    expect("and a negative stick survives as a negative, not as a large "
           "unsigned one", rc.sticks[1] == -250);
    expect("the switches travel with them", rc.switches == AK_PROTO_RC_ANGLE);

    expect("counters wider than 16 bits survive, so none of them is being "
           "written through a narrower field",
           rc.bytes == 4000000000u && rc.frames == 12345678u &&
           rc.dropped == 65537u && rc.crc_errors == 7u && rc.rejected == 3u);

    /* The two board facts a client needs to explain a link that is not
     * working. */
    rc_out.flags = AK_PROTO_RC_LINK | AK_PROTO_RC_DECODED |
                   AK_PROTO_RC_NO_INVERTER;
    rc_out.protocol = 1;
    rc_out.failsafe_frames = 5u;
    rc_out.lost = 9u;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("an SBUS link on a board with no inverter says so",
           rc.ok && (rc.flags & AK_PROTO_RC_NO_INVERTER) != 0);
    expect("and SBUS reports no return path, because it has none",
           (rc.flags & AK_PROTO_RC_TELEMETRY) == 0);
    expect("and the two counters that only SBUS keeps are carried",
           rc.lost == 9u && rc.failsafe_frames == 5u);

    rc_out.flags = AK_PROTO_RC_LINK | AK_PROTO_RC_FAILSAFE;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("a receiver in its own failsafe is distinguishable from a live one",
           rc.ok && (rc.flags & AK_PROTO_RC_FAILSAFE) != 0 &&
           (rc.flags & AK_PROTO_RC_DECODED) == 0);

    /* A caller that filled `count` beyond what the struct holds. The reply has
     * to stay self-consistent: `count` must agree with the number of entries
     * actually written, or a client reads the first stick as channel 9. */
    rc_frame(172u);
    rc_out.count = 200u;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("a count past what the struct holds is clamped to what was written, "
           "so the reply cannot say a length it did not write",
           rc.ok && rc.count == AK_PROTO_RC_MAX);
    expect("and the sticks are still where the clamped count puts them",
           rc.sticks[0] == 125 && rc.sticks[3] == 1000);

    /* The frame bound, checked rather than reasoned about: a full reply is the
     * biggest thing this opcode can produce. */
    rc_frame(172u);
    rc_out.count = AK_PROTO_RC_MAX;
    exchange(request, build_request(request, AK_PROTO_CMD_RC_CHANNELS, 0, 0),
             &reply, 1000);
    rc = parse_rc(&reply);
    expect("a full reply parses, and its payload is inside the protocol's "
           "maximum",
           rc.ok && reply.length <= AK_PROTO_MAX_PAYLOAD);
    expect("and a full reply is not truncated: the size its count implies is "
           "the size it has",
           reply.length == 4u + (unsigned)rc.count * 2u + 8u + 1u + 28u);

    io.rc_state = 0;
}

/* --- SENSOR_INFO ---------------------------------------------------------- */

/*
 * The sizes the wire description gives each body, counted here rather than
 * taken from the structs. A struct's sizeof is a compiler's opinion - it
 * includes padding and it changes when a field is added - and this file's job
 * is to hold the *documented* layout, so a field added to ak_proto_imu_t
 * without a line here is a check that fails rather than a reply that grows.
 */
static const unsigned sensor_body_length[AK_PROTO_SENSOR_TOPICS] = {
    /* IMU     */ 12u + 1u + 1u + 6u + 6u + 6u + 6u + 4u + 4u,
    /* BARO    */ 12u + 4u + 2u + 1u + 4u + 4u + 1u + 4u + 4u + 4u + 4u + 4u + 4u,
    /* RANGE   */ 12u + 1u + 2u + 4u + 4u + 4u + 4u + 4u + 4u + 4u + 4u + 2u,
    /* BATTERY */ 1u + 1u + 1u + 1u + 2u + 2u + 2u + 2u + 1u + 2u + 2u +
        4u + 4u + 4u,
    /* GPS     */ 1u + 1u + 1u + 1u + 1u + 4u + 4u + 4u + 4u + 4u + 1u + 4u +
        4u + 4u + 4u + 1u + 1u + 4u + 4u + 4u,
};

/* What the fake board answers with: `present` here, and a body this file fills
 * per topic so a reply can be checked against something that is not all
 * zeros - the failure a zeroed body would hide. */
static ak_proto_sensor_t sensor_out;
static uint8_t           sensor_present;

static void fake_sensor_state(void *ctx, uint8_t topic, ak_proto_sensor_t *out)
{
    (void)ctx;
    *out = sensor_out;
    out->topic = topic;
    out->present = sensor_present;
}

static int exchange_sensor(uint8_t topic, parsed_t *reply)
{
    uint8_t request[8];
    return exchange(request,
                    build_request(request, AK_PROTO_CMD_SENSOR_INFO, &topic, 1u),
                    reply, 1000);
}

static void test_sensor_info(void)
{
    uint8_t request[8];
    parsed_t reply;

    /* A board that reports no sensors at all. Every topic is refused, in range
     * or not - which is true of it, and is why there is no separate status for
     * "this build has no sensors". */
    io.sensor_state = 0;
    for (unsigned topic = 0; topic < AK_PROTO_SENSOR_TOPICS; topic++) {
        exchange_sensor((uint8_t)topic, &reply);
        expect("a board with no sensor reporting refuses every topic it is "
               "asked about",
               reply.valid && reply.length == 3u &&
                   reply.payload[0] == AK_PROTO_SENSOR_NO_SUCH &&
                   reply.payload[1] == topic && reply.payload[2] == 0u);
    }

    io.sensor_state = fake_sensor_state;

    /* A topic this build does not have, and a request that named nothing. The
     * second is the one worth checking: "no topic byte" must not be read as
     * topic zero, because a truncated frame would then answer with the IMU's
     * numbers and a client would have no way to tell. */
    exchange_sensor((uint8_t)AK_PROTO_SENSOR_TOPICS, &reply);
    expect("a topic past the last one is refused rather than clamped to it",
           reply.valid && reply.length == 3u &&
               reply.payload[0] == AK_PROTO_SENSOR_NO_SUCH &&
               reply.payload[1] == AK_PROTO_SENSOR_TOPICS);

    exchange_sensor(200u, &reply);
    expect("and so is a topic value that could never be one",
           reply.valid && reply.length == 3u &&
               reply.payload[0] == AK_PROTO_SENSOR_NO_SUCH &&
               reply.payload[1] == 200u);

    exchange(request, build_request(request, AK_PROTO_CMD_SENSOR_INFO, 0, 0),
             &reply, 1000);
    expect("a request that named no topic is refused, not answered with the "
           "first one - a frame cut short must not read as a question about "
           "the imu",
           reply.valid && reply.length == 3u &&
               reply.payload[0] == AK_PROTO_SENSOR_NO_SUCH &&
               reply.payload[1] == AK_PROTO_SENSOR_TOPICS);

    /* Nothing fitted: the body is not there. This is the whole point of the
     * opcode's shape, so it is checked on every topic rather than one. */
    sensor_present = 0;
    for (unsigned topic = 0; topic < AK_PROTO_SENSOR_TOPICS; topic++) {
        exchange_sensor((uint8_t)topic, &reply);
        expect("a topic this build has but this board has not fitted answers "
               "with the body left off",
               reply.valid && reply.length == 3u &&
                   reply.payload[0] == AK_PROTO_SENSOR_OK &&
                   reply.payload[1] == topic && reply.payload[2] == 0u);
    }

    /* The distinction the present byte exists for. Both of these replies carry
     * every body byte as zero; one of them means "no barometer" and the other
     * means "a barometer reading zero pressure", and they differ only in their
     * length and one byte. A client that read the body without checking
     * `present` would see the same numbers twice. */
    memset(&sensor_out, 0, sizeof sensor_out);
    sensor_present = 1;
    exchange_sensor(AK_PROTO_SENSOR_BARO, &reply);
    unsigned absent_length = 3u;
    expect("a fitted sensor reading zero is a longer reply than an absent one, "
           "so the two cannot be read the same way",
           reply.valid && reply.length == absent_length + sensor_body_length[AK_PROTO_SENSOR_BARO] &&
               reply.payload[2] == 1u);

    sensor_present = 0;
    exchange_sensor(AK_PROTO_SENSOR_BARO, &reply);
    expect("and the absent one is exactly as long as it says it is",
           reply.valid && reply.length == absent_length && reply.payload[2] == 0u);

    /* Every topic, at its documented length, with a body that is not zeros -
     * so a reply whose length happens to be right but whose fields are in the
     * wrong order fails here rather than passing on a length alone. */
    for (unsigned topic = 0; topic < AK_PROTO_SENSOR_TOPICS; topic++) {
        memset(&sensor_out, 0, sizeof sensor_out);
        sensor_present = 1;
        /* A pattern keyed on the topic and the byte's own offset: every byte of
         * the body is different from its neighbour, so a field written twice or
         * skipped moves everything after it. */
        uint8_t *bytes = (uint8_t *)&sensor_out.as;
        for (unsigned i = 0; i < sizeof sensor_out.as; i++) {
            bytes[i] = (uint8_t)(1u + topic * 31u + i);
        }
        exchange_sensor((uint8_t)topic, &reply);
        expect("a fitted sensor's reply is the length the wire description "
               "gives it",
               reply.valid &&
                   reply.length == 3u + sensor_body_length[topic] &&
                   reply.payload[0] == AK_PROTO_SENSOR_OK &&
                   reply.payload[1] == topic && reply.payload[2] == 1u);
        expect("and its payload is inside the protocol's maximum",
               reply.valid && reply.length <= AK_PROTO_MAX_PAYLOAD);
    }

    /* The driver name is a fixed-width field, so a two-character id and a
     * ten-character one produce the same length. That is what lets a client
     * find the numbers after it without measuring. */
    memset(&sensor_out, 0, sizeof sensor_out);
    sensor_present = 1;
    memcpy(sensor_out.as.imu.driver, "ab", 3);
    sensor_out.as.imu.samples = 0x11223344u;
    exchange_sensor(AK_PROTO_SENSOR_IMU, &reply);
    expect("a short driver name does not shorten the reply",
           reply.valid && reply.length == 3u + sensor_body_length[AK_PROTO_SENSOR_IMU]);
    expect("and the field is padded rather than left as whatever followed it",
           reply.payload[3] == 'a' && reply.payload[4] == 'b' &&
               reply.payload[5] == 0u &&
               reply.payload[3u + AK_PROTO_SENSOR_NAME - 1u] == 0u);
    expect("and the numbers after the name are where the fixed width puts them",
           reply.payload[3u + 12u + 1u + 1u + 6u + 6u + 6u + 6u] == 0x44u &&
               reply.payload[3u + 12u + 1u + 1u + 6u + 6u + 6u + 6u + 3u] == 0x11u);

    io.sensor_state = 0;
}

/*
 * Every driver name this tree ships has to fit the fixed field.
 *
 * The alternative is a name cut in half on a wire nobody looks at until a
 * bench, and the tables are right here - the same argument as the board-name
 * checks, which exist because "it will fit" was wrong once.
 */
static void test_sensor_names_fit(void)
{
    for (const ak_imu_driver_t *const *slot = ak_imu_drivers; *slot != 0; slot++) {
        expect("every imu driver's name fits the wire's fixed name field",
               strlen((*slot)->name) < AK_PROTO_SENSOR_NAME);
    }
    for (const ak_baro_driver_t *const *slot = ak_baro_drivers; *slot != 0; slot++) {
        expect("every barometer driver's name fits it too",
               strlen((*slot)->name) < AK_PROTO_SENSOR_NAME);
    }
    for (const ak_rangefinder_driver_t *const *slot = ak_range_drivers; *slot != 0;
         slot++) {
        expect("and every rangefinder driver's name",
               strlen((*slot)->name) < AK_PROTO_SENSOR_NAME);
    }
}

/* --- OUTPUT_INFO and OUTPUT_TEST ------------------------------------------ */

/*
 * The descriptor is seven bytes on the wire and this is that statement, counted
 * here rather than taken from `sizeof ak_proto_output_t`. The same argument as
 * the sensor body lengths above: a field added to the struct without a line
 * here has to fail, or the wire grows by three bytes of padding and nothing
 * notices until a client reads a servo's trim out of its travel.
 */
#define OUTPUT_ENTRY_BYTES 7u

/* What the fake board answers with, and a switch for the two refusals the
 * callback can produce that the dispatch cannot: a board with no outputs at
 * all, and a board with too many of them for one frame. */
static ak_proto_output_t output_out[AK_PROTO_OUTPUT_MAX + 2u];
static unsigned          output_count;
static int               output_test_answer;
static uint8_t           output_test_level;
static uint8_t           output_test_op_seen;
static int               output_test_calls;

static unsigned fake_outputs(void *ctx, ak_proto_output_t *out, unsigned capacity)
{
    (void)ctx;
    for (unsigned i = 0; i < output_count && i < capacity; i++) {
        out[i] = output_out[i];
    }
    return output_count;
}

static int fake_output_test(void *ctx, uint8_t op, uint8_t kind, uint8_t index,
                            uint8_t level_pct, ak_proto_output_test_t *out)
{
    (void)ctx;
    (void)kind;
    (void)index;
    output_test_calls++;
    output_test_op_seen = op;
    /* A stop is answered before anything else is consulted, which is the
     * board's own rule and the reason `op` is a wire value the dispatch can
     * refuse: the one command that must always work cannot be behind a gate. */
    if (op == AK_PROTO_OUTPUT_TEST_STOP) {
        out->level_pct = 0;
        out->remaining_ms = 0u;
        return AK_PROTO_OUTPUT_TEST_STOPPED;
    }
    /* The board's own clamp, so a check can see the number the client is told
     * is the number that will be driven. */
    if (level_pct > AK_PROTO_OUTPUT_TEST_MAX_PCT) {
        level_pct = AK_PROTO_OUTPUT_TEST_MAX_PCT;
    }
    output_test_level = level_pct;
    if (output_test_answer == AK_PROTO_OUTPUT_TEST_OK) {
        out->level_pct = level_pct;
        out->remaining_ms = AK_PROTO_OUTPUT_TEST_MAX_MS;
    }
    return output_test_answer;
}

static int exchange_output_test(uint8_t op, uint8_t kind, uint8_t index,
                                uint8_t level, parsed_t *reply)
{
    uint8_t args[4];
    uint8_t request[16];
    args[0] = op;
    args[1] = kind;
    args[2] = index;
    args[3] = level;
    return exchange(request,
                    build_request(request, AK_PROTO_CMD_OUTPUT_TEST, args, 4u),
                    reply, 1000);
}

/* A descriptor whose every field is different from its neighbour's, so a field
 * written twice or skipped moves everything after it. */
static void fill_output(unsigned i, uint8_t kind, uint8_t index, uint8_t reversed,
                        int16_t trim, uint16_t travel)
{
    output_out[i].kind = kind;
    output_out[i].index = index;
    output_out[i].reversed = reversed;
    output_out[i].trim_us = trim;
    output_out[i].travel_us = travel;
}

static void test_output_info(void)
{
    uint8_t request[16];
    parsed_t reply;

    /* A board with no outputs at all. The cap is still stated, because the cap
     * is the *firmware's* number rather than the board's - it is what this
     * build will ever drive, and a client that only learned it from a board
     * with outputs would show a button with no ceiling on a board without. */
    io.outputs = 0;
    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_INFO, 0, 0),
             &reply, 1000);
    expect("a board with no outputs says so rather than sending an empty list",
           reply.valid && reply.length == 5u &&
               reply.payload[0] == AK_PROTO_OUTPUT_INFO_NONE &&
               reply.payload[1] == 0u && reply.payload[2] == 0u &&
               reply.payload[3] == 0u);
    expect("and it still states the cap this firmware drives to",
           reply.payload[4] == AK_PROTO_OUTPUT_TEST_MAX_PCT);

    /* A board that answers nothing is the same sentence as one with no
     * callback - a board with a wiring bug that returned zero would be a third,
     * and this is where that would be caught if the dispatch grew one. */
    io.outputs = fake_outputs;
    output_count = 0;
    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_INFO, 0, 0),
             &reply, 1000);
    expect("and so does one whose callback returns nothing",
           reply.valid && reply.length == 5u &&
               reply.payload[0] == AK_PROTO_OUTPUT_INFO_NONE);

    /* The real shape: four motors and two servos, the servos carrying the two
     * fields a client draws and the two a zeroed descriptor would hide. */
    output_count = 6u;
    for (unsigned i = 0; i < 4u; i++) {
        fill_output(i, AK_PROTO_OUTPUT_MOTOR, (uint8_t)i, 0u, 0, 0u);
    }
    fill_output(4u, AK_PROTO_OUTPUT_SERVO, 0u, 0u, 0, 500u);
    fill_output(5u, AK_PROTO_OUTPUT_SERVO, 1u, 1u, -25, 480u);

    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_INFO, 0, 0),
             &reply, 1000);
    expect("a board with outputs answers with the count and the split",
           reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_INFO_OK &&
               reply.payload[1] == 6u && reply.payload[2] == 4u &&
               reply.payload[3] == 2u);
    expect("and the reply is the header plus seven bytes a descriptor",
           reply.valid && reply.length == 5u + 6u * OUTPUT_ENTRY_BYTES);
    expect("and it is inside the protocol's maximum",
           reply.valid && reply.length <= AK_PROTO_MAX_PAYLOAD);

    /* Read field by field at the offsets the wire description gives, rather
     * than through a struct: this file's job is to hold the documented layout,
     * and reading it back through the same struct would agree with itself
     * whatever the order was. */
    const uint8_t *e = &reply.payload[5];
    expect("the first descriptor is motor 0, and its three servo fields are "
           "present and zero rather than left out",
           e[0] == AK_PROTO_OUTPUT_MOTOR && e[1] == 0u && e[2] == 0u &&
               e[3] == 0u && e[4] == 0u && e[5] == 0u && e[6] == 0u);

    e = &reply.payload[5u + 5u * OUTPUT_ENTRY_BYTES];
    expect("the reversed servo carries its reversal and a negative trim in the "
           "order the page gives them",
           e[0] == AK_PROTO_OUTPUT_SERVO && e[1] == 1u && e[2] == 1u &&
               e[3] == 0xE7u && e[4] == 0xFFu && e[5] == 0xE0u && e[6] == 0x01u);

    /* More outputs than a frame carries. Refused, not truncated - a page shown
     * as the whole aircraft is a client drawing a wing with one elevon and no
     * way to notice, because the list is well-formed and short. */
    output_count = AK_PROTO_OUTPUT_MAX + 1u;
    for (unsigned i = 0; i < output_count; i++) {
        fill_output(i, AK_PROTO_OUTPUT_MOTOR, (uint8_t)i, 0u, 0, 0u);
    }
    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_INFO, 0, 0),
             &reply, 1000);
    expect("a board with more outputs than a frame holds is refused rather "
           "than quietly paged",
           reply.valid && reply.length == 5u &&
               reply.payload[0] == AK_PROTO_OUTPUT_INFO_TOO_MANY &&
               reply.payload[1] == 0u);

    /* And the largest list the opcode will send still fits, which is the
     * arithmetic the bound exists to make true rather than to assert. */
    output_count = AK_PROTO_OUTPUT_MAX;
    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_INFO, 0, 0),
             &reply, 1000);
    expect("the most descriptors this opcode will send still fit one frame",
           reply.valid &&
               reply.length == 5u + AK_PROTO_OUTPUT_MAX * OUTPUT_ENTRY_BYTES &&
               reply.length <= AK_PROTO_MAX_PAYLOAD);
    expect("and the header's count is the number of descriptors that follow",
           reply.payload[1] == AK_PROTO_OUTPUT_MAX);

    io.outputs = 0;
}

static void test_output_test(void)
{
    uint8_t request[16];
    parsed_t reply;

    io.output_test = 0;
    exchange_output_test(AK_PROTO_OUTPUT_TEST_HOLD, AK_PROTO_OUTPUT_MOTOR, 0u, 10u,
                         &reply);
    expect("a board that drives no outputs refuses the test rather than "
           "driving nothing quietly",
           reply.valid && reply.length == 7u &&
               reply.payload[0] == AK_PROTO_OUTPUT_TEST_NO_BOARD);

    io.output_test = fake_output_test;
    output_test_answer = AK_PROTO_OUTPUT_TEST_OK;
    output_test_calls = 0;

    /* A short frame. The fields it did not carry come back as 0xFF, which is
     * out of range for both `kind` and `index` - so a client can tell "you did
     * not say which" from "no output by that number", and neither reads as
     * output zero. */
    exchange(request, build_request(request, AK_PROTO_CMD_OUTPUT_TEST, 0, 0),
             &reply, 1000);
    expect("a request that named no output is refused, not read as output zero",
           reply.valid && reply.length == 7u &&
               reply.payload[0] == AK_PROTO_OUTPUT_TEST_NO_OP &&
               reply.payload[2] == 0xFFu && reply.payload[3] == 0xFFu);
    expect("and the board was never asked", output_test_calls == 0);

    /* An op this header does not define is refused by the dispatch, which is
     * the half of the split that is the wire's: `op` is a protocol value. */
    for (unsigned op = 2u; op < 6u; op++) {
        output_test_calls = 0;
        exchange_output_test((uint8_t)op, AK_PROTO_OUTPUT_MOTOR, 0u, 10u, &reply);
        expect("an op this header does not define is refused without reaching "
               "the board",
               reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_TEST_NO_OP &&
                   output_test_calls == 0);
    }

    /* The board's own refusals pass through with the request echoed, so a
     * client polling several outputs can tell which answer it is holding. */
    output_test_answer = AK_PROTO_OUTPUT_TEST_ARMED;
    exchange_output_test(AK_PROTO_OUTPUT_TEST_HOLD, AK_PROTO_OUTPUT_MOTOR, 2u, 10u,
                         &reply);
    expect("the armed refusal is the board's and arrives with the output named",
           reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_TEST_ARMED &&
               reply.payload[1] == AK_PROTO_OUTPUT_TEST_HOLD &&
               reply.payload[2] == AK_PROTO_OUTPUT_MOTOR && reply.payload[3] == 2u);

    output_test_answer = AK_PROTO_OUTPUT_TEST_NO_OUTPUT;
    exchange_output_test(AK_PROTO_OUTPUT_TEST_HOLD, AK_PROTO_OUTPUT_SERVO, 9u, 10u,
                         &reply);
    expect("and so is a number no output has",
           reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_TEST_NO_OUTPUT &&
               reply.payload[2] == AK_PROTO_OUTPUT_SERVO && reply.payload[3] == 9u);

    /* A stop is always available. That is the property the two-value `op`
     * exists for, and it is checked with the gate shut - the state in which a
     * client is most likely to be sending one. */
    output_test_calls = 0;
    exchange_output_test(AK_PROTO_OUTPUT_TEST_STOP, AK_PROTO_OUTPUT_MOTOR, 0u, 0u,
                         &reply);
    expect("a stop reaches the board even while the gate it would refuse a hold "
           "on is shut",
           reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_TEST_STOPPED &&
               output_test_op_seen == AK_PROTO_OUTPUT_TEST_STOP &&
               output_test_calls == 1);

    /* The clamp: the reply says what will be driven, not what was asked for. */
    output_test_answer = AK_PROTO_OUTPUT_TEST_OK;
    exchange_output_test(AK_PROTO_OUTPUT_TEST_HOLD, AK_PROTO_OUTPUT_MOTOR, 1u, 200u,
                         &reply);
    expect("asking for more than the cap is answered with the cap rather than "
           "refused or obeyed",
           reply.valid && reply.payload[0] == AK_PROTO_OUTPUT_TEST_OK &&
               reply.payload[4] == AK_PROTO_OUTPUT_TEST_MAX_PCT);

    exchange_output_test(AK_PROTO_OUTPUT_TEST_HOLD, AK_PROTO_OUTPUT_MOTOR, 1u, 4u,
                         &reply);
    expect("and a level under the cap is the level that comes back",
           reply.valid && reply.payload[4] == 4u &&
               reply.payload[5] == (AK_PROTO_OUTPUT_TEST_MAX_MS & 0xFFu) &&
               reply.payload[6] == (AK_PROTO_OUTPUT_TEST_MAX_MS >> 8));

    expect("the reply is the seven bytes the wire description gives it",
           reply.valid && reply.length == 7u);

    io.output_test = 0;
}

/* --- CALIBRATE ------------------------------------------------------------ */

/*
 * The reply is five one-byte fields, two little-endian words and six signed
 * words: thirty-seven bytes, and that is a statement about the wire rather than
 * a call to `sizeof ak_proto_calibration_t`. Same argument as OUTPUT_ENTRY_BYTES
 * above - a field added to the struct without a line here would grow the frame
 * by four and nobody would notice until a client read a gyro bias out of an
 * accelerometer scale.
 */
#define CALIBRATE_REPLY_BYTES 37u

/* What the fake board answers with, and what it was asked. The verb is recorded
 * rather than the face and the millivolts because the dispatch's job is to
 * decode those and hand them over; a test that read them back through the same
 * decode would agree with itself. */
static int      calibrate_answer;
static uint8_t  calibrate_verb_seen;
static uint8_t  calibrate_face_seen;
static uint32_t calibrate_mv_seen;
static int      calibrate_calls;
/* What the fake board reports as the session's verb, or -1 to report the verb
 * the client sent. Those are the same thing for the four verbs that start a
 * session and emphatically not for `status` and `abort`, which is the whole
 * point of the poll below. */
static int      calibrate_reports;

static int fake_calibrate(void *ctx, uint8_t verb, uint8_t face, uint32_t mv,
                          ak_proto_calibration_t *out)
{
    (void)ctx;
    calibrate_calls++;
    calibrate_verb_seen = verb;
    calibrate_face_seen = face;
    calibrate_mv_seen = mv;

    if (calibrate_answer == AK_PROTO_CALIBRATE_OK) {
        /* A session with every field at its own value, so a field written twice
         * or skipped moves everything after it. The verb is the one the test
         * has asked the board to *report*, which is the request's only when the
         * verb that started the session is the verb being sent - see the poll
         * below, where the two differ on purpose. */
        out->verb = (calibrate_reports >= 0) ? (uint8_t)calibrate_reports : verb;
        out->active = 1u;
        out->step = 2u;
        out->faces = 0x15u;
        out->samples = 0x03020100u;
        out->rejected = 0x07060504u;
        for (unsigned i = 0; i < AK_PROTO_CALIBRATE_RESULT; i++) {
            out->result[i] = (int32_t)(i + 1u) * 1000;
        }
    }
    return calibrate_answer;
}

static int exchange_calibrate_bytes(const uint8_t *args, unsigned args_length,
                                    parsed_t *reply)
{
    uint8_t request[32];
    return exchange(request,
                    build_request(request, AK_PROTO_CMD_CALIBRATE, args,
                                  args_length),
                    reply, 1000);
}

static int exchange_calibrate(uint8_t verb, parsed_t *reply)
{
    uint8_t args[1];
    args[0] = verb;
    return exchange_calibrate_bytes(args, 1u, reply);
}

static void test_calibrate(void)
{
    parsed_t reply;

    /* `setup()` for one field: the gate. It clears `io.writable`, and without
     * that the first checks below - which are about a board with nothing to
     * calibrate - would be answered ARMED by a guard a test above had left
     * installed, and would pass or fail for a reason that has nothing to do
     * with what they are checking. */
    setup();
    io.calibrate = 0;

    calibrate_answer = AK_PROTO_CALIBRATE_OK;
    calibrate_calls = 0;
    calibrate_verb_seen = 0xFFu;
    calibrate_face_seen = 0xFFu;
    calibrate_mv_seen = 0u;
    calibrate_reports = -1;

    /* A build with nothing to calibrate. The state stays zeroed and the reply
     * is a complete frame, which is what lets a client say "this board cannot
     * do that" rather than draw a session that never started. */
    io.calibrate = 0;
    exchange_calibrate(AK_PROTO_CALIBRATE_GYRO, &reply);
    expect("a board that calibrates nothing says so rather than starting a "
           "session",
           reply.valid && reply.length == CALIBRATE_REPLY_BYTES &&
               reply.payload[0] == AK_PROTO_CALIBRATE_NOTHING);
    expect("and the zeroed state is sent as zeros, not as a caller's stack",
           reply.payload[1] == AK_PROTO_CALIBRATE_NO_SESSION &&
               reply.payload[2] == 0u && reply.payload[4] == 0u &&
               reply.payload[5] == 0u && reply.payload[12] == 0u);
    expect("with the verb reading no-session rather than echoing the request, "
           "because a board that cannot calibrate has no session to name",
           reply.payload[1] != AK_PROTO_CALIBRATE_GYRO);

    io.calibrate = fake_calibrate;

    /* A frame that named no verb. `0xFF` comes back as the verb, out of range
     * for all six, so "you did not say" is a different reading from "I do not
     * know that one" - and nothing reached the board. */
    calibrate_calls = 0;
    exchange_calibrate_bytes(0, 0u, &reply);
    expect("a request that named no verb is refused rather than defaulted to "
           "status",
           reply.valid && reply.payload[0] == AK_PROTO_CALIBRATE_NO_VERB &&
               reply.payload[1] == 0xFFu && calibrate_calls == 0);

    exchange_calibrate((uint8_t)(AK_PROTO_CALIBRATE_ABORT + 1u), &reply);
    expect("and so is one that named a verb this firmware does not have, with "
           "the number it named echoed",
           reply.payload[0] == AK_PROTO_CALIBRATE_NO_VERB &&
               reply.payload[1] == (uint8_t)(AK_PROTO_CALIBRATE_ABORT + 1u) &&
               calibrate_calls == 0);

    /* VBAT without its number. The one refusal here that is about an argument
     * rather than a verb, and the one whose default would be harmful: a zero
     * reaching the board would be a divider calibrated against no pack at all,
     * written into the parameter that decides when the aircraft comes home. */
    {
        uint8_t args[1];
        args[0] = AK_PROTO_CALIBRATE_VBAT;
        exchange_calibrate_bytes(args, 1u, &reply);
        expect("a vbat with no voltage is refused rather than read as zero",
               reply.payload[0] == AK_PROTO_CALIBRATE_NO_VERB &&
                   reply.payload[1] == 0xFFu && calibrate_calls == 0);
    }

    /* The real shape, with every field at its own value. */
    exchange_calibrate(AK_PROTO_CALIBRATE_ACCEL, &reply);
    expect("the reply is the bytes the wire description gives it",
           reply.valid && reply.length == CALIBRATE_REPLY_BYTES &&
               reply.length <= AK_PROTO_MAX_PAYLOAD);
    expect("and the verb the client asked for is echoed back by a verb that "
           "starts the session it names",
           reply.payload[0] == AK_PROTO_CALIBRATE_OK &&
               reply.payload[1] == AK_PROTO_CALIBRATE_ACCEL &&
               calibrate_verb_seen == AK_PROTO_CALIBRATE_ACCEL);

    /* The one case where the request's verb and the session's differ, and the
     * reason the byte is the session's. `status` is how a wizard follows a
     * calibration it started, so its reply is the reading of a *gyro* session -
     * three biases in the first three slots. Sending `status` back as the verb
     * would hand the client those numbers labelled with the verb it used to ask,
     * which is a client that cannot tell what it is looking at. */
    calibrate_reports = AK_PROTO_CALIBRATE_GYRO;
    exchange_calibrate(AK_PROTO_CALIBRATE_STATUS, &reply);
    expect("a poll reports the verb of the session it is reading, not its own",
           reply.payload[0] == AK_PROTO_CALIBRATE_OK &&
               reply.payload[1] == AK_PROTO_CALIBRATE_GYRO &&
               calibrate_verb_seen == AK_PROTO_CALIBRATE_STATUS);

    /* And the same for the verb that ends one: a client that asked to abort
     * needs to be told which session stopped. */
    exchange_calibrate(AK_PROTO_CALIBRATE_ABORT, &reply);
    expect("and an abort names the session it ended rather than itself",
           reply.payload[1] == AK_PROTO_CALIBRATE_GYRO &&
               calibrate_verb_seen == AK_PROTO_CALIBRATE_ABORT);
    calibrate_reports = -1;
    expect("and the session is at its own offsets",
           reply.payload[2] == 1u && reply.payload[3] == 2u &&
               reply.payload[4] == 0x15u);
    expect("and the two counters are little-endian where they were put",
           reply.payload[5] == 0x00u && reply.payload[6] == 0x01u &&
               reply.payload[7] == 0x02u && reply.payload[8] == 0x03u &&
               reply.payload[9] == 0x04u && reply.payload[10] == 0x05u &&
               reply.payload[11] == 0x06u && reply.payload[12] == 0x07u);
    expect("and the six results are signed and little-endian",
           reply.payload[13] == 0xE8u && reply.payload[14] == 0x03u &&
               reply.payload[15] == 0x00u && reply.payload[16] == 0x00u &&
               reply.payload[33] == 0x70u && reply.payload[34] == 0x17u &&
               reply.payload[35] == 0x00u && reply.payload[36] == 0x00u);

    /* The face, which is the second argument and is only the accelerometer's.
     * It reaches the board, and a face the request did not carry arrives as
     * zero rather than as 0xFF - the board validates it, because which faces
     * exist is the board's number and not the wire's. */
    {
        uint8_t args[2];
        args[0] = AK_PROTO_CALIBRATE_ACCEL;
        args[1] = 4u;
        exchange_calibrate_bytes(args, 2u, &reply);
        expect("the accelerometer's face reaches the board",
               calibrate_face_seen == 4u);

        args[0] = AK_PROTO_CALIBRATE_GYRO;
        exchange_calibrate_bytes(args, 1u, &reply);
        expect("and a verb that carries no face is answered with face zero "
               "rather than a stale one",
               calibrate_face_seen == 0u);
    }

    /* The millivolts, which are four bytes after the verb and the *only*
     * multi-byte argument in this opcode. Read back at the offsets the page
     * gives them rather than through the decode. */
    {
        uint8_t args[5];
        args[0] = AK_PROTO_CALIBRATE_VBAT;
        args[1] = 0x38u; /* 12600 mV, 0x3138 */
        args[2] = 0x31u;
        args[3] = 0x00u;
        args[4] = 0x00u;
        exchange_calibrate_bytes(args, 5u, &reply);
        expect("the pack voltage is decoded little-endian into the board's "
               "argument",
               calibrate_verb_seen == AK_PROTO_CALIBRATE_VBAT &&
                   calibrate_mv_seen == 12600u);
    }

    /* The gate. Every verb that writes is refused while armed, and the two that
     * do not are not - a client must be able to read a session and stop one
     * with the aircraft armed, or a calibration running when it armed would
     * have no way to end but a power cycle. */
    io.writable = 0;
    exchange_calibrate(AK_PROTO_CALIBRATE_STATUS, &reply);
    expect("the board's refusals pass through, with the session still in the "
           "reply", reply.payload[0] == AK_PROTO_CALIBRATE_OK);

    calibrate_answer = AK_PROTO_CALIBRATE_ARMED;
    calibrate_calls = 0;
    exchange_calibrate(AK_PROTO_CALIBRATE_GYRO, &reply);
    expect("a calibration refused by the board is answered with the board's "
           "reason", reply.payload[0] == AK_PROTO_CALIBRATE_ARMED &&
               calibrate_calls == 1);

    /* And the dispatch's own gate, which is the half that does not depend on
     * the board having one. A static that returns "not writable" is the case
     * the console's `save` shares. */
    calibrate_answer = AK_PROTO_CALIBRATE_OK;
    calibrate_calls = 0;
    writable_now = 0;
    io.writable = fake_writable;
    exchange_calibrate(AK_PROTO_CALIBRATE_RC, &reply);
    expect("every verb that writes is refused by the dispatch while armed, "
           "without reaching the board",
           reply.payload[0] == AK_PROTO_CALIBRATE_ARMED && calibrate_calls == 0);

    exchange_calibrate(AK_PROTO_CALIBRATE_STATUS, &reply);
    expect("and status is not, so a session can be read while armed",
           calibrate_calls == 1 &&
               calibrate_verb_seen == AK_PROTO_CALIBRATE_STATUS);

    calibrate_calls = 0;
    exchange_calibrate(AK_PROTO_CALIBRATE_ABORT, &reply);
    expect("and abort is not, so a session can be stopped while armed",
           calibrate_calls == 1 &&
               calibrate_verb_seen == AK_PROTO_CALIBRATE_ABORT);

    io.writable = 0;
    io.calibrate = 0;
}

/*
 * The preflight checklist, a page at a time.
 *
 * The one opcode that reads the firmware's own memory rather than being handed
 * a copy, so the two properties worth holding are the rebuild rule - index zero
 * rebuilds, every other index reads what index zero built - and the paging:
 * a sentence longer than a frame is walked by offset and never truncated, so a
 * client that stops at a short page has been told it stopped, not lied to.
 */
static ak_preflight_line_t fake_lines[4];
static unsigned            fake_lines_count;
/* How many times the board was asked to build the checklist rather than read
 * it. The whole point of the index-zero rule is that this is one per walk. */
static unsigned            fake_builds;

static int fake_preflight(void *ctx, unsigned first,
                          const ak_preflight_line_t **lines, unsigned *count)
{
    (void)ctx;
    if (first == 0u) {
        fake_builds++;
    }
    if (fake_lines_count == 0u) {
        return 0;
    }
    *lines = fake_lines;
    *count = fake_lines_count;
    return 1;
}

static int exchange_preflight(uint8_t index, unsigned offset, parsed_t *reply)
{
    uint8_t request[16];
    uint8_t args[3];

    args[0] = index;
    args[1] = (uint8_t)(offset & 0xFFu);
    args[2] = (uint8_t)(offset >> 8);

    return exchange(request,
                    build_request(request, AK_PROTO_CMD_PREFLIGHT, args, 3), reply,
                    1000);
}

static void test_preflight(void)
{
    uint8_t request[16];
    parsed_t reply;

    /* A board that does not answer at all, and a board that answers with an
     * empty checklist: two different wiring mistakes and one sentence, because
     * from a client's side they are the same fact - there is no checklist to
     * draw - and a client that had to tell them apart would be guessing. */
    io.preflight = 0;
    exchange_preflight(0u, 0u, &reply);
    expect("a board with no checklist says so rather than sending an empty one",
           reply.valid && reply.length == 1u &&
               reply.payload[0] == AK_PROTO_PREFLIGHT_NONE);

    io.preflight = fake_preflight;
    fake_lines_count = 0u;
    exchange_preflight(0u, 0u, &reply);
    expect("and so does one whose callback returns nothing",
           reply.valid && reply.length == 1u &&
               reply.payload[0] == AK_PROTO_PREFLIGHT_NONE);

    /* The real shape. Three lines, one of each verdict, and the console's own
     * sentences - `detail` carries the line whole, name and all, which is what
     * lets the console and the app be two renderings of one checklist rather
     * than two checklists. */
    memset(fake_lines, 0, sizeof fake_lines);
    fake_lines[0].name = "console";
    fake_lines[0].verdict = AK_PROTO_PREFLIGHT_VERDICT_FAIL;
    fake_lines[0].detail = "console is on 0x40004800, but the board's console is "
                           "0x00000001";
    fake_lines[1].name = "imu";
    fake_lines[1].verdict = AK_PROTO_PREFLIGHT_VERDICT_FACT;
    fake_lines[1].detail = "imu: icm42688p";
    fake_lines[2].name = "arm";
    fake_lines[2].verdict = AK_PROTO_PREFLIGHT_VERDICT_PASS;
    fake_lines[2].detail = "arm:       ready";
    fake_lines_count = 3u;
    fake_builds = 0u;

    /* Counted out rather than written down, because the byte offsets below are
     * what pins the layout and a hand-counted English sentence is not. The
     * offsets are the wire's: five fixed bytes, then the name, then the total
     * as two bytes, then the length of this part. */
    unsigned detail_len = (unsigned)strlen(fake_lines[0].detail);
    unsigned name_len = (unsigned)strlen(fake_lines[0].name);
    unsigned body = 5u + name_len;

    exchange_preflight(0u, 0u, &reply);
    expect("the first page is answered with the line and where it sits",
           reply.valid && reply.payload[0] == AK_PROTO_PREFLIGHT_OK &&
               reply.payload[1] == 0u && reply.payload[2] == 3u);
    expect("and with the verdict as a number, so a client sorts by it rather "
           "than by reading the sentence",
           reply.payload[3] == AK_PROTO_PREFLIGHT_VERDICT_FAIL);
    expect("and the name, which is the stable key a diff is taken on",
           reply.payload[4] == (uint8_t)name_len &&
               memcmp(&reply.payload[5], fake_lines[0].name, name_len) == 0);
    expect("and the sentence's whole length, so a client knows when it has the "
           "whole sentence",
           reply.payload[body] == (uint8_t)(detail_len & 0xFFu) &&
               reply.payload[body + 1u] == (uint8_t)(detail_len >> 8));
    expect("and the sentence itself",
           reply.payload[body + 2u] == (uint8_t)detail_len &&
               memcmp(&reply.payload[body + 3u], fake_lines[0].detail,
                      detail_len) == 0);
    expect("the reply is the documented header plus the name plus the sentence",
           reply.length == body + 3u + detail_len);
    expect("and it is inside the protocol's maximum",
           reply.length <= AK_PROTO_MAX_PAYLOAD);
    expect("index zero built the checklist", fake_builds == 1u);

    /* Every other index reads what index zero built. A rebuild per page would
     * let the checklist change shape halfway through a walk - the counters in
     * it move every second - and a client that had read eight lines and then
     * found twelve has no way to know which ones it missed. */
    exchange_preflight(1u, 0u, &reply);
    expect("a later page reads the same checklist rather than rebuilding it",
           fake_builds == 1u);
    expect("and carries its own index and the same total",
           reply.payload[1] == 1u && reply.payload[2] == 3u);
    expect("and its own verdict and name",
           reply.payload[3] == AK_PROTO_PREFLIGHT_VERDICT_FACT &&
               reply.payload[4] == 3u && memcmp(&reply.payload[5], "imu", 3u) == 0);

    /* An index the board has not got. `count` comes back with it, so a client
     * that walked off the end can see where the end was instead of guessing. */
    exchange_preflight(3u, 0u, &reply);
    expect("an index past the end is refused with the total, not wrapped",
           reply.valid && reply.length == 3u &&
               reply.payload[0] == AK_PROTO_PREFLIGHT_NO_INDEX &&
               reply.payload[1] == 3u && reply.payload[2] == 3u);

    /* A request that named no index at all. 0xFF is out of range for both
     * fields, so "you did not say" cannot be read as "the board has 255 lines",
     * which is the size a client's array would have to be. */
    exchange(request, build_request(request, AK_PROTO_CMD_PREFLIGHT, 0, 0), &reply,
             1000);
    expect("a request that named no index is refused, not read as line zero",
           reply.valid && reply.length == 3u &&
               reply.payload[0] == AK_PROTO_PREFLIGHT_NO_INDEX &&
               reply.payload[1] == 0xFFu && reply.payload[2] == 0xFFu);
    expect("and it did not build a checklist on the way", fake_builds == 1u);

    /*
     * A sentence longer than a frame.
     *
     * This is the page that matters: PARAM_HELP's offset walk, and the reason
     * it exists rather than a truncating one. A client that asks for an offset
     * and gets fewer bytes than the total still knows that is not the end.
     */
    {
        static char long_detail[400];
        for (unsigned i = 0; i < sizeof long_detail - 1u; i++) {
            long_detail[i] = (char)('a' + (i % 26u));
        }
        long_detail[sizeof long_detail - 1u] = '\0';
        fake_lines[0].detail = long_detail;
        fake_builds = 0u;

        /* `first_name_len` and not `name_len`: the same value is already
         * declared above, in this function's own scope, and a second
         * declaration of the same name here shadows it - which is what
         * -Wshadow reports and what makes a later edit to either one read as
         * though it changed both. The block stays self-contained, so the two
         * are independent on purpose rather than by accident. */
        unsigned first_name_len = (unsigned)strlen(fake_lines[0].name);
        unsigned room = AK_PROTO_MAX_PAYLOAD - 8u - first_name_len;
        unsigned total = (unsigned)strlen(long_detail);
        /* The offset of the last page, and how much of the sentence is left on
         * it. Not a multiple of `room`, because the point of the last page is
         * that it is short - a walk that ended exactly on a boundary would not
         * exercise the length-says-how-much rule. */
        unsigned last = total - (total % room == 0u ? room : total % room);
        unsigned rest = total - last;

        expect("the sentence is longer than one frame, which is the case this "
               "walk exists for", total > room);

        exchange_preflight(0u, 0u, &reply);
        expect("the first page carries the whole length and as much as fits",
               reply.valid && reply.payload[12] == (uint8_t)(total & 0xFFu) &&
                   reply.payload[13] == (uint8_t)(total >> 8) &&
                   reply.payload[14] == (uint8_t)room);
        expect("and the bytes it carries are the sentence's first ones",
               memcmp(&reply.payload[15], long_detail, room) == 0);
        expect("and the page is exactly the frame's maximum, not past it",
               reply.length == AK_PROTO_MAX_PAYLOAD);

        exchange_preflight(0u, room, &reply);
        expect("the next offset carries the next run of bytes",
               reply.valid && reply.payload[14] == (uint8_t)room &&
                   memcmp(&reply.payload[15], long_detail + room, room) == 0);

        /* The last page: shorter than a full one, and the client knows because
         * it has been keeping its own count against `total`. */
        expect("the last page has less left on it than a full page holds",
               rest < room);
        exchange_preflight(0u, last, &reply);
        expect("and the last page is short, with the length saying so",
               reply.valid && reply.payload[14] == (uint8_t)rest &&
                   memcmp(&reply.payload[15], long_detail + last, rest) == 0);
        expect("and the total never moves between pages",
               reply.payload[12] == (uint8_t)(total & 0xFFu) &&
                   reply.payload[13] == (uint8_t)(total >> 8));

        /* The end, and past it. Both answer with nothing rather than with a
         * refusal: the client asked a question with an answer, which is "there
         * is no more of this sentence". */
        exchange_preflight(0u, total, &reply);
        expect("asking at the very end answers with an empty run, not a refusal",
               reply.valid && reply.payload[0] == AK_PROTO_PREFLIGHT_OK &&
                   reply.payload[14] == 0u);
        exchange_preflight(0u, total + 5000u, &reply);
        expect("and an offset past the end is clamped to the end rather than "
               "read out of the sentence",
               reply.valid && reply.payload[0] == AK_PROTO_PREFLIGHT_OK &&
                   reply.payload[14] == 0u);

        /* A name longer than the field. Truncated, and the length says by how
         * much - a client that reads `name_len` bytes reads a shorter name
         * rather than running into the length field. */
        fake_lines[0].name = "a name that is far longer than the field holds";
        fake_lines[0].detail = "short";
        exchange_preflight(0u, 0u, &reply);
        expect("a name longer than the field comes back cut to the field, with "
               "its length saying so",
               reply.valid && reply.payload[4] == AK_PROTO_PREFLIGHT_NAME_MAX &&
                   memcmp(&reply.payload[5], fake_lines[0].name,
                          AK_PROTO_PREFLIGHT_NAME_MAX) == 0);
        expect("and the sentence after it is still whole",
               reply.payload[5u + AK_PROTO_PREFLIGHT_NAME_MAX + 2u] == 5u &&
                   memcmp(&reply.payload[6u + AK_PROTO_PREFLIGHT_NAME_MAX + 2u],
                          "short", 5u) == 0);

        /* A line with no sentence at all. Every line this firmware builds has
         * one, but the wire must not hand a client a length it cannot trust. */
        fake_lines[0].name = "empty";
        fake_lines[0].detail = "";
        exchange_preflight(0u, 0u, &reply);
        expect("a line with an empty sentence answers with a zero length rather "
               "than an absent field",
               reply.valid && reply.payload[10] == 0u && reply.payload[11] == 0u &&
                   reply.payload[12] == 0u && reply.length == 13u);
    }

    /* And every page of a full checklist fits, at the largest name the field
     * allows and the longest sentence this record can hold. The arithmetic the
     * bound exists to make true rather than to assert. */
    {
        static char detail[AK_PROTO_PREFLIGHT_DETAIL_MAX + 1u];
        for (unsigned i = 0; i < AK_PROTO_PREFLIGHT_DETAIL_MAX; i++) {
            detail[i] = 'x';
        }
        detail[AK_PROTO_PREFLIGHT_DETAIL_MAX] = '\0';

        for (unsigned i = 0; i < fake_lines_count; i++) {
            fake_lines[i].name = "a name far longer than the field holds";
            fake_lines[i].detail = detail;
        }
        int fits = 1;
        for (unsigned offset = 0; offset <= AK_PROTO_PREFLIGHT_DETAIL_MAX;
             offset += 16u) {
            exchange_preflight(0u, offset, &reply);
            if (!reply.valid || reply.length > AK_PROTO_MAX_PAYLOAD) {
                fits = 0;
            }
        }
        expect("the longest line this record can hold still pages inside a frame",
               fits);

        memset(fake_lines, 0, sizeof fake_lines);
    }

    io.preflight = 0;
}

/*
 * The mission, and the two things worth holding about it.
 *
 * The first is that every reply carries the whole state - the same shape for a
 * read and for each of the four verbs - so a client that has just sent `start`
 * is told what the board now holds rather than what it asked for. The second is
 * the split between `requested` and `active`: the console's start sets a
 * request and the flight loop starts the mission later, so a reply that carried
 * only one of the two would either deny a start that succeeded or claim a
 * mission that is not flying.
 *
 * The refusals are the board's and the dispatch does not invent any of its own,
 * which is why the fake below answers whatever it is told to and the test
 * checks that the refusal came through with the state beside it.
 */
static ak_proto_mission_t fake_mission_state;
static int                fake_mission_answer;
static unsigned           fake_mission_calls;
static uint8_t            fake_mission_seen_op;

static int fake_mission(void *ctx, uint8_t op, ak_proto_mission_t *out)
{
    (void)ctx;
    fake_mission_calls++;
    fake_mission_seen_op = op;
    *out = fake_mission_state;
    return fake_mission_answer;
}

static int exchange_mission(uint8_t op, parsed_t *reply)
{
    uint8_t args[1];
    uint8_t request[16];

    args[0] = op;
    return exchange(request, build_request(request, AK_PROTO_CMD_MISSION, args, 1u),
                    reply, 1000);
}

static int exchange_mission_bare(parsed_t *reply)
{
    uint8_t request[16];

    return exchange(request, build_request(request, AK_PROTO_CMD_MISSION, 0, 0u),
                    reply, 1000);
}

static void test_mission(void)
{
    parsed_t reply;

    memset(&fake_mission_state, 0, sizeof fake_mission_state);
    fake_mission_state.index = AK_PROTO_MISSION_NO_INDEX;
    fake_mission_answer = AK_PROTO_MISSION_OK;
    fake_mission_calls = 0u;
    fake_mission_seen_op = 0xFFu;

    /* A build with no navigator, and a list with no waypoints in it: two
     * different facts, and the two answers are what keeps a client from
     * printing "0 waypoints" about a board that has no mission support at all
     * - the same split PREFLIGHT's NONE makes. */
    io.mission = 0;
    exchange_mission(AK_PROTO_MISSION_STATUS, &reply);
    expect("a board with no navigator says so rather than sending an empty "
           "mission",
           reply.valid && reply.length == 17u &&
               reply.payload[0] == AK_PROTO_MISSION_NO_NAV);

    io.mission = fake_mission;

    fake_mission_answer = AK_PROTO_MISSION_NO_WAYPOINTS;
    exchange_mission(AK_PROTO_MISSION_START, &reply);
    expect("and an empty list is a different answer from a missing navigator",
           reply.payload[0] == AK_PROTO_MISSION_NO_WAYPOINTS);
    expect("and the refusal still carries the state, so a client can say why "
           "in the board's own terms",
           reply.length == 17u && reply.payload[4] == 0u &&
               reply.payload[5] == AK_PROTO_MISSION_NO_INDEX);
    expect("and the verb the client asked for is echoed back",
           reply.payload[1] == AK_PROTO_MISSION_START &&
               fake_mission_seen_op == AK_PROTO_MISSION_START);

    /* A truncated frame, and a verb that does not exist: both refused before
     * the board is asked anything, so neither can reach a verb that acts. */
    fake_mission_calls = 0u;
    exchange_mission_bare(&reply);
    expect("a request that named no verb is refused rather than defaulted",
           reply.valid && reply.payload[0] == AK_PROTO_MISSION_NO_VERB &&
               reply.payload[1] == 0xFFu && fake_mission_calls == 0u);

    exchange_mission((uint8_t)(AK_PROTO_MISSION_HOME_CLEAR + 1u), &reply);
    expect("and so is one that named a verb this firmware does not have",
           reply.payload[0] == AK_PROTO_MISSION_NO_VERB && fake_mission_calls == 0u);

    /* The real shape: every field at its own offset, with an active mission so
     * that nothing is at its zero value and a field written twice or skipped
     * moves everything after it. */
    fake_mission_answer = AK_PROTO_MISSION_OK;
    fake_mission_state.active = 1u;
    fake_mission_state.requested = 1u;
    fake_mission_state.count = 3u;
    fake_mission_state.index = 1u;
    fake_mission_state.channel = 7u;
    fake_mission_state.reached = 0x1234u;
    fake_mission_state.started = 0x2345u;
    fake_mission_state.cancelled = 0x3456u;
    fake_mission_state.hold_alt_mm = -123456;

    exchange_mission(AK_PROTO_MISSION_STATUS, &reply);
    expect("the status reply is answered with the mission the board holds",
           reply.valid && reply.length == 17u &&
               reply.payload[0] == AK_PROTO_MISSION_OK &&
               reply.payload[1] == AK_PROTO_MISSION_STATUS);
    expect("and every field is at its own offset",
           reply.payload[2] == 1u && reply.payload[3] == 1u &&
               reply.payload[4] == 3u && reply.payload[5] == 1u &&
               reply.payload[6] == 7u);
    expect("and the three counters are little-endian where they were put",
           reply.payload[7] == 0x34u && reply.payload[8] == 0x12u &&
               reply.payload[9] == 0x45u && reply.payload[10] == 0x23u &&
               reply.payload[11] == 0x56u && reply.payload[12] == 0x34u);
    expect("and the held altitude is signed and four bytes wide",
           reply.payload[13] == 0xC0u && reply.payload[14] == 0x1Du &&
               reply.payload[15] == 0xFEu && reply.payload[16] == 0xFFu);

    /* The two facts the whole shape exists for. A mission that has been asked
     * for and is not yet flying is the ordinary state between `start` and the
     * flight loop's next pass, and it must not read as either of the two
     * extremes. */
    fake_mission_state.active = 0u;
    fake_mission_state.requested = 1u;
    fake_mission_state.index = AK_PROTO_MISSION_NO_INDEX;
    exchange_mission(AK_PROTO_MISSION_STATUS, &reply);
    expect("a mission that has been asked for and is not flying yet says "
           "exactly that",
           reply.payload[2] == 0u && reply.payload[3] == 1u &&
               reply.payload[5] == AK_PROTO_MISSION_NO_INDEX);

    fake_mission_state.active = 1u;
    fake_mission_state.requested = 0u;
    fake_mission_state.index = 0u;
    exchange_mission(AK_PROTO_MISSION_STATUS, &reply);
    expect("and flying waypoint zero is not the same as flying no waypoint",
           reply.payload[2] == 1u && reply.payload[5] == 0u &&
               reply.payload[5] != AK_PROTO_MISSION_NO_INDEX);

    /* Every verb answers with the same seventeen bytes, which is what makes the
     * reply a state rather than an acknowledgement. */
    fake_mission_state.active = 0u;
    fake_mission_state.index = AK_PROTO_MISSION_NO_INDEX;
    for (uint8_t op = AK_PROTO_MISSION_STATUS; op <= AK_PROTO_MISSION_HOME_CLEAR;
         op++) {
        exchange_mission(op, &reply);
        expect("every verb answers with the whole state inside one frame",
               reply.valid && reply.length == 17u &&
                   reply.length <= AK_PROTO_MAX_PAYLOAD && reply.payload[1] == op);
    }

    io.mission = 0;
}

/* ---- PERF ---- */

/* The two little-endian reads the PERF checks make, by offset into the reply.
 * Named rather than inlined so that a check reads as "the field at 19 is the
 * period maximum" instead of as four shifts and an or. */
static unsigned le16(const uint8_t *p, unsigned at)
{
    return (unsigned)p[at] | ((unsigned)p[at + 1] << 8);
}

static unsigned long le32(const uint8_t *p, unsigned at)
{
    return (unsigned long)le16(p, at) | ((unsigned long)le16(p, at + 2) << 16);
}

static ak_proto_perf_t fake_perf_window;
static int             fake_perf_answer;
static unsigned        fake_perf_calls;

static int fake_perf(void *ctx, ak_proto_perf_t *out)
{
    (void)ctx;
    fake_perf_calls++;
    *out = fake_perf_window;
    return fake_perf_answer;
}

static int exchange_perf(parsed_t *reply)
{
    uint8_t request[16];

    return exchange(request, build_request(request, AK_PROTO_CMD_PERF, 0, 0u),
                    reply, 1000);
}

static void test_proto_perf(void)
{
    parsed_t reply;

    /* The wire's section list is a copy of the profiler's, not an include of
     * it, because ak_proto.h is the wire's description and ak_perf.h is an
     * implementation of it. This is the check that keeps the copy honest: a
     * section added to the profiler and forgotten here is a failing build
     * rather than a reply that is one field short, and a reply one field short
     * is read at the wrong offsets from that point on. */
    expect("the wire carries exactly the sections the profiler names",
           AK_PROTO_PERF_SECTIONS == AK_PERF_NAMED_SECTIONS);

    memset(&fake_perf_window, 0, sizeof fake_perf_window);
    fake_perf_answer = 0;
    fake_perf_calls = 0u;

    /* A build with no profiler in it. The reply is the full fixed length
     * anyway, because a client's offsets do not change with the status byte -
     * but every number in it is zero and the status says not to read them. */
    io.perf = 0;
    exchange_perf(&reply);
    expect("a board with no profiler says so rather than sending a window of "
           "zeros",
           reply.valid && reply.length == 59u &&
               reply.payload[0] == AK_PROTO_PERF_NONE);

    io.perf = fake_perf;

    /* And a callback that answers "nothing to measure" is the same answer, not
     * a distinct one. The two are different in the firmware - one is a build
     * without a profiler, the other a profiler that has not been started - and
     * they are the same sentence to a client: there is no window to read. */
    exchange_perf(&reply);
    expect("and a profiler that has not been started is the same answer, so a "
           "client has one case and not two",
           reply.payload[0] == AK_PROTO_PERF_NONE && fake_perf_calls == 1u);

    /* A real window. Every field is filled with a distinct value so that a
     * field read from the wrong offset shows up as a wrong number rather than
     * as another zero. */
    fake_perf_answer = 1;
    fake_perf_window.loops = 1000u;
    fake_perf_window.samples = 998u;   /* two periods the port could not time */
    fake_perf_window.nominal_us = 1000u;
    fake_perf_window.period_last_us = 1004u;
    fake_perf_window.period_min_us = 997u;
    fake_perf_window.period_max_us = 1400u;
    fake_perf_window.late = 3u;
    fake_perf_window.jitter_p50_us = 4u;
    fake_perf_window.jitter_p99_us = 33u;
    fake_perf_window.jitter_max_us = 250u;
    fake_perf_window.jitter_over = 1u;
    for (unsigned i = 0u; i < AK_PROTO_PERF_SECTIONS; i++) {
        fake_perf_window.section_avg_us_x10[i] = (uint16_t)(100u + i * 7u);
        fake_perf_window.section_max_us[i] = (uint16_t)(50u + i * 11u);
    }
    fake_perf_window.load_permille = 123u;

    exchange_perf(&reply);
    expect("a started profiler answers OK with the whole window inside one "
           "frame",
           reply.valid && reply.length == 59u &&
               reply.length <= AK_PROTO_MAX_PAYLOAD &&
               reply.payload[0] == AK_PROTO_PERF_OK);

    /* The field offsets, written out rather than walked with a running index,
     * so this is a check of the wire order the firmware writes rather than of
     * a decoder that could be wrong the same way. The whole layout is 59 bytes:
     * status(1) loops(4) samples(4) nominal(2) last(4) min(4) max(4) late(4)
     * p50(2) p99(2) jmax(2) over(4) avg[5](10) smax[5](10) load(2). */
    expect("the window arrives in the order the struct states it",
           le32(reply.payload, 1) == 1000u &&
               le32(reply.payload, 5) == 998u &&
               le16(reply.payload, 9) == 1000u &&
               le32(reply.payload, 11) == 1004u &&
               le32(reply.payload, 15) == 997u &&
               le32(reply.payload, 19) == 1400u);

    /* `loops` and `samples` are two fields and not one, which is the reason
     * both are on the wire: a port that cannot time a period still counts it
     * closing, and a client that divided the timed figures by the wrong count
     * would fabricate a plausible number. */
    expect("and the periods it counted and the periods it could time are "
           "carried separately rather than folded into one count",
           le32(reply.payload, 1) != le32(reply.payload, 5));

    expect("the late count is a 32-bit field",
           le32(reply.payload, 23) == 3u);
    expect("and the jitter is three 16-bit figures and a 32-bit overflow "
           "count, because the histogram clips at its last bin and the count "
           "of what went past it is not a value to clip",
           le16(reply.payload, 27) == 4u && le16(reply.payload, 29) == 33u &&
               le16(reply.payload, 31) == 250u &&
               le32(reply.payload, 33) == 1u);

    {
        int ok = 1;

        for (unsigned i = 0u; i < AK_PROTO_PERF_SECTIONS; i++) {
            if (le16(reply.payload, 37u + i * 2u) != 100u + i * 7u) {
                ok = 0;
            }
        }
        expect("the per-section averages are in tenths of a microsecond, "
               "which is the one place this reply changes units", ok);

        ok = 1;
        for (unsigned i = 0u; i < AK_PROTO_PERF_SECTIONS; i++) {
            if (le16(reply.payload, 47u + i * 2u) != 50u + i * 11u) {
                ok = 0;
            }
        }
        expect("and the maxima follow them whole-microsecond, matching the "
               "console's own number", ok);
    }
    expect("and the load is in per-mille of the nominal slot",
           le16(reply.payload, 57) == 123u);

    /* A window whose numbers are at the top of every field, to show the
     * widest reply is still one frame: 59 bytes against a 96-byte payload. */
    for (unsigned i = 0u; i < AK_PROTO_PERF_SECTIONS; i++) {
        fake_perf_window.section_avg_us_x10[i] = 0xFFFFu;
        fake_perf_window.section_max_us[i] = 0xFFFFu;
    }
    fake_perf_window.loops = 0xFFFFFFFFu;
    fake_perf_window.jitter_over = 0xFFFFFFFFu;
    fake_perf_window.period_max_us = 0xFFFFFFFFu;
    exchange_perf(&reply);
    expect("and a window with every field saturated is still one frame, so "
           "the reply's size does not depend on what it reports",
           reply.valid && reply.length == 59u);

    io.perf = 0;
}

/* ---- MOTOR_TELEMETRY ---- */

/* The reply is one status byte and stops when there is no telemetry path, and a
 * header plus fixed-size entries when there is. Both are asserted here against
 * the offsets ak_proto.h states, written out rather than walked with a running
 * index, so this is a check of the wire order the firmware writes rather than
 * of a decoder that could be wrong the same way. */
#define MOTOR_ENTRY_BYTES 19u

static ak_proto_motor_telemetry_t fake_motor_telemetry;
static int                        fake_motor_answer;
static unsigned                   fake_motor_calls;

static int fake_motor_telemetry_fn(void *ctx, ak_proto_motor_telemetry_t *out)
{
    (void)ctx;
    fake_motor_calls++;
    *out = fake_motor_telemetry;
    return fake_motor_answer;
}

static int exchange_motors(parsed_t *reply)
{
    uint8_t request[16];

    return exchange(request,
                    build_request(request, AK_PROTO_CMD_MOTOR_TELEMETRY, 0, 0u),
                    reply, 1000);
}

static void test_motor_telemetry(void)
{
    parsed_t reply;

    /* The wire's bound on the motor count is a copy of nothing: AK_MAX_MOTORS is
     * the flight core's number and this one is the wire's. They are equal today
     * and this records that - a board that grew a motor would have to decide
     * what a reply does about it, and the check is what makes that a decision
     * rather than a truncated list nobody noticed. */
    expect("the wire carries at most as many motors as the flight core has",
           AK_PROTO_MOTOR_MAX <= AK_MAX_MOTORS);

    memset(&fake_motor_telemetry, 0, sizeof fake_motor_telemetry);
    fake_motor_answer = 0;
    fake_motor_calls = 0u;

    /* A build with no way to hear an ESC. One byte and no more - the same
     * refusal RC_CHANNELS makes about a missing receiver port, and for the same
     * reason: a header and four entries of zeros would read as four stopped
     * motors, which is a claim about hardware this board does not have. */
    io.motor_telemetry = 0;
    exchange_motors(&reply);
    expect("a board with no telemetry path answers one byte and stops, rather "
           "than a frame of zeros that reads as four stopped motors",
           reply.valid && reply.length == 1u &&
               reply.payload[0] == AK_PROTO_MOTOR_NONE);

    io.motor_telemetry = fake_motor_telemetry_fn;

    /* A callback that declines is the same answer, deliberately: the difference
     * between a build with no callback and one whose callback always says no is
     * a build-time fact, and HELLO's capability word is where a client reads it
     * - not the reply to this opcode. */
    exchange_motors(&reply);
    expect("and a callback that says no is the same one byte, so a client has "
           "one case and not two",
           reply.valid && reply.length == 1u &&
               reply.payload[0] == AK_PROTO_MOTOR_NONE &&
               fake_motor_calls == 1u);

    /* A board with the path that has heard nothing yet. This is the middle
     * answer and the one a screen is most likely to get wrong: four motors,
     * none reporting, which is neither "no telemetry path" nor "four motors
     * stopped". */
    fake_motor_answer = 1;
    fake_motor_telemetry.count = 2u;
    fake_motor_telemetry.poles = 0u;
    exchange_motors(&reply);
    expect("a board with the path and nothing heard yet says so per motor "
           "rather than per board",
           reply.valid && reply.length == 3u + 2u * MOTOR_ENTRY_BYTES &&
               reply.payload[0] == AK_PROTO_MOTOR_OK &&
               reply.payload[1] == 2u && reply.payload[2] == 0u &&
               reply.payload[3] == 0u);

    /* A real reading. Every field gets a distinct value so that one read from
     * the wrong offset shows up as a wrong number rather than as another zero,
     * and the two motors differ so a reply that repeated the first entry four
     * times fails here. */
    fake_motor_telemetry.poles = 14u;
    fake_motor_telemetry.motor[0].flags = AK_PROTO_MOTOR_FLAG_MEASURED |
                                          AK_PROTO_MOTOR_FLAG_RPM |
                                          AK_PROTO_MOTOR_FLAG_TEMPERATURE |
                                          AK_PROTO_MOTOR_FLAG_VOLTAGE |
                                          AK_PROTO_MOTOR_FLAG_CURRENT;
    fake_motor_telemetry.motor[0].erpm = 123456u;
    fake_motor_telemetry.motor[0].rpm = 17637u;
    fake_motor_telemetry.motor[0].temperature = 41u;
    fake_motor_telemetry.motor[0].max_temperature = 63u;
    fake_motor_telemetry.motor[0].millivolts = 15800u;
    fake_motor_telemetry.motor[0].milliamps = 2100u;
    fake_motor_telemetry.motor[0].packets = 900u;
    fake_motor_telemetry.motor[0].invalid = 3u;
    /* The second motor is measured and stopping: eRPM zero *with* the flag set,
     * which is the one case of the three that is a reading. */
    fake_motor_telemetry.motor[1].flags = AK_PROTO_MOTOR_FLAG_MEASURED |
                                          AK_PROTO_MOTOR_FLAG_RPM;
    fake_motor_telemetry.motor[1].erpm = 0u;
    fake_motor_telemetry.motor[1].rpm = 0u;
    fake_motor_telemetry.motor[1].packets = 750u;
    fake_motor_telemetry.motor[1].invalid = 0u;

    exchange_motors(&reply);
    expect("a board with the path answers OK inside one frame",
           reply.valid && reply.payload[0] == AK_PROTO_MOTOR_OK &&
               reply.length == 3u + 2u * MOTOR_ENTRY_BYTES &&
               reply.length <= AK_PROTO_MAX_PAYLOAD);

    /* The layout, by offset: status(1) count(1) poles(1), then per entry
     * flags(1) erpm(4) rpm(4) temp(1) maxtemp(1) mv(2) ma(2) packets(2)
     * invalid(2). */
    expect("the count and the pole count lead the body, so a client knows what "
           "an rpm below was divided by",
           reply.payload[1] == 2u && reply.payload[2] == 14u);
    expect("and the first motor's every field arrives where the struct says",
           reply.payload[3] == fake_motor_telemetry.motor[0].flags &&
               le32(reply.payload, 4) == 123456u &&
               le32(reply.payload, 8) == 17637u &&
               reply.payload[12] == 41u && reply.payload[13] == 63u &&
               le16(reply.payload, 14) == 15800u &&
               le16(reply.payload, 16) == 2100u &&
               le16(reply.payload, 18) == 900u &&
               le16(reply.payload, 20) == 3u);

    expect("and the second motor's, at the stride the first one set",
           reply.payload[22] ==
               (uint8_t)(AK_PROTO_MOTOR_FLAG_MEASURED |
                         AK_PROTO_MOTOR_FLAG_RPM) &&
               le32(reply.payload, 23) == 0u &&
               le16(reply.payload, 37) == 750u);

    /* The measured flag is the whole of how "stopped" is told from "not
     * heard": both carry an eRPM of zero and nothing else on the wire differs,
     * so a screen that ignored the flag would report the second as the first. */
    expect("a motor measured at zero carries an eRPM of zero and the flag "
           "saying it was measured, which is the only thing telling it from a "
           "motor nobody has heard",
           (reply.payload[22] & AK_PROTO_MOTOR_FLAG_MEASURED) != 0u &&
               le32(reply.payload, 23) == 0u &&
               (reply.payload[3] & AK_PROTO_MOTOR_FLAG_MEASURED) != 0u &&
               le32(reply.payload, 4) != 0u);

    /* A board that was never told the pole count sends the eRPM it measured and
     * does not send an rpm. This is the state of every board in this tree. */
    fake_motor_telemetry.poles = 0u;
    fake_motor_telemetry.motor[0].flags =
        (uint8_t)(fake_motor_telemetry.motor[0].flags &
                  ~(unsigned)AK_PROTO_MOTOR_FLAG_RPM);
    exchange_motors(&reply);
    expect("a board with no pole count leaves the rpm flag clear rather than "
           "dividing by a guess",
           reply.payload[2] == 0u &&
               (reply.payload[3] & AK_PROTO_MOTOR_FLAG_RPM) == 0u &&
               (reply.payload[3] & AK_PROTO_MOTOR_FLAG_MEASURED) != 0u);

    /* The widest reply the wire allows: four motors, every field saturated.
     * This is the check that the entry size and AK_PROTO_MOTOR_MAX fit the
     * payload - a fifth motor would not, and a client reading a clamped list
     * would be shown four motors on an aircraft with five. */
    fake_motor_telemetry.poles = 255u;
    fake_motor_telemetry.count = (uint8_t)AK_PROTO_MOTOR_MAX;
    for (unsigned i = 0u; i < AK_PROTO_MOTOR_MAX; i++) {
        fake_motor_telemetry.motor[i].flags = 0x1Fu;
        fake_motor_telemetry.motor[i].erpm = 0xFFFFFFFFu;
        fake_motor_telemetry.motor[i].rpm = 0xFFFFFFFFu;
        fake_motor_telemetry.motor[i].temperature = 0xFFu;
        fake_motor_telemetry.motor[i].max_temperature = 0xFFu;
        fake_motor_telemetry.motor[i].millivolts = 0xFFFFu;
        fake_motor_telemetry.motor[i].milliamps = 0xFFFFu;
        fake_motor_telemetry.motor[i].packets = 0xFFFFu;
        fake_motor_telemetry.motor[i].invalid = 0xFFFFu;
    }
    exchange_motors(&reply);
    expect("and the widest reply the wire allows is still one frame, so the "
           "count the firmware clamps to is a count that fits",
           reply.valid && reply.length == 3u + AK_PROTO_MOTOR_MAX *
                                                  MOTOR_ENTRY_BYTES &&
               reply.length <= AK_PROTO_MAX_PAYLOAD);

    io.motor_telemetry = 0;
    memset(&fake_motor_telemetry, 0, sizeof fake_motor_telemetry);
}

void test_protocol(void)
{
    test_parser_initialisation();
    test_hello();
    test_hello_capability_word();
    test_parameters();
    test_write_gate();
    test_param_default();
    test_no_gate_without_a_board();
    test_rc_channels();
    test_sensor_info();
    test_sensor_names_fit();
    test_output_info();
    test_output_test();
    test_calibrate();
    test_status();
    test_log();
    test_log_sources();
    test_log_stream();
    test_telemetry();
    test_parameter_metadata();
    test_metadata_page_that_cannot_fit();
    test_metadata_across_every_frame_size();
    test_parameter_help();
    test_preflight();
    test_mission();
    test_proto_perf();
    test_motor_telemetry();
    test_bad_frames();
    test_console_link();
}
