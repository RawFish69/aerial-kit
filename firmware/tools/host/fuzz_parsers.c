/*
 * The parsers, under bytes nobody sent them.
 *
 * Every parser in this firmware eats a wire that somebody else is in charge
 * of: CRSF and SBUS from the radio, UBX from the GPS module, and the config
 * protocol on the console or the network. The test suite feeds them *frames* -
 * built from the wire description, plus the handful of malformed cases
 * somebody thought of. What it has never done is throw random bytes at them,
 * which is where an index computed from a length field, a state that is never
 * left, or a buffer with no bound shows up.
 *
 * Two things are checked, over a fixed seed so that a failure can be re-run:
 *
 *   1. **Nothing crashes.** Under `-fsanitize=address,undefined` (which is how
 *      `make sanitize` runs it) any out-of-bounds index, overflow or
 *      uninitialised read stops the run and names the iteration.
 *   2. **Garbage does not wedge a parser.** After any amount of random input, a
 *      *valid* frame must still decode. That is the property a flight needs: a
 *      radio that has been shouting noise for ten seconds has to be usable
 *      again the moment it starts making sense, and a parser left waiting for a
 *      length that never arrives is a link that stays dead until the aircraft
 *      is power cycled. This repository has that bug's shape written down
 *      already (the CRSF gap timer), which is the reason it is checked rather
 *      than assumed.
 *
 * What it is not: coverage-guided, or a proof. It is a fixed seed and a lot of
 * bytes, and the honest reading of a green run is "nothing this seed found".
 * `--seed` and `--iterations` move it, and the numbers printed at the end are
 * what it actually did.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ak_crsf.h"
#include "ak_crsf_tunnel.h"
#include "ak_gps.h"
#include "ak_params.h"
#include "ak_proto.h"
#include "ak_rc.h"
#include "ak_sbus.h"

#define MAX_GARBAGE 1024u

static uint32_t rng_state;
static unsigned failures;
static unsigned long long bytes_fed;
static unsigned decoded;

/* Deterministic, because the point is that a failure can be re-run rather than
 * that the bytes are unpredictable. xorshift32, one call per byte. */
static uint32_t rng(void)
{
    uint32_t x = rng_state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static void check(int ok, const char *what, unsigned iteration)
{
    if (ok) {
        return;
    }
    printf("fuzz: FAIL %s (iteration %u, rng 0x%08x)\n", what, iteration,
           rng_state);
    failures++;
}

/* Damage a valid frame the way a link does: flip a few bits, and cut it short
 * at a random byte. Returns the (possibly shorter) length. Pure noise reaches
 * a parser's length checks and its sync search, but rarely its state machine;
 * a frame that is *nearly* right reaches all three. */
static unsigned damage(uint8_t *frame, unsigned len)
{
    unsigned flips = 1u + rng() % 3u;

    for (unsigned f = 0; f < flips; f++) {
        unsigned at = rng() % len;
        frame[at] ^= (uint8_t)(1u << (rng() % 8u));
    }
    return rng() % (len + 1u);
}

/* --- frames that are valid on their own terms ---------------------------- */

/* CRSF: [address][len][type][payload 22][crc], sixteen 11-bit channels packed
 * little-endian. Built here from the wire description, so a frame this
 * function calls valid is valid independently of the parser. */
static unsigned crsf_frame(uint8_t *frame, uint16_t base)
{
    frame[0] = 0xC8;
    frame[1] = 2u + 22u;
    frame[2] = AK_CRSF_TYPE_RC_CHANNELS;
    memset(&frame[3], 0, 22);
    for (unsigned n = 0; n < AK_CRSF_CHANNELS; n++) {
        unsigned bit = n * 11u;
        uint32_t value = (uint32_t)((base + n * 37u) & 0x7FFu);
        for (unsigned b = 0; b < 11u; b++) {
            if ((value >> b) & 1u) {
                frame[3 + (bit + b) / 8u] |=
                    (uint8_t)(1u << ((bit + b) % 8u));
            }
        }
    }
    frame[25] = ak_crsf_crc8(&frame[2], 23);
    return 26u;
}

/* SBUS: [0x0F][22 bytes of channels][flags][0x00], channels packed the same
 * way, and a live frame is one with no failsafe bit in the flags. */
static unsigned sbus_frame(uint8_t *frame, uint16_t base)
{
    frame[0] = 0x0F;
    memset(&frame[1], 0, 22);
    for (unsigned n = 0; n < AK_SBUS_CHANNELS; n++) {
        unsigned bit = n * 11u;
        uint32_t value = (uint32_t)((base + n * 41u) & 0x7FFu);
        for (unsigned b = 0; b < 11u; b++) {
            if ((value >> b) & 1u) {
                frame[1 + (bit + b) / 8u] |=
                    (uint8_t)(1u << ((bit + b) % 8u));
            }
        }
    }
    frame[23] = 0x00; /* no failsafe, no frame-lost */
    frame[24] = 0x00;
    return 25u;
}

/* UBX NAV-PVT, with the checksum the module would send: a fix the flight core
 * can use, so "it decoded" is a fact about a real message. */
static void put_i32(uint8_t *at, int32_t value)
{
    uint32_t v = (uint32_t)value;

    at[0] = (uint8_t)(v & 0xFFu);
    at[1] = (uint8_t)((v >> 8) & 0xFFu);
    at[2] = (uint8_t)((v >> 16) & 0xFFu);
    at[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static unsigned pvt_frame(uint8_t *frame)
{
    uint8_t a = 0;
    uint8_t b = 0;

    /* The field offsets the header exports, from the u-blox description: a
     * frame built from them is independent of the parser that reads it. */
    uint8_t *payload = &frame[6];

    memset(payload, 0, AK_GPS_UBX_NAV_PVT_LENGTH);
    payload[AK_GPS_PVT_FIX_TYPE] = AK_GPS_FIX_3D;
    payload[AK_GPS_PVT_FLAGS] = 0x01; /* gnssFixOK */
    payload[AK_GPS_PVT_SATELLITES] = 10u;
    put_i32(&payload[AK_GPS_PVT_LAT], 521234567);
    put_i32(&payload[AK_GPS_PVT_LON], 49876543);

    frame[0] = 0xB5;
    frame[1] = 0x62;
    frame[2] = 0x01;
    frame[3] = 0x07;
    frame[4] = (uint8_t)(AK_GPS_UBX_NAV_PVT_LENGTH & 0xFF);
    frame[5] = (uint8_t)(AK_GPS_UBX_NAV_PVT_LENGTH >> 8);
    ak_gps_ubx_checksum(&frame[2], (uint16_t)(4u + AK_GPS_UBX_NAV_PVT_LENGTH),
                        &a, &b);
    frame[6 + AK_GPS_UBX_NAV_PVT_LENGTH] = a;
    frame[7 + AK_GPS_UBX_NAV_PVT_LENGTH] = b;
    return 8u + AK_GPS_UBX_NAV_PVT_LENGTH;
}

/* The protocol's request frame: AA 55 version command length payload crc16,
 * the crc over everything after the sync pair. */
static unsigned proto_frame(uint8_t *frame, uint8_t command)
{
    uint16_t crc;

    frame[0] = AK_PROTO_SYNC1;
    frame[1] = AK_PROTO_SYNC2;
    frame[2] = AK_PROTO_VERSION;
    frame[3] = command;
    frame[4] = 0u;
    crc = ak_proto_crc16(&frame[2], 3u);
    frame[5] = (uint8_t)(crc & 0xFFu);
    frame[6] = (uint8_t)(crc >> 8);
    return 7u;
}

/* A frame that is *valid*: right sync, version and CRC, any command, any
 * payload. Random bytes almost never carry a valid CRC, so without this the
 * handlers behind the parser - PARAM_*, LOG_*, everything but the STATUS
 * frame built above - were never reached by the fuzzer at all. */
static unsigned proto_valid_frame(uint8_t *frame, uint8_t command,
                                  const uint8_t *payload, unsigned length)
{
    uint16_t crc;

    frame[0] = AK_PROTO_SYNC1;
    frame[1] = AK_PROTO_SYNC2;
    frame[2] = AK_PROTO_VERSION;
    frame[3] = command;
    frame[4] = (uint8_t)length;
    for (unsigned i = 0; i < length; i++) {
        frame[5u + i] = payload[i];
    }
    crc = ak_proto_crc16(&frame[2], 3u + length);
    frame[5u + length] = (uint8_t)(crc & 0xFFu);
    frame[6u + length] = (uint8_t)(crc >> 8);
    return 7u + length;
}

/* --- the driver's side of the protocol ----------------------------------- */

static ak_params_t params;
static unsigned saves;

static void io_status(void *ctx, ak_proto_status_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof *out);
    out->flight_state = 1u;
}

static int io_save(void *ctx)
{
    (void)ctx;
    saves++;
    return 0;
}

static int32_t io_log_count(void *ctx, uint8_t source)
{
    (void)ctx;
    (void)source;
    return 0; /* a device with an empty fast log and no others */
}

static unsigned io_log_record(void *ctx, uint8_t source, uint16_t index,
                              uint8_t *out, unsigned capacity)
{
    (void)ctx;
    (void)source;
    (void)index;
    (void)out;
    (void)capacity;
    return 0u;
}

static unsigned tunnel_replies;
static uint8_t tunnel_last_frame[AK_CRSF_MAX_FRAME];
static unsigned tunnel_last_len;

static void tunnel_send(void *ctx, const uint8_t *frame, unsigned length)
{
    (void)ctx;
    tunnel_replies++;
    if (length <= sizeof tunnel_last_frame) {
        memcpy(tunnel_last_frame, frame, length);
        tunnel_last_len = length;
    }
}

static unsigned proto_valid_raw(uint8_t *frame, uint8_t version, uint8_t command,
                                const uint8_t *payload, unsigned length)
{
    uint16_t crc;

    frame[0] = AK_PROTO_SYNC1;
    frame[1] = AK_PROTO_SYNC2;
    frame[2] = version;
    frame[3] = command;
    frame[4] = (uint8_t)length;
    for (unsigned i = 0; i < length; i++) {
        frame[5u + i] = payload[i];
    }
    crc = ak_proto_crc16(&frame[2], 3u + length);
    frame[5u + length] = (uint8_t)(crc & 0xFFu);
    frame[6u + length] = (uint8_t)(crc >> 8);
    return 7u + length;
}

static unsigned crsf_link_stats_frame(uint8_t *frame)
{
    frame[0] = 0xC8;
    frame[1] = 2u + AK_CRSF_LINK_STATS_BYTES;
    frame[2] = AK_CRSF_TYPE_LINK_STATISTICS;
    for (unsigned i = 0; i < AK_CRSF_LINK_STATS_BYTES; i++) {
        frame[3u + i] = (uint8_t)(i + 1u);
    }
    frame[3u + AK_CRSF_LINK_STATS_BYTES] =
        ak_crsf_crc8(&frame[2], 1u + AK_CRSF_LINK_STATS_BYTES);
    return 4u + AK_CRSF_LINK_STATS_BYTES;
}

static unsigned crsf_msp_request(uint8_t *frame, const uint8_t *segment,
                                 unsigned seg_len)
{
    unsigned total = 13u + seg_len;
    frame[0] = 0xC8u;
    frame[1] = (uint8_t)(total - 2u);
    frame[2] = AK_CRSF_TYPE_MSP_REQUEST;
    frame[3] = 0xC8u;
    frame[4] = 0xEAu;
    frame[5] = 0x50u;
    frame[6] = 0u;
    frame[7] = AK_CRSF_TUNNEL_MSP_FUNCTION;
    frame[8] = 0u;
    frame[9] = (uint8_t)seg_len;
    frame[10] = 0u;
    if (seg_len > 0u) {
        memcpy(&frame[11], segment, seg_len);
    }
    frame[11u + seg_len] = ak_crsf_crc8(&frame[6], (uint8_t)(seg_len + 5u));
    frame[12u + seg_len] = ak_crsf_crc8(&frame[2], (uint8_t)(total - 3u));
    return total;
}

static unsigned crsf_msp_write(uint8_t *frame, const uint8_t *segment,
                               unsigned seg_len)
{
    unsigned msp_len = 1u + seg_len;
    unsigned total = msp_len + 9u;
    frame[0] = 0xC8u;
    frame[1] = (uint8_t)(total - 2u);
    frame[2] = AK_CRSF_TYPE_MSP_WRITE;
    frame[3] = 0xC8u;
    frame[4] = 0xEAu;
    frame[5] = 0x30u;
    frame[6] = (uint8_t)msp_len;
    frame[7] = AK_CRSF_TUNNEL_MSP_FUNCTION;
    if (seg_len > 0u) {
        memcpy(&frame[8], segment, seg_len);
    }
    frame[8u + seg_len] = ak_crsf_crc8(&frame[6], (uint8_t)(msp_len + 1u));
    frame[9u + seg_len] = ak_crsf_crc8(&frame[2], (uint8_t)(total - 3u));
    return total;
}

static void run_adversarial_vectors(const ak_proto_io_t *io)
{
    static uint8_t frame[300];
    static uint8_t good[128];
    static uint8_t response[AK_PROTO_FRAME_MAX];

    /* 1. CRSF: bogus lengths, every truncation point, gap recovery, link stats
     * isolation, ping handling, and back-to-back valid frames. */
    {
        static const uint8_t bad_lens[] = {0u, 1u, 2u, 3u, 62u, 63u, 64u, 255u};
        unsigned good_len = crsf_frame(good, 992u);
        ak_crsf_t crsf;
        ak_rc_input_t in;

        for (unsigned i = 0; i < sizeof bad_lens; i++) {
            int got = 0;
            ak_crsf_init(&crsf);
            memset(&in, 0, sizeof in);
            (void)ak_crsf_feed(&crsf, 0xC8u, &in, 10u);
            (void)ak_crsf_feed(&crsf, bad_lens[i], &in, 10u);
            for (unsigned j = 0; j < good_len; j++) {
                got |= ak_crsf_feed(&crsf, good[j], &in, 20u + j);
            }
            check(got == 1 && in.channel[0] == 992u,
                  "crsf-adv: recovers after bogus length byte", i);
        }

        for (unsigned cut = 1u; cut < good_len; cut++) {
            int got = 0;
            ak_crsf_init(&crsf);
            memset(&in, 0, sizeof in);
            for (unsigned j = 0; j < cut; j++) {
                (void)ak_crsf_feed(&crsf, good[j], &in, 10u);
            }
            /* Past AK_CRSF_GAP_MS, parser must drop the truncated frame. */
            for (unsigned j = 0; j < good_len; j++) {
                got |= ak_crsf_feed(&crsf, good[j], &in, 10u + AK_CRSF_GAP_MS + 2u);
            }
            check(got == 1 && in.channel[0] == 992u,
                  "crsf-adv: recovers from truncation after gap timeout", cut);
        }

        ak_crsf_init(&crsf);
        memset(&in, 0, sizeof in);
        unsigned ls_len = crsf_link_stats_frame(frame);
        int ls_rc = 0;
        for (unsigned j = 0; j < ls_len; j++) {
            ls_rc |= ak_crsf_feed(&crsf, frame[j], &in, 500u);
        }
        check(ls_rc == 0 && !in.valid && in.last_update_ms == 0u &&
                  crsf.stats_frames == 1u,
              "crsf-adv: link stats never masquerade as RC frame", 0u);

        int b2b = 0;
        for (unsigned k = 0; k < 2u; k++) {
            unsigned len = crsf_frame(frame, (uint16_t)(800u + k * 200u));
            for (unsigned j = 0; j < len; j++) {
                b2b += ak_crsf_feed(&crsf, frame[j], &in, 501u);
            }
        }
        check(b2b == 2 && in.channel[0] == 1000u,
              "crsf-adv: back-to-back valid frames both decode", 0u);
    }

    /* 2. CRSF tunnel: oversized (> AK_CRSF_MAX_FRAME) frames, bad total/seq/
     * flags/conflict duplicates, then valid tunneled STATUS round-trip. */
    {
        ak_proto_t proto;
        ak_crsf_tunnel_t tunnel;
        ak_proto_init(&proto);
        ak_crsf_tunnel_init(&tunnel, &proto, io, tunnel_send, 0);
        tunnel_replies = 0u;

        /* Crafted MSP_REQUEST claiming msp_length=256 (total=269 > 64) must
         * be rejected without uint8 CRC-length wrap or OOB read. */
        memset(frame, 0, sizeof frame);
        frame[0] = 0xC8u;
        frame[1] = 0xFFu;
        frame[2] = AK_CRSF_TYPE_MSP_REQUEST;
        frame[5] = 0x50u;
        frame[7] = AK_CRSF_TUNNEL_MSP_FUNCTION;
        frame[9] = 0x00u;
        frame[10] = 0x01u; /* msp_length = 256 */
        check(ak_crsf_tunnel_feed_frame(&tunnel, frame, 269u, 100u) == 0,
              "tunnel-adv: rejects oversized frame past AK_CRSF_MAX_FRAME", 0u);

        /* total == 0, total > buffer, sequence == 63, bad magic, conflict. */
        uint8_t seg[8];
        seg[0] = AK_CRSF_TUNNEL_MAGIC;
        seg[1] = 1u;
        seg[2] = 0xC0u; /* first + last, seq 0 */
        seg[3] = 0u;
        seg[4] = 0u;    /* total = 0 */
        unsigned flen = crsf_msp_request(frame, seg, 5u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 100u);
        seg[3] = 0xFFu;
        seg[4] = 0xFFu; /* total = 65535 > buffer */
        flen = crsf_msp_request(frame, seg, 5u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 101u);
        seg[2] = 0x3Fu; /* seq = 63 */
        seg[3] = 0u;
        seg[4] = 7u;
        seg[5] = 0xAAu;
        flen = crsf_msp_write(frame, seg, 6u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 102u);
        seg[0] = 0x00u; /* bad magic */
        seg[2] = 0x40u;
        flen = crsf_msp_request(frame, seg, 8u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 103u);

        /* Start valid session then inject conflicting duplicate seq 0 (without
         * the START flag 0x40, since START intentionally begins a retry). */
        seg[0] = AK_CRSF_TUNNEL_MAGIC;
        seg[1] = 9u;
        seg[2] = 0x40u;
        seg[3] = 0u;
        seg[4] = 7u;
        seg[5] = 0xAAu; seg[6] = 0x55u; seg[7] = 0x01u;
        flen = crsf_msp_request(frame, seg, 8u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 104u);
        seg[2] = 0x00u;
        seg[5] = 0x00u;
        flen = crsf_msp_request(frame, seg, 8u);
        (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 105u);
        check(tunnel.errors >= 5u && tunnel_replies == 0u,
              "tunnel-adv: rejects invalid/conflicting segments", tunnel.errors);

        /* Valid multi-segment STATUS request: start with seq 0, then deliver
         * seq 2 and seq 1 out of order (mixing MSP_REQUEST and MSP_WRITE). */
        static const int seq_order[3] = {0, 2, 1};
        unsigned req_len = proto_frame(good, AK_PROTO_CMD_STATUS);
        for (unsigned idx = 0u; idx < 3u; idx++) {
            int s = seq_order[idx];
            unsigned off = (unsigned)s * AK_CRSF_TUNNEL_UPLINK_CHUNK;
            unsigned chunk = req_len - off;
            if (chunk > AK_CRSF_TUNNEL_UPLINK_CHUNK) {
                chunk = AK_CRSF_TUNNEL_UPLINK_CHUNK;
            }
            seg[0] = AK_CRSF_TUNNEL_MAGIC;
            seg[1] = 2u;
            seg[2] = (uint8_t)(s | (s == 0 ? 0x40 : 0) | (s == 2 ? 0x80 : 0));
            seg[3] = (uint8_t)(req_len >> 8);
            seg[4] = (uint8_t)req_len;
            memcpy(&seg[5], &good[off], chunk);
            flen = (s & 1) ? crsf_msp_write(frame, seg, 5u + chunk)
                           : crsf_msp_request(frame, seg, 5u + chunk);
            (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 110u);
        }
        check(tunnel_replies >= 1u && tunnel_last_len <= AK_CRSF_MAX_FRAME,
              "tunnel-adv: recovers and answers out-of-order valid request",
              tunnel_replies);
    }

    /* 3. AKP: overlapping sync, bad lengths & STATE_DRAIN idle check, wrong
     * version, truncation at every byte offset, all commands 0x00..0xFF, and
     * adversarial PARAM_SET payloads (nan/inf/embedded NUL/overlong). */
    {
        ak_proto_t proto;
        unsigned good_len = proto_frame(good, AK_PROTO_CMD_STATUS);

        /* Overlapping sync AA AA 55 and AA 55 AA 55. */
        ak_proto_init(&proto);
        unsigned got = 0u;
        (void)ak_proto_feed(&proto, io, 0xAAu, 10u, response, sizeof response);
        for (unsigned j = 0; j < good_len; j++) {
            got |= ak_proto_feed(&proto, io, good[j], 10u, response,
                                 sizeof response);
        }
        check(got > 0u && response[3] == (AK_PROTO_CMD_STATUS | AK_PROTO_RESPONSE_BIT),
              "proto-adv: decodes after AA AA 55 prefix", 0u);

        ak_proto_init(&proto);
        got = 0u;
        (void)ak_proto_feed(&proto, io, 0xAAu, 10u, response, sizeof response);
        (void)ak_proto_feed(&proto, io, 0x55u, 10u, response, sizeof response);
        for (unsigned j = 0; j < good_len; j++) {
            got |= ak_proto_feed(&proto, io, good[j], 10u, response,
                                 sizeof response);
        }
        /* Wait: after AA 55, the next AA 55 01 05 00 is read as body bytes
         * unless the length byte exceeds max; after gap, next frame works. */
        got = 0u;
        for (unsigned j = 0; j < good_len; j++) {
            got |= ak_proto_feed(&proto, io, good[j], 10u + AK_PROTO_GAP_MS + 5u,
                                 response, sizeof response);
        }
        check(got > 0u, "proto-adv: recovers after false AA 55 prefix on gap", 0u);

        /* Over-length enters STATE_DRAIN (not idle until gap) and resyncs. */
        static const uint8_t over_lens[] = {AK_PROTO_MAX_PAYLOAD + 1u, 0xFEu, 0xFFu};
        for (unsigned i = 0; i < sizeof over_lens; i++) {
            ak_proto_init(&proto);
            (void)ak_proto_feed(&proto, io, AK_PROTO_SYNC1, 10u, response, sizeof response);
            (void)ak_proto_feed(&proto, io, AK_PROTO_SYNC2, 10u, response, sizeof response);
            (void)ak_proto_feed(&proto, io, AK_PROTO_VERSION, 10u, response, sizeof response);
            (void)ak_proto_feed(&proto, io, AK_PROTO_CMD_STATUS, 10u, response, sizeof response);
            (void)ak_proto_feed(&proto, io, over_lens[i], 10u, response, sizeof response);
            check(!ak_proto_idle_at(&proto, 10u) &&
                      ak_proto_idle_at(&proto, 10u + AK_PROTO_GAP_MS + 1u),
                  "proto-adv: over-length enters drain until gap", i);
            got = 0u;
            for (unsigned j = 0; j < good_len; j++) {
                got |= ak_proto_feed(&proto, io, good[j], 11u, response,
                                     sizeof response);
            }
            check(got > 0u, "proto-adv: resyncs immediately inside drain", i);
        }

        /* Every truncation point recovers after gap timeout. */
        for (unsigned cut = 1u; cut < good_len; cut++) {
            ak_proto_init(&proto);
            for (unsigned j = 0; j < cut; j++) {
                (void)ak_proto_feed(&proto, io, good[j], 10u, response,
                                    sizeof response);
            }
            got = 0u;
            for (unsigned j = 0; j < good_len; j++) {
                got |= ak_proto_feed(&proto, io, good[j],
                                     10u + AK_PROTO_GAP_MS + 2u, response,
                                     sizeof response);
            }
            check(got > 0u, "proto-adv: recovers from truncation after gap", cut);
        }

        /* Every command 0x00..0xFF and wrong versions. */
        for (unsigned cmd = 0; cmd < 256u; cmd++) {
            ak_proto_init(&proto);
            unsigned len = proto_valid_raw(frame, AK_PROTO_VERSION,
                                           (uint8_t)cmd, 0, 0u);
            got = 0u;
            for (unsigned j = 0; j < len; j++) {
                got |= ak_proto_feed(&proto, io, frame[j], 20u, response,
                                     sizeof response);
            }
            check(got >= 7u && got <= AK_PROTO_FRAME_MAX &&
                      got == 7u + response[4] &&
                      (response[3] & AK_PROTO_RESPONSE_BIT) != 0u,
                  "proto-adv: reply invariant holds for all opcodes", cmd);
            uint16_t crc = ak_proto_crc16(&response[2], 3u + response[4]);
            check(got >= 7u && response[got - 2u] == (uint8_t)(crc & 0xFFu) &&
                      response[got - 1u] == (uint8_t)(crc >> 8),
                  "proto-adv: reply crc valid for all opcodes", cmd);
        }

        /* Adversarial PARAM_SET payloads against float, int, and text. */
        static const char *const bad_vals[] = {
            "nan", "-nan", "inf", "-inf", "1e300", "-1e300", "999999999999",
            "", "a\0b", "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"
        };
        static const unsigned bad_val_lens[] = {
            3u, 4u, 3u, 4u, 5u, 6u, 12u, 0u, 3u, 64u
        };
        for (unsigned param = 0; param < 3u; param++) {
            for (unsigned v = 0; v < sizeof bad_val_lens / sizeof bad_val_lens[0]; v++) {
                uint8_t payload[AK_PROTO_MAX_PAYLOAD];
                unsigned plen = bad_val_lens[v];
                if (plen > AK_PROTO_MAX_PAYLOAD - 1u) {
                    plen = AK_PROTO_MAX_PAYLOAD - 1u;
                }
                payload[0] = (uint8_t)param;
                if (plen > 0u) {
                    memcpy(&payload[1], bad_vals[v], plen);
                }
                ak_proto_init(&proto);
                unsigned len = proto_valid_frame(frame, AK_PROTO_CMD_PARAM_SET,
                                                 payload, 1u + plen);
                got = 0u;
                for (unsigned j = 0; j < len; j++) {
                    got |= ak_proto_feed(&proto, io, frame[j], 30u, response,
                                         sizeof response);
                }
                check(got >= 7u && got <= AK_PROTO_FRAME_MAX &&
                          got == 7u + response[4],
                      "proto-adv: PARAM_SET survives hostile payload", param * 100u + v);
            }
        }
    }
}

int main(int argc, char **argv)
{
    static uint8_t garbage[MAX_GARBAGE];
    static uint8_t frame[512];
    static uint8_t response[256];
    unsigned iterations = 20000u;
    uint32_t seed = 0x5EED2026u;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            seed = (uint32_t)strtoul(argv[++i], 0, 0);
        } else if (strcmp(argv[i], "--iterations") == 0 && i + 1 < argc) {
            iterations = (unsigned)strtoul(argv[++i], 0, 0);
        } else {
            fprintf(stderr, "usage: %s [--seed N] [--iterations N]\n",
                    argv[0]);
            return 2;
        }
    }
    rng_state = seed ? seed : 1u;

    /* A table with one of each kind, so the parameter handlers have
     * something to parse, range-check, format and refuse. */
    static ak_param_t items[3];
    static float gain = 0.25f;
    static uint32_t rate = 300u;
    static char name[24] = "fuzz";
    unsigned count = 0;
    count = ak_params_add_float(items, count, "gain", "fuzz float", &gain, 3,
                                0.0f, 2.0f, AK_PARAM_GROUP_NONE);
    count = ak_params_add_u32(items, count, "rate", "fuzz int", &rate, 150u,
                              600u, AK_PARAM_GROUP_NONE);
    count = ak_params_add_text(items, count, "name", "fuzz text", name, 23u, 0u,
                               "fuzz", AK_PARAM_GROUP_NONE);
    ak_params_init(&params, items, count);
    const ak_proto_io_t io = {
        .params = &params,
        .status = io_status,
        .save = io_save,
        .log_count = io_log_count,
        .log_record = io_log_record,
        .ctx = 0,
    };

    for (unsigned it = 0; it < iterations; it++) {
        unsigned n = 1u + rng() % MAX_GARBAGE;

        for (unsigned i = 0; i < n; i++) {
            garbage[i] = (uint8_t)rng();
        }
        bytes_fed += n;

        /* The radio, both protocols, each on one parser: the noise first, then
         * a frame that has to come out the other end. */
        {
            ak_crsf_t crsf;
            ak_rc_input_t in;
            int got = 0;

            ak_crsf_init(&crsf);
            memset(&in, 0, sizeof in);
            for (unsigned i = 0; i < n; i++) {
                ak_crsf_feed(&crsf, garbage[i], &in, 1000u);
            }
            unsigned len = crsf_frame(frame, 992u);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_crsf_feed(&crsf, frame[i], &in, 2000u);
            }
            check(got != 0, "crsf: a good frame still decodes after garbage",
                  it);
            check(in.channel[0] == 992u && in.channel[1] == 992u + 37u,
                  "crsf: the channels are the ones the frame carried", it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_sbus_t sbus;
            ak_rc_input_t in;
            int got = 0;

            ak_sbus_init(&sbus);
            memset(&in, 0, sizeof in);
            for (unsigned i = 0; i < n; i++) {
                ak_sbus_feed(&sbus, garbage[i], &in, 1000u);
            }
            unsigned len = sbus_frame(frame, 992u);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_sbus_feed(&sbus, frame[i], &in, 2000u);
            }
            check(got != 0, "sbus: a good frame still decodes after garbage",
                  it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_gps_t gps;
            int got = 0;

            ak_gps_init(&gps);
            for (unsigned i = 0; i < n; i++) {
                ak_gps_feed(&gps, garbage[i], 1000u);
            }
            unsigned len = pvt_frame(frame);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_gps_feed(&gps, frame[i], 2000u);
            }
            check(got != 0, "gps: a good fix still arrives after garbage", it);
            check(ak_gps_fix_valid(&gps, 2000u, 500u),
                  "gps: and it is a fix the flight core can use", it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_proto_t proto;
            unsigned got = 0;

            ak_proto_init(&proto);
            for (unsigned i = 0; i < n; i++) {
                ak_proto_feed(&proto, &io, garbage[i], 1000u, response,
                              sizeof response);
            }
            unsigned len = proto_frame(frame, AK_PROTO_CMD_STATUS);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_proto_feed(&proto, &io, frame[i], 2000u, response,
                                     sizeof response);
            }
            check(got != 0, "protocol: a request still answers after garbage",
                  it);
            if (got) {
                decoded++;
            }
        }

        /* And the same four parsers fed a frame that is nearly right: a valid
         * one with a few bits flipped and then cut short at a random byte. Each
         * still has to take a good frame afterwards - which is the whole
         * question, because a parser that swallows a damaged frame's length and
         * waits for it is a link that never comes back. */
        {
            ak_crsf_t crsf;
            ak_rc_input_t in;
            int got = 0;

            ak_crsf_init(&crsf);
            memset(&in, 0, sizeof in);
            unsigned len = damage(frame, crsf_frame(frame, 1200u));
            for (unsigned i = 0; i < len; i++) {
                ak_crsf_feed(&crsf, frame[i], &in, 3000u);
            }
            len = crsf_frame(frame, 992u);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_crsf_feed(&crsf, frame[i], &in, 4000u);
            }
            check(got != 0, "crsf: a damaged frame does not cost the next one",
                  it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_sbus_t sbus;
            ak_rc_input_t in;
            int got = 0;

            ak_sbus_init(&sbus);
            memset(&in, 0, sizeof in);
            unsigned len = damage(frame, sbus_frame(frame, 1200u));
            for (unsigned i = 0; i < len; i++) {
                ak_sbus_feed(&sbus, frame[i], &in, 3000u);
            }
            len = sbus_frame(frame, 992u);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_sbus_feed(&sbus, frame[i], &in, 4000u);
            }
            check(got != 0, "sbus: a damaged frame does not cost the next one",
                  it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_gps_t gps;
            int got = 0;

            ak_gps_init(&gps);
            unsigned len = damage(frame, pvt_frame(frame));
            for (unsigned i = 0; i < len; i++) {
                ak_gps_feed(&gps, frame[i], 3000u);
            }
            len = pvt_frame(frame);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_gps_feed(&gps, frame[i], 4000u);
            }
            check(got != 0, "gps: a damaged frame does not cost the next one",
                  it);
            if (got) {
                decoded++;
            }
        }

        {
            ak_proto_t proto;
            unsigned got = 0;

            ak_proto_init(&proto);
            unsigned len = damage(frame, proto_frame(frame, AK_PROTO_CMD_STATUS));
            for (unsigned i = 0; i < len; i++) {
                ak_proto_feed(&proto, &io, frame[i], 3000u, response,
                              sizeof response);
            }
            len = proto_frame(frame, AK_PROTO_CMD_STATUS);
            for (unsigned i = 0; i < len; i++) {
                got |= ak_proto_feed(&proto, &io, frame[i], 4000u, response,
                                     sizeof response);
            }
            check(got != 0,
                  "protocol: a damaged frame does not cost the next one", it);
            if (got) {
                decoded++;
            }
        }

        /* Every command, with a valid frame and a random payload: the reply
         * has to be a frame - within the maximum, its length byte matching,
         * its CRC right - whatever the request asked. */
        {
            ak_proto_t proto;
            uint8_t payload[AK_PROTO_MAX_PAYLOAD];
            unsigned plen = rng() % (AK_PROTO_MAX_PAYLOAD + 1u);
            uint8_t command = (uint8_t)(rng() % 0x20u);
            unsigned got = 0;

            for (unsigned i = 0; i < plen; i++) {
                payload[i] = (uint8_t)rng();
            }
            /* Often a small index or a short text, so the handlers' success
             * paths are reached, not only their refusals. */
            if (plen > 0u && (rng() & 1u)) {
                payload[0] = (uint8_t)(rng() % 4u);
            }
            ak_proto_init(&proto);
            unsigned len = proto_valid_frame(frame, command, payload, plen);
            for (unsigned i = 0; i < len; i++) {
                unsigned r = ak_proto_feed(&proto, &io, frame[i], 5000u,
                                           response, sizeof response);
                if (r != 0u) {
                    got = r;
                }
            }
            if (got != 0u) {
                check(got <= AK_PROTO_FRAME_MAX,
                      "protocol: a reply fits the frame maximum", it);
                check(got == 7u + response[4],
                      "protocol: a reply's length byte is its length", it);
                uint16_t crc = ak_proto_crc16(&response[2], 3u + response[4]);
                check(got >= 7u && response[got - 2u] == (uint8_t)(crc & 0xFFu) &&
                          response[got - 1u] == (uint8_t)(crc >> 8),
                      "protocol: a reply carries its own crc", it);
                decoded++;
            }
        }

        /* And the two decoders that take a whole payload at once, because a
         * channel unpacker that trusts its input is the same bug one layer
         * down. Both are handed a random payload, and what they must not do is
         * read outside it - which is a sanitizer question, not a value one. */
        {
            uint16_t channels[AK_CRSF_CHANNELS];

            ak_crsf_unpack(garbage, channels);
            for (unsigned i = 0; i < AK_CRSF_CHANNELS; i++) {
                check((channels[i] & ~0x7FFu) == 0u,
                      "crsf: a whole-payload unpack stays inside 11 bits", it);
            }
        }

        /* Also throw raw and damaged frames at ak_crsf_tunnel_feed_frame. */
        {
            ak_proto_t tproto;
            ak_crsf_tunnel_t tunnel;
            unsigned tlen = rng() % 96u; /* intentionally crosses 64-byte max */

            ak_proto_init(&tproto);
            ak_crsf_tunnel_init(&tunnel, &tproto, &io, tunnel_send, 0);
            (void)ak_crsf_tunnel_feed_frame(&tunnel, garbage, tlen, 6000u);
            if (n >= 16u) {
                uint8_t seg[8];
                seg[0] = AK_CRSF_TUNNEL_MAGIC;
                seg[1] = (uint8_t)rng();
                seg[2] = (uint8_t)rng();
                seg[3] = (uint8_t)rng();
                seg[4] = (uint8_t)rng();
                seg[5] = garbage[0];
                seg[6] = garbage[1];
                seg[7] = garbage[2];
                unsigned flen = (rng() & 1u)
                                    ? crsf_msp_write(frame, seg, 5u + (rng() % 4u))
                                    : crsf_msp_request(frame, seg, 5u + (rng() % 4u));
                (void)ak_crsf_tunnel_feed_frame(&tunnel, frame, flen, 6001u);
            }
        }
    }

    run_adversarial_vectors(&io);

    printf("fuzz: %u iterations, %llu bytes into six parsers, "
           "%u valid frames decoded\n", iterations, bytes_fed, decoded);
    printf("fuzz: %s (%u checks failed, seed 0x%08x)\n",
           failures == 0 ? "PASS" : "FAIL", failures, seed);
    return failures == 0 ? 0 : 1;
}
