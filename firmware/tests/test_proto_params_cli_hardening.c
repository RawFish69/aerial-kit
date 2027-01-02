/*
 * Adversarial, boundary, and fuzz checks for AKP protocol parsing/dispatch,
 * parameter validation/serialization, text float bounds, and CLI invariants.
 */

#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_cli.h"
#include "ak_flight.h"
#include "ak_params.h"
#include "ak_proto.h"
#include "ak_text.h"
#include "tests.h"

/* ----------------------------------------------------------- test helpers --- */

static char h_out[4096];
static unsigned h_out_len;

static void h_capture_reset(void)
{
    h_out[0] = '\0';
    h_out_len = 0u;
}

static int h_capture(const char *fmt, ...)
{
    if (h_out_len + 1u >= sizeof h_out) {
        return 0;
    }
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(h_out + h_out_len, sizeof h_out - h_out_len, fmt, args);
    va_end(args);
    if (n > 0) {
        unsigned avail = (unsigned)(sizeof h_out - 1u - h_out_len);
        h_out_len += (unsigned)n < avail ? (unsigned)n : avail;
        h_out[h_out_len] = '\0';
        return n;
    }
    return 0;
}

static int h_out_has(const char *needle)
{
    return strstr(h_out, needle) != NULL;
}

static unsigned build_frame(uint8_t *dst, uint8_t version, uint8_t cmd,
                            const uint8_t *payload, uint8_t len)
{
    dst[0] = AK_PROTO_SYNC1;
    dst[1] = AK_PROTO_SYNC2;
    dst[2] = version;
    dst[3] = cmd;
    dst[4] = len;
    for (unsigned i = 0u; i < len; i++) {
        dst[5u + i] = payload[i];
    }
    uint16_t crc = ak_proto_crc16(&dst[2], 3u + len);
    dst[5u + len] = (uint8_t)(crc & 0xFFu);
    dst[6u + len] = (uint8_t)(crc >> 8);
    return 7u + len;
}

static unsigned feed_frame(ak_proto_t *proto, const ak_proto_io_t *io,
                           const uint8_t *frame, unsigned len,
                           uint32_t now_ms, uint8_t *reply, unsigned cap)
{
    unsigned written = 0u;
    for (unsigned i = 0u; i < len; i++) {
        unsigned w = ak_proto_feed(proto, io, frame[i], now_ms, reply, cap);
        if (w > 0u) {
            written = w;
        }
    }
    return written;
}

static int h_writable = 1;
static int h_save_calls = 0;
static int h_reboot_calls = 0;
static int h_dfu_calls = 0;
static int h_flash_clear_calls = 0;
static int h_read_oversized = 0;

static int h_is_writable(void *ctx)
{
    (void)ctx;
    return h_writable;
}

static int h_save_fn(void *ctx)
{
    (void)ctx;
    h_save_calls++;
    return 0;
}

static int32_t h_big_log_count(void *ctx, uint8_t source)
{
    (void)ctx;
    (void)source;
    return 70000;
}

static unsigned h_oversized_log_record(void *ctx, uint8_t source, uint16_t idx,
                                       uint8_t *out, unsigned cap)
{
    (void)ctx;
    (void)source;
    (void)idx;
    memset(out, 0x5Au, cap);
    return cap + 32u;
}

static int h_null_preflight(void *ctx, unsigned first,
                            const ak_preflight_line_t **lines, unsigned *count)
{
    (void)ctx;
    (void)first;
    *lines = NULL;
    *count = 3u;
    return 1;
}

static int h_disarmed_always(void)
{
    return h_writable;
}

static void h_reboot_fn(void)
{
    h_reboot_calls++;
}

static int h_dfu_fn(void)
{
    h_dfu_calls++;
    return 1;
}

static void h_flash_dump_fn(ak_printf_fn out)
{
    out("flash dump\n");
}

static void h_flash_reset_fn(void)
{
    h_flash_clear_calls++;
}

static int h_config_read_fn(void *buf, uint32_t len)
{
    (void)buf;
    if (h_read_oversized) {
        return (int)len + 64;
    }
    return 0;
}

static uint32_t h_prng(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* ---------------------------------------------------------- proto tests --- */

static void test_proto_hardening(void)
{
    ak_param_t items[4];
    ak_params_t params;
    float gain = 1.0f;
    char ssid[AK_PARAM_VALUE_MAX] = "net";
    unsigned n = 0u;
    n = ak_params_add_float(items, n, "gain", "test gain", &gain, 3,
                            0.0f, 10.0f, AK_PARAM_GROUP_RATES);
    n = ak_params_add_text(items, n, "ssid", "wifi name", ssid, 32u, 0u,
                           "net", AK_PARAM_GROUP_NETWORK);
    ak_params_init(&params, items, n);

    ak_proto_t proto;
    ak_proto_io_t io = { 0 };
    io.params = &params;
    io.writable = h_is_writable;
    io.save = h_save_fn;
    io.log_count = h_big_log_count;
    io.log_record = h_oversized_log_record;
    io.preflight = h_null_preflight;

    uint8_t frame[AK_PROTO_FRAME_MAX];
    uint8_t reply_buf[AK_PROTO_FRAME_MAX + 8u];
    const uint8_t canary = 0xA5u;
    uint8_t *reply = reply_buf + 4u;

    /* Bad protocol version with valid CRC is refused without dispatching. */
    ak_proto_init(&proto);
    unsigned flen = build_frame(frame, (uint8_t)(AK_PROTO_VERSION + 1u),
                                AK_PROTO_CMD_HELLO, NULL, 0u);
    unsigned w = feed_frame(&proto, &io, frame, flen, 10u, reply,
                            AK_PROTO_FRAME_MAX);
    expect("bad protocol version with valid CRC is rejected",
           w == 0u && proto.frames == 0u && proto.bad_length == 1u);

    /* Truncated frame followed by > AK_PROTO_GAP_MS resets to IDLE safely. */
    ak_proto_init(&proto);
    uint8_t trunc[4] = { AK_PROTO_SYNC1, AK_PROTO_SYNC2, AK_PROTO_VERSION,
                         AK_PROTO_CMD_HELLO };
    for (unsigned i = 0u; i < sizeof trunc; i++) {
        (void)ak_proto_feed(&proto, &io, trunc[i], 100u, reply,
                            AK_PROTO_FRAME_MAX);
    }
    expect("truncated frame is not idle immediately",
           !ak_proto_idle_at(&proto, 105u));
    expect("truncated frame times out after gap",
           ak_proto_idle_at(&proto, 100u + AK_PROTO_GAP_MS + 1u));
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_HELLO, NULL, 0u);
    w = feed_frame(&proto, &io, frame, flen, 100u + AK_PROTO_GAP_MS + 2u,
                   reply, AK_PROTO_FRAME_MAX);
    expect("parser recovers after truncated frame gap timeout",
           w > 0u && reply[3] == (AK_PROTO_CMD_HELLO | AK_PROTO_RESPONSE_BIT));

    /* Embedded NUL in PARAM_SET value is rejected instead of smuggling/cutting. */
    ak_proto_init(&proto);
    h_writable = 1;
    uint8_t nul_set[6] = { 0u, '2', '.', '5', 0u, '9' };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_SET,
                       nul_set, sizeof nul_set);
    w = feed_frame(&proto, &io, frame, flen, 200u, reply, AK_PROTO_FRAME_MAX);
    expect("PARAM_SET rejects embedded NUL bytes",
           w > 0u && reply[5] == AK_PROTO_WRITE_REJECTED && gain == 1.0f);

    /* NaN, Inf, and out-of-range PARAM_SET values are refused over AKP. */
    const char *bad_vals[] = { "nan", "inf", "-inf", "11.0", "-0.1", "1e40" };
    int all_rejected = 1;
    for (unsigned c = 0u; c < sizeof bad_vals / sizeof bad_vals[0]; c++) {
        uint8_t p[AK_PARAM_VALUE_MAX];
        unsigned slen = ak_strlen(bad_vals[c]);
        p[0] = 0u;
        memcpy(&p[1], bad_vals[c], slen);
        flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_SET,
                           p, (uint8_t)(1u + slen));
        w = feed_frame(&proto, &io, frame, flen, 210u + c, reply,
                       AK_PROTO_FRAME_MAX);
        if (w == 0u || reply[5] != AK_PROTO_WRITE_REJECTED || gain != 1.0f) {
            all_rejected = 0;
        }
    }
    expect("PARAM_SET refuses NaN/Inf/out-of-range/1e40 over wire",
           all_rejected);

    /* Armed-state refusal invariants for PARAM_SET, PARAM_SAVE, PARAM_DEFAULT. */
    h_writable = 0;
    h_save_calls = 0;
    uint8_t ok_set[4] = { 0u, '2', '.', '0' };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_SET,
                       ok_set, sizeof ok_set);
    w = feed_frame(&proto, &io, frame, flen, 300u, reply, AK_PROTO_FRAME_MAX);
    expect("armed PARAM_SET is refused",
           w > 0u && reply[5] == AK_PROTO_WRITE_REFUSED_ARMED && gain == 1.0f);

    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_SAVE,
                       NULL, 0u);
    w = feed_frame(&proto, &io, frame, flen, 305u, reply, AK_PROTO_FRAME_MAX);
    expect("armed PARAM_SAVE is refused without calling save",
           w > 0u && reply[5] == AK_PROTO_WRITE_REFUSED_ARMED &&
           h_save_calls == 0);

    uint8_t def_all[1] = { 2u };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_DEFAULT,
                       def_all, 1u);
    w = feed_frame(&proto, &io, frame, flen, 310u, reply, AK_PROTO_FRAME_MAX);
    expect("armed PARAM_DEFAULT is refused",
           w > 0u && reply[5] == AK_PROTO_WRITE_REFUSED_ARMED);
    h_writable = 1;

    /* LOG_INFO / LOG_SOURCE / LOG_STREAM clamp > 65535 counts to 0xFFFF. */
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_LOG_INFO, NULL, 0u);
    w = feed_frame(&proto, &io, frame, flen, 320u, reply, AK_PROTO_FRAME_MAX);
    expect("LOG_INFO clamps >65535 count to 0xFFFF",
           w > 0u && reply[5] == 0xFFu && reply[6] == 0xFFu);

    uint8_t src[1] = { AK_PROTO_LOG_FAST };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_LOG_SOURCE, src, 1u);
    w = feed_frame(&proto, &io, frame, flen, 325u, reply, AK_PROTO_FRAME_MAX);
    expect("LOG_SOURCE clamps >65535 count to 0xFFFF",
           w > 0u && reply[5] == 0u && reply[7] == 0xFFu && reply[8] == 0xFFu);

    proto.can_stream = 1u;
    uint8_t strm[6] = { AK_PROTO_LOG_FAST, 0xF0u, 0xFFu, 0x20u, 0x00u, 5u };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_LOG_STREAM,
                       strm, sizeof strm);
    w = feed_frame(&proto, &io, frame, flen, 330u, reply, AK_PROTO_FRAME_MAX);
    expect("LOG_STREAM clamps count against 0xFFFF ceiling",
           w > 0u && reply[5] == 0u &&
           (unsigned)(reply[9] | (reply[10] << 8)) == 0x000Fu);

    /* Oversized log_record return is clamped to sizeof record without overrun. */
    uint8_t get_idx[2] = { 0u, 0u };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_LOG_GET,
                       get_idx, 2u);
    memset(reply_buf, canary, sizeof reply_buf);
    w = feed_frame(&proto, &io, frame, flen, 340u, reply, AK_PROTO_FRAME_MAX);
    expect("LOG_GET clamps oversized log_record safely inside frame",
           w <= AK_PROTO_FRAME_MAX && reply[4] <= AK_PROTO_MAX_PAYLOAD &&
           reply_buf[0] == canary && reply_buf[4u + AK_PROTO_FRAME_MAX] == canary);

    /* PREFLIGHT callback returning lines == NULL with count > 0 is safe. */
    uint8_t pf[3] = { 0u, 0u, 0u };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PREFLIGHT, pf, 3u);
    w = feed_frame(&proto, &io, frame, flen, 350u, reply, AK_PROTO_FRAME_MAX);
    expect("PREFLIGHT handles NULL lines safely",
           w > 0u && reply[5] == AK_PROTO_PREFLIGHT_NONE);

    /* NULL io->params and NULL public arguments never dereference. */
    ak_proto_io_t empty_io = { 0 };
    uint8_t pget[1] = { 0u };
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_HELLO, NULL, 0u);
    w = feed_frame(&proto, &empty_io, frame, flen, 360u, reply,
                   AK_PROTO_FRAME_MAX);
    expect("HELLO handles NULL params", w > 0u);
    flen = build_frame(frame, AK_PROTO_VERSION, AK_PROTO_CMD_PARAM_GET, pget, 1u);
    w = feed_frame(&proto, &empty_io, frame, flen, 365u, reply,
                   AK_PROTO_FRAME_MAX);
    expect("PARAM_GET handles NULL params", w > 0u && reply[5] == 1u);
    expect("public proto helpers tolerate NULL",
           ak_proto_crc16(NULL, 10u) == 0xFFFFu &&
           ak_proto_feed(NULL, &io, 0xAAu, 0u, reply, AK_PROTO_FRAME_MAX) == 0u &&
           ak_proto_telemetry_frame(NULL, 0u, reply, AK_PROTO_FRAME_MAX) == 0u &&
           ak_proto_log_stream_frame(NULL, &io, reply, AK_PROTO_FRAME_MAX) == 0u &&
           ak_proto_idle_at(NULL, 0u) == 1);

    /* Deterministic PRNG fuzzing over ak_proto_feed with canary guards. */
    ak_proto_init(&proto);
    uint32_t rng = 0xC0DEC0DEu;
    int fuzz_ok = 1;
    uint32_t t_ms = 1000u;
    for (unsigned i = 0u; i < 8000u; i++) {
        uint32_t r = h_prng(&rng);
        uint8_t b = (uint8_t)(r & 0xFFu);
        if ((r & 0x1Fu) == 0u) {
            b = AK_PROTO_SYNC1;
        } else if ((r & 0x1Fu) == 1u) {
            b = AK_PROTO_SYNC2;
        }
        t_ms += (r >> 28) == 0u ? (AK_PROTO_GAP_MS + 5u) : 1u;
        memset(reply_buf, canary, sizeof reply_buf);
        w = ak_proto_feed(&proto, &io, b, t_ms, reply, AK_PROTO_FRAME_MAX);
        if (reply_buf[0] != canary || reply_buf[4u + AK_PROTO_FRAME_MAX] != canary ||
            proto.held > sizeof proto.buffer || w > AK_PROTO_FRAME_MAX) {
            fuzz_ok = 0;
            break;
        }
        if (w > 0u) {
            uint16_t got = (uint16_t)(reply[w - 2u] | ((uint16_t)reply[w - 1u] << 8));
            uint16_t want = ak_proto_crc16(&reply[2], w - 4u);
            if (got != want || reply[4] != (uint8_t)(w - 7u)) {
                fuzz_ok = 0;
                break;
            }
        }
    }
    expect("AKP byte fuzzing preserves bounds, canaries, and reply CRCs",
           fuzz_ok);
}

/* --------------------------------------------------------- params tests --- */

static void test_params_hardening(void)
{
    ak_param_t items[4];
    ak_params_t params;
    float gain = 1.0f;
    char text[AK_PARAM_VALUE_MAX] = "ok";
    char big_text[AK_PARAM_VALUE_MAX] = "ok";
    const char *exact23 = "abcdefghijklmnopqrstuvw";
    char msg[64];
    float parsed = 0.0f;
    char fmt[24];

    unsigned n = 0u;
    n = ak_params_add_float(items, n, exact23, "23-char param", &gain, 3,
                            0.0f, 10.0f, AK_PARAM_GROUP_RATES);
    /* max_len = UINT_MAX must clamp to AK_PARAM_VALUE_MAX - 1, never wrap. */
    n = ak_params_add_text(items, n, "big", "clamped len", big_text,
                           UINT_MAX, 0u, "ok", AK_PARAM_GROUP_NETWORK);
    n = ak_params_add_text(items, n, "txt", "short text", text,
                           8u, 0u, "ok", AK_PARAM_GROUP_NETWORK);
    ak_params_init(&params, items, n);

    expect("UINT_MAX text max_len clamps instead of wrapping",
           items[1].max_len == (uint8_t)(AK_PARAM_VALUE_MAX - 1u));

    /* Float parsing/formatting boundaries. */
    expect("ak_parse_float rejects 1e40 overflow",
           !ak_parse_float("1e40", &parsed));
    expect("ak_parse_float rejects 1e4294967297 overflow",
           !ak_parse_float("1e4294967297", &parsed));
    expect("ak_parse_float rejects nan/inf/-inf",
           !ak_parse_float("nan", &parsed) &&
           !ak_parse_float("inf", &parsed) &&
           !ak_parse_float("-inf", &parsed));
    ak_format_fixed((float)INFINITY, 3, fmt, sizeof fmt);
    expect("ak_format_fixed formats +Inf as inf", strcmp(fmt, "inf") == 0);
    ak_format_fixed(-(float)INFINITY, 3, fmt, sizeof fmt);
    expect("ak_format_fixed formats -Inf as -inf", strcmp(fmt, "-inf") == 0);

    /* Deserialize must NOT truncate a 24+ char name into a 23-char match. */
    gain = 2.5f;
    const char *collide = "abcdefghijklmnopqrstuvwX=9.0\n";
    expect("overlong name does not collide with 23-char param",
           ak_params_deserialize(&params, collide, msg, sizeof msg) == 0 &&
           gain == 2.5f && params.load_unknown == 1u);

    /* Deserialize must refuse an oversized text value instead of truncating. */
    char long_line[128];
    strcpy(long_line, "big=");
    memset(long_line + 4, 'A', 70u);
    strcpy(long_line + 74, "\n");
    expect("deserialize refuses oversized value without truncating",
           ak_params_deserialize(&params, long_line, msg, sizeof msg) == -1 &&
           strcmp(big_text, "ok") == 0);

    /* NULL and zero-buffer safety across params API. */
    expect("params API handles NULL inputs safely",
           ak_params_find(NULL, "gain") == NULL &&
           ak_params_set(NULL, "gain", "1", msg, sizeof msg) == -1 &&
           ak_params_store(NULL, msg, sizeof msg) == -1 &&
           ak_params_deserialize(NULL, "a=1", msg, sizeof msg) == -1);
}

/* ------------------------------------------------------------ cli tests --- */

static void test_cli_hardening(void)
{
    ak_param_t items[2];
    ak_params_t params;
    ak_flight_t flight;
    ak_cli_t cli;
    float gain = 1.0f;
    unsigned n = ak_params_add_float(items, 0u, "gain", "gain", &gain, 3,
                                     0.0f, 10.0f, AK_PARAM_GROUP_RATES);
    ak_params_init(&params, items, n);
    flight_with_outputs(&flight, &ak_mixer_quad_x);

    ak_cli_io_t io = { 0 };
    io.out = h_capture;
    io.disarmed = h_disarmed_always;
    io.reboot = h_reboot_fn;
    io.bootloader = h_dfu_fn;
    io.log_dump = h_flash_dump_fn;
    io.flashlog_dump = h_flash_dump_fn;
    io.flashlog_reset = h_flash_reset_fn;
    io.config_read = h_config_read_fn;
    ak_cli_init(&cli, &io, &params, &flight);

    /* Armed-state refusal invariants across set/defaults/load/log flash clear/
     * reboot/dfu. */
    h_writable = 0;
    flight.state = AK_FLIGHT_ARMED;
    h_reboot_calls = 0;
    h_dfu_calls = 0;
    h_flash_clear_calls = 0;
    h_capture_reset();
    expect("armed CLI refuses log flash clear",
           ak_cli_run(&cli, "log flash clear") != 0 &&
           h_flash_clear_calls == 0 && h_out_has("refusing"));
    h_capture_reset();
    expect("armed CLI refuses set",
           ak_cli_run(&cli, "set gain 3.0") != 0 && gain == 1.0f);
    h_capture_reset();
    expect("armed CLI refuses defaults",
           ak_cli_run(&cli, "defaults") != 0);
    h_capture_reset();
    expect("armed CLI refuses load",
           ak_cli_run(&cli, "load") != 0);
    h_capture_reset();
    expect("armed CLI refuses reboot",
           ak_cli_run(&cli, "reboot") != 0 && h_reboot_calls == 0);
    h_capture_reset();
    expect("armed CLI refuses dfu",
           ak_cli_run(&cli, "dfu") != 0 && h_dfu_calls == 0);

    /* Even with disarmed callback unwired, live ARMED state blocks reboot/dfu. */
    io.disarmed = NULL;
    ak_cli_init(&cli, &io, &params, &flight);
    expect("live ARMED flight state blocks reboot without disarmed callback",
           ak_cli_run(&cli, "reboot") != 0 && h_reboot_calls == 0);
    expect("live ARMED flight state blocks dfu without disarmed callback",
           ak_cli_run(&cli, "dfu") != 0 && h_dfu_calls == 0);

    /* Disarmed tab-separated command works consistently with ak_skip_spaces. */
    io.disarmed = h_disarmed_always;
    h_writable = 1;
    flight.state = AK_FLIGHT_DISARMED;
    ak_cli_init(&cli, &io, &params, &flight);
    expect("tab-delimited CLI set succeeds",
           ak_cli_run(&cli, "set\tgain\t2.5") == 0 && gain == 2.5f);

    /* Overlong single word is truncated and skipped, never split into arg+1. */
    char long_word_cmd[96];
    strcpy(long_word_cmd, "get ");
    memset(long_word_cmd + 4, 'a', 60u);
    long_word_cmd[64] = '\0';
    h_capture_reset();
    expect("overlong get word fails cleanly as unknown parameter",
           ak_cli_run(&cli, long_word_cmd) != 0 &&
           h_out_has("unknown parameter:"));
    strcpy(long_word_cmd, "set ");
    memset(long_word_cmd + 4, 'b', 50u);
    strcpy(long_word_cmd + 54, " 1.0");
    h_capture_reset();
    expect("overlong set name does not split remainder into value",
           ak_cli_run(&cli, long_word_cmd) != 0 &&
           h_out_has("unknown parameter:") && gain == 2.5f);

    /* Oversized config_read return value is refused without overflowing config[]. */
    h_read_oversized = 1;
    cli.len = 0x12u;
    cli.commands = 0x34u;
    h_capture_reset();
    expect("oversized config_read is refused without corrupting cli state",
           ak_cli_run(&cli, "load") != 0 && h_out_has("exceeds") &&
           cli.len == 0x12u && cli.commands == 0x35u);
    h_read_oversized = 0;

    /* Exact line-buffer overflow + backspace still discards line cleanly. */
    ak_cli_init(&cli, &io, &params, &flight);
    for (unsigned i = 0u; i < AK_CLI_LINE_MAX - 1u; i++) {
        ak_cli_feed(&cli, 'a');
    }
    expect("line at max-1 length does not overflow", cli.overflow == 0u);
    ak_cli_feed(&cli, 'z');
    expect("line at max length flags overflow", cli.overflow == 1u);
    ak_cli_feed(&cli, '\b');
    h_capture_reset();
    ak_cli_feed(&cli, '\n');
    expect("overflowed line is discarded even after backspace",
           h_out_has("line too long, discarded") && cli.len == 0u &&
           cli.overflow == 0u);

    /* Deterministic byte fuzzing of ak_cli_feed keeps cli.len in bounds. */
    uint32_t rng = 0x12345678u;
    int cli_fuzz_ok = 1;
    for (unsigned i = 0u; i < 4000u; i++) {
        h_capture_reset();
        char c = (char)(h_prng(&rng) & 0xFFu);
        ak_cli_feed(&cli, c);
        if (cli.len >= sizeof cli.line) {
            cli_fuzz_ok = 0;
            break;
        }
    }
    expect("CLI byte fuzzing preserves line buffer invariant", cli_fuzz_ok);
}

void test_proto_params_cli_hardening(void)
{
    test_proto_hardening();
    test_params_hardening();
    test_cli_hardening();
}
