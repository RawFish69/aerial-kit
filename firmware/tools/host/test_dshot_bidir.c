/*
 * Bidirectional DShot, end to end on a host: `make check-dshot-bidir`.
 *
 * Both ends are the shipping code. Frames leave through the flight
 * controller's encoder and reach the ESC core in esc/; the ESC core's replies
 * come back through the flight controller's decoder. Only the wire between
 * them is modelled here: an inverted line, edge timestamps, clock error and
 * jitter. No pin, timer or DMA is involved, so nothing here says the board
 * drivers work.
 */
#include <stdlib.h>
#include <string.h>

#include "ak_dshot_bidir.h"
#include "ak_dshot_timing.h"
#include "ak_esc.h"
#include "ak_output.h"
#include "check.h"

#define FC_TIMER_HZ 84000000u /* TIM3 on the F405 */
#define NOMINAL 1.0
#define LINK_UP_FRAMES 10u /* stopped frames before any throttle */
#define FOLLOW_WITHIN 3u   /* good frames to be believed after a bad one */

static const unsigned rates[3] = {150u, 300u, 600u};

/* --- the ESC, with a port that only remembers what it was asked to send --- */

typedef struct {
    ak_esc_t esc;
    uint32_t levels;
    uint32_t bit_hz;
    unsigned replies;
    uint32_t now_us;
} esc_t;

static void set_bridge(void *ctx, const ak_esc_bridge_t *bridge)
{
    (void)ctx;
    (void)bridge;
}

static void bemf_select(void *ctx, unsigned phase, int rising)
{
    (void)ctx;
    (void)phase;
    (void)rising;
}

static void timer_start(void *ctx, uint32_t delay_us)
{
    (void)ctx;
    (void)delay_us;
}

static void dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    esc_t *e = ctx;

    e->levels = levels;
    e->bit_hz = bit_hz;
    e->replies++;
}

static void esc_start(esc_t *e, int bidirectional)
{
    ak_esc_config_t cfg;
    const ak_esc_hal_t hal = {
        .ctx = e,
        .set_bridge = set_bridge,
        .bemf_select = bemf_select,
        .timer_start = timer_start,
        .dshot_reply = dshot_reply,
    };

    memset(e, 0, sizeof *e);
    ak_esc_default_config(&cfg);
    cfg.bidirectional = bidirectional;
    CHECK(ak_esc_init(&e->esc, &cfg, &hal) == 0, "esc init");
}

/* --- the wire ------------------------------------------------------------ */

/*
 * One motor's frame as the F405 puts it on an inverted line: every bit period
 * starts with a fall and rises again after the compare value. The two blank
 * groups that end the buffer leave the line high.
 */
static void frame_edges(const uint16_t frames[AK_MAX_MOTORS], unsigned motor,
                        unsigned khz, uint32_t start, uint32_t *edges)
{
    const uint16_t ticks = (uint16_t)(FC_TIMER_HZ / (khz * 1000u));
    uint16_t entries[AK_DSHOT_ENTRIES];

    ak_dshot_fill(entries, frames, ak_dshot_ccr_zero(ticks),
                  ak_dshot_ccr_one(ticks));
    for (unsigned bit = 0u; bit < AK_DSHOT_BITS; bit++) {
        const uint32_t fall = start + bit * ticks;

        edges[2u * bit] = fall;
        edges[2u * bit + 1u] = fall + entries[bit * AK_MAX_MOTORS + motor];
    }
    for (unsigned i = AK_DSHOT_BITS * AK_MAX_MOTORS; i < AK_DSHOT_ENTRIES;
         i++) {
        CHECK(entries[i] == 0u, "gap entry %u is not blank", i);
    }
}

static double uniform(void) /* -1..1 */
{
    return 2.0 * ((double)rand() / (double)RAND_MAX) - 1.0;
}

/*
 * The edges the flight controller's capture timer would record for an ESC
 * reply: `levels` bit 0 first, from an idle high line, released high at the
 * end. `scale` is the ESC's clock error and `jitter` the largest error of one
 * edge, in bits.
 */
static unsigned reply_edges(uint32_t levels, double bit_ticks, double scale,
                            double jitter, uint16_t start, uint16_t *edges)
{
    unsigned count = 0u;
    unsigned level = 1u;

    for (unsigned i = 0u; i <= AK_ESC_REPLY_BITS; i++) {
        const unsigned next =
            i < AK_ESC_REPLY_BITS ? (unsigned)((levels >> i) & 1u) : 1u;

        if (next != level) {
            double at = (double)i * bit_ticks * scale;

            if (jitter > 0.0) {
                at += uniform() * jitter * bit_ticks;
            }
            /* The counter wraps: only the low 16 bits are kept. */
            edges[count++] = (uint16_t)(start + (uint32_t)(at + 1000.5) - 1000u);
            level = next;
        }
    }
    return count;
}

static double reply_bit(unsigned khz)
{
    return (double)FC_TIMER_HZ / (khz * 1250.0);
}

static ak_dshot_reply_t decode_levels(uint32_t levels, unsigned khz,
                                      double scale, double jitter,
                                      uint16_t *value)
{
    uint16_t edges[AK_DSHOT_BIDIR_EDGES];
    const unsigned count = reply_edges(levels, reply_bit(khz), scale, jitter,
                                       (uint16_t)rand(), edges);

    return ak_dshot_bidir_decode(
        edges, count, ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, khz), value);
}

/* One frame to an ESC, a millisecond after the last. */
static void send_word(esc_t *e, uint16_t word, unsigned khz)
{
    uint16_t frames[AK_MAX_MOTORS];
    uint32_t edges[AK_ESC_DSHOT_EDGES];

    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        frames[m] = word;
    }
    frame_edges(frames, 0u, khz, 0u, edges);
    e->now_us += 1000u;
    ak_esc_on_edges(&e->esc, e->now_us, edges, FC_TIMER_HZ);
}

/*
 * A flight controller sends stopped frames from power-up, long before it asks
 * for throttle, and an ESC may want a run of good ones before it believes a
 * higher value.
 */
static void link_up(esc_t *e, unsigned khz)
{
    const int bidirectional = e->esc.cfg.bidirectional;
    const uint16_t stop = ak_dshot_pack(0u, 0);

    for (unsigned i = 0u; i < LINK_UP_FRAMES; i++) {
        send_word(e, bidirectional ? ak_dshot_bidir_frame(stop) : stop, khz);
    }
    CHECK(e->esc.bad_frames == 0u && e->esc.throttle == 0u &&
              e->replies == (bidirectional ? LINK_UP_FRAMES : 0u),
          "DShot%u link up: %u bad, %u replies", khz,
          (unsigned)e->esc.bad_frames, e->replies);
}

/* --- flight controller to ESC ------------------------------------------- */

/* Every value the throttle field can hold, on every motor, at every rate, and
 * the ESC's answer to each decoded by the flight controller. */
static void frames_to_the_esc(void)
{
    for (unsigned r = 0u; r < 3u; r++) {
        const unsigned khz = rates[r];
        unsigned bad_decode = 0u, bad_esc = 0u, bad_reply = 0u;
        ak_dshot_telem_t telem;
        esc_t e;

        esc_start(&e, 1);
        link_up(&e, khz);
        ak_dshot_telem_reset(&telem);

        for (unsigned value = 0u; value <= 2047u; value++) {
            uint16_t frames[AK_MAX_MOTORS];

            for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
                /* A different value on each, so a crossed channel shows. */
                frames[m] = ak_dshot_bidir_frame(ak_dshot_pack(
                    (uint16_t)((value + m * 513u) % 2048u), 0));
            }
            for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
                const unsigned want = (value + m * 513u) % 2048u;
                uint32_t edges[AK_ESC_DSHOT_EDGES];
                ak_esc_frame_t got;
                uint16_t word = 0u;
                uint16_t back = 0u;

                frame_edges(frames, m, khz, 0xFFFFF000u, edges);
                if (ak_esc_dshot_decode_edges(edges, FC_TIMER_HZ, &word) !=
                        khz ||
                    word != frames[m] || !ak_esc_dshot_parse(word, 1, &got) ||
                    got.value != want || got.telemetry != 0u ||
                    ak_esc_dshot_parse(word, 0, &got)) {
                    bad_decode++;
                }

                /* And through the ESC core itself. */
                const unsigned replies = e.replies;

                e.now_us += 1000u;
                ak_esc_on_edges(&e.esc, e.now_us, edges, FC_TIMER_HZ);
                if (e.replies != replies + 1u || e.esc.bad_frames != 0u ||
                    e.bit_hz != khz * 1250u ||
                    ((want == 0u || want >= 48u) && e.esc.throttle != want)) {
                    bad_esc++;
                }

                const ak_dshot_reply_t reply =
                    decode_levels(e.levels, khz, NOMINAL, 0.0, &back);

                ak_dshot_telem_update(&telem, reply, back, value);
                if (reply != AK_DSHOT_REPLY_OK || telem.erpm != 0u ||
                    ak_dshot_telem_state(&telem, value) !=
                        AK_DSHOT_TELEM_VALID) {
                    bad_reply++;
                }
            }
        }
        CHECK(bad_decode == 0u, "DShot%u: %u frames decoded wrong", khz,
              bad_decode);
        CHECK(bad_esc == 0u, "DShot%u: %u frames the ESC core mishandled", khz,
              bad_esc);
        CHECK(bad_reply == 0u,
              "DShot%u: %u replies from a stopped motor not read as 0 eRPM",
              khz, bad_reply);
        CHECK(telem.good == 2048u * AK_MAX_MOTORS, "DShot%u: %u good", khz,
              (unsigned)telem.good);
    }
}

/* What the flight core actually asks for, through the output encoder. */
static void disarm_and_the_ends(void)
{
    static const float motor[AK_MAX_MOTORS] = {0.0f, 0.0001f, 0.5f, 1.0f};
    ak_outputs_t out;
    ak_output_frame_t frame;
    uint16_t frames[AK_MAX_MOTORS];

    memset(&out, 0, sizeof out);
    memcpy(out.motor, motor, sizeof motor);
    ak_output_encode(&out, 0, 0, &frame);
    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        frames[m] = ak_dshot_bidir_frame(frame.dshot[m]);
    }
    CHECK(frame.dshot[0] == 0x0000u && frames[0] == 0x000Fu,
          "disarm is 0x000F inverted, got 0x%04x", frames[0]);

    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        static const unsigned want[AK_MAX_MOTORS] = {0u, 48u, 1047u, 2047u};
        uint32_t edges[AK_ESC_DSHOT_EDGES];
        esc_t e;

        esc_start(&e, 1);
        link_up(&e, 300u);
        const unsigned replies = e.replies;

        frame_edges(frames, m, 300u, 0u, edges);
        ak_esc_on_edges(&e.esc, e.now_us + 1000u, edges, FC_TIMER_HZ);
        CHECK(e.replies == replies + 1u && e.esc.throttle == want[m],
              "motor %u: throttle %u, replies %u", m, (unsigned)e.esc.throttle,
              e.replies - replies);
    }
}

/* The two ends must agree on the mode: a mismatch moves nothing and is silent. */
static void mismatched_modes(void)
{
    const uint16_t normal = ak_dshot_pack(1000u, 0);
    esc_t e;

    esc_start(&e, 1);
    link_up(&e, 300u);
    send_word(&e, normal, 300u);
    CHECK(e.esc.bad_frames == 1u && e.replies == LINK_UP_FRAMES &&
              e.esc.throttle == 0u,
          "bidirectional ESC took a normal frame");

    esc_start(&e, 0);
    link_up(&e, 300u);
    send_word(&e, ak_dshot_bidir_frame(normal), 300u);
    CHECK(e.esc.bad_frames == 1u && e.replies == 0u && e.esc.throttle == 0u,
          "normal ESC took an inverted frame");
}

/*
 * One damaged frame in the middle of a good link, with each of its sixteen bits
 * wrong in turn. The throttle holds. A lower value is then taken at once. A
 * higher one is taken within FOLLOW_WITHIN good frames: an ESC core may take it
 * at once or wait for a run of them, and both are allowed here.
 */
static void a_damaged_frame(void)
{
    const uint16_t low = ak_dshot_bidir_frame(ak_dshot_pack(600u, 0));
    const uint16_t mid = ak_dshot_bidir_frame(ak_dshot_pack(1000u, 0));
    const uint16_t high = ak_dshot_bidir_frame(ak_dshot_pack(1500u, 0));
    unsigned slowest = 0u;

    for (unsigned r = 0u; r < 3u; r++) {
        const unsigned khz = rates[r];

        for (unsigned bit = 0u; bit < 16u; bit++) {
            const uint16_t damaged = (uint16_t)(high ^ (1u << bit));
            unsigned followed = 0u;
            esc_t e;

            esc_start(&e, 1);
            link_up(&e, khz);
            send_word(&e, mid, khz);
            CHECK(e.esc.throttle == 1000u, "DShot%u: good link, throttle %u",
                  khz, (unsigned)e.esc.throttle);

            unsigned replies = e.replies;

            send_word(&e, damaged, khz);
            CHECK(e.esc.bad_frames == 1u && e.replies == replies &&
                      e.esc.throttle == 1000u,
                  "DShot%u bit %u: damaged frame not held, throttle %u", khz,
                  bit, (unsigned)e.esc.throttle);

            for (unsigned n = 1u; n <= FOLLOW_WITHIN; n++) {
                replies = e.replies;
                send_word(&e, high, khz);
                if (followed == 0u && e.esc.throttle == 1500u) {
                    followed = n;
                }
                CHECK(e.replies == replies + 1u &&
                          e.esc.throttle == (followed != 0u ? 1500u : 1000u),
                      "DShot%u bit %u: good frame %u, throttle %u", khz, bit,
                      n, (unsigned)e.esc.throttle);
            }
            CHECK(followed != 0u, "DShot%u bit %u: throttle never followed",
                  khz, bit);
            slowest = followed > slowest ? followed : slowest;

            send_word(&e, damaged, khz);
            send_word(&e, low, khz);
            CHECK(e.esc.throttle == 600u, "DShot%u bit %u: lower value late",
                  khz, bit);
            send_word(&e, damaged, khz);
            send_word(&e, ak_dshot_bidir_frame(0u), khz);
            CHECK(e.esc.throttle == 0u, "DShot%u bit %u: stop late", khz, bit);
        }
    }
    printf("  higher throttle after a damaged frame: taken by good frame %u\n",
           slowest);
}

/* --- ESC to flight controller ------------------------------------------- */

/* Every 12-bit value, at every rate, clean and with a poor ESC clock. */
static void replies_to_the_fc(void)
{
    CHECK(ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, 150u) == 448u &&
              ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, 300u) == 224u &&
              ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, 600u) == 112u,
          "reply bit times");

    for (unsigned r = 0u; r < 3u; r++) {
        static const double scales[3] = {0.95, 1.0, 1.05};

        for (unsigned s = 0u; s < 3u; s++) {
            unsigned bad = 0u;

            srand(r * 3u + s + 1u);
            for (unsigned value = 0u; value <= 0x0FFFu; value++) {
                uint16_t back = 0xFFFFu;
                const double jitter = s == 1u ? 0.0 : 0.08;

                if (decode_levels(ak_esc_dshot_reply_levels((uint16_t)value),
                                  rates[r], scales[s], jitter,
                                  &back) != AK_DSHOT_REPLY_OK ||
                    back != value) {
                    bad++;
                }
            }
            CHECK(bad == 0u, "DShot%u, ESC clock %.2f: %u of 4096 lost",
                  rates[r], scales[s], bad);
        }
    }
}

/* A motor turning: the ESC core's reply to a throttle frame, read as a speed. */
static void speeds(void)
{
    static const uint32_t sector_us[] = {10u, 100u, 357u, 1000u, 8000u};

    for (unsigned i = 0u; i < sizeof sector_us / sizeof sector_us[0]; i++) {
        uint16_t frames[AK_MAX_MOTORS];
        uint32_t edges[AK_ESC_DSHOT_EDGES];
        uint16_t back = 0u;
        ak_dshot_telem_t telem;
        esc_t e;

        esc_start(&e, 1);
        /* Put the core where it reports a speed, without a motor model. */
        e.esc.state = AK_ESC_RUN;
        e.esc.interval_count = 6u;
        for (unsigned k = 0u; k < 6u; k++) {
            e.esc.interval_us[k] = sector_us[i];
        }
        for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
            frames[m] = ak_dshot_bidir_frame(ak_dshot_pack(1000u, 0));
        }
        frame_edges(frames, 0u, 600u, 0u, edges);
        ak_esc_on_edges(&e.esc, 1000u, edges, FC_TIMER_HZ);

        ak_dshot_telem_reset(&telem);
        const ak_dshot_reply_t reply =
            decode_levels(e.levels, 600u, NOMINAL, 0.0, &back);

        ak_dshot_telem_update(&telem, reply, back, 5u);

        const double truth = 60.0e6 / (6.0 * sector_us[i]);
        const double error = (double)telem.erpm - truth;
        /* Nine bits of mantissa, then rounding to the nearest hundred. */
        const double slack = truth / 256.0 + 50.0;

        CHECK(ak_dshot_telem_state(&telem, 5u) == AK_DSHOT_TELEM_VALID &&
                  error <= slack && error >= -slack,
              "%u us sectors: %u eRPM, %.0f expected", (unsigned)sector_us[i],
              (unsigned)telem.erpm, truth);
    }

    /* Across the whole range the format carries. The flight controller rounds
     * to the nearest hundred, and the field has nine bits of mantissa. */
    unsigned bad = 0u;

    for (uint32_t period = 20u; period < 65000u; period += 7u) {
        uint16_t back = 0u;
        ak_dshot_telem_t telem;

        ak_dshot_telem_reset(&telem);
        const ak_dshot_reply_t reply = decode_levels(
            ak_esc_dshot_reply_levels(ak_esc_dshot_erpm_value(period)), 300u,
            NOMINAL, 0.0, &back);

        ak_dshot_telem_update(&telem, reply, back, 0u);

        const double truth = 60.0e6 / (double)period;
        double error = (double)telem.erpm - truth;

        error = error < 0.0 ? -error : error;
        if (telem.good != 1u || error > truth / 256.0 + 50.0) {
            bad++;
        }
    }
    CHECK(bad == 0u, "%u periods read back wrong", bad);
}

/* --- replies that go wrong ---------------------------------------------- */

/* 21 levels carrying any 16-bit word, so a wrong checksum can be sent. */
static uint32_t levels_of_word(uint16_t word)
{
    static const uint8_t gcr[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15,
                                    0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B,
                                    0x1E, 0x0D, 0x0E, 0x0F};
    uint32_t symbols = 0u;
    uint32_t levels = 0u;
    unsigned level = 0u;

    for (unsigned i = 0u; i < 4u; i++) {
        symbols = (symbols << 5) | gcr[(word >> (12u - 4u * i)) & 0x0Fu];
    }
    for (unsigned i = 1u; i < AK_ESC_REPLY_BITS; i++) {
        level ^= (unsigned)((symbols >> (20u - i)) & 1u);
        levels |= (uint32_t)level << i;
    }
    return levels;
}

static void corrupted_replies(void)
{
    const uint32_t ticks = ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, 300u);
    unsigned not_flagged = 0u;
    uint16_t back = 0x1234u;

    /* A wrong checksum, for every value and every wrong nibble. */
    for (unsigned value = 0u; value <= 0x0FFFu; value++) {
        const unsigned good =
            (~(value ^ (value >> 4) ^ (value >> 8))) & 0x0Fu;

        for (unsigned wrong = 1u; wrong < 16u; wrong++) {
            const uint16_t word =
                (uint16_t)((value << 4) | (good ^ wrong));

            if (decode_levels(levels_of_word(word), 300u, NOMINAL, 0.0,
                              &back) != AK_DSHOT_REPLY_BAD_CHECKSUM) {
                not_flagged++;
            }
        }
    }
    CHECK(not_flagged == 0u, "%u bad checksums not reported as such",
          not_flagged);
    CHECK(back == 0x1234u, "a refused reply wrote a value");

    /*
     * One level read wrong. The checksum is four bits, so some of these are a
     * different legal reply and nothing can know. Within one symbol only one
     * nibble changes and it is always caught.
     */
    unsigned tried = 0u, silent = 0u, silent_inside = 0u;

    for (unsigned value = 0u; value <= 0x0FFFu; value++) {
        const uint32_t levels = ak_esc_dshot_reply_levels((uint16_t)value);

        for (unsigned bit = 0u; bit < AK_ESC_REPLY_BITS; bit++) {
            const ak_dshot_reply_t reply = decode_levels(
                levels ^ (1u << bit), 300u, NOMINAL, 0.0, &back);

            tried++;
            if (reply == AK_DSHOT_REPLY_OK && back != value) {
                silent++;
                /* A level flips the transitions at `bit` and `bit + 1`;
                 * symbols are transitions 1..5, 6..10, 11..15, 16..20. */
                if (bit % 5u != 0u) {
                    silent_inside++;
                }
            }
        }
    }
    CHECK(silent_inside == 0u, "%u errors inside one symbol got through",
          silent_inside);
    CHECK(silent * 100u < tried, "%u of %u single errors got through", silent,
          tried);
    printf("  one wrong level: %u of %u accepted as a different value\n",
           silent, tried);

    /* Cut short, late, glitched or too long. */
    uint16_t edges[AK_DSHOT_BIDIR_EDGES];
    const unsigned count = reply_edges(ak_esc_dshot_reply_levels(0x2A5u),
                                       reply_bit(300u), NOMINAL, 0.0, 100u,
                                       edges);

    CHECK(ak_dshot_bidir_decode(edges, count, ticks, &back) ==
              AK_DSHOT_REPLY_OK,
          "the clean reply");
    CHECK(ak_dshot_bidir_decode(edges, count - 1u, ticks, &back) ==
              AK_DSHOT_REPLY_BAD_FRAME,
          "last edge lost");
    CHECK(ak_dshot_bidir_decode(edges + 1, count - 1u, ticks, &back) ==
              AK_DSHOT_REPLY_BAD_FRAME,
          "first edge missed");
    CHECK(ak_dshot_bidir_decode(edges, 2u, ticks, &back) ==
              AK_DSHOT_REPLY_BAD_FRAME,
          "one pulse");
    CHECK(ak_dshot_bidir_decode(edges, count, ticks / 2u, &back) !=
              AK_DSHOT_REPLY_OK,
          "wrong rate");

    uint16_t noisy[AK_DSHOT_BIDIR_EDGES];

    noisy[0] = (uint16_t)(edges[0] - 500u);
    noisy[1] = (uint16_t)(edges[0] - 490u);
    memcpy(&noisy[2], edges, count * sizeof edges[0]);
    CHECK(ak_dshot_bidir_decode(noisy, count + 2u, ticks, &back) !=
              AK_DSHOT_REPLY_OK,
          "a glitch before the reply");

    for (unsigned i = 0u; i < AK_DSHOT_BIDIR_EDGES; i++) {
        noisy[i] = (uint16_t)(i * ticks);
    }
    CHECK(ak_dshot_bidir_decode(noisy, AK_DSHOT_BIDIR_EDGES, ticks, &back) ==
              AK_DSHOT_REPLY_BAD_FRAME,
          "a full buffer");

    /* Noise, as a floating wire would give. */
    unsigned accepted = 0u;

    srand(7);
    for (unsigned n = 0u; n < 100000u; n++) {
        uint16_t t = (uint16_t)rand();
        const unsigned edges_in = 2u + 2u * (unsigned)(rand() % 11);

        for (unsigned i = 0u; i < edges_in; i++) {
            t = (uint16_t)(t + 1u + (unsigned)rand() % (4u * ticks));
            noisy[i] = t;
        }
        if (ak_dshot_bidir_decode(noisy, edges_in, ticks, &back) ==
            AK_DSHOT_REPLY_OK) {
            accepted++;
        }
    }
    CHECK(accepted < 100u, "%u of 100000 noise captures accepted", accepted);
    printf("  noise: %u of 100000 captures accepted\n", accepted);
}

/* --- missing replies and what is reported ------------------------------- */

static void missing_replies(void)
{
    ak_dshot_telem_t telem;
    uint16_t none[1] = {0u};
    uint16_t back = 0u;

    CHECK(ak_dshot_bidir_decode(none, 0u, 224u, &back) ==
              AK_DSHOT_REPLY_MISSING,
          "no edges is a missing reply");

    ak_dshot_telem_reset(&telem);
    CHECK(ak_dshot_telem_state(&telem, 0u) == AK_DSHOT_TELEM_NONE, "at boot");
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_MISSING, 0u, 10u);
    CHECK(ak_dshot_telem_state(&telem, 10u) == AK_DSHOT_TELEM_NONE &&
              telem.missing == 1u,
          "never answered");
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_BAD_CHECKSUM, 0u, 11u);
    CHECK(ak_dshot_telem_state(&telem, 11u) == AK_DSHOT_TELEM_BAD_CHECKSUM,
          "bad before any good");

    /* 600 us a revolution is 100000 eRPM. Start just below the ms wrap. */
    const uint32_t t0 = 0xFFFFFFF0u;

    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_OK,
                          ak_esc_dshot_erpm_value(600u), t0);
    CHECK(ak_dshot_telem_state(&telem, t0) == AK_DSHOT_TELEM_VALID &&
              telem.erpm == 100000u,
          "good");
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_MISSING, 0u, t0 + 1u);
    CHECK(ak_dshot_telem_state(&telem, t0 + 1u) == AK_DSHOT_TELEM_VALID,
          "one miss does not lose the speed");
    CHECK(ak_dshot_telem_state(&telem, t0 + AK_DSHOT_TELEM_STALE_MS) ==
              AK_DSHOT_TELEM_VALID,
          "still current at the limit");
    CHECK(ak_dshot_telem_state(&telem, t0 + AK_DSHOT_TELEM_STALE_MS + 1u) ==
              AK_DSHOT_TELEM_STALE,
          "stale past it, across the wrap");

    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_BAD_CHECKSUM, 0u, t0 + 2u);
    CHECK(ak_dshot_telem_state(&telem, t0 + 2u) ==
                  AK_DSHOT_TELEM_BAD_CHECKSUM &&
              telem.erpm == 100000u && telem.bad_checksum == 2u,
          "a bad checksum keeps the last speed and says so");
    CHECK(ak_dshot_telem_state(&telem, t0 + 500u) == AK_DSHOT_TELEM_STALE,
          "stale outranks bad");
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_BAD_FRAME, 0u, t0 + 3u);
    CHECK(ak_dshot_telem_state(&telem, t0 + 3u) == AK_DSHOT_TELEM_BAD_FRAME &&
              telem.bad_frame == 1u,
          "bad frame");
    /* A value with a zero period carries no speed. */
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_OK, 0x0000u, t0 + 4u);
    CHECK(telem.bad_frame == 2u && telem.erpm == 100000u && telem.good == 1u,
          "no speed in the value");
    ak_dshot_telem_update(&telem, AK_DSHOT_REPLY_OK, AK_ESC_REPLY_STOPPED,
                          t0 + 5u);
    CHECK(ak_dshot_telem_state(&telem, t0 + 5u) == AK_DSHOT_TELEM_VALID &&
              telem.erpm == 0u,
          "stopped is a current speed of zero");
}

/* The window the driver waits has to hold the latest reply it promises to. */
static void timing(void)
{
    for (unsigned r = 0u; r < 3u; r++) {
        const unsigned khz = rates[r];
        const double reply_us =
            AK_DSHOT_BIDIR_TURNAROUND_US + 21.0 * 1000.0 / (khz * 1.25);

        CHECK((double)ak_dshot_bidir_listen_us(khz) >= reply_us,
              "DShot%u listens %u us, needs %.0f", khz,
              (unsigned)ak_dshot_bidir_listen_us(khz), reply_us);
        CHECK((double)ak_dshot_bidir_window_us(khz) >=
                  16.0 * 1000.0 / khz + reply_us,
              "DShot%u window", khz);
    }
    CHECK(ak_dshot_bidir_window_us(400u) == 0u &&
              ak_dshot_bidir_reply_bit_ticks(FC_TIMER_HZ, 400u) == 0u,
          "not a rate");
}

int main(void)
{
    frames_to_the_esc();
    disarm_and_the_ends();
    mismatched_modes();
    a_damaged_frame();
    replies_to_the_fc();
    speeds();
    corrupted_replies();
    missing_replies();
    timing();
    return check_result("test_dshot_bidir");
}
