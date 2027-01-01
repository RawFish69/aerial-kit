/*
 * The capture half of bidirectional DShot: the runs of the line in, the
 * twenty-one levels ak_dshot_gcr_decode() wants out.
 *
 * What this file is for is narrower than the module's name suggests, and it is
 * worth stating before the cases. There is no ESC on this bench that answers a
 * frame and no capture of one anywhere on this machine, so nothing here is
 * measured against a wire. What *can* be checked on a host is that this module
 * is a faithful translation of the reference's loop, and that is checked the
 * only way a translation can be: by transcribing the reference a second time,
 * over the flat sample buffer it was written for, and holding the two answers
 * against each other on replies built to order.
 *
 * The oracle below is that second transcription. It walks samples the way
 * `decode_bb_bitband` does - find the first low, then alternate between
 * positive-edge and zero-edge scans, measuring the gap each time - where the
 * module walks runs. Every case that matters is a case where those two walks
 * could disagree:
 *
 *   - **The first run.** The reference stops its leading-high scan *on* the
 *     first low sample and then sets its baseline, and its edge scans overrun
 *     the edge by one sample. A translation that reads the baseline and not the
 *     overrun concludes the first run counts one short, and that is wrong by a
 *     bit at the frame's head - a different number out of the fold rather than
 *     a refusal. test_the_first_run_is_not_special is where that lives.
 *   - **The last run.** The reference cannot see where the reply's last run
 *     ends, because the line is idle high after it, so it drops the final run
 *     from the measurement and infers its bits from the count left over. The
 *     module counts the final run like any other. test_the_truncated_tail walks
 *     every prefix of a real reply and finds where the two meet.
 *   - **The trailing zeros.** A consequence of the above, found by this file
 *     rather than looked for: the reference refuses a reply whose last group
 *     carries four bits or more, because everything it could not measure is
 *     assumed to be one bit long. A real GCR frame cannot end that way - the
 *     codebook has no code ending in two zeros, so the frame's last group is at
 *     most `10` - and the module does not refuse it, because a run list has the
 *     run in it. Both facts are asserted rather than resolved.
 *
 * What none of this can tell you is whether a port read the pin at three times
 * the bit rate, which is the module's own decision 11 and the same boundary
 * ak_dshot_gcr.h draws around the fold. That needs a scope and an ESC.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tests.h"

#include "../src/core/flight/ak_dshot_capture.h"
#include "../src/core/flight/ak_dshot_gcr.h"

/* A reply of twenty-one levels is at most 21 runs; the longest a single run can
 * be is a whole frame of them, 3*21-1 samples plus the jitter below. Two
 * thousand is generous for a buffer that only ever holds one reply. */
#define SAMPLES_MAX 2048u

/*
 * The reference's scan, transcribed from `decode_bb_bitband`: advance `p` until
 * a sample equals `want`, and stop one sample *past* it.
 *
 * The reference writes this four samples at a time, unrolled and branch-hinted
 * for speed. The unrolling does not move where `p` lands - it stops as soon as
 * one of the four matches - and that is the observation the module's decision 4
 * rests on, so the loop is left plain here and the unrolling is not
 * reproduced. What *is* kept is the `p++` that lands one past the match, which
 * is half of the pair of off-by-ones that cancel.
 *
 * Returning `count` for "ran off the end" collides with "matched the last
 * sample", and the collision is harmless because the reference treats both the
 * same way: its `if (endP > p)` is false either way, so the run is not
 * measured and the loop is over.
 */
static unsigned scan_to(uint8_t want, const uint8_t *s, unsigned count,
                        unsigned p)
{
    while (p < count && s[p] != want) {
        p++;
    }
    return p < count ? p + 1u : count;
}

/* The reference's two lines, as a function of the gap it measured. */
static unsigned ref_len(unsigned measured)
{
    unsigned len = (measured + 1u) / 3u;

    return len > 0u ? len : 1u;
}

/*
 * The answer the reference's walk arrives at, over a flat sample buffer, as
 * twenty-one levels in arrival order. Returns 0 where the reference returns
 * DSHOT_TELEMETRY_NOEDGE.
 *
 * The window is the whole buffer, which is the reference's `count` given a
 * buffer that holds exactly one reply: the reference narrows its scan to
 * MAX_VALID_BBSAMPLES past the start so that a long buffer cannot run away, and
 * that narrowing is a port's business rather than this arithmetic's (the
 * module's decision 6 says the same thing from the other side).
 */
static int oracle_levels(const uint8_t *s, unsigned count, uint8_t *bits)
{
    uint32_t value = 0u;
    unsigned nbits = 0u;
    unsigned p = 0u;

    /* Eliminate the leading high level by looking for the first low sample. */
    p = scan_to(0u, s, count, p);
    if (p >= count) {
        return 0;
    }

    unsigned oldP = p;

    while (p < count) {
        unsigned len;

        /* Look for the next positive edge. */
        p = scan_to(1u, s, count, p);
        if (p >= count) {
            break;
        }
        len = ref_len(p - oldP);
        if (nbits + len > AK_DSHOT_GCR_BITS) {
            return 0; /* the reference's nlen goes negative */
        }
        value <<= len;
        value |= 1u << (len - 1u);
        nbits += len;
        oldP = p;

        /* And then the next zero edge. */
        p = scan_to(0u, s, count, p);
        if (p >= count) {
            break;
        }
        len = ref_len(p - oldP);
        if (nbits + len > AK_DSHOT_GCR_BITS) {
            return 0;
        }
        value <<= len;
        value |= 1u << (len - 1u);
        nbits += len;
        oldP = p;
    }

    if (nbits < 18u) {
        return 0;
    }

    /* Length of last sequence has to be inferred, since the last bit with
     * inverted dshot is high. */
    unsigned nlen = AK_DSHOT_GCR_BITS - nbits;

    if (nlen > 0u) {
        value <<= nlen;
        value |= 1u << (nlen - 1u);
        nbits += nlen;
    }

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)((value >> (AK_DSHOT_GCR_BITS - 1u - i)) & 1u);
    }
    return 1;
}

/*
 * Builds the samples an ESC would put on the wire for twenty-one levels: a run
 * per group of `1` followed by zeros, in order, with the level alternating
 * because that is what a run is - a stretch with no edge in it.
 *
 * `lead` samples of high go in front, which is the line sitting idle before the
 * ESC pulls it. `jitter` adds nought, one or two samples to each run, rotating
 * rather than fixed so that no two runs are perturbed alike: a run of `len`
 * bits is legal at 3*len-1, 3*len and 3*len+1 samples, and a capture never
 * lands on the first of those every time.
 *
 * The levels must begin with a one - every run carries a leading one, so a
 * pattern that began with a zero is not a thing an ESC can send - and the
 * caller is responsible for that. Returns the sample count, or 0 if it would
 * not fit.
 */
static unsigned encode_reply(const uint8_t *bits, unsigned lead,
                             unsigned jitter, uint8_t *s, unsigned max)
{
    unsigned at = 0u;
    unsigned level = 0u;
    unsigned i = 0u;

    if (bits[0] == 0u) {
        return 0u;
    }

    for (unsigned k = 0u; k < lead; k++) {
        if (at >= max) {
            return 0u;
        }
        s[at++] = 1u;
    }

    while (i < AK_DSHOT_GCR_BITS) {
        unsigned len = 1u;
        unsigned n;

        while (i + len < AK_DSHOT_GCR_BITS && bits[i + len] == 0u) {
            len++;
        }

        n = 3u * len - 1u + ((jitter + i) % 3u);

        for (unsigned k = 0u; k < n; k++) {
            if (at >= max) {
                return 0u;
            }
            s[at++] = (uint8_t)level;
        }

        level ^= 1u;
        i += len;
    }

    return at;
}

/* The runs of a sample buffer, which is the port's job and is done here the
 * obvious way: count how many samples each level lasts. */
static unsigned runs_of(const uint8_t *s, unsigned count, ak_dshot_run_t *runs,
                        unsigned max)
{
    unsigned at = 0u;
    unsigned i = 0u;

    while (i < count) {
        unsigned n = 1u;

        while (i + n < count && s[i + n] == s[i]) {
            n++;
        }
        if (at >= max) {
            return at;
        }
        runs[at].level = s[i];
        runs[at].samples = (uint16_t)n;
        at++;
        i += n;
    }

    return at;
}

/* The levels as the twenty-one-bit word the reference assembles: the first
 * level that arrived at the top. */
static uint32_t levels_to_word(const uint8_t *bits)
{
    uint32_t word = 0u;

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        word = (word << 1) | (uint32_t)(bits[i] & 1u);
    }

    return word;
}

static void test_the_law(void)
{
    expect("a run of two samples carries one bit",
           ak_dshot_capture_run_bits(2u) == 1u);
    expect("five samples carry two", ak_dshot_capture_run_bits(5u) == 2u);
    expect("eight samples carry three", ak_dshot_capture_run_bits(8u) == 3u);
    expect("eleven samples carry four", ak_dshot_capture_run_bits(11u) == 4u);

    /* A run of `len` bits is legal at 3len-1, 3len and 3len+1 samples: three
     * samples to the bit, and the edge lands somewhere inside the third. The
     * whole window has to give the same count, and this is the arithmetic the
     * module shares with the reference rather than anything it decided. */
    unsigned in_window = 0u;

    for (unsigned len = 1u; len <= 7u; len++) {
        for (unsigned n = 3u * len - 1u; n <= 3u * len + 1u; n++) {
            if (ak_dshot_capture_run_bits((uint16_t)n) == len) {
                in_window++;
            }
        }
    }
    expect("every length in a bit's own window counts as that many bits, "
           "twenty-one of twenty-one", in_window == 21u);

    expect("a run too short to carry a bit still carries one",
           ak_dshot_capture_run_bits(1u) == 1u &&
           ak_dshot_capture_run_bits(0u) == 1u);
    expect("the longest run a uint16 can hold does not overflow the count",
           ak_dshot_capture_run_bits(0xFFFFu) == 21845u);
}

static void test_the_leading_high(void)
{
    /* The turning frame from test_dshot_gcr.c, the one worked out with a pen:
     * 0x5f4, a 2000 us commutation period, 30000 eRPM. It is used again here
     * because it is a real reply rather than a corner of the field. */
    static const char *const turning = "110101011111110111011";

    uint8_t bits[AK_DSHOT_GCR_BITS];
    uint8_t full[AK_DSHOT_GCR_BITS];
    ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(turning[i] - '0');
    }

    /* The same reply, with the line idle for a different length before the ESC
     * pulls it. Every one has to slice to the same twenty-one levels: the
     * leading high is skipped whole, and a length that varied the frame would
     * mean it was being counted. */
    static const unsigned leads[5] = { 1u, 2u, 3u, 7u, 40u };
    unsigned same = 0u;
    unsigned accepted = 0u;
    unsigned unbuildable = 0u;

    for (unsigned c = 0u; c < 5u; c++) {
        uint8_t samples[SAMPLES_MAX];
        unsigned count = encode_reply(bits, leads[c], 0u, samples, SAMPLES_MAX);

        /* `expect` records and carries on, so a reply that did not build has to
         * be skipped rather than merely noted: the slice below would otherwise
         * run over samples the encoder never wrote, and "five of five" could be
         * reported about four replies and a buffer of whatever was on the stack. */
        if (count == 0u) {
            unbuildable++;
            continue;
        }

        unsigned nruns = runs_of(samples, count, runs,
                                 AK_DSHOT_CAPTURE_RUNS_MAX);
        uint8_t out[AK_DSHOT_GCR_BITS];

        if (ak_dshot_capture_slice(runs, nruns, out) == AK_DSHOT_CAPTURE_OK) {
            accepted++;
            if (levels_to_word(out) == levels_to_word(bits)) {
                same++;
            }
            if (c == 0u) {
                memcpy(full, out, AK_DSHOT_GCR_BITS);
            }
        }
    }
    expect("every reply fits the sample buffer at every lead-in length",
           unbuildable == 0u);
    expect("a leading high is skipped whatever its length, five of five",
           unbuildable == 0u && accepted == 5u && same == 5u);

    /* And the run list really did have a high run at the front - otherwise the
     * case above would pass on a reply with no leading high in it at all. */
    {
        uint8_t samples[SAMPLES_MAX];
        unsigned count = encode_reply(bits, 7u, 0u, samples, SAMPLES_MAX);
        unsigned nruns = runs_of(samples, count, runs, AK_DSHOT_CAPTURE_RUNS_MAX);

        expect("the built reply starts with a run of high, seven samples long",
               nruns > 0u && runs[0].level == 1u && runs[0].samples == 7u);
        expect("and the first run the module counts is the low after it",
               nruns > 1u && runs[1].level == 0u);
    }

    /* A line that never went low: no frame was sent on this wire, or none was
     * answered, and this module cannot tell those apart - which is why the
     * verdict names the observation. */
    {
        uint8_t high[64];
        ak_dshot_run_t one[1];
        uint8_t out[AK_DSHOT_GCR_BITS];

        memset(high, 1, sizeof(high));
        unsigned nruns = runs_of(high, sizeof(high), one, 1u);
        memset(out, 0xA5, sizeof(out));
        expect("a run list that is all high is refused rather than guessed at",
               ak_dshot_capture_slice(one, nruns, out) ==
               AK_DSHOT_CAPTURE_NO_LOW);
        expect("and an empty list is the same refusal",
               ak_dshot_capture_slice(one, 0u, out) ==
               AK_DSHOT_CAPTURE_NO_LOW);
        expect("with the levels left as an empty answer, not stale ones",
               out[0] == 0u && out[AK_DSHOT_GCR_BITS - 1u] == 0u);
    }
}

/*
 * The oracle and the module, on replies built to order.
 *
 * A fixed pseudo-random sequence rather than `rand`, so a failure is the same
 * failure on the next run and can be looked at. Two thousand words is enough
 * that every run structure from one run to twenty-one turns up many times over,
 * and the counters are there because the first draft of this case only compared
 * the words the oracle accepted - a reply the module refused outright scored
 * the same as one it sliced wrongly, and neither was counted. Four counters
 * and four sentences, each naming one way a word can fail to arrive at the end
 * of the loop, because "the two walks disagree" is four different findings.
 */
static void test_the_oracle_agrees(void)
{
    static const unsigned words = 2000u;
    unsigned lcg = 12345u;
    unsigned agreed = 0u;
    unsigned refused_by_reference = 0u;
    unsigned refused_by_module = 0u;
    unsigned unbuildable = 0u;
    unsigned ending_in_three_zeros = 0u;

    for (unsigned w = 0u; w < words; w++) {
        uint8_t bits[AK_DSHOT_GCR_BITS];
        uint8_t samples[SAMPLES_MAX];
        uint8_t from_oracle[AK_DSHOT_GCR_BITS];
        uint8_t from_module[AK_DSHOT_GCR_BITS];
        ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];

        /* A frame always begins with its start bit, so the top level is one. */
        bits[0] = 1u;
        for (unsigned i = 1u; i < AK_DSHOT_GCR_BITS; i++) {
            lcg = lcg * 1103515245u + 12345u;
            bits[i] = (uint8_t)((lcg >> 16) & 1u);
        }
        if (bits[AK_DSHOT_GCR_BITS - 1u] == 0u &&
            bits[AK_DSHOT_GCR_BITS - 2u] == 0u &&
            bits[AK_DSHOT_GCR_BITS - 3u] == 0u) {
            ending_in_three_zeros++;
        }

        lcg = lcg * 1103515245u + 12345u;
        unsigned lead = 1u + (lcg >> 16) % 40u;
        unsigned jitter = (lcg >> 8) % 3u;

        unsigned count = encode_reply(bits, lead, jitter, samples, SAMPLES_MAX);
        if (count == 0u) {
            unbuildable++;
            continue;
        }

        if (!oracle_levels(samples, count, from_oracle)) {
            refused_by_reference++;
            continue;
        }

        unsigned nruns = runs_of(samples, count, runs,
                                 AK_DSHOT_CAPTURE_RUNS_MAX);
        if (ak_dshot_capture_slice(runs, nruns, from_module) !=
            AK_DSHOT_CAPTURE_OK) {
            /* Counted apart from a disagreement, so a module refusal says it
             * was a refusal. Folding the two together is how a case reports
             * "the levels differ" about a reply nothing sliced at all. */
            refused_by_module++;
            continue;
        }

        if (levels_to_word(from_module) == levels_to_word(from_oracle)) {
            agreed++;
        }
    }

    expect("every reply the two thousand words ask for fits the sample buffer",
           unbuildable == 0u);
    expect("the module refuses none of the replies the reference's own walk "
           "reads, and agrees with it on all of them",
           refused_by_module == 0u &&
           agreed + refused_by_reference == words);
    expect("and where the two walks part company is the trailing zeros",
           refused_by_reference == ending_in_three_zeros);
    expect("which is one word in eight, the rate a random word ends that way",
           ending_in_three_zeros > 150u && ending_in_three_zeros < 350u);
}

static void test_the_first_run_is_not_special(void)
{
    /* The reply's head, at the two extremes a run list can present it: a first
     * low run one sample long, which is the shortest a run can be and counts
     * one bit, and a first low run long enough to carry several.
     *
     * The point is not that either decodes - it is that the *same* law applies
     * to the first run as to every other. A translation that carries a phantom
     * correction for the first run (the module's header, decision 4, says why
     * the first draft did) gets a frame sliced a bit late, which is not a
     * refusal: the fold is four bits of parity over sixteen, so a shift by one
     * level changes the symbol boundaries of the whole frame and the reader's
     * answer is a different number or nothing. */
    static const char *const turning = "110101011111110111011";

    uint8_t bits[AK_DSHOT_GCR_BITS];
    ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];
    uint8_t out[AK_DSHOT_GCR_BITS];

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(turning[i] - '0');
    }

    /* A reply whose first group is one bit: the frame's first level is a one
     * followed immediately by another one, so the first run carries one bit.
     * `turning` begins "11", which is exactly that. */
    {
        uint8_t samples[SAMPLES_MAX];
        unsigned count = encode_reply(bits, 4u, 0u, samples, SAMPLES_MAX);
        unsigned nruns = runs_of(samples, count, runs,
                                 AK_DSHOT_CAPTURE_RUNS_MAX);

        expect("a first run of two samples is one bit and not half a bit",
               nruns > 1u && runs[1].samples == 2u &&
               ak_dshot_capture_run_bits(runs[1].samples) == 1u);
        expect("so the frame's first group is still where it was",
               ak_dshot_capture_slice(runs, nruns, out) ==
               AK_DSHOT_CAPTURE_OK &&
               levels_to_word(out) == levels_to_word(bits));
    }

    /* And the same question asked of a frame whose first group is the longest
     * one a GCR symbol has, so the first run is not short by accident. */
    {
        static const char *const long_head = "100001000010000100001";
        uint8_t head[AK_DSHOT_GCR_BITS];
        uint8_t samples[SAMPLES_MAX];

        for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
            head[i] = (uint8_t)(long_head[i] - '0');
        }

        unsigned count = encode_reply(head, 3u, 2u, samples, SAMPLES_MAX);
        unsigned nruns = runs_of(samples, count, runs,
                                 AK_DSHOT_CAPTURE_RUNS_MAX);

        expect("a first run of sixteen samples carries five bits, not four",
               nruns > 1u && runs[1].samples == 3u * 5u - 1u + 2u &&
               ak_dshot_capture_run_bits(runs[1].samples) == 5u);
        expect("and that frame slices back to itself, first group included",
               ak_dshot_capture_slice(runs, nruns, out) ==
               AK_DSHOT_CAPTURE_OK && levels_to_word(out) == levels_to_word(head));
    }
}

static void test_the_truncated_tail(void)
{
    /* Every prefix of a reply's run list, which is what a port's DMA buffer
     * produces when it hands over less than the whole thing. A prefix carrying
     * eighteen bits or more is a reply with its tail inferred, and has to slice
     * to the same twenty-one levels as the whole thing; a prefix carrying fewer
     * is not a reply at all.
     *
     * Eighteen is the reference's number and the module's, and the boundary is
     * walked here rather than asserted at one point: the case below fails on
     * either side of it. */
    static const char *const turning = "110101011111110111011";

    uint8_t bits[AK_DSHOT_GCR_BITS];
    uint8_t samples[SAMPLES_MAX];
    ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];
    uint8_t full[AK_DSHOT_GCR_BITS];

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(turning[i] - '0');
    }

    /* No leading high in this list, so run zero is the reply's own first run
     * and every prefix's bit count is the plain sum of what it holds. A leading
     * high run is a run the module skips by design (decision 3), so leaving one
     * in would put a run in the prefix sums that the module never reads - which
     * is what this case did in its first draft, and it is the kind of bookkeeping
     * error that makes a test agree with itself. test_the_leading_high above is
     * where a leading high is exercised. */
    unsigned count = encode_reply(bits, 0u, 0u, samples, SAMPLES_MAX);
    unsigned nruns = runs_of(samples, count, runs, AK_DSHOT_CAPTURE_RUNS_MAX);

    expect("the reply's run list begins at its first low run",
           nruns > 0u && runs[0].level == 0u);

    expect("the whole reply slices", ak_dshot_capture_slice(runs, nruns, full) ==
           AK_DSHOT_CAPTURE_OK);

    unsigned sent = 0u;
    unsigned long_enough = 0u;
    unsigned short_refused = 0u;
    unsigned same_as_full = 0u;
    unsigned cut_the_last_run = 0u;
    unsigned last_bits = ak_dshot_capture_run_bits(runs[nruns - 1u].samples);

    for (unsigned k = 1u; k <= nruns; k++) {
        unsigned carried = 0u;
        uint8_t out[AK_DSHOT_GCR_BITS];
        ak_dshot_capture_t verdict;

        for (unsigned i = 0u; i < k; i++) {
            carried += ak_dshot_capture_run_bits(runs[i].samples);
        }

        verdict = ak_dshot_capture_slice(runs, k, out);

        if (carried >= AK_DSHOT_CAPTURE_MIN_BITS) {
            sent++;
            if (verdict == AK_DSHOT_CAPTURE_OK) {
                long_enough++;
            }
            if (verdict == AK_DSHOT_CAPTURE_OK &&
                levels_to_word(out) == levels_to_word(full)) {
                same_as_full++;
            }
            if (AK_DSHOT_GCR_BITS - carried == last_bits) {
                cut_the_last_run++;
            }
        } else if (verdict == AK_DSHOT_CAPTURE_TOO_FEW_BITS) {
            short_refused++;
        }
    }

    printf("  ....     the reply is %u runs; %u of the %u prefixes carry "
           "eighteen bits or more and all %u are accepted. %u slice back to "
           "the whole reply, and %u of those cut off the last run and nothing "
           "else - so of the %u prefixes that carry enough bits, the whole "
           "reply and the one-cut-short prefix reproduce it, and %u do not\n",
           nruns, sent, nruns, long_enough, same_as_full, cut_the_last_run,
           sent, sent - same_as_full);

    expect("every prefix carrying eighteen bits or more is accepted",
           long_enough > 0u && long_enough == sent);
    expect("and every prefix short of eighteen bits is refused as too few",
           short_refused > 0u && short_refused + sent == nruns);
    /* The inference is one group wide, which is the whole of what it can be:
     * the module is told the reply is twenty-one bits and hands the missing
     * ones back as a single 'one and zeros' - which is what a run carries, and
     * is exactly right for the one case it was written for, a capture whose
     * buffer ends at the reply's last run. The count above is what it costs: a
     * buffer that ends even one group earlier leaves the module reconstructing
     * bits that never arrived, and nothing in a run list can tell that from a
     * short reply. That is decision 11's boundary, and this is the line it
     * draws. */
    expect("the whole reply and the prefix that cuts off its last run and "
           "nothing else both slice to the reply, level for level",
           cut_the_last_run == 1u && same_as_full == cut_the_last_run + 1u);
    expect("and a prefix that cuts off more is accepted and is not the reply",
           sent == same_as_full + 1u);
}

static void test_the_refusals(void)
{
    ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];
    uint8_t bits[AK_DSHOT_GCR_BITS];

    /* More bits than a reply can hold. Twenty bits in the first run, then a run
     * long enough to carry two more: the reference reaches the same verdict by
     * a different road - its `nlen = 21 - bits` goes negative - and both
     * refuse. */
    runs[0].level = 0u;
    runs[0].samples = (uint16_t)(3u * 20u - 1u); /* twenty bits, clamped to 21 */
    runs[1].level = 1u;
    runs[1].samples = 5u; /* two more */

    memset(bits, 0xA5, sizeof(bits));
    expect("a run list carrying more bits than a reply holds is refused",
           ak_dshot_capture_slice(runs, 2u, bits) ==
           AK_DSHOT_CAPTURE_TOO_MANY_BITS);
    expect("and the refusal still hands back the part that arrived",
           bits[0] == 1u && bits[19] == 0u && bits[20] == 0u);

    /* Exactly at the boundary instead: the same twenty bits, then a run that
     * carries the last one. A reply of twenty-one bits is a reply. */
    runs[0].samples = (uint16_t)(3u * 20u - 1u);
    runs[1].samples = 2u; /* one bit */
    expect("a run list carrying exactly twenty-one bits is accepted",
           ak_dshot_capture_slice(runs, 2u, bits) == AK_DSHOT_CAPTURE_OK);
    expect("and the twenty-first bit is the one that run carried",
           bits[20] == 1u);

    /* A single run carrying the whole frame. There is no edge in it, so no ESC
     * sent it, but the module's job is the arithmetic and the arithmetic says
     * twenty-one bits in one run is twenty-one bits. The reference refuses this
     * shape - it has nothing left to infer from - which is the divergence the
     * header names rather than hides. */
    runs[0].level = 0u;
    runs[0].samples = (uint16_t)(3u * 21u - 1u);
    expect("one run carrying the whole frame is twenty-one bits",
           ak_dshot_capture_slice(runs, 1u, bits) == AK_DSHOT_CAPTURE_OK);
    expect("and it is a one followed by twenty zeros",
           bits[0] == 1u && bits[1] == 0u && bits[20] == 0u);

    /* And the greatest number of runs a reply can be made of: twenty-one runs of
     * one bit each, which is a wire that alternates on every bit. Every one of
     * them carries a `1`, so the reply comes out as twenty-one ones - which is
     * decision 1 in one line. The levels alternate and the bits do not. */
    for (unsigned i = 0u; i < 21u; i++) {
        runs[i].level = (uint8_t)(i & 1u);
        runs[i].samples = 2u;
    }
    expect("twenty-one runs of one bit each is a full reply",
           ak_dshot_capture_slice(runs, 21u, bits) == AK_DSHOT_CAPTURE_OK);
    expect("and a wire that alternates on every bit carries twenty-one ones",
           bits[0] == 1u && bits[1] == 1u && bits[10] == 1u && bits[20] == 1u);

    /* And what a port that hands over the idle line produces: a reply's runs
     * *followed by more runs* that belong to nothing, because the pin is idle
     * high after the reply and the capture keeps making runs of it. Decision 6
     * says the frame ends at twenty-one bits and those runs are not read, and
     * TOO_MANY is for a run that *crosses* the boundary rather than one that
     * arrives after it.
     *
     * This case exists because the first draft of the suite did not have it and
     * the check was therefore decorative: with the end-of-frame rule deleted
     * from ak_dshot_capture.c the whole suite still passed, because every other
     * case in this file stops its run list at or before the frame's last bit and
     * a run that *crosses* twenty-one is refused either way. The distinction is
     * real - an idle line is the normal shape of a port's buffer and a crossing
     * run is a malformed capture - so it gets a case. */
    runs[0].level = 0u;
    runs[0].samples = (uint16_t)(3u * 20u - 1u); /* twenty bits */
    runs[1].level = 1u;
    runs[1].samples = 2u;                        /* the twenty-first */
    runs[2].level = 0u;
    runs[2].samples = 40u;                       /* the idle high line, as runs */
    runs[3].level = 1u;
    runs[3].samples = 400u;

    uint8_t with_idle[AK_DSHOT_GCR_BITS];
    expect("a run list that runs on past the reply is still a reply",
           ak_dshot_capture_slice(runs, 4u, with_idle) == AK_DSHOT_CAPTURE_OK);
    expect("and the runs after the frame are not read at all",
           with_idle[20] == 1u &&
           ak_dshot_capture_slice(runs, 2u, bits) == AK_DSHOT_CAPTURE_OK &&
           memcmp(bits, with_idle, AK_DSHOT_GCR_BITS) == 0);

    /* The other side of the same line, so the pair is what is being asserted:
     * the *same* twenty bits and then a run that would carry the twenty-second
     * and twenty-third, which is a capture that does not describe a frame. */
    runs[1].samples = 5u;
    expect("but a single run that crosses the reply's end is refused",
           ak_dshot_capture_slice(runs, 2u, bits) ==
           AK_DSHOT_CAPTURE_TOO_MANY_BITS);
}

static void test_the_chain(void)
{
    /* Runs in, an rpm out, for the two replies worked out with a pen in
     * test_dshot_gcr.c. That file holds the levels against the arithmetic; this
     * one holds the levels the *capture* half produces against the same two
     * numbers, so the two halves of phase 3.1 are driven from one input and
     * have to agree about it. */
    static const char *const stopped = "101111011110111111001";
    static const char *const turning = "110101011111110111011";

    uint8_t bits[AK_DSHOT_GCR_BITS];
    uint8_t samples[SAMPLES_MAX];
    ak_dshot_run_t runs[AK_DSHOT_CAPTURE_RUNS_MAX];
    uint8_t out[AK_DSHOT_GCR_BITS];
    uint16_t value = 0u;
    uint32_t erpm = 0u;

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(stopped[i] - '0');
    }

    unsigned count = encode_reply(bits, 6u, 1u, samples, SAMPLES_MAX);
    unsigned nruns = runs_of(samples, count, runs, AK_DSHOT_CAPTURE_RUNS_MAX);

    expect("the stopped frame comes off the wire as runs",
           ak_dshot_capture_slice(runs, nruns, out) == AK_DSHOT_CAPTURE_OK);
    expect("and decodes to the value that means not turning",
           ak_dshot_gcr_decode(out, &value) == AK_DSHOT_GCR_OK &&
           value == 0x0FFFu);
    expect("which is no eRPM and no period",
           ak_dshot_erpm_from_value(value, &erpm) == AK_DSHOT_ERPM_STOPPED &&
           erpm == 0u);

    for (unsigned i = 0u; i < AK_DSHOT_GCR_BITS; i++) {
        bits[i] = (uint8_t)(turning[i] - '0');
    }

    count = encode_reply(bits, 9u, 2u, samples, SAMPLES_MAX);
    nruns = runs_of(samples, count, runs, AK_DSHOT_CAPTURE_RUNS_MAX);
    value = 0u;
    erpm = 0u;

    expect("the turning frame comes off the wire as runs",
           ak_dshot_capture_slice(runs, nruns, out) == AK_DSHOT_CAPTURE_OK);
    expect("and decodes to 0x5f4, the 2000 us period",
           ak_dshot_gcr_decode(out, &value) == AK_DSHOT_GCR_OK &&
           value == 0x5F4u && ak_dshot_period_us(value) == 2000u);
    expect("which is 30000 eRPM and 4285 rpm on a 14-pole motor",
           ak_dshot_erpm_from_value(value, &erpm) == AK_DSHOT_ERPM_TURNING &&
           erpm == 30000u && ak_dshot_rpm(erpm, 14u) == 4285u);
}

void test_dshot_capture(void)
{
    test_the_law();
    test_the_leading_high();
    test_the_oracle_agrees();
    test_the_first_run_is_not_special();
    test_the_truncated_tail();
    test_the_refusals();
    test_the_chain();
}
