/*
 * The loop profiler, driven by exact cycle counts.
 *
 * Every number ak_perf reports is a claim about the aircraft's own time budget,
 * so every one of them is checked here against arithmetic a reader can do in
 * their head rather than against a tolerance. The counter and the clock are
 * both modelled (tests/host_cycles_model.h), which is what makes that possible:
 * a section that is fed 16 800 cycles at 168 cycles/us cost 100 microseconds,
 * and the report has to say exactly that.
 *
 * Three cases that cannot be reached on a bench are here, and they are the
 * reason this is a file rather than a paragraph in a bring-up checklist: an
 * interval that straddles the counter's 32-bit wrap, a port that cannot convert
 * cycles to time at all, and a profiler that has never been initialised.
 *
 * The last of those is why test_before_any_init runs first and calls nothing
 * that initialises. `ak_perf_init` sets a static flag and there is no call that
 * clears it, so "before any init" is a state this process is in exactly once.
 * If another test file ever drives the profiler, that ordering stops meaning
 * what it says - which is worth knowing before it happens rather than after.
 */

#include <stddef.h>
#include <string.h>

#include "host_cycles_model.h"
#include "tests.h"

#include "../src/core/ak_perf.h"

/* The modelled clock. Both ports run at 168 MHz, so this is the real rate and
 * not a convenient one; a test that wanted 1 cycle/us would be testing a part
 * nobody has. */
#define PER_US 168u

/* One millisecond at PER_US. AK_FLIGHT_LOOP_MS is 1. The snapshot reports what
 * ak_perf read rather than this file assuming it, so the constant is only used
 * to build inputs, and the tests assert the nominal period it produces. */
#define SLOT_CYCLES (1000u * PER_US)

static void fresh(void)
{
    host_cycles_model_reset();
    ak_perf_init();
}

/* Run one closed period of `cycles` with no sections stamped in it, from
 * wherever the counter now stands. */
static void run_loop(uint32_t cycles)
{
    ak_perf_loop_begin(host_cycles_now());
    host_cycles_advance(cycles);
    ak_perf_loop_end();
}

/*
 * A loop whose only stamped section is `phase`, costing `cycles`, with the rest
 * of the period unstamped.
 */
static void run_loop_with(uint32_t cycles, ak_perf_section_t phase,
                          uint32_t section_cycles)
{
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(phase);
    host_cycles_advance(section_cycles);
    ak_perf_phase(AK_PERF_NONE);
    host_cycles_advance(cycles - section_cycles);
    ak_perf_loop_end();
}

/*
 * Before anything initialises it, the profiler is silent rather than wrong.
 *
 * The state this guards is the one a flight firmware is in between reset and
 * the first call: every counter at zero, no nominal period yet. A loop bracket
 * that closed here would measure against a nominal period of zero and report
 * every loop as maximally jittery, and a phase mark would attribute time to a
 * loop count that does not exist. Reporting nothing is the only honest answer,
 * and it is the answer that has to be checked, because nothing on a bench ever
 * sits in this state long enough to notice.
 */
static void test_before_any_init(void)
{
    ak_perf_snapshot_t s;

    memset(&s, 0xA5, sizeof s);
    ak_perf_snapshot(&s);
    /* The field a caller has to look at before it quotes any of the others:
     * a window of zeros from a profiler that never started says "the loop is
     * costing nothing", which is the opposite of what it means. */
    expect("it says it was never started", s.started == 0);
    expect("no loops before init", s.loops == 0u);
    expect("and no nominal period to measure against", s.nominal_us == 0u);
    expect("every field was written", s.period_max_us == 0u && s.late == 0u);

    /* Brackets and phase marks before init are ignored, not recorded against
     * nothing. */
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(AK_PERF_PID);
    host_cycles_advance(SLOT_CYCLES);
    ak_perf_phase(AK_PERF_NONE);
    host_cycles_advance(SLOT_CYCLES);
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    expect("an uninitialised profiler counts no loop", s.loops == 0u);
    expect("and records no section", s.section_avg_ns[AK_PERF_PID] == 0u);
    expect("nor a worst run", s.section_max_us[AK_PERF_PID] == 0u);

    expect("and there is no window to reset", ak_perf_reset() == 0);
}

/*
 * The five sections the roadmap's acceptance test names, in the order it names
 * them. Checked here because they are the vocabulary the console and the
 * protocol both speak, and a rename that reached only one of the three would
 * leave a report nobody could match to a budget line.
 *
 * The order is also the wire's: the protocol sends the sections as an array, so
 * two builds that disagreed about the numbering would produce a report that
 * parsed and lied.
 */
static void test_section_names(void)
{
    /* The whole name, not its first letter. It was the first letter for a
     * while, and that is exactly the check that lets one side of a shared
     * vocabulary be reworded: `imu read` and `imu` both start with `i`, so the
     * console said one thing and every client said the other for as long as
     * nothing compared them. `make proto-test` compares the console's report to
     * the wire's list now, and this is the half of it that runs without a
     * process. */
    expect("imu", strcmp(ak_perf_section_name(AK_PERF_IMU), "imu") == 0);
    expect("estimator",
           strcmp(ak_perf_section_name(AK_PERF_ESTIMATOR), "estimator") == 0);
    expect("pid", strcmp(ak_perf_section_name(AK_PERF_PID), "pid") == 0);
    expect("mixer", strcmp(ak_perf_section_name(AK_PERF_MIXER), "mixer") == 0);
    expect("output",
           strcmp(ak_perf_section_name(AK_PERF_OUTPUT), "output") == 0);
    /* Between sections is not an unnamed thing: it is the loop's own work that
     * nobody divided up, and it has a word. */
    expect("the unstamped time has a name too",
           strcmp(ak_perf_section_name(AK_PERF_NONE), "other") == 0);

    expect("imu is the first section, not the none slot", AK_PERF_IMU == 1);
    expect("and the five are in the order the roadmap names them",
           AK_PERF_IMU + 1 == AK_PERF_ESTIMATOR &&
           AK_PERF_ESTIMATOR + 1 == AK_PERF_PID &&
           AK_PERF_PID + 1 == AK_PERF_MIXER &&
           AK_PERF_MIXER + 1 == AK_PERF_OUTPUT);

    /* Out of range is a programming error, not a section, and it must not walk
     * off the end of the table. */
    expect("past the end is not a name",
           ak_perf_section_name(AK_PERF_SECTIONS)[0] == '?');
    expect("a wild index is not a name either",
           ak_perf_section_name((ak_perf_section_t)99)[0] == '?');
}

/*
 * A section's time is the cycles between the phase marks around it, converted
 * at the port's clock and averaged over the *loops*, not over the times it ran.
 */
static void test_section_time_is_exact(void)
{
    ak_perf_snapshot_t s;

    fresh();

    /* One loop: the IMU read costs 16 800 cycles, which is 100 us exactly, and
     * the rest of the period is nobody's. */
    run_loop_with(SLOT_CYCLES, AK_PERF_IMU, 16800u);

    ak_perf_snapshot(&s);
    expect("one loop closed", s.loops == 1u);
    expect("100 us in the imu read", s.section_avg_ns[AK_PERF_IMU] == 100000u);
    expect("the worst run is the only run", s.section_max_us[AK_PERF_IMU] == 100u);

    /* A section that did not run is zero rather than a stale value. */
    expect("the mixer never ran", s.section_avg_ns[AK_PERF_MIXER] == 0u);
    expect("and its maximum is zero", s.section_max_us[AK_PERF_MIXER] == 0u);

    /* The unstamped slot never accumulates anything: AK_PERF_NONE closes a
     * section, it does not open one. */
    expect("the unstamped time is charged to nobody",
           s.section_avg_ns[AK_PERF_NONE] == 0u &&
           s.section_max_us[AK_PERF_NONE] == 0u);

    /* A phase out of range closes the open section and opens nothing, rather
     * than indexing past the array. The write it would otherwise do is out of
     * bounds, so the suite's sanitizer build is what catches that; here the
     * check is that no section moved. */
    {
        ak_perf_snapshot_t before;
        int unchanged = 1;

        ak_perf_snapshot(&before);
        ak_perf_loop_begin(host_cycles_now());
        ak_perf_phase((ak_perf_section_t)99);
        host_cycles_advance(SLOT_CYCLES);
        ak_perf_loop_end();
        ak_perf_snapshot(&s);
        for (unsigned i = 0; i < (unsigned)AK_PERF_SECTIONS; i++) {
            /* The *maximum* is the comparison that matters: the average moves
             * by design, because a loop with no sections in it divides the same
             * cycles by a larger count. A maximum that moved would mean the
             * wild index was written somewhere. */
            if (s.section_max_us[i] != before.section_max_us[i]) {
                unchanged = 0;
            }
        }
        expect("a phase out of range writes no section", unchanged);
        expect("and the loop it was in still closed", s.loops == before.loops + 1u);
    }
}

/*
 * The average is per loop. A section that runs on one loop in four costs a
 * quarter of its own time against the budget, and a report that divided by the
 * number of times it ran would show a section that is free four times out of
 * five as if it were expensive every time.
 */
static void test_sections_average_over_loops_not_runs(void)
{
    ak_perf_snapshot_t s;
    unsigned i;

    fresh();

    /* Four loops. The estimator runs once, for 6720 cycles = 40 us; the other
     * three loops it does not run at all. */
    for (i = 0u; i < 4u; i++) {
        if (i == 0u) {
            run_loop_with(SLOT_CYCLES, AK_PERF_ESTIMATOR, 6720u);
        } else {
            run_loop(SLOT_CYCLES);
        }
    }

    ak_perf_snapshot(&s);
    expect("four loops closed", s.loops == 4u);
    /* 40 us over four loops is 10 us a loop. */
    expect("the estimator costs a quarter of its run per loop",
           s.section_avg_ns[AK_PERF_ESTIMATOR] == 10000u);
    /* But the worst single run is the 40 us it actually took. */
    expect("the worst run is the run, not the average",
           s.section_max_us[AK_PERF_ESTIMATOR] == 40u);
}

/*
 * The load figure counts the instrumented sections against the nominal slot and
 * does not pretend to know about the rest of the loop.
 */
static void test_load_is_the_stamped_sections(void)
{
    ak_perf_snapshot_t s;

    fresh();

    /* A tenth of the slot stamped: 16 800 of 168 000 cycles. */
    run_loop_with(SLOT_CYCLES, AK_PERF_OUTPUT, 16800u);

    ak_perf_snapshot(&s);
    expect("the nominal period is the loop's own", s.nominal_us == 1000u);
    expect("a tenth of the slot is 100 per-mille", s.load_permille == 100u);
}

/*
 * Phase marks are what decide where one section ends, so the boundaries have to
 * be exact: the estimator's cycles stop at the mark that starts the PID's, and
 * nothing double-counts the instant in between.
 */
static void test_phase_boundaries_do_not_overlap(void)
{
    ak_perf_snapshot_t s;

    fresh();

    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(AK_PERF_ESTIMATOR);
    host_cycles_advance(3360u);  /* 20 us */
    ak_perf_phase(AK_PERF_PID);
    host_cycles_advance(1680u);  /* 10 us */
    ak_perf_phase(AK_PERF_MIXER);
    host_cycles_advance(840u);   /* 5 us */
    ak_perf_phase(AK_PERF_OUTPUT);
    host_cycles_advance(168u);   /* 1 us */
    ak_perf_phase(AK_PERF_NONE);
    host_cycles_advance(1000u);  /* nobody's */
    ak_perf_loop_end();

    ak_perf_snapshot(&s);
    expect("the estimator is 20 us", s.section_avg_ns[AK_PERF_ESTIMATOR] == 20000u);
    expect("the pid is 10 us", s.section_avg_ns[AK_PERF_PID] == 10000u);
    expect("the mixer is 5 us", s.section_avg_ns[AK_PERF_MIXER] == 5000u);
    expect("the output is 1 us", s.section_avg_ns[AK_PERF_OUTPUT] == 1000u);
    /* 36 us of a 1000 us slot, and the 1000 cycles of nobody's time are not in
     * it: 36 000 ns / 1 000 000 ns. */
    expect("the unstamped tail is not in the load", s.load_permille == 36u);
}

/*
 * A section still open when the period closes is charged to that period and
 * does not leak into the next one.
 *
 * This is the case the phase design exists for. A begin/end pair would have a
 * caller forget the end, and the section would then read as having run for the
 * rest of the mission - a large wrong number wearing the shape of a small
 * plausible one, on the one number a person is comparing to a budget.
 */
static void test_an_open_section_is_closed_by_the_period(void)
{
    ak_perf_snapshot_t s;

    fresh();

    /* The PID is opened and never closed. */
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(AK_PERF_PID);
    host_cycles_advance(1680u); /* 10 us */
    ak_perf_loop_end();         /* closes the PID, then the period */

    ak_perf_snapshot(&s);
    expect("the loop closed", s.loops == 1u);
    expect("and the open section was charged", s.section_avg_ns[AK_PERF_PID] == 10000u);

    /* The next loop is clean: the PID does not run in it, so its average over
     * the two loops is 5 us - and its *worst run* is still the 10 us it was. */
    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("two loops now", s.loops == 2u);
    expect("the average halves over the loop that did not run it",
           s.section_avg_ns[AK_PERF_PID] == 5000u);
    expect("but the worst run is unchanged", s.section_max_us[AK_PERF_PID] == 10u);

    /* The exact 5 us is the check that loop two did not inherit the open
     * section. Had it, the PID would have been charged loop two's whole
     * 168 000 cycles as well, and the average would read 505 000 ns rather
     * than 5 000 - a wrong number large enough to look like a real one. */
    expect("loop two did not inherit the open section",
           s.section_avg_ns[AK_PERF_PID] == 5000u);
}

/*
 * A phase mark outside a period is dropped. The flight step is called on its
 * own in host tests and by the simulator without the loop's bracket around it,
 * and attributing those marks to a loop that does not exist would put time into
 * an average with no denominator.
 */
static void test_a_phase_outside_a_period_is_dropped(void)
{
    ak_perf_snapshot_t s;

    fresh();

    ak_perf_phase(AK_PERF_MIXER);
    host_cycles_advance(16800u);
    ak_perf_phase(AK_PERF_NONE);

    ak_perf_snapshot(&s);
    expect("no loop was invented", s.loops == 0u);
    expect("and no section was recorded", s.section_max_us[AK_PERF_MIXER] == 0u);

    /* The next real loop is unaffected. */
    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("the next loop is counted on its own", s.loops == 1u);
    expect("and the mixer is still zero", s.section_avg_ns[AK_PERF_MIXER] == 0u);
}

/*
 * The period, and jitter as the distance from the nominal period on *either*
 * side. A loop that came back early is a clock running fast, which is the same
 * class of fault as one running slow, and a report that folded the early half
 * into zero would hide it.
 */
static void test_jitter_is_two_sided(void)
{
    ak_perf_snapshot_t s;

    fresh();

    run_loop(SLOT_CYCLES);                 /* exactly nominal */
    run_loop(SLOT_CYCLES + 30u * PER_US);  /* 30 us late */
    run_loop(SLOT_CYCLES - 20u * PER_US);  /* 20 us early */

    ak_perf_snapshot(&s);
    expect("three loops", s.loops == 3u);
    expect("all three of them measured", s.samples == 3u);
    expect("the last period is the last one", s.period_last_us == 980u);
    expect("the shortest period is the early one", s.period_min_us == 980u);
    expect("the longest is the late one", s.period_max_us == 1030u);
    expect("jitter is the distance, not the sign", s.jitter_max_us == 30u);
}

/*
 * A late loop is one that overran the nominal period by more than the slack.
 * The slack is a firmware constant, so this checks the boundary is where the
 * code says it is rather than where a test guessed.
 */
static void test_late_counts_overruns(void)
{
    ak_perf_snapshot_t s;

    fresh();

    run_loop(SLOT_CYCLES);                  /* on time */
    run_loop(SLOT_CYCLES + 99u * PER_US);   /* inside the slack */
    run_loop(SLOT_CYCLES + 101u * PER_US);  /* past it */
    run_loop(SLOT_CYCLES + 500u * PER_US);  /* plainly late */

    ak_perf_snapshot(&s);
    expect("four loops", s.loops == 4u);
    expect("two overran the slack", s.late == 2u);
}

/*
 * Phase 1.4: the nominal period is a number the aircraft states, not the
 * compile-time constant it used to be.
 *
 * `ak_perf_init` seeds the nominal from that constant, which is right for a
 * loop nobody has said otherwise about and wrong the moment a board is at four
 * kilohertz: measuring jitter against a millisecond there would report every
 * period as three quarters of a millisecond short, which is a fabricated
 * number in the one place this file is written not to produce them. So the
 * nominal follows the loop, and the late threshold follows the nominal for the
 * reason the constant's comment gives.
 */
static void test_the_nominal_period_follows_the_loop(void)
{
    ak_perf_snapshot_t s;

    fresh();
    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("an untouched profiler measures against the compile-time period",
           s.nominal_us == 1000u);

    /* A four-kilohertz loop. A period of 250 us is on time there and would be
     * 750 us of jitter against the nominal it booted with. */
    ak_perf_set_nominal_us(250u);
    for (int i = 0; i < 8; i++) {
        run_loop(250u * PER_US);
    }
    ak_perf_snapshot(&s);
    expect("a four-kilohertz nominal is what jitter is measured against",
           s.nominal_us == 250u && s.jitter_max_us == 0u && s.jitter_p99_us == 0u);

    /* The boundary is a tenth of 250, so twenty-four over is inside it and
     * twenty-six is past it - numbers that the flat hundred would have called
     * on time and these do not. */
    run_loop(274u * PER_US);
    ak_perf_snapshot(&s);
    expect("a period inside a tenth of the nominal is not late",
           s.jitter_max_us == 24u && s.late == 0u);

    run_loop(276u * PER_US);
    ak_perf_snapshot(&s);
    expect("and one past it is", s.jitter_max_us == 26u && s.late == 1u);

    /* Zero is refused: it is not "the loop stopped", it is a period this has no
     * answer for, and keeping the last real one is the only honest move. */
    ak_perf_set_nominal_us(0u);
    ak_perf_snapshot(&s);
    expect("a zero nominal is refused rather than stored", s.nominal_us == 250u);

    /* And the threshold really did move with the period: 350 us is exactly a
     * hundred over the nominal, which the flat hundred counted as on time and
     * this does not. */
    run_loop(350u * PER_US);
    ak_perf_snapshot(&s);
    expect("a hundred microseconds over a four-kilohertz period is late",
           s.late == 2u && s.jitter_max_us == 100u);
}

/*
 * The percentiles come from the histogram over every loop since the reset, so
 * they are exact to the microsecond the bins are wide.
 *
 * A hundred loops: ninety-eight exactly on time, two fifty microseconds late.
 * p50 is 0 - half the loops were on time - and p99 is 50, because 99% of them
 * are at or below that and only 98% are at or below 0. The two being different
 * is the whole assertion: a p99 that had quietly become a p50 would read 0
 * here and nobody would notice.
 */
static void test_percentiles(void)
{
    ak_perf_snapshot_t s;
    unsigned i;

    fresh();
    for (i = 0u; i < 98u; i++) {
        run_loop(SLOT_CYCLES);
    }
    for (i = 0u; i < 2u; i++) {
        run_loop(SLOT_CYCLES + 50u * PER_US);
    }

    ak_perf_snapshot(&s);
    expect("a hundred loops", s.loops == 100u);
    expect("p50 is the on-time value", s.jitter_p50_us == 0u);
    expect("p99 catches the tail", s.jitter_p99_us == 50u);
    expect("and the maximum is the worst", s.jitter_max_us == 50u);
}

/*
 * Jitter past the last bin is counted, not clipped into it. A p99 that
 * saturated would report a loop that stalled for a millisecond as if it had
 * been 255 microseconds late - a number small enough to be believed.
 */
static void test_jitter_overflow_is_a_count(void)
{
    ak_perf_snapshot_t s;

    fresh();
    run_loop(SLOT_CYCLES + 300u * PER_US); /* 300 us: past 255 bins */

    ak_perf_snapshot(&s);
    expect("the overflow was counted", s.jitter_over == 1u);
    expect("the maximum bin is the last one", s.jitter_max_us == 255u);
    expect("the period still says the truth", s.period_max_us == 1300u);
}

/*
 * The wrap. The counter is 32 bits and free-running, so an interval that
 * straddles 2^32 is ordinary - and an implementation that compared the two
 * stamps with `<` would report it as about four billion microseconds.
 *
 * Start 10 000 cycles short of the wrap and end 10 000 cycles past it: the
 * interval is 20 000 cycles, whatever the absolute numbers are.
 */
static void test_interval_survives_the_wrap(void)
{
    ak_perf_snapshot_t s;

    fresh();

    host_cycles_set(0xFFFFFFFFu - 9999u);
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(AK_PERF_PID);
    host_cycles_advance(20000u); /* wraps */
    ak_perf_loop_end();

    ak_perf_snapshot(&s);
    expect("the loop was measured, not abandoned", s.loops == 1u);
    /* 20 000 cycles at 168 cycles/us is 119 us. Read against a comparison of
     * stamps this would be about four billion - the number a `<` on two cycle
     * counts produces across a wrap. */
    expect("the interval is the subtraction, not the distance between values",
           s.period_last_us == 119u);
    expect("the minimum agrees", s.period_min_us == 119u);
    expect("the maximum too", s.period_max_us == 119u);
    /* And the same subtraction is what the section used, so it is 119 us as
     * well rather than a four-billion-cycle run divided down. */
    expect("a section across the wrap is measured the same way",
           s.section_avg_ns[AK_PERF_PID] == (20000u * 1000u) / PER_US);
    /* The jitter is 881 us short of nominal, which is past the last histogram
     * bin: counted separately, and the bin value is the last one rather than a
     * four-billion-microsecond number that would overflow a uint16. */
    expect("an 881 us miss is counted as an overflow, not wrapped",
           s.jitter_over == 1u && s.jitter_max_us == 255u);
}

/*
 * A port that cannot convert cycles to time reports no durations at all - not
 * zero microseconds, which would read as instantaneous work and would be a
 * fabrication. It still counts the loops, because counting them needs no clock.
 */
static void test_a_port_that_cannot_measure_says_so(void)
{
    ak_perf_snapshot_t s;

    fresh();
    host_cycles_set_per_us(0u);

    run_loop_with(SLOT_CYCLES, AK_PERF_IMU, 16800u);

    ak_perf_snapshot(&s);
    expect("the loop is still counted", s.loops == 1u);
    /* And the two counts are different, which is what says so on a screen: the
     * board is closing loops and measuring none of them. */
    expect("but none of them was measured", s.samples == 0u);
    expect("the period is unmeasured", s.period_last_us == 0u);
    expect("the minimum is unmeasured too", s.period_min_us == 0u);
    expect("the section average is unmeasured", s.section_avg_ns[AK_PERF_IMU] == 0u);
    expect("the section maximum is unmeasured", s.section_max_us[AK_PERF_IMU] == 0u);
    /* The percentiles are the ones that were actually wrong before this field
     * existed: an empty histogram walked to its end returned the last bin, so
     * a port that cannot measure reported a p99 of 255 us. */
    expect("the percentiles are unmeasured, not the last bin",
           s.jitter_p50_us == 0u && s.jitter_p99_us == 0u);
    expect("and the load is unmeasured", s.load_permille == 0u);
    /* The one thing that is still true: it did not claim to be late, because it
     * cannot know. */
    expect("nothing was called late", s.late == 0u);
}

/*
 * Brackets that are never closed, or closed twice, contribute nothing rather
 * than contributing a zero. A period that was never closed is not a period of
 * zero microseconds, and averaging it in would drag every number in the report
 * down - including, on a screen, the numbers a person is comparing to a budget.
 */
static void test_unclosed_and_doubled_brackets(void)
{
    ak_perf_snapshot_t s;

    fresh();

    /* A loop opened and never closed. */
    ak_perf_loop_begin(host_cycles_now());
    host_cycles_advance(SLOT_CYCLES);

    ak_perf_snapshot(&s);
    expect("an unclosed loop is not a loop", s.loops == 0u);
    expect("and it is not a period", s.period_last_us == 0u);

    /* Closing it twice must count once. */
    ak_perf_loop_end();
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    expect("the second close is not a second loop", s.loops == 1u);

    /* An end with no begin is not a third. */
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    expect("still one loop", s.loops == 1u);

    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("the second loop closed", s.loops == 2u);

    /* Opening a period while one is already open restarts it rather than
     * counting two: the second begin is a loop that never ended, and it is the
     * one that closes. */
    ak_perf_loop_begin(host_cycles_now());
    host_cycles_advance(SLOT_CYCLES);
    ak_perf_loop_begin(host_cycles_now());
    host_cycles_advance(SLOT_CYCLES);
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    expect("a second begin is not a second loop", s.loops == 3u);
}

/*
 * reset() clears the window and refuses when there is no window to clear. A
 * reset that reported success over an empty report would let a person quote a
 * measurement of nothing.
 */
static void test_reset(void)
{
    ak_perf_snapshot_t s;

    fresh();

    expect("nothing to reset yet", ak_perf_reset() == 0);

    run_loop_with(SLOT_CYCLES + 100u * PER_US, AK_PERF_OUTPUT, 16800u);
    ak_perf_snapshot(&s);
    expect("one loop before the reset", s.loops == 1u);
    expect("with a tail", s.jitter_max_us == 100u);
    expect("and a section", s.section_max_us[AK_PERF_OUTPUT] == 100u);

    expect("the reset took", ak_perf_reset() == 1);
    ak_perf_snapshot(&s);
    expect("the window is empty", s.loops == 0u);
    expect("the measurements are gone with it", s.samples == 0u);
    expect("the tail is gone", s.jitter_max_us == 0u);
    expect("the maximum is gone", s.period_max_us == 0u);
    expect("the sections are gone", s.section_max_us[AK_PERF_OUTPUT] == 0u);
    expect("but the nominal period is still known", s.nominal_us == 1000u);

    /* And the profiler is still running afterwards - a reset that stopped it
     * would look exactly like a board that had stopped closing loops. */
    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("it measures again straight away", s.loops == 1u);
    expect("with the same nominal period", s.nominal_us == 1000u);
    /* A reset clears the window; it does not stop the profiler. The flag is the
     * one field that says which, so an empty window that also claimed not to be
     * running would be a board that had stopped rather than one that was just
     * asked to start over. */
    expect("and it is still a started profiler", s.started == 1);
}

static void test_hardening(void)
{
    ak_perf_snapshot_t s;
    ak_perf_snapshot_t before;

    fresh();
    ak_perf_snapshot(&before);
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase((ak_perf_section_t)-1);
    host_cycles_advance(SLOT_CYCLES);
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    int unchanged = 1;
    for (unsigned i = 0u; i < (unsigned)AK_PERF_SECTIONS; i++) {
        if (s.section_max_us[i] != before.section_max_us[i]) {
            unchanged = 0;
        }
    }
    expect("a negative out-of-range phase writes no section",
           unchanged && s.loops == 1u);

    /* A huge nominal period must not overflow nominal_us + slack into a false
     * late count. */
    fresh();
    ak_perf_set_nominal_us(0xF0000000u);
    run_loop(SLOT_CYCLES);
    ak_perf_snapshot(&s);
    expect("huge nominal period does not wrap late threshold", s.late == 0u);

    /* Very large section duration with 1 cycle/us exceeds UINT32_MAX ns and
     * exceeds UINT32_MAX per-mille at a 500 us slot; both must saturate
     * rather than truncate. */
    fresh();
    host_cycles_set_per_us(1u);
    ak_perf_set_nominal_us(500u);
    ak_perf_loop_begin(host_cycles_now());
    ak_perf_phase(AK_PERF_IMU);
    host_cycles_advance(0xFFFFFF00u);
    ak_perf_phase(AK_PERF_NONE);
    ak_perf_loop_end();
    ak_perf_snapshot(&s);
    expect("section_avg_ns and load_permille saturate at UINT32_MAX",
           s.section_avg_ns[AK_PERF_IMU] == UINT32_MAX &&
               s.load_permille == UINT32_MAX);
}

void test_perf(void)
{
    /* First, and deliberately: see the file header. */
    test_before_any_init();

    test_section_names();
    test_section_time_is_exact();
    test_sections_average_over_loops_not_runs();
    test_load_is_the_stamped_sections();
    test_phase_boundaries_do_not_overlap();
    test_an_open_section_is_closed_by_the_period();
    test_a_phase_outside_a_period_is_dropped();
    test_jitter_is_two_sided();
    test_late_counts_overruns();
    test_the_nominal_period_follows_the_loop();
    test_percentiles();
    test_jitter_overflow_is_a_count();
    test_interval_survives_the_wrap();
    test_a_port_that_cannot_measure_says_so();
    test_unclosed_and_doubled_brackets();
    test_reset();
    test_hardening();
}
