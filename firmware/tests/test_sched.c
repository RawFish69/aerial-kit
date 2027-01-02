/*
 * The task table, driven on a clock this file owns.
 *
 * `ak_sched_run` takes `now` from its caller and never reads a clock of its
 * own, which is the property that makes this file possible: every deadline,
 * every skip and every lateness below is arithmetic a reader can check by hand,
 * and none of it needs a board, an interrupt or a wall clock. The one exception
 * is the *duration* of a run, which the scheduler has to take from the clock -
 * and that is what `ak_host_tick_advance_us` is for: a task that spends time
 * moves the clock itself, exactly as an overrunning task on a board does by
 * spending it.
 *
 * Three cases here cannot be reached on the bench and are the reason this is a
 * file rather than a line in a checklist:
 *
 * 1. **A deadline across the 32-bit microsecond wrap.** The clock wraps every
 *    ~71.6 minutes, and a scheduler that compared deadlines with `<` would
 *    stop running tasks the moment the clock came round. The wrap case arms a
 *    task 128 us *before* the wrap and runs it 32 us *after*, and asserts the
 *    lateness is the 160 us a person would write down.
 *
 * 2. **A task that has been away for a minute.** `missed` has to be a division
 *    and not a loop - see the note in ak_sched.c - and a minute of absence is
 *    the case that tells the two apart: the loop version reports the same count
 *    and spends the next period computing it.
 *
 * 3. **A table that is full.** The thirteenth task is refused rather than
 *    dropped, and the slot the failed add did not take is still usable.
 *
 * The tests are written against the *contract in ak_sched.h*, not against
 * ak_sched.c: the slack boundary, the tie-break by insertion order and the
 * difference between "no such task" (-1) and "has not run yet" (a zeroed
 * struct) are all things the header promises, and this file is where those
 * promises are checked rather than assumed.
 */

#include <stdint.h>
#include <string.h>

#include "../src/arch/stm32f405/arch.h"   /* ak_host_tick_advance_us */
#include "../src/core/ak_sched.h"
#include "../src/core/ak_time.h"
#include "tests.h"

/*
 * What each task did, in the order it did it.
 *
 * One shared log addressed by a single letter rather than a counter per task,
 * because half of what is being tested here is *order* - which of two tasks
 * that were due at the same instant went first - and a set of counters cannot
 * say that. The log is reset by every case that reads it.
 */
static char order_log[32];
static int  order_n;

static void log_reset(void)
{
    order_n = 0;
    memset(order_log, 0, sizeof order_log);
}

static void log_add(char c)
{
    if (order_n < (int)(sizeof order_log) - 1) {
        order_log[order_n++] = c;
    }
}

static void task_a(void *ctx) { (void)ctx; log_add('a'); }
static void task_b(void *ctx) { (void)ctx; log_add('b'); }
static void task_c(void *ctx) { (void)ctx; log_add('c'); }
static void task_d(void *ctx) { (void)ctx; log_add('d'); }

/* A task that spends a given number of microseconds of the clock doing its
 * work. The amount is a file-scope variable rather than the task's `ctx`
 * because `ctx` is `void *` and a duration is a number; the two tasks below
 * are the only ones in this file that care. */
static uint32_t busy_us;

static void task_busy(void *ctx)
{
    (void)ctx;
    log_add('B');
    ak_host_tick_advance_us(busy_us);
}

/* A table with nothing in it, which is the state the header says is legal and
 * the state `ak_sched_run` has to survive without running anything. */
static void test_empty_table(void)
{
    ak_sched_init();

    log_reset();
    expect("an empty table runs nothing", ak_sched_run(0u) == 0);
    expect("and has nothing to wait for", ak_sched_next_due_us(0u) == 0u);
    expect("and counts zero tasks", ak_sched_count() == 0);
    expect("and has no name at index zero", ak_sched_name(0) == 0);
    expect("and no statistics at index zero", ak_sched_stats(0, 0) == -1);
}

/* What `ak_sched_add` refuses, and that a refusal costs nothing. */
static void test_add_refuses(void)
{
    ak_sched_stats_t s;
    int              ids[AK_SCHED_MAX_TASKS];

    ak_sched_init();

    expect("a null function is refused",
           ak_sched_add("null-fn", 0, 0, 1000u, AK_SCHED_NORMAL) == -1);
    expect("a zero period is refused",
           ak_sched_add("zero", task_a, 0, 0u, AK_SCHED_NORMAL) == -1);
    expect("and neither took a slot", ak_sched_count() == 0);

    for (int i = 0; i < AK_SCHED_MAX_TASKS; i++) {
        ids[i] = ak_sched_add("fill", task_a, 0, 1000u, AK_SCHED_IDLE);
        expect("a task fits while there is room", ids[i] == i);
    }
    expect("the table is full", ak_sched_count() == AK_SCHED_MAX_TASKS);
    expect("and the thirteenth is refused, not dropped",
           ak_sched_add("overflow", task_b, 0, 1000u, AK_SCHED_HIGH) == -1);
    expect("the count did not move", ak_sched_count() == AK_SCHED_MAX_TASKS);

    /* The refused add must not have half-written anything: the table is still
     * twelve real tasks and the ids still name them. */
    expect("the last slot is still the task that took it",
           ak_sched_name(AK_SCHED_MAX_TASKS - 1) != 0);
    expect("and the refused one is not reachable",
           ak_sched_stats(AK_SCHED_MAX_TASKS, &s) == -1);
}

/*
 * A task that has just been added has not been waiting for anything.
 *
 * Both routes to a first deadline are here because the firmware uses both: the
 * boot arm, which sets every deadline from one `now`, and the arm that
 * `ak_sched_run` performs for a task added while the loop is already turning.
 * They have to agree, and neither may run the task on the pass that armed it -
 * a task whose first act is a control law reading a sensor that has not been
 * sampled yet is the failure this avoids.
 */
static void test_first_deadline(void)
{
    ak_sched_stats_t s;

    /* Route one: the boot arm. */
    ak_sched_init();
    log_reset();
    expect("the task was added",
           ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL) == 0);
    ak_sched_arm(0u);

    expect("a millisecond short of its period, nothing runs",
           ak_sched_run(999u) == 0);
    expect("and it has run zero times", ak_sched_stats(0, &s) == 0 && s.runs == 0u);
    expect("at its period it runs once", ak_sched_run(1000u) == 1);
    expect("which the log agrees with", order_n == 1 && order_log[0] == 'a');
    expect("and the statistics count it",
           ak_sched_stats(0, &s) == 0 && s.runs == 1u);
    expect("on time, and never late",
           ak_sched_stats(0, &s) == 0 && s.late == 0u && s.missed == 0u);

    /* Route two: added while the loop is running, with no arm call. */
    ak_sched_init();
    log_reset();
    ak_sched_arm(500u);
    expect("a task is added mid-run",
           ak_sched_add("b", task_b, 0, 400u, AK_SCHED_NORMAL) == 0);
    expect("which arms it to now + period and does not run it",
           ak_sched_run(500u) == 0);
    expect("so it is still unrun",
           ak_sched_stats(0, &s) == 0 && s.runs == 0u);
    expect("and it runs one period after it was added",
           ak_sched_run(900u) == 1 && order_log[0] == 'b');
}

/* A period is a period: over ten periods the task runs ten times, at the
 * instants the arithmetic says and not one either side. */
static void test_period_is_honoured(void)
{
    ak_sched_stats_t s;
    int              ran = 0;

    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_HIGH);
    ak_sched_arm(0u);

    /* Every microsecond of ten periods, so a deadline that fires early or late
     * shows up as a different total rather than as a coincidence. */
    for (uint32_t us = 1u; us <= 10000u; us++) {
        ran += ak_sched_run(us);
    }
    expect("ten periods are ten runs", ran == 10);
    expect("which the log counted", order_n == 10);
    expect("and the statistics agree",
           ak_sched_stats(0, &s) == 0 && s.runs == 10u);
    expect("with nothing missed", s.missed == 0u);
    expect("and nothing late", s.late == 0u);
    expect("and the next deadline is the eleventh period",
           ak_sched_next_due_us(10000u) == 11000u);
}

/* The priority decides which of two simultaneously-due tasks goes first. */
static void test_priority_decides_order(void)
{
    ak_sched_init();
    log_reset();

    /* Added lowest first, so the log cannot be explained by insertion order. */
    ak_sched_add("low", task_a, 0, 500u, AK_SCHED_LOW);
    ak_sched_add("idle", task_b, 0, 500u, AK_SCHED_IDLE);
    ak_sched_add("high", task_c, 0, 500u, AK_SCHED_HIGH);
    ak_sched_add("normal", task_d, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    expect("all four were due at once", ak_sched_run(500u) == 4);
    expect("and ran highest first",
           order_n == 4 && order_log[0] == 'c' && order_log[1] == 'd' &&
               order_log[2] == 'a' && order_log[3] == 'b');
}

/* Two tasks of the same priority run in the order they were added - a fact a
 * caller can see, rather than one that depends on the table's layout. */
static void test_insertion_order_breaks_ties(void)
{
    ak_sched_init();
    log_reset();

    ak_sched_add("first", task_b, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_add("second", task_a, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_add("third", task_c, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    expect("all three ran", ak_sched_run(500u) == 3);
    expect("in the order they were added",
           order_n == 3 && order_log[0] == 'b' && order_log[1] == 'a' &&
               order_log[2] == 'c');

    /* And that is insertion order and not the letters falling that way: add
     * them the other way round and the log reverses. */
    ak_sched_init();
    log_reset();
    ak_sched_add("first", task_c, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_add("second", task_a, 0, 500u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("which reverses with the order they were added",
           ak_sched_run(500u) == 2 && order_log[0] == 'c' && order_log[1] == 'a');
}

/*
 * A period that elapsed while nobody was looking is skipped and counted, once.
 *
 * The task is due at 1000, 2000, 3000, 4000 and 5000 and the loop arrives at
 * 5000. It runs *once*: three of those periods buy nothing, because the work is
 * a control law and running it four times back to back computes the same answer
 * four times on the same sample. The four periods it never got are charged to
 * `missed`, and the next deadline is the one after the one that just ran - not
 * a backlog to work through.
 */
static void test_missed_periods_are_skipped(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    expect("five periods late, the task runs once", ak_sched_run(5000u) == 1);
    expect("which the log counted once", order_n == 1);
    expect("and four periods were missed, not caught up",
           ak_sched_stats(0, &s) == 0 && s.missed == 4u && s.runs == 1u);
    expect("so the next deadline is the sixth period, not the second",
           ak_sched_next_due_us(5000u) == 6000u);
    expect("and a pass at that instant runs it again",
           ak_sched_run(6000u) == 1 && order_n == 2);
    expect("with nothing further missed",
           ak_sched_stats(0, &s) == 0 && s.missed == 4u && s.runs == 2u);

    /*
     * The same arithmetic at a scale a loop would notice. A minute away is 59
     * elapsed periods and one run; a version that caught up one period at a
     * time would report 60 runs here, and a version that charged the catch-up
     * to the next pass would spend the following millisecond inside itself -
     * which is the failure `missed` exists to report, not to cause.
     */
    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("a minute of absence is one run", ak_sched_run(60000u) == 1);
    expect("and fifty-nine missed periods", ak_sched_stats(0, &s) == 0 &&
                                                s.missed == 59u && s.runs == 1u);
    expect("so the loop picks up on the next period",
           ak_sched_next_due_us(60000u) == 61000u);
}

/*
 * Lateness, and the boundary of the slack.
 *
 * The slack is a twentieth of the task's own period, so this task - ten
 * milliseconds - is on time up to 500 us and late past it. The boundary is
 * asserted from both sides because an off-by-one here is the difference
 * between a scheduler that reports a healthy loop and one that reports every
 * pass as late at a 5 us jitter - and one that reports nothing as late however
 * bad it gets, which is the other way to get it wrong.
 *
 * This case used to pin a flat 50 us and *was* the record of that rule; the
 * rule changed in phase 1.4 and this is the change written down. See the
 * constant's comment in ak_sched.h for why a flat slack stops meaning the same
 * thing once the loop's rate is a parameter, and
 * test_slack_follows_the_period() for the rule stated at three periods.
 */
static void test_lateness_and_slack(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 10000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    /* 499 us after the deadline: inside the slack. */
    expect("a run inside the slack is a run", ak_sched_run(10499u) == 1);
    expect("and is not counted late",
           ak_sched_stats(0, &s) == 0 && s.late == 0u && s.late_max_us == 0u);

    /* 501 us: outside it, and the amount is recorded. */
    expect("a run outside it still runs", ak_sched_run(20501u) == 1);
    expect("and is counted late, with how far",
           ak_sched_stats(0, &s) == 0 && s.late == 1u && s.late_max_us == 501u);

    /* Exactly the slack: not late. 500 is the largest lateness that is on
     * time, and the test states that as a boundary rather than a tolerance. */
    expect("exactly the slack is still on time", ak_sched_run(30500u) == 1);
    expect("so the count did not move",
           ak_sched_stats(0, &s) == 0 && s.late == 1u);

    /* And a worse run raises the maximum without changing the older one. */
    expect("a later worse run", ak_sched_run(40700u) == 1);
    expect("is counted, and raises the maximum",
           ak_sched_stats(0, &s) == 0 && s.late == 2u && s.late_max_us == 700u);
    expect("while the run count is all four",
           ak_sched_stats(0, &s) == 0 && s.runs == 4u);
}

/*
 * The slack follows the period - phase 1.4's rule, at three periods.
 *
 * This is the check that would have failed before the change and would fail
 * again if the flat constant came back, which is what makes it the record of
 * the rule rather than a restatement of it:
 *
 *   - a 250 us task (four kilohertz, the rate phase 1.4 is for) is late at
 *     13 us of lateness, where a flat 50 would have called it on time;
 *   - a one-millisecond task is late at 51 us, exactly as it always was, so
 *     nothing about the one-kilohertz loop this firmware ran at before moved;
 *   - a 40 us task is late at 6 us, because the floor holds it above the
 *     granularity of the comparison rather than letting the division take it
 *     to 2.
 *
 * The three are the same boundary test run at three periods, which is the point
 * of a proportional slack: the number means the same thing at each of them.
 */
static void test_slack_follows_the_period(void)
{
    ak_sched_stats_t s;
    struct {
        uint32_t period_us;
        uint32_t inside_us;   /* lateness that is on time */
        uint32_t outside_us;  /* lateness that is late */
    } cases[] = {
        { 250u, 12u, 13u },
        { 1000u, 50u, 51u },
        { 40u, 5u, 6u },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        const uint32_t period = cases[i].period_us;

        ak_sched_init();
        log_reset();
        expect("a task at this period is added",
               ak_sched_add("a", task_a, 0, period, AK_SCHED_NORMAL) == 0);
        ak_sched_arm(0u);

        expect("inside this period's slack is on time",
               ak_sched_run(period + cases[i].inside_us) == 1 &&
               ak_sched_stats(0, &s) == 0 && s.late == 0u);
        expect("outside it is late",
               ak_sched_run(2u * period + cases[i].outside_us) == 1 &&
               ak_sched_stats(0, &s) == 0 && s.late == 1u &&
               s.late_max_us == cases[i].outside_us);
    }

    /* And the slack itself, as the header computes it, so a reader can check
     * the three cases above against the rule rather than against the table. */
    expect("a twentieth of a millisecond", ak_sched_slack_us(1000u) == 50u);
    expect("a twentieth of a quarter of one", ak_sched_slack_us(250u) == 12u);
    expect("the floor below a hundred microseconds",
           ak_sched_slack_us(40u) == AK_SCHED_SLACK_MIN_US);
}

/*
 * Overrun is the task's own duration against its own period.
 *
 * This is the one statistic the scheduler cannot take from the caller's `now`:
 * `now` says when the task began and nothing about how long it took. So the
 * task moves the clock itself, which is what an overrunning task does on a
 * board by spending the time - and the assertion is that the scheduler noticed,
 * not that a particular duration produced a particular verdict by accident.
 */
static void test_overrun_is_the_run_against_the_period(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    log_reset();
    busy_us = 1001u;
    ak_sched_add("busy", task_busy, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    expect("the task ran", ak_sched_run(1000u) == 1);
    expect("and its duration was measured, not inferred",
           ak_sched_stats(0, &s) == 0 && s.last_us == 1001u && s.max_us == 1001u);
    expect("a run longer than its period is an overrun",
           ak_sched_stats(0, &s) == 0 && s.overrun == 1u);
    expect("and it was not late - it began on time",
           ak_sched_stats(0, &s) == 0 && s.late == 0u);

    /*
     * The boundary, from the other side: exactly the period is not an overrun.
     * A task that uses its whole slot has used its whole slot; one microsecond
     * more has not.
     */
    ak_sched_init();
    log_reset();
    busy_us = 1000u;
    ak_sched_add("busy", task_busy, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("a task that uses exactly its period", ak_sched_run(1000u) == 1);
    expect("is not overrunning",
           ak_sched_stats(0, &s) == 0 && s.last_us == 1000u && s.overrun == 0u);

    /* And a task that reached its deadline by being slow is both late and
     * overrunning, which is the pair a reader has to be able to tell apart in
     * the report: late is the loop's fault, overrun is the task's. */
    ak_sched_init();
    log_reset();
    busy_us = 5000u;
    ak_sched_add("busy", task_busy, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("a slow task that also began late", ak_sched_run(1200u) == 1);
    expect("is reported as both",
           ak_sched_stats(0, &s) == 0 && s.overrun == 1u && s.late == 1u &&
               s.late_max_us == 200u);
    expect("and its own duration is the larger number",
           ak_sched_stats(0, &s) == 0 && s.last_us == 5000u);
}

/*
 * Changing a period re-arms from `now`.
 *
 * The two rates a client can ask for - telemetry and the log stream - both come
 * off the wire, so this is the path those use. The property that matters is
 * that shortening a period does not leave a deadline in the past: a task that
 * was due at 1000 with a period of 1000, retuned to 200 at t=300, must next run
 * at 500 and must not be reported as having missed 1000.
 */
static void test_set_period_rearms_from_now(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    log_reset();
    ak_sched_add("stream", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    expect("a shorter period is accepted",
           ak_sched_set_period(0, 200u, 300u) == 0);
    expect("and the statistics name the new period",
           ak_sched_stats(0, &s) == 0 && s.period_us == 200u);
    expect("the deadline is now + the new period",
           ak_sched_next_due_us(300u) == 500u);
    expect("so nothing runs before it", ak_sched_run(499u) == 0);
    expect("and it runs at it", ak_sched_run(500u) == 1);
    expect("with no period invented as missed",
           ak_sched_stats(0, &s) == 0 && s.missed == 0u && s.late == 0u);

    /* A longer period is the same contract in the other direction. */
    expect("a longer period is accepted",
           ak_sched_set_period(0, 800u, 500u) == 0);
    expect("and re-arms from now too", ak_sched_next_due_us(500u) == 1300u);

    /* And the refusals: an unknown task, a zero period, and a task that has
     * been dropped by an init. */
    expect("an unknown task is refused",
           ak_sched_set_period(7, 200u, 0u) == -1);
    expect("a negative task is refused", ak_sched_set_period(-1, 200u, 0u) == -1);
    expect("a zero period is refused", ak_sched_set_period(0, 0u, 0u) == -1);
    expect("and the period in force is unchanged",
           ak_sched_stats(0, &s) == 0 && s.period_us == 800u);
    ak_sched_init();
    expect("a task that no longer exists is refused",
           ak_sched_set_period(0, 200u, 0u) == -1);
}

/*
 * "There is no such task" and "this task has not run yet" are different
 * answers, and a report that confused them would show a healthy task as absent
 * - or an absent one as healthy.
 */
static void test_unknown_versus_unrun(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);

    memset(&s, 0xA5, sizeof s);
    expect("a task that exists answers", ak_sched_stats(0, &s) == 0);
    expect("with a zeroed struct, not a refusal",
           s.runs == 0u && s.late == 0u && s.missed == 0u && s.overrun == 0u &&
               s.last_us == 0u && s.max_us == 0u);
    expect("and the period it will run at", s.period_us == 1000u);

    expect("an id past the table is refused",
           ak_sched_stats(AK_SCHED_MAX_TASKS, &s) == -1);
    expect("a negative id is refused", ak_sched_stats(-1, &s) == -1);
    expect("a null output is refused", ak_sched_stats(0, 0) == -1);
    expect("and a name is only given for a task that exists",
           ak_sched_name(0) != 0 && ak_sched_name(1) == 0 &&
               ak_sched_name(-1) == 0);
    expect("and the name is the one it was added with",
           ak_sched_name(0) != 0 && strcmp(ak_sched_name(0), "a") == 0);
}

/*
 * What is left to wait for.
 *
 * Zero means "nothing to wait for", and the header is explicit that an empty
 * table and work already due are the same answer, because the caller's next
 * move is the same either way. Both are asserted here so the conflation is a
 * decision on the record rather than an accident.
 */
static void test_next_due(void)
{
    ak_sched_init();

    ak_sched_add("slow", task_a, 0, 1000u, AK_SCHED_NORMAL);

    /* Not armed yet: an unarmed task has no deadline to wait for, and saying
     * "1000" here would be naming a deadline nothing set. */
    expect("an unarmed task has nothing to wait for",
           ak_sched_next_due_us(0u) == 0u);

    ak_sched_arm(0u);
    expect("armed, the soonest deadline is its period",
           ak_sched_next_due_us(0u) == 1000u);
    expect("which does not move as time passes towards it",
           ak_sched_next_due_us(900u) == 1000u);
    expect("and at the deadline there is nothing left to wait for",
           ak_sched_next_due_us(1000u) == 0u);
    expect("nor once it is past", ak_sched_next_due_us(1500u) == 0u);

    /* Two tasks: the sooner one is the answer, whichever was added first. */
    ak_sched_add("fast", task_b, 0, 250u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("the sooner of two deadlines is the answer",
           ak_sched_next_due_us(0u) == 250u);
    expect("and the later one is not offered as the sooner",
           ak_sched_next_due_us(100u) == 250u);
    expect("after it passes, the later one is",
           ak_sched_next_due_us(300u) == 1000u);
}

/*
 * The 32-bit microsecond wrap.
 *
 * The clock wraps every ~71.6 minutes. A scheduler that compared a deadline
 * with `now` using `<` would stop running every task at the wrap and start
 * again 71 minutes later, and nothing on a bench would show it - a test flight
 * is shorter than that, and the failure would arrive in the one session long
 * enough to matter.
 *
 * So the deadline is placed 128 us before the wrap and the pass 32 us after it.
 * The lateness is 160 us - 128 + 32 - and that is what a person writing it down
 * would say, which is the point: the arithmetic has to mean what it means
 * across the boundary.
 */
static void test_deadline_survives_the_wrap(void)
{
    ak_sched_stats_t s;
    const uint32_t   before_wrap = 0xFFFFFF80u;  /* 128 us short of 2^32 */
    const uint32_t   arm_at      = before_wrap - 1000u;

    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(arm_at);

    expect("the deadline is the one just before the wrap",
           ak_sched_next_due_us(arm_at) == before_wrap);

    /* One microsecond before the wrap it is still ahead. */
    expect("and is not yet due 1 us before it",
           ak_sched_run(before_wrap - 1u) == 0);

    /* 32 us after the wrap - which is 32, not four billion and thirty-two. */
    expect("32 us past the wrap it is due", ak_sched_run(32u) == 1);
    expect("and the lateness is 160 us, not a wrapped number",
           ak_sched_stats(0, &s) == 0 && s.late == 1u && s.late_max_us == 160u);
    expect("with nothing charged as missed",
           ak_sched_stats(0, &s) == 0 && s.missed == 0u);

    /* The next deadline is a plain small number now the clock has come round:
     * the old deadline plus one period, without the 128 us that were left of
     * the old clock being mistaken for most of the new one. */
    expect("and the next deadline is 872 us - one period on from the wrap",
           ak_sched_next_due_us(32u) == before_wrap + 1000u &&
               ak_sched_next_due_us(32u) == 872u);
    expect("so it does not run early", ak_sched_run(871u) == 0);
    expect("and runs on that period", ak_sched_run(872u) == 1);
    expect("twice in total",
           ak_sched_stats(0, &s) == 0 && s.runs == 2u);

    /* And the task carries on across the boundary without a case being made of
     * it: the period after the wrap is an ordinary future time. */
    expect("the deadline after the wrap is a plain future time",
           ak_sched_next_due_us(872u) == 1872u);
    expect("and it runs on it, still not late",
           ak_sched_run(1872u) == 1 &&
               ak_sched_stats(0, &s) == 0 && s.runs == 3u && s.late == 1u);
}

/* The table can be emptied and rebuilt, which is what a console command that
 * changes the task set has to be able to do. */
static void test_clear_and_rebuild(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    log_reset();
    ak_sched_add("a", task_a, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_add("b", task_b, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("two tasks run", ak_sched_run(1000u) == 2);

    ak_sched_init();
    expect("after a reset there are none", ak_sched_count() == 0);
    expect("and nothing runs", ak_sched_run(2000u) == 0);
    expect("and the old ids are gone",
           ak_sched_stats(0, &s) == -1 && ak_sched_name(0) == 0);
    expect("and the old names too", ak_sched_name(1) == 0);

    log_reset();
    expect("a table that was emptied is usable again",
           ak_sched_add("c", task_c, 0, 500u, AK_SCHED_NORMAL) == 0);
    ak_sched_arm(0u);
    expect("and the new task runs on its own period",
           ak_sched_run(500u) == 1 && order_log[0] == 'c');
}

static int self_rearm_id;

static void task_self_rearm(void *ctx)
{
    (void)ctx;
    log_add('R');
    (void)ak_sched_set_period(self_rearm_id, 500u, 1000u);
}

static void task_self_init(void *ctx)
{
    (void)ctx;
    log_add('I');
    ak_sched_init();
}

static void test_hardening(void)
{
    ak_sched_stats_t s;

    ak_sched_init();
    expect("periods past signed half-span are refused by add",
           ak_sched_add("huge", task_a, 0, 0x80000000u, AK_SCHED_NORMAL) == -1 &&
               ak_sched_add("max", task_a, 0, 0xFFFFFFFFu, AK_SCHED_NORMAL) == -1 &&
               ak_sched_count() == 0);
    expect("the maximum valid half-span period is accepted",
           ak_sched_add("ok", task_a, 0, 0x7FFFFFFFu, AK_SCHED_NORMAL) == 0);
    expect("and set_period rejects periods past signed half-span",
           ak_sched_set_period(0, 0x80000000u, 0u) == -1 &&
               ak_sched_stats(0, &s) == 0 && s.period_us == 0x7FFFFFFFu);

    /* A task that retunes itself keeps its new deadline without inventing misses. */
    ak_sched_init();
    log_reset();
    self_rearm_id = ak_sched_add("rearm", task_self_rearm, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("self-rearming task runs once", ak_sched_run(1000u) == 1);
    expect("and keeps its new deadline with zero missed periods",
           ak_sched_next_due_us(1000u) == 1500u &&
               ak_sched_stats(self_rearm_id, &s) == 0 &&
               s.period_us == 500u && s.missed == 0u);

    /* A task that re-initializes the scheduler does not crash or divide by zero. */
    ak_sched_init();
    log_reset();
    (void)ak_sched_add("init", task_self_init, 0, 1000u, AK_SCHED_NORMAL);
    ak_sched_arm(0u);
    expect("self-initializing task exits run cleanly",
           ak_sched_run(1000u) == 1 && order_n == 1 && order_log[0] == 'I' &&
               ak_sched_count() == 0);
}

void test_sched(void)
{
    test_empty_table();
    test_add_refuses();
    test_first_deadline();
    test_period_is_honoured();
    test_priority_decides_order();
    test_insertion_order_breaks_ties();
    test_missed_periods_are_skipped();
    test_lateness_and_slack();
    test_slack_follows_the_period();
    test_overrun_is_the_run_against_the_period();
    test_set_period_rearms_from_now();
    test_unknown_versus_unrun();
    test_next_due();
    test_deadline_survives_the_wrap();
    test_clear_and_rebuild();
    test_hardening();
}
