#ifndef AK_HOST_CYCLES_MODEL_H
#define AK_HOST_CYCLES_MODEL_H

#include <stdint.h>

/*
 * The cycle counter and the core clock, modelled, for the host build of
 * tests/test_perf.c.
 *
 * src/arch/arm/cortex-m4/cycles.c reads DWT->CYCCNT when it is compiled for a
 * board and host_cycles_now() when it is compiled with -DAK_HOST_CYCLES. Same
 * seam as host_i2c_model.h, same reason: the *arithmetic* in src/core/ak_perf.c
 * is what is on trial - the subtraction, the histogram, the per-loop averages -
 * and none of it needs a real 168 MHz core to be wrong or right. On a host that
 * waits for real time to pass, a test of a microsecond budget asserts something
 * loose about a number nobody controls.
 *
 * Three things this model deliberately owns, and each of them is a test that
 * could not otherwise be written:
 *
 *   - **The counter is set, not waited for.** host_cycles_set() and
 *     host_cycles_advance() let a test say exactly how many cycles a section
 *     cost, so the microseconds ak_perf reports are checked against
 *     arithmetic rather than against a tolerance.
 *
 *   - **It wraps at 2^32, like the real one.** The M4 counter is 32 bits and
 *     free-running - 25.6 seconds at 168 MHz - so a loop that straddles the
 *     wrap is the case an interval computed with `<` gets wrong by four
 *     billion microseconds. That case cannot be reached on a bench without
 *     waiting 25 seconds and catching the moment; here it is one call.
 *
 *   - **The clock can be made to read zero.** `ak_cycles_per_us()` returning 0
 *     is the port saying "I cannot convert cycles to time", and ak_perf's
 *     promise is that it then reports no durations at all rather than a
 *     fabricated rate. No real board sits in that state on demand, so the
 *     branch would otherwise be untested code claiming a guarantee.
 */

/* The counter, as the port sees it. */
uint32_t host_cycles_now(void);
void     host_cycles_set(uint32_t cycles);

/* Move the counter forward. Wraps at 2^32 without any special case, which is
 * the point: a wrap is what the real counter does and not an event. */
void host_cycles_advance(uint32_t cycles);

/* What ak_cycles_init() does on a board: the counter starts at zero. It does
 * *not* touch the modelled clock, so a test that has chosen a rate keeps it. */
void host_cycles_init(void);

/* A test's starting state: counter at zero, clock at a real M4's 168 MHz.
 * Separate from host_cycles_init() because the two answer different questions -
 * "the counter is being started" and "this test is beginning".
 *
 * It is also the *only* thing that starts the clock. A binary that links this
 * model and never calls it - the firmware simulator is the one - gets a rate of
 * zero, which is the port's way of saying it cannot convert cycles to time; on a
 * host with no counter and nothing driving the model, that is the truth, and
 * ak_perf answers it by counting loops it cannot measure instead of printing
 * durations that are all zero. */
void host_cycles_model_reset(void);

/* The core clock in cycles per microsecond, which is what turns a cycle count
 * into a duration. Zero means the port cannot say. */
uint32_t host_cycles_per_us(void);
void     host_cycles_set_per_us(uint32_t cycles_per_us);

#endif /* AK_HOST_CYCLES_MODEL_H */
