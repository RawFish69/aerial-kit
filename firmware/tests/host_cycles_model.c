/*
 * The modelled DWT cycle counter behind the seam in
 * src/arch/arm/cortex-m4/cycles.c. See host_cycles_model.h for what it is, what
 * it is not, and why each thing it models is load-bearing.
 *
 * There is no hardware contract to read here the way host_i2c_model.c reads
 * bit positions out of regs.h: DWT_CYCCNT is a memory location that increments,
 * and the register addresses themselves are architectural constants that
 * cycles.c states in the open. What this file owns is the two behaviours a
 * test needs - an exact count, and a clock rate it can set.
 */

#include "host_cycles_model.h"

static uint32_t counter;

/* No clock until something starts one.
 *
 * This was `168u` - an M4 at 168 MHz, which is what both ports run - and that
 * is right for a *test*, which calls host_cycles_model_reset() before it uses
 * anything. It is wrong for the other binary that links this model: the
 * firmware simulator, which links it only because ak_perf.c calls ak_cycles()
 * and a host build has to supply it. Nothing there drives the counter, so it
 * stays at its initial value and every interval is zero - while a rate of 168
 * told ak_perf the opposite, and `perf` came back saying "1703011 loops closed,
 * 1703011 of them measured" over a window in which every duration was 0.0 us:
 * a report that claimed to have timed a million loops and had timed none.
 *
 * Zero is the state that matches the machine. `ak_cycles_per_us()` returning 0
 * is the port saying it cannot convert cycles to time, which for a host build
 * with no cycle counter is simply true, and ak_perf answers it the way
 * tests/test_perf.c checks it does: counts the loops, measures none of them,
 * and prints no durations rather than a rate it does not have. */
static uint32_t per_us = 0u;

uint32_t host_cycles_now(void)
{
    return counter;
}

void host_cycles_set(uint32_t cycles)
{
    counter = cycles;
}

void host_cycles_advance(uint32_t cycles)
{
    /* Deliberately an addition and not a saturating one. A test that advances
     * past 2^32 is asking for the wrap, and a model that clamped instead would
     * quietly pass a test whose whole subject was the wrap. */
    counter += cycles;
}

void host_cycles_init(void)
{
    counter = 0u;
}

void host_cycles_model_reset(void)
{
    counter = 0u;
    per_us = 168u;
}

uint32_t host_cycles_per_us(void)
{
    return per_us;
}

void host_cycles_set_per_us(uint32_t cycles_per_us)
{
    per_us = cycles_per_us;
}
