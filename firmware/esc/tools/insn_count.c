/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Counts the ARM instructions each entry point of the core executes, by
 * running it under QEMU user emulation with one instruction per trace line.
 * tools/insn_count.sh builds this and counts the lines between calls to mark().
 *
 * These are instruction counts, not cycles, and the HAL functions here are
 * empty: a port's register writes come on top.
 */
#include <stddef.h>
#include <stdint.h>

#include "ak_esc.h"
#include "ak_esc_mailbox.h"
#include "ak_esc_stm32.h"

void *memcpy(void *to, const void *from, size_t n);
void *memset(void *to, int value, size_t n);
void _start(void);

/* -fno-builtin keeps these from turning into calls to themselves. */
void *memcpy(void *to, const void *from, size_t n)
{
    uint8_t *d = to;
    const uint8_t *s = from;

    while (n-- != 0u) {
        *d++ = *s++;
    }
    return to;
}

void *memset(void *to, int value, size_t n)
{
    uint8_t *d = to;

    while (n-- != 0u) {
        *d++ = (uint8_t)value;
    }
    return to;
}

static long syscall3(long number, long a, long b, long c)
{
    register long r7 __asm__("r7") = number;
    register long r0 __asm__("r0") = a;
    register long r1 __asm__("r1") = b;
    register long r2 __asm__("r2") = c;

    __asm__ volatile("svc 0" : "+r"(r0) : "r"(r7), "r"(r1), "r"(r2) : "memory");
    return r0;
}

static long map_mmio(uint32_t addr, uint32_t len)
{
    /* Linux ARM EABI SYS_mmap2 (192): PROT_READ|PROT_WRITE=3,
     * MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED=0x32. */
    register long r7 __asm__("r7") = 192;
    register long r0 __asm__("r0") = (long)addr;
    register long r1 __asm__("r1") = (long)len;
    register long r2 __asm__("r2") = 3;
    register long r3 __asm__("r3") = 0x32;
    register long r4 __asm__("r4") = -1;
    register long r5 __asm__("r5") = 0;

    __asm__ volatile("svc 0"
                     : "+r"(r0)
                     : "r"(r7), "r"(r1), "r"(r2), "r"(r3), "r"(r4), "r"(r5)
                     : "memory");
    return r0;
}

static void say(const char *text)
{
    long n = 0;

    while (text[n] != '\0') {
        n++;
    }
    syscall3(4, 1, (long)text, n);
}

__attribute__((noinline)) static void mark(void)
{
    __asm__ volatile("" ::: "memory");
}

static void set_bridge(void *ctx, const ak_esc_bridge_t *b)
{
    (void)ctx;
    (void)b;
}

static void bemf_select(void *ctx, unsigned phase, int rising)
{
    (void)ctx;
    (void)phase;
    (void)rising;
}

static void timer_start(void *ctx, uint32_t us)
{
    (void)ctx;
    (void)us;
}

static void reply(void *ctx, uint32_t levels, uint32_t hz)
{
    (void)ctx;
    (void)levels;
    (void)hz;
}

static ak_esc_t esc;
static ak_esc_mailbox_t mbox;
static ak_esc_stm32_t drv;
static ak_esc_hal_t stm32_hal;
static const ak_esc_hal_t hal = {NULL, set_bridge, bemf_select, timer_start,
                                 reply};
#define NOW 100000u
#define SECTOR 33u /* 300 000 eRPM */

#define MMIO_REG(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

static void stm32_setup(int bidirectional)
{
    ak_esc_stm32_hw_cfg_t hw;
    ak_esc_config_t cfg;

    memset((void *)(uintptr_t)AK_ESC_TIM2_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_COMP1_BASE, 0, 0x100u);
    memset((void *)(uintptr_t)AK_ESC_TIM1_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)AK_ESC_DMA1_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_ADC1_BASE, 0, 0x400u);

    ak_esc_stm32_default_hw_cfg(&hw);
#ifdef AK_ESC_PORT_TARGET_G071
    hw.dmamux_req_dshot_rx = 32u;
    hw.dmamux_req_dshot_tx = 36u;
    hw.dmamux_req_adc = 5u;
#endif
    ak_esc_mailbox_init(&mbox, NULL);
    (void)ak_esc_stm32_init(&drv, &mbox, &hw, &stm32_hal);
    ak_esc_default_config(&cfg);
    cfg.bidirectional = bidirectional;
    (void)ak_esc_init(&esc, &cfg, &stm32_hal);
    esc.state = AK_ESC_RUN;
    esc.have_sense = 1u;
    esc.sense = (ak_esc_sense_t){16000u, 20000, 40};
    esc.now_us = NOW;
    esc.last_frame_us = NOW;
    esc.last_sense_us = NOW;
    esc.throttle = 1000u;
    esc.good_frames = 3u;
    esc.duty = 6000u;
    esc.duty_ceiling = 10000u;
    esc.brake_duty = 6000u;
    esc.brake_period_us = SECTOR;
    esc.slowest_us = SECTOR;
    esc.period_us = SECTOR;
    for (unsigned i = 0u; i < 6u; i++) {
        esc.interval_us[i] = SECTOR;
    }
    esc.interval_count = 6u;
    esc.have_crossing = 1u;
    esc.last_crossing_us = NOW - SECTOR;
    esc.wait_crossing = 1u;
    esc.blank_until_us = NOW - 1u;
    esc.last_level = 2u;
    ak_esc_mailbox_init(&mbox, &esc);
    (void)ak_esc_stm32_bind_esc(&drv, &esc);
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_CNT_OFF)) = NOW;
    ak_esc_stm32_bemf_select(&drv, 2u, 0);
}

static void fill_cap16(uint16_t throttle, int inverted)
{
    const uint32_t bit_ticks = drv.hw.dshot_timer_hz / 600000u;
    const uint32_t t0 = (bit_ticks * 3u + 4u) / 8u;
    const uint32_t t1 = (bit_ticks * 3u + 2u) / 4u;
    uint16_t word = (uint16_t)(throttle << 5);
    uint16_t t = 0xFF00u;

    word |= (uint16_t)(((word >> 4) ^ (word >> 8) ^ (word >> 12)) & 0x0Fu);
    if (inverted) {
        word ^= 0x0Fu;
    }
    for (unsigned i = 0u; i < 16u; i++) {
        const uint16_t high = (uint16_t)((word & (0x8000u >> i)) ? t1 : t0);

        drv.dshot_cap16[2u * i] = t;
        drv.dshot_cap16[2u * i + 1u] = (uint16_t)(t + high);
        t = (uint16_t)(t + bit_ticks);
    }
}

static void print_size(const char *label, unsigned v)
{
    char text[8];
    unsigned i = 7u;

    say(label);
    text[i] = '\0';
    do {
        text[--i] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0u);
    say(&text[i]);
    say("\n");
}

/* Running steadily, waiting for the crossing of sector 0 (falling). */
static void running(int bidirectional)
{
    ak_esc_config_t cfg;

    ak_esc_default_config(&cfg);
    cfg.bidirectional = bidirectional;
    (void)ak_esc_init(&esc, &cfg, &hal);
    esc.state = AK_ESC_RUN;
    esc.have_sense = 1u;
    esc.sense = (ak_esc_sense_t){16000u, 20000, 40};
    esc.now_us = NOW;
    esc.last_frame_us = NOW;
    esc.last_sense_us = NOW;
    esc.throttle = 1000u;
    esc.good_frames = 3u;
    esc.duty = 6000u;
    esc.duty_ceiling = 10000u;
    esc.brake_duty = 6000u;
    esc.brake_period_us = SECTOR;
    esc.slowest_us = SECTOR;
    esc.period_us = SECTOR;
    for (unsigned i = 0u; i < 6u; i++) {
        esc.interval_us[i] = SECTOR;
    }
    esc.interval_count = 6u;
    esc.have_crossing = 1u;
    esc.last_crossing_us = NOW - SECTOR;
    esc.wait_crossing = 1u;
    esc.blank_until_us = NOW - 1u;
    esc.last_level = 2u;
}

static void starting(void)
{
    running(0);
    esc.state = AK_ESC_START;
    esc.ramp_erpm = 6000u;
    esc.listen_us = 1600u;
    esc.period_us = 1600u;
    esc.last_crossing_us = NOW - 1600u;
}

/* The 32 edges of a DShot600 frame at 40 MHz. */
static void frame(uint16_t throttle, int inverted, uint32_t *edges)
{
    uint16_t word = (uint16_t)(throttle << 5);
    uint32_t t = 0u;

    word |= (uint16_t)(((word >> 4) ^ (word >> 8) ^ (word >> 12)) & 0x0Fu);
    if (inverted) {
        word ^= 0x0Fu;
    }
    for (unsigned i = 0u; i < 16u; i++) {
        const uint32_t high = (word & (0x8000u >> i)) != 0u ? 50u : 25u;

        edges[2u * i] = t;
        edges[2u * i + 1u] = t + high;
        t += 67u;
    }
}

static int bad;

static void expect(int ok, const char *what)
{
    if (!ok) {
        say("SETUP FAILED: ");
        say(what);
        say("\n");
        bad = 1;
    }
}

#define COUNT(name, ...)  \
    do {                  \
        say(name "\n");   \
        mark();           \
        __VA_ARGS__;      \
        mark();           \
    } while (0)

void _start(void)
{
    static uint32_t edges[32];
    const ak_esc_sense_t calm = {16000u, 20000, 40};
    const ak_esc_sense_t hot = {16000u, 45000, 40};

    COUNT("empty", (void)0);

    running(0);
    esc.blank_until_us = NOW + 10u;
    COUNT("bemf, blanked", ak_esc_on_bemf(&esc, NOW, 1));

    running(0);
    COUNT("bemf, before crossing", ak_esc_on_bemf(&esc, NOW, 1));

    running(0);
    esc.seen_pre = 1u;
    COUNT("bemf, unconfirmed", ak_esc_on_bemf(&esc, NOW, 0));

    running(0);
    esc.seen_pre = 1u;
    esc.post_count = 2u;
    esc.post_since_us = NOW - 4u;
    COUNT("bemf, crossing accepted", ak_esc_on_bemf(&esc, NOW, 0));
    expect(esc.wait_crossing == 0u, "crossing");

    starting();
    esc.seen_pre = 1u;
    esc.post_count = 2u;
    esc.post_since_us = NOW - 4u;
    esc.good_crossings = 11u;
    COUNT("bemf, handover", ak_esc_on_bemf(&esc, NOW, 0));
    expect(esc.state == AK_ESC_RUN, "handover");

    running(0);
    esc.wait_crossing = 0u;
    esc.deadline_us = NOW;
    COUNT("timer, commutate", ak_esc_on_timer(&esc, NOW));
    expect(esc.sector == 1u, "commutate");

    starting();
    esc.wait_crossing = 0u;
    esc.deadline_us = NOW;
    COUNT("timer, commutate in start", ak_esc_on_timer(&esc, NOW));

    running(0);
    esc.deadline_us = NOW;
    COUNT("timer, missed crossing", ak_esc_on_timer(&esc, NOW));
    expect(esc.misses == 1u, "miss");

    running(0);
    COUNT("sense", ak_esc_on_sense(&esc, NOW, &calm));

    running(0);
    COUNT("sense, current cut", ak_esc_on_sense(&esc, NOW, &hot));
    expect(esc.duty_ceiling < 6000u, "cut");

    running(0);
    esc.duty_ceiling = 9000u;
    COUNT("tick, running", ak_esc_tick(&esc, NOW));

    running(0);
    esc.sense.phase_ma = -20000;
    esc.period_us = 40u;
    esc.duty = 3000u;
    esc.throttle = 100u;
    COUNT("tick, braking relief", ak_esc_tick(&esc, NOW));
    expect(esc.duty > 3000u, "relief");

    starting();
    COUNT("tick, starting", ak_esc_tick(&esc, NOW));

    running(0);
    frame(1100u, 0, edges);
    COUNT("frame, throttle", ak_esc_on_edges(&esc, NOW, edges, 40000000u));
    expect(esc.throttle == 1100u, "frame");

    running(0);
    frame(1100u, 1, edges);
    COUNT("frame, rejected", ak_esc_on_edges(&esc, NOW, edges, 40000000u));
    expect(esc.bad_frames == 1u, "reject");

    running(1);
    frame(1100u, 1, edges);
    COUNT("frame, eRPM reply", ak_esc_on_edges(&esc, NOW, edges, 40000000u));
    expect(esc.throttle == 1100u && esc.reply_count == 1u, "reply");

    running(1);
    esc.edt = 1u;
    esc.reply_count = 41u;
    frame(1100u, 1, edges);
    COUNT("frame, telemetry reply",
          ak_esc_on_edges(&esc, NOW, edges, 40000000u));

    /* Split-priority DShot domain vs Fast-domain mailbox poll. */
    running(0);
    ak_esc_mailbox_init(&mbox, &esc);
    frame(1100u, 0, edges);
    COUNT("dshot, throttle",
          ak_esc_dshot_on_edges(&mbox, NOW, edges, 40000000u, reply, NULL));

    running(0);
    ak_esc_mailbox_init(&mbox, &esc);
    frame(1100u, 1, edges);
    COUNT("dshot, rejected",
          ak_esc_dshot_on_edges(&mbox, NOW, edges, 40000000u, reply, NULL));

    running(1);
    ak_esc_mailbox_init(&mbox, &esc);
    frame(1100u, 1, edges);
    COUNT("dshot, eRPM reply",
          ak_esc_dshot_on_edges(&mbox, NOW, edges, 40000000u, reply, NULL));

    running(1);
    esc.edt = 1u;
    ak_esc_mailbox_init(&mbox, &esc);
    mbox.reply_count = 41u;
    frame(1100u, 1, edges);
    COUNT("dshot, telemetry reply",
          ak_esc_dshot_on_edges(&mbox, NOW, edges, 40000000u, reply, NULL));

    running(1);
    ak_esc_mailbox_init(&mbox, &esc);
    COUNT("mbox, poll idle", ak_esc_poll_mailbox(&esc, &mbox, NOW));

    running(1);
    ak_esc_mailbox_init(&mbox, &esc);
    frame(1100u, 1, edges);
    ak_esc_dshot_on_edges(&mbox, NOW, edges, 40000000u, reply, NULL);
    COUNT("mbox, poll throttle", ak_esc_poll_mailbox(&esc, &mbox, NOW));
    expect(esc.throttle == 1100u, "mbox poll");

    running(1);
    ak_esc_mailbox_init(&mbox, &esc);
    COUNT("mbox, publish telem", ak_esc_mailbox_publish_telem(&esc, &mbox));

    /* Real register-level STM32G431 / STM32G071 ISR paths (no host mock). */
    expect(map_mmio(0x40000000u, 0x30000u) == 0x40000000L, "mmap 0x40000000");
#ifdef AK_ESC_PORT_TARGET_G431
    expect(map_mmio(0x50000000u, 0x1000u) == 0x50000000L, "mmap 0x50000000");
#endif

    stm32_setup(1);
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_BIF;
    COUNT("stm32, tim1_brk_isr", ak_esc_stm32_on_tim1_brk_isr(&drv));
    expect(drv.hw_fault_latched == 1u, "stm32 brk");

    stm32_setup(1);
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_UIF;
    COUNT("stm32, tim1_up (idle)", ak_esc_stm32_on_tim1_up_isr(&drv));
    expect(drv.tim1_up_count == 1u, "stm32 up idle");

    stm32_setup(1);
    drv.tick_div = (uint16_t)(drv.ticks_per_ms - 1u);
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_UIF;
    COUNT("stm32, tim1_up (1kHz)", ak_esc_stm32_on_tim1_up_isr(&drv));
    expect(drv.tick_div == 0u, "stm32 up tick");

    stm32_setup(1);
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_COMIF;
    COUNT("stm32, tim1_com_isr", ak_esc_stm32_on_tim1_com_isr(&drv));
    expect(drv.tim1_com_count == 1u, "stm32 com");

    stm32_setup(1);
    esc.seen_pre = 1u;
    MMIO_REG(AK_ESC_COMP_CSR_ADDR(drv.active_comp)) |= AK_ESC_COMP_CSR_VALUE;
    COUNT("stm32, comp (sample)", ak_esc_stm32_on_comp_isr(&drv));
    expect(drv.comp_isr_count == 1u, "stm32 comp sample");

    stm32_setup(1);
    esc.seen_pre = 1u;
    esc.post_count = 2u;
    esc.post_since_us = NOW - 4u;
    MMIO_REG(AK_ESC_COMP_CSR_ADDR(drv.active_comp)) |= AK_ESC_COMP_CSR_VALUE;
    COUNT("stm32, comp (crossing)", ak_esc_stm32_on_comp_isr(&drv));
    expect(esc.wait_crossing == 0u, "stm32 comp cross");

    stm32_setup(1);
    drv.bemf_blanked = 1u;
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_CC2IF;
    COUNT("stm32, tim2 (blank)", ak_esc_stm32_on_tim2_isr(&drv));
    expect(drv.bemf_blanked == 0u && drv.tim2_blank_count == 1u,
           "stm32 tim2 blank");

    stm32_setup(1);
    esc.wait_crossing = 0u;
    esc.deadline_us = NOW;
    MMIO_REG(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        AK_ESC_TIM_SR_CC1IF;
    COUNT("stm32, tim2 (commutate)", ak_esc_stm32_on_tim2_isr(&drv));
    expect(esc.sector == 1u, "stm32 tim2 comm");

    stm32_setup(1);
    drv.adc_buf[0] = 1800u;
    drv.adc_buf[1] = 2448u;
    drv.adc_buf[2] = 2288u;
    MMIO_REG(AK_ESC_DMA1_BASE + AK_ESC_DMA_ISR_OFF) =
        AK_ESC_DMA_FLAG_TC(drv.hw.dma_ch_adc);
    COUNT("stm32, adc_dma_isr", ak_esc_stm32_on_adc_dma_isr(&drv));
    expect(drv.adc_isr_count == 1u, "stm32 adc");

    stm32_setup(1);
    fill_cap16(1100u, 1);
    MMIO_REG(AK_ESC_DMA1_BASE + AK_ESC_DMA_ISR_OFF) =
        AK_ESC_DMA_FLAG_TC(drv.hw.dma_ch_dshot);
    COUNT("stm32, dshot_dma (eRPM)", ak_esc_stm32_on_dshot_dma_isr(&drv, NOW));
    expect(drv.dshot_tx_active == 1u, "stm32 dshot rx");

    MMIO_REG(AK_ESC_DMA1_BASE + AK_ESC_DMA_ISR_OFF) =
        AK_ESC_DMA_FLAG_TC(drv.hw.dma_ch_dshot);
    COUNT("stm32, dshot_dma (TX done)",
          ak_esc_stm32_on_dshot_dma_isr(&drv, NOW + 60u));
    expect(drv.dshot_tx_active == 0u, "stm32 dshot tx done");

    stm32_setup(1);
    {
        const ak_esc_bridge_t br = {
            .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
            .duty = 6000u,
        };
        COUNT("stm32, set_bridge", ak_esc_stm32_set_bridge(&drv, &br));
    }

    print_size("sizeof(ak_esc_t) ", (unsigned)sizeof(ak_esc_t));
    print_size("sizeof(ak_esc_mailbox_t) ", (unsigned)sizeof(ak_esc_mailbox_t));
    print_size("sizeof(ak_esc_stm32_t) ", (unsigned)sizeof(ak_esc_stm32_t));
    syscall3(1, bad, 0, 0);
    for (;;) {
    }
}
