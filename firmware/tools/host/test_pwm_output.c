/*
 * Ordinary PWM motor output (dshot_khz 0) on the STM32F405: `make check-pwm`.
 *
 * The output, GPIO and SysTick drivers are the shipping ones. Their registers
 * are memory at the real addresses, and TIM3 is modelled from RM0090: preload,
 * update, the two PWM modes and polarity, at one tick per microsecond, so what
 * is measured is the level of a pin. Nothing here says a real timer agrees;
 * that is a scope's job.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "arch.h"

#include "ak_dshot_bidir.h"
#include "ak_dshot_timing.h"
#include "ak_output.h"

void DMA1_Stream4_IRQHandler(void);
void SysTick_Handler(void);
uint32_t ak_clk_sysclk_hz(void) { return 168000000u; }

static unsigned checks, failures;
#define CHECK(c, what) check((c) != 0, (what), __LINE__)
static void check(int ok, const char *what, int line)
{
    checks++;
    if (!ok && failures++ < 12) {
        printf("FAIL line %d: %s\n", line, what);
    }
}

/* --- the registers --- */

#define RAW(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define T3(offset) RAW(TIM3_BASE + (offset))
#define STREAM(s, offset) RAW(DMA1_BASE + 0x10u + 0x18u * (s) + (offset))
#define CR1 T3(0x00)
#define DIER T3(0x0C)
#define SR T3(0x10)
#define EGR T3(0x14)
#define CCMR1 T3(0x18)
#define CCMR2 T3(0x1C)
#define CCER T3(0x20)
#define CNT T3(0x24)
#define PSC T3(0x28)
#define ARR T3(0x2C)
#define CCR(m) T3(0x34u + 4u * (m))

static struct {
    uint32_t arr, ccr[4];
} shadow;

static void update_event(void)
{
    shadow.arr = ARR;
    for (unsigned m = 0; m < 4; m++) {
        shadow.ccr[m] = CCR(m);
    }
    CNT = 0;
    SR |= 1u;
}

static uint32_t last_access;

static void settle(void)
{
    if (last_access == TIM3_BASE + 0x14u && (EGR & 1u) != 0u) {
        update_event();
        EGR = 0u;
    }
    last_access = 0u;
}

volatile uint32_t *sim_reg(uint32_t addr)
{
    settle();
    last_access = addr;
    return (volatile uint32_t *)(uintptr_t)addr;
}

static void map(uintptr_t at, size_t n)
{
    if (mmap((void *)at, n, PROT_READ | PROT_WRITE,
             MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1,
             0) != (void *)at) {
        perror("mmap");
        exit(2);
    }
}

/* --- the four pins --- */

static uint32_t pull_of(unsigned m)
{
    static const uint32_t port[4] = {GPIOA_BASE, GPIOA_BASE, GPIOB_BASE,
                                     GPIOB_BASE};
    static const unsigned pin[4] = {6, 7, 0, 1};
    return (RAW(port[m] + 0x0Cu) >> (2u * pin[m])) & 3u;
}

static int level(unsigned m)
{
    const uint32_t ccmr = (m < 2 ? CCMR1 : CCMR2) >> (8u * (m & 1u));
    const uint32_t ccer = CCER >> (4u * m);
    const uint32_t ccr = (ccmr & 8u) ? shadow.ccr[m] : CCR(m);

    if ((ccmr & 3u) != 0u || (ccer & 1u) == 0u) { /* not driven */
        return pull_of(m) == GPIO_PUPD_PULLUP;
    }
    const uint32_t mode = (ccmr >> 4) & 7u;
    const int ref = mode == 6u ? CNT < ccr : mode == 7u ? CNT >= ccr : 0;
    return ref ^ (int)((ccer >> 1) & 1u);
}

typedef struct {
    uint64_t start;
    uint32_t width;
} pulse_t;

static uint64_t now_us;
static pulse_t last_pulse[4];
static unsigned pulses[4];
static int was_high[4];
static uint64_t rose_at[4];

static void forget_pulses(void)
{
    memset(pulses, 0, sizeof pulses);
    memset(last_pulse, 0, sizeof last_pulse);
}

/* One microsecond of PWM mode. DShot's bit timing is not modelled: it belongs
 * to the DMA, and check-dshot-bidir covers what is on it. */
static void run_us(uint32_t us)
{
    settle();
    CHECK(PSC == 83u, "the timer counts microseconds");
    while (us-- > 0u) {
        for (unsigned m = 0; m < 4; m++) {
            const int high = level(m);
            if (high && !was_high[m]) {
                rose_at[m] = now_us;
            } else if (!high && was_high[m]) {
                last_pulse[m].start = rose_at[m];
                last_pulse[m].width = (uint32_t)(now_us - rose_at[m]);
                pulses[m]++;
            }
            was_high[m] = high;
        }
        now_us++;
        if ((CR1 & 1u) != 0u) {
            if (CNT >= shadow.arr) {
                update_event();
                if ((CR1 & (1u << 3)) != 0u) { /* one pulse */
                    CR1 &= ~1u;
                }
            } else {
                CNT = CNT + 1u;
            }
        }
    }
}

/* --- the driver, as the board calls it --- */

static const ak_servo_out_t servos[2] = {{GPIOB_BASE, 8, 2, 3, 0},
                                         {GPIOB_BASE, 9, 2, 4, 0}};
static ak_output_frame_t frame;

static void set_rate(uint32_t khz) { ak_output_set_rate(khz); settle(); }
static void set_bidir(int on) { ak_output_set_bidirectional(on); settle(); }
static void write_frame(void) { ak_output_write(&frame); settle(); }
static void dma_done(void) { DMA1_Stream4_IRQHandler(); settle(); }
static void tick(void) { SysTick_Handler(); settle(); }
static void halt(void) { ak_output_halt(); settle(); }

static void motors(unsigned a, unsigned b, unsigned c, unsigned d)
{
    const unsigned v[4] = {a, b, c, d};
    for (unsigned m = 0; m < 4; m++) {
        frame.dshot[m] = ak_dshot_pack((uint16_t)v[m], 0);
    }
}

static void boot(void)
{
    /* Whatever the last run left: a rate to boot at and no frame in flight. */
    set_rate(300);
    dma_done();
    memset((void *)(uintptr_t)TIM3_BASE, 0, 0x400);
    memset((void *)(uintptr_t)DMA1_BASE, 0, 0x400);
    memset((void *)(uintptr_t)GPIOA_BASE, 0, 0x800);
    memset(&shadow, 0, sizeof shadow);
    memset(was_high, 0, sizeof was_high);
    last_access = 0u;
    now_us = 0u;
    forget_pulses();
    frame.servo_us[0] = frame.servo_us[1] = 1500;
    motors(0, 0, 0, 0);
    ak_output_init(TIM4_BASE, servos, 2);
    settle();
}

/* --- what must hold --- */

/* In PWM: four ordinary outputs, not inverted, nothing of DShot running. */
static void expect_pwm(void)
{
    CHECK(ak_output_dshot_hz() == 0u, "the driver says PWM");
    CHECK(CCER == 0x1111u, "four outputs, active high");
    CHECK(CCMR1 == 0x6868u && CCMR2 == 0x6868u, "PWM1 with preload, no capture");
    CHECK(DIER == 0u, "no DMA request");
    CHECK(PSC == 83u && ARR == 19999u, "1 us ticks, 20 ms period");
    for (unsigned s = 0; s < 8; s++) {
        if (s == 2 || s == 4 || s == 5 || s == 7) {
            CHECK((STREAM(s, 0) & 1u) == 0u, "no DMA stream running");
        }
    }
    for (unsigned m = 0; m < 4; m++) {
        CHECK(pull_of(m) == GPIO_PUPD_NONE, "no pull on a motor pad");
        CHECK(CCR(m) >= 1000u && CCR(m) <= 2000u, "a width of 1000 to 2000 us");
    }
}

/* The word on the wire: bit 1 from the compare register, the rest from the
 * burst buffer the stream points at. */
static uint16_t sent_word(unsigned m)
{
    const uint16_t *dma = (const uint16_t *)(uintptr_t)STREAM(4, 0x0C);
    uint16_t word = CCR(m) == ak_output_ccr_one();
    for (unsigned b = 0; b < 15; b++) {
        word = (uint16_t)((word << 1) |
                          (dma[b * 4 + m] == ak_output_ccr_one()));
    }
    return word;
}

/* A whole DShot frame and what follows it, at `khz`, as if PWM had never been. */
static void expect_dshot(uint32_t khz, int bidir)
{
    const uint32_t period = 84000u / khz - 1u;

    dma_done(); /* finish anything in flight */
    motors(48, 1047, 1500, 2047);
    write_frame();
    CHECK(ak_output_dshot_hz() == khz * 1000u, "the driver says DShot");
    CHECK(ak_output_dshot_period() == period && ARR == period, "bit period");
    CHECK(PSC == 0u, "the timer counts at 84 MHz");
    CHECK(CCMR1 == 0x6868u && CCMR2 == 0x6868u, "outputs");
    CHECK(CCER == (bidir ? 0x3333u : 0x1111u), "polarity");
    CHECK(DIER == TIM_DIER_CC1DE, "the burst is requested");
    CHECK((STREAM(4, 0) & 1u) != 0u && STREAM(4, 0x04) == 68u &&
              STREAM(4, 0x08) == TIM3_BASE + 0x4Cu,
          "the burst is armed");
    for (unsigned m = 0; m < 4; m++) {
        const uint16_t want = bidir ? ak_dshot_bidir_frame(frame.dshot[m])
                                    : frame.dshot[m];
        CHECK(sent_word(m) == want, "the frame");
        CHECK(pull_of(m) == (bidir ? GPIO_PUPD_PULLUP : GPIO_PUPD_NONE),
              "the pull");
    }
    dma_done();
    CHECK(DIER == (bidir ? 0x1E00u : 0u), "capture only when bidirectional");
    CHECK(CCER == (bidir ? 0xBBBBu : 0x1111u), "turned round or left");
    motors(0, 0, 0, 0);
}

/* --- the tests --- */

static uint32_t width_for(unsigned value)
{
    return value < 48u ? 1000u : 1000u + ((value - 48u) * 1000u + 999u) / 1999u;
}

static void test_boot_and_widths(void)
{
    boot();
    CHECK(PSC == 0u && CCER == 0x1111u, "boots as DShot");
    for (unsigned m = 0; m < 4; m++) {
        CHECK(CCR(m) == 0u && !level(m), "low until a frame");
    }

    set_rate(0);
    expect_pwm();
    run_us(19999);
    CHECK(pulses[0] + pulses[1] + pulses[2] + pulses[3] == 0u && !level(0),
          "low for the first period");
    run_us(41002);
    for (unsigned m = 0; m < 4; m++) {
        CHECK(pulses[m] == 3u && last_pulse[m].width == 1000u &&
                  last_pulse[m].start == 60000u,
              "then 1000 us every 20 ms");
    }

    motors(0, 48, 1048, 2047);
    write_frame();
    run_us(40000);
    CHECK(last_pulse[0].width == 1000u, "stop");
    CHECK(last_pulse[1].width == 1000u, "minimum throttle");
    CHECK(last_pulse[2].width == 1501u || last_pulse[2].width == 1500u,
          "middle throttle");
    CHECK(last_pulse[3].width == 2000u, "full throttle");

    uint32_t before = 1000u;
    for (unsigned v = 0; v < 2048; v++) {
        motors(v, v, v, v);
        write_frame();
        const uint32_t want = width_for(v);
        CHECK(CCR(0) >= before && (CCR(0) + 1u >= want && CCR(0) <= want + 1u),
              "width follows throttle");
        CHECK(v >= 48u || CCR(0) == 1000u, "a command is stopped");
        before = CCR(0);
    }

    /* A new width never cuts or stretches the pulse being sent. */
    motors(0, 0, 0, 0);
    write_frame();
    run_us(40000);
    while (!(level(0) && CNT == 500u)) {
        run_us(1);
    }
    motors(2047, 2047, 2047, 2047);
    write_frame();
    run_us(600);
    CHECK(last_pulse[0].width == 1000u, "the pulse in flight keeps its width");
    run_us(22000);
    CHECK(last_pulse[0].width == 2000u, "the next one has the new width");
}

static void test_stale_and_halt(void)
{
    boot();
    set_rate(0);
    motors(2047, 2047, 2047, 2047);
    write_frame();
    for (int i = 0; i < 99; i++) {
        tick();
    }
    CHECK(CCR(0) == 2000u && CCR(3) == 2000u, "99 ms without a write");
    tick();
    for (unsigned m = 0; m < 4; m++) {
        CHECK(CCR(m) == 1000u, "100 ms without a write stops the motor");
    }
    run_us(40000);
    CHECK(last_pulse[0].width == 1000u && last_pulse[3].width == 1000u,
          "and the pin says so");
    write_frame();
    CHECK(CCR(0) == 2000u, "the next write drives again");
    for (int i = 0; i < 5000; i++) {
        write_frame();
        tick();
    }
    CHECK(CCR(0) == 2000u, "a loop that writes is left alone");
    halt();
    for (unsigned m = 0; m < 4; m++) {
        CHECK(CCR(m) == 1000u, "a fault stops the motor");
    }
    run_us(40000);
    CHECK(last_pulse[0].width == 1000u && last_pulse[3].width == 1000u,
          "halted on the pin");
    expect_pwm();

    /* Repeating the setting, as any parameter change does, disturbs nothing. */
    write_frame();
    const uint32_t cnt = CNT;
    set_rate(0);
    set_bidir(0);
    set_bidir(1);
    set_rate(0);
    CHECK(CCR(0) == 2000u && CNT == cnt, "0 again leaves the output running");
    expect_pwm();

    /* Neither does anything to DShot. */
    boot();
    motors(1000, 1000, 1000, 1000);
    write_frame();
    const uint32_t ccr = CCR(0), arr = ARR, ccer = CCER;
    for (int i = 0; i < 300; i++) {
        tick();
    }
    halt();
    CHECK(CCR(0) == ccr && ARR == arr && CCER == ccer && DIER == TIM_DIER_CC1DE,
          "DShot is untouched by the tick and a halt");
}

static void test_switches(void)
{
    static const uint32_t rates[3] = {150, 300, 600};

    for (unsigned r = 0; r < 3; r++) {
        for (int bidir = 0; bidir < 2; bidir++) {
            boot();
            set_bidir(bidir);
            set_rate(rates[r]);
            expect_dshot(rates[r], bidir);
            set_rate(0);
            expect_pwm();
            run_us(60000);
            CHECK(last_pulse[0].width == 1000u && last_pulse[3].width == 1000u,
                  "1000 us high, not 19 ms");
            set_rate(rates[r]);
            expect_dshot(rates[r], bidir);
        }
    }

    /* Bidirectional asked for, or withdrawn, while in PWM. */
    boot();
    set_rate(0);
    set_bidir(1);
    write_frame();
    expect_pwm();
    set_rate(600);
    expect_dshot(600, 1);
    set_rate(0);
    set_bidir(0);
    write_frame();
    expect_pwm();
    set_rate(300);
    expect_dshot(300, 0);

    /* Switched at the three moments DShot has: a frame in flight, a capture
     * window open, and an interrupt that arrives after the switch. */
    for (int moment = 0; moment < 3; moment++) {
        boot();
        set_bidir(1);
        write_frame();
        if (moment == 1) {
            dma_done();
            CHECK(DIER == 0x1E00u, "a window is open");
        }
        set_rate(0);
        if (moment == 2) {
            dma_done();
        }
        expect_pwm();
        CHECK(!ak_output_busy(), "no frame left in flight");
        write_frame();
        expect_pwm();
        set_rate(300);
        expect_dshot(300, 1);
    }
}

/* Every order of every thing that can happen, seven deep. */
enum { OP_PWM, OP_300, OP_600, OP_ON, OP_OFF, OP_WRITE, OP_DONE, OPS };

static void test_every_order(void)
{
    unsigned total = 1;
    for (int i = 0; i < 7; i++) {
        total *= OPS;
    }
    for (unsigned n = 0; n < total && failures == 0; n++) {
        int pwm = 0, wanted = 0, on_wire = 0;
        unsigned code = n;

        boot();
        for (int i = 0; i < 7; i++, code /= OPS) {
            switch (code % OPS) {
            case OP_PWM: set_rate(0); pwm = 1; on_wire = 0; break;
            case OP_300: set_rate(300); pwm = 0; break;
            case OP_600: set_rate(600); pwm = 0; break;
            case OP_ON: set_bidir(1); wanted = 1; break;
            case OP_OFF: set_bidir(0); wanted = 0; break;
            case OP_WRITE:
                if (!pwm && !ak_output_busy()) {
                    on_wire = wanted;
                }
                write_frame();
                break;
            case OP_DONE:
                if (ak_output_busy()) {
                    dma_done();
                }
                break;
            default: break;
            }
            if (pwm) {
                expect_pwm();
                continue;
            }
            CHECK(PSC == 0u, "DShot timebase");
            CHECK(ARR == 0xFFFFu || ARR == ak_output_dshot_period(), "period");
            CHECK(CCER == 0x1111u || (on_wire && (CCER == 0x3333u ||
                                                  CCER == 0xBBBBu)),
                  "inverted only once a bidirectional frame has been written");
            for (unsigned m = 0; m < 4; m++) {
                CHECK(pull_of(m) ==
                          (on_wire ? GPIO_PUPD_PULLUP : GPIO_PUPD_NONE),
                      "the pull matches the frame on the wire");
            }
        }
        /* And whatever happened, both modes still work afterwards. */
        set_rate(0);
        expect_pwm();
        set_rate(300);
        expect_dshot(300, wanted);
    }
}

int main(void)
{
    map(0x40000000u, 0x30000); /* TIM2-8, GPIO, RCC, DMA1 */
    map(0xE000E000u, 0x1000);  /* NVIC */

    test_boot_and_widths();
    test_stale_and_halt();
    test_switches();
    test_every_order();

    printf("%u checks, %u failures\n", checks, failures);
    return failures != 0;
}
