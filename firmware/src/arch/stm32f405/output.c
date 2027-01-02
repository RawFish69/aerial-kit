#include "arch.h"

#include "ak_output.h"
#include "ak_dshot_bidir.h"
#include "ak_dshot_timing.h"
#include "ak_time.h"

/*
 * Motors and servos on the STM32F405.
 *
 * Servos are ordinary timer PWM: a timer at 1 MHz, a 20 ms period, and a
 * compare value that is the pulse width in microseconds. **Which timer and
 * which pads are board facts**, handed in by `ak_output_init()` - the WeAct
 * board's servos are TIM2 channels 1-2 on PA0/PA1 and the Feather's are TIM4
 * channels 3-4 on PB8/PB9, because the Feather's breakout does not bring PA0 or
 * PA1 out. Both timers are on APB1 and count at 84 MHz, so nothing below the
 * pin and register selection is different between them.
 *
 * Motors are DShot, one timer period per bit on TIM3, so the bit rate is the
 * timer rate: 84 MHz / 280 = 300 kHz for DShot300. The compare values for a
 * '0' and a '1' are the duty cycles the ESC reads. Four channels are updated at
 * once by a DMA burst into TIM3_DMAR, triggered by the compare event of
 * channel 1, and the compare preload is what makes that safe: a write lands in
 * the preload register and takes effect at the next period boundary, so a
 * transfer arriving mid-bit cannot stretch or clip the bit it arrives in.
 *
 * The first bit of every frame is loaded by hand. The DMA's first burst lands
 * one period later than the values it carries are supposed to be used, so the
 * buffer starts at bit 2 and bit 1 is written directly. That off-by-one is the
 * kind of thing that shows up as a one-bit shift in the ESC's throttle, which
 * is why it is written down here and checked by eye on a scope.
 *
 * Bidirectional DShot is opt-in (ak_output_set_bidirectional) and uses the same
 * timer and the same DMA burst, with the channel polarity flipped so that the
 * line idles high. When the burst ends, TIM3 is turned round: the channels
 * become input captures on both edges, each with its own DMA1 stream, and the
 * ESC's reply lands as timestamps. The next write stops the capture whatever
 * has or has not arrived, turns the timer back and sends its frame, so a reply
 * can never hold up or change motor output; it is decoded after that frame has
 * started. With the mode off none of this code touches a register.
 *
 * A rate of 0 turns the motor outputs into ordinary PWM instead, for an ESC
 * that has no DShot: the same timer at 1 MHz, a 20 ms period, and 1000 us for
 * stopped. It is never inverted and never captures, whatever was asked of
 * bidirectional DShot. A PWM timer goes on pulsing whatever the processor is
 * doing, where DShot simply stops, so ak_output_halt() (the fault handlers)
 * and ak_output_tick() (a main loop that has stopped writing) put it back to
 * 1000. Neither runs if an interrupt handler never returns: docs/07-outputs.md.
 *
 * Every number in this file is a claim about hardware. The scope check is the
 * only thing that turns it into a fact - see docs/07-outputs.md.
 */

#define AK_SERVO_TIMER_HZ   84000000u /* the servo timers are on APB1, whose timer clock is x2 */
#define AK_SERVO_TICK_HZ    1000000u  /* 1 us resolution */
#define AK_SERVO_PERIOD_US  20000u    /* 50 Hz */

#define AK_DSHOT_TIMER_HZ   84000000u /* TIM3, also APB1 */
#define AK_DSHOT_GAP_US     2u        /* idle between frames, at least a bit time */

#define AK_MOTOR_PWM_PERIOD_US 20000u /* 50 Hz: every PWM ESC takes it */
#define AK_MOTOR_PWM_MIN_US    1000u
#define AK_MOTOR_PWM_SPAN_US   1000u
#define AK_MOTOR_PWM_STALE_MS  100u   /* no write for this long: stop */

/* The servo bank, from ak_output_init(). The channel is kept per servo because
 * it is not always 1 and 2: TIM4's free pair on the Feather is 3 and 4, so the
 * compare register ak_output_write() must write is a per-servo answer. */
static uint32_t servo_timer;
static uint32_t servo_timers[AK_MAX_SERVOS];
static uint8_t  servo_channel[AK_MAX_SERVOS];
static unsigned servo_count;

static uint16_t dshot_entries[AK_DSHOT_ENTRIES];
static uint16_t dshot_period;      /* timer ticks per bit */
static uint16_t dshot_ccr_zero;
static uint16_t dshot_ccr_one;
static uint32_t dshot_hz = 300000u;
static uint32_t dshot_frames;
static uint32_t dshot_skipped;     /* frames that arrived while DMA was busy */
static volatile int dshot_busy;
static volatile int motor_pwm;             /* set by a rate of 0 */
static volatile uint32_t motor_pwm_age_ms; /* since the last write */

/* Bidirectional DShot. `bidir_on` is what the hardware is set up for and
 * changes only between frames; `bidir_wanted` is what was last asked. */
#define AK_TIM_CC_DMA_REQUESTS (0xFu << 9)  /* TIM_DIER CC1DE..CC4DE */
#define AK_TIM_CCMR_OUTPUT     0x6868u      /* two channels: PWM1, preload */
#define AK_TIM_CCMR_CAPTURE    0x3131u      /* two channels: TIx, filter 8 */
#define AK_TIM_CCER_NORMAL     0x1111u      /* four outputs, active high */
#define AK_TIM_CCER_INVERTED   0x3333u      /* four outputs, active low */
#define AK_TIM_CCER_CAPTURE    0xBBBBu      /* four inputs, both edges */

/* TIM3 CH1..CH4 capture requests, all DMA1 channel 5 (RM0090 table 42). */
static const uint8_t reply_stream[AK_MAX_MOTORS] = {
    AK_DMA_TIM3_STREAM, 5u, 7u, 2u,
};

static volatile uint8_t bidir_on;
static uint8_t bidir_wanted;
static volatile uint8_t listening;
/* Two banks: one is being captured into while the other is being decoded. */
static uint16_t reply_edges[2][AK_MAX_MOTORS][AK_DSHOT_BIDIR_EDGES];
static uint8_t reply_bank;
static ak_dshot_telem_t reply_telem[AK_MAX_MOTORS];
static uint32_t replies_cut; /* windows the next frame closed too early */

static void gpio_af(uint32_t port, uint8_t pin, uint8_t af, uint32_t speed)
{
    ak_pin_af(AK_PIN(port, pin), af, GPIO_PUPD_NONE);
    uint32_t shift = (uint32_t)pin * 2u;
    GPIO_OSPEEDR(port) = (GPIO_OSPEEDR(port) & ~(0x3u << shift)) |
                         ((uint32_t)speed << shift);
}

static void timer_channel_pwm(uint32_t timer, uint8_t channel, uint8_t invert)
{
    volatile uint32_t *ccmr = channel <= 2 ? &TIM_CCMR1(timer) : &TIM_CCMR2(timer);
    uint32_t shift = (channel == 1u || channel == 3u) ? 4u : 12u;

    /* PWM mode 1, compare preload on: the compare value a write puts here is
     * latched at the next update event, not used immediately. */
    *ccmr = (*ccmr & ~(0x7u << shift)) |
            ((uint32_t)TIM_CCMR_OCM_PWM1 << shift) |
            (1u << (shift - 1u));

    TIM_CCER(timer) |= TIM_CCER_CCE(channel);
    if (invert) {
        TIM_CCER(timer) |= TIM_CCER_CCE(channel) << 1u; /* CCxP */
    }
}

/* The compare register of one channel: the one ak_output_write() puts a pulse
 * width in, and the one the center value is loaded into at init. */
static volatile uint32_t *channel_ccr(uint32_t timer, uint8_t channel)
{
    switch (channel) {
    case 1u: return &TIM_CCR1(timer);
    case 2u: return &TIM_CCR2(timer);
    case 3u: return &TIM_CCR3(timer);
    default: return &TIM_CCR4(timer);
    }
}

/* The clock gate of the servo timer the board named. A mapping rather than a
 * guess: the two timers this tree's F405 boards put servos on, both on APB1. A
 * board asking for a third gets no gate here and says so through a servo that
 * does not move, which is the same answer a wrong pad gives. */
static void servo_timer_clock(uint32_t timer)
{
    if (timer == TIM2_BASE) {
        RCC_APB1ENR |= RCC_APB1ENR_TIM2EN;
    } else if (timer == TIM4_BASE) {
        RCC_APB1ENR |= RCC_APB1ENR_TIM4EN;
    } else if (timer == TIM8_BASE) {
        RCC_APB2ENR |= RCC_APB2ENR_TIM8EN;
    }
}

static void stream_stop(unsigned stream)
{
    DMA_SxCR(DMA1_BASE, stream) &= ~DMA_SxCR_EN;
    /* EN reads back set until a transfer in progress has finished. Bounded:
     * nothing on the output path may wait for ever. */
    for (unsigned spin = 0u;
         spin < 1000u && (DMA_SxCR(DMA1_BASE, stream) & DMA_SxCR_EN) != 0u;
         spin++) {
    }
    if (stream < 4u) {
        DMA_LIFCR(DMA1_BASE) = DMA_IFCR_CLEAR(stream);
    } else {
        DMA_HIFCR(DMA1_BASE) = DMA_IFCR_CLEAR(stream);
    }
}

/* Stream 4 as the frame's burst, not yet enabled. */
static void frame_stream_setup(void)
{
    DMA_SxCR(DMA1_BASE, AK_DMA_TIM3_STREAM) = 0;
    DMA_SxPAR(DMA1_BASE, AK_DMA_TIM3_STREAM) =
        (uint32_t)(uintptr_t)&TIM_DMAR(TIM3_BASE);
    DMA_SxM0AR(DMA1_BASE, AK_DMA_TIM3_STREAM) = (uint32_t)(uintptr_t)&dshot_entries[AK_MAX_MOTORS];
    DMA_SxNDTR(DMA1_BASE, AK_DMA_TIM3_STREAM) =
        (AK_DSHOT_GROUPS - 1u) * AK_MAX_MOTORS;
    DMA_SxCR(DMA1_BASE, AK_DMA_TIM3_STREAM) =
        DMA_SxCR_DIR_M2P | DMA_SxCR_MINC | DMA_SxCR_PSIZE_16 |
        DMA_SxCR_MSIZE_16 | DMA_SxCR_PL_HIGH | DMA_SxCR_TCIE |
        DMA_SxCR_CHSEL(AK_DMA_TIM3_CHANNEL);
}

/* The pull on the four motor pads. Pulled up, the line stays at the inverted
 * idle level while nothing drives it. */
static void motor_pads_pull(uint32_t pull)
{
    static const struct {
        uint32_t port;
        uint8_t pin;
    } pads[AK_MAX_MOTORS] = {
        {GPIOA_BASE, 6u}, {GPIOA_BASE, 7u}, {GPIOB_BASE, 0u}, {GPIOB_BASE, 1u},
    };

    for (unsigned i = 0u; i < AK_MAX_MOTORS; i++) {
        uint32_t shift = (uint32_t)pads[i].pin * 2u;
        GPIO_PUPDR(pads[i].port) =
            (GPIO_PUPDR(pads[i].port) & ~(0x3u << shift)) | (pull << shift);
    }
}

/* TIM3 as the frame's four PWM outputs, at the polarity `ccer` says, with every
 * compare value zero and the burst stream ready. Only between frames. */
static void timer_drive(uint32_t ccer)
{
    stream_stop(AK_DMA_TIM3_STREAM);

    TIM_CCER(TIM3_BASE) = 0u; /* the direction bits lock while enabled */
    TIM_CCMR1(TIM3_BASE) = AK_TIM_CCMR_OUTPUT;
    TIM_CCMR2(TIM3_BASE) = AK_TIM_CCMR_OUTPUT;
    TIM_ARR(TIM3_BASE) = dshot_period;
    TIM_CCR1(TIM3_BASE) = 0;
    TIM_CCR2(TIM3_BASE) = 0;
    TIM_CCR3(TIM3_BASE) = 0;
    TIM_CCR4(TIM3_BASE) = 0;
    TIM_EGR(TIM3_BASE) = TIM_EGR_UG;
    TIM_SR(TIM3_BASE) = 0u;
    TIM_CCER(TIM3_BASE) = ccer;

    frame_stream_setup();
}

/* The other way: let go of the four lines and timestamp what arrives. Called
 * from the burst's completion interrupt. */
static void listen_begin(void)
{
    volatile uint32_t *const ccr[AK_MAX_MOTORS] = {
        &TIM_CCR1(TIM3_BASE), &TIM_CCR2(TIM3_BASE),
        &TIM_CCR3(TIM3_BASE), &TIM_CCR4(TIM3_BASE),
    };

    TIM_CCER(TIM3_BASE) = 0u;
    TIM_CCMR1(TIM3_BASE) = AK_TIM_CCMR_CAPTURE;
    TIM_CCMR2(TIM3_BASE) = AK_TIM_CCMR_CAPTURE;
    TIM_ARR(TIM3_BASE) = 0xFFFFu;
    TIM_EGR(TIM3_BASE) = TIM_EGR_UG; /* the window is timed from CNT = 0 */
    TIM_CCER(TIM3_BASE) = AK_TIM_CCER_CAPTURE;

    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        unsigned stream = reply_stream[m];

        stream_stop(stream);
        DMA_SxPAR(DMA1_BASE, stream) = (uint32_t)(uintptr_t)ccr[m];
        DMA_SxM0AR(DMA1_BASE, stream) =
            (uint32_t)(uintptr_t)reply_edges[reply_bank][m];
        DMA_SxNDTR(DMA1_BASE, stream) = AK_DSHOT_BIDIR_EDGES;
        DMA_SxCR(DMA1_BASE, stream) =
            DMA_SxCR_MINC | DMA_SxCR_PSIZE_16 | DMA_SxCR_MSIZE_16 |
            DMA_SxCR_PL_HIGH | DMA_SxCR_CHSEL(AK_DMA_TIM3_CHANNEL);
        DMA_SxCR(DMA1_BASE, stream) |= DMA_SxCR_EN;
    }

    TIM_SR(TIM3_BASE) = 0u;
    TIM_DIER(TIM3_BASE) = AK_TIM_CC_DMA_REQUESTS;
    listening = 1u;
}

/* What one stopped window held, still to be decoded. */
typedef struct {
    unsigned edges[AK_MAX_MOTORS];
    uint8_t bank;
    uint8_t heard; /* there was a window, and it ran its whole length */
} reply_window_t;

/* Stops the capture, if one is running. Does not wait for the ESC. */
static reply_window_t listen_end(void)
{
    reply_window_t window = {{0u}, 0u, 0u};

    if (!listening) {
        return window;
    }
    TIM_DIER(TIM3_BASE) = 0u;
    /* The update flag means the counter has been right round, 780 us. */
    window.heard =
        (TIM_SR(TIM3_BASE) & TIM_SR_UIF) != 0u ||
        TIM_CNT(TIM3_BASE) >= ak_dshot_bidir_listen_us(dshot_hz / 1000u) *
                                  (AK_DSHOT_TIMER_HZ / 1000000u);
    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        stream_stop(reply_stream[m]);
        window.edges[m] =
            AK_DSHOT_BIDIR_EDGES - DMA_SxNDTR(DMA1_BASE, reply_stream[m]);
    }
    listening = 0u;
    if (!window.heard) {
        /* The loop is shorter than a reply. A part of one can pass a four bit
         * checksum, so none of it is read. */
        replies_cut++;
    }
    window.bank = reply_bank;
    reply_bank ^= 1u;
    return window;
}

static void listen_report(const reply_window_t *window)
{
    if (!window->heard) {
        return;
    }

    const uint32_t bit_ticks =
        ak_dshot_bidir_reply_bit_ticks(AK_DSHOT_TIMER_HZ, dshot_hz / 1000u);
    const uint32_t now = ak_time_ms();

    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        uint16_t value = 0u;
        ak_dshot_reply_t reply = ak_dshot_bidir_decode(
            reply_edges[window->bank][m], window->edges[m], bit_ticks, &value);

        ak_dshot_telem_update(&reply_telem[m], reply, value, now);
    }
}

static void motor_pwm_stop(void)
{
    TIM_CCR1(TIM3_BASE) = AK_MOTOR_PWM_MIN_US;
    TIM_CCR2(TIM3_BASE) = AK_MOTOR_PWM_MIN_US;
    TIM_CCR3(TIM3_BASE) = AK_MOTOR_PWM_MIN_US;
    TIM_CCR4(TIM3_BASE) = AK_MOTOR_PWM_MIN_US;
}

void ak_output_halt(void)
{
    if (motor_pwm) {
        motor_pwm_stop();
    }
}

void ak_output_tick(void)
{
    if (motor_pwm && motor_pwm_age_ms < AK_MOTOR_PWM_STALE_MS &&
        ++motor_pwm_age_ms == AK_MOTOR_PWM_STALE_MS) {
        motor_pwm_stop();
    }
}

/* One motor's pulse from the DShot frame the core built: the throttle field is
 * the top 11 bits, and everything under 48 is a command rather than a
 * throttle, which for PWM means stopped. */
static uint16_t motor_pwm_us(uint16_t dshot_frame)
{
    uint32_t value = (uint32_t)dshot_frame >> 5;
    const uint32_t span = AK_DSHOT_MAX_THROTTLE - AK_DSHOT_MIN_THROTTLE;

    if (value < AK_DSHOT_MIN_THROTTLE) {
        return AK_MOTOR_PWM_MIN_US;
    }
    return (uint16_t)(AK_MOTOR_PWM_MIN_US +
                      ((value - AK_DSHOT_MIN_THROTTLE) * AK_MOTOR_PWM_SPAN_US +
                       span / 2u) / span);
}

static void motor_pwm_start(void)
{
    /* Nothing of DShot is left running. The burst's interrupt is told first
     * that there is no reply to listen for, then a window already open is
     * dropped and a frame in flight abandoned. */
    bidir_on = 0u;
    (void)listen_end();
    TIM_DIER(TIM3_BASE) = 0u;

    TIM_PSC(TIM3_BASE) = (AK_DSHOT_TIMER_HZ / AK_SERVO_TICK_HZ) - 1u;
    dshot_period = (uint16_t)(AK_MOTOR_PWM_PERIOD_US - 1u);
    /* Not inverted, and every line low. A line that was idling high for
     * bidirectional DShot must not run on into the first pulse. */
    timer_drive(AK_TIM_CCER_NORMAL);
    motor_pads_pull(GPIO_PUPD_NONE);
    dshot_busy = 0;

    motor_pwm_age_ms = 0u;
    motor_pwm = 1;
    motor_pwm_stop(); /* preloaded: the first pulse is the next period */
}

static void motor_pwm_end(void)
{
    motor_pwm = 0;
    TIM_PSC(TIM3_BASE) = 0;
    timer_drive(AK_TIM_CCER_NORMAL); /* bidirectional inverts at the next write */
}

void ak_output_init(uint32_t timer, const ak_servo_out_t *servos, unsigned count)
{
    /* TIM3 and the servo timer are on APB1, and the timer clock on APB1 is
     * twice the bus clock when the prescaler is not 1 - 84 MHz here, which is
     * where the bit rates below come from. */
    RCC_APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN;

    /* --- servos: the pads and the timer the board named --- */
    servo_timer = timer;
    servo_count = count > AK_MAX_SERVOS ? AK_MAX_SERVOS : count;

    for (unsigned i = 0; i < servo_count; i++) {
        uint32_t t = servos[i].timer != 0u ? servos[i].timer : servo_timer;
        servo_timers[i] = t;
        servo_channel[i] = servos[i].channel;
        servo_timer_clock(t);
        /* TIM8 counts at twice APB2, which is twice what TIM2-5 count at. */
        uint32_t hz = t == TIM8_BASE ? 2u * AK_SERVO_TIMER_HZ : AK_SERVO_TIMER_HZ;
        TIM_PSC(t) = (hz / AK_SERVO_TICK_HZ) - 1u;
        TIM_ARR(t) = AK_SERVO_PERIOD_US - 1u;
        /* No pulse until the first ak_output_write(), which carries the trim.
         * Starting at 1500 would throw a servo whose trimmed centre is far
         * from it, past its linkage's range, on every power-up. */
        *channel_ccr(t, servo_channel[i]) = 0u;
        timer_channel_pwm(t, servo_channel[i], 0);
        gpio_af(servos[i].port, servos[i].pin, servos[i].af, GPIO_SPEED_HIGH);
    }
    for (unsigned i = 0; i < servo_count; i++) {
        uint32_t t = servo_timers[i];
        if (t == TIM8_BASE) {
            TIM_BDTR(t) |= TIM_BDTR_MOE;
        }
        TIM_CR1(t) = TIM_CR1_ARPE;
        TIM_EGR(t) = TIM_EGR_UG;
        TIM_CR1(t) |= TIM_CR1_CEN;
    }

    /* --- motors: TIM3 CH1 PA6, CH2 PA7, CH3 PB0, CH4 PB1 --- */
    gpio_af(GPIOA_BASE, 6, 2, GPIO_SPEED_FAST);
    gpio_af(GPIOA_BASE, 7, 2, GPIO_SPEED_FAST);
    gpio_af(GPIOB_BASE, 0, 2, GPIO_SPEED_FAST);
    gpio_af(GPIOB_BASE, 1, 2, GPIO_SPEED_FAST);

    TIM_PSC(TIM3_BASE) = 0;
    TIM_CCR1(TIM3_BASE) = 0;
    TIM_CCR2(TIM3_BASE) = 0;
    TIM_CCR3(TIM3_BASE) = 0;
    TIM_CCR4(TIM3_BASE) = 0;
    for (uint8_t channel = 1; channel <= 4; channel++) {
        timer_channel_pwm(TIM3_BASE, channel, 0);
    }
    TIM_CR1(TIM3_BASE) = TIM_CR1_ARPE;

    /* --- the DMA burst that writes all four compare registers at once ---
     *
     * DCR.DBA is the burst base, counted in 32-bit words from the timer's base
     * address: CCR1 is at 0x34, which is word 13. DCR.DBL of 3 asks for four
     * transfers of 16 bits, which is CCR1, CCR2, CCR3 and CCR4 in that order -
     * the order the buffer in ak_dshot_timing.c is laid out in. */
    TIM_DCR(TIM3_BASE) = TIM_DCR_DBA(0x34u / 4u) | TIM_DCR_DBL(3u);

    frame_stream_setup();

    NVIC_ISER0 = 1u << DMA1_STREAM4_IRQ;

    /* The burst runs on the compare event of channel 1: one burst per bit
     * period, which is exactly one group of four compare values. The request
     * is *not* enabled here, only for the length of a frame (ak_output_write
     * turns it on, the interrupt off): with it on while the stream is off,
     * every period's compare queues a request, and the first one served when
     * the stream starts wrote bit 2 over the bit 1 just loaded by hand -
     * compare preload is on, so bit 1 had not been latched yet - and every
     * frame went out fifteen bits long. Betaflight's DShot driver gates the
     * timer's DMA request off between frames for the same reason. */
    TIM_DIER(TIM3_BASE) = 0u;
    TIM_EGR(TIM3_BASE) = TIM_EGR_UG;

    /* The registers above are the normal mode's; the other is asked for
     * again. */
    bidir_on = 0u;
    bidir_wanted = 0u;
    listening = 0u;
    motor_pwm = 0;
    dshot_busy = 0;

    ak_output_set_rate(dshot_hz / 1000u);
    TIM_CR1(TIM3_BASE) |= TIM_CR1_CEN;
}

void ak_output_set_rate(uint32_t khz)
{
    if (khz == 0u) {
        if (!motor_pwm) {
            motor_pwm_start();
        }
        return;
    }
    if (khz != 150u && khz != 300u && khz != 600u) {
        return;
    }
    dshot_hz = khz * 1000u;

    /* One timer period per bit, so the period is the timer clock over the bit
     * rate. 84 MHz / 300 kHz = 280 ticks. */
    uint32_t ticks = AK_DSHOT_TIMER_HZ / dshot_hz;
    dshot_period = (uint16_t)(ticks - 1u);
    dshot_ccr_zero = ak_dshot_ccr_zero((uint16_t)ticks);
    dshot_ccr_one = ak_dshot_ccr_one((uint16_t)ticks);

    /* A capture window keeps its own period; timer_drive() loads this one. */
    if (motor_pwm) {
        motor_pwm_end();
    } else if (!listening) {
        TIM_ARR(TIM3_BASE) = dshot_period;
    }
}

/* Encodes one frame per motor and starts the burst. */
static void send_frame(const uint16_t dshot[AK_MAX_MOTORS])
{
    ak_dshot_fill(dshot_entries, dshot, dshot_ccr_zero, dshot_ccr_one);

    /* Bit 1 by hand; the DMA starts at bit 2, one period behind. */
    TIM_CCR1(TIM3_BASE) = dshot_entries[0];
    TIM_CCR2(TIM3_BASE) = dshot_entries[1];
    TIM_CCR3(TIM3_BASE) = dshot_entries[2];
    TIM_CCR4(TIM3_BASE) = dshot_entries[3];

    dshot_busy = 1;
    /* Non-circular DMA leaves NDTR at 0 after a transfer completes; reload
     * the count and clear stale flags before enabling the stream so frame
     * 2..N carry the full burst. No stale compare event, then the stream,
     * then the request: the first transfer is then the next compare, after
     * the update that latches bit 1. TIM_SR is write-zero-to-clear, so ones
     * elsewhere leave the rest alone. */
    DMA_HIFCR(DMA1_BASE) = DMA_IFCR_CLEAR(AK_DMA_TIM3_STREAM);
    DMA_SxNDTR(DMA1_BASE, AK_DMA_TIM3_STREAM) =
        (AK_DSHOT_GROUPS - 1u) * AK_MAX_MOTORS;
    TIM_SR(TIM3_BASE) = ~TIM_SR_CC1IF;
    DMA_SxCR(DMA1_BASE, AK_DMA_TIM3_STREAM) |= DMA_SxCR_EN;
    TIM_DIER(TIM3_BASE) |= TIM_DIER_CC1DE;
}

/* The same frame in bidirectional mode, or on the way into or out of it. The
 * previous window is closed first and read last. */
static void send_frame_turned_round(const uint16_t dshot[AK_MAX_MOTORS])
{
    const reply_window_t window = listen_end();
    uint16_t words[AK_MAX_MOTORS];

    if (bidir_on != bidir_wanted) {
        motor_pads_pull(bidir_wanted ? GPIO_PUPD_PULLUP : GPIO_PUPD_NONE);
        if (bidir_wanted) {
            for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
                ak_dshot_telem_reset(&reply_telem[m]);
            }
            replies_cut = 0u;
        }
        bidir_on = bidir_wanted;
    }
    timer_drive(bidir_on ? AK_TIM_CCER_INVERTED : AK_TIM_CCER_NORMAL);

    for (unsigned m = 0u; m < AK_MAX_MOTORS; m++) {
        words[m] = bidir_on ? ak_dshot_bidir_frame(dshot[m]) : dshot[m];
    }
    send_frame(words);
    listen_report(&window);
}

void ak_output_write(const ak_output_frame_t *frame)
{
    /* Servos: the compare value is the pulse width in microseconds, because
     * the timer counts microseconds. Which compare register is the board's
     * channel, and a board with no servo outputs writes none of them. */
    for (unsigned i = 0; i < servo_count; i++) {
        *channel_ccr(servo_timers[i], servo_channel[i]) = frame->servo_us[i];
    }

    if (motor_pwm) {
        /* The age first, so the tick cannot stop half of what follows. The
         * widths are preloaded: a new one starts at the next period, never in
         * the middle of a pulse. */
        motor_pwm_age_ms = 0u;
        TIM_CCR1(TIM3_BASE) = motor_pwm_us(frame->dshot[0]);
        TIM_CCR2(TIM3_BASE) = motor_pwm_us(frame->dshot[1]);
        TIM_CCR3(TIM3_BASE) = motor_pwm_us(frame->dshot[2]);
        TIM_CCR4(TIM3_BASE) = motor_pwm_us(frame->dshot[3]);
        dshot_frames++;
        return;
    }

    if (dshot_busy) {
        dshot_skipped++;
        return;
    }

    if (bidir_on || bidir_wanted) {
        send_frame_turned_round(frame->dshot);
    } else {
        send_frame(frame->dshot);
    }
}

void DMA1_Stream4_IRQHandler(void)
{
    /* Stream 4 lives in the high half of the flag registers. */
    DMA_HIFCR(DMA1_BASE) = DMA_IFCR_CLEAR(4u);
    TIM_DIER(TIM3_BASE) &= ~TIM_DIER_CC1DE; /* no requests between frames */
    DMA_SxCR(DMA1_BASE, AK_DMA_TIM3_STREAM) &= ~DMA_SxCR_EN;

    /* The last groups written were the blank ones, so the compare values are
     * zero and every output is low until the next frame. */
    dshot_busy = 0;
    dshot_frames++;

    if (bidir_on) {
        listen_begin();
    }
}

uint32_t ak_output_dshot_hz(void)
{
    return motor_pwm ? 0u : dshot_hz;
}

uint16_t ak_output_dshot_period(void)
{
    return dshot_period;
}

uint16_t ak_output_ccr_zero(void)
{
    return dshot_ccr_zero;
}

uint16_t ak_output_ccr_one(void)
{
    return dshot_ccr_one;
}

const char *ak_output_servo_timer_name(void)
{
    /* Named from the base the board handed in, not from a literal in a board's
     * report: the two F405 boards put their servos on different timers, and a
     * line that says TIM2 while the pulses come out of TIM4 is the banner bug
     * this codebase has paid for twice (traps 203). */
    if (servo_count == 0u) {
        return "none";
    }
    if (servo_timers[0] == TIM8_BASE && servo_timer == TIM4_BASE) {
        return "TIM8+TIM4";
    }
    return servo_timer == TIM4_BASE ? "TIM4" : "TIM2";
}

uint32_t ak_output_frames_sent(void)
{
    return dshot_frames;
}

uint32_t ak_output_frames_skipped(void)
{
    return dshot_skipped;
}

int ak_output_busy(void)
{
    return dshot_busy;
}

void ak_output_set_bidirectional(int on)
{
    bidir_wanted = on ? 1u : 0u;
}

int ak_output_bidirectional(void)
{
    return bidir_wanted;
}

const ak_dshot_telem_t *ak_output_telemetry(unsigned motor)
{
    return motor < AK_MAX_MOTORS ? &reply_telem[motor] : 0;
}

uint32_t ak_output_replies_cut(void)
{
    return replies_cut;
}
