/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Closed-loop host register-mock integration test suite for STM32G431 and
 * STM32G071 AK ESC firmware.
 *
 * Drives ak_esc_stm32.c ISRs (TIM1 BRK/UP/COM, COMP, TIM2 CCR1/CCR2, ADC1+DMA1,
 * TIM3+DMA1 DShot600) against the 3-phase motor plant in rig.c through real
 * RM0440/RM0444 peripheral register pages:
 *   arm -> align -> open-loop ramp -> closed-loop BEMF commutation ->
 *   bidirectional DShot600 eRPM & EDT replies (decoded by flight controller
 *   GCR/EDT code) -> priority-split isolation -> BKIN/BKIN2, overcurrent, and
 *   locked-rotor stall fault latching with MOE=0 and AOE never set.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "ak_dshot_edt.h"
#include "ak_esc_stm32.h"
#include "ak_output.h"
#include "check.h"
#include "motors.h"
#include "rig.h"

#ifdef AK_ESC_PORT_TARGET_G431
#define TARGET_NAME "test_stm32_cl_g431"
#define TEST_REQ_RX AK_ESC_G431_DMAMUX_REQ_TIM3_CH1
#define TEST_REQ_TX AK_ESC_G431_DMAMUX_REQ_TIM3_UP
#define TEST_REQ_ADC AK_ESC_G431_DMAMUX_REQ_ADC1
#define EXPECTED_DTG 68u
#define EXPECTED_ARR 1770u
#define EXPECTED_EXTSEL 0x0Au
#define EXPECTED_COMP_COUNT 3u
#else
#define TARGET_NAME "test_stm32_cl_g071"
#define TEST_REQ_RX 32u
#define TEST_REQ_TX 36u
#define TEST_REQ_ADC 5u
#define EXPECTED_DTG 26u
#define EXPECTED_ARR 667u
#define EXPECTED_EXTSEL 0x00u
#define EXPECTED_COMP_COUNT 2u
#endif

#define RAW(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define TIM1_R(off) RAW(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, (off)))
#define TIM2_R(off) RAW(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, (off)))
#define TIM3_R(off) RAW(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, (off)))
#define ADC1_R(off) RAW(AK_ESC_ADC1_BASE + (off))
#define DMA1_R(off) RAW(AK_ESC_DMA1_BASE + (off))
#define DMA1_CH(ch, off) RAW(AK_ESC_DMA_CH_BASE(ch) + (off))
#define DMAMUX_CH(ch) RAW(AK_ESC_DMAMUX_CCR_ADDR(ch))
#define COMP_CSR(i) RAW(AK_ESC_COMP_CSR_ADDR(i))

typedef struct {
    uint32_t arr;
    uint32_t ccr[5];
    uint32_t ccer;
    uint32_t ccmr1;
    uint32_t ccmr2;
} tim_shadow_t;

typedef struct {
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_t esc;
    ak_esc_stm32_hw_cfg_t hw;
    rig_t rig;
    uint32_t now;
    uint16_t dshot_value;
    uint8_t dshot_tel;
    uint8_t link_on;
    uint8_t seen_align;
    uint8_t seen_start;
    uint8_t seen_run;
    int32_t inject_ma;
    uint8_t use_inject_ma;
    unsigned replies;
    unsigned reply_errors;
    unsigned edt_temp_hits;
    unsigned edt_volt_hits;
    unsigned edt_curr_hits;
    unsigned edt_status_hits;
    unsigned erpm_hits;
    uint32_t last_erpm;
    uint32_t last_temp_c;
    uint32_t last_mv;
    uint32_t last_ma;
} cl_env_t;

static tim_shadow_t tim1_sh, tim3_sh;
static uint32_t last_addr;
static uint32_t last_sr_prev;

static void map_region(uintptr_t addr, size_t len)
{
    if (mmap((void *)addr, len, PROT_READ | PROT_WRITE,
             MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1,
             0) != (void *)addr) {
        perror("mmap");
        exit(2);
    }
}

static void tim1_latch_ug(void)
{
    tim1_sh.arr = TIM1_R(AK_ESC_TIM_ARR_OFF);
    tim1_sh.ccr[0] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 0u));
    tim1_sh.ccr[1] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 1u));
    tim1_sh.ccr[2] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 2u));
    tim1_sh.ccr[3] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 3u));
    tim1_sh.ccr[4] = TIM1_R(AK_ESC_TIM_CCR5_OFF);
    TIM1_R(AK_ESC_TIM_CNT_OFF) = 0u;
    TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
}

static void tim1_latch_comg(void)
{
    tim1_sh.ccer = TIM1_R(AK_ESC_TIM_CCER_OFF);
    tim1_sh.ccmr1 = TIM1_R(AK_ESC_TIM_CCMR1_OFF);
    tim1_sh.ccmr2 = TIM1_R(AK_ESC_TIM_CCMR2_OFF);
    tim1_sh.ccr[0] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 0u));
    tim1_sh.ccr[1] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 1u));
    tim1_sh.ccr[2] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 2u));
    TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_COMIF;
}

static void tim3_latch_ug(void)
{
    tim3_sh.arr = TIM3_R(AK_ESC_TIM_ARR_OFF);
    tim3_sh.ccr[0] = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM3_BASE, 0u));
    TIM3_R(AK_ESC_TIM_CNT_OFF) = 0u;
    TIM3_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
}

static void settle(void)
{
    const uint32_t addr = last_addr;

    if (addr == 0u) {
        return;
    }
    last_addr = 0u;

    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) {
        const uint32_t egr = TIM1_R(AK_ESC_TIM_EGR_OFF);

        if ((egr & AK_ESC_TIM_EGR_UG) != 0u) {
            tim1_latch_ug();
        }
        if ((egr & AK_ESC_TIM_EGR_COMG) != 0u) {
            tim1_latch_comg();
        }
        TIM1_R(AK_ESC_TIM_EGR_OFF) = 0u;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_EGR_OFF) &&
               (TIM3_R(AK_ESC_TIM_EGR_OFF) & AK_ESC_TIM_EGR_UG) != 0u) {
        tim3_latch_ug();
        TIM3_R(AK_ESC_TIM_EGR_OFF) = 0u;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_EGR_OFF) &&
               (TIM2_R(AK_ESC_TIM_EGR_OFF) & AK_ESC_TIM_EGR_UG) != 0u) {
        TIM2_R(AK_ESC_TIM_CNT_OFF) = 0u;
        TIM2_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
        TIM2_R(AK_ESC_TIM_EGR_OFF) = 0u;
    }

    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM1_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM2_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM3_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    }

    if (addr == AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) {
        const uint32_t written = ADC1_R(AK_ESC_ADC_ISR_OFF);

        ADC1_R(AK_ESC_ADC_ISR_OFF) = last_sr_prev & ~written;
    }

    if (addr == AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) {
        DMA1_R(AK_ESC_DMA_ISR_OFF) &= ~DMA1_R(AK_ESC_DMA_IFCR_OFF);
        DMA1_R(AK_ESC_DMA_IFCR_OFF) = 0u;
    }
}

volatile uint32_t *ak_esc_sim_reg(uint32_t addr)
{
    settle();
    last_addr = addr;
    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF) ||
        addr == AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF) ||
        addr == AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF) ||
        addr == AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) {
        last_sr_prev = RAW(addr);
    }
    return (volatile uint32_t *)(uintptr_t)addr;
}

static void reset_hw_mem(void)
{
    memset((void *)(uintptr_t)AK_ESC_TIM2_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_COMP1_BASE, 0, 0x100u);
    memset((void *)(uintptr_t)AK_ESC_TIM1_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)AK_ESC_DMA1_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_ADC1_BASE, 0, 0x400u);
    memset(&tim1_sh, 0, sizeof(tim1_sh));
    memset(&tim3_sh, 0, sizeof(tim3_sh));
    last_addr = 0u;
    last_sr_prev = 0u;
}

static void make_hw_cfg(ak_esc_stm32_hw_cfg_t *hw)
{
    ak_esc_stm32_default_hw_cfg(hw);
    hw->dmamux_req_dshot_rx = TEST_REQ_RX;
    hw->dmamux_req_dshot_tx = TEST_REQ_TX;
    hw->dmamux_req_adc = TEST_REQ_ADC;
    hw->comp_inm_sel = 3u;
#ifdef AK_ESC_PORT_TARGET_G431
    hw->comp_idx[0] = 0u;
    hw->comp_idx[1] = 1u;
    hw->comp_idx[2] = 2u;
    hw->comp_inp_sel[0] = 0u;
    hw->comp_inp_sel[1] = 1u;
    hw->comp_inp_sel[2] = 0u;
#else
    hw->comp_idx[0] = 0u;
    hw->comp_idx[1] = 1u;
    hw->comp_idx[2] = 0u;
    hw->comp_inp_sel[0] = 0u;
    hw->comp_inp_sel[1] = 1u;
    hw->comp_inp_sel[2] = 2u;
#endif
}

static void env_init(cl_env_t *e, unsigned max_restarts)
{
    ak_esc_config_t cfg;

    memset(e, 0, sizeof(*e));
    reset_hw_mem();
    make_hw_cfg(&e->hw);
    rig_init_plant(&e->rig, &setups[0].motor);
    e->rig.temp_c = 35;
    e->now = 0xFFF00000u; /* wraps across 0xFFFFFFFF -> 0x00000000 */

    ak_esc_mailbox_init(&e->mbox, NULL);
    CHECK(ak_esc_stm32_init(&e->drv, &e->mbox, &e->hw, &e->hal) == 0,
          "stm32 init");
    settle();

    setup_config(&setups[0], &cfg);
    cfg.bidirectional = 1;
    cfg.max_restarts = (uint8_t)max_restarts;
    CHECK(ak_esc_init(&e->esc, &cfg, &e->hal) == 0, "esc init");
    ak_esc_mailbox_init(&e->mbox, &e->esc);
    CHECK(ak_esc_stm32_bind_esc(&e->drv, &e->esc) == 0, "bind esc");
    settle();

    TIM2_R(AK_ESC_TIM_CNT_OFF) = e->now;
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u,
          "boot state must have MOE=0 and AOE=0");
}

static void check_tim1_invariants(void)
{
    const uint32_t bdtr = TIM1_R(AK_ESC_TIM_BDTR_OFF);

    CHECK((bdtr & AK_ESC_TIM_BDTR_AOE) == 0u, "AOE must never be set");
    CHECK((bdtr & AK_ESC_TIM_BDTR_DTG_Msk) == EXPECTED_DTG, "DTG changed");
    CHECK((bdtr & AK_ESC_TIM_BDTR_OSSI) != 0u &&
              (bdtr & AK_ESC_TIM_BDTR_OSSR) != 0u,
          "OSSI/OSSR cleared");
    CHECK((bdtr & AK_ESC_TIM_BDTR_BKE) != 0u &&
              (bdtr & AK_ESC_TIM_BDTR_BK2E) != 0u,
          "BKE/BK2E cleared");
}

static void decode_bridge_from_tim1(ak_esc_bridge_t *out)
{
    const uint32_t bdtr = TIM1_R(AK_ESC_TIM_BDTR_OFF);
    const uint32_t moe = (bdtr & AK_ESC_TIM_BDTR_MOE) != 0u;
    uint32_t pwm_duty = 0u;

    memset(out, 0, sizeof(*out));
    if (!moe) {
        return;
    }
    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        const uint32_t ccer =
            (tim1_sh.ccer >> AK_ESC_TIM_CCER_CH_SHIFT(p)) & 0xFu;
        const uint32_t ccmr =
            (p < 2u ? tim1_sh.ccmr1 : tim1_sh.ccmr2) >> (8u * (p & 1u));
        const uint32_t ocm = (ccmr >> 4) & 7u;

        if ((ccer & (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE)) == 0u) {
            out->leg[p] = AK_ESC_LEG_FLOAT;
        } else if (ocm == 6u) {
            out->leg[p] = AK_ESC_LEG_PWM;
            pwm_duty = (tim1_sh.ccr[p] * AK_ESC_DUTY_ONE + tim1_sh.arr / 2u) /
                       tim1_sh.arr;
            if (pwm_duty > AK_ESC_DUTY_ONE) {
                pwm_duty = AK_ESC_DUTY_ONE;
            }
        } else if (ocm == 4u) {
            out->leg[p] = AK_ESC_LEG_LOW;
        } else {
            CHECK(0, "unexpected TIM1 OCM %u on phase %u", (unsigned)ocm, p);
        }
    }
    out->duty = (uint16_t)pwm_duty;
}

static unsigned decode_sense_phase_from_comp(const cl_env_t *e,
                                             unsigned *comp_out)
{
    for (unsigned c = 0u; c < EXPECTED_COMP_COUNT; c++) {
        const uint32_t csr = COMP_CSR(c);

        if ((csr & AK_ESC_COMP_CSR_EN) != 0u) {
            const uint32_t inp = (csr & AK_ESC_COMP_CSR_INPSEL_Msk) >>
                                 AK_ESC_COMP_CSR_INPSEL_Pos;

            *comp_out = c;
            for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
                if (e->hw.comp_idx[p] == c && e->hw.comp_inp_sel[p] == inp) {
                    return p;
                }
            }
        }
    }
    *comp_out = 0xFFu;
    return 0u;
}

static uint16_t encode_vbus_raw(const ak_esc_stm32_hw_cfg_t *hw,
                                uint32_t bus_mv)
{
    uint32_t raw = (bus_mv << 10) / hw->adc_vbus_mv_q10;

    return (uint16_t)(raw > 4095u ? 4095u : raw);
}

static uint16_t encode_curr_raw(const ak_esc_stm32_hw_cfg_t *hw,
                                int32_t phase_ma)
{
    int32_t raw =
        (int32_t)hw->adc_curr_zero_raw + (phase_ma * 256) / hw->adc_curr_ma_q8;

    if (raw < 0) {
        raw = 0;
    } else if (raw > 4095) {
        raw = 4095;
    }
    return (uint16_t)raw;
}

static uint16_t encode_temp_raw(const ak_esc_stm32_hw_cfg_t *hw, int16_t temp_c)
{
    int32_t raw = (int32_t)hw->adc_temp_zero_raw +
                  (((int32_t)temp_c - (int32_t)hw->adc_temp_offset_c) * 256) /
                      (int32_t)hw->adc_temp_c_q8;

    if (raw < 0) {
        raw = 0;
    } else if (raw > 4095) {
        raw = 4095;
    }
    return (uint16_t)raw;
}

static void fill_dshot600_cap16(ak_esc_stm32_t *drv, uint16_t start_tick,
                                uint16_t value, int tele)
{
    const uint32_t bit_ticks = drv->hw.dshot_timer_hz / 600000u;
    const uint32_t t0 = (bit_ticks * 3u + 4u) / 8u;
    const uint32_t t1 = (bit_ticks * 3u + 2u) / 4u;
    uint16_t word = (uint16_t)(ak_dshot_pack(value, tele) ^ 0x000Fu);
    uint16_t t = start_tick;

    for (unsigned i = 0u; i < 16u; i++) {
        const uint16_t high = (uint16_t)((word & (0x8000u >> i)) ? t1 : t0);

        drv->dshot_cap16[2u * i] = t;
        drv->dshot_cap16[2u * i + 1u] = (uint16_t)(t + high);
        t = (uint16_t)(t + bit_ticks);
    }
}

static void capture_and_decode_reply(cl_env_t *e)
{
    const uint32_t bit_ticks = e->drv.hw.dshot_timer_hz / 750000u;
    const uint16_t *tx_src = &e->drv.dshot_reply_arr[2];
    uint32_t tx_n = DMA1_CH(e->hw.dma_ch_dshot, AK_ESC_DMA_CH_CNDTR_OFF);
    uint32_t active_ccr = tim3_sh.ccr[0];
    uint32_t preload_ccr = TIM3_R(AK_ESC_TIM_CCR1_OFF);
    uint32_t levels = 0u;
    uint16_t raw_val = 0u;
    ak_dshot_edt_value_t out;

    for (unsigned bit = 0u; bit < AK_ESC_REPLY_BITS; bit++) {
        if (active_ccr == bit_ticks) {
            levels |= 1u << bit;
        }
        active_ccr = preload_ccr;
        if (tx_n > 0u) {
            preload_ccr = *tx_src++;
            tx_n--;
        }
    }
    e->replies++;
    if (!rig_decode_reply(levels, &raw_val)) {
        e->reply_errors++;
        return;
    }
    switch (ak_dshot_edt_decode(raw_val, e->esc.edt, &out)) {
    case AK_DSHOT_EDT_OK:
        if (out.type == AK_DSHOT_EDT_ERPM) {
            e->erpm_hits++;
            e->last_erpm = out.erpm;
        } else if (out.type == AK_DSHOT_EDT_TEMPERATURE) {
            e->edt_temp_hits++;
            e->last_temp_c = out.celsius;
        } else if (out.type == AK_DSHOT_EDT_VOLTAGE) {
            e->edt_volt_hits++;
            e->last_mv = out.millivolts;
        } else {
            e->edt_curr_hits++;
            e->last_ma = out.milliamps;
        }
        break;
    case AK_DSHOT_EDT_STOPPED:
        e->last_erpm = 0u;
        break;
    case AK_DSHOT_EDT_NO_UNIT:
        if (out.type == AK_DSHOT_EDT_STATE_EVENTS) {
            e->edt_status_hits++;
        }
        break;
    default:
        e->reply_errors++;
        break;
    }
}

static void send_dshot_frame(cl_env_t *e, uint16_t value, int tele,
                             int complete_tx)
{
    settle();
    fill_dshot600_cap16(&e->drv, (uint16_t)(0xFF00u + (e->now & 0xFFu)), value,
                        tele);
    DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(e->hw.dma_ch_dshot);
    CHECK(ak_esc_stm32_on_dshot_dma_isr(&e->drv, e->now) == 600u,
          "DShot600 RX decode failed");
    settle();
    if (complete_tx && e->drv.dshot_tx_active != 0u) {
        capture_and_decode_reply(e);
        DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(e->hw.dma_ch_dshot);
        CHECK(ak_esc_stm32_on_dshot_dma_isr(&e->drv, e->now + 60u) == 0u,
              "DShot TX done should return 0");
        settle();
    }
}

static void drive_adc_dma(cl_env_t *e, const ak_esc_bridge_t *bridge)
{
    const uint32_t cfgr = ADC1_R(AK_ESC_ADC_CFGR_OFF);
    double amps = 0.0;
    int32_t phase_ma;
    uint32_t bus_mv;

    if ((ADC1_R(AK_ESC_ADC_CR_OFF) & AK_ESC_ADC_CR_ADEN) == 0u ||
        (cfgr & AK_ESC_ADC_CFGR_EXTEN_Msk) != AK_ESC_ADC_CFGR_EXTEN_RISING ||
        ((cfgr & AK_ESC_ADC_CFGR_EXTSEL_Msk) >> AK_ESC_ADC_CFGR_EXTSEL_Pos) !=
            EXPECTED_EXTSEL) {
        CHECK(0, "ADC1 hardware trigger config lost");
        return;
    }

    for (unsigned k = 0u; k < 3u; k++) {
        const double a = bridge->leg[k] == AK_ESC_LEG_PWM   ? e->rig.i[k]
                         : bridge->leg[k] == AK_ESC_LEG_LOW ? -e->rig.i[k]
                                                            : 0.0;
        if (fabs(a) > fabs(amps)) {
            amps = a;
        }
    }
    bus_mv = (uint32_t)(e->rig.supply_v * 1000.0);
    phase_ma = e->use_inject_ma ? e->inject_ma : (int32_t)(amps * 1000.0);

    e->drv.adc_buf[0] = encode_vbus_raw(&e->hw, bus_mv);
    e->drv.adc_buf[1] = encode_curr_raw(&e->hw, phase_ma);
    e->drv.adc_buf[2] = encode_temp_raw(&e->hw, e->rig.temp_c);

    settle();
    DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(e->hw.dma_ch_adc);
    (void)ak_esc_stm32_on_adc_dma_isr(&e->drv);
    settle();
}

static void step_ms(cl_env_t *e, unsigned ms)
{
    for (unsigned long step = 0ul; step < 1000ul * ms; step++) {
        ak_esc_bridge_t hw_bridge;
        unsigned comp = 0xFFu;
        unsigned sense_phase;
        double diff;

        decode_bridge_from_tim1(&hw_bridge);
        sense_phase = decode_sense_phase_from_comp(e, &comp);
        diff = rig_step_plant(&e->rig, &hw_bridge, sense_phase);

        e->now++;
        TIM2_R(AK_ESC_TIM_CNT_OFF) = e->now;

        /* Hardware COM event raised by EGR.COMG. */
        if ((TIM1_R(AK_ESC_TIM_SR_OFF) & AK_ESC_TIM_SR_COMIF) != 0u &&
            (TIM1_R(AK_ESC_TIM_DIER_OFF) & AK_ESC_TIM_DIER_COMIE) != 0u) {
            ak_esc_stm32_on_tim1_com_isr(&e->drv);
            settle();
        }

        /* TIM2 CCR1 (commutation/timeout) and CCR2 (blanking expiry). */
        if ((TIM2_R(AK_ESC_TIM_DIER_OFF) & AK_ESC_TIM_DIER_CC1IE) != 0u &&
            e->now == RAW(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u))) {
            settle();
            TIM2_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_CC1IF;
            ak_esc_stm32_on_tim2_isr(&e->drv);
            settle();
        }
        if ((TIM2_R(AK_ESC_TIM_DIER_OFF) & AK_ESC_TIM_DIER_CC2IE) != 0u &&
            e->now == RAW(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 1u))) {
            settle();
            TIM2_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_CC2IF;
            ak_esc_stm32_on_tim2_isr(&e->drv);
            settle();
        }

        /* COMP BEMF sample every 2 us with POLARITY bit inversion modeled. */
        if (e->now % 2u == 0u && comp < EXPECTED_COMP_COUNT) {
            const int above = diff > 0.0;
            const int pol_inv =
                (COMP_CSR(comp) & AK_ESC_COMP_CSR_POLARITY) != 0u;
            const int raw_val = pol_inv ? !above : above;

            if (raw_val) {
                COMP_CSR(comp) |= AK_ESC_COMP_CSR_VALUE;
            } else {
                COMP_CSR(comp) &= ~AK_ESC_COMP_CSR_VALUE;
            }
            ak_esc_stm32_on_comp_isr(&e->drv);
            settle();
        }

        /* ADC1 + DMA1 circular sense transfer every 50 us. */
        if (e->now % 50u == 0u) {
            drive_adc_dma(e, &hw_bridge);
        }

        /* DShot600 low-priority capture & reply every 1 ms. */
        if (e->link_on && e->now % 1000u == 0u) {
            send_dshot_frame(e, e->dshot_value, e->dshot_tel, 1);
        }

        /* TIM1 update event (~47.6 kHz, 48 cycles per ~1 ms tick). */
        if (e->now % 21u == 0u) {
            settle();
            TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
            ak_esc_stm32_on_tim1_up_isr(&e->drv);
            settle();
        }

        /* Periodic invariant checks on TIM1 registers. */
        if (e->now % 250u == 0u) {
            check_tim1_invariants();
        }
        if (e->esc.state == AK_ESC_ALIGN) {
            e->seen_align = 1u;
        } else if (e->esc.state == AK_ESC_START) {
            e->seen_start = 1u;
        } else if (e->esc.state == AK_ESC_RUN) {
            e->seen_run = 1u;
        }
    }
}

static void arm_env(cl_env_t *e)
{
    e->link_on = 1u;
    e->dshot_value = 0u;
    e->dshot_tel = 0u;
    step_ms(e, e->esc.cfg.arm_ms + 40u);
    CHECK(e->esc.state == AK_ESC_IDLE, "expected IDLE after arm, got %d",
          e->esc.state);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u,
          "IDLE must keep MOE=0 and AOE=0");
}

static void spin_to_run(cl_env_t *e, unsigned percent)
{
    e->dshot_tel = 0u;
    e->dshot_value = (uint16_t)(48u + (2047u - 48u) * percent / 100u);
    step_ms(e, 1400u);
    CHECK(e->seen_align && e->seen_start && e->seen_run,
          "missing lifecycle states (align=%u start=%u run=%u state=%d fault=%d)",
          e->seen_align, e->seen_start, e->seen_run, e->esc.state,
          e->esc.fault);
    CHECK(e->esc.state == AK_ESC_RUN, "expected RUN, got state=%d fault=%d",
          e->esc.state, e->esc.fault);
}

static void simulate_silicon_break(int use_bk2)
{
    settle();
    TIM1_R(AK_ESC_TIM_BDTR_OFF) &= ~AK_ESC_TIM_BDTR_MOE;
    TIM1_R(AK_ESC_TIM_SR_OFF) |=
        use_bk2 ? AK_ESC_TIM_SR_B2IF : AK_ESC_TIM_SR_BIF;
}

static void test_full_closed_loop_and_bidir_telemetry(void)
{
    cl_env_t e;
    double true_erpm;
    double core_erpm;
    double reply_erpm;

    env_init(&e, 3u);
    arm_env(&e);
    CHECK(e.replies > 250u && e.reply_errors == 0u,
          "arming bidir replies bad: replies=%u errs=%u", e.replies,
          e.reply_errors);

    /* Enable EDT via 6 consecutive command-13 frames with telemetry bit set. */
    e.dshot_tel = 1u;
    e.dshot_value = 13u;
    step_ms(&e, 15u);
    CHECK(e.esc.edt == 1u, "EDT not enabled through TIM3+DMA1+mailbox");

    /* Spin to 50% throttle through TIM1/TIM2/COMP/ADC1/TIM3 register loops. */
    e.replies = 0u;
    e.reply_errors = 0u;
    e.edt_temp_hits = 0u;
    e.edt_volt_hits = 0u;
    e.edt_curr_hits = 0u;
    e.edt_status_hits = 0u;
    e.erpm_hits = 0u;
    spin_to_run(&e, 50u);

    /* Hold steady in RUN to collect eRPM + all 3 EDT telemetry slots. */
    step_ms(&e, 200u);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) != 0u,
          "MOE must be high during RUN");
    CHECK(e.drv.tim1_up_count > 50000u && e.drv.tim1_com_count > 20u &&
              e.drv.comp_isr_count > 200u && e.drv.tim2_comm_count > 20u &&
              e.drv.tim2_blank_count > 20u && e.drv.adc_isr_count > 25000u,
          "ISR counters unexpectedly low (up=%u com=%u comp=%u t2c=%u t2b=%u adc=%u)",
          e.drv.tim1_up_count, e.drv.tim1_com_count, e.drv.comp_isr_count,
          e.drv.tim2_comm_count, e.drv.tim2_blank_count, e.drv.adc_isr_count);

    true_erpm = rig_true_erpm(&e.rig);
    core_erpm = (double)ak_esc_erpm(&e.esc);
    reply_erpm = (double)e.last_erpm;
    CHECK(true_erpm > 40000.0, "motor too slow: %.1f eRPM", true_erpm);
    CHECK(fabs(core_erpm - true_erpm) < true_erpm * 0.08,
          "core eRPM %.1f vs true %.1f", core_erpm, true_erpm);
    CHECK(e.reply_errors == 0u && e.erpm_hits > 100u &&
              fabs(reply_erpm - true_erpm) < true_erpm * 0.08,
          "bidir eRPM reply %.1f vs true %.1f (hits=%u errs=%u)", reply_erpm,
          true_erpm, e.erpm_hits, e.reply_errors);
    CHECK(e.edt_temp_hits > 0u && e.edt_volt_hits > 0u &&
              e.edt_curr_hits > 0u && e.edt_status_hits > 0u,
          "missing EDT slots (T=%u V=%u I=%u S=%u)", e.edt_temp_hits,
          e.edt_volt_hits, e.edt_curr_hits, e.edt_status_hits);
    CHECK(e.last_temp_c == 35u, "EDT temp %u != 35 C", e.last_temp_c);
    CHECK(e.last_mv >= 14000u && e.last_mv <= 15500u, "EDT voltage %u mV",
          e.last_mv);

    /* Priority-split isolation: DShot frame alone does not touch ak_esc_t or
     * TIM1 until TIM1_UP (Fast domain) drains the mailbox. */
    {
        const uint16_t prev_throttle = e.esc.throttle;
        const uint32_t prev_ccer = tim1_sh.ccer;

        send_dshot_frame(&e, 0u, 0, 1);
        CHECK(e.esc.throttle == prev_throttle && tim1_sh.ccer == prev_ccer,
              "DShot ISR mutated ak_esc_t/TIM1 directly");
        settle();
        TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
        e.drv.tick_div = (uint16_t)(e.drv.ticks_per_ms - 1u);
        ak_esc_stm32_on_tim1_up_isr(&e.drv);
        settle();
        CHECK(e.esc.state == AK_ESC_IDLE &&
                  (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
              "TIM1_UP mailbox drain did not stop motor");
    }
    check_tim1_invariants();
}

static void test_bkin_fault_latch_and_preemption(void)
{
    cl_env_t e;

    for (int use_bk2 = 0; use_bk2 < 2; use_bk2++) {
        env_init(&e, 3u);
        arm_env(&e);
        spin_to_run(&e, 50u);

        /* Fire prio-0 TIM1_BRK while spinning in RUN: verify MOE/CCER shut
         * down immediately, set_bridge cannot override the latch, and a
         * subsequent DShot DMA ISR cannot touch TIM1 or re-enable MOE. */
        {
            const unsigned prev_replies = e.replies;

            settle();
            fill_dshot600_cap16(&e.drv, 0xFF10u, e.dshot_value, 0);
            simulate_silicon_break(use_bk2);
            ak_esc_stm32_on_tim1_brk_isr(&e.drv);
            settle();
            CHECK(e.drv.hw_fault_latched == 1u &&
                      (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                      (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
                      tim1_sh.ccer == 0u,
                  "BRK did not force outputs off (bk2=%d)", use_bk2);

            /* set_bridge cannot override latched break fault. */
            {
                const ak_esc_bridge_t drive = {
                    .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
                    .duty = 6000u,
                };
                e.hal.set_bridge(e.hal.ctx, &drive);
                settle();
                CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
                      "set_bridge bypassed hw_fault_latched (bk2=%d)", use_bk2);
            }
            /* Low-priority DShot DMA IRQ after BRK must not disturb TIM1. */
            DMA1_R(AK_ESC_DMA_ISR_OFF) |=
                AK_ESC_DMA_FLAG_TC(e.hw.dma_ch_dshot);
            (void)ak_esc_stm32_on_dshot_dma_isr(&e.drv, e.now);
            settle();
            if (e.drv.dshot_tx_active != 0u) {
                DMA1_R(AK_ESC_DMA_ISR_OFF) |=
                    AK_ESC_DMA_FLAG_TC(e.hw.dma_ch_dshot);
                (void)ak_esc_stm32_on_dshot_dma_isr(&e.drv, e.now + 60u);
                settle();
            }
            CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                      (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
                      tim1_sh.ccer == 0u && e.replies == prev_replies,
                  "post-BRK DShot ISR disturbed TIM1 (bk2=%d)", use_bk2);
        }

        /* Advance so TIM1_UP drains hw_fault_seq and latches CORE fault. */
        step_ms(&e, 20u);
        CHECK(e.esc.state == AK_ESC_FAULT &&
                  e.esc.fault == AK_ESC_FAULT_HARDWARE,
              "expected HARDWARE fault, got state=%d fault=%d (bk2=%d)",
              e.esc.state, e.esc.fault, use_bk2);
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                  (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
                  tim1_sh.ccer == 0u,
              "MOE/CCER active after fault drain (bk2=%d)", use_bk2);
        CHECK(ak_esc_stm32_clear_hw_fault(&e.drv, &e.esc) == -1,
              "cleared hw latch before core re-arm");

        /* Zero throttle re-arms core, then driver latch can be cleared. */
        arm_env(&e);
        CHECK(ak_esc_stm32_clear_hw_fault(&e.drv, &e.esc) == 0 &&
                  e.drv.hw_fault_latched == 0u,
              "failed to clear hw latch after re-arm (bk2=%d)", use_bk2);
    }
}

static void test_overcurrent_fault_via_adc_dma(void)
{
    cl_env_t e;

    env_init(&e, 3u);
    arm_env(&e);
    spin_to_run(&e, 50u);

    /* Inject >= overcurrent_ma through real ADC1 DMA scaling path. */
    e.use_inject_ma = 1u;
    e.inject_ma = e.esc.cfg.overcurrent_ma + 5000;
    step_ms(&e, 5u);
    CHECK(e.esc.state == AK_ESC_FAULT &&
              e.esc.fault == AK_ESC_FAULT_OVERCURRENT,
          "expected OVERCURRENT, got state=%d fault=%d", e.esc.state,
          e.esc.fault);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
              tim1_sh.ccer == 0u,
          "overcurrent left TIM1 outputs active");

    /* Removing overcurrent while throttle stays high must stay latched. */
    e.use_inject_ma = 0u;
    step_ms(&e, 50u);
    CHECK(e.esc.state == AK_ESC_FAULT &&
              e.esc.fault == AK_ESC_FAULT_OVERCURRENT &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
          "overcurrent fault did not remain latched");
    check_tim1_invariants();
}

static void test_stall_and_locked_rotor_faults(void)
{
    cl_env_t e;

    /* 1. Start stall with rotor locked from IDLE. */
    env_init(&e, 1u);
    arm_env(&e);
    e.rig.locked = 1;
    e.dshot_value = (uint16_t)(48u + (2047u - 48u) * 40u / 100u);
    step_ms(&e, 3400u);
    CHECK(e.esc.state == AK_ESC_FAULT &&
              (e.esc.fault == AK_ESC_FAULT_START ||
               e.esc.fault == AK_ESC_FAULT_OVERCURRENT),
          "start stall did not fault: state=%d fault=%d", e.esc.state,
          e.esc.fault);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
              tim1_sh.ccer == 0u,
          "start stall left TIM1 active");
    e.rig.locked = 0;
    step_ms(&e, 50u);
    CHECK(e.esc.state == AK_ESC_FAULT &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
          "start stall unlatched without re-arm");

    /* 2. Mid-RUN locked rotor. */
    env_init(&e, 1u);
    arm_env(&e);
    spin_to_run(&e, 50u);
    e.rig.locked = 1;
    step_ms(&e, 2200u);
    CHECK(e.esc.state == AK_ESC_FAULT &&
              (e.esc.fault == AK_ESC_FAULT_DESYNC ||
               e.esc.fault == AK_ESC_FAULT_START ||
               e.esc.fault == AK_ESC_FAULT_OVERCURRENT),
          "mid-RUN lock did not fault: state=%d fault=%d", e.esc.state,
          e.esc.fault);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_AOE) == 0u &&
              tim1_sh.ccer == 0u,
          "mid-RUN lock left TIM1 active");
    check_tim1_invariants();
}

int main(void)
{
    map_region(0x40000000u, 0x30000u); /* TIM1/2/3, COMP, ADC1(G0), DMA1/MUX */
#ifdef AK_ESC_PORT_TARGET_G431
    map_region(0x50000000u, 0x1000u);  /* ADC1 (G431 AHB2) */
#endif

    test_full_closed_loop_and_bidir_telemetry();
    test_bkin_fault_latch_and_preemption();
    test_overcurrent_fault_via_adc_dma();
    test_stall_and_locked_rotor_faults();

    return check_result(TARGET_NAME);
}
