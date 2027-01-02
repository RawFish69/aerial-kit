/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Host memory-mapped register mock test suite for the freestanding STM32G431
 * and STM32G071 AK ESC HAL scaffolding (ak_esc_stm32.c).
 *
 * Maps peripheral register pages at their real RM0440/RM0444 addresses, just
 * like firmware/tools/host/test_pwm_output.c, and models timer shadow/EGR
 * updates, TIM_SR rc_w0 clears, ADC_ISR rc_w1 clears, DMA1_IFCR clears, and
 * silicon BKIN/BKIN2 MOE shutdown. Passing tests verify register sequencing
 * and contract invariants in memory, not electrical behaviour on silicon.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "ak_esc_stm32.h"
#include "ak_output.h"
#include "check.h"

#ifdef AK_ESC_PORT_TARGET_G431
#define TARGET_NAME "test_stm32_g431"
#define TEST_REQ_RX AK_ESC_G431_DMAMUX_REQ_TIM3_CH1
#define TEST_REQ_TX AK_ESC_G431_DMAMUX_REQ_TIM3_UP
#define TEST_REQ_ADC AK_ESC_G431_DMAMUX_REQ_ADC1
#define EXPECTED_DTG 68u
#define EXPECTED_DT_NS 400u
#define EXPECTED_ARR 1770u
#define EXPECTED_SYSCLK 170000000u
#define EXPECTED_EXTSEL 0x0Au
#define EXPECTED_COMP_COUNT 3u
#else
#define TARGET_NAME "test_stm32_g071"
/* Synthetic non-zero board-supplied DMAMUX request IDs for mock testing. */
#define TEST_REQ_RX 32u
#define TEST_REQ_TX 36u
#define TEST_REQ_ADC 5u
#define EXPECTED_DTG 26u
#define EXPECTED_DT_NS 406u
#define EXPECTED_ARR 667u
#define EXPECTED_SYSCLK 64000000u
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
    uint32_t egr_ug_count;
} tim_shadow_t;

static tim_shadow_t tim1_shadow, tim3_shadow;
static uint32_t last_addr;
static uint32_t last_sr_prev;
static unsigned brk_events;

static void map_region(uintptr_t addr, size_t len)
{
    if (mmap((void *)addr, len, PROT_READ | PROT_WRITE,
             MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1,
             0) != (void *)addr) {
        perror("mmap");
        exit(2);
    }
}

static void tim_latch_shadow(uint32_t base, tim_shadow_t *sh)
{
    sh->arr = RAW(AK_ESC_TIM_REG(base, AK_ESC_TIM_ARR_OFF));
    sh->ccr[0] = RAW(AK_ESC_TIM_CCR(base, 0u));
    sh->ccr[1] = RAW(AK_ESC_TIM_CCR(base, 1u));
    sh->ccr[2] = RAW(AK_ESC_TIM_CCR(base, 2u));
    sh->ccr[3] = RAW(AK_ESC_TIM_CCR(base, 3u));
    sh->ccr[4] = RAW(AK_ESC_TIM_REG(base, AK_ESC_TIM_CCR5_OFF));
    RAW(AK_ESC_TIM_REG(base, AK_ESC_TIM_CNT_OFF)) = 0u;
    RAW(AK_ESC_TIM_REG(base, AK_ESC_TIM_SR_OFF)) |= AK_ESC_TIM_SR_UIF;
    sh->egr_ug_count++;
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
            tim_latch_shadow(AK_ESC_TIM1_BASE, &tim1_shadow);
        }
        if ((egr & AK_ESC_TIM_EGR_COMG) != 0u) {
            TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_COMIF;
        }
        TIM1_R(AK_ESC_TIM_EGR_OFF) = 0u;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_EGR_OFF) &&
               (TIM3_R(AK_ESC_TIM_EGR_OFF) & AK_ESC_TIM_EGR_UG) != 0u) {
        tim_latch_shadow(AK_ESC_TIM3_BASE, &tim3_shadow);
        TIM3_R(AK_ESC_TIM_EGR_OFF) = 0u;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_EGR_OFF) &&
               (TIM2_R(AK_ESC_TIM_EGR_OFF) & AK_ESC_TIM_EGR_UG) != 0u) {
        TIM2_R(AK_ESC_TIM_CNT_OFF) = 0u;
        TIM2_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_UIF;
        TIM2_R(AK_ESC_TIM_EGR_OFF) = 0u;
    }

    /* Model TIMx_SR rc_w0 (software can clear 1->0, never write 0->1). */
    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM1_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM2_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    } else if (addr == AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF)) {
        TIM3_R(AK_ESC_TIM_SR_OFF) &= last_sr_prev;
    }

    /* Model ADC_ISR rc_w1 (writing 1 clears matching flag). */
    if (addr == AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) {
        const uint32_t written = ADC1_R(AK_ESC_ADC_ISR_OFF);

        ADC1_R(AK_ESC_ADC_ISR_OFF) = last_sr_prev & ~written;
    }

    /* Model DMA1_IFCR write-1-to-clear against DMA1_ISR. */
    if (addr == AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) {
        const uint32_t clear_mask = DMA1_R(AK_ESC_DMA_IFCR_OFF);

        DMA1_R(AK_ESC_DMA_ISR_OFF) &= ~clear_mask;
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

static void assert_tim1_safety(void)
{
    const uint32_t bdtr = TIM1_R(AK_ESC_TIM_BDTR_OFF);

    CHECK((bdtr & AK_ESC_TIM_BDTR_DTG_Msk) == EXPECTED_DTG,
          "DTG mismatch: 0x%x", (unsigned)(bdtr & AK_ESC_TIM_BDTR_DTG_Msk));
    CHECK(ak_esc_port_deadtime_ns(EXPECTED_SYSCLK,
                                  (uint8_t)(bdtr & 0xFFu)) == EXPECTED_DT_NS,
          "deadtime ns mismatch");
    CHECK((bdtr & AK_ESC_TIM_BDTR_AOE) == 0u, "AOE must remain 0");
    CHECK((bdtr & AK_ESC_TIM_BDTR_OSSI) != 0u &&
              (bdtr & AK_ESC_TIM_BDTR_OSSR) != 0u,
          "OSSI/OSSR must be set");
    CHECK((bdtr & AK_ESC_TIM_BDTR_BKE) != 0u &&
              (bdtr & AK_ESC_TIM_BDTR_BK2E) != 0u,
          "BKE/BK2E must be set");
}

static void assert_leg_state(unsigned p, uint8_t leg, uint32_t expect_ccr)
{
    const uint32_t ccer =
        (TIM1_R(AK_ESC_TIM_CCER_OFF) >> AK_ESC_TIM_CCER_CH_SHIFT(p)) & 0xFu;
    const uint32_t ccmr =
        (p < 2u ? TIM1_R(AK_ESC_TIM_CCMR1_OFF) : TIM1_R(AK_ESC_TIM_CCMR2_OFF)) >>
        (8u * (p & 1u));
    const uint32_t ocm = (ccmr >> 4) & 7u;
    const uint32_t ccr = RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, p));

    if (leg == AK_ESC_LEG_FLOAT) {
        CHECK((ccer & (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE)) == 0u,
              "phase %u FLOAT still driven: ccer=0x%x", p, (unsigned)ccer);
        CHECK(ccr == 0u, "phase %u FLOAT CCR=%u", p, (unsigned)ccr);
    } else if (leg == AK_ESC_LEG_LOW) {
        CHECK(ccer == (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE),
              "phase %u LOW bad ccer=0x%x", p, (unsigned)ccer);
        CHECK(ocm == 4u && ccr == 0u,
              "phase %u LOW must force inactive (ocm=%u ccr=%u)", p,
              (unsigned)ocm, (unsigned)ccr);
    } else {
        CHECK(ccer == (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE),
              "phase %u PWM bad ccer=0x%x", p, (unsigned)ccer);
        CHECK(ocm == 6u && (ccmr & AK_ESC_TIM_CCMR_OCPE) != 0u,
              "phase %u PWM mode/preload bad: ccmr=0x%x", p, (unsigned)ccmr);
        CHECK(ccr == expect_ccr, "phase %u PWM ccr=%u expected %u", p,
              (unsigned)ccr, (unsigned)expect_ccr);
    }
}

static void reset_hw_mem(void)
{
    memset((void *)(uintptr_t)AK_ESC_TIM2_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_COMP1_BASE, 0, 0x100u);
    memset((void *)(uintptr_t)AK_ESC_TIM1_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)AK_ESC_DMA1_BASE, 0, 0x1000u);
    memset((void *)(uintptr_t)AK_ESC_ADC1_BASE, 0, 0x400u);
    memset(&tim1_shadow, 0, sizeof(tim1_shadow));
    memset(&tim3_shadow, 0, sizeof(tim3_shadow));
    last_addr = 0u;
    last_sr_prev = 0u;
    brk_events = 0u;
}

static void make_test_hw_cfg(ak_esc_stm32_hw_cfg_t *hw)
{
    ak_esc_stm32_default_hw_cfg(hw);
    hw->dmamux_req_dshot_rx = TEST_REQ_RX;
    hw->dmamux_req_dshot_tx = TEST_REQ_TX;
    hw->dmamux_req_adc = TEST_REQ_ADC;
    hw->comp_inm_sel = 3u;
    hw->comp_inp_sel[0] = 0u;
    hw->comp_inp_sel[1] = 1u;
    hw->comp_inp_sel[2] = 0u;
#ifdef AK_ESC_PORT_TARGET_G431
    hw->comp_idx[0] = 0u;
    hw->comp_idx[1] = 1u;
    hw->comp_idx[2] = 2u;
#else
    /* Multiplex phases A and C across COMP1, phase B on COMP2. */
    hw->comp_idx[0] = 0u;
    hw->comp_idx[1] = 1u;
    hw->comp_idx[2] = 0u;
    hw->comp_inp_sel[2] = 2u;
#endif
}

static void fill_dshot_cap16(ak_esc_stm32_t *drv, uint16_t start_tick,
                             uint16_t value, int tele, int bidir, int good,
                             unsigned khz)
{
    const uint32_t bit_ticks = drv->hw.dshot_timer_hz / (khz * 1000u);
    const uint32_t t0 = (bit_ticks * 3u + 4u) / 8u;
    const uint32_t t1 = (bit_ticks * 3u + 2u) / 4u;
    uint16_t word = ak_dshot_pack(value, tele);
    uint16_t t = start_tick;

    if (bidir) {
        word ^= 0x000Fu;
    }
    if (!good) {
        word ^= 0x0001u;
    }
    for (unsigned i = 0u; i < 16u; i++) {
        const uint16_t high = (uint16_t)((word & (0x8000u >> i)) ? t1 : t0);

        drv->dshot_cap16[2u * i] = t;
        drv->dshot_cap16[2u * i + 1u] = (uint16_t)(t + high);
        t = (uint16_t)(t + bit_ticks);
    }
}

static void simulate_silicon_break(int use_bk2)
{
    TIM1_R(AK_ESC_TIM_BDTR_OFF) &= ~AK_ESC_TIM_BDTR_MOE;
    TIM1_R(AK_ESC_TIM_SR_OFF) |=
        use_bk2 ? AK_ESC_TIM_SR_B2IF : AK_ESC_TIM_SR_BIF;
    brk_events++;
}

static void test_init_and_validation(void)
{
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_stm32_hw_cfg_t hw;

    reset_hw_mem();
    ak_esc_mailbox_init(&mbox, NULL);
    make_test_hw_cfg(&hw);

    CHECK(ak_esc_stm32_init(NULL, &mbox, &hw, &hal) == -1, "null drv");
    CHECK(ak_esc_stm32_init(&drv, NULL, &hw, &hal) == -1, "null mbox");
    CHECK(ak_esc_stm32_init(&drv, &mbox, NULL, &hal) == -1, "null hw");
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, NULL) == -1, "null hal");

#ifdef AK_ESC_PORT_TARGET_G071
    {
        ak_esc_stm32_hw_cfg_t def_hw;

        ak_esc_stm32_default_hw_cfg(&def_hw);
        CHECK(ak_esc_stm32_init(&drv, &mbox, &def_hw, &hal) == -1,
              "G071 default with zero DMAMUX IDs must fail");
    }
#endif

    {
        ak_esc_stm32_hw_cfg_t bad = hw;
        bad.dma_ch_adc = bad.dma_ch_dshot;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "DMA clash");

        bad = hw;
        bad.dshot_timer_hz = 4000000u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "slow dshot");

        bad = hw;
        bad.pwm_blank_ticks = EXPECTED_ARR;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "blank >= arr");

        bad = hw;
        bad.adc_trigger_ticks = 0u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "adc trig 0");

        bad = hw;
        bad.adc_trigger_ticks = EXPECTED_ARR;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1,
              "adc trig >= arr");

        bad = hw;
        bad.comp_idx[0] = EXPECTED_COMP_COUNT;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "bad comp idx");

        bad = hw;
        bad.comp_blank_sel = 0u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "no blanking");

        bad = hw;
        bad.dmamux_req_adc = 0u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "zero adc req");

        bad = hw;
        bad.adc_vbus_mv_q10 = 0u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "zero vbus q10");

        bad = hw;
        bad.adc_curr_ma_q8 = 0;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "zero curr q8");

        bad = hw;
        bad.adc_curr_zero_raw = 4096u;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "bad curr zero");

        bad = hw;
        bad.adc_temp_c_q8 = 5000;
        CHECK(ak_esc_stm32_init(&drv, &mbox, &bad, &hal) == -1, "bad temp q8");
    }

    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "valid init");
    settle();

    assert_tim1_safety();
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
          "MOE must boot cleared");
    CHECK(TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u, "CCER must boot 0");
    CHECK(TIM1_R(AK_ESC_TIM_RCR_OFF) == 1u, "TIM1 RCR should be 1");
    CHECK(TIM1_R(AK_ESC_TIM_DIER_OFF) ==
              (AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE |
               AK_ESC_TIM_DIER_BIE),
          "TIM1 DIER mismatch");
    CHECK(tim1_shadow.arr == EXPECTED_ARR, "TIM1 ARR mismatch: %u",
          (unsigned)tim1_shadow.arr);
    CHECK(tim1_shadow.ccr[3] == hw.adc_trigger_ticks, "CCR4 shadow mismatch");
    CHECK(tim1_shadow.ccr[4] == hw.pwm_blank_ticks, "CCR5 shadow mismatch");
    CHECK((TIM1_R(AK_ESC_TIM_CR1_OFF) &
           (AK_ESC_TIM_CR1_CMS_Msk | AK_ESC_TIM_CR1_ARPE |
            AK_ESC_TIM_CR1_CEN)) ==
              (AK_ESC_TIM_CR1_CMS_CENTER1 | AK_ESC_TIM_CR1_ARPE |
               AK_ESC_TIM_CR1_CEN),
          "TIM1 CR1 mismatch");
    CHECK((TIM1_R(AK_ESC_TIM_CR2_OFF) &
           (AK_ESC_TIM_CR2_CCPC | AK_ESC_TIM_CR2_MMS2_Msk)) ==
              (AK_ESC_TIM_CR2_CCPC | AK_ESC_TIM_CR2_MMS2_OC4REF),
          "TIM1 CR2 CCPC/TRGO2 mismatch");
    CHECK((TIM1_R(AK_ESC_TIM_CCMR3_OFF) & 0xFFu) ==
              (AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE),
          "TIM1 OC5 blanking mode mismatch");

    CHECK(TIM2_R(AK_ESC_TIM_PSC_OFF) == EXPECTED_SYSCLK / 1000000u - 1u &&
              TIM2_R(AK_ESC_TIM_ARR_OFF) == 0xFFFFFFFFu &&
              (TIM2_R(AK_ESC_TIM_CR1_OFF) & AK_ESC_TIM_CR1_CEN) != 0u,
          "TIM2 1 MHz timebase mismatch");

    for (unsigned i = 0u; i < EXPECTED_COMP_COUNT; i++) {
        const uint32_t csr = COMP_CSR(i);

        CHECK((csr & AK_ESC_COMP_CSR_EN) == 0u, "COMP%u booted enabled", i + 1u);
        CHECK(((csr & AK_ESC_COMP_CSR_BLANKSEL_Msk) >>
               AK_ESC_COMP_CSR_BLANKSEL_Pos) == hw.comp_blank_sel,
              "COMP%u blanking not wired", i + 1u);
    }

    const uint32_t cfgr = ADC1_R(AK_ESC_ADC_CFGR_OFF);
    CHECK((cfgr & (AK_ESC_ADC_CFGR_DMAEN | AK_ESC_ADC_CFGR_DMACFG)) ==
              (AK_ESC_ADC_CFGR_DMAEN | AK_ESC_ADC_CFGR_DMACFG),
          "ADC circular DMA missing");
    CHECK(((cfgr & AK_ESC_ADC_CFGR_EXTSEL_Msk) >>
           AK_ESC_ADC_CFGR_EXTSEL_Pos) == EXPECTED_EXTSEL,
          "ADC EXTSEL != TIM1_TRGO2");
    CHECK((cfgr & AK_ESC_ADC_CFGR_EXTEN_Msk) == AK_ESC_ADC_CFGR_EXTEN_RISING,
          "ADC EXTEN != rising");
    CHECK((ADC1_R(AK_ESC_ADC_CR_OFF) & AK_ESC_ADC_CR_ADEN) != 0u &&
              (ADC1_R(AK_ESC_ADC_CR_OFF) & AK_ESC_ADC_CR_ADSTART) == 0u,
          "ADC should be enabled without software ADSTART");
    CHECK(DMAMUX_CH(hw.dma_ch_adc) == TEST_REQ_ADC, "ADC DMAMUX mismatch");
    CHECK(DMA1_CH(hw.dma_ch_adc, AK_ESC_DMA_CH_CPAR_OFF) ==
              AK_ESC_ADC1_BASE + AK_ESC_ADC_DR_OFF,
          "ADC DMA CPAR mismatch");
    CHECK(DMA1_CH(hw.dma_ch_adc, AK_ESC_DMA_CH_CMAR_OFF) ==
              (uint32_t)(uintptr_t)drv.adc_buf &&
              DMA1_CH(hw.dma_ch_adc, AK_ESC_DMA_CH_CNDTR_OFF) ==
                  AK_ESC_ADC_CHANNELS,
          "ADC DMA CMAR/CNDTR mismatch");

    CHECK(DMAMUX_CH(hw.dma_ch_dshot) == TEST_REQ_RX, "DShot DMAMUX mismatch");
    CHECK(DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CNDTR_OFF) ==
              AK_ESC_DSHOT_EDGES,
          "DShot DMA CNDTR mismatch");
    CHECK(TIM3_R(AK_ESC_TIM_DIER_OFF) == AK_ESC_TIM_DIER_CC1DE,
          "TIM3 CC1DE not set");
}

static void test_bridge_sectors_and_safety(void)
{
    static const uint8_t sectors[6][3] = {
        {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
        {AK_ESC_LEG_PWM, AK_ESC_LEG_FLOAT, AK_ESC_LEG_LOW},
        {AK_ESC_LEG_FLOAT, AK_ESC_LEG_PWM, AK_ESC_LEG_LOW},
        {AK_ESC_LEG_LOW, AK_ESC_LEG_PWM, AK_ESC_LEG_FLOAT},
        {AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT, AK_ESC_LEG_PWM},
        {AK_ESC_LEG_FLOAT, AK_ESC_LEG_LOW, AK_ESC_LEG_PWM},
    };
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_stm32_hw_cfg_t hw;

    reset_hw_mem();
    ak_esc_mailbox_init(&mbox, NULL);
    make_test_hw_cfg(&hw);
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "init");

    for (unsigned s = 0u; s < 6u; s++) {
        const ak_esc_bridge_t b = {
            .leg = {sectors[s][0], sectors[s][1], sectors[s][2]},
            .duty = 5000u,
        };
        const uint32_t expect_ccr = (5000u * (uint32_t)EXPECTED_ARR) / 10000u;

        hal.set_bridge(hal.ctx, &b);
        settle();
        assert_tim1_safety();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) != 0u,
              "sector %u MOE off", s);
        /* CH4 OC4 mode in CCMR2 must stay untouched across CH3 updates. */
        CHECK(((TIM1_R(AK_ESC_TIM_CCMR2_OFF) >> 8) & 0xFFu) ==
                  (AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE),
              "TIM1 CH4 ADC trigger mode clobbered in sector %u", s);
        for (unsigned p = 0u; p < 3u; p++) {
            assert_leg_state(p, sectors[s][p], expect_ccr);
        }
    }

    /* Duty > AK_ESC_DUTY_ONE clamps to ARR. */
    {
        const ak_esc_bridge_t over = {
            .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
            .duty = 15000u,
        };
        hal.set_bridge(hal.ctx, &over);
        settle();
        assert_leg_state(0u, AK_ESC_LEG_PWM, EXPECTED_ARR);
    }

    /* Unknown leg encodings are treated strictly as AK_ESC_LEG_FLOAT. */
    {
        const ak_esc_bridge_t bogus = {
            .leg = {3u, 99u, 255u},
            .duty = 8000u,
        };
        hal.set_bridge(hal.ctx, &bogus);
        settle();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
              "bogus legs enabled MOE");
        CHECK(TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u, "bogus legs drove CCER");
    }

    /* All-FLOAT disables MOE while keeping safety bits intact. */
    {
        const ak_esc_bridge_t off = {{0u, 0u, 0u}, 0u, 0u};
        hal.set_bridge(hal.ctx, &off);
        settle();
        assert_tim1_safety();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u,
              "all FLOAT kept MOE set");
    }

    /* Non-synchronous diode freewheeling drives CC1E only (CC1NE=0), while
     * complementary active freewheeling enables CC1E|CC1NE with DTG set. */
    {
        const ak_esc_bridge_t diode = {
            .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
            .pwm_mode = AK_ESC_PWM_DIODE_FREEWHEEL,
            .duty = 6000u,
        };
        const ak_esc_bridge_t comp = {
            .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
            .pwm_mode = AK_ESC_PWM_COMPLEMENTARY,
            .duty = 6000u,
        };
        const ak_esc_bridge_t bad_mode = {
            .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
            .pwm_mode = 2u,
            .duty = 6000u,
        };
        const uint32_t expect_ccr = (6000u * (uint32_t)EXPECTED_ARR) / 10000u;

        hal.set_bridge(hal.ctx, &comp);
        settle();
        assert_tim1_safety();
        assert_leg_state(0u, AK_ESC_LEG_PWM, expect_ccr);
        assert_leg_state(1u, AK_ESC_LEG_LOW, 0u);
        assert_leg_state(2u, AK_ESC_LEG_FLOAT, 0u);

        hal.set_bridge(hal.ctx, &diode);
        settle();
        assert_tim1_safety();
        CHECK((TIM1_R(AK_ESC_TIM_CCER_OFF) & 0xFu) == AK_ESC_TIM_CCER_CC1E,
              "diode freewheel ccer=%x",
              (unsigned)(TIM1_R(AK_ESC_TIM_CCER_OFF) & 0xFu));
        CHECK(RAW(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 0u)) == expect_ccr,
              "diode freewheel ccr mismatch");
        assert_leg_state(1u, AK_ESC_LEG_LOW, 0u);
        assert_leg_state(2u, AK_ESC_LEG_FLOAT, 0u);

        /* Switch back to complementary and swap PWM/LOW roles cleanly. */
        {
            const ak_esc_bridge_t swap = {
                .leg = {AK_ESC_LEG_LOW, AK_ESC_LEG_PWM, AK_ESC_LEG_FLOAT},
                .pwm_mode = AK_ESC_PWM_COMPLEMENTARY,
                .duty = 4000u,
            };
            const uint32_t swap_ccr = (4000u * (uint32_t)EXPECTED_ARR) / 10000u;

            hal.set_bridge(hal.ctx, &swap);
            settle();
            assert_tim1_safety();
            assert_leg_state(0u, AK_ESC_LEG_LOW, 0u);
            assert_leg_state(1u, AK_ESC_LEG_PWM, swap_ccr);
            assert_leg_state(2u, AK_ESC_LEG_FLOAT, 0u);
        }

        /* Unknown pwm_mode forces safe-off. */
        hal.set_bridge(hal.ctx, &bad_mode);
        settle();
        assert_tim1_safety();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                  TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u,
              "invalid pwm_mode kept bridge active");

        /* Complementary active freewheeling is refused when deadtime DTG=0. */
        {
            ak_esc_port_profile_t zero_dt = *drv.profile;
            const ak_esc_port_profile_t *saved = drv.profile;

            zero_dt.pwm.dtg_reg = 0u;
            drv.profile = &zero_dt;
            hal.set_bridge(hal.ctx, &comp);
            settle();
            CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                      TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u,
                  "zero DTG allowed complementary active freewheeling");
            drv.profile = saved;
        }
    }
}

static void test_break_shutdown_and_rearm_guard(void)
{
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_stm32_hw_cfg_t hw;
    ak_esc_config_t cfg;
    ak_esc_t esc;
    const ak_esc_bridge_t drive = {
        .leg = {AK_ESC_LEG_PWM, AK_ESC_LEG_LOW, AK_ESC_LEG_FLOAT},
        .duty = 7500u,
    };

    reset_hw_mem();
    ak_esc_mailbox_init(&mbox, NULL);
    make_test_hw_cfg(&hw);
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "init");
    ak_esc_default_config(&cfg);
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");

    for (int use_bk2 = 0; use_bk2 < 2; use_bk2++) {
        hal.set_bridge(hal.ctx, &drive);
        settle();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) != 0u,
              "failed to enable bridge");

        simulate_silicon_break(use_bk2);
        /* Even before the break ISR fires, set_bridge refuses to re-enable. */
        hal.set_bridge(hal.ctx, &drive);
        settle();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                  TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u &&
                  drv.hw_fault_latched == 1u,
              "set_bridge bypassed active break flag (bk2=%d)", use_bk2);

        ak_esc_stm32_on_tim1_brk_isr(&drv);
        settle();
        assert_tim1_safety();
        CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                  TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u,
              "break ISR left outputs active");
        CHECK((TIM1_R(AK_ESC_TIM_SR_OFF) &
               (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) == 0u,
              "break ISR did not clear BIF/B2IF");

        /* Fast domain polls mailbox and latches AK_ESC_FAULT_HARDWARE. */
        (void)ak_esc_poll_mailbox(&esc, &mbox, 10000u);
        CHECK(esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE,
              "mailbox did not latch hw fault");

        /* Re-arm guard refuses release while core is still faulted. */
        CHECK(ak_esc_stm32_clear_hw_fault(&drv, &esc) == -1 &&
                  drv.hw_fault_latched == 1u,
              "cleared latch while esc faulted");

        /* Core cleared, but break flag still asserted -> still refused. */
        settle();
        esc.state = AK_ESC_IDLE;
        esc.fault = AK_ESC_FAULT_NONE;
        TIM1_R(AK_ESC_TIM_SR_OFF) |= AK_ESC_TIM_SR_BIF;
        CHECK(ak_esc_stm32_clear_hw_fault(&drv, &esc) == -1 &&
                  drv.hw_fault_latched == 1u,
              "cleared latch while BIF high");

        /* Clear BIF and release latch. */
        TIM1_R(AK_ESC_TIM_SR_OFF) &= ~(AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF);
        settle();
        CHECK(ak_esc_stm32_clear_hw_fault(&drv, &esc) == 0 &&
                  drv.hw_fault_latched == 0u,
              "failed to release latch after fault cleared");
    }
    CHECK(brk_events == 2u, "expected 2 simulated breaks");

    /* Active-low break polarity configuration leaves BKP/BK2P cleared. */
    hw.bkin_active_high = 0u;
    hw.bkin2_active_high = 0u;
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "active-low init");
    settle();
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) &
           (AK_ESC_TIM_BDTR_BKP | AK_ESC_TIM_BDTR_BK2P)) == 0u,
          "active-low break set BKP/BK2P");
}

static void test_comp_timer_and_adc(void)
{
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_stm32_hw_cfg_t hw;

    reset_hw_mem();
    ak_esc_mailbox_init(&mbox, NULL);
    make_test_hw_cfg(&hw);
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "init");

    for (unsigned p = 0u; p < 3u; p++) {
        for (int rising = 0; rising < 2; rising++) {
            const uint8_t c = hw.comp_idx[p];

            hal.bemf_select(hal.ctx, p, rising);
            settle();
            for (unsigned i = 0u; i < EXPECTED_COMP_COUNT; i++) {
                const uint32_t csr = COMP_CSR(i);

                if (i == c) {
                    CHECK((csr & AK_ESC_COMP_CSR_EN) != 0u,
                          "selected COMP%u disabled", i + 1u);
                    CHECK(((csr & AK_ESC_COMP_CSR_POLARITY) != 0u) == !rising,
                          "COMP%u polarity mismatch", i + 1u);
                    CHECK(((csr & AK_ESC_COMP_CSR_INMSEL_Msk) >>
                           AK_ESC_COMP_CSR_INMSEL_Pos) == hw.comp_inm_sel,
                          "COMP%u INMSEL mismatch", i + 1u);
                    CHECK(((csr & AK_ESC_COMP_CSR_INPSEL_Msk) >>
                           AK_ESC_COMP_CSR_INPSEL_Pos) == hw.comp_inp_sel[p],
                          "COMP%u INPSEL mismatch", i + 1u);
                    CHECK(((csr & AK_ESC_COMP_CSR_BLANKSEL_Msk) >>
                           AK_ESC_COMP_CSR_BLANKSEL_Pos) == hw.comp_blank_sel,
                          "COMP%u BLANKSEL dropped", i + 1u);
                } else {
                    CHECK((csr & AK_ESC_COMP_CSR_EN) == 0u,
                          "unselected COMP%u left enabled", i + 1u);
                }
            }
        }
    }

    /* Out-of-range phase disables all comparators safely. */
    hal.bemf_select(hal.ctx, 9u, 1);
    settle();
    for (unsigned i = 0u; i < EXPECTED_COMP_COUNT; i++) {
        CHECK((COMP_CSR(i) & AK_ESC_COMP_CSR_EN) == 0u,
              "invalid phase left COMP%u on", i + 1u);
    }

    /* TIM2 one-shot wrap-around and zero clamp. */
    TIM2_R(AK_ESC_TIM_CNT_OFF) = 0xFFFFFF00u;
    TIM2_R(AK_ESC_TIM_SR_OFF) = AK_ESC_TIM_SR_CC1IF;
    hal.timer_start(hal.ctx, 250u);
    settle();
    CHECK(RAW(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u)) == 0xFFFFFFFAu,
          "TIM2 CCR1 mismatch: 0x%x",
          (unsigned)RAW(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u)));
    CHECK((TIM2_R(AK_ESC_TIM_SR_OFF) & AK_ESC_TIM_SR_CC1IF) == 0u &&
              (TIM2_R(AK_ESC_TIM_DIER_OFF) & AK_ESC_TIM_DIER_CC1IE) != 0u,
          "TIM2 CC1IF/CC1IE mismatch");

    TIM2_R(AK_ESC_TIM_CNT_OFF) = 0xFFFFFFFEu;
    hal.timer_start(hal.ctx, 0u);
    settle();
    CHECK(RAW(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u)) == 0xFFFFFFFFu,
          "TIM2 zero delay not clamped to 1");

    /* ADC DR read & rc_w1 EOC/EOS ack. */
    ADC1_R(AK_ESC_ADC_DR_OFF) = 0x0ABCu;
    RAW(AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) |=
        AK_ESC_ADC_ISR_EOC | AK_ESC_ADC_ISR_EOS;
    last_addr = 0u; /* direct seed, bypass rc_w1 settle */
    CHECK(ak_esc_stm32_adc_read_and_ack(&drv) == 0x0ABCu, "ADC DR read bad");
    settle();
    CHECK((ADC1_R(AK_ESC_ADC_ISR_OFF) &
           (AK_ESC_ADC_ISR_EOC | AK_ESC_ADC_ISR_EOS)) == 0u,
          "ADC EOC/EOS not acknowledged");

    /* Closed-loop ISR entrypoints: bind_esc, ADC DMA scaling/errors, COMP
     * polarity de-inversion, TIM1 UP/COM spurious & fault guards. */
    {
        ak_esc_config_t cfg;
        ak_esc_t esc;

        ak_esc_default_config(&cfg);
        CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
        CHECK(ak_esc_stm32_bind_esc(NULL, &esc) == -1 &&
                  ak_esc_stm32_bind_esc(&drv, NULL) == -1 &&
                  ak_esc_stm32_bind_esc(&drv, &esc) == 0,
              "bind_esc contract");

        /* Spurious ADC DMA without TCIF and TEIF error handling. */
        drv.adc_buf[0] = 1672u; /* ~14.8 V */
        drv.adc_buf[1] = 1848u; /* -10.0 A (negative regen) */
        drv.adc_buf[2] = 2208u; /* 25 + 160/16 = 35 C */
        DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_HT(hw.dma_ch_adc);
        CHECK(ak_esc_stm32_on_adc_dma_isr(&drv) == 0u,
              "ADC DMA accepted HT without TC");
        DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_TE(hw.dma_ch_adc);
        CHECK(ak_esc_stm32_on_adc_dma_isr(&drv) == 0u &&
                  drv.adc_dma_err_count == 1u,
              "ADC DMA did not flag TE");
        settle();
        CHECK((DMA1_R(AK_ESC_DMA_ISR_OFF) &
               AK_ESC_DMA_FLAG_ALL(hw.dma_ch_adc)) == 0u,
              "ADC DMA TE did not clear flags");

        DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_TC(hw.dma_ch_adc);
        TIM2_R(AK_ESC_TIM_CNT_OFF) = 5000u;
        CHECK(ak_esc_stm32_on_adc_dma_isr(&drv) == 1u, "ADC DMA TC failed");
        settle();
        CHECK(esc.sense.bus_mv > 14800u && esc.sense.bus_mv < 14850u,
              "bus_mv scaling bad: %u", (unsigned)esc.sense.bus_mv);
        CHECK(esc.sense.phase_ma == -10000, "signed phase_ma bad: %d",
              (int)esc.sense.phase_ma);
        CHECK(esc.sense.temp_c == 35, "temp_c scaling bad: %d",
              (int)esc.sense.temp_c);

        /* Negative NTC temperature slope. */
        hw.adc_temp_c_q8 = -32; /* -1/8 C per count */
        CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0 &&
                  ak_esc_stm32_bind_esc(&drv, &esc) == 0,
              "reinit neg slope");
        drv.adc_buf[2] = 2208u; /* 25 + 160 * (-32) / 256 = 5 C */
        DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_TC(hw.dma_ch_adc);
        CHECK(ak_esc_stm32_on_adc_dma_isr(&drv) == 1u &&
                  esc.sense.temp_c == 5,
              "NTC negative temp slope bad: %d", (int)esc.sense.temp_c);

        /* COMP ISR polarity de-inversion and blanking gate. */
        esc.state = AK_ESC_RUN;
        esc.sector = 0u; /* even => falling, POLARITY=1 */
        esc.wait_crossing = 1u;
        esc.blank_until_us = 1000u;
        esc.seen_pre = 0u;
        hal.bemf_select(hal.ctx, 2u, 0);
        settle();
        /* POLARITY=1 => raw VALUE=0 means INP > INM (above=1, near side). */
        COMP_CSR(drv.active_comp) &= ~AK_ESC_COMP_CSR_VALUE;
        TIM2_R(AK_ESC_TIM_CNT_OFF) = 1500u;
        drv.bemf_blanked = 1u;
        ak_esc_stm32_on_comp_isr(&drv);
        CHECK(esc.seen_pre == 0u && drv.comp_isr_count == 0u,
              "blanked COMP ISR should be ignored");
        drv.bemf_blanked = 0u;
        ak_esc_stm32_on_comp_isr(&drv);
        CHECK(esc.seen_pre == 1u && drv.comp_isr_count == 1u,
              "COMP POLARITY=1 de-inversion failed");

        /* TIM1 UP spurious call ignored; TIM1 COM clears COMIF safely. */
        TIM1_R(AK_ESC_TIM_SR_OFF) = 0u;
        ak_esc_stm32_on_tim1_up_isr(&drv);
        CHECK(drv.tim1_up_count == 0u, "spurious TIM1 UP counted");
        RAW(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) |=
            AK_ESC_TIM_SR_COMIF | AK_ESC_TIM_SR_BIF;
        last_addr = 0u;
        ak_esc_stm32_on_tim1_com_isr(&drv);
        settle();
        CHECK(drv.hw_fault_latched == 1u &&
                  (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
                  (TIM1_R(AK_ESC_TIM_SR_OFF) & AK_ESC_TIM_SR_COMIF) == 0u,
              "TIM1 COM did not enforce safe-off on active BIF");
    }
}

static void test_dshot_dma_unwrap_reply_and_loop(void)
{
    ak_esc_stm32_t drv;
    ak_esc_mailbox_t mbox;
    ak_esc_hal_t hal;
    ak_esc_stm32_hw_cfg_t hw;
    ak_esc_config_t cfg;
    ak_esc_t esc;
    const ak_esc_sense_t calm = {16000u, 500, 30};
    uint32_t t = 100000u;

    reset_hw_mem();
    make_test_hw_cfg(&hw);
    CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "init");
    ak_esc_default_config(&cfg);
    cfg.bidirectional = 1;
    CHECK(ak_esc_init(&esc, &cfg, &hal) == 0, "esc init");
    ak_esc_mailbox_init(&mbox, &esc);

    /* Arm with 12 zero-throttle DShot600 frames wrapping across 0xFFFF->0x0000. */
    for (unsigned i = 0u; i < 12u; i++) {
        t += 35000u;
        ak_esc_on_sense(&esc, t, &calm);
        fill_dshot_cap16(&drv, (uint16_t)(0xFF00u + i * 17u), 0u, 0, 1, 1,
                         600u);
        DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(hw.dma_ch_dshot);
        CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t) == 600u,
              "RX decode failed on wrap frame %u", i);
        settle();
        CHECK(drv.dshot_tx_active == 1u, "TX reply not started");
        CHECK(DMAMUX_CH(hw.dma_ch_dshot) == TEST_REQ_TX,
              "TX DMAMUX req mismatch");
        CHECK(DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CNDTR_OFF) ==
                  AK_ESC_REPLY_BITS,
              "TX CNDTR mismatch");
        CHECK((DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CCR_OFF) &
               AK_ESC_DMA_CCR_DIR) != 0u,
              "TX DMA DIR must be mem->periph");
        CHECK(TIM3_R(AK_ESC_TIM_DIER_OFF) == AK_ESC_TIM_DIER_UDE,
              "TX must enable TIM3 UDE");

        /* Simulate TIM3 OC1PE preload + DMA UDE cycle-by-cycle: period 0
         * plays shadow CCR1, then each UEV transfers preload->shadow and DMA
         * writes the next word into preload. All 21 bits plus idle-high at
         * period 21 must match the stopped bidirectional eRPM reply. */
        const uint32_t bit_ticks = drv.hw.dshot_timer_hz / 750000u;
        const uint32_t expect_levels =
            ak_esc_dshot_reply_levels(AK_ESC_REPLY_STOPPED);
        const uint32_t tx_cmar =
            DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CMAR_OFF);
        const uint16_t *tx_src = &drv.dshot_reply_arr[2];
        uint32_t tx_n = DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CNDTR_OFF);
        uint32_t active_ccr = tim3_shadow.ccr[0];
        uint32_t preload_ccr = TIM3_R(AK_ESC_TIM_CCR1_OFF);
        uint32_t got_levels = 0u;

        /* CMAR is 32-bit on STM32 SRAM; compare truncated host address and
         * step through the backing array to avoid 64-bit host dereference. */
        CHECK(tx_cmar == (uint32_t)(uintptr_t)&drv.dshot_reply_arr[2] &&
                  tim3_shadow.arr == bit_ticks - 1u,
              "reply preload pipeline base/ARR mismatch");
        for (unsigned bit = 0u; bit < AK_ESC_REPLY_BITS; bit++) {
            CHECK(active_ccr == 0u || active_ccr == bit_ticks,
                  "invalid reply CCR %u at bit %u", (unsigned)active_ccr, bit);
            if (active_ccr == bit_ticks) {
                got_levels |= 1u << bit;
            }
            active_ccr = preload_ccr;
            if (tx_n > 0u) {
                preload_ccr = *tx_src++;
                tx_n--;
            }
        }
        CHECK(got_levels == expect_levels,
              "reply wire bits 0x%x != expected 0x%x", (unsigned)got_levels,
              (unsigned)expect_levels);
        CHECK(active_ccr == bit_ticks && preload_ccr == bit_ticks && tx_n == 0u,
              "reply line not idle-high on DMA TC");

        /* Complete TX reply -> must re-arm RX capture cleanly. */
        DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(hw.dma_ch_dshot);
        CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t + 60u) == 0u,
              "TX done should return 0");
        settle();
        CHECK(drv.dshot_tx_active == 0u &&
                  DMAMUX_CH(hw.dma_ch_dshot) == TEST_REQ_RX &&
                  DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CNDTR_OFF) ==
                      AK_ESC_DSHOT_EDGES &&
                  (DMA1_CH(hw.dma_ch_dshot, AK_ESC_DMA_CH_CCR_OFF) &
                   AK_ESC_DMA_CCR_DIR) == 0u &&
                  TIM3_R(AK_ESC_TIM_DIER_OFF) == AK_ESC_TIM_DIER_CC1DE,
              "RX capture not re-armed after TX");

        CHECK(ak_esc_poll_mailbox(&esc, &mbox, t + 70u) == 1u,
              "mailbox missed decoded frame");
    }
    CHECK(esc.state == AK_ESC_IDLE, "expected IDLE after DMA arming, got %d",
          esc.state);

    /* Spurious IRQ without TCIF and DMA transfer error (TEIF) recover RX. */
    t += 500u;
    DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_HT(hw.dma_ch_dshot);
    CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t) == 0u &&
              esc.bad_frames == 0u,
          "DShot DMA accepted HT without TC");
    DMA1_R(AK_ESC_DMA_ISR_OFF) = AK_ESC_DMA_FLAG_TE(hw.dma_ch_dshot);
    CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t) == 0u &&
              drv.dshot_dma_err_count == 1u && esc.bad_frames == 0u,
          "DShot DMA TE should re-arm without pushing reject");
    settle();

    /* Corrupt DShot frame must push reject and stay armed in RX mode. */
    t += 500u;
    fill_dshot_cap16(&drv, 0xFF80u, 800u, 0, 1, 0, 600u);
    DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(hw.dma_ch_dshot);
    CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t) == 0u,
          "corrupt frame accepted");
    settle();
    CHECK(drv.dshot_tx_active == 0u &&
              DMAMUX_CH(hw.dma_ch_dshot) == TEST_REQ_RX &&
              TIM3_R(AK_ESC_TIM_DIER_OFF) == AK_ESC_TIM_DIER_CC1DE,
          "corrupt frame left RX disabled");
    (void)ak_esc_poll_mailbox(&esc, &mbox, t);
    CHECK(esc.bad_frames == 1u, "reject not forwarded via mailbox");

    /* Send 3 valid throttle frames (LINK_TRUST=3) -> core enters ALIGN and
     * drives TIM1 safely with MOE=1. */
    for (unsigned i = 0u; i < 3u; i++) {
        t += 1000u;
        ak_esc_on_sense(&esc, t, &calm);
        fill_dshot_cap16(&drv, (uint16_t)(0xFF20u + i * 20u), 700u, 0, 1, 1,
                         600u);
        DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(hw.dma_ch_dshot);
        CHECK(ak_esc_stm32_on_dshot_dma_isr(&drv, t) == 600u,
              "throttle RX failed");
        settle();
        DMA1_R(AK_ESC_DMA_ISR_OFF) |= AK_ESC_DMA_FLAG_TC(hw.dma_ch_dshot);
        (void)ak_esc_stm32_on_dshot_dma_isr(&drv, t + 60u);
        settle();
        (void)ak_esc_poll_mailbox(&esc, &mbox, t + 70u);
    }
    CHECK(esc.state == AK_ESC_ALIGN, "expected ALIGN, got %d", esc.state);
    CHECK((TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) != 0u,
          "TIM1 MOE not enabled in ALIGN");
    assert_tim1_safety();

    /* Hardware break shuts down TIM1 immediately and mailbox faults core. */
    simulate_silicon_break(0);
    ak_esc_stm32_on_tim1_brk_isr(&drv);
    settle();
    (void)ak_esc_poll_mailbox(&esc, &mbox, t + 100u);
    CHECK(esc.state == AK_ESC_FAULT && esc.fault == AK_ESC_FAULT_HARDWARE &&
              (TIM1_R(AK_ESC_TIM_BDTR_OFF) & AK_ESC_TIM_BDTR_MOE) == 0u &&
              TIM1_R(AK_ESC_TIM_CCER_OFF) == 0u,
          "closed-loop break failed");
}

int main(void)
{
    map_region(0x40000000u, 0x30000u); /* TIM1/2/3, COMP, ADC1(G0), DMA1/MUX */
#ifdef AK_ESC_PORT_TARGET_G431
    map_region(0x50000000u, 0x1000u);  /* ADC1 (G431 AHB2) */
#endif

    test_init_and_validation();
    test_bridge_sectors_and_safety();
    test_break_shutdown_and_rearm_guard();
    test_comp_timer_and_adc();
    test_dshot_dma_unwrap_reply_and_loop();

    return check_result(TARGET_NAME);
}
