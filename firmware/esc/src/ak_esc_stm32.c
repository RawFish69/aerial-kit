/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_stm32.h"

#include <stddef.h>

#ifdef AK_ESC_PORT_TARGET_G431
#define AK_ESC_THIS_TARGET AK_ESC_TARGET_STM32G431
#else
#define AK_ESC_THIS_TARGET AK_ESC_TARGET_STM32G071
#endif

static uint32_t tim1_bdtr_safe_base(const ak_esc_stm32_t *drv)
{
    uint32_t bdtr =
        ((uint32_t)drv->profile->pwm.dtg_reg & AK_ESC_TIM_BDTR_DTG_Msk) |
        AK_ESC_TIM_BDTR_OSSI | AK_ESC_TIM_BDTR_OSSR | AK_ESC_TIM_BDTR_BKE |
        AK_ESC_TIM_BDTR_BK2E |
        (((uint32_t)drv->hw.bkin_filter << AK_ESC_TIM_BDTR_BKF_Pos) &
         AK_ESC_TIM_BDTR_BKF_Msk) |
        (((uint32_t)drv->hw.bkin_filter << AK_ESC_TIM_BDTR_BK2F_Pos) &
         AK_ESC_TIM_BDTR_BK2F_Msk);

    if (drv->hw.bkin_active_high != 0u) {
        bdtr |= AK_ESC_TIM_BDTR_BKP;
    }
    if (drv->hw.bkin2_active_high != 0u) {
        bdtr |= AK_ESC_TIM_BDTR_BK2P;
    }
    /* AOE is intentionally never set: hardware break stays off until reset or
     * explicit fault release. */
    return bdtr;
}

static void tim1_force_all_off(const ak_esc_stm32_t *drv)
{
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) =
        tim1_bdtr_safe_base(drv);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 0u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 1u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 2u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR1_OFF)) =
        AK_ESC_TIM_CCMR_OCM_FORCE_INACT |
        (AK_ESC_TIM_CCMR_OCM_FORCE_INACT << 8);
    {
        const uint32_t ccmr2 =
            AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR2_OFF));

        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR2_OFF)) =
            (ccmr2 & ~AK_ESC_TIM_CCMR_CH_LOW_MSK) |
            AK_ESC_TIM_CCMR_OCM_FORCE_INACT;
    }
}

static void comp_disable_all(void)
{
    for (unsigned i = 0u; i < AK_ESC_COMP_COUNT; i++) {
        AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(i)) &= ~AK_ESC_COMP_CSR_EN;
    }
}

static void dshot_arm_rx(ak_esc_stm32_t *drv)
{
    const uint8_t ch = drv->hw.dma_ch_dshot;
    const uint32_t dma_base = AK_ESC_DMA_CH_BASE(ch);
    const uint32_t ic_mode =
        AK_ESC_TIM_CCMR1_CC1S_TI1 |
        (((uint32_t)drv->hw.ic_filter << AK_ESC_TIM_CCMR1_IC1F_Pos) &
         AK_ESC_TIM_CCMR1_IC1F_Msk);
    const uint32_t psc = drv->profile->sysclk_hz / drv->hw.dshot_timer_hz - 1u;

    /* Stop timer and DMA channel before reprogramming direction/mux. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_DIER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CCR_OFF) = 0u;
    AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
        AK_ESC_DMA_FLAG_ALL(ch);

    AK_ESC_REG32(AK_ESC_DMAMUX_CCR_ADDR(ch)) =
        (uint32_t)drv->hw.dmamux_req_dshot_rx & AK_ESC_DMAMUX_REQ_ID_Msk;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CPAR_OFF) =
        AK_ESC_TIM_CCR(AK_ESC_TIM3_BASE, 0u);
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CMAR_OFF) =
        (uint32_t)(uintptr_t)drv->dshot_cap16;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CNDTR_OFF) = AK_ESC_DSHOT_EDGES;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CCR_OFF) =
        AK_ESC_DMA_CCR_MINC | AK_ESC_DMA_CCR_PSIZE_16 |
        AK_ESC_DMA_CCR_MSIZE_16 | AK_ESC_DMA_CCR_PL_VHIGH |
        AK_ESC_DMA_CCR_TCIE | AK_ESC_DMA_CCR_EN;

    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_PSC_OFF)) = psc;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_ARR_OFF)) =
        0xFFFFu;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCMR1_OFF)) =
        ic_mode;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCER_OFF)) =
        AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1P | AK_ESC_TIM_CCER_CC1NP;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_UG;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_DIER_OFF)) =
        AK_ESC_TIM_DIER_CC1DE;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CR1_OFF)) =
        AK_ESC_TIM_CR1_CEN;
    drv->dshot_tx_active = 0u;
}

static int hw_cfg_valid(const ak_esc_port_profile_t *p,
                        const ak_esc_stm32_hw_cfg_t *hw)
{
    uint32_t dshot_psc_div;

    if (p == NULL || !ak_esc_port_valid(p) || hw == NULL) {
        return 0;
    }
    if (hw->dshot_timer_hz < 8000000u || hw->dshot_timer_hz > p->sysclk_hz) {
        return 0;
    }
    dshot_psc_div = p->sysclk_hz / hw->dshot_timer_hz;
    if (dshot_psc_div == 0u || dshot_psc_div > 65536u ||
        dshot_psc_div * hw->dshot_timer_hz != p->sysclk_hz) {
        return 0;
    }
    if (hw->pwm_blank_ticks >= p->pwm.arr || hw->adc_trigger_ticks == 0u ||
        hw->adc_trigger_ticks >= p->pwm.arr) {
        return 0;
    }
    if (hw->dma_ch_dshot >= AK_ESC_DMA1_CH_COUNT ||
        hw->dma_ch_adc >= AK_ESC_DMA1_CH_COUNT ||
        hw->dma_ch_dshot == hw->dma_ch_adc) {
        return 0;
    }
    if (hw->dmamux_req_dshot_rx == 0u || hw->dmamux_req_dshot_tx == 0u ||
        hw->dmamux_req_adc == 0u) {
        return 0;
    }
    if (hw->dmamux_req_dshot_rx > AK_ESC_DMAMUX_REQ_ID_Msk ||
        hw->dmamux_req_dshot_tx > AK_ESC_DMAMUX_REQ_ID_Msk ||
        hw->dmamux_req_adc > AK_ESC_DMAMUX_REQ_ID_Msk) {
        return 0;
    }
    if (hw->bkin_filter > 15u || hw->ic_filter > 15u ||
        hw->comp_blank_sel == 0u ||
        ((uint32_t)hw->comp_blank_sel << AK_ESC_COMP_CSR_BLANKSEL_Pos) >
            AK_ESC_COMP_CSR_BLANKSEL_Msk) {
        return 0;
    }
    if (hw->comp_inm_sel >
        (AK_ESC_COMP_CSR_INMSEL_Msk >> AK_ESC_COMP_CSR_INMSEL_Pos)) {
        return 0;
    }
    for (unsigned i = 0u; i < AK_ESC_PHASES; i++) {
        if (hw->comp_idx[i] >= AK_ESC_COMP_COUNT ||
            hw->comp_inp_sel[i] >
                (AK_ESC_COMP_CSR_INPSEL_Msk >> AK_ESC_COMP_CSR_INPSEL_Pos)) {
            return 0;
        }
    }
    return 1;
}

void ak_esc_stm32_default_hw_cfg(ak_esc_stm32_hw_cfg_t *hw)
{
    const ak_esc_port_profile_t *p = ak_esc_port_profile(AK_ESC_THIS_TARGET);

    if (hw == NULL || p == NULL) {
        return;
    }
    *hw = (ak_esc_stm32_hw_cfg_t){
        .dshot_timer_hz = p->periph.dshot_capture_hz,
        .pwm_blank_ticks = (uint16_t)(p->pwm.arr / 10u),
        .adc_trigger_ticks = (uint16_t)(p->pwm.arr / 2u),
        .dma_ch_dshot = 0u,
        .dma_ch_adc = 1u,
#ifdef AK_ESC_PORT_TARGET_G431
        .dmamux_req_dshot_rx = AK_ESC_G431_DMAMUX_REQ_TIM3_CH1,
        .dmamux_req_dshot_tx = AK_ESC_G431_DMAMUX_REQ_TIM3_UP,
        .dmamux_req_adc = AK_ESC_G431_DMAMUX_REQ_ADC1,
        .comp_idx = {0u, 1u, 2u},
#else
        /* Board layer must supply RM0444 Table 55 DMAMUX request IDs. */
        .dmamux_req_dshot_rx = 0u,
        .dmamux_req_dshot_tx = 0u,
        .dmamux_req_adc = 0u,
        .comp_idx = {0u, 1u, 0u},
#endif
        .bkin_active_high = 1u,
        .bkin2_active_high = 1u,
        .bkin_filter = 4u,
        .comp_inm_sel = 0u,
        .comp_inp_sel = {0u, 0u, 0u},
        .comp_blank_sel = AK_ESC_COMP_BLANK_TIM1_OC5,
        .ic_filter = 2u,
    };
}

int ak_esc_stm32_init(ak_esc_stm32_t *drv, ak_esc_mailbox_t *mbox,
                      const ak_esc_stm32_hw_cfg_t *hw, ak_esc_hal_t *hal_out)
{
    const ak_esc_port_profile_t *p = ak_esc_port_profile(AK_ESC_THIS_TARGET);
    uint32_t tim2_psc;

    if (drv == NULL || mbox == NULL || hal_out == NULL ||
        !hw_cfg_valid(p, hw)) {
        return -1;
    }

    *drv = (ak_esc_stm32_t){
        .hw = *hw,
        .profile = p,
        .mbox = mbox,
        .arr = p->pwm.arr,
        .active_comp = 0xFFu,
        .active_phase = 0xFFu,
        .active_rising = 0u,
        .dshot_tx_active = 0u,
        .hw_fault_latched = 0u,
        .initialized = 1u,
    };

    /* 1. TIM1: safe off-state, center-aligned 48 kHz PWM, deadtime, BKIN/2,
     *    OC4->TRGO2 ADC on-time trigger, and OC5 COMP blanking pulse. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) =
        tim1_bdtr_safe_base(drv);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_PSC_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_ARR_OFF)) =
        drv->arr;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_RCR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR1_OFF)) =
        AK_ESC_TIM_CCMR_OCM_FORCE_INACT |
        (AK_ESC_TIM_CCMR_OCM_FORCE_INACT << 8);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR2_OFF)) =
        AK_ESC_TIM_CCMR_OCM_FORCE_INACT |
        ((AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE) << 8);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR3_OFF)) =
        AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 0u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 1u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 2u)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, 3u)) =
        drv->hw.adc_trigger_ticks;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCR5_OFF)) =
        drv->hw.pwm_blank_ticks;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR2_OFF)) =
        AK_ESC_TIM_CR2_MMS2_OC4REF;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_UG;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR1_OFF)) =
        AK_ESC_TIM_CR1_CMS_CENTER1 | AK_ESC_TIM_CR1_ARPE | AK_ESC_TIM_CR1_CEN;

    /* 2. TIM2: 32-bit 1 MHz free-running timebase + CCR1 one-shot compare. */
    tim2_psc = p->sysclk_hz / p->periph.timebase_hz - 1u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_PSC_OFF)) =
        tim2_psc;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_ARR_OFF)) =
        0xFFFFFFFFu;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_UG;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_CR1_OFF)) =
        AK_ESC_TIM_CR1_CEN;

    /* 3. COMP: disabled initially, pre-wired with TIM1_OC5 blanking source. */
    comp_disable_all();
    for (unsigned i = 0u; i < AK_ESC_COMP_COUNT; i++) {
        AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(i)) =
            (((uint32_t)drv->hw.comp_inm_sel << AK_ESC_COMP_CSR_INMSEL_Pos) &
             AK_ESC_COMP_CSR_INMSEL_Msk) |
            (((uint32_t)drv->hw.comp_blank_sel
              << AK_ESC_COMP_CSR_BLANKSEL_Pos) &
             AK_ESC_COMP_CSR_BLANKSEL_Msk);
    }

    /* 4. ADC1: triggered on rising edge of TIM1_TRGO2 with circular DMA. */
    {
        const uint8_t adc_ch = drv->hw.dma_ch_adc;
        const uint32_t adc_dma = AK_ESC_DMA_CH_BASE(adc_ch);

        AK_ESC_REG32(adc_dma + AK_ESC_DMA_CH_CCR_OFF) = 0u;
        AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
            AK_ESC_DMA_FLAG_ALL(adc_ch);
        AK_ESC_REG32(AK_ESC_DMAMUX_CCR_ADDR(adc_ch)) =
            (uint32_t)drv->hw.dmamux_req_adc & AK_ESC_DMAMUX_REQ_ID_Msk;
        AK_ESC_REG32(adc_dma + AK_ESC_DMA_CH_CPAR_OFF) =
            AK_ESC_ADC1_BASE + AK_ESC_ADC_DR_OFF;
        AK_ESC_REG32(adc_dma + AK_ESC_DMA_CH_CCR_OFF) =
            AK_ESC_DMA_CCR_CIRC | AK_ESC_DMA_CCR_MINC |
            AK_ESC_DMA_CCR_PSIZE_16 | AK_ESC_DMA_CCR_MSIZE_16 |
            AK_ESC_DMA_CCR_PL_HIGH | AK_ESC_DMA_CCR_TCIE | AK_ESC_DMA_CCR_EN;

        AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_CFGR_OFF) =
            AK_ESC_ADC_CFGR_DMAEN | AK_ESC_ADC_CFGR_DMACFG |
            ((uint32_t)AK_ESC_ADC_EXTSEL_TIM1_TRGO2
             << AK_ESC_ADC_CFGR_EXTSEL_Pos) |
            AK_ESC_ADC_CFGR_EXTEN_RISING;
        AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) =
            AK_ESC_ADC_ISR_EOC | AK_ESC_ADC_ISR_EOS;
        AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_IER_OFF) =
            AK_ESC_ADC_IER_EOSIE;
        AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_CR_OFF) =
            AK_ESC_ADC_CR_ADEN;
    }

    /* 5. TIM3 + DMA1 + DMAMUX1: armed for 32-edge DShot input capture. */
    dshot_arm_rx(drv);

    *hal_out = (ak_esc_hal_t){
        .ctx = drv,
        .set_bridge = ak_esc_stm32_set_bridge,
        .bemf_select = ak_esc_stm32_bemf_select,
        .timer_start = ak_esc_stm32_timer_start,
        .dshot_reply = ak_esc_stm32_dshot_reply,
    };
    return 0;
}

void ak_esc_stm32_set_bridge(void *ctx, const ak_esc_bridge_t *bridge)
{
    ak_esc_stm32_t *drv = ctx;
    uint32_t ccmr_ch[AK_ESC_PHASES];
    uint32_t ccr_ch[AK_ESC_PHASES];
    uint32_t new_ccer = 0u;
    uint32_t prev_ccer;
    uint32_t sr;
    uint32_t ccmr2;
    uint16_t duty;
    uint32_t scaled_ccr;
    unsigned any_active = 0u;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    if (bridge == NULL || drv->hw_fault_latched != 0u ||
        (sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
            drv->hw_fault_latched = 1u;
        }
        tim1_force_all_off(drv);
        return;
    }

    duty = bridge->duty <= AK_ESC_DUTY_ONE ? bridge->duty : AK_ESC_DUTY_ONE;
    scaled_ccr = ((uint32_t)duty * (uint32_t)drv->arr) / AK_ESC_DUTY_ONE;

    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        switch (bridge->leg[p]) {
        case AK_ESC_LEG_PWM:
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE;
            ccr_ch[p] = scaled_ccr;
            new_ccer |= (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE)
                        << AK_ESC_TIM_CCER_CH_SHIFT(p);
            any_active = 1u;
            break;
        case AK_ESC_LEG_LOW:
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_FORCE_INACT;
            ccr_ch[p] = 0u;
            new_ccer |= (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE)
                        << AK_ESC_TIM_CCER_CH_SHIFT(p);
            any_active = 1u;
            break;
        default:
            /* Any unrecognised value is forced to FLOAT per ak_esc_hal.h. */
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_FORCE_INACT;
            ccr_ch[p] = 0u;
            break;
        }
    }

    if (any_active == 0u) {
        tim1_force_all_off(drv);
        return;
    }

    /* Disable legs transitioning to FLOAT first so no glitch hits an open leg,
     * then update CCR/CCMR (keeping CH4 OC4 mode intact), then enable active
     * legs and MOE (never setting AOE). */
    prev_ccer =
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF));
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) =
        prev_ccer & new_ccer;

    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM1_BASE, p)) = ccr_ch[p];
    }
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR1_OFF)) =
        ccmr_ch[0] | (ccmr_ch[1] << 8);
    ccmr2 =
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR2_OFF));
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCMR2_OFF)) =
        (ccmr2 & ~AK_ESC_TIM_CCMR_CH_LOW_MSK) | ccmr_ch[2];

    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) =
        new_ccer;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) =
        tim1_bdtr_safe_base(drv) | AK_ESC_TIM_BDTR_MOE;
}

void ak_esc_stm32_bemf_select(void *ctx, unsigned phase, int rising)
{
    ak_esc_stm32_t *drv = ctx;
    uint8_t comp;
    uint32_t base_csr;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    if (phase >= AK_ESC_PHASES) {
        comp_disable_all();
        drv->active_comp = 0xFFu;
        drv->active_phase = 0xFFu;
        return;
    }

    comp = drv->hw.comp_idx[phase];
    for (unsigned i = 0u; i < AK_ESC_COMP_COUNT; i++) {
        if (i != comp) {
            AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(i)) &= ~AK_ESC_COMP_CSR_EN;
        }
    }

    base_csr =
        (((uint32_t)drv->hw.comp_inm_sel << AK_ESC_COMP_CSR_INMSEL_Pos) &
         AK_ESC_COMP_CSR_INMSEL_Msk) |
        (((uint32_t)drv->hw.comp_inp_sel[phase] << AK_ESC_COMP_CSR_INPSEL_Pos) &
         AK_ESC_COMP_CSR_INPSEL_Msk) |
        (((uint32_t)drv->hw.comp_blank_sel << AK_ESC_COMP_CSR_BLANKSEL_Pos) &
         AK_ESC_COMP_CSR_BLANKSEL_Msk) |
        (rising ? 0u : AK_ESC_COMP_CSR_POLARITY);

    /* Disable before switching mux/polarity, then re-enable with blanking on. */
    AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(comp)) = base_csr;
    AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(comp)) = base_csr | AK_ESC_COMP_CSR_EN;
    drv->active_comp = comp;
    drv->active_phase = (uint8_t)phase;
    drv->active_rising = rising ? 1u : 0u;
}

void ak_esc_stm32_timer_start(void *ctx, uint32_t delay_us)
{
    ak_esc_stm32_t *drv = ctx;
    uint32_t now;
    uint32_t sr;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    if (delay_us == 0u) {
        delay_us = 1u;
    }
    now = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_CNT_OFF));
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u)) = now + delay_us;
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF));
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        sr & ~AK_ESC_TIM_SR_CC1IF;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) |=
        AK_ESC_TIM_DIER_CC1IE;
}

void ak_esc_stm32_dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    ak_esc_stm32_t *drv = ctx;
    const uint8_t ch = drv != NULL ? drv->hw.dma_ch_dshot : 0u;
    const uint32_t dma_base = AK_ESC_DMA_CH_BASE(ch);
    uint32_t bit_ticks;

    if (drv == NULL || !drv->initialized || bit_hz == 0u) {
        return;
    }
    bit_ticks = drv->hw.dshot_timer_hz / bit_hz;
    if (bit_ticks < 2u || bit_ticks > 0xFFFFu) {
        return;
    }

    for (unsigned i = 0u; i < AK_ESC_REPLY_BITS; i++) {
        drv->dshot_reply_arr[i] =
            (levels & (1u << i)) != 0u ? (uint16_t)bit_ticks : 0u;
    }
    /* Two trailing idle-high sentinels keep the preload pipeline full so bit
     * 20 has completely finished driving before DMA TC re-arms RX capture. */
    drv->dshot_reply_arr[AK_ESC_REPLY_BITS] = (uint16_t)bit_ticks;
    drv->dshot_reply_arr[AK_ESC_REPLY_BITS + 1u] = (uint16_t)bit_ticks;

    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_DIER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CCR_OFF) = 0u;
    AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
        AK_ESC_DMA_FLAG_ALL(ch);

    AK_ESC_REG32(AK_ESC_DMAMUX_CCR_ADDR(ch)) =
        (uint32_t)drv->hw.dmamux_req_dshot_tx & AK_ESC_DMAMUX_REQ_ID_Msk;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CPAR_OFF) =
        AK_ESC_TIM_CCR(AK_ESC_TIM3_BASE, 0u);
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CMAR_OFF) =
        (uint32_t)(uintptr_t)&drv->dshot_reply_arr[2];
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CNDTR_OFF) = AK_ESC_REPLY_BITS;
    AK_ESC_REG32(dma_base + AK_ESC_DMA_CH_CCR_OFF) =
        AK_ESC_DMA_CCR_DIR | AK_ESC_DMA_CCR_MINC | AK_ESC_DMA_CCR_PSIZE_16 |
        AK_ESC_DMA_CCR_MSIZE_16 | AK_ESC_DMA_CCR_PL_VHIGH |
        AK_ESC_DMA_CCR_TCIE | AK_ESC_DMA_CCR_EN;

    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_ARR_OFF)) =
        bit_ticks - 1u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM3_BASE, 0u)) =
        drv->dshot_reply_arr[0];
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCMR1_OFF)) =
        AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CCER_OFF)) =
        AK_ESC_TIM_CCER_CC1E;
    /* Latch bit 0 into active shadow, then pre-stage bit 1 into preload so
     * UEV #1 loads bit 1 while DMA queues bit 2 (no doubled start bit). */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_UG;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM3_BASE, 0u)) =
        drv->dshot_reply_arr[1];
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_DIER_OFF)) =
        AK_ESC_TIM_DIER_UDE;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_CR1_OFF)) =
        AK_ESC_TIM_CR1_ARPE | AK_ESC_TIM_CR1_CEN;
    drv->dshot_tx_active = 1u;
}

void ak_esc_stm32_on_tim1_brk_isr(ak_esc_stm32_t *drv)
{
    uint32_t sr;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    drv->hw_fault_latched = 1u;
    tim1_force_all_off(drv);
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        sr & ~(AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF);
    ak_esc_mailbox_request_hw_fault(drv->mbox);
}

int ak_esc_stm32_clear_hw_fault(ak_esc_stm32_t *drv, const ak_esc_t *esc)
{
    uint32_t sr;

    if (drv == NULL || !drv->initialized || esc == NULL) {
        return -1;
    }
    if (esc->state == AK_ESC_FAULT || esc->fault != AK_ESC_FAULT_NONE) {
        return -1;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        return -1;
    }
    drv->hw_fault_latched = 0u;
    return 0;
}

unsigned ak_esc_stm32_on_dshot_dma_isr(ak_esc_stm32_t *drv, uint32_t now_us)
{
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint32_t acc;
    unsigned rate;
    uint8_t ch;

    if (drv == NULL || !drv->initialized) {
        return 0u;
    }
    ch = drv->hw.dma_ch_dshot;
    AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
        AK_ESC_DMA_FLAG_ALL(ch);

    if (drv->dshot_tx_active != 0u) {
        dshot_arm_rx(drv);
        return 0u;
    }

    AK_ESC_REG32(AK_ESC_DMA_CH_BASE(ch) + AK_ESC_DMA_CH_CCR_OFF) = 0u;
    acc = drv->dshot_cap16[0];
    edges[0] = acc;
    for (unsigned i = 1u; i < AK_ESC_DSHOT_EDGES; i++) {
        acc += (uint16_t)(drv->dshot_cap16[i] - drv->dshot_cap16[i - 1u]);
        edges[i] = acc;
    }

    rate = ak_esc_dshot_on_edges(drv->mbox, now_us, edges,
                                 drv->hw.dshot_timer_hz,
                                 ak_esc_stm32_dshot_reply, drv);
    if (drv->dshot_tx_active == 0u) {
        dshot_arm_rx(drv);
    }
    return rate;
}

uint16_t ak_esc_stm32_adc_read_and_ack(ak_esc_stm32_t *drv)
{
    uint16_t sample;

    if (drv == NULL || !drv->initialized) {
        return 0u;
    }
    sample = (uint16_t)AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_DR_OFF);
    AK_ESC_REG32(AK_ESC_ADC1_BASE + AK_ESC_ADC_ISR_OFF) =
        AK_ESC_ADC_ISR_EOC | AK_ESC_ADC_ISR_EOS;
    return sample;
}
