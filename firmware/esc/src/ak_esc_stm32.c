/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_stm32.h"

#include <limits.h>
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

static uint8_t fault_latched_load(const ak_esc_stm32_t *drv)
{
    return __atomic_load_n(&drv->hw_fault_latched, __ATOMIC_ACQUIRE);
}

static void fault_latched_store(ak_esc_stm32_t *drv, uint8_t val)
{
    __atomic_store_n(&drv->hw_fault_latched, val, __ATOMIC_RELEASE);
}

static int32_t scale_q8(int32_t raw, uint16_t zero_raw, int32_t q8)
{
    const int32_t prod = (raw - (int32_t)zero_raw) * q8;

    return prod / 256;
}

static void tim1_force_all_off(ak_esc_stm32_t *drv)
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
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_COMG;
    /* Clear the COMIF raised by our own COMG so fault shutdown cannot re-fire
     * the TIM1_COM interrupt in a loop. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_COMIF;
    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        drv->last_leg[p] = AK_ESC_LEG_FLOAT;
    }
    drv->last_pwm_mode = AK_ESC_PWM_DIODE_FREEWHEEL;
}

static void comp_disable_all(void)
{
    for (unsigned i = 0u; i < AK_ESC_COMP_COUNT; i++) {
        AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(i)) &= ~AK_ESC_COMP_CSR_EN;
    }
}

static void tim2_disarm_blanking(ak_esc_stm32_t *drv)
{
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) &=
        ~AK_ESC_TIM_DIER_CC2IE;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_CC2IF;
    drv->bemf_blanked = 0u;
}

static void tim2_arm_blanking(ak_esc_stm32_t *drv, uint32_t now_us)
{
    const ak_esc_t *esc = drv->esc;

    if (esc == NULL || fault_latched_load(drv) != 0u ||
        (esc->state != AK_ESC_START && esc->state != AK_ESC_RUN) ||
        esc->wait_crossing == 0u) {
        return;
    }
    if ((int32_t)(esc->blank_until_us - now_us) <= 0) {
        drv->bemf_blanked = 0u;
        return;
    }
    if (drv->active_comp < AK_ESC_COMP_COUNT) {
        AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(drv->active_comp)) &=
            ~AK_ESC_COMP_CSR_EN;
    }
    drv->bemf_blanked = 1u;
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 1u)) = esc->blank_until_us;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_CC2IF;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) |=
        AK_ESC_TIM_DIER_CC2IE;
}

static void dshot_arm_rx(ak_esc_stm32_t *drv)
{
    const uint8_t ch = drv->hw.dma_ch_dshot;
    const uint32_t dma_base = AK_ESC_DMA_CH_BASE(ch);
    const uint32_t ic_mode =
        AK_ESC_TIM_CCMR1_CC1S_TI1 |
        (((uint32_t)drv->hw.ic_filter << AK_ESC_TIM_CCMR1_IC1F_Pos) &
         AK_ESC_TIM_CCMR1_IC1F_Msk);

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

    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_PSC_OFF)) =
        drv->dshot_psc;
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
    if (hw->adc_vbus_mv_q10 == 0u || hw->adc_vbus_mv_q10 > 65536u) {
        return 0;
    }
    if (hw->adc_curr_zero_raw > 4095u || hw->adc_curr_ma_q8 == 0 ||
        hw->adc_curr_ma_q8 < -65536 || hw->adc_curr_ma_q8 > 65536) {
        return 0;
    }
    if (hw->adc_temp_zero_raw > 4095u || hw->adc_temp_c_q8 < -4096 ||
        hw->adc_temp_c_q8 > 4096) {
        return 0;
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
        /* Illustrative 12-bit scaling (11:1 divider, 50 mA/LSB, 1/16 C/LSB). */
        .adc_vbus_mv_q10 = 9077u,
        .adc_curr_ma_q8 = 12800,
        .adc_curr_zero_raw = 2048u,
        .adc_temp_zero_raw = 2048u,
        .adc_temp_offset_c = 25,
        .adc_temp_c_q8 = 16,
    };
}

int ak_esc_stm32_init(ak_esc_stm32_t *drv, ak_esc_mailbox_t *mbox,
                      const ak_esc_stm32_hw_cfg_t *hw, ak_esc_hal_t *hal_out)
{
    const ak_esc_port_profile_t *p = ak_esc_port_profile(AK_ESC_THIS_TARGET);
    uint32_t tim2_psc;
    uint32_t ticks_per_ms;

    if (drv == NULL || mbox == NULL || hal_out == NULL ||
        !hw_cfg_valid(p, hw)) {
        return -1;
    }

    ticks_per_ms = p->pwm.pwm_freq_hz / p->periph.tick_hz;
    if (ticks_per_ms == 0u || ticks_per_ms > 0xFFFFu) {
        ticks_per_ms = 1u;
    }

    *drv = (ak_esc_stm32_t){
        .hw = *hw,
        .profile = p,
        .mbox = mbox,
        .esc = NULL,
        .arr = p->pwm.arr,
        .dshot_psc = (uint16_t)(p->sysclk_hz / hw->dshot_timer_hz - 1u),
        .dshot_reply_ticks =
            {
                (uint16_t)(hw->dshot_timer_hz / 187500u),
                (uint16_t)(hw->dshot_timer_hz / 375000u),
                (uint16_t)(hw->dshot_timer_hz / 750000u),
            },
        .ticks_per_ms = (uint16_t)ticks_per_ms,
        .tick_div = 0u,
        .active_comp = 0xFFu,
        .active_phase = 0xFFu,
        .active_rising = 0u,
        .bemf_blanked = 0u,
        .dshot_tx_active = 0u,
        .hw_fault_latched = 0u,
        .initialized = 1u,
        .last_leg = {AK_ESC_LEG_FLOAT, AK_ESC_LEG_FLOAT, AK_ESC_LEG_FLOAT},
        .last_pwm_mode = AK_ESC_PWM_DIODE_FREEWHEEL,
    };

    /* 1. TIM1: safe off-state, center-aligned 48 kHz PWM (RCR=1 => 1 UEV per
     *    PWM cycle), CCPC/COMG synchronized commutation, deadtime, BKIN/2,
     *    OC4->TRGO2 ADC on-time trigger, and OC5 COMP blanking pulse. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) =
        tim1_bdtr_safe_base(drv);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_PSC_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_ARR_OFF)) =
        drv->arr;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_RCR_OFF)) = 1u;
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
        AK_ESC_TIM_CR2_CCPC | AK_ESC_TIM_CR2_MMS2_OC4REF;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_UG | AK_ESC_TIM_EGR_COMG;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) =
        AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE | AK_ESC_TIM_DIER_BIE;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR1_OFF)) =
        AK_ESC_TIM_CR1_CMS_CENTER1 | AK_ESC_TIM_CR1_ARPE | AK_ESC_TIM_CR1_CEN;

    /* 2. TIM2: 32-bit 1 MHz free-running timebase + CCR1/CCR2 one-shots. */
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
        AK_ESC_REG32(adc_dma + AK_ESC_DMA_CH_CMAR_OFF) =
            (uint32_t)(uintptr_t)drv->adc_buf;
        AK_ESC_REG32(adc_dma + AK_ESC_DMA_CH_CNDTR_OFF) = AK_ESC_ADC_CHANNELS;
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

int ak_esc_stm32_bind_esc(ak_esc_stm32_t *drv, ak_esc_t *esc)
{
    if (drv == NULL || !drv->initialized || esc == NULL) {
        return -1;
    }
    drv->esc = esc;
    return 0;
}

uint32_t ak_esc_stm32_now_us(void)
{
    return AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_CNT_OFF));
}

void ak_esc_stm32_set_bridge(void *ctx, const ak_esc_bridge_t *bridge)
{
    ak_esc_stm32_t *drv = ctx;
    uint32_t ccmr_ch[AK_ESC_PHASES];
    uint32_t ccr_ch[AK_ESC_PHASES];
    uint32_t new_ccer = 0u;
    uint32_t switch_mask = 0u;
    uint32_t pwm_ccer;
    uint32_t prev_ccer;
    uint32_t sr;
    uint32_t ccmr2;
    uint16_t duty;
    uint32_t scaled_ccr;
    uint8_t next_leg[AK_ESC_PHASES];
    unsigned any_active = 0u;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    if (bridge == NULL || fault_latched_load(drv) != 0u ||
        (sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
            fault_latched_store(drv, 1u);
        }
        tim1_force_all_off(drv);
        return;
    }
    /* Reject unknown PWM mode values and refuse complementary active
     * freewheeling if hardware deadtime is zero. */
    if (bridge->pwm_mode > AK_ESC_PWM_DIODE_FREEWHEEL ||
        (bridge->pwm_mode == AK_ESC_PWM_COMPLEMENTARY &&
         (drv->profile->pwm.dtg_reg & AK_ESC_TIM_BDTR_DTG_Msk) == 0u)) {
        tim1_force_all_off(drv);
        return;
    }

    pwm_ccer = bridge->pwm_mode == AK_ESC_PWM_COMPLEMENTARY
                   ? (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE)
                   : AK_ESC_TIM_CCER_CC1E;
    duty = bridge->duty <= AK_ESC_DUTY_ONE ? bridge->duty : AK_ESC_DUTY_ONE;
    scaled_ccr = ((uint32_t)duty * (uint32_t)drv->arr) / AK_ESC_DUTY_ONE;

    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        const uint32_t shift = AK_ESC_TIM_CCER_CH_SHIFT(p);

        switch (bridge->leg[p]) {
        case AK_ESC_LEG_PWM:
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_PWM1 | AK_ESC_TIM_CCMR_OCPE;
            ccr_ch[p] = scaled_ccr;
            new_ccer |= pwm_ccer << shift;
            next_leg[p] = AK_ESC_LEG_PWM;
            any_active = 1u;
            break;
        case AK_ESC_LEG_LOW:
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_FORCE_INACT;
            ccr_ch[p] = 0u;
            new_ccer |= (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE) << shift;
            next_leg[p] = AK_ESC_LEG_LOW;
            any_active = 1u;
            break;
        default:
            /* Any unrecognised value is forced to FLOAT per ak_esc_hal.h. */
            ccmr_ch[p] = AK_ESC_TIM_CCMR_OCM_FORCE_INACT;
            ccr_ch[p] = 0u;
            next_leg[p] = AK_ESC_LEG_FLOAT;
            break;
        }
        /* Blank any leg changing role or active-freewheeling mode before
         * updating CCR/CCMR to avoid glitches across PWM <-> LOW / CC1NE. */
        if (next_leg[p] != drv->last_leg[p] ||
            (next_leg[p] == AK_ESC_LEG_PWM &&
             bridge->pwm_mode != drv->last_pwm_mode)) {
            switch_mask |=
                (AK_ESC_TIM_CCER_CC1E | AK_ESC_TIM_CCER_CC1NE) << shift;
        }
    }

    if (any_active == 0u) {
        tim1_force_all_off(drv);
        return;
    }

    /* Disable legs transitioning to FLOAT or changing role/PWM mode first,
     * then update CCR/CCMR (keeping CH4 OC4 mode intact), then enable active
     * legs and MOE (never setting AOE). */
    prev_ccer =
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF));
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) =
        (prev_ccer & new_ccer) & ~switch_mask;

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
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) =
        AK_ESC_TIM_EGR_COMG;
    if (fault_latched_load(drv) != 0u) {
        tim1_force_all_off(drv);
        return;
    }
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) =
        tim1_bdtr_safe_base(drv) | AK_ESC_TIM_BDTR_MOE;
    /* Close the window where priority-0 TIM1_BRK preempted between the check
     * and the BDTR store (a board port can also guard this write with PRIMASK). */
    if (fault_latched_load(drv) != 0u) {
        tim1_force_all_off(drv);
        return;
    }
    for (unsigned p = 0u; p < AK_ESC_PHASES; p++) {
        drv->last_leg[p] = next_leg[p];
    }
    drv->last_pwm_mode = bridge->pwm_mode;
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

    if (drv == NULL || !drv->initialized) {
        return;
    }
    if (delay_us == 0u) {
        delay_us = 1u;
    }
    now = ak_esc_stm32_now_us();
    AK_ESC_REG32(AK_ESC_TIM_CCR(AK_ESC_TIM2_BASE, 0u)) = now + delay_us;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_CC1IF;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) |=
        AK_ESC_TIM_DIER_CC1IE;
}

void ak_esc_stm32_dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz)
{
    ak_esc_stm32_t *drv = ctx;
    const uint8_t ch = drv != NULL ? drv->hw.dma_ch_dshot : 0u;
    const uint32_t dma_base = AK_ESC_DMA_CH_BASE(ch);
    uint16_t *dst;
    uint32_t lv;
    uint32_t bit_ticks;
    uint16_t hi;

    if (drv == NULL || !drv->initialized || bit_hz == 0u) {
        return;
    }
    if (bit_hz == 750000u) {
        bit_ticks = drv->dshot_reply_ticks[2];
    } else if (bit_hz == 375000u) {
        bit_ticks = drv->dshot_reply_ticks[1];
    } else if (bit_hz == 187500u) {
        bit_ticks = drv->dshot_reply_ticks[0];
    } else {
        bit_ticks = drv->hw.dshot_timer_hz / bit_hz;
    }
    if (bit_ticks < 2u || bit_ticks > 0xFFFFu) {
        return;
    }

    hi = (uint16_t)bit_ticks;
    dst = drv->dshot_reply_arr;
    lv = levels;
    for (unsigned i = 0u; i < AK_ESC_REPLY_BITS; i++) {
        *dst++ = (lv & 1u) != 0u ? hi : 0u;
        lv >>= 1;
    }
    /* Two trailing idle-high sentinels keep the preload pipeline full so bit
     * 20 has completely finished driving before DMA TC re-arms RX capture. */
    dst[0] = hi;
    dst[1] = hi;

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
    if (drv == NULL || !drv->initialized) {
        return;
    }
    fault_latched_store(drv, 1u);
    drv->tim1_brk_count++;
    tim1_force_all_off(drv);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        ~(AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF);
    ak_esc_mailbox_request_hw_fault(drv->mbox);
}

void ak_esc_stm32_on_tim1_up_isr(ak_esc_stm32_t *drv)
{
    uint32_t sr;

    if (drv == NULL || !drv->initialized || drv->esc == NULL) {
        return;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    if ((sr & AK_ESC_TIM_SR_UIF) == 0u) {
        return;
    }
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_UIF;
    if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        fault_latched_store(drv, 1u);
        tim1_force_all_off(drv);
        ak_esc_mailbox_request_hw_fault(drv->mbox);
    }
    drv->tim1_up_count++;
    if (++drv->tick_div < drv->ticks_per_ms) {
        return;
    }
    drv->tick_div = 0u;
    {
        const uint32_t now_us = ak_esc_stm32_now_us();

        (void)ak_esc_poll_mailbox(drv->esc, drv->mbox, now_us);
        ak_esc_tick(drv->esc, now_us);
        if (drv->bemf_blanked == 0u) {
            tim2_arm_blanking(drv, now_us);
        }
    }
}

void ak_esc_stm32_on_tim1_com_isr(ak_esc_stm32_t *drv)
{
    uint32_t sr;

    if (drv == NULL || !drv->initialized) {
        return;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    if ((sr & AK_ESC_TIM_SR_COMIF) == 0u) {
        return;
    }
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) =
        ~AK_ESC_TIM_SR_COMIF;
    if (fault_latched_load(drv) != 0u ||
        (sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
            fault_latched_store(drv, 1u);
            ak_esc_mailbox_request_hw_fault(drv->mbox);
        }
        tim1_force_all_off(drv);
        comp_disable_all();
        return;
    }
    drv->tim1_com_count++;
    if (drv->bemf_blanked == 0u) {
        tim2_arm_blanking(drv, ak_esc_stm32_now_us());
    }
}

void ak_esc_stm32_on_comp_isr(ak_esc_stm32_t *drv)
{
    uint32_t csr;
    int raw;
    int above;

    if (drv == NULL || !drv->initialized || drv->esc == NULL ||
        fault_latched_load(drv) != 0u || drv->bemf_blanked != 0u ||
        drv->active_comp >= AK_ESC_COMP_COUNT) {
        return;
    }
    csr = AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(drv->active_comp));
    if ((csr & AK_ESC_COMP_CSR_EN) == 0u) {
        return;
    }
    raw = (csr & AK_ESC_COMP_CSR_VALUE) != 0u;
    /* COMPx_CSR.POLARITY=1 inverts VALUE on falling-edge sectors. */
    above = drv->active_rising != 0u ? raw : !raw;
    drv->comp_isr_count++;
    ak_esc_on_bemf(drv->esc, ak_esc_stm32_now_us(), above);
}

void ak_esc_stm32_on_tim2_isr(ak_esc_stm32_t *drv)
{
    uint32_t sr;
    uint32_t now_us;

    if (drv == NULL || !drv->initialized || drv->esc == NULL) {
        return;
    }
    sr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF));
    if ((sr & AK_ESC_TIM_SR_CC1IF) != 0u) {
        /* Clear CC1IE before calling on_timer() so a re-armed shot sticks. */
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_DIER_OFF)) &=
            ~AK_ESC_TIM_DIER_CC1IE;
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM2_BASE, AK_ESC_TIM_SR_OFF)) =
            ~AK_ESC_TIM_SR_CC1IF;
        now_us = ak_esc_stm32_now_us();
        drv->tim2_comm_count++;
        ak_esc_on_timer(drv->esc, now_us);
        if ((drv->esc->state == AK_ESC_START ||
             drv->esc->state == AK_ESC_RUN) &&
            drv->esc->wait_crossing != 0u) {
            tim2_arm_blanking(drv, now_us);
        } else {
            tim2_disarm_blanking(drv);
            comp_disable_all();
        }
        return;
    }
    if ((sr & AK_ESC_TIM_SR_CC2IF) != 0u) {
        tim2_disarm_blanking(drv);
        drv->tim2_blank_count++;
        if (fault_latched_load(drv) == 0u &&
            (drv->esc->state == AK_ESC_START ||
             drv->esc->state == AK_ESC_RUN) &&
            drv->esc->wait_crossing != 0u &&
            drv->active_comp < AK_ESC_COMP_COUNT) {
            AK_ESC_REG32(AK_ESC_COMP_CSR_ADDR(drv->active_comp)) |=
                AK_ESC_COMP_CSR_EN;
        }
    }
}

unsigned ak_esc_stm32_on_adc_dma_isr(ak_esc_stm32_t *drv)
{
    uint8_t ch;
    uint32_t isr;
    uint32_t vbus_raw;
    int32_t curr_raw;
    int32_t temp_raw;
    int32_t tc;
    ak_esc_sense_t s;

    if (drv == NULL || !drv->initialized || drv->esc == NULL) {
        return 0u;
    }
    ch = drv->hw.dma_ch_adc;
    isr = AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_ISR_OFF);
    if ((isr & AK_ESC_DMA_FLAG_TE(ch)) != 0u) {
        AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
            AK_ESC_DMA_FLAG_ALL(ch);
        drv->adc_dma_err_count++;
        return 0u;
    }
    if ((isr & AK_ESC_DMA_FLAG_TC(ch)) == 0u) {
        return 0u;
    }
    AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
        AK_ESC_DMA_FLAG_ALL(ch);

    vbus_raw = (uint32_t)(drv->adc_buf[0] & 0x0FFFu);
    curr_raw = (int32_t)(drv->adc_buf[1] & 0x0FFFu);
    temp_raw = (int32_t)(drv->adc_buf[2] & 0x0FFFu);

    s.bus_mv = (vbus_raw * drv->hw.adc_vbus_mv_q10) >> 10;
    s.phase_ma =
        scale_q8(curr_raw, drv->hw.adc_curr_zero_raw, drv->hw.adc_curr_ma_q8);
    tc = (int32_t)drv->hw.adc_temp_offset_c +
         scale_q8(temp_raw, drv->hw.adc_temp_zero_raw,
                  (int32_t)drv->hw.adc_temp_c_q8);
    if (tc < INT16_MIN) {
        tc = INT16_MIN;
    } else if (tc > INT16_MAX) {
        tc = INT16_MAX;
    }
    s.temp_c = (int16_t)tc;

    drv->adc_isr_count++;
    ak_esc_on_sense(drv->esc, ak_esc_stm32_now_us(), &s);
    return 1u;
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
    tim2_disarm_blanking(drv);
    fault_latched_store(drv, 0u);
    return 0;
}

unsigned ak_esc_stm32_on_dshot_dma_isr(ak_esc_stm32_t *drv, uint32_t now_us)
{
    uint32_t edges[AK_ESC_DSHOT_EDGES];
    uint32_t isr;
    uint32_t acc;
    unsigned rate;
    uint8_t ch;

    if (drv == NULL || !drv->initialized) {
        return 0u;
    }
    ch = drv->hw.dma_ch_dshot;
    isr = AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_ISR_OFF);
    if ((isr & AK_ESC_DMA_FLAG_TE(ch)) != 0u) {
        AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
            AK_ESC_DMA_FLAG_ALL(ch);
        drv->dshot_dma_err_count++;
        dshot_arm_rx(drv);
        return 0u;
    }
    if ((isr & AK_ESC_DMA_FLAG_TC(ch)) == 0u) {
        return 0u;
    }
    AK_ESC_REG32(AK_ESC_DMA1_BASE + AK_ESC_DMA_IFCR_OFF) =
        AK_ESC_DMA_FLAG_ALL(ch);

    if (drv->dshot_tx_active != 0u) {
        dshot_arm_rx(drv);
        return 0u;
    }

    AK_ESC_REG32(AK_ESC_DMA_CH_BASE(ch) + AK_ESC_DMA_CH_CCR_OFF) = 0u;
    {
        const uint16_t *src = drv->dshot_cap16;
        uint32_t *dst = edges;
        uint16_t prev = *src++;

        acc = prev;
        *dst++ = acc;
        for (unsigned i = 1u; i < AK_ESC_DSHOT_EDGES; i++) {
            const uint16_t cur = *src++;

            acc += (uint16_t)(cur - prev);
            prev = cur;
            *dst++ = acc;
        }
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
