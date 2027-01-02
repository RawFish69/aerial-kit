/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_STM32_REGS_H
#define AK_ESC_STM32_REGS_H

#include <stdint.h>

/*
 * Freestanding, CMSIS-free peripheral register definitions for STM32G431
 * (RM0440) and STM32G071 (RM0444).
 *
 * When AK_ESC_HOST_REG_MOCK is defined, every register access routes through
 * ak_esc_sim_reg() so host tests can model shadow registers, write-clear
 * semantics, and silicon break events at the real peripheral addresses.
 */

#ifdef AK_ESC_HOST_REG_MOCK
volatile uint32_t *ak_esc_sim_reg(uint32_t addr);
#define AK_ESC_REG32(addr) (*ak_esc_sim_reg((uint32_t)(addr)))
#else
#define AK_ESC_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#endif

#if !defined(AK_ESC_PORT_TARGET_G431) && !defined(AK_ESC_PORT_TARGET_G071)
#error "Define AK_ESC_PORT_TARGET_G431 or AK_ESC_PORT_TARGET_G071"
#endif

#if defined(AK_ESC_PORT_TARGET_G431) && defined(AK_ESC_PORT_TARGET_G071)
#error "Define only one of AK_ESC_PORT_TARGET_G431 or AK_ESC_PORT_TARGET_G071"
#endif

/* --- Peripheral base addresses (RM0440 / RM0444) ------------------------- */

#define AK_ESC_TIM2_BASE 0x40000000u
#define AK_ESC_TIM3_BASE 0x40000400u
#define AK_ESC_TIM1_BASE 0x40012C00u
#define AK_ESC_COMP1_BASE 0x40010200u
#define AK_ESC_COMP2_BASE 0x40010204u
#define AK_ESC_DMA1_BASE 0x40020000u
#define AK_ESC_DMAMUX1_BASE 0x40020800u

#ifdef AK_ESC_PORT_TARGET_G431
#define AK_ESC_COMP3_BASE 0x40010208u
#define AK_ESC_COMP_COUNT 3u
#define AK_ESC_ADC1_BASE 0x50000000u
#define AK_ESC_DMA1_CH_COUNT 6u
#else
#define AK_ESC_COMP_COUNT 2u
#define AK_ESC_ADC1_BASE 0x40012400u
#define AK_ESC_DMA1_CH_COUNT 7u
#endif

/* --- General-purpose / advanced timer register offsets ------------------- */

#define AK_ESC_TIM_CR1_OFF 0x00u
#define AK_ESC_TIM_CR2_OFF 0x04u
#define AK_ESC_TIM_SMCR_OFF 0x08u
#define AK_ESC_TIM_DIER_OFF 0x0Cu
#define AK_ESC_TIM_SR_OFF 0x10u
#define AK_ESC_TIM_EGR_OFF 0x14u
#define AK_ESC_TIM_CCMR1_OFF 0x18u
#define AK_ESC_TIM_CCMR2_OFF 0x1Cu
#define AK_ESC_TIM_CCER_OFF 0x20u
#define AK_ESC_TIM_CNT_OFF 0x24u
#define AK_ESC_TIM_PSC_OFF 0x28u
#define AK_ESC_TIM_ARR_OFF 0x2Cu
#define AK_ESC_TIM_RCR_OFF 0x30u
#define AK_ESC_TIM_CCR1_OFF 0x34u
#define AK_ESC_TIM_CCR2_OFF 0x38u
#define AK_ESC_TIM_CCR3_OFF 0x3Cu
#define AK_ESC_TIM_CCR4_OFF 0x40u
#define AK_ESC_TIM_BDTR_OFF 0x44u
#define AK_ESC_TIM_DCR_OFF 0x48u
#define AK_ESC_TIM_DMAR_OFF 0x4Cu
#define AK_ESC_TIM_CCMR3_OFF 0x54u
#define AK_ESC_TIM_CCR5_OFF 0x58u

#define AK_ESC_TIM_REG(base, off) ((base) + (off))
#define AK_ESC_TIM_CCR(base, ch) ((base) + AK_ESC_TIM_CCR1_OFF + 4u * (ch))

/* TIM_CR1 */
#define AK_ESC_TIM_CR1_CEN (1u << 0)
#define AK_ESC_TIM_CR1_UDIS (1u << 1)
#define AK_ESC_TIM_CR1_URS (1u << 2)
#define AK_ESC_TIM_CR1_OPM (1u << 3)
#define AK_ESC_TIM_CR1_CMS_Pos 5u
#define AK_ESC_TIM_CR1_CMS_Msk (0x3u << AK_ESC_TIM_CR1_CMS_Pos)
#define AK_ESC_TIM_CR1_CMS_CENTER1 (0x1u << AK_ESC_TIM_CR1_CMS_Pos)
#define AK_ESC_TIM_CR1_ARPE (1u << 7)

/* TIM_CR2 */
#define AK_ESC_TIM_CR2_CCPC (1u << 0)
#define AK_ESC_TIM_CR2_MMS2_Pos 20u
#define AK_ESC_TIM_CR2_MMS2_Msk (0xFu << AK_ESC_TIM_CR2_MMS2_Pos)
#define AK_ESC_TIM_CR2_MMS2_OC4REF (0x7u << AK_ESC_TIM_CR2_MMS2_Pos)

/* TIM_DIER */
#define AK_ESC_TIM_DIER_UIE (1u << 0)
#define AK_ESC_TIM_DIER_CC1IE (1u << 1)
#define AK_ESC_TIM_DIER_CC2IE (1u << 2)
#define AK_ESC_TIM_DIER_COMIE (1u << 5)
#define AK_ESC_TIM_DIER_BIE (1u << 7)
#define AK_ESC_TIM_DIER_UDE (1u << 8)
#define AK_ESC_TIM_DIER_CC1DE (1u << 9)

/* TIM_SR (rc_w0) */
#define AK_ESC_TIM_SR_UIF (1u << 0)
#define AK_ESC_TIM_SR_CC1IF (1u << 1)
#define AK_ESC_TIM_SR_CC2IF (1u << 2)
#define AK_ESC_TIM_SR_COMIF (1u << 5)
#define AK_ESC_TIM_SR_BIF (1u << 7)
#define AK_ESC_TIM_SR_B2IF (1u << 8)

/* TIM_EGR */
#define AK_ESC_TIM_EGR_UG (1u << 0)
#define AK_ESC_TIM_EGR_COMG (1u << 5)
#define AK_ESC_TIM_EGR_BG (1u << 7)

/* TIM_CCMRx output compare mode bits (per 8-bit channel half) */
#define AK_ESC_TIM_CCMR_OCPE (1u << 3)
#define AK_ESC_TIM_CCMR_OCM_FORCE_INACT (0x4u << 4)
#define AK_ESC_TIM_CCMR_OCM_FORCE_ACT (0x5u << 4)
#define AK_ESC_TIM_CCMR_OCM_PWM1 (0x6u << 4)
#define AK_ESC_TIM_CCMR_OCM_PWM2 (0x7u << 4)
#define AK_ESC_TIM_CCMR_CH_LOW_MSK 0x000100FFu
#define AK_ESC_TIM_CCMR_CH_HIGH_MSK 0x0100FF00u

/* TIM_CCMR1 input capture mode bits (channel 1) */
#define AK_ESC_TIM_CCMR1_CC1S_TI1 0x1u
#define AK_ESC_TIM_CCMR1_IC1F_Pos 4u
#define AK_ESC_TIM_CCMR1_IC1F_Msk (0xFu << AK_ESC_TIM_CCMR1_IC1F_Pos)

/* TIM_CCER */
#define AK_ESC_TIM_CCER_CC1E (1u << 0)
#define AK_ESC_TIM_CCER_CC1P (1u << 1)
#define AK_ESC_TIM_CCER_CC1NE (1u << 2)
#define AK_ESC_TIM_CCER_CC1NP (1u << 3)
#define AK_ESC_TIM_CCER_CH_SHIFT(ch) (4u * (ch))
#define AK_ESC_TIM_CCER_CH_MSK(ch) (0xFu << AK_ESC_TIM_CCER_CH_SHIFT(ch))

/* TIM1_BDTR */
#define AK_ESC_TIM_BDTR_DTG_Msk 0x000000FFu
#define AK_ESC_TIM_BDTR_OSSI (1u << 10)
#define AK_ESC_TIM_BDTR_OSSR (1u << 11)
#define AK_ESC_TIM_BDTR_BKE (1u << 12)
#define AK_ESC_TIM_BDTR_BKP (1u << 13)
#define AK_ESC_TIM_BDTR_AOE (1u << 14)
#define AK_ESC_TIM_BDTR_MOE (1u << 15)
#define AK_ESC_TIM_BDTR_BKF_Pos 16u
#define AK_ESC_TIM_BDTR_BKF_Msk (0xFu << AK_ESC_TIM_BDTR_BKF_Pos)
#define AK_ESC_TIM_BDTR_BK2F_Pos 20u
#define AK_ESC_TIM_BDTR_BK2F_Msk (0xFu << AK_ESC_TIM_BDTR_BK2F_Pos)
#define AK_ESC_TIM_BDTR_BK2E (1u << 24)
#define AK_ESC_TIM_BDTR_BK2P (1u << 25)

/* --- COMP_CSR (RM0440 / RM0444) ------------------------------------------ */

#define AK_ESC_COMP_CSR_ADDR(idx) (AK_ESC_COMP1_BASE + 4u * (idx))
#define AK_ESC_COMP_CSR_EN (1u << 0)
#define AK_ESC_COMP_CSR_INMSEL_Pos 4u
#define AK_ESC_COMP_CSR_INMSEL_Msk (0xFu << AK_ESC_COMP_CSR_INMSEL_Pos)
#define AK_ESC_COMP_CSR_INPSEL_Pos 8u
#define AK_ESC_COMP_CSR_POLARITY (1u << 15)
#define AK_ESC_COMP_CSR_VALUE (1u << 30)

#ifdef AK_ESC_PORT_TARGET_G431
#define AK_ESC_COMP_CSR_INPSEL_Msk (0x1u << AK_ESC_COMP_CSR_INPSEL_Pos)
#define AK_ESC_COMP_CSR_BLANKSEL_Pos 19u
#define AK_ESC_COMP_CSR_BLANKSEL_Msk (0x7u << AK_ESC_COMP_CSR_BLANKSEL_Pos)
#define AK_ESC_COMP_BLANK_TIM1_OC5 0x1u
#else
#define AK_ESC_COMP_CSR_INPSEL_Msk (0x3u << AK_ESC_COMP_CSR_INPSEL_Pos)
#define AK_ESC_COMP_CSR_BLANKSEL_Pos 20u
#define AK_ESC_COMP_CSR_BLANKSEL_Msk (0x1Fu << AK_ESC_COMP_CSR_BLANKSEL_Pos)
#define AK_ESC_COMP_BLANK_TIM1_OC5 0x2u
#endif

/* --- ADC1 (RM0440 / RM0444) ---------------------------------------------- */

#define AK_ESC_ADC_ISR_OFF 0x00u
#define AK_ESC_ADC_IER_OFF 0x04u
#define AK_ESC_ADC_CR_OFF 0x08u
#define AK_ESC_ADC_CFGR_OFF 0x0Cu
#define AK_ESC_ADC_CFGR2_OFF 0x10u
#define AK_ESC_ADC_SMPR_OFF 0x14u
#define AK_ESC_ADC_DR_OFF 0x40u

#define AK_ESC_ADC_ISR_EOC (1u << 2)
#define AK_ESC_ADC_ISR_EOS (1u << 3)
#define AK_ESC_ADC_IER_EOCIE (1u << 2)
#define AK_ESC_ADC_IER_EOSIE (1u << 3)
#define AK_ESC_ADC_CR_ADEN (1u << 0)
#define AK_ESC_ADC_CR_ADSTART (1u << 2)
#define AK_ESC_ADC_CR_ADSTP (1u << 4)

#define AK_ESC_ADC_CFGR_DMAEN (1u << 0)
#define AK_ESC_ADC_CFGR_DMACFG (1u << 1)
#define AK_ESC_ADC_CFGR_EXTEN_Pos 10u
#define AK_ESC_ADC_CFGR_EXTEN_Msk (0x3u << AK_ESC_ADC_CFGR_EXTEN_Pos)
#define AK_ESC_ADC_CFGR_EXTEN_RISING (0x1u << AK_ESC_ADC_CFGR_EXTEN_Pos)

#ifdef AK_ESC_PORT_TARGET_G431
#define AK_ESC_ADC_SQR1_OFF 0x30u
#define AK_ESC_ADC_CFGR_EXTSEL_Pos 5u
#define AK_ESC_ADC_CFGR_EXTSEL_Msk (0x1Fu << AK_ESC_ADC_CFGR_EXTSEL_Pos)
#define AK_ESC_ADC_EXTSEL_TIM1_TRGO2 0x0Au
#else
#define AK_ESC_ADC_CHSELR_OFF 0x28u
#define AK_ESC_ADC_CFGR_EXTSEL_Pos 6u
#define AK_ESC_ADC_CFGR_EXTSEL_Msk (0x7u << AK_ESC_ADC_CFGR_EXTSEL_Pos)
#define AK_ESC_ADC_EXTSEL_TIM1_TRGO2 0x00u
#endif

/* --- DMA1 & DMAMUX1 (RM0440 / RM0444) ------------------------------------ */

#define AK_ESC_DMA_ISR_OFF 0x00u
#define AK_ESC_DMA_IFCR_OFF 0x04u
#define AK_ESC_DMA_CH_BASE(ch) (AK_ESC_DMA1_BASE + 0x08u + 0x14u * (ch))
#define AK_ESC_DMA_CH_CCR_OFF 0x00u
#define AK_ESC_DMA_CH_CNDTR_OFF 0x04u
#define AK_ESC_DMA_CH_CPAR_OFF 0x08u
#define AK_ESC_DMA_CH_CMAR_OFF 0x0Cu

#define AK_ESC_DMA_CCR_EN (1u << 0)
#define AK_ESC_DMA_CCR_TCIE (1u << 1)
#define AK_ESC_DMA_CCR_DIR (1u << 4)
#define AK_ESC_DMA_CCR_CIRC (1u << 5)
#define AK_ESC_DMA_CCR_MINC (1u << 7)
#define AK_ESC_DMA_CCR_PSIZE_16 (0x1u << 8)
#define AK_ESC_DMA_CCR_MSIZE_16 (0x1u << 10)
#define AK_ESC_DMA_CCR_PL_HIGH (0x2u << 12)
#define AK_ESC_DMA_CCR_PL_VHIGH (0x3u << 12)

#define AK_ESC_DMA_FLAG_SHIFT(ch) (4u * (ch))
#define AK_ESC_DMA_FLAG_ALL(ch) (0xFu << AK_ESC_DMA_FLAG_SHIFT(ch))
#define AK_ESC_DMA_FLAG_TC(ch) (0x2u << AK_ESC_DMA_FLAG_SHIFT(ch))
#define AK_ESC_DMA_FLAG_HT(ch) (0x4u << AK_ESC_DMA_FLAG_SHIFT(ch))
#define AK_ESC_DMA_FLAG_TE(ch) (0x8u << AK_ESC_DMA_FLAG_SHIFT(ch))

#define AK_ESC_DMAMUX_CCR_ADDR(ch) (AK_ESC_DMAMUX1_BASE + 0x04u * (ch))
#define AK_ESC_DMAMUX_REQ_ID_Msk 0x7Fu

#ifdef AK_ESC_PORT_TARGET_G431
/* RM0440 DMAMUX1 input request assignments. */
#define AK_ESC_G431_DMAMUX_REQ_ADC1 5u
#define AK_ESC_G431_DMAMUX_REQ_TIM3_CH1 61u
#define AK_ESC_G431_DMAMUX_REQ_TIM3_UP 65u
#endif

#endif /* AK_ESC_STM32_REGS_H */
