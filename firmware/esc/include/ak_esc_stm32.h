/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_STM32_H
#define AK_ESC_STM32_H

#include <stdint.h>

#include "ak_esc_dshot.h"
#include "ak_esc_hal.h"
#include "ak_esc_mailbox.h"
#include "ak_esc_port.h"
#include "ak_esc_stm32_regs.h"

/*
 * Freestanding, CMSIS-free register-level HAL scaffolding for STM32G431
 * (RM0440) and STM32G071 (RM0444):
 * - TIM1 complementary 3-phase PWM with hardware deadtime, BKIN/BKIN2 MOE
 *   shutdown (AOE=0, OSSI=1, OSSR=1), OC4 TRGO2 ADC trigger, OC5 COMP blanking.
 * - COMP BEMF input muxing, blanking preservation, and crossing polarity.
 * - TIM2 1 MHz timebase and one-shot compare timer.
 * - ADC1 external hardware trigger from TIM1_TRGO2 with circular DMA wiring.
 * - TIM3 + DMA1 + DMAMUX1 DShot input capture (16-bit unwrapped to u32) wired
 *   into ak_esc_mailbox_t and 21-level bidirectional reply output.
 *
 * No heap allocation and no vendor/CMSIS dependencies. Board pinouts, analog
 * front-end wiring, and clock-tree PLL setup belong to a board layer.
 */

typedef struct {
    uint32_t dshot_timer_hz;    /* TIM3 capture/reply tick rate (>= 8 MHz) */
    uint16_t pwm_blank_ticks;   /* TIM1 CCR5 blanking pulse (< ARR) */
    uint16_t adc_trigger_ticks; /* TIM1 CCR4 on-time trigger (1..ARR-1) */
    uint8_t dma_ch_dshot;       /* 0-indexed DMA1 channel for TIM3 */
    uint8_t dma_ch_adc;         /* 0-indexed DMA1 channel for ADC1 */
    uint8_t dmamux_req_dshot_rx;/* DMAMUX1 req ID for TIM3_CH1 capture */
    uint8_t dmamux_req_dshot_tx;/* DMAMUX1 req ID for TIM3_UP reply burst */
    uint8_t dmamux_req_adc;     /* DMAMUX1 req ID for ADC1 regular DMA */
    uint8_t bkin_active_high;   /* 1 => BKP=1, 0 => BKP=0 */
    uint8_t bkin2_active_high;  /* 1 => BK2P=1, 0 => BK2P=0 */
    uint8_t bkin_filter;        /* 0..15 digital filter for BKIN/BKIN2 */
    uint8_t comp_inm_sel;       /* COMPx_CSR.INMSEL (virtual neutral) */
    uint8_t comp_inp_sel[AK_ESC_PHASES]; /* COMPx_CSR.INPSEL per phase A/B/C */
    uint8_t comp_idx[AK_ESC_PHASES];     /* COMP instance index per phase */
    uint8_t comp_blank_sel;     /* COMPx_CSR.BLANKSEL (TIM1_OC5) */
    uint8_t ic_filter;          /* TIM3 IC1F digital filter (0..15) */
} ak_esc_stm32_hw_cfg_t;

typedef struct {
    ak_esc_stm32_hw_cfg_t hw;
    const ak_esc_port_profile_t *profile;
    ak_esc_mailbox_t *mbox;
    uint16_t dshot_cap16[AK_ESC_DSHOT_EDGES];
    uint16_t dshot_reply_arr[AK_ESC_REPLY_BITS + 2u];
    uint16_t arr;
    uint8_t active_comp;
    uint8_t active_phase;
    uint8_t active_rising;
    uint8_t dshot_tx_active;
    uint8_t hw_fault_latched;
    uint8_t initialized;
} ak_esc_stm32_t;

/* Populate safe default peripheral configuration for the selected target. */
void ak_esc_stm32_default_hw_cfg(ak_esc_stm32_hw_cfg_t *hw);

/* Configure TIM1/TIM2/TIM3/COMP/ADC/DMA1/DMAMUX1 in safe off-state and fill
 * `hal_out`. Returns 0 on success or -1 if inputs fail contract checks. */
int ak_esc_stm32_init(ak_esc_stm32_t *drv, ak_esc_mailbox_t *mbox,
                      const ak_esc_stm32_hw_cfg_t *hw, ak_esc_hal_t *hal_out);

/* ak_esc_hal_t callbacks (also directly callable for bring-up/testing). */
void ak_esc_stm32_set_bridge(void *ctx, const ak_esc_bridge_t *bridge);
void ak_esc_stm32_bemf_select(void *ctx, unsigned phase, int rising);
void ak_esc_stm32_timer_start(void *ctx, uint32_t delay_us);
void ak_esc_stm32_dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz);

/* Priority-0 TIM1 break ISR: forces MOE=0/AOE=0/CCER=0, latches driver fault,
 * clears BIF/B2IF, and notifies mailbox without touching ak_esc_t. */
void ak_esc_stm32_on_tim1_brk_isr(ak_esc_stm32_t *drv);

/* Release the driver-level hardware fault latch only once `esc` has cleared
 * its latched fault and TIM1 break status bits are clear. Returns 0 or -1. */
int ak_esc_stm32_clear_hw_fault(ak_esc_stm32_t *drv, const ak_esc_t *esc);

/* DShot-domain DMA1 TC ISR for TIM3 capture/reply. Returns decoded rate
 * (150/300/600) on a valid RX frame, or 0 on reply completion / rejection. */
unsigned ak_esc_stm32_on_dshot_dma_isr(ak_esc_stm32_t *drv, uint32_t now_us);

/* Read latest ADC1 data register sample and acknowledge EOC/EOS flags. */
uint16_t ak_esc_stm32_adc_read_and_ack(ak_esc_stm32_t *drv);

#endif /* AK_ESC_STM32_H */
