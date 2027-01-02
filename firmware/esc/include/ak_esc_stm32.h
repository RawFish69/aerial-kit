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
 *   shutdown (AOE=0, OSSI=1, OSSR=1), CCPC/COMG synchronized commutation,
 *   OC4 TRGO2 ADC trigger, OC5 COMP blanking, and BRK/UP/COM ISRs.
 * - COMP BEMF input muxing, blanking preservation, crossing polarity, and
 *   zero-cross ISR with polarity de-inversion.
 * - TIM2 1 MHz timebase, CCR1 one-shot commutation, and CCR2 one-shot blanking.
 * - ADC1 external hardware trigger from TIM1_TRGO2 with circular DMA wiring
 *   into fixed-point ak_esc_sense_t conversion.
 * - TIM3 + DMA1 + DMAMUX1 DShot input capture (16-bit unwrapped to u32) wired
 *   into ak_esc_mailbox_t and 21-level bidirectional reply output.
 *
 * NVIC priority-domain separation:
 * - Fault (prio 0): ak_esc_stm32_on_tim1_brk_isr() never touches ak_esc_t.
 * - Fast  (prio 1): TIM1 UP/COM, COMP, TIM2, ADC1 DMA share non-preempting
 *   ownership of ak_esc_t.
 * - DShot (prio 2): ak_esc_stm32_on_dshot_dma_isr() touches only TIM3, its
 *   DMA1/DMAMUX1 channel, and lock-free SPSC ak_esc_mailbox_t.
 *
 * No heap allocation and no vendor/CMSIS dependencies. Board pinouts, analog
 * front-end wiring, and clock-tree PLL setup belong to a board layer.
 */

#define AK_ESC_ADC_CHANNELS 3u /* [0]=Vbus, [1]=Iphase, [2]=Temp */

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
    /* Fixed-point linear scaling for ADC1 DMA slots [0]=Vbus,[1]=I,[2]=Temp. */
    uint32_t adc_vbus_mv_q10;   /* bus_mv = (raw12 * q10) >> 10 */
    int32_t adc_curr_ma_q8;     /* phase_ma = (raw12 - zero) * q8 / 256 */
    uint16_t adc_curr_zero_raw; /* 0..4095 zero-current ADC code */
    uint16_t adc_temp_zero_raw; /* 0..4095 reference-temperature ADC code */
    int16_t adc_temp_offset_c;  /* temperature (C) at adc_temp_zero_raw */
    int16_t adc_temp_c_q8;      /* delta C = (raw12 - zero) * q8 / 256 */
} ak_esc_stm32_hw_cfg_t;

typedef struct {
    ak_esc_stm32_hw_cfg_t hw;
    const ak_esc_port_profile_t *profile;
    ak_esc_mailbox_t *mbox;
    ak_esc_t *esc; /* owned strictly by Fast-domain ISRs */
    uint16_t dshot_cap16[AK_ESC_DSHOT_EDGES];
    uint16_t dshot_reply_arr[AK_ESC_REPLY_BITS + 2u];
    uint16_t adc_buf[AK_ESC_ADC_CHANNELS];
    uint16_t arr;
    uint16_t dshot_psc;
    uint16_t dshot_reply_ticks[3]; /* cached bit ticks for 150/300/600 */
    uint16_t ticks_per_ms;
    uint16_t tick_div;
    uint8_t active_comp;
    uint8_t active_phase;
    uint8_t active_rising;
    uint8_t bemf_blanked;
    uint8_t dshot_tx_active;
    volatile uint8_t hw_fault_latched;
    uint8_t initialized;
    uint8_t last_leg[AK_ESC_PHASES];
    uint8_t last_pwm_mode;
    /* Diagnostic counters (written in their owning IRQ domain). */
    volatile uint32_t tim1_brk_count;
    uint32_t tim1_up_count;
    uint32_t tim1_com_count;
    uint32_t comp_isr_count;
    uint32_t tim2_comm_count;
    uint32_t tim2_blank_count;
    uint32_t adc_isr_count;
    uint32_t adc_dma_err_count;
    uint32_t dshot_dma_err_count;
} ak_esc_stm32_t;

/* Populate safe default peripheral configuration for the selected target. */
void ak_esc_stm32_default_hw_cfg(ak_esc_stm32_hw_cfg_t *hw);

/* Configure TIM1/TIM2/TIM3/COMP/ADC/DMA1/DMAMUX1 in safe off-state and fill
 * `hal_out`. Returns 0 on success or -1 if inputs fail contract checks. */
int ak_esc_stm32_init(ak_esc_stm32_t *drv, ak_esc_mailbox_t *mbox,
                      const ak_esc_stm32_hw_cfg_t *hw, ak_esc_hal_t *hal_out);

/* Bind the Fast-domain ak_esc_t instance for closed-loop ISR entrypoints.
 * Must be called before enabling Fast-domain IRQs. Returns 0 or -1. */
int ak_esc_stm32_bind_esc(ak_esc_stm32_t *drv, ak_esc_t *esc);

/* Read the free-running 1 MHz TIM2 microsecond timebase. */
uint32_t ak_esc_stm32_now_us(void);

/* ak_esc_hal_t callbacks (also directly callable for bring-up/testing). */
void ak_esc_stm32_set_bridge(void *ctx, const ak_esc_bridge_t *bridge);
void ak_esc_stm32_bemf_select(void *ctx, unsigned phase, int rising);
void ak_esc_stm32_timer_start(void *ctx, uint32_t delay_us);
void ak_esc_stm32_dshot_reply(void *ctx, uint32_t levels, uint32_t bit_hz);

/* Priority-0 TIM1 break ISR: forces MOE=0/AOE=0/CCER=0, latches driver fault,
 * clears BIF/B2IF, and notifies mailbox without touching ak_esc_t. */
void ak_esc_stm32_on_tim1_brk_isr(ak_esc_stm32_t *drv);

/* Fast-domain (prio 1) TIM1 update ISR: clears UIF and drives the 1 kHz
 * mailbox drain + ak_esc_tick() every ticks_per_ms PWM cycles. */
void ak_esc_stm32_on_tim1_up_isr(ak_esc_stm32_t *drv);

/* Fast-domain (prio 1) TIM1 commutation ISR: clears COMIF, enforces safe-off
 * on latched/active break fault, and arms TIM2 post-commutation blanking. */
void ak_esc_stm32_on_tim1_com_isr(ak_esc_stm32_t *drv);

/* Fast-domain (prio 1) COMP BEMF zero-cross ISR: reads COMPx_CSR.VALUE,
 * corrects for POLARITY inversion, skips blanked windows, calls on_bemf(). */
void ak_esc_stm32_on_comp_isr(ak_esc_stm32_t *drv);

/* Fast-domain (prio 1) TIM2 compare ISR: CCR1 runs one-shot commutation /
 * crossing timeout; CCR2 ends post-commutation blanking and re-enables COMP. */
void ak_esc_stm32_on_tim2_isr(ak_esc_stm32_t *drv);

/* Fast-domain (prio 1) ADC1 DMA1 TC ISR: converts adc_buf[0..2] to integer
 * ak_esc_sense_t and feeds ak_esc_on_sense(). Returns 1 if delivered, else 0. */
unsigned ak_esc_stm32_on_adc_dma_isr(ak_esc_stm32_t *drv);

/* Release the driver-level hardware fault latch only once `esc` has cleared
 * its latched fault and TIM1 break status bits are clear. Returns 0 or -1. */
int ak_esc_stm32_clear_hw_fault(ak_esc_stm32_t *drv, const ak_esc_t *esc);

/* DShot-domain (prio 2) DMA1 TC ISR for TIM3 capture/reply. Returns decoded
 * rate (150/300/600) on a valid RX frame, or 0 on reply done / rejection. */
unsigned ak_esc_stm32_on_dshot_dma_isr(ak_esc_stm32_t *drv, uint32_t now_us);

/* Read latest ADC1 data register sample and acknowledge EOC/EOS flags. */
uint16_t ak_esc_stm32_adc_read_and_ack(ak_esc_stm32_t *drv);

#endif /* AK_ESC_STM32_H */
