/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_STM32_BOOT_H
#define AK_ESC_STM32_BOOT_H

#include <stdint.h>

#include "ak_esc_port.h"
#include "ak_esc_stm32.h"
#include "ak_esc_stm32_regs.h"

/*
 * Freestanding, CMSIS-free RCC / GPIO / NVIC / vector-table bring-up and
 * reset-safe power-stage startup module for STM32G431 (RM0440) and STM32G071
 * (RM0444).
 *
 * Safety invariants enforced by construction:
 * 1. All 6 complementary FET drive pins are forced output-LOW with internal
 *    pull-down BEFORE TIM1's clock is enabled or the PLL is locked.
 * 2. Both TIM1 BKIN and BKIN2 inputs are routed and enabled (with OSSI=1,
 *    OSSR=1, MOE=0, AOE=0) before FET pins may switch to TIM1 alternate
 *    function; AOE is never set anywhere.
 * 3. NVIC priority hierarchy strictly matches ak_esc_port_g431.h /
 *    ak_esc_port_g071.h:
 *      TIM1 BRK (highest) > commutation/sense (fast) > TIM3/DMA DShot (lowest)
 *    On STM32G071, TIM1_BRK_UP_TRG_COM shares IRQ 13, so IRQ 13 sits at
 *    priority 0 and defers UP/COM servicing to priority-1 TIM6_DAC_LPTIM1
 *    (IRQ 17) via NVIC_ISPR to keep ak_esc_t strictly single-threaded.
 *
 * Note: default pin assignments are illustrative bring-up placeholders for
 * host verification and standalone ELF linking; no board schematic or PCB
 * pinout is fixed in this repository.
 */

/* --- ARM Cortex-M core SCB / NVIC registers (32-bit word accesses) ------- */

#define AK_ESC_SCB_VTOR_ADDR 0xE000ED08u
#define AK_ESC_SCB_AIRCR_ADDR 0xE000ED0Cu
#define AK_ESC_SCB_AIRCR_VECTKEY 0x05FA0000u
#define AK_ESC_SCB_AIRCR_PRIGROUP_Pos 8u
#define AK_ESC_SCB_AIRCR_PRIGROUP_Msk (0x7u << AK_ESC_SCB_AIRCR_PRIGROUP_Pos)

#define AK_ESC_NVIC_ISER_ADDR(idx) (0xE000E100u + 4u * (idx))
#define AK_ESC_NVIC_ICER_ADDR(idx) (0xE000E180u + 4u * (idx))
#define AK_ESC_NVIC_ISPR_ADDR(idx) (0xE000E200u + 4u * (idx))
#define AK_ESC_NVIC_ICPR_ADDR(idx) (0xE000E280u + 4u * (idx))
#define AK_ESC_NVIC_IPR_ADDR(word) (0xE000E400u + 4u * (word))

/* --- FLASH / PWR / RCC / GPIO base addresses & offsets ------------------- */

#define AK_ESC_FLASH_REG_BASE 0x40022000u
#define AK_ESC_FLASH_ACR_OFF 0x00u
#define AK_ESC_FLASH_ACR_LATENCY_Msk 0x7u
#define AK_ESC_FLASH_ACR_PRFTEN (1u << 8)
#define AK_ESC_FLASH_ACR_ICEN (1u << 9)
#define AK_ESC_FLASH_ACR_DCEN (1u << 10)

#define AK_ESC_PWR_BASE 0x40007000u
#define AK_ESC_PWR_CR1_OFF 0x00u
#define AK_ESC_PWR_CR1_VOS_Pos 9u
#define AK_ESC_PWR_CR1_VOS_Msk (0x3u << AK_ESC_PWR_CR1_VOS_Pos)
#define AK_ESC_PWR_CR1_VOS_RANGE1 (0x1u << AK_ESC_PWR_CR1_VOS_Pos)
#define AK_ESC_PWR_SR2_OFF 0x14u
#define AK_ESC_PWR_SR2_VOSF (1u << 10)
#define AK_ESC_PWR_CR5_OFF 0x80u
#define AK_ESC_PWR_CR5_R1MODE (1u << 8)

#define AK_ESC_RCC_BASE 0x40021000u
#define AK_ESC_RCC_CR_OFF 0x00u
#define AK_ESC_RCC_PLLCFGR_OFF 0x0Cu
#define AK_ESC_RCC_CFGR_OFF 0x08u

#define AK_ESC_RCC_CR_HSION (1u << 8)
#define AK_ESC_RCC_CR_HSIRDY (1u << 10)
#define AK_ESC_RCC_CR_PLLON (1u << 24)
#define AK_ESC_RCC_CR_PLLRDY (1u << 25)

#define AK_ESC_RCC_PLLCFGR_PLLSRC_HSI 0x2u
#define AK_ESC_RCC_PLLCFGR_PLLSRC_Msk 0x3u
#define AK_ESC_RCC_PLLCFGR_PLLM_Pos 4u
#define AK_ESC_RCC_PLLCFGR_PLLN_Pos 8u

/* GPIO register offsets (shared across RM0440 and RM0444). */
#define AK_ESC_GPIO_STRIDE 0x400u
#define AK_ESC_GPIO_PORT_BASE(port)                                            \
    (AK_ESC_GPIOA_BASE + (uint32_t)(port) * AK_ESC_GPIO_STRIDE)
#define AK_ESC_GPIO_MODER_OFF 0x00u
#define AK_ESC_GPIO_OTYPER_OFF 0x04u
#define AK_ESC_GPIO_OSPEEDR_OFF 0x08u
#define AK_ESC_GPIO_PUPDR_OFF 0x0Cu
#define AK_ESC_GPIO_ODR_OFF 0x14u
#define AK_ESC_GPIO_BSRR_OFF 0x18u
#define AK_ESC_GPIO_AFRL_OFF 0x20u
#define AK_ESC_GPIO_AFRH_OFF 0x24u

#define AK_ESC_GPIO_MODE_OUTPUT 1u
#define AK_ESC_GPIO_MODE_AF 2u
#define AK_ESC_GPIO_SPEED_HIGH 2u
#define AK_ESC_GPIO_PULL_UP 1u
#define AK_ESC_GPIO_PULL_DOWN 2u

#define AK_ESC_GPIO_PORT_A 0u
#define AK_ESC_GPIO_PORT_B 1u
#define AK_ESC_GPIO_PORT_C 2u
#define AK_ESC_GPIO_PORT_COUNT 3u /* A, B, C cover standard ESC packages */

#define AK_ESC_FET_PIN_COUNT 6u /* UH, UL, VH, VL, WH, WL */

/* --- Target-specific RCC, GPIO, clock tree, and NVIC maps ---------------- */

#ifdef AK_ESC_PORT_TARGET_G431

#define AK_ESC_GPIOA_BASE 0x48000000u
#define AK_ESC_FLASH_WAIT_STATES 4u /* 170 MHz, Range 1 Boost (RM0440) */

#define AK_ESC_RCC_AHB1ENR_OFF 0x48u
#define AK_ESC_RCC_AHB2ENR_OFF 0x4Cu
#define AK_ESC_RCC_APB1ENR1_OFF 0x58u
#define AK_ESC_RCC_APB2ENR_OFF 0x60u

#define AK_ESC_RCC_AHB1ENR_DMA1EN (1u << 0)
#define AK_ESC_RCC_AHB1ENR_DMAMUX1EN (1u << 2)
#define AK_ESC_RCC_AHB2ENR_GPIOAEN (1u << 0)
#define AK_ESC_RCC_AHB2ENR_ADC12EN (1u << 13)
#define AK_ESC_RCC_APB1ENR1_TIM2EN (1u << 0)
#define AK_ESC_RCC_APB1ENR1_TIM3EN (1u << 1)
#define AK_ESC_RCC_APB1ENR1_TIM6EN (1u << 4)
#define AK_ESC_RCC_APB1ENR1_PWREN (1u << 28)
#define AK_ESC_RCC_APB2ENR_SYSCFGEN (1u << 0)
#define AK_ESC_RCC_APB2ENR_TIM1EN (1u << 11)

/* RM0440 HSI16 -> 170 MHz: 16 / 4 * 85 / 2 = 170 MHz (VCO = 340 MHz). */
#define AK_ESC_PLL_M_DIV 4u
#define AK_ESC_PLL_N_MUL 85u
#define AK_ESC_PLL_R_DIV 2u
#define AK_ESC_RCC_PLLCFGR_PLLM_Msk (0xFu << AK_ESC_RCC_PLLCFGR_PLLM_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLN_Msk (0x7Fu << AK_ESC_RCC_PLLCFGR_PLLN_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLREN (1u << 24)
#define AK_ESC_RCC_PLLCFGR_PLLR_Pos 25u
#define AK_ESC_RCC_PLLCFGR_PLLR_Msk (0x3u << AK_ESC_RCC_PLLCFGR_PLLR_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLR_ENC 0u /* 00 => /2 */

#define AK_ESC_RCC_CFGR_SW_Msk 0x3u
#define AK_ESC_RCC_CFGR_SW_PLL 0x3u
#define AK_ESC_RCC_CFGR_SWS_Pos 2u
#define AK_ESC_RCC_CFGR_SWS_Msk (0x3u << AK_ESC_RCC_CFGR_SWS_Pos)
#define AK_ESC_RCC_CFGR_SWS_PLL (0x3u << AK_ESC_RCC_CFGR_SWS_Pos)

/* RM0440 NVIC IRQ numbers. */
#define AK_ESC_IRQ_DMA1_CH1 11u
#define AK_ESC_IRQ_ADC1_2 18u
#define AK_ESC_IRQ_TIM1_BRK 24u /* TIM1_BRK_TIM15 */
#define AK_ESC_IRQ_TIM1_UP 25u  /* TIM1_UP_TIM16 */
#define AK_ESC_IRQ_TIM1_COM 26u /* TIM1_TRG_COM_TIM17 */
#define AK_ESC_IRQ_TIM2 28u
#define AK_ESC_IRQ_TIM3 29u
#define AK_ESC_IRQ_TIM6 54u /* TIM6_DAC */
#define AK_ESC_IRQ_COMP 64u /* COMP1_2_3 */
#define AK_ESC_NVIC_EXT_IRQS 102u
#define AK_ESC_NVIC_ISER_WORDS 4u

#else /* AK_ESC_PORT_TARGET_G071 */

#define AK_ESC_GPIOA_BASE 0x50000000u
#define AK_ESC_FLASH_WAIT_STATES 2u /* 64 MHz, Range 1 (RM0444) */

#define AK_ESC_RCC_IOPENR_OFF 0x34u
#define AK_ESC_RCC_AHBENR_OFF 0x38u
#define AK_ESC_RCC_APBENR1_OFF 0x3Cu
#define AK_ESC_RCC_APBENR2_OFF 0x40u

#define AK_ESC_RCC_IOPENR_GPIOAEN (1u << 0)
#define AK_ESC_RCC_AHBENR_DMA1EN (1u << 0)
#define AK_ESC_RCC_APBENR1_TIM2EN (1u << 0)
#define AK_ESC_RCC_APBENR1_TIM3EN (1u << 1)
#define AK_ESC_RCC_APBENR1_TIM6EN (1u << 4)
#define AK_ESC_RCC_APBENR1_PWREN (1u << 28)
#define AK_ESC_RCC_APBENR2_SYSCFGEN (1u << 0)
#define AK_ESC_RCC_APBENR2_TIM1EN (1u << 11)
#define AK_ESC_RCC_APBENR2_ADCEN (1u << 20)

/* RM0444 HSI16 -> 64 MHz: 16 / 1 * 8 / 2 = 64 MHz (VCO = 128 MHz). */
#define AK_ESC_PLL_M_DIV 1u
#define AK_ESC_PLL_N_MUL 8u
#define AK_ESC_PLL_R_DIV 2u
#define AK_ESC_RCC_PLLCFGR_PLLM_Msk (0x7u << AK_ESC_RCC_PLLCFGR_PLLM_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLN_Msk (0x7Fu << AK_ESC_RCC_PLLCFGR_PLLN_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLREN (1u << 28)
#define AK_ESC_RCC_PLLCFGR_PLLR_Pos 29u
#define AK_ESC_RCC_PLLCFGR_PLLR_Msk (0x7u << AK_ESC_RCC_PLLCFGR_PLLR_Pos)
#define AK_ESC_RCC_PLLCFGR_PLLR_ENC 1u /* 001 => /2 */

#define AK_ESC_RCC_CFGR_SW_Msk 0x7u
#define AK_ESC_RCC_CFGR_SW_PLL 0x2u /* PLLRCLK */
#define AK_ESC_RCC_CFGR_SWS_Pos 3u
#define AK_ESC_RCC_CFGR_SWS_Msk (0x7u << AK_ESC_RCC_CFGR_SWS_Pos)
#define AK_ESC_RCC_CFGR_SWS_PLL (0x2u << AK_ESC_RCC_CFGR_SWS_Pos)

/* RM0444 NVIC IRQ numbers. */
#define AK_ESC_IRQ_DMA1_CH1 9u
#define AK_ESC_IRQ_DMA1_CH2_3 10u
#define AK_ESC_IRQ_DMA1_CH4_7 11u /* DMA1_Ch4_7_DMAMUX1_OVR */
#define AK_ESC_IRQ_ADC1_COMP 12u
#define AK_ESC_IRQ_TIM1_BRK_UP_COM 13u
#define AK_ESC_IRQ_TIM1_CC 14u
#define AK_ESC_IRQ_TIM2 15u
#define AK_ESC_IRQ_TIM3 16u
#define AK_ESC_IRQ_TIM6 17u /* TIM6_DAC_LPTIM1 */
#define AK_ESC_NVIC_EXT_IRQS 32u
#define AK_ESC_NVIC_ISER_WORDS 1u

#endif

#define AK_ESC_BOOT_DEFAULT_TIMEOUT 1000000u

typedef struct {
    uint8_t port; /* 0=A, 1=B, 2=C */
    uint8_t pin;  /* 0..15 */
    uint8_t af;   /* 0..15 */
} ak_esc_stm32_boot_pin_t;

typedef struct {
    ak_esc_stm32_boot_pin_t fet_pin[AK_ESC_FET_PIN_COUNT]; /* UH,UL,VH,VL,WH,WL */
    ak_esc_stm32_boot_pin_t bkin_pin;
    ak_esc_stm32_boot_pin_t bkin2_pin;
    uint8_t bkin_active_high;
    uint8_t bkin2_active_high;
    uint8_t bkin_filter; /* 0..15 */
    uint8_t dma_ch_dshot;
    uint8_t dma_ch_adc;
} ak_esc_stm32_boot_cfg_t;

/* Populate an illustrative, contract-valid bring-up configuration. */
void ak_esc_stm32_boot_default_cfg(ak_esc_stm32_boot_cfg_t *cfg);

/* Validate pin uniqueness, bounds, and non-overlapping DMA IRQ assignments. */
int ak_esc_stm32_boot_cfg_valid(const ak_esc_stm32_boot_cfg_t *cfg);

/* Map a 0-indexed DMA1 channel to its target NVIC IRQ number. */
uint32_t ak_esc_stm32_boot_dma_irq(uint8_t dma_ch);

/* Encode preemption/sub priorities into an 8-bit NVIC IPR field matching the
 * target profile (G431: PRIGROUP=5, 2:2 in [7:4]; G071: 2-bit in [7:6]). */
uint8_t ak_esc_stm32_nvic_encode_prio(uint8_t preempt_prio, uint8_t sub_prio);

/* 32-bit word-aligned NVIC register helpers (safe on Cortex-M0+ and M4). */
void ak_esc_stm32_nvic_set_prio(uint32_t irqn, uint8_t preempt_prio,
                                uint8_t sub_prio);
void ak_esc_stm32_nvic_enable_irq(uint32_t irqn);
void ak_esc_stm32_nvic_disable_irq(uint32_t irqn);
void ak_esc_stm32_nvic_pend_irq(uint32_t irqn);

/* Force all 6 FET pins output-LOW + pull-down BEFORE TIM1 clock enable, route
 * BKIN/BKIN2 with fail-safe pull bias, enable peripheral clocks, and force
 * TIM1 safe off-state (BKE=1, BK2E=1, OSSI=1, OSSR=1, MOE=0, AOE=0). */
int ak_esc_stm32_boot_gpio_safe_init(const ak_esc_stm32_boot_cfg_t *cfg);

/* Configure PWR voltage scaling, Flash wait states/caches, HSI16, and PLL
 * (170 MHz on G431, 64 MHz on G071). Returns -1 on poll timeout. */
int ak_esc_stm32_boot_clocks_init(uint32_t timeout_iters);

/* Set VTOR, AIRCR.PRIGROUP (G431 only), and strict NVIC priorities/enables. */
int ak_esc_stm32_boot_nvic_init(const ak_esc_stm32_boot_cfg_t *cfg,
                                uint32_t vtor_addr);

/* Ordered full bring-up: safe GPIO -> clocks -> TIM1 safe-off -> NVIC.
 * Leaves FET pins in GPIO output-LOW pulled-down state until
 * ak_esc_stm32_boot_pwm_pins_enable_af() verifies TIM1 safety bits. */
int ak_esc_stm32_boot_init(const ak_esc_stm32_boot_cfg_t *cfg,
                           uint32_t vtor_addr, uint32_t timeout_iters);

/* Switch the 6 FET pins to TIM1 AF only after verifying BKE=1, BK2E=1,
 * OSSI=1, OSSR=1, AOE=0, MOE=0, and TIM1_CCER=0. Returns 0 or -1. */
int ak_esc_stm32_boot_pwm_pins_enable_af(const ak_esc_stm32_boot_cfg_t *cfg);

/* Bind the driver instance used by vector-table ISR dispatchers. */
void ak_esc_stm32_boot_bind(ak_esc_stm32_t *drv);

#ifdef AK_ESC_PORT_TARGET_G071
/* Priority-0 TIM1_BRK_UP_TRG_COM dispatcher: services BIF/B2IF directly and
 * defers UIF/COMIF to priority-1 TIM6_DAC_LPTIM1 via NVIC_ISPR so ak_esc_t is
 * never preempted across priorities. */
void ak_esc_stm32_boot_g071_tim1_irq_dispatch(void);

/* Priority-1 deferred TIM1 UP/COM runner called from TIM6_DAC_LPTIM1 IRQ. */
void ak_esc_stm32_boot_g071_run_deferred_tim1(void);
#endif

#ifndef AK_ESC_HOST_REG_MOCK
void Reset_Handler(void);
void Default_Handler(void);
int ak_esc_boot_main(void);
#endif

#endif /* AK_ESC_STM32_BOOT_H */
