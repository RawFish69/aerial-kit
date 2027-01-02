/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ak_esc_stm32_boot.h"

#include <stddef.h>

#ifdef AK_ESC_PORT_TARGET_G431
#include "ak_esc_port_g431.h"
#define AK_ESC_BOOT_SYSCLK_HZ AK_ESC_G431_SYSCLK_HZ
#define AK_ESC_BOOT_TARGET AK_ESC_TARGET_STM32G431
#define AK_ESC_BOOT_FAULT_PRIO AK_ESC_G431_FAULT_PRIO
#define AK_ESC_BOOT_FAST_PRIO AK_ESC_G431_FAST_PRIO
#define AK_ESC_BOOT_DSHOT_PRIO AK_ESC_G431_DSHOT_PRIO
#define AK_ESC_BOOT_SUB_COMM AK_ESC_G431_SUB_COMM
#define AK_ESC_BOOT_SUB_SENSE AK_ESC_G431_SUB_SENSE
#define AK_ESC_BOOT_SUB_TICK AK_ESC_G431_SUB_TICK
#else
#include "ak_esc_port_g071.h"
#define AK_ESC_BOOT_SYSCLK_HZ AK_ESC_G071_SYSCLK_HZ
#define AK_ESC_BOOT_TARGET AK_ESC_TARGET_STM32G071
#define AK_ESC_BOOT_FAULT_PRIO AK_ESC_G071_FAULT_PRIO
#define AK_ESC_BOOT_FAST_PRIO AK_ESC_G071_FAST_PRIO
#define AK_ESC_BOOT_DSHOT_PRIO AK_ESC_G071_DSHOT_PRIO
#define AK_ESC_BOOT_SUB_COMM 0u
#define AK_ESC_BOOT_SUB_SENSE 0u
#define AK_ESC_BOOT_SUB_TICK 0u
#endif

/* Compile-time verification that PLL math yields the profile's sysclk_hz. */
_Static_assert((16000000u / AK_ESC_PLL_M_DIV) * AK_ESC_PLL_N_MUL /
                       AK_ESC_PLL_R_DIV ==
                   AK_ESC_BOOT_SYSCLK_HZ,
               "PLL parameters do not match declared SYSCLK");

static ak_esc_stm32_t *g_boot_drv;

#ifdef AK_ESC_PORT_TARGET_G071
static volatile uint8_t g_g071_tim1_deferred_mask;
#define AK_ESC_G071_DEFER_UP (1u << 0)
#define AK_ESC_G071_DEFER_COM (1u << 1)
#endif

static int pin_valid(const ak_esc_stm32_boot_pin_t *p)
{
    return p != NULL && p->port < AK_ESC_GPIO_PORT_COUNT && p->pin <= 15u &&
           p->af <= 15u;
}

static int pin_equal(const ak_esc_stm32_boot_pin_t *a,
                     const ak_esc_stm32_boot_pin_t *b)
{
    return a->port == b->port && a->pin == b->pin;
}

static void gpio_enable_port_clock(uint8_t port)
{
    const uint32_t bit = 1u << port;

#ifdef AK_ESC_PORT_TARGET_G431
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_AHB2ENR_OFF) |= bit;
#else
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_IOPENR_OFF) |= bit;
#endif
}

static void gpio_force_pin_safe_low(const ak_esc_stm32_boot_pin_t *p)
{
    const uint32_t base = AK_ESC_GPIO_PORT_BASE(p->port);
    const uint32_t shift2 = (uint32_t)p->pin * 2u;
    const uint32_t mask2 = 0x3u << shift2;
    const uint32_t mask1 = 1u << p->pin;
    uint32_t reg;

    /* Drive ODR LOW atomically via BSRR reset half before configuring output. */
    AK_ESC_REG32(base + AK_ESC_GPIO_BSRR_OFF) = 1u << (p->pin + 16u);

    reg = AK_ESC_REG32(base + AK_ESC_GPIO_OTYPER_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_OTYPER_OFF) = reg & ~mask1;

    reg = AK_ESC_REG32(base + AK_ESC_GPIO_OSPEEDR_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_OSPEEDR_OFF) =
        (reg & ~mask2) | (AK_ESC_GPIO_SPEED_HIGH << shift2);

    /* Internal pull-down keeps gate inputs off across tristate transitions. */
    reg = AK_ESC_REG32(base + AK_ESC_GPIO_PUPDR_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_PUPDR_OFF) =
        (reg & ~mask2) | (AK_ESC_GPIO_PULL_DOWN << shift2);

    /* Output mode (01) actively drives LOW. */
    reg = AK_ESC_REG32(base + AK_ESC_GPIO_MODER_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_MODER_OFF) =
        (reg & ~mask2) | (AK_ESC_GPIO_MODE_OUTPUT << shift2);
}

static void gpio_set_pin_af(const ak_esc_stm32_boot_pin_t *p, uint32_t pull_mode)
{
    const uint32_t base = AK_ESC_GPIO_PORT_BASE(p->port);
    const uint32_t shift2 = (uint32_t)p->pin * 2u;
    const uint32_t mask2 = 0x3u << shift2;
    const uint32_t afr_off =
        p->pin < 8u ? AK_ESC_GPIO_AFRL_OFF : AK_ESC_GPIO_AFRH_OFF;
    const uint32_t afr_shift = (uint32_t)(p->pin & 7u) * 4u;
    uint32_t reg;

    reg = AK_ESC_REG32(base + AK_ESC_GPIO_PUPDR_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_PUPDR_OFF) =
        (reg & ~mask2) | (pull_mode << shift2);

    reg = AK_ESC_REG32(base + afr_off);
    AK_ESC_REG32(base + afr_off) =
        (reg & ~(0xFu << afr_shift)) | ((uint32_t)p->af << afr_shift);

    reg = AK_ESC_REG32(base + AK_ESC_GPIO_MODER_OFF);
    AK_ESC_REG32(base + AK_ESC_GPIO_MODER_OFF) =
        (reg & ~mask2) | (AK_ESC_GPIO_MODE_AF << shift2);
}

static void enable_periph_clocks(void)
{
#ifdef AK_ESC_PORT_TARGET_G431
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_AHB1ENR_OFF) |=
        AK_ESC_RCC_AHB1ENR_DMA1EN | AK_ESC_RCC_AHB1ENR_DMAMUX1EN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_AHB2ENR_OFF) |=
        AK_ESC_RCC_AHB2ENR_ADC12EN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APB1ENR1_OFF) |=
        AK_ESC_RCC_APB1ENR1_TIM2EN | AK_ESC_RCC_APB1ENR1_TIM3EN |
        AK_ESC_RCC_APB1ENR1_TIM6EN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APB2ENR_OFF) |=
        AK_ESC_RCC_APB2ENR_SYSCFGEN | AK_ESC_RCC_APB2ENR_TIM1EN;
#else
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_AHBENR_OFF) |=
        AK_ESC_RCC_AHBENR_DMA1EN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APBENR1_OFF) |=
        AK_ESC_RCC_APBENR1_TIM2EN | AK_ESC_RCC_APBENR1_TIM3EN |
        AK_ESC_RCC_APBENR1_TIM6EN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APBENR2_OFF) |=
        AK_ESC_RCC_APBENR2_SYSCFGEN | AK_ESC_RCC_APBENR2_TIM1EN |
        AK_ESC_RCC_APBENR2_ADCEN;
#endif
}

static void tim1_boot_safe_off(const ak_esc_stm32_boot_cfg_t *cfg)
{
    const ak_esc_port_profile_t *prof = ak_esc_port_profile(AK_ESC_BOOT_TARGET);
    uint32_t bdtr =
        ((uint32_t)prof->pwm.dtg_reg & AK_ESC_TIM_BDTR_DTG_Msk) |
        AK_ESC_TIM_BDTR_OSSI | AK_ESC_TIM_BDTR_OSSR | AK_ESC_TIM_BDTR_BKE |
        AK_ESC_TIM_BDTR_BK2E |
        (((uint32_t)cfg->bkin_filter << AK_ESC_TIM_BDTR_BKF_Pos) &
         AK_ESC_TIM_BDTR_BKF_Msk) |
        (((uint32_t)cfg->bkin_filter << AK_ESC_TIM_BDTR_BK2F_Pos) &
         AK_ESC_TIM_BDTR_BK2F_Msk);

    if (cfg->bkin_active_high != 0u) {
        bdtr |= AK_ESC_TIM_BDTR_BKP;
    }
    if (cfg->bkin2_active_high != 0u) {
        bdtr |= AK_ESC_TIM_BDTR_BK2P;
    }
    /* MOE=0 and AOE=0: outputs cannot auto-enable on reset or break clear. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CR1_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) = bdtr;
}

static int poll_set(uint32_t addr, uint32_t mask, uint32_t timeout_iters)
{
    for (uint32_t i = 0u; i < timeout_iters; i++) {
        if ((AK_ESC_REG32(addr) & mask) != 0u) {
            return 0;
        }
    }
    return -1;
}

static int poll_clear(uint32_t addr, uint32_t mask, uint32_t timeout_iters)
{
    for (uint32_t i = 0u; i < timeout_iters; i++) {
        if ((AK_ESC_REG32(addr) & mask) == 0u) {
            return 0;
        }
    }
    return -1;
}

static int poll_eq(uint32_t addr, uint32_t mask, uint32_t expect,
                   uint32_t timeout_iters)
{
    for (uint32_t i = 0u; i < timeout_iters; i++) {
        if ((AK_ESC_REG32(addr) & mask) == expect) {
            return 0;
        }
    }
    return -1;
}

void ak_esc_stm32_boot_default_cfg(ak_esc_stm32_boot_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
#ifdef AK_ESC_PORT_TARGET_G431
    /* Illustrative TIM1 AF map (RM0440): PA8/9/10 CH1..3 (AF6),
     * PB13/14/15 CH1N..3N (AF6), PB12 BKIN (AF6), PA11 BKIN2 (AF12). */
    *cfg = (ak_esc_stm32_boot_cfg_t){
        .fet_pin =
            {
                {AK_ESC_GPIO_PORT_A, 8u, 6u},
                {AK_ESC_GPIO_PORT_B, 13u, 6u},
                {AK_ESC_GPIO_PORT_A, 9u, 6u},
                {AK_ESC_GPIO_PORT_B, 14u, 6u},
                {AK_ESC_GPIO_PORT_A, 10u, 6u},
                {AK_ESC_GPIO_PORT_B, 15u, 6u},
            },
        .bkin_pin = {AK_ESC_GPIO_PORT_B, 12u, 6u},
        .bkin2_pin = {AK_ESC_GPIO_PORT_A, 11u, 12u},
        .bkin_active_high = 1u,
        .bkin2_active_high = 1u,
        .bkin_filter = 4u,
        .dma_ch_dshot = 0u,
        .dma_ch_adc = 1u,
    };
#else
    /* Illustrative TIM1 AF map (RM0444): PA8/9/10 CH1..3 (AF2),
     * PB13/14/15 CH1N..3N (AF2), PB12 BKIN (AF2), PC13 BKIN2 (AF2). */
    *cfg = (ak_esc_stm32_boot_cfg_t){
        .fet_pin =
            {
                {AK_ESC_GPIO_PORT_A, 8u, 2u},
                {AK_ESC_GPIO_PORT_B, 13u, 2u},
                {AK_ESC_GPIO_PORT_A, 9u, 2u},
                {AK_ESC_GPIO_PORT_B, 14u, 2u},
                {AK_ESC_GPIO_PORT_A, 10u, 2u},
                {AK_ESC_GPIO_PORT_B, 15u, 2u},
            },
        .bkin_pin = {AK_ESC_GPIO_PORT_B, 12u, 2u},
        .bkin2_pin = {AK_ESC_GPIO_PORT_C, 13u, 2u},
        .bkin_active_high = 1u,
        .bkin2_active_high = 1u,
        .bkin_filter = 4u,
        .dma_ch_dshot = 0u,
        .dma_ch_adc = 1u,
    };
#endif
}

uint32_t ak_esc_stm32_boot_dma_irq(uint8_t dma_ch)
{
#ifdef AK_ESC_PORT_TARGET_G431
    return AK_ESC_IRQ_DMA1_CH1 + (uint32_t)dma_ch;
#else
    if (dma_ch == 0u) {
        return AK_ESC_IRQ_DMA1_CH1;
    }
    if (dma_ch <= 2u) {
        return AK_ESC_IRQ_DMA1_CH2_3;
    }
    return AK_ESC_IRQ_DMA1_CH4_7;
#endif
}

int ak_esc_stm32_boot_cfg_valid(const ak_esc_stm32_boot_cfg_t *cfg)
{
    if (cfg == NULL || cfg->bkin_filter > 15u) {
        return 0;
    }
    if (cfg->dma_ch_dshot >= AK_ESC_DMA1_CH_COUNT ||
        cfg->dma_ch_adc >= AK_ESC_DMA1_CH_COUNT ||
        cfg->dma_ch_dshot == cfg->dma_ch_adc) {
        return 0;
    }
    /* Shared NVIC DMA IRQ lines cannot hold distinct DShot vs Fast priorities. */
    if (ak_esc_stm32_boot_dma_irq(cfg->dma_ch_dshot) ==
        ak_esc_stm32_boot_dma_irq(cfg->dma_ch_adc)) {
        return 0;
    }
    if (!pin_valid(&cfg->bkin_pin) || !pin_valid(&cfg->bkin2_pin) ||
        pin_equal(&cfg->bkin_pin, &cfg->bkin2_pin)) {
        return 0;
    }
    for (unsigned i = 0u; i < AK_ESC_FET_PIN_COUNT; i++) {
        if (!pin_valid(&cfg->fet_pin[i]) ||
            pin_equal(&cfg->fet_pin[i], &cfg->bkin_pin) ||
            pin_equal(&cfg->fet_pin[i], &cfg->bkin2_pin)) {
            return 0;
        }
        for (unsigned j = i + 1u; j < AK_ESC_FET_PIN_COUNT; j++) {
            if (pin_equal(&cfg->fet_pin[i], &cfg->fet_pin[j])) {
                return 0;
            }
        }
    }
    return 1;
}

uint8_t ak_esc_stm32_nvic_encode_prio(uint8_t preempt_prio, uint8_t sub_prio)
{
#ifdef AK_ESC_PORT_TARGET_G431
    /* PRIGROUP=5: 2-bit preemption in [7:6], 2-bit subpriority in [5:4]. */
    return (uint8_t)(((preempt_prio & 0x3u) << 6) | ((sub_prio & 0x3u) << 4));
#else
    /* Cortex-M0+: 2-bit preemption in [7:6], no subpriority. */
    (void)sub_prio;
    return (uint8_t)((preempt_prio & 0x3u) << 6);
#endif
}

void ak_esc_stm32_nvic_set_prio(uint32_t irqn, uint8_t preempt_prio,
                                uint8_t sub_prio)
{
    const uint32_t word = irqn >> 2;
    const uint32_t shift = (irqn & 0x3u) * 8u;
    const uint32_t byte =
        (uint32_t)ak_esc_stm32_nvic_encode_prio(preempt_prio, sub_prio);
    const uint32_t addr = AK_ESC_NVIC_IPR_ADDR(word);
    uint32_t reg;

    if (irqn >= AK_ESC_NVIC_EXT_IRQS) {
        return;
    }
    /* Always use 32-bit word accesses (mandatory on Cortex-M0+). */
    reg = AK_ESC_REG32(addr);
    AK_ESC_REG32(addr) = (reg & ~(0xFFu << shift)) | (byte << shift);
}

void ak_esc_stm32_nvic_enable_irq(uint32_t irqn)
{
    if (irqn >= AK_ESC_NVIC_EXT_IRQS) {
        return;
    }
    AK_ESC_REG32(AK_ESC_NVIC_ISER_ADDR(irqn >> 5)) = 1u << (irqn & 31u);
}

void ak_esc_stm32_nvic_disable_irq(uint32_t irqn)
{
    if (irqn >= AK_ESC_NVIC_EXT_IRQS) {
        return;
    }
    AK_ESC_REG32(AK_ESC_NVIC_ICER_ADDR(irqn >> 5)) = 1u << (irqn & 31u);
}

void ak_esc_stm32_nvic_pend_irq(uint32_t irqn)
{
    if (irqn >= AK_ESC_NVIC_EXT_IRQS) {
        return;
    }
    AK_ESC_REG32(AK_ESC_NVIC_ISPR_ADDR(irqn >> 5)) = 1u << (irqn & 31u);
}

int ak_esc_stm32_boot_gpio_safe_init(const ak_esc_stm32_boot_cfg_t *cfg)
{
    uint32_t bkin_pull;
    uint32_t bkin2_pull;

    if (!ak_esc_stm32_boot_cfg_valid(cfg)) {
        return -1;
    }

    /* 1. Enable GPIO clocks first and force all 6 FET pins LOW + pull-down
     *    before TIM1's clock is enabled or any alternate function is muxed. */
    for (unsigned i = 0u; i < AK_ESC_FET_PIN_COUNT; i++) {
        gpio_enable_port_clock(cfg->fet_pin[i].port);
        gpio_force_pin_safe_low(&cfg->fet_pin[i]);
    }

    /* 2. Route BKIN and BKIN2 with fail-safe pull toward the asserted break
     *    polarity so an open/floating break trace trips safe-off. */
    gpio_enable_port_clock(cfg->bkin_pin.port);
    gpio_enable_port_clock(cfg->bkin2_pin.port);
    bkin_pull =
        cfg->bkin_active_high != 0u ? AK_ESC_GPIO_PULL_UP : AK_ESC_GPIO_PULL_DOWN;
    bkin2_pull = cfg->bkin2_active_high != 0u ? AK_ESC_GPIO_PULL_UP
                                              : AK_ESC_GPIO_PULL_DOWN;
    gpio_set_pin_af(&cfg->bkin_pin, bkin_pull);
    gpio_set_pin_af(&cfg->bkin2_pin, bkin2_pull);

    /* 3. Enable peripheral clocks and lock TIM1 into safe off-state with
     *    BKIN/BKIN2 active, OSSI=1, OSSR=1, MOE=0, and AOE=0. */
    enable_periph_clocks();
    tim1_boot_safe_off(cfg);
    return 0;
}

int ak_esc_stm32_boot_clocks_init(uint32_t timeout_iters)
{
    uint32_t acr;
    uint32_t pllcfgr;
    uint32_t cfgr;

    if (timeout_iters == 0u) {
        return -1;
    }

    /* 1. Enable PWR clock, select Range 1 (+ Boost mode on G431 >150 MHz). */
#ifdef AK_ESC_PORT_TARGET_G431
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APB1ENR1_OFF) |=
        AK_ESC_RCC_APB1ENR1_PWREN;
    {
        uint32_t cr1 = AK_ESC_REG32(AK_ESC_PWR_BASE + AK_ESC_PWR_CR1_OFF);
        AK_ESC_REG32(AK_ESC_PWR_BASE + AK_ESC_PWR_CR1_OFF) =
            (cr1 & ~AK_ESC_PWR_CR1_VOS_Msk) | AK_ESC_PWR_CR1_VOS_RANGE1;
        if (poll_clear(AK_ESC_PWR_BASE + AK_ESC_PWR_SR2_OFF,
                       AK_ESC_PWR_SR2_VOSF, timeout_iters) != 0) {
            return -1;
        }
        /* R1MODE=0 enables Range 1 Boost mode required for 170 MHz (RM0440). */
        AK_ESC_REG32(AK_ESC_PWR_BASE + AK_ESC_PWR_CR5_OFF) &=
            ~AK_ESC_PWR_CR5_R1MODE;
    }
#else
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_APBENR1_OFF) |=
        AK_ESC_RCC_APBENR1_PWREN;
    {
        uint32_t cr1 = AK_ESC_REG32(AK_ESC_PWR_BASE + AK_ESC_PWR_CR1_OFF);
        AK_ESC_REG32(AK_ESC_PWR_BASE + AK_ESC_PWR_CR1_OFF) =
            (cr1 & ~AK_ESC_PWR_CR1_VOS_Msk) | AK_ESC_PWR_CR1_VOS_RANGE1;
    }
#endif

    /* 2. Raise Flash wait states and enable prefetch/cache before speeding up. */
    acr = AK_ESC_REG32(AK_ESC_FLASH_REG_BASE + AK_ESC_FLASH_ACR_OFF);
    acr &= ~AK_ESC_FLASH_ACR_LATENCY_Msk;
    acr |= AK_ESC_FLASH_WAIT_STATES | AK_ESC_FLASH_ACR_PRFTEN |
           AK_ESC_FLASH_ACR_ICEN;
#ifdef AK_ESC_PORT_TARGET_G431
    acr |= AK_ESC_FLASH_ACR_DCEN;
#endif
    AK_ESC_REG32(AK_ESC_FLASH_REG_BASE + AK_ESC_FLASH_ACR_OFF) = acr;

    /* 3. Enable HSI16 and wait until ready. */
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF) |= AK_ESC_RCC_CR_HSION;
    if (poll_set(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF, AK_ESC_RCC_CR_HSIRDY,
                 timeout_iters) != 0) {
        return -1;
    }

    /* 4. Stop PLL before reprogramming multipliers/dividers. */
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF) &= ~AK_ESC_RCC_CR_PLLON;
    if (poll_clear(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF, AK_ESC_RCC_CR_PLLRDY,
                   timeout_iters) != 0) {
        return -1;
    }

    pllcfgr = AK_ESC_RCC_PLLCFGR_PLLSRC_HSI |
              ((AK_ESC_PLL_M_DIV - 1u) << AK_ESC_RCC_PLLCFGR_PLLM_Pos) |
              (AK_ESC_PLL_N_MUL << AK_ESC_RCC_PLLCFGR_PLLN_Pos) |
              (AK_ESC_RCC_PLLCFGR_PLLR_ENC << AK_ESC_RCC_PLLCFGR_PLLR_Pos) |
              AK_ESC_RCC_PLLCFGR_PLLREN;
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_PLLCFGR_OFF) = pllcfgr;

    /* 5. Enable PLL and wait for lock, then switch SYSCLK to PLL. */
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF) |= AK_ESC_RCC_CR_PLLON;
    if (poll_set(AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF, AK_ESC_RCC_CR_PLLRDY,
                 timeout_iters) != 0) {
        return -1;
    }

    cfgr = AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF);
    AK_ESC_REG32(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF) =
        (cfgr & ~AK_ESC_RCC_CFGR_SW_Msk) | AK_ESC_RCC_CFGR_SW_PLL;
    return poll_eq(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF,
                   AK_ESC_RCC_CFGR_SWS_Msk, AK_ESC_RCC_CFGR_SWS_PLL,
                   timeout_iters);
}

int ak_esc_stm32_boot_nvic_init(const ak_esc_stm32_boot_cfg_t *cfg,
                                uint32_t vtor_addr)
{
    uint32_t dma_adc_irq;
    uint32_t dma_dshot_irq;

    if (!ak_esc_stm32_boot_cfg_valid(cfg) || (vtor_addr & 0xFFu) != 0u) {
        return -1;
    }

    AK_ESC_REG32(AK_ESC_SCB_VTOR_ADDR) = vtor_addr;

#ifdef AK_ESC_PORT_TARGET_G431
    /* Set PRIGROUP=5 (2-bit preempt, 2-bit sub) matching ak_esc_port_g431.h. */
    {
        uint32_t aircr = AK_ESC_REG32(AK_ESC_SCB_AIRCR_ADDR);
        aircr = (aircr & 0x0000FFFFu) & ~AK_ESC_SCB_AIRCR_PRIGROUP_Msk;
        aircr |= AK_ESC_SCB_AIRCR_VECTKEY |
                 ((uint32_t)AK_ESC_G431_PRIGROUP
                  << AK_ESC_SCB_AIRCR_PRIGROUP_Pos);
        AK_ESC_REG32(AK_ESC_SCB_AIRCR_ADDR) = aircr;
    }
#endif

    for (uint32_t i = 0u; i < AK_ESC_NVIC_ISER_WORDS; i++) {
        AK_ESC_REG32(AK_ESC_NVIC_ICER_ADDR(i)) = 0xFFFFFFFFu;
        AK_ESC_REG32(AK_ESC_NVIC_ICPR_ADDR(i)) = 0xFFFFFFFFu;
    }

    dma_adc_irq = ak_esc_stm32_boot_dma_irq(cfg->dma_ch_adc);
    dma_dshot_irq = ak_esc_stm32_boot_dma_irq(cfg->dma_ch_dshot);

#ifdef AK_ESC_PORT_TARGET_G431
    /* Preempt 0 (highest): TIM1 hardware break only. */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM1_BRK, AK_ESC_BOOT_FAULT_PRIO,
                               AK_ESC_G431_SUB_BREAK);
    /* Preempt 1 (Fast domain, non-preempting ak_esc_t ownership). */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM1_COM, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_COMM);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM2, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_COMM);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_COMP, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_COMM);
    ak_esc_stm32_nvic_set_prio(dma_adc_irq, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_SENSE);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_ADC1_2, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_SENSE);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM1_UP, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_TICK);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM6, AK_ESC_BOOT_FAST_PRIO,
                               AK_ESC_BOOT_SUB_TICK);
    /* Preempt 2 (lowest active): DShot TIM3 + DMA1 capture/reply. */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM3, AK_ESC_BOOT_DSHOT_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(dma_dshot_irq, AK_ESC_BOOT_DSHOT_PRIO, 0u);

    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM1_BRK);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM1_UP);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM1_COM);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM2);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_COMP);
    ak_esc_stm32_nvic_enable_irq(dma_adc_irq);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM3);
    ak_esc_stm32_nvic_enable_irq(dma_dshot_irq);
#else
    /* Level 0 (highest): shared TIM1_BRK_UP_TRG_COM; UP/COM deferred to TIM6. */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM1_BRK_UP_COM,
                               AK_ESC_BOOT_FAULT_PRIO, 0u);
    /* Level 1 (Fast domain, non-preempting ak_esc_t ownership). */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM1_CC, AK_ESC_BOOT_FAST_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM2, AK_ESC_BOOT_FAST_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_ADC1_COMP, AK_ESC_BOOT_FAST_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(dma_adc_irq, AK_ESC_BOOT_FAST_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM6, AK_ESC_BOOT_FAST_PRIO, 0u);
    /* Level 2 (lowest active): DShot TIM3 + DMA1 capture/reply. */
    ak_esc_stm32_nvic_set_prio(AK_ESC_IRQ_TIM3, AK_ESC_BOOT_DSHOT_PRIO, 0u);
    ak_esc_stm32_nvic_set_prio(dma_dshot_irq, AK_ESC_BOOT_DSHOT_PRIO, 0u);

    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM1_BRK_UP_COM);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM2);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_ADC1_COMP);
    ak_esc_stm32_nvic_enable_irq(dma_adc_irq);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM6);
    ak_esc_stm32_nvic_enable_irq(AK_ESC_IRQ_TIM3);
    ak_esc_stm32_nvic_enable_irq(dma_dshot_irq);
#endif
    return 0;
}

int ak_esc_stm32_boot_init(const ak_esc_stm32_boot_cfg_t *cfg,
                           uint32_t vtor_addr, uint32_t timeout_iters)
{
    if (ak_esc_stm32_boot_gpio_safe_init(cfg) != 0) {
        return -1;
    }
    if (ak_esc_stm32_boot_clocks_init(timeout_iters) != 0) {
        return -1;
    }
    if (ak_esc_stm32_boot_nvic_init(cfg, vtor_addr) != 0) {
        return -1;
    }
    return 0;
}

int ak_esc_stm32_boot_pwm_pins_enable_af(const ak_esc_stm32_boot_cfg_t *cfg)
{
    const uint32_t req = AK_ESC_TIM_BDTR_BKE | AK_ESC_TIM_BDTR_BK2E |
                         AK_ESC_TIM_BDTR_OSSI | AK_ESC_TIM_BDTR_OSSR;
    const uint32_t forbid = AK_ESC_TIM_BDTR_AOE | AK_ESC_TIM_BDTR_MOE;
    uint32_t bdtr;
    uint32_t ccer;

    if (!ak_esc_stm32_boot_cfg_valid(cfg)) {
        return -1;
    }
    bdtr = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF));
    ccer = AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF));
    if ((bdtr & req) != req || (bdtr & forbid) != 0u || ccer != 0u) {
        return -1;
    }
    for (unsigned i = 0u; i < AK_ESC_FET_PIN_COUNT; i++) {
        gpio_set_pin_af(&cfg->fet_pin[i], AK_ESC_GPIO_PULL_DOWN);
    }
    return 0;
}

void ak_esc_stm32_boot_bind(ak_esc_stm32_t *drv)
{
    g_boot_drv = drv;
}

#ifdef AK_ESC_PORT_TARGET_G071
#ifndef AK_ESC_HOST_REG_MOCK
static uint32_t boot_irq_save(void)
{
    uint32_t primask;

    __asm__ volatile("mrs %0, primask\n\tcpsid i"
                     : "=r"(primask)
                     :
                     : "memory");
    return primask;
}

static void boot_irq_restore(uint32_t primask)
{
    __asm__ volatile("msr primask, %0" : : "r"(primask) : "memory");
}
#endif

void ak_esc_stm32_boot_g071_tim1_irq_dispatch(void)
{
    const uint32_t sr =
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF));
    uint8_t defer = 0u;
    uint32_t mask = 0u;

    if ((sr & (AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_B2IF)) != 0u) {
        ak_esc_stm32_on_tim1_brk_isr(g_boot_drv);
    }
    if ((sr & AK_ESC_TIM_SR_UIF) != 0u) {
        defer |= AK_ESC_G071_DEFER_UP;
        mask |= AK_ESC_TIM_DIER_UIE;
    }
    if ((sr & AK_ESC_TIM_SR_COMIF) != 0u) {
        defer |= AK_ESC_G071_DEFER_COM;
        mask |= AK_ESC_TIM_DIER_COMIE;
    }
    if (defer != 0u) {
        /* Mask UIE/COMIE while deferred to avoid priority-0 re-entry storm. */
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) &=
            ~mask;
#ifdef AK_ESC_HOST_REG_MOCK
        (void)__atomic_fetch_or(&g_g071_tim1_deferred_mask, defer,
                                __ATOMIC_RELEASE);
#else
        /* Runs at priority 0; brief PRIMASK guard keeps it atomic on M0+. */
        {
            const uint32_t pm = boot_irq_save();
            g_g071_tim1_deferred_mask =
                (uint8_t)(g_g071_tim1_deferred_mask | defer);
            boot_irq_restore(pm);
        }
#endif
        ak_esc_stm32_nvic_pend_irq(AK_ESC_IRQ_TIM6);
    }
}

void ak_esc_stm32_boot_g071_run_deferred_tim1(void)
{
    uint8_t defer;
    uint32_t unmask = 0u;

#ifdef AK_ESC_HOST_REG_MOCK
    defer =
        __atomic_exchange_n(&g_g071_tim1_deferred_mask, 0u, __ATOMIC_ACQ_REL);
#else
    {
        const uint32_t pm = boot_irq_save();
        defer = g_g071_tim1_deferred_mask;
        g_g071_tim1_deferred_mask = 0u;
        boot_irq_restore(pm);
    }
#endif
    if ((defer & AK_ESC_G071_DEFER_COM) != 0u) {
        ak_esc_stm32_on_tim1_com_isr(g_boot_drv);
        unmask |= AK_ESC_TIM_DIER_COMIE;
    }
    if ((defer & AK_ESC_G071_DEFER_UP) != 0u) {
        ak_esc_stm32_on_tim1_up_isr(g_boot_drv);
        unmask |= AK_ESC_TIM_DIER_UIE;
    }
    if (unmask != 0u) {
#ifdef AK_ESC_HOST_REG_MOCK
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) |=
            unmask;
#else
        /* Do not unmask bits re-deferred by prio-0 IRQ 13 while running. */
        const uint32_t pm = boot_irq_save();
        uint32_t re_mask = 0u;
        if ((g_g071_tim1_deferred_mask & AK_ESC_G071_DEFER_COM) != 0u) {
            re_mask |= AK_ESC_TIM_DIER_COMIE;
        }
        if ((g_g071_tim1_deferred_mask & AK_ESC_G071_DEFER_UP) != 0u) {
            re_mask |= AK_ESC_TIM_DIER_UIE;
        }
        AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF)) |=
            (unmask & ~re_mask);
        boot_irq_restore(pm);
#endif
    }
}
#endif

#ifndef AK_ESC_HOST_REG_MOCK

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

static void dma_dshot_or_adc_dispatch(uint8_t is_dshot)
{
    if (g_boot_drv == NULL) {
        return;
    }
    if (is_dshot != 0u) {
        (void)ak_esc_stm32_on_dshot_dma_isr(g_boot_drv,
                                            ak_esc_stm32_now_us());
    } else {
        (void)ak_esc_stm32_on_adc_dma_isr(g_boot_drv);
    }
}

static void tim2_irq_handler(void)
{
    ak_esc_stm32_on_tim2_isr(g_boot_drv);
}

static void dshot_dma_irq_handler(void)
{
    dma_dshot_or_adc_dispatch(1u);
}

static void adc_dma_irq_handler(void)
{
    dma_dshot_or_adc_dispatch(0u);
}

#ifdef AK_ESC_PORT_TARGET_G431
static void tim1_brk_irq_handler(void)
{
    ak_esc_stm32_on_tim1_brk_isr(g_boot_drv);
}

static void tim1_up_irq_handler(void)
{
    ak_esc_stm32_on_tim1_up_isr(g_boot_drv);
}

static void tim1_com_irq_handler(void)
{
    ak_esc_stm32_on_tim1_com_isr(g_boot_drv);
}

static void comp_irq_handler(void)
{
    ak_esc_stm32_on_comp_isr(g_boot_drv);
}
#else
static void adc_comp_irq_handler(void)
{
    ak_esc_stm32_on_comp_isr(g_boot_drv);
}
#endif

static void tim3_irq_handler(void)
{
    /* DShot RX/TX runs via DMA1 TC; clear any stray TIM3 flags safely. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM3_BASE, AK_ESC_TIM_SR_OFF)) = 0u;
}

static void tim6_irq_handler(void)
{
#ifdef AK_ESC_PORT_TARGET_G071
    ak_esc_stm32_boot_g071_run_deferred_tim1();
#endif
}

void Default_Handler(void)
{
    /* Force TIM1 outputs off on any unexpected exception/interrupt. */
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) &=
        ~(AK_ESC_TIM_BDTR_MOE | AK_ESC_TIM_BDTR_AOE);
    AK_ESC_REG32(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF)) = 0u;
    for (;;) {
    }
}

__attribute__((section(".isr_vector"), used))
void (*const g_ak_esc_vectors[16u + AK_ESC_NVIC_EXT_IRQS])(void) = {
    [0] = (void (*)(void))(uintptr_t)&_estack,
    [1] = Reset_Handler,
    [2] = Default_Handler,  /* NMI */
    [3] = Default_Handler,  /* HardFault */
    [4] = Default_Handler,  /* MemManage (M4) / reserved (M0+) */
    [5] = Default_Handler,  /* BusFault (M4) / reserved (M0+) */
    [6] = Default_Handler,  /* UsageFault (M4) / reserved (M0+) */
    [11] = Default_Handler, /* SVCall */
    [14] = Default_Handler, /* PendSV */
    [15] = Default_Handler, /* SysTick */
#ifdef AK_ESC_PORT_TARGET_G431
    [16u + AK_ESC_IRQ_DMA1_CH1] = dshot_dma_irq_handler,
    [16u + AK_ESC_IRQ_DMA1_CH1 + 1u] = adc_dma_irq_handler,
    [16u + AK_ESC_IRQ_TIM1_BRK] = tim1_brk_irq_handler,
    [16u + AK_ESC_IRQ_TIM1_UP] = tim1_up_irq_handler,
    [16u + AK_ESC_IRQ_TIM1_COM] = tim1_com_irq_handler,
    [16u + AK_ESC_IRQ_TIM2] = tim2_irq_handler,
    [16u + AK_ESC_IRQ_TIM3] = tim3_irq_handler,
    [16u + AK_ESC_IRQ_TIM6] = tim6_irq_handler,
    [16u + AK_ESC_IRQ_COMP] = comp_irq_handler,
#else
    [16u + AK_ESC_IRQ_DMA1_CH1] = dshot_dma_irq_handler,
    [16u + AK_ESC_IRQ_DMA1_CH2_3] = adc_dma_irq_handler,
    [16u + AK_ESC_IRQ_ADC1_COMP] = adc_comp_irq_handler,
    [16u + AK_ESC_IRQ_TIM1_BRK_UP_COM] = ak_esc_stm32_boot_g071_tim1_irq_dispatch,
    [16u + AK_ESC_IRQ_TIM2] = tim2_irq_handler,
    [16u + AK_ESC_IRQ_TIM3] = tim3_irq_handler,
    [16u + AK_ESC_IRQ_TIM6] = tim6_irq_handler,
#endif
};

void Reset_Handler(void)
{
    uint32_t *src = &_sidata;
    uint32_t *dst;

    for (dst = &_sdata; dst < &_edata; dst++) {
        *dst = *src++;
    }
    for (dst = &_sbss; dst < &_ebss; dst++) {
        *dst = 0u;
    }

    (void)ak_esc_boot_main();
    Default_Handler();
}

#endif /* AK_ESC_HOST_REG_MOCK */
