/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Host register-mock test suite for ak_esc_stm32_boot.c on STM32G431 (RM0440)
 * and STM32G071 (RM0444).
 *
 * Uses an in-memory sparse register bank and an ordered write trace instead of
 * mmap() so every SCB/NVIC/RCC/PWR/FLASH/GPIO/TIM1 access is captured with its
 * exact step index and verified against reset-safe power-stage sequencing and
 * NVIC priority hierarchy contracts. Passing tests verify register sequencing
 * in memory, not electrical behaviour on silicon.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ak_esc_stm32_boot.h"
#include "check.h"

#ifdef AK_ESC_PORT_TARGET_G431
#include "ak_esc_port_g431.h"
#define TEST_NAME "test_stm32_boot_g431"
#define EXPECT_SYSCLK 170000000u
#define EXPECT_FLASH_WS 4u
#define EXPECT_TIM1_RCC_ADDR (AK_ESC_RCC_BASE + AK_ESC_RCC_APB2ENR_OFF)
#define EXPECT_TIM1_RCC_BIT AK_ESC_RCC_APB2ENR_TIM1EN
#define EXPECT_DTG 68u
#else
#include "ak_esc_port_g071.h"
#define TEST_NAME "test_stm32_boot_g071"
#define EXPECT_SYSCLK 64000000u
#define EXPECT_FLASH_WS 2u
#define EXPECT_TIM1_RCC_ADDR (AK_ESC_RCC_BASE + AK_ESC_RCC_APBENR2_OFF)
#define EXPECT_TIM1_RCC_BIT AK_ESC_RCC_APBENR2_TIM1EN
#define EXPECT_DTG 26u
#endif

#define MAX_REGS 512u
#define MAX_TRACE 2048u

typedef struct {
    uint32_t addr;
    uint32_t val;
} reg_slot_t;

typedef struct {
    uint32_t step;
    uint32_t addr;
    uint32_t prev;
    uint32_t val;
} reg_write_t;

static reg_slot_t g_regs[MAX_REGS];
static unsigned g_reg_count;
static reg_write_t g_writes[MAX_TRACE];
static unsigned g_write_count;
static uint32_t g_step;

static uint32_t g_pending_addr;
static uint32_t g_pending_prev;
static volatile uint32_t *g_pending_ptr;

static int g_auto_ready = 1;
static int g_fail_hsi_rdy;
static int g_fail_pll_rdy;
static int g_fail_sws;
static int g_fail_vosf;
static uint32_t g_ispr_accum[4];
static uint32_t g_iser_accum[4];
static uint32_t g_icer_accum[4];

static reg_slot_t *find_or_alloc(uint32_t addr)
{
    for (unsigned i = 0u; i < g_reg_count; i++) {
        if (g_regs[i].addr == addr) {
            return &g_regs[i];
        }
    }
    CHECK(g_reg_count < MAX_REGS, "mock register table overflow");
    g_regs[g_reg_count].addr = addr;
    g_regs[g_reg_count].val = 0u;
    return &g_regs[g_reg_count++];
}

static uint32_t reg_read_raw(uint32_t addr)
{
    return find_or_alloc(addr)->val;
}

static void reg_write_raw(uint32_t addr, uint32_t val)
{
    find_or_alloc(addr)->val = val;
}

static void settle_last(void)
{
    uint32_t addr = g_pending_addr;
    uint32_t prev = g_pending_prev;
    uint32_t val;

    if (addr == 0u || g_pending_ptr == NULL) {
        return;
    }
    val = *g_pending_ptr;
    g_pending_addr = 0u;
    g_pending_ptr = NULL;

    /* Record every actual write (skip pure reads where value did not change
     * except on write-only / strobe / BSRR / ICER / ISER / ISPR registers). */
    const int is_write_side_effect =
        (addr == AK_ESC_GPIO_PORT_BASE(0u) + AK_ESC_GPIO_BSRR_OFF) ||
        (addr == AK_ESC_GPIO_PORT_BASE(1u) + AK_ESC_GPIO_BSRR_OFF) ||
        (addr == AK_ESC_GPIO_PORT_BASE(2u) + AK_ESC_GPIO_BSRR_OFF) ||
        (addr >= AK_ESC_NVIC_ISER_ADDR(0u) &&
         addr < AK_ESC_NVIC_IPR_ADDR(0u)) ||
        (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) ||
        (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) ||
        (addr == AK_ESC_SCB_VTOR_ADDR) || (addr == AK_ESC_SCB_AIRCR_ADDR);

    if (val != prev || is_write_side_effect) {
        CHECK(g_write_count < MAX_TRACE, "mock write trace overflow");
        g_writes[g_write_count].step = g_step++;
        g_writes[g_write_count].addr = addr;
        g_writes[g_write_count].prev = prev;
        g_writes[g_write_count].val = val;
        g_write_count++;
    }

    /* Model GPIO BSRR -> ODR atomic set/reset. */
    for (uint32_t port = 0u; port < AK_ESC_GPIO_PORT_COUNT; port++) {
        const uint32_t base = AK_ESC_GPIO_PORT_BASE(port);

        if (addr == base + AK_ESC_GPIO_BSRR_OFF) {
            uint32_t odr = reg_read_raw(base + AK_ESC_GPIO_ODR_OFF);
            odr &= ~(val >> 16);
            odr |= (val & 0xFFFFu);
            reg_write_raw(base + AK_ESC_GPIO_ODR_OFF, odr);
            reg_write_raw(addr, 0u);
        }
    }

    /* Model RCC oscillator/PLL lock and SYSCLK switch status bits. */
    if (g_auto_ready) {
        if (addr == AK_ESC_RCC_BASE + AK_ESC_RCC_CR_OFF) {
            uint32_t cr = val;

            if ((cr & AK_ESC_RCC_CR_HSION) != 0u && !g_fail_hsi_rdy) {
                cr |= AK_ESC_RCC_CR_HSIRDY;
            }
            if ((cr & AK_ESC_RCC_CR_PLLON) != 0u) {
                if (!g_fail_pll_rdy) {
                    cr |= AK_ESC_RCC_CR_PLLRDY;
                }
            } else {
                cr &= ~AK_ESC_RCC_CR_PLLRDY;
            }
            reg_write_raw(addr, cr);
        } else if (addr == AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF) {
            if (!g_fail_sws &&
                (val & AK_ESC_RCC_CFGR_SW_Msk) == AK_ESC_RCC_CFGR_SW_PLL) {
                uint32_t cfgr = (val & ~AK_ESC_RCC_CFGR_SWS_Msk) |
                                AK_ESC_RCC_CFGR_SWS_PLL;
                reg_write_raw(addr, cfgr);
            }
        } else if (addr == AK_ESC_PWR_BASE + AK_ESC_PWR_CR1_OFF) {
            if (g_fail_vosf) {
                reg_write_raw(AK_ESC_PWR_BASE + AK_ESC_PWR_SR2_OFF,
                              AK_ESC_PWR_SR2_VOSF);
            } else {
                reg_write_raw(AK_ESC_PWR_BASE + AK_ESC_PWR_SR2_OFF, 0u);
            }
        }
    }

    /* Model TIM1_SR rc_w0 (software clears 1->0, never sets 0->1). */
    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF)) {
        reg_write_raw(addr, val & prev);
    }

    /* Model TIM1_EGR COMG raising COMIF. */
    if (addr == AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_EGR_OFF)) {
        if ((val & AK_ESC_TIM_EGR_COMG) != 0u) {
            reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF),
                          reg_read_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE,
                                                      AK_ESC_TIM_SR_OFF)) |
                              AK_ESC_TIM_SR_COMIF);
        }
        reg_write_raw(addr, 0u);
    }

    /* Model NVIC write-1-to-set/clear registers (32-bit word aligned). */
    for (uint32_t w = 0u; w < 4u; w++) {
        if (addr == AK_ESC_NVIC_ISER_ADDR(w)) {
            g_iser_accum[w] |= val;
        } else if (addr == AK_ESC_NVIC_ICER_ADDR(w)) {
            g_iser_accum[w] &= ~val;
            g_icer_accum[w] |= val;
        } else if (addr == AK_ESC_NVIC_ISPR_ADDR(w)) {
            g_ispr_accum[w] |= val;
        } else if (addr == AK_ESC_NVIC_ICPR_ADDR(w)) {
            g_ispr_accum[w] &= ~val;
        }
    }
}

volatile uint32_t *ak_esc_sim_reg(uint32_t addr)
{
    reg_slot_t *slot;

    /* Every NVIC/SCB access must be 32-bit word aligned (Cortex-M0+ rule). */
    CHECK((addr & 0x3u) == 0u, "unaligned register access at 0x%08x",
          (unsigned)addr);
    settle_last();
    slot = find_or_alloc(addr);
    g_pending_addr = addr;
    g_pending_prev = slot->val;
    g_pending_ptr = &slot->val;
    return &slot->val;
}

static void reset_mock(void)
{
    memset(g_regs, 0, sizeof(g_regs));
    memset(g_writes, 0, sizeof(g_writes));
    memset(g_ispr_accum, 0, sizeof(g_ispr_accum));
    memset(g_iser_accum, 0, sizeof(g_iser_accum));
    memset(g_icer_accum, 0, sizeof(g_icer_accum));
    g_reg_count = 0u;
    g_write_count = 0u;
    g_step = 0u;
    g_pending_addr = 0u;
    g_pending_prev = 0u;
    g_pending_ptr = NULL;
    g_auto_ready = 1;
    g_fail_hsi_rdy = 0;
    g_fail_pll_rdy = 0;
    g_fail_sws = 0;
    g_fail_vosf = 0;
    /* Seed realistic reset values for PWR_CR5.R1MODE=1 and ODR=0xFFFF (dirty). */
    reg_write_raw(AK_ESC_PWR_BASE + AK_ESC_PWR_CR5_OFF, AK_ESC_PWR_CR5_R1MODE);
    for (uint32_t port = 0u; port < AK_ESC_GPIO_PORT_COUNT; port++) {
        reg_write_raw(AK_ESC_GPIO_PORT_BASE(port) + AK_ESC_GPIO_ODR_OFF,
                      0xFFFFu);
        reg_write_raw(AK_ESC_GPIO_PORT_BASE(port) + AK_ESC_GPIO_OTYPER_OFF,
                      0xFFFFu);
    }
}

static int first_write_step(uint32_t addr, uint32_t mask, uint32_t expect)
{
    for (unsigned i = 0u; i < g_write_count; i++) {
        if (g_writes[i].addr == addr && (g_writes[i].val & mask) == expect) {
            return (int)g_writes[i].step;
        }
    }
    return -1;
}

static uint8_t nvic_read_prio_byte(uint32_t irqn)
{
    const uint32_t word = reg_read_raw(AK_ESC_NVIC_IPR_ADDR(irqn >> 2));

    return (uint8_t)((word >> ((irqn & 3u) * 8u)) & 0xFFu);
}

static int nvic_is_enabled(uint32_t irqn)
{
    return (g_iser_accum[irqn >> 5] & (1u << (irqn & 31u))) != 0u;
}

static void test_cfg_validation(void)
{
    ak_esc_stm32_boot_cfg_t cfg;
    ak_esc_stm32_boot_cfg_t bad;

    ak_esc_stm32_boot_default_cfg(&cfg);
    CHECK(ak_esc_stm32_boot_cfg_valid(&cfg) == 1, "default boot cfg valid");
    CHECK(ak_esc_stm32_boot_cfg_valid(NULL) == 0, "null cfg rejected");

    bad = cfg;
    bad.fet_pin[1] = bad.fet_pin[0];
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "duplicate FET pin");

    bad = cfg;
    bad.bkin_pin = bad.fet_pin[2];
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "BKIN overlaps FET");

    bad = cfg;
    bad.bkin2_pin = bad.fet_pin[5];
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "BKIN2 overlaps FET");

    bad = cfg;
    bad.bkin2_pin = bad.bkin_pin;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "BKIN overlaps BKIN2");

    bad = cfg;
    bad.fet_pin[0].port = AK_ESC_GPIO_PORT_COUNT;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "bad port");

    bad = cfg;
    bad.fet_pin[0].pin = 16u;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "bad pin");

    bad = cfg;
    bad.bkin_pin.af = 16u;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "bad AF");

    bad = cfg;
    bad.bkin_filter = 16u;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "bad bkin_filter");

    bad = cfg;
    bad.dma_ch_adc = bad.dma_ch_dshot;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "same DMA channel");

#ifdef AK_ESC_PORT_TARGET_G071
    /* On G071, DMA ch1/ch2 share IRQ 10 and ch3..6 share IRQ 11. */
    bad = cfg;
    bad.dma_ch_dshot = 1u;
    bad.dma_ch_adc = 2u;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "G071 shared DMA ch2_3 IRQ");

    bad = cfg;
    bad.dma_ch_dshot = 3u;
    bad.dma_ch_adc = 5u;
    CHECK(ak_esc_stm32_boot_cfg_valid(&bad) == 0, "G071 shared DMA ch4_7 IRQ");
#endif
}

static void test_reset_safe_gpio_and_clock_sequencing(void)
{
    ak_esc_stm32_boot_cfg_t cfg;
    int tim1_clk_step;
    int bdtr_safe_step;
    int sw_pll_step;
    int flash_ws_step;

    reset_mock();
    ak_esc_stm32_boot_default_cfg(&cfg);

    CHECK(ak_esc_stm32_boot_init(&cfg, 0x08000000u, 16u) == 0, "boot init ok");
    settle_last();

    tim1_clk_step =
        first_write_step(EXPECT_TIM1_RCC_ADDR, EXPECT_TIM1_RCC_BIT,
                         EXPECT_TIM1_RCC_BIT);
    CHECK(tim1_clk_step > 0, "TIM1 clock was never enabled");

    /* 1. Every single one of the 6 FET pins must be forced LOW (BSRR reset),
     *    push-pull (OTYPER=0), pulled down (PUPDR=2), and output mode
     *    (MODER=1) STRICTLY BEFORE TIM1's clock is enabled. */
    for (unsigned i = 0u; i < AK_ESC_FET_PIN_COUNT; i++) {
        const ak_esc_stm32_boot_pin_t *p = &cfg.fet_pin[i];
        const uint32_t base = AK_ESC_GPIO_PORT_BASE(p->port);
        const uint32_t shift2 = (uint32_t)p->pin * 2u;
        const uint32_t mask2 = 0x3u << shift2;
        const int bsrr_step = first_write_step(base + AK_ESC_GPIO_BSRR_OFF,
                                               1u << (p->pin + 16u),
                                               1u << (p->pin + 16u));
        const int pupd_step = first_write_step(
            base + AK_ESC_GPIO_PUPDR_OFF, mask2, AK_ESC_GPIO_PULL_DOWN << shift2);
        const int mode_step =
            first_write_step(base + AK_ESC_GPIO_MODER_OFF, mask2,
                             AK_ESC_GPIO_MODE_OUTPUT << shift2);

        CHECK(bsrr_step >= 0 && bsrr_step < tim1_clk_step,
              "FET %u BSRR reset did not precede TIM1 enable", i);
        CHECK(pupd_step >= 0 && pupd_step < tim1_clk_step,
              "FET %u pull-down did not precede TIM1 enable", i);
        CHECK(mode_step >= 0 && mode_step < tim1_clk_step,
              "FET %u output-LOW mode did not precede TIM1 enable", i);
        CHECK((reg_read_raw(base + AK_ESC_GPIO_ODR_OFF) & (1u << p->pin)) == 0u,
              "FET %u ODR left high", i);
        CHECK((reg_read_raw(base + AK_ESC_GPIO_OTYPER_OFF) & (1u << p->pin)) ==
                  0u,
              "FET %u OTYPER left open-drain", i);
    }

    /* 2. BKIN and BKIN2 must be configured as AF with fail-safe pull bias. */
    for (unsigned k = 0u; k < 2u; k++) {
        const ak_esc_stm32_boot_pin_t *p =
            k == 0u ? &cfg.bkin_pin : &cfg.bkin2_pin;
        const uint32_t base = AK_ESC_GPIO_PORT_BASE(p->port);
        const uint32_t shift2 = (uint32_t)p->pin * 2u;
        const uint32_t afr_off =
            p->pin < 8u ? AK_ESC_GPIO_AFRL_OFF : AK_ESC_GPIO_AFRH_OFF;
        const uint32_t afr_shift = (uint32_t)(p->pin & 7u) * 4u;

        CHECK(((reg_read_raw(base + AK_ESC_GPIO_MODER_OFF) >> shift2) & 3u) ==
                  AK_ESC_GPIO_MODE_AF,
              "BKIN%u not muxed to AF", k + 1u);
        CHECK(((reg_read_raw(base + AK_ESC_GPIO_PUPDR_OFF) >> shift2) & 3u) ==
                  AK_ESC_GPIO_PULL_UP,
              "active-high BKIN%u missing fail-safe pull-up", k + 1u);
        CHECK(((reg_read_raw(base + afr_off) >> afr_shift) & 0xFu) == p->af,
              "BKIN%u AF mismatch", k + 1u);
    }

    /* 3. Flash wait states raised strictly before switching SYSCLK to PLL. */
    flash_ws_step =
        first_write_step(AK_ESC_FLASH_REG_BASE + AK_ESC_FLASH_ACR_OFF,
                         AK_ESC_FLASH_ACR_LATENCY_Msk, EXPECT_FLASH_WS);
    sw_pll_step = first_write_step(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF,
                                   AK_ESC_RCC_CFGR_SW_Msk,
                                   AK_ESC_RCC_CFGR_SW_PLL);
    CHECK(flash_ws_step >= 0 && sw_pll_step > flash_ws_step,
          "FLASH_ACR wait states must precede SYSCLK switch to PLL");
    CHECK((reg_read_raw(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF) &
           AK_ESC_RCC_CFGR_SWS_Msk) == AK_ESC_RCC_CFGR_SWS_PLL,
          "SYSCLK did not switch to PLL");

    /* Verify exact PLL math directly from the written RCC_PLLCFGR register. */
    {
        const uint32_t pllcfgr =
            reg_read_raw(AK_ESC_RCC_BASE + AK_ESC_RCC_PLLCFGR_OFF);
        const uint32_t m =
            ((pllcfgr & AK_ESC_RCC_PLLCFGR_PLLM_Msk) >>
             AK_ESC_RCC_PLLCFGR_PLLM_Pos) +
            1u;
        const uint32_t n = (pllcfgr & AK_ESC_RCC_PLLCFGR_PLLN_Msk) >>
                           AK_ESC_RCC_PLLCFGR_PLLN_Pos;
        const uint32_t r_enc = (pllcfgr & AK_ESC_RCC_PLLCFGR_PLLR_Msk) >>
                               AK_ESC_RCC_PLLCFGR_PLLR_Pos;
#ifdef AK_ESC_PORT_TARGET_G431
        const uint32_t r = 2u * (r_enc + 1u);
        CHECK((reg_read_raw(AK_ESC_PWR_BASE + AK_ESC_PWR_CR5_OFF) &
               AK_ESC_PWR_CR5_R1MODE) == 0u,
              "G431 PWR_CR5.R1MODE must be cleared for 170 MHz boost mode");
        CHECK((reg_read_raw(AK_ESC_FLASH_REG_BASE + AK_ESC_FLASH_ACR_OFF) &
               AK_ESC_FLASH_ACR_DCEN) != 0u,
              "G431 FLASH_ACR.DCEN should be enabled");
#else
        const uint32_t r = r_enc + 1u;
#endif
        CHECK((pllcfgr & AK_ESC_RCC_PLLCFGR_PLLSRC_Msk) ==
                  AK_ESC_RCC_PLLCFGR_PLLSRC_HSI,
              "PLL source must be HSI16");
        CHECK((pllcfgr & AK_ESC_RCC_PLLCFGR_PLLREN) != 0u, "PLLREN not set");
        CHECK((16000000u / m) * n / r == EXPECT_SYSCLK,
              "PLL output %u Hz != expected %u Hz",
              (unsigned)((16000000u / m) * n / r), (unsigned)EXPECT_SYSCLK);
    }

    /* 4. TIM1 BDTR has BKE/BK2E/OSSI/OSSR/DTG, MOE=0, AOE=0; AOE never written. */
    bdtr_safe_step = first_write_step(
        AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF),
        AK_ESC_TIM_BDTR_BKE | AK_ESC_TIM_BDTR_BK2E | AK_ESC_TIM_BDTR_OSSI |
            AK_ESC_TIM_BDTR_OSSR | AK_ESC_TIM_BDTR_AOE | AK_ESC_TIM_BDTR_MOE,
        AK_ESC_TIM_BDTR_BKE | AK_ESC_TIM_BDTR_BK2E | AK_ESC_TIM_BDTR_OSSI |
            AK_ESC_TIM_BDTR_OSSR);
    CHECK(bdtr_safe_step > tim1_clk_step, "BDTR safe-off must follow TIM1 clk");
    CHECK((reg_read_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) &
           AK_ESC_TIM_BDTR_DTG_Msk) == EXPECT_DTG,
          "TIM1 BDTR DTG mismatch");

    for (unsigned i = 0u; i < g_write_count; i++) {
        if (g_writes[i].addr ==
            AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) {
            CHECK((g_writes[i].val & AK_ESC_TIM_BDTR_AOE) == 0u,
                  "AOE must NEVER be set in TIM1_BDTR");
            CHECK((g_writes[i].val & AK_ESC_TIM_BDTR_MOE) == 0u,
                  "boot must never set TIM1_BDTR.MOE");
        }
    }

    /* Active-low break pins use internal pull-down (asserted safe state). */
    reset_mock();
    cfg.bkin_active_high = 0u;
    cfg.bkin2_active_high = 0u;
    CHECK(ak_esc_stm32_boot_gpio_safe_init(&cfg) == 0, "active-low gpio init");
    settle_last();
    CHECK(((reg_read_raw(AK_ESC_GPIO_PORT_BASE(cfg.bkin_pin.port) +
                         AK_ESC_GPIO_PUPDR_OFF) >>
            (cfg.bkin_pin.pin * 2u)) &
           3u) == AK_ESC_GPIO_PULL_DOWN,
          "active-low BKIN missing pull-down");
    CHECK((reg_read_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF)) &
           (AK_ESC_TIM_BDTR_BKP | AK_ESC_TIM_BDTR_BK2P)) == 0u,
          "active-low break set BKP/BK2P");
}

static void test_pwm_pin_arm_guard_and_timeouts(void)
{
    ak_esc_stm32_boot_cfg_t cfg;
    const uint32_t safe_bdtr = AK_ESC_TIM_BDTR_BKE | AK_ESC_TIM_BDTR_BK2E |
                               AK_ESC_TIM_BDTR_OSSI | AK_ESC_TIM_BDTR_OSSR;

    reset_mock();
    ak_esc_stm32_boot_default_cfg(&cfg);
    CHECK(ak_esc_stm32_boot_init(&cfg, 0x08000000u, 16u) == 0, "boot init");
    settle_last();

    /* Refuse AF mux whenever any break/safe-off invariant is violated. */
    const uint32_t bad_bdtr[] = {
        safe_bdtr & ~AK_ESC_TIM_BDTR_BKE,
        safe_bdtr & ~AK_ESC_TIM_BDTR_BK2E,
        safe_bdtr & ~AK_ESC_TIM_BDTR_OSSI,
        safe_bdtr & ~AK_ESC_TIM_BDTR_OSSR,
        safe_bdtr | AK_ESC_TIM_BDTR_AOE,
        safe_bdtr | AK_ESC_TIM_BDTR_MOE,
    };
    for (unsigned i = 0u; i < 6u; i++) {
        reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF),
                      bad_bdtr[i]);
        CHECK(ak_esc_stm32_boot_pwm_pins_enable_af(&cfg) == -1,
              "pwm_pins_enable_af accepted unsafe BDTR 0x%x",
              (unsigned)bad_bdtr[i]);
    }
    reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_BDTR_OFF),
                  safe_bdtr);
    reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF), 1u);
    CHECK(ak_esc_stm32_boot_pwm_pins_enable_af(&cfg) == -1,
          "pwm_pins_enable_af accepted nonzero CCER");

    /* Once safe bits hold and CCER=0, AF muxing succeeds and MOE/AOE stay 0. */
    reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_CCER_OFF), 0u);
    CHECK(ak_esc_stm32_boot_pwm_pins_enable_af(&cfg) == 0,
          "pwm_pins_enable_af failed with safe BDTR");
    settle_last();
    for (unsigned i = 0u; i < AK_ESC_FET_PIN_COUNT; i++) {
        const ak_esc_stm32_boot_pin_t *p = &cfg.fet_pin[i];
        const uint32_t base = AK_ESC_GPIO_PORT_BASE(p->port);
        const uint32_t shift2 = (uint32_t)p->pin * 2u;
        const uint32_t afr_off =
            p->pin < 8u ? AK_ESC_GPIO_AFRL_OFF : AK_ESC_GPIO_AFRH_OFF;
        const uint32_t afr_shift = (uint32_t)(p->pin & 7u) * 4u;

        CHECK(((reg_read_raw(base + AK_ESC_GPIO_MODER_OFF) >> shift2) & 3u) ==
                  AK_ESC_GPIO_MODE_AF,
              "FET %u not switched to AF", i);
        CHECK(((reg_read_raw(base + afr_off) >> afr_shift) & 0xFu) == p->af,
              "FET %u AF mismatch", i);
    }

    /* Bounded clock-init timeouts never switch SYSCLK to an unlocked PLL. */
    reset_mock();
    g_fail_hsi_rdy = 1;
    CHECK(ak_esc_stm32_boot_clocks_init(8u) == -1, "HSI timeout");
    settle_last();
    CHECK((reg_read_raw(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF) &
           AK_ESC_RCC_CFGR_SW_Msk) == 0u,
          "switched SYSCLK after HSI failure");

    reset_mock();
    g_fail_pll_rdy = 1;
    CHECK(ak_esc_stm32_boot_clocks_init(8u) == -1, "PLL timeout");
    settle_last();
    CHECK((reg_read_raw(AK_ESC_RCC_BASE + AK_ESC_RCC_CFGR_OFF) &
           AK_ESC_RCC_CFGR_SW_Msk) == 0u,
          "switched SYSCLK after PLL failure");

    reset_mock();
    g_fail_sws = 1;
    CHECK(ak_esc_stm32_boot_clocks_init(8u) == -1, "SWS timeout");

    CHECK(ak_esc_stm32_boot_clocks_init(0u) == -1, "zero timeout rejected");

#ifdef AK_ESC_PORT_TARGET_G431
    reset_mock();
    g_fail_vosf = 1;
    CHECK(ak_esc_stm32_boot_clocks_init(8u) == -1, "G431 VOSF timeout");
#endif
}

static void test_nvic_priority_hierarchy(void)
{
    ak_esc_stm32_boot_cfg_t cfg;
    uint32_t dma_adc_irq;
    uint32_t dma_dshot_irq;

    reset_mock();
    ak_esc_stm32_boot_default_cfg(&cfg);
    dma_adc_irq = ak_esc_stm32_boot_dma_irq(cfg.dma_ch_adc);
    dma_dshot_irq = ak_esc_stm32_boot_dma_irq(cfg.dma_ch_dshot);

    CHECK(ak_esc_stm32_boot_nvic_init(&cfg, 0x08000001u) == -1,
          "misaligned VTOR rejected");
    CHECK(ak_esc_stm32_boot_nvic_init(&cfg, 0x08000000u) == 0, "nvic init ok");
    settle_last();

    CHECK(reg_read_raw(AK_ESC_SCB_VTOR_ADDR) == 0x08000000u, "VTOR mismatch");

#ifdef AK_ESC_PORT_TARGET_G431
    CHECK((reg_read_raw(AK_ESC_SCB_AIRCR_ADDR) &
           (0xFFFF0000u | AK_ESC_SCB_AIRCR_PRIGROUP_Msk)) ==
              (AK_ESC_SCB_AIRCR_VECTKEY |
               (AK_ESC_G431_PRIGROUP << AK_ESC_SCB_AIRCR_PRIGROUP_Pos)),
          "G431 AIRCR VECTKEY/PRIGROUP mismatch");
    {
        const uint8_t p_brk = nvic_read_prio_byte(AK_ESC_IRQ_TIM1_BRK);
        const uint8_t p_com = nvic_read_prio_byte(AK_ESC_IRQ_TIM1_COM);
        const uint8_t p_tim2 = nvic_read_prio_byte(AK_ESC_IRQ_TIM2);
        const uint8_t p_comp = nvic_read_prio_byte(AK_ESC_IRQ_COMP);
        const uint8_t p_adc = nvic_read_prio_byte(dma_adc_irq);
        const uint8_t p_adc_e = nvic_read_prio_byte(AK_ESC_IRQ_ADC1_2);
        const uint8_t p_up = nvic_read_prio_byte(AK_ESC_IRQ_TIM1_UP);
        const uint8_t p_tim6 = nvic_read_prio_byte(AK_ESC_IRQ_TIM6);
        const uint8_t p_tim3 = nvic_read_prio_byte(AK_ESC_IRQ_TIM3);
        const uint8_t p_dshot = nvic_read_prio_byte(dma_dshot_irq);

        CHECK(p_brk == ak_esc_stm32_nvic_encode_prio(0u, 0u), "BRK prio");
        CHECK(p_com == ak_esc_stm32_nvic_encode_prio(1u, AK_ESC_G431_SUB_COMM),
              "TIM1_COM prio");
        CHECK(p_tim2 == p_com && p_comp == p_com, "TIM2/COMP match COMM prio");
        CHECK(p_adc == ak_esc_stm32_nvic_encode_prio(1u, AK_ESC_G431_SUB_SENSE) &&
                  p_adc_e == p_adc,
              "ADC/DMA sense prio");
        CHECK(p_up == ak_esc_stm32_nvic_encode_prio(1u, AK_ESC_G431_SUB_TICK) &&
                  p_tim6 == p_up,
              "TIM1_UP/TIM6 tick prio");
        CHECK(p_tim3 == ak_esc_stm32_nvic_encode_prio(2u, 0u) &&
                  p_dshot == p_tim3,
              "TIM3/DShot DMA prio");
        CHECK(p_brk < p_com && p_com < p_adc && p_adc < p_up && p_up < p_tim3,
              "G431 strict priority order broken");
        CHECK(nvic_is_enabled(AK_ESC_IRQ_TIM1_BRK) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM1_UP) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM1_COM) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM2) &&
                  nvic_is_enabled(AK_ESC_IRQ_COMP) &&
                  nvic_is_enabled(dma_adc_irq) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM3) &&
                  nvic_is_enabled(dma_dshot_irq),
              "expected G431 IRQ missing from ISER");
    }
#else
    CHECK(first_write_step(AK_ESC_SCB_AIRCR_ADDR, 0xFFFFFFFFu, 0u) == -1 &&
              reg_read_raw(AK_ESC_SCB_AIRCR_ADDR) == 0u,
          "G071 Cortex-M0+ must not write AIRCR.PRIGROUP");
    {
        const uint8_t p_brk = nvic_read_prio_byte(AK_ESC_IRQ_TIM1_BRK_UP_COM);
        const uint8_t p_cc = nvic_read_prio_byte(AK_ESC_IRQ_TIM1_CC);
        const uint8_t p_tim2 = nvic_read_prio_byte(AK_ESC_IRQ_TIM2);
        const uint8_t p_comp = nvic_read_prio_byte(AK_ESC_IRQ_ADC1_COMP);
        const uint8_t p_adc = nvic_read_prio_byte(dma_adc_irq);
        const uint8_t p_tim6 = nvic_read_prio_byte(AK_ESC_IRQ_TIM6);
        const uint8_t p_tim3 = nvic_read_prio_byte(AK_ESC_IRQ_TIM3);
        const uint8_t p_dshot = nvic_read_prio_byte(dma_dshot_irq);

        CHECK(p_brk == 0x00u, "G071 TIM1 BRK level 0");
        CHECK(p_cc == 0x40u && p_tim2 == 0x40u && p_comp == 0x40u &&
                  p_adc == 0x40u && p_tim6 == 0x40u,
              "G071 Fast domain must share level 1 (0x40)");
        CHECK(p_tim3 == 0x80u && p_dshot == 0x80u,
              "G071 DShot domain must share level 2 (0x80)");
        CHECK(p_brk < p_tim2 && p_tim2 < p_tim3,
              "G071 strict priority order broken");
        CHECK(nvic_is_enabled(AK_ESC_IRQ_TIM1_BRK_UP_COM) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM2) &&
                  nvic_is_enabled(AK_ESC_IRQ_ADC1_COMP) &&
                  nvic_is_enabled(dma_adc_irq) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM6) &&
                  nvic_is_enabled(AK_ESC_IRQ_TIM3) &&
                  nvic_is_enabled(dma_dshot_irq),
              "expected G071 IRQ missing from ISER");
    }

    /* Verify G071 IRQ13 break-vs-UP/COM priority deferral into prio-1 TIM6. */
    {
        ak_esc_stm32_t drv;
        ak_esc_mailbox_t mbox;
        ak_esc_hal_t hal;
        ak_esc_config_t ec;
        ak_esc_t esc;
        ak_esc_stm32_hw_cfg_t hw;

        ak_esc_stm32_default_hw_cfg(&hw);
        hw.dmamux_req_dshot_rx = 32u;
        hw.dmamux_req_dshot_tx = 36u;
        hw.dmamux_req_adc = 5u;
        ak_esc_mailbox_init(&mbox, NULL);
        CHECK(ak_esc_stm32_init(&drv, &mbox, &hw, &hal) == 0, "drv init");
        ak_esc_default_config(&ec);
        CHECK(ak_esc_init(&esc, &ec, &hal) == 0, "esc init");
        ak_esc_mailbox_init(&mbox, &esc);
        CHECK(ak_esc_stm32_bind_esc(&drv, &esc) == 0, "bind esc");
        ak_esc_stm32_boot_bind(&drv);
        settle_last();

        g_ispr_accum[0] = 0u;
        reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_SR_OFF),
                      AK_ESC_TIM_SR_BIF | AK_ESC_TIM_SR_UIF |
                          AK_ESC_TIM_SR_COMIF);
        reg_write_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE, AK_ESC_TIM_DIER_OFF),
                      AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE |
                          AK_ESC_TIM_DIER_BIE);
        ak_esc_stm32_boot_g071_tim1_irq_dispatch();
        settle_last();

        CHECK(drv.hw_fault_latched == 1u && drv.tim1_brk_count == 1u,
              "G071 IRQ13 did not run BRK immediately at prio 0");
        CHECK(drv.tim1_up_count == 0u && drv.tim1_com_count == 0u,
              "G071 IRQ13 must NOT run UP/COM at prio 0");
        CHECK((reg_read_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE,
                                           AK_ESC_TIM_DIER_OFF)) &
               (AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE)) == 0u,
              "G071 IRQ13 did not mask UIE/COMIE while deferred");
        CHECK((g_ispr_accum[0] & (1u << AK_ESC_IRQ_TIM6)) != 0u,
              "G071 IRQ13 did not pend TIM6 for prio-1 deferral");

        ak_esc_stm32_boot_g071_run_deferred_tim1();
        settle_last();
        CHECK(drv.tim1_up_count == 1u,
              "G071 deferred TIM1_UP did not run at prio 1");
        CHECK((reg_read_raw(AK_ESC_TIM_REG(AK_ESC_TIM1_BASE,
                                           AK_ESC_TIM_DIER_OFF)) &
               (AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE)) ==
                  (AK_ESC_TIM_DIER_UIE | AK_ESC_TIM_DIER_COMIE),
              "G071 deferred runner did not unmask UIE/COMIE");
    }
#endif
}

int main(void)
{
    test_cfg_validation();
    test_reset_safe_gpio_and_clock_sequencing();
    test_pwm_pin_arm_guard_and_timeouts();
    test_nvic_priority_hierarchy();
    return check_result(TEST_NAME);
}
