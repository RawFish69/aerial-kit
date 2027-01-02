/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Minimal standalone freestanding entry point for link-check ELF verification
 * on STM32G431 (Cortex-M4) and STM32G071 (Cortex-M0+).
 *
 * Links the complete ESC core, DShot codec, SPSC mailbox, port contract,
 * STM32 register HAL, and boot/bring-up module with -nostdlib (plus libgcc
 * for software divide on Cortex-M0+) to measure exact linked flash/RAM.
 */
#include <stddef.h>
#include <stdint.h>

#include "ak_esc.h"
#include "ak_esc_cfg.h"
#include "ak_esc_mailbox.h"
#include "ak_esc_stm32.h"
#include "ak_esc_stm32_boot.h"

void *memcpy(void *to, const void *from, size_t n);
void *memset(void *to, int value, size_t n);

extern uint32_t _svector;

static ak_esc_t g_esc;
static ak_esc_mailbox_t g_mbox;
static ak_esc_stm32_t g_drv;
static ak_esc_hal_t g_hal;

void *memcpy(void *to, const void *from, size_t n)
{
    uint8_t *d = to;
    const uint8_t *s = from;

    while (n-- != 0u) {
        *d++ = *s++;
    }
    return to;
}

void *memset(void *to, int value, size_t n)
{
    uint8_t *d = to;

    while (n-- != 0u) {
        *d++ = (uint8_t)value;
    }
    return to;
}

int ak_esc_boot_main(void)
{
    ak_esc_stm32_boot_cfg_t boot_cfg;
    ak_esc_stm32_hw_cfg_t hw_cfg;
    ak_esc_cfg_block_t cfg_blk;
    ak_esc_config_t esc_cfg;
    uint8_t cfg_wire[AK_ESC_CFG_BLOCK_SIZE];
    size_t cfg_len = 0u;

    ak_esc_stm32_boot_default_cfg(&boot_cfg);
    if (ak_esc_stm32_boot_init(&boot_cfg, (uint32_t)(uintptr_t)&_svector,
                               AK_ESC_BOOT_DEFAULT_TIMEOUT) != 0) {
        return -1;
    }

    ak_esc_stm32_default_hw_cfg(&hw_cfg);
#ifdef AK_ESC_PORT_TARGET_G071
    /* Placeholder non-zero request IDs for standalone link verification. */
    hw_cfg.dmamux_req_dshot_rx = 32u;
    hw_cfg.dmamux_req_dshot_tx = 36u;
    hw_cfg.dmamux_req_adc = 5u;
#endif
    ak_esc_mailbox_init(&g_mbox, NULL);
    if (ak_esc_stm32_init(&g_drv, &g_mbox, &hw_cfg, &g_hal) != 0) {
        return -1;
    }
    ak_esc_cfg_defaults(&cfg_blk);
    if (ak_esc_cfg_encode(&cfg_blk, cfg_wire, sizeof(cfg_wire), &cfg_len) !=
            AK_ESC_CFG_OK ||
        ak_esc_cfg_decode(cfg_wire, cfg_len, &cfg_blk) != AK_ESC_CFG_OK) {
        return -1;
    }
    ak_esc_cfg_to_runtime(&cfg_blk, &esc_cfg);
    if (ak_esc_init(&g_esc, &esc_cfg, &g_hal) != 0) {
        return -1;
    }
    if (ak_esc_apply_cfg_block(&g_esc, &cfg_blk) != AK_ESC_CFG_OK) {
        return -1;
    }
    (void)ak_esc_status_events(&g_esc);
    (void)ak_esc_diag_cal_sample(&g_esc.diag, 0, esc_cfg.current_limit_ma);
    (void)ak_esc_diag_dshot_err_per_10k(&g_esc.diag);
    ak_esc_mailbox_init(&g_mbox, &g_esc);
    if (ak_esc_stm32_bind_esc(&g_drv, &g_esc) != 0) {
        return -1;
    }
    ak_esc_stm32_boot_bind(&g_drv);
    if (ak_esc_stm32_boot_pwm_pins_enable_af(&boot_cfg) != 0) {
        return -1;
    }

    for (;;) {
        __asm__ volatile("wfi");
    }
}
