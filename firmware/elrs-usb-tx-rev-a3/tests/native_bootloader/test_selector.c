/* Host C unit tests for bootloader/selector.c (no hardware). */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile uint32_t mock_gpio_in;
static volatile uint32_t mock_io_mux_gpio4;

#define AERIALKIT_HOST_TEST 1
#define AERIALKIT_GPIO_IN_REG (mock_gpio_in)
#define AERIALKIT_IO_MUX_GPIO4_REG (mock_io_mux_gpio4)

#include "selector.c"

#define MOCK_FLASH_SIZE (8u * 1024u * 1024u)
static uint8_t mock_flash[MOCK_FLASH_SIZE];
static int active_mappings;
static int max_active_mappings;
static int total_mappings;

void *bootloader_mmap(uint32_t src_addr, uint32_t size)
{
    if (src_addr + size > MOCK_FLASH_SIZE)
    {
        return NULL;
    }
    ++active_mappings;
    ++total_mappings;
    if (active_mappings > max_active_mappings)
    {
        max_active_mappings = active_mappings;
    }
    return &mock_flash[src_addr];
}

void bootloader_munmap(const void *mapping)
{
    if (mapping != NULL)
    {
        --active_mappings;
    }
}

static int failures;

static void check(bool condition, const char *what, int actual, int expected)
{
    if (!condition)
    {
        printf("FAIL %s (actual=%d expected=%d)\n", what, actual, expected);
        ++failures;
    }
}

static void write_partition_entry(uint32_t index, uint8_t type, uint8_t subtype,
                                  uint32_t offset, uint32_t size, const char *label)
{
    partition_info_t entry;
    memset(&entry, 0, sizeof(entry));
    entry.magic = PARTITION_MAGIC;
    entry.type = type;
    entry.subtype = subtype;
    entry.pos.offset = offset;
    entry.pos.size = size;
    strncpy((char *)entry.label, label, sizeof(entry.label) - 1);
    memcpy(&mock_flash[PARTITION_TABLE_OFFSET + index * sizeof(partition_info_t)],
           &entry, sizeof(entry));
}

static void write_role_sector(uint32_t sector, uint32_t sequence,
                              uint8_t tx_slot, uint8_t rx_slot, bool corrupt_crc)
{
    role_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = ROLE_RECORD_MAGIC;
    rec.sequence = sequence;
    rec.tx_slot = tx_slot;
    rec.rx_slot = rx_slot;
    rec.crc = fnv1a((const uint8_t *)&rec, offsetof(role_record_t, crc));
    if (corrupt_crc)
    {
        rec.crc ^= 1u;
    }
    memcpy(&mock_flash[0x6d0000u + sector * ROLE_STATE_SECTOR_SIZE], &rec, sizeof(rec));
}

static bootloader_state_t make_state(void)
{
    bootloader_state_t st;
    memset(&st, 0, sizeof(st));
    st.app_count = 4;
    st.ota[0].offset = 0x10000u;
    st.ota[0].size = 0x1a0000u;
    st.ota[1].offset = 0x2b0000u;
    st.ota[1].size = 0x1a0000u;
    st.ota[2].offset = 0x450000u;
    st.ota[2].size = 0x140000u;
    st.ota[3].offset = 0x590000u;
    st.ota[3].size = 0x140000u;
    return st;
}

static void reset_flash(void)
{
    memset(mock_flash, 0xff, sizeof(mock_flash));
    active_mappings = 0;
    max_active_mappings = 0;
    total_mappings = 0;
    mock_io_mux_gpio4 = 0x00000003u; /* unrelated low bits should be preserved */

    write_partition_entry(0, 0x00, 0x10, 0x10000u, 0x1a0000u, "tx_0");
    write_partition_entry(1, 0x00, 0x11, 0x2b0000u, 0x1a0000u, "tx_1");
    write_partition_entry(2, 0x00, 0x12, 0x450000u, 0x140000u, "rx_0");
    write_partition_entry(3, 0x00, 0x13, 0x590000u, 0x140000u, "rx_1");
    write_partition_entry(4, 0x01, 0x40, 0x6d0000u, 0x2000u, "role_state");
    /* End marker is 0xff (already filled). */

    mock_flash[0x10000u] = 0xe9u;
    mock_flash[0x2b0000u] = 0xe9u;
    mock_flash[0x450000u] = 0xe9u;
    mock_flash[0x590000u] = 0xe9u;
}

int main(void)
{
    const bootloader_state_t st = make_state();

    /* 1. Default factory state: GPIO4 high -> tx_0, GPIO4 low -> rx_0. */
    reset_flash();
    write_role_sector(0, 1, TX_SLOT_0, RX_SLOT_0, false);
    write_role_sector(1, 1, TX_SLOT_0, RX_SLOT_0, false);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 0, "tx high factory",
          aerialkit_select_boot_partition(&st), 0);
    check((mock_io_mux_gpio4 & ((7u << 12) | (1u << 9))) == ((1u << 12) | (1u << 9)),
          "io_mux gpio4 config", (int)mock_io_mux_gpio4, (int)((1u << 12) | (1u << 9)));
    check((mock_io_mux_gpio4 & 0x3u) == 0x3u, "io_mux preserves unrelated bits",
          (int)(mock_io_mux_gpio4 & 0x3u), 3);
    check(active_mappings == 0, "all mmaps balanced", active_mappings, 0);

    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 2, "rx low factory",
          aerialkit_select_boot_partition(&st), 2);

    /* 2. Sector 1 at +0x1000 has newer sequence: must win over sector 0! */
    reset_flash();
    write_role_sector(0, 1, TX_SLOT_0, RX_SLOT_0, false);
    write_role_sector(1, 2, TX_SLOT_1, RX_SLOT_1, false);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 1, "sector1 newer tx_1",
          aerialkit_select_boot_partition(&st), 1);
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 3, "sector1 newer rx_1",
          aerialkit_select_boot_partition(&st), 3);

    /* 3. Sequence wraparound (UINT32_MAX -> 1) picks sector 1. */
    reset_flash();
    write_role_sector(0, UINT32_MAX, TX_SLOT_0, RX_SLOT_0, false);
    write_role_sector(1, 1, TX_SLOT_1, RX_SLOT_1, false);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 1, "wraparound picks tx_1",
          aerialkit_select_boot_partition(&st), 1);
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 3, "wraparound picks rx_1",
          aerialkit_select_boot_partition(&st), 3);

    /* 4. Corrupted CRC in sector 1 falls back to valid sector 0. */
    reset_flash();
    write_role_sector(0, 5, TX_SLOT_1, RX_SLOT_1, false);
    write_role_sector(1, 6, TX_SLOT_0, RX_SLOT_0, true);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 1, "corrupt sector1 falls back to sector0",
          aerialkit_select_boot_partition(&st), 1);

    /* 5. Both sectors corrupt -> primary slot for selected role. */
    reset_flash();
    write_role_sector(0, 1, TX_SLOT_1, RX_SLOT_1, true);
    write_role_sector(1, 2, TX_SLOT_1, RX_SLOT_1, true);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 0, "both corrupt tx -> tx_0",
          aerialkit_select_boot_partition(&st), 0);
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 2, "both corrupt rx -> rx_0",
          aerialkit_select_boot_partition(&st), 2);

    /* 6. Configured slot erased -> falls back to other slot of SAME role. */
    reset_flash();
    write_role_sector(0, 2, TX_SLOT_1, RX_SLOT_1, false);
    mock_flash[0x2b0000u] = 0xffu; /* erase tx_1 */
    mock_flash[0x590000u] = 0xffu; /* erase rx_1 */
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 0, "erased tx_1 falls back to tx_0",
          aerialkit_select_boot_partition(&st), 0);
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 2, "erased rx_1 falls back to rx_0",
          aerialkit_select_boot_partition(&st), 2);

    /* 7. Both slots of selected role invalid -> INVALID_PARTITION_INDEX, NEVER opposite role! */
    reset_flash();
    write_role_sector(0, 1, TX_SLOT_0, RX_SLOT_0, false);
    mock_flash[0x10000u] = 0xffu;
    mock_flash[0x2b0000u] = 0xffu;
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == INVALID_PARTITION_INDEX,
          "no cross-role boot from tx to rx",
          aerialkit_select_boot_partition(&st), INVALID_PARTITION_INDEX);

    reset_flash();
    write_role_sector(0, 1, TX_SLOT_0, RX_SLOT_0, false);
    mock_flash[0x450000u] = 0xffu;
    mock_flash[0x590000u] = 0xffu;
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == INVALID_PARTITION_INDEX,
          "no cross-role boot from rx to tx",
          aerialkit_select_boot_partition(&st), INVALID_PARTITION_INDEX);

    /* 8. Missing role_state partition -> boots primary slot safely. */
    reset_flash();
    memset(&mock_flash[PARTITION_TABLE_OFFSET], 0xff, PARTITION_TABLE_MAX_LEN);
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&st) == 0, "missing role_state tx_0",
          aerialkit_select_boot_partition(&st), 0);
    mock_gpio_in = 0;
    check(aerialkit_select_boot_partition(&st) == 2, "missing role_state rx_0",
          aerialkit_select_boot_partition(&st), 2);
    check(active_mappings == 0, "final mmaps balanced", active_mappings, 0);

    if (failures == 0)
    {
        printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
