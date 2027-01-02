// Host C++ unit + end-to-end integration tests for aerialkit_dual_role.cpp,
// aerialkit_role_state.h, and bootloader/selector.c sharing one mock flash.

#include "aerialkit_dual_role_ota.h"
#include "aerialkit_role_state.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

extern "C"
{
volatile uint32_t mock_gpio_in;
volatile uint32_t mock_io_mux_gpio4;

typedef struct
{
    uint32_t offset;
    uint32_t size;
} partition_pos_t;

typedef struct
{
    uint16_t magic;
    uint8_t type;
    uint8_t subtype;
    partition_pos_t pos;
    uint8_t label[16];
    uint32_t flags;
} partition_info_t;

typedef struct
{
    partition_pos_t ota_info;
    partition_pos_t factory;
    partition_pos_t test;
    partition_pos_t ota[16];
    uint32_t app_count;
} bootloader_state_t;

int aerialkit_select_boot_partition(const bootloader_state_t *state);
}

namespace
{
constexpr uint32_t PARTITION_TABLE_OFFSET = 0x8000u;
constexpr uint16_t PARTITION_MAGIC = 0x50aau;
constexpr uint32_t ROLE_STATE_SECTOR_SIZE = 0x1000u;
constexpr size_t MOCK_FLASH_SIZE = 8u * 1024u * 1024u;
uint8_t mock_flash[MOCK_FLASH_SIZE];
int failures;
bool fail_next_erase;
bool fail_next_write;
bool corrupt_next_write;

const esp_partition_t PARTITIONS[] = {
    {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, 0x10000u, 0x1a0000u, "tx_0"},
    {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, 0x2b0000u, 0x1a0000u, "tx_1"},
    {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_2, 0x450000u, 0x140000u, "rx_0"},
    {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_3, 0x590000u, 0x140000u, "rx_1"},
    {ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x40), 0x6d0000u, 0x2000u, "role_state"},
};

const esp_partition_t *current_running = &PARTITIONS[0];

void check(bool condition, const char *what)
{
    if (!condition)
    {
        std::printf("FAIL %s\n", what);
        ++failures;
    }
}

void write_partition_table()
{
    for (size_t i = 0; i < sizeof(PARTITIONS) / sizeof(PARTITIONS[0]); ++i)
    {
        partition_info_t entry = {};
        entry.magic = PARTITION_MAGIC;
        entry.type = static_cast<uint8_t>(PARTITIONS[i].type);
        entry.subtype = static_cast<uint8_t>(PARTITIONS[i].subtype);
        entry.pos.offset = PARTITIONS[i].address;
        entry.pos.size = PARTITIONS[i].size;
        std::strncpy(reinterpret_cast<char *>(entry.label), PARTITIONS[i].label,
                     sizeof(entry.label) - 1);
        std::memcpy(&mock_flash[PARTITION_TABLE_OFFSET + i * sizeof(partition_info_t)],
                    &entry, sizeof(entry));
    }
}

void reset_mock_flash()
{
    std::memset(mock_flash, 0xff, sizeof(mock_flash));
    fail_next_erase = false;
    fail_next_write = false;
    corrupt_next_write = false;
    write_partition_table();
    for (int i = 0; i < 4; ++i)
    {
        mock_flash[PARTITIONS[i].address] = 0xe9u;
    }
    // Seed factory role_state identical to assemble_dual_role.py.
    aerialkit_role_record_t initial = {
        AERIALKIT_ROLE_RECORD_MAGIC, 1u, 0u, 2u, 0u, 0u};
    initial.crc = aerialkit_role_record_crc(&initial);
    std::memcpy(&mock_flash[0x6d0000u], &initial, sizeof(initial));
    std::memcpy(&mock_flash[0x6d1000u], &initial, sizeof(initial));
}

bootloader_state_t make_boot_state()
{
    bootloader_state_t st = {};
    st.app_count = 4;
    for (int i = 0; i < 4; ++i)
    {
        st.ota[i].offset = PARTITIONS[i].address;
        st.ota[i].size = PARTITIONS[i].size;
    }
    return st;
}
} // namespace

extern "C" void *bootloader_mmap(uint32_t src_addr, uint32_t size)
{
    if (src_addr + size > MOCK_FLASH_SIZE)
    {
        return nullptr;
    }
    return &mock_flash[src_addr];
}

extern "C" void bootloader_munmap(const void *)
{
}

extern "C" const esp_partition_t *esp_ota_get_running_partition(void)
{
    return current_running;
}

extern "C" const esp_partition_t *esp_partition_find_first(
    esp_partition_type_t type,
    esp_partition_subtype_t subtype,
    const char *label)
{
    for (const auto &part : PARTITIONS)
    {
        if (part.type == type && part.subtype == subtype &&
            (label == nullptr || std::strcmp(part.label, label) == 0))
        {
            return &part;
        }
    }
    return nullptr;
}

extern "C" esp_err_t esp_partition_read(
    const esp_partition_t *partition,
    size_t src_offset,
    void *dst,
    size_t size)
{
    if (partition == nullptr || src_offset + size > partition->size)
    {
        return ESP_FAIL;
    }
    std::memcpy(dst, &mock_flash[partition->address + src_offset], size);
    return ESP_OK;
}

extern "C" esp_err_t esp_partition_erase_range(
    const esp_partition_t *partition,
    size_t offset,
    size_t size)
{
    if (fail_next_erase || partition == nullptr || offset + size > partition->size)
    {
        fail_next_erase = false;
        return ESP_FAIL;
    }
    std::memset(&mock_flash[partition->address + offset], 0xff, size);
    return ESP_OK;
}

extern "C" esp_err_t esp_partition_write(
    const esp_partition_t *partition,
    size_t dst_offset,
    const void *src,
    size_t size)
{
    if (fail_next_write || partition == nullptr || dst_offset + size > partition->size)
    {
        fail_next_write = false;
        return ESP_FAIL;
    }
    std::memcpy(&mock_flash[partition->address + dst_offset], src, size);
    if (corrupt_next_write && size > 0)
    {
        corrupt_next_write = false;
        mock_flash[partition->address + dst_offset] ^= 0xffu;
    }
    return ESP_OK;
}

int main()
{
    const bootloader_state_t boot_state = make_boot_state();
    reset_mock_flash();

    // 1. Commit without selecting a target fails cleanly.
    check(!aerialkit_dual_role_commit_ota(), "commit without pending target fails");

    // 2. TX OTA from tx_0 -> selects tx_1, commits, bootloader boots tx_1 while RX stays rx_0.
    current_running = &PARTITIONS[0]; // tx_0
    const esp_partition_t *next = aerialkit_dual_role_next_update_partition(nullptr);
    check(next != nullptr && std::strcmp(next->label, "tx_1") == 0, "tx_0 next is tx_1");
    check(aerialkit_dual_role_commit_ota(), "commit tx_1 succeeds");

    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&boot_state) == 1, "bootloader picks tx_1 after TX OTA");
    mock_gpio_in = 0u;
    check(aerialkit_select_boot_partition(&boot_state) == 2, "RX stays on rx_0 after TX OTA");

    // 3. RX OTA from rx_0 -> selects rx_1 (subtype ota_3), commits, bootloader boots rx_1 while TX stays tx_1.
    current_running = &PARTITIONS[2]; // rx_0
    next = aerialkit_dual_role_next_update_partition(nullptr);
    check(next != nullptr && std::strcmp(next->label, "rx_1") == 0 &&
              next->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_3,
          "rx_0 next is rx_1 (ota_3)");
    check(aerialkit_dual_role_commit_ota(), "commit rx_1 succeeds");

    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&boot_state) == 1, "TX stays on tx_1 after RX OTA");
    mock_gpio_in = 0u;
    check(aerialkit_select_boot_partition(&boot_state) == 3, "bootloader picks rx_1 after RX OTA");

    // 4. RX OTA from rx_1 -> toggles back to rx_0 (subtype ota_2).
    current_running = &PARTITIONS[3]; // rx_1
    next = aerialkit_dual_role_next_update_partition(nullptr);
    check(next != nullptr && std::strcmp(next->label, "rx_0") == 0 &&
              next->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_2,
          "rx_1 next is rx_0 (ota_2)");
    check(aerialkit_dual_role_commit_ota(), "commit rx_0 succeeds");
    mock_gpio_in = 0u;
    check(aerialkit_select_boot_partition(&boot_state) == 2, "bootloader picks rx_0 after second RX OTA");

    // 5. TX OTA from tx_1 -> toggles back to tx_0.
    current_running = &PARTITIONS[1]; // tx_1
    next = aerialkit_dual_role_next_update_partition(nullptr);
    check(next != nullptr && std::strcmp(next->label, "tx_0") == 0, "tx_1 next is tx_0");
    check(aerialkit_dual_role_commit_ota(), "commit tx_0 succeeds");
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&boot_state) == 0, "bootloader picks tx_0 after second TX OTA");

    // 6. Sequence wraparound (UINT32_MAX -> 1) survives end-to-end commit + boot.
    reset_mock_flash();
    aerialkit_role_record_t maxed = {
        AERIALKIT_ROLE_RECORD_MAGIC, UINT32_MAX, 0u, 2u, 0u, 0u};
    maxed.crc = aerialkit_role_record_crc(&maxed);
    std::memcpy(&mock_flash[0x6d0000u], &maxed, sizeof(maxed));
    std::memset(&mock_flash[0x6d1000u], 0xff, ROLE_STATE_SECTOR_SIZE);
    current_running = &PARTITIONS[0];
    check(aerialkit_dual_role_next_update_partition(nullptr) == &PARTITIONS[1], "wrap next tx_1");
    check(aerialkit_dual_role_commit_ota(), "wrap commit succeeds");
    mock_gpio_in = (1u << 4);
    check(aerialkit_select_boot_partition(&boot_state) == 1, "wrap bootloader picks tx_1");

    // 7. Flash write/erase/readback failures are rejected.
    current_running = &PARTITIONS[1];
    check(aerialkit_dual_role_next_update_partition(nullptr) == &PARTITIONS[0], "select tx_0");
    fail_next_erase = true;
    check(!aerialkit_dual_role_commit_ota(), "erase failure rejected");
    fail_next_write = true;
    check(!aerialkit_dual_role_commit_ota(), "write failure rejected");
    corrupt_next_write = true;
    check(!aerialkit_dual_role_commit_ota(), "corrupt readback rejected");

    // 8. Unknown running partition returns nullptr and clears pending_target.
    const esp_partition_t unknown = {
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, 0x10000u, 0x10000u, "factory"};
    current_running = &unknown;
    check(aerialkit_dual_role_next_update_partition(nullptr) == nullptr, "unknown partition rejected");
    check(!aerialkit_dual_role_commit_ota(), "cleared pending_target prevents commit");

    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
