#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)

typedef enum
{
    ESP_PARTITION_TYPE_APP = 0x00,
    ESP_PARTITION_TYPE_DATA = 0x01,
} esp_partition_type_t;

typedef enum
{
    ESP_PARTITION_SUBTYPE_APP_OTA_MIN = 0x10,
    ESP_PARTITION_SUBTYPE_APP_OTA_0 = 0x10,
    ESP_PARTITION_SUBTYPE_APP_OTA_1 = 0x11,
    ESP_PARTITION_SUBTYPE_APP_OTA_2 = 0x12,
    ESP_PARTITION_SUBTYPE_APP_OTA_3 = 0x13,
} esp_partition_subtype_t;

typedef struct
{
    esp_partition_type_t type;
    esp_partition_subtype_t subtype;
    uint32_t address;
    uint32_t size;
    char label[17];
} esp_partition_t;

const esp_partition_t *esp_partition_find_first(
    esp_partition_type_t type,
    esp_partition_subtype_t subtype,
    const char *label);
esp_err_t esp_partition_read(
    const esp_partition_t *partition,
    size_t src_offset,
    void *dst,
    size_t size);
esp_err_t esp_partition_erase_range(
    const esp_partition_t *partition,
    size_t offset,
    size_t size);
esp_err_t esp_partition_write(
    const esp_partition_t *partition,
    size_t dst_offset,
    const void *src,
    size_t size);

#ifdef __cplusplus
}
#endif
