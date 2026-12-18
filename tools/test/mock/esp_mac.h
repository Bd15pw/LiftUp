#pragma once
#include <cstdint>
#define ESP_OK 0
inline int esp_efuse_mac_get_default(uint8_t *m) { for (int i = 0; i < 6; i++) m[i] = i; return ESP_OK; }
inline int esp_base_mac_addr_set(const uint8_t *) { return ESP_OK; }
