#pragma once
#include <cstdint>
#define ESP_LE_AUTH_REQ_SC_BOND 0x09
#define ESP_IO_CAP_NONE 3
struct BLESecurity { void setAuthenticationMode(uint8_t) {} void setCapability(uint8_t) {} };
