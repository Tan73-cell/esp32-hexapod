#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#define PCA9685_ADDR_BOARD_0 0x40
#define PCA9685_ADDR_BOARD_1 0x41
#define PCA9685_BOARD_COUNT 2
#define PCA9685_CHANNEL_COUNT 16
esp_err_t PCA9685_SetPulseUs(uint16_t, uint8_t, uint16_t);
esp_err_t PCA9685_SetPulsesUs(uint16_t, uint8_t, const uint16_t *, size_t);
esp_err_t PCA9685_DisableAll(void);
esp_err_t PCA9685_InitDevice(uint16_t);
