#include "PCA9685.h"
int writes, disable_calls, failures, init_calls, off_error;
esp_err_t PCA9685_SetPulsesUs(uint16_t a, uint8_t c, const uint16_t *p, size_t n)
{
    (void)a; (void)c; (void)p; (void)n;
    writes++;
    return failures ? ESP_ERR_TIMEOUT : ESP_OK;
}
esp_err_t PCA9685_SetPulseUs(uint16_t a, uint8_t c, uint16_t p)
{
    return PCA9685_SetPulsesUs(a, c, &p, 1);
}
esp_err_t PCA9685_DisableAll(void)
{
    disable_calls++;
    return off_error;
}
esp_err_t PCA9685_InitDevice(uint16_t address)
{
    (void)address;
    init_calls++;
    if (failures) { failures--; return ESP_ERR_TIMEOUT; }
    return ESP_OK;
}
