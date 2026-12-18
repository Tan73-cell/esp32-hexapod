#ifndef BSP_IIC_H
#define BSP_IIC_H

#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

#define IIC_SDA_GPIO_NUM        GPIO_NUM_8
#define IIC_SCL_GPIO_NUM        GPIO_NUM_9
#define IIC_DEFAULT_SPEED_HZ    100000
#define IIC_XFER_TIMEOUT_MS     50

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t IIC_Init(void);
esp_err_t IIC_Deinit(void);
esp_err_t IIC_Probe(uint16_t device_address);
esp_err_t IIC_AddDevice(uint16_t device_address,
                        uint32_t scl_speed_hz,
                        i2c_master_dev_handle_t *device_handle);
esp_err_t IIC_WriteReg(i2c_master_dev_handle_t device_handle,
                       uint8_t reg_addr,
                       const uint8_t *data,
                       size_t data_len);
esp_err_t IIC_ReadReg(i2c_master_dev_handle_t device_handle,
                      uint8_t reg_addr,
                      uint8_t *data,
                      size_t data_len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IIC_H */
