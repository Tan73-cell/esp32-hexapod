#include <stddef.h>

#include "IIC.h"

#include "driver/i2c_master.h"

static i2c_master_bus_handle_t s_i2c_bus_handle = NULL;

#define IIC_MAX_REG_DATA_LEN 64U

/**
 * @brief 初始化 I2C 主机总线。
 *
 * 使用 IIC.h 中配置的 SDA、SCL 引脚创建 I2C_NUM_0 主机总线。
 * 重复调用不会重复创建总线。
 *
 * @return ESP_OK 表示初始化成功，其他值表示驱动创建失败。
 */
esp_err_t IIC_Init(void)
{
    if (s_i2c_bus_handle != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_config = {0};
    bus_config.i2c_port = I2C_NUM_0;
    bus_config.sda_io_num = IIC_SDA_GPIO_NUM;
    bus_config.scl_io_num = IIC_SCL_GPIO_NUM;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.intr_priority = 0;
    bus_config.trans_queue_depth = 0;
    bus_config.flags.enable_internal_pullup = 0;
    bus_config.flags.allow_pd = 0;

    i2c_master_bus_handle_t bus_handle = NULL;
    esp_err_t err = i2c_new_master_bus(&bus_config, &bus_handle);
    if (err != ESP_OK) {
        return err;
    }

    s_i2c_bus_handle = bus_handle;
    return ESP_OK;
}

/**
 * @brief 释放 I2C 主机总线。
 *
 * 调用前应先移除已经添加的所有设备句柄。
 *
 * @return ESP_OK 表示总线已释放，其他值表示释放失败。
 */
esp_err_t IIC_Deinit(void)
{
    if (s_i2c_bus_handle == NULL)
    {
        return ESP_OK;
    }

    esp_err_t err = i2c_del_master_bus(s_i2c_bus_handle);
    if (err == ESP_OK) {
        s_i2c_bus_handle = NULL;
    }

    return err;
}

/**
 * @brief 探测指定 7 位地址的设备是否存在。
 *
 * 该函数只检查设备地址是否收到 ACK，不会添加设备句柄。
 *
 * @param device_address 7 位设备地址，不包含读写位。
 * @return ESP_OK 表示设备存在并正常应答，其他值表示参数或通信错误。
 */
esp_err_t IIC_Probe(uint16_t device_address)
{
    if (s_i2c_bus_handle == NULL){          // 检查 I2C 总线是否已初始化
        return ESP_ERR_INVALID_STATE;
    }
    if (device_address > 0x7F) {            // 校验设备地址是否为合法的 7 位地址
        return ESP_ERR_INVALID_ARG;
    }   
    // 调用驱动函数探测设备，超时时间为 IIC_XFER_TIMEOUT_MS
    return i2c_master_probe(s_i2c_bus_handle, device_address, IIC_XFER_TIMEOUT_MS);
}

/**
 * @brief 向当前 I2C 总线添加一个设备。
 *
 * 每个设备地址只需添加一次，成功后得到的句柄用于寄存器读写。
 *
 * @param device_address 7 位设备地址，不包含读写位。
 * @param scl_speed_hz 设备使用的 SCL 频率，单位为 Hz。
 * @param[out] device_handle 用于接收设备句柄的指针。
 * @return ESP_OK 表示添加成功，其他值表示参数或驱动错误。
 */
esp_err_t IIC_AddDevice(uint16_t device_address,
                        uint32_t scl_speed_hz,
                        i2c_master_dev_handle_t *device_handle)
{
    if (s_i2c_bus_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (device_address > 0x7F || scl_speed_hz == 0 || device_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_device_config_t i2c_dev_config = {0};
    i2c_dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    i2c_dev_config.device_address = device_address;
    i2c_dev_config.flags.disable_ack_check = 0;
    i2c_dev_config.scl_speed_hz = scl_speed_hz;
    i2c_dev_config.scl_wait_us = 0;

    *device_handle = NULL;
    return i2c_master_bus_add_device(s_i2c_bus_handle, &i2c_dev_config, device_handle);
}

/**
 * @brief 向设备寄存器连续写入数据。
 *
 * 寄存器地址和后续数据通过一次 I2C 事务发送，
 * 单次最多写入 IIC_MAX_REG_DATA_LEN 个数据字节。
 *
 * @param device_handle 已添加设备的句柄。
 * @param reg_addr 起始寄存器地址。
 * @param data 待写入的数据。
 * @param data_len 待写入的数据长度。
 * @return ESP_OK 表示写入成功，其他值表示参数或通信错误。
 */
esp_err_t IIC_WriteReg(i2c_master_dev_handle_t device_handle,
                      uint8_t reg_addr,
                      const uint8_t *data,
                      size_t data_len)
{
    if (device_handle == NULL || data == NULL || data_len == 0 ||
        data_len > IIC_MAX_REG_DATA_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_buffer[IIC_MAX_REG_DATA_LEN + 1];
    tx_buffer[0] = reg_addr;
    for (size_t i = 0; i < data_len; i++) {
        tx_buffer[i + 1] = data[i];
    }

    return i2c_master_transmit(device_handle, tx_buffer, data_len + 1,
                               IIC_XFER_TIMEOUT_MS);
}

/**
 * @brief 从设备寄存器连续读取数据。
 *
 * 先发送寄存器地址，再通过 Repeated START 读取后续数据。
 *
 * @param device_handle 已添加设备的句柄。
 * @param reg_addr 起始寄存器地址。
 * @param[out] data 用于接收数据的缓冲区。
 * @param data_len 要读取的数据长度。
 * @return ESP_OK 表示读取成功，其他值表示参数或通信错误。
 */
esp_err_t IIC_ReadReg(i2c_master_dev_handle_t device_handle,
                      uint8_t reg_addr,
                      uint8_t *data,
                      size_t data_len)
{
    if (device_handle == NULL || data == NULL || data_len == 0 ||
        data_len > IIC_MAX_REG_DATA_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        device_handle,
        &reg_addr,
        1,
        data,
        data_len,
        IIC_XFER_TIMEOUT_MS
    );
}
