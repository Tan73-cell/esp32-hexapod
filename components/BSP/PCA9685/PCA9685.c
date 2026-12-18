#include "PCA9685.h"
#include "IIC.h"

#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* PCA9685 使用内部 25 MHz 振荡器，每个 PWM 周期有 4096 个计数。 */
#define PCA9685_INTERNAL_OSC_HZ     25000000U
#define PCA9685_PWM_RESOLUTION      4096U
#define PCA9685_PWM_PERIOD_US       (1000000U / PCA9685_PWM_FREQUENCY_HZ)

/* 初版调试上限；实际可用脉宽仍需按具体舵机规格进行标定。 */
#define PCA9685_MAX_TEST_PULSE_US   3000U

/* 初始化过程中需要使用的 PCA9685 寄存器地址。 */
#define PCA9685_REG_MODE1           0x00U
#define PCA9685_REG_MODE2           0x01U
#define PCA9685_REG_LED0_ON_L       0x06U
#define PCA9685_REG_PRE_SCALE       0xFEU

/* MODE1 中与初始化相关的控制位。 */
#define PCA9685_MODE1_RESTART       0x80U
#define PCA9685_MODE1_AUTO_INCREMENT 0x20U
#define PCA9685_MODE1_SLEEP         0x10U

/* 普通舵机扩展板采用推挽输出。 */
#define PCA9685_MODE2_OUTDRV        0x04U

/* PCA9685 的 full-off 标志，不是普通的 0 值。 */
#define PCA9685_FULL_OFF            0x1000U

/* 两块 PCA9685 分别保存地址和设备句柄，并共用同一条 I2C 总线。 */
typedef struct {
    uint16_t address;
    i2c_master_dev_handle_t handle;
} pca9685_device_t;

static pca9685_device_t pca9685_devices[PCA9685_BOARD_COUNT] = {
    {
        .address = PCA9685_ADDR_BOARD_0,
        .handle = NULL,
    },
    {
        .address = PCA9685_ADDR_BOARD_1,
        .handle = NULL,
    },
};

/**
 * @brief 按 I2C 地址查找驱动的设备实例。
 */
static pca9685_device_t *pca9685_FindDevice(uint16_t device_address)
{
    for (size_t i = 0; i < PCA9685_BOARD_COUNT; i++) {
        if (pca9685_devices[i].address == device_address) {
            return &pca9685_devices[i];
        }
    }

    return NULL;
}

/**
 * @brief 写入 PCA9685 的一个 8 位寄存器。
 *
 * @param reg 寄存器地址。
 * @param value 待写入的数值。
 * @return ESP_OK 表示写入成功。
 */
static esp_err_t pca9685_WriteReg(pca9685_device_t *device,
                                  uint8_t reg,
                                  uint8_t value)
{
    return IIC_WriteReg(device->handle, reg, &value, 1);
}

/* Auto-increment is enabled in MODE1. Clear every output in one transfer. */
static esp_err_t disable_device(pca9685_device_t *device)
{
    uint8_t data[PCA9685_CHANNEL_COUNT * 4U] = {0};
    for (size_t i = 0; i < PCA9685_CHANNEL_COUNT; i++) {
        data[4U * i + 3U] = PCA9685_FULL_OFF >> 8U;
    }
    return IIC_WriteReg(device->handle, PCA9685_REG_LED0_ON_L, data, sizeof(data));
}

esp_err_t PCA9685_DisableAll(void)
{
    esp_err_t result = ESP_OK;
    for (size_t i = 0; i < PCA9685_BOARD_COUNT; i++) {
        pca9685_device_t *dev = &pca9685_devices[i];
        esp_err_t err = dev->handle ? disable_device(dev) : ESP_ERR_INVALID_STATE;
        if (err != ESP_OK) result = err; // Always try the other board.
    }
    return result;
}

esp_err_t PCA9685_InitDevice(uint16_t device_address)
{
    pca9685_device_t *device = pca9685_FindDevice(device_address);
    if (device == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 重复初始化时直接复用已经挂载的设备。 */
    if (device->handle != NULL) {
        return ESP_OK;
    }

    /*
     * 根据内部时钟计算预分频：
     * prescale = round(25 MHz / (4096 * PWM frequency)) - 1.
     * 50 Hz 时结果为 121。
     *
     * 有效预分频范围为 3~255，因此目标频率不能超出芯片支持范围。
     */
    uint32_t denominator =
        PCA9685_PWM_RESOLUTION * PCA9685_PWM_FREQUENCY_HZ;
    uint32_t prescale_rounded =
        (PCA9685_INTERNAL_OSC_HZ + (denominator / 2U)) / denominator;
    if (prescale_rounded < 4U || prescale_rounded > 256U) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t prescale = (uint8_t)(prescale_rounded - 1U);

    /* 第一步建立共享 I2C 总线并挂载当前地址的 PCA9685。 */
    esp_err_t err = IIC_Init();
    if (err != ESP_OK) {
        return err;
    }

    err = IIC_AddDevice(device_address,
                        PCA9685_SCL_SPEED_HZ,
                        &device->handle);
    if (err != ESP_OK || device->handle == NULL) {
        device->handle = NULL;
        return (err != ESP_OK) ? err : ESP_FAIL;
    }

    /* 必须进入睡眠后才能修改 PRE_SCALE，先停止当前 PWM 输出。 */
    err = pca9685_WriteReg(device,
                           PCA9685_REG_MODE1,
                           PCA9685_MODE1_SLEEP | PCA9685_MODE1_AUTO_INCREMENT);
    if (err != ESP_OK) {
        goto fail;
    }

    /* Clear retained outputs before waking after an MCU-only reset. */
    err = disable_device(device);
    if (err != ESP_OK) goto fail;

    /* 配置 MODE2 位为推挽输出，适用于常见舵机扩展板。 */
    err = pca9685_WriteReg(device,
                           PCA9685_REG_MODE2,
                           PCA9685_MODE2_OUTDRV);
    if (err != ESP_OK) {
        goto fail;
    }

    /* 写入 50 Hz 对应的预分频值。 */
    err = pca9685_WriteReg(device, PCA9685_REG_PRE_SCALE, prescale);
    if (err != ESP_OK) {
        goto fail;
    }

    /* 清除睡眠位，并启用地址自动递增，便于连续写四字节 PWM 数据。 */
    err = pca9685_WriteReg(device,
                           PCA9685_REG_MODE1,
                           PCA9685_MODE1_AUTO_INCREMENT);
    if (err != ESP_OK) {
        goto fail;
    }

    /* 内部振荡器启动需要短暂等待，避免立即访问 PWM 时工作不稳定。 */
    vTaskDelay(pdMS_TO_TICKS(1));

    /* 重启 PWM 输出通道。 */
    err = pca9685_WriteReg(device,
                           PCA9685_REG_MODE1,
                           PCA9685_MODE1_AUTO_INCREMENT |
                           PCA9685_MODE1_RESTART);
    if (err != ESP_OK) {
        goto fail;
    }

    return ESP_OK;

fail:
    /* 配置失败时释放已经挂载的设备，避免重复初始化留下无效句柄。 */
    if (device->handle != NULL) {
        i2c_master_bus_rm_device(device->handle);
        device->handle = NULL;
    }
    return err;
}

esp_err_t PCA9685_Init(void)
{
    esp_err_t err = PCA9685_InitDevice(PCA9685_ADDR_BOARD_0);
    if (err != ESP_OK) {
        return err;
    }

    return PCA9685_InitDevice(PCA9685_ADDR_BOARD_1);
}

esp_err_t PCA9685_Deinit(uint16_t device_address)
{
    pca9685_device_t *device = pca9685_FindDevice(device_address);
    if (device == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (device->handle == NULL) {
        return ESP_OK;
    }

    esp_err_t err = i2c_master_bus_rm_device(device->handle);
    if (err == ESP_OK) {
        device->handle = NULL;
    }

    return err;
}

/**
 * @brief 按微秒设置指定通道的高电平脉宽。
 *
 * 舵机脉冲从 PWM 周期起点开始，因此 ON 固定为 0，只通过 OFF
 * 截止时刻控制高电平持续时间。
 *
 * @param channel PWM 通道号，范围为 0~15。
 * @param pulse_us 目标高电平脉宽，单位 us。
 * @return ESP_OK 表示写入成功；ESP_ERR_INVALID_STATE 表示尚未初始化；
 *         ESP_ERR_INVALID_ARG 表示通道或脉宽不合法；
 *         其他错误值由底层 I2C 写入操作返回。
 */
esp_err_t PCA9685_SetPulseUs(uint16_t device_address,
                             uint8_t channel,
                             uint16_t pulse_us)
{
    return PCA9685_SetPulsesUs(device_address, channel, &pulse_us, 1U);
}

esp_err_t PCA9685_SetPulsesUs(uint16_t device_address,
                             uint8_t first_channel,
                             const uint16_t *pulses_us,
                             size_t count)
{
    pca9685_device_t *device = pca9685_FindDevice(device_address);
    if (device == NULL || pulses_us == NULL ||
        first_channel >= PCA9685_CHANNEL_COUNT || count == 0U ||
        count > PCA9685_CHANNEL_COUNT - first_channel) {
        return ESP_ERR_INVALID_ARG;
    }

    if (device->handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* ON stays at zero. MODE2 applies the block on the I2C STOP. */
    uint8_t data[PCA9685_CHANNEL_COUNT * 4U] = {0};
    for (size_t i = 0; i < count; i++) {
        if (pulses_us[i] > PCA9685_MAX_TEST_PULSE_US) {
            return ESP_ERR_INVALID_ARG;
        }

        uint32_t off_ticks =
            ((uint32_t)pulses_us[i] * PCA9685_PWM_RESOLUTION +
             PCA9685_PWM_PERIOD_US / 2U) / PCA9685_PWM_PERIOD_US;

        data[i * 4U + 2U] = (uint8_t)off_ticks;
        data[i * 4U + 3U] = (uint8_t)(off_ticks >> 8U);
    }

    return IIC_WriteReg(device->handle,
                        PCA9685_REG_LED0_ON_L + first_channel * 4U,
                        data, count * 4U);
}


/**
 * @brief 将指定通道的舵机设置到目标角度。
 *
 * 使用线性插值把逻辑角度转换为脉宽：
 * pulse = min_pulse + angle_range_pulse * (angle - min_angle) /
 *         angle_range_degrees。
 *
 * @param channel PWM 通道号，范围为 0~15。
 * @param angle 目标角度，范围为 0~180 度。
 * @return ESP_OK 表示写入成功，其他值由参数检查或 SetPulseUs 返回。
 */
esp_err_t PCA9685_SetServoAngle(uint16_t device_address,
                                uint8_t channel,
                                uint8_t angle)
{
    if (pca9685_FindDevice(device_address) == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (channel >= PCA9685_CHANNEL_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    if (angle > PCA9685_MAX_ANGLE) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t angle_span = PCA9685_MAX_ANGLE - PCA9685_MIN_ANGLE;
    uint32_t pulse_span =
        PCA9685_SERVO_MAX_PULSE_US - PCA9685_SERVO_MIN_PULSE_US;

    /*
     * 先转换为 32 位再计算，避免乘法溢出；加上半个角度范围
     * 用于四舍五入。最低角度不一定为 0，因此先减去 MIN_ANGLE。
     */
    uint32_t pulse_us =
        PCA9685_SERVO_MIN_PULSE_US +
        (((uint32_t)(angle - PCA9685_MIN_ANGLE) * pulse_span +
          (angle_span / 2U)) /
         angle_span);

    return PCA9685_SetPulseUs(device_address,
                              channel,
                              (uint16_t)pulse_us);
}
