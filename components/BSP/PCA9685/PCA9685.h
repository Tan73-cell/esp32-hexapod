/**
 * @file PCA9685.h
 * @brief PCA9685 十六路 PWM 驱动接口。
 *
 * 当前配置针对 50 Hz 舵机控制：两块板地址分别为 0x40、0x41，
 * 总线速率为 100 kHz，PWM 频率为 50 Hz。
 */

#ifndef __PCA9685_H__
#define __PCA9685_H__

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* 两块 PCA9685 使用同一 I2C 总线，通过 A0 跳线设置不同地址。 */
#define PCA9685_ADDR_BOARD_0        0x40U
#define PCA9685_ADDR_BOARD_1        0x41U
#define PCA9685_BOARD_COUNT         2U

/* 兼容旧代码：未指定板卡时默认指第一块 PCA9685。 */
#define PCA9685_ADDR                PCA9685_ADDR_BOARD_0

/* 首次调试使用 100 kHz，链路稳定后可尝试提高到 400 kHz。 */
#define PCA9685_SCL_SPEED_HZ        100000U

/* MG90S 等模拟舵机通常使用 50 Hz PWM。 */
#define PCA9685_PWM_FREQUENCY_HZ    50U

/* PCA9685 提供 16 个独立 PWM 通道，编号为 0~15。 */
#define PCA9685_CHANNEL_COUNT       16U

/* 舵机角度范围，单位为度。*/
#define PCA9685_MIN_ANGLE           0U
#define PCA9685_MAX_ANGLE           180U

/*
 * 角度到脉宽的标定端点。这里先采用常见模拟舵机范围，
 * 实际使用前必须根据具体舵机和机械结构测试后调整。
 */
#define PCA9685_SERVO_MIN_PULSE_US  500U
#define PCA9685_SERVO_MAX_PULSE_US  2500U

/**
 * @brief 初始化两块 PCA9685，并分别关闭各自的所有通道。
 *
 * 内部依次初始化 0x40 和 0x41。重复调用会复用已经挂载的设备。
 *
 * @return ESP_OK 表示两块板均初始化成功，其他值表示对应板卡失败。
 */
esp_err_t PCA9685_Init(void);
esp_err_t PCA9685_DisableAll(void);

/**
 * @brief 初始化指定地址的一块 PCA9685。
 *
 * 可选择只调用本函数初始化其中一块板。首次调用时会初始化 I2C 主总线。
 * 初始化成功后该板所有通道处于关闭状态。
 *
 * @param device_address PCA9685 的 7 位 I2C 地址，例如 0x40 或 0x41。
 * @return ESP_OK 表示成功；ESP_ERR_INVALID_ARG 表示地址不受支持；
 *         其他值表示 I2C 或寄存器配置失败。
 */
esp_err_t PCA9685_InitDevice(uint16_t device_address);

/**
 * @brief 释放指定 PCA9685 的设备句柄。
 *
 * 重复释放或释放未初始化的板卡会直接返回 ESP_OK。
 *
 * @param device_address PCA9685 的 7 位 I2C 地址。
 * @return ESP_OK 表示成功，其他值表示 I2C 设备移除失败。
 */
esp_err_t PCA9685_Deinit(uint16_t device_address);

/**
 * @brief 按微秒设置指定通道的高电平脉宽。
 *
 * PCA9685 当前工作在 50 Hz，因此 PWM 周期为 20 ms。该函数供舵机
 * 控制使用，ON 固定为 0，只修改 OFF 截止时刻。初版调试上限为
 * 3000 us，实际舵机第一次测试建议使用 1000~2000 us。
 *
 * @param device_address PCA9685 的 7 位 I2C 地址，例如 0x40 或 0x41。
 * @param channel PWM 通道号，范围为 0~15。
 * @param pulse_us 高电平脉宽，单位 us，范围由实现进行校验。
 * @return ESP_OK 表示成功，其他值表示参数错误、初始化错误或 I2C 写入失败。
 */
esp_err_t PCA9685_SetPulseUs(uint16_t device_address,
                             uint8_t channel,
                             uint16_t pulse_us);

/* Update consecutive channels in one I2C transaction. */
esp_err_t PCA9685_SetPulsesUs(uint16_t device_address,
                             uint8_t first_channel,
                             const uint16_t *pulses_us,
                             size_t count);

/**
 * @brief 将指定通道的舵机设置到目标角度。
 *
 * 角度通过 PCA9685_SERVO_MIN_PULSE_US 和
 * PCA9685_SERVO_MAX_PULSE_US 线性映射为脉宽。这两个端点必须
 * 根据实际舵机进行标定，不能把它们当作所有 MG90S 的机械极限。
 *
 * @param device_address PCA9685 的 7 位 I2C 地址，例如 0x40 或 0x41。
 * @param channel PWM 通道号，范围为 0~15。
 * @param angle 目标角度，范围为 0~180 度。
 * @return ESP_OK 表示成功，其他值表示参数错误、初始化错误或 I2C 写入失败。
 */
esp_err_t PCA9685_SetServoAngle(uint16_t device_address,
                                uint8_t channel,
                                uint8_t angle);

#endif
