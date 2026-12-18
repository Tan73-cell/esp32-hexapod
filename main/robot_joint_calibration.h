#ifndef ROBOT_JOINT_CALIBRATION_H
#define ROBOT_JOINT_CALIBRATION_H

#include <stdint.h>

#include "esp_err.h"

typedef enum {
    ROBOT_JOINT_RIGHT_FRONT_1 = 0,
    ROBOT_JOINT_RIGHT_FRONT_2,
    ROBOT_JOINT_RIGHT_FRONT_3,

    ROBOT_JOINT_RIGHT_MIDDLE_1,
    ROBOT_JOINT_RIGHT_MIDDLE_2,
    ROBOT_JOINT_RIGHT_MIDDLE_3,

    ROBOT_JOINT_RIGHT_REAR_1,
    ROBOT_JOINT_RIGHT_REAR_2,
    ROBOT_JOINT_RIGHT_REAR_3,

    ROBOT_JOINT_LEFT_FRONT_1,
    ROBOT_JOINT_LEFT_FRONT_2,
    ROBOT_JOINT_LEFT_FRONT_3,

    ROBOT_JOINT_LEFT_MIDDLE_1,
    ROBOT_JOINT_LEFT_MIDDLE_2,
    ROBOT_JOINT_LEFT_MIDDLE_3,

    ROBOT_JOINT_LEFT_REAR_1,
    ROBOT_JOINT_LEFT_REAR_2,
    ROBOT_JOINT_LEFT_REAR_3,

    ROBOT_JOINT_COUNT
} RobotJointId;

typedef struct {
    uint16_t board_address;
    uint8_t channel;
    uint16_t neutral_pulse_us;
    uint16_t safe_min_pulse_us;
    uint16_t safe_max_pulse_us;
    int8_t min_angle_deg;
    int8_t max_angle_deg;
    int8_t direction;
} RobotJointCalibration;

const RobotJointCalibration *
RobotJoint_GetCalibration(RobotJointId joint);

esp_err_t RobotJoint_SetNeutral(RobotJointId joint);

/**
 * @brief 设置关节相对中位的角度。
 *
 * 0 度对应该关节标定出的中位。正值按 direction 指定的正方向
 * 转动，负值向相反方向转动。目标脉冲超出安全范围时返回
 * ESP_ERR_INVALID_ARG，不会向 PCA9685 写入。
 *
 * @param joint 关节编号。
 * @param angle_deg 相对中位的角度，单位为度。
 * @return ESP_OK 表示成功，其他值表示参数错误或 I2C 写入失败。
 */
esp_err_t RobotJoint_SetAngle(RobotJointId joint, int16_t angle_deg);

esp_err_t RobotJoint_AngleToPulseUs(RobotJointId joint, float angle_deg,
                                   uint16_t *pulse_us);

esp_err_t RobotJoint_SetAllNeutral(void);

#endif
