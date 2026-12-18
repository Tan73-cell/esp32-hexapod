#include "robot_joint_calibration.h"

#include <math.h>
#include <stddef.h>

#include "PCA9685.h"

#define ROBOT_JOINT_SAFE_MIN_PULSE_US  500U
#define ROBOT_JOINT_SAFE_MAX_PULSE_US  2500U
#define ROBOT_SERVO_PULSE_SPAN_US      2000
#define ROBOT_SERVO_ANGLE_SPAN_DEG     180

/*
 * 前两个关节暂以 pulse 增大为正方向。第三关节按实机测试结果
 * 反转正方向，使正角度向顺时针、远离造成碰撞的一侧运动。
 */
#define ROBOT_JOINT_ENTRY(address, channel_number, neutral, dir, lo, hi) \
    {                                                            \
        .board_address = (address),                              \
        .channel = (channel_number),                             \
        .neutral_pulse_us = (neutral),                           \
        .safe_min_pulse_us = ROBOT_JOINT_SAFE_MIN_PULSE_US,      \
        .safe_max_pulse_us = ROBOT_JOINT_SAFE_MAX_PULSE_US,      \
        .min_angle_deg = (lo),                                   \
        .max_angle_deg = (hi),                                   \
        .direction = (dir),                                      \
    }

/* Provisional command envelopes, relative to each measured neutral. */
static const RobotJointCalibration g_joint_calibration[] = {
    [ROBOT_JOINT_RIGHT_FRONT_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 0, 1310, 1, -25, 25),
    [ROBOT_JOINT_RIGHT_FRONT_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 1, 1460, 1, -53, 8),
    [ROBOT_JOINT_RIGHT_FRONT_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 2, 1500, -1, -8, 50),

    [ROBOT_JOINT_RIGHT_MIDDLE_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 3, 1400, 1, -25, 25),
    [ROBOT_JOINT_RIGHT_MIDDLE_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 4, 1500, 1, -53, 8),
    [ROBOT_JOINT_RIGHT_MIDDLE_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 5, 1380, -1, -8, 50),

    [ROBOT_JOINT_RIGHT_REAR_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 6, 1530, 1, -25, 25),
    [ROBOT_JOINT_RIGHT_REAR_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 7, 1450, 1, -53, 8),
    [ROBOT_JOINT_RIGHT_REAR_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_0, 8, 1450, -1, -8, 50),

    [ROBOT_JOINT_LEFT_FRONT_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 0, 1480, -1, -25, 25),
    [ROBOT_JOINT_LEFT_FRONT_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 1, 1370, 1, -53, 8),
    [ROBOT_JOINT_LEFT_FRONT_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 2, 1630, -1, -8, 50),

    [ROBOT_JOINT_LEFT_MIDDLE_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 3, 1750, -1, -25, 25),
    [ROBOT_JOINT_LEFT_MIDDLE_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 4, 1580, 1, -53, 8),
    [ROBOT_JOINT_LEFT_MIDDLE_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 5, 1660, -1, -8, 50),

    [ROBOT_JOINT_LEFT_REAR_1] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 6, 1510, -1, -25, 25),
    [ROBOT_JOINT_LEFT_REAR_2] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 7, 1450, 1, -53, 8),
    [ROBOT_JOINT_LEFT_REAR_3] =
        ROBOT_JOINT_ENTRY(PCA9685_ADDR_BOARD_1, 8, 1620, -1, -8, 50),
};

_Static_assert(
    sizeof(g_joint_calibration) / sizeof(g_joint_calibration[0]) ==
        ROBOT_JOINT_COUNT,
    "Joint calibration table size mismatch");

const RobotJointCalibration *
RobotJoint_GetCalibration(RobotJointId joint)
{
    if ((unsigned int)joint >= ROBOT_JOINT_COUNT) {
        return NULL;
    }

    return &g_joint_calibration[joint];
}

esp_err_t RobotJoint_SetNeutral(RobotJointId joint)
{
    return RobotJoint_SetAngle(joint, 0);
}

esp_err_t RobotJoint_SetAngle(RobotJointId joint, int16_t angle_deg)
{
    uint16_t pulse_us;
    esp_err_t err = RobotJoint_AngleToPulseUs(joint, angle_deg, &pulse_us);
    if (err != ESP_OK) {
        return err;
    }

    const RobotJointCalibration *calibration = RobotJoint_GetCalibration(joint);
    return PCA9685_SetPulseUs(calibration->board_address,
                             calibration->channel, pulse_us);
}

esp_err_t RobotJoint_AngleToPulseUs(RobotJointId joint, float angle_deg,
                                   uint16_t *pulse_us)
{
    const RobotJointCalibration *calibration =
        RobotJoint_GetCalibration(joint);

    if (calibration == NULL || pulse_us == NULL || !isfinite(angle_deg)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (angle_deg < calibration->min_angle_deg || angle_deg > calibration->max_angle_deg) {
        return ESP_ERR_INVALID_ARG;
    }

    if (calibration->direction != 1 &&
        calibration->direction != -1) {
        return ESP_ERR_INVALID_STATE;
    }

    float pulse_offset_us = calibration->direction * angle_deg *
        ROBOT_SERVO_PULSE_SPAN_US / ROBOT_SERVO_ANGLE_SPAN_DEG;
    float target_pulse_us = calibration->neutral_pulse_us + pulse_offset_us;

    if (target_pulse_us < calibration->safe_min_pulse_us ||
        target_pulse_us > calibration->safe_max_pulse_us) {
        return ESP_ERR_INVALID_ARG;
    }

    *pulse_us = (uint16_t)(calibration->neutral_pulse_us +
                          (int32_t)pulse_offset_us);
    return ESP_OK;
}

esp_err_t RobotJoint_SetAllNeutral(void)
{
    for (unsigned int joint = 0;
         joint < ROBOT_JOINT_COUNT;
         joint++) {
        esp_err_t err =
            RobotJoint_SetNeutral((RobotJointId)joint);
        if (err != ESP_OK) {
            return err;
        }
    }

    return ESP_OK;
}
