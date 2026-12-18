#ifndef ROBOT_LEG_MOTION_H
#define ROBOT_LEG_MOTION_H

#include <stdint.h>

#include "esp_err.h"
#include "robot_joint_calibration.h"

#define ROBOT_JOINTS_PER_LEG  3U
#define ROBOT_MOTION_FRAME_MS  20U

#define ROBOT_LEG_AXIS_SWING  0U
#define ROBOT_LEG_AXIS_LIFT   1U
#define ROBOT_LEG_AXIS_KNEE   2U

typedef enum {
    ROBOT_LEG_RIGHT_FRONT = 0,
    ROBOT_LEG_RIGHT_MIDDLE,
    ROBOT_LEG_RIGHT_REAR,
    ROBOT_LEG_LEFT_FRONT,
    ROBOT_LEG_LEFT_MIDDLE,
    ROBOT_LEG_LEFT_REAR,
    ROBOT_LEG_COUNT
} RobotLegId;

typedef struct {
    float angle_deg[ROBOT_JOINT_COUNT];
} RobotPose;

/* Interpolation with zero velocity and acceleration at both endpoints. */
static inline float RobotMotion_SmootherStep(float progress)
{
    return progress * progress * progress *
        (10.0f + progress * (-15.0f + 6.0f * progress));
}

esp_err_t RobotLegMotion_Init(void);

esp_err_t RobotLegMotion_Move(
    RobotLegId leg,
    const int16_t target_angles[ROBOT_JOINTS_PER_LEG],
    uint32_t duration_ms);

esp_err_t RobotLegMotion_ApplyPose(const RobotPose *pose);

void RobotLegMotion_GetPose(RobotPose *pose);

esp_err_t RobotLegMotion_MoveTo(
    const RobotPose *target,
    uint32_t duration_ms);

#endif
