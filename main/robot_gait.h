#ifndef ROBOT_GAIT_H
#define ROBOT_GAIT_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "robot_kinematics.h"

typedef struct {
    int16_t stride_length_mm;
    int16_t swing_height_mm;
    int16_t turn_angle_deg;
    uint32_t half_cycle_ms;
    RobotPose stand_pose;
} RobotGaitConfig;

typedef enum {
    ROBOT_GAIT_FORWARD = 0,
    ROBOT_GAIT_BACKWARD,
    ROBOT_GAIT_TURN_LEFT,
    ROBOT_GAIT_TURN_RIGHT,
    ROBOT_GAIT_STRAFE_LEFT,
    ROBOT_GAIT_STRAFE_RIGHT
} RobotGaitDirection;

typedef struct {
    float stride_x_mm;
    float stride_y_mm;
    float turn_rad;
    float foot_lift_mm;
    float half_cycle_ms;
} RobotGaitMotion;

typedef struct {
    RobotGaitConfig config;
    RobotPoint3f stand_feet[ROBOT_LEG_COUNT];
    RobotGaitMotion start;
    RobotGaitMotion current;
    RobotGaitMotion target;
    float phase;
    uint32_t transition_ms;
    bool moving;
} RobotGaitState;

void RobotGait_GetDefaultConfig(RobotGaitConfig *config);

esp_err_t RobotGait_Init(RobotGaitState *state, const RobotGaitConfig *config);

esp_err_t RobotGait_SetMotion(RobotGaitState *state, const RobotGaitConfig *config,
                              RobotGaitDirection direction, bool cartesian);

/* Body axes: forward, left, left turn. Normalized inputs in [-1,1]. */
esp_err_t RobotGait_SetVector(RobotGaitState *state, float forward, float left,
                              float turn, float speed);

void RobotGait_StopMotion(RobotGaitState *state);
bool RobotGait_IsActive(const RobotGaitState *state);
esp_err_t RobotGait_Update(RobotGaitState *state, RobotPose *pose);

esp_err_t RobotGait_RunTripod(
    const RobotGaitConfig *config,
    uint32_t cycles);

esp_err_t RobotGait_RunContinuous(
    const RobotGaitConfig *config,
    RobotGaitDirection direction,
    const volatile bool *keep_running);

esp_err_t RobotGait_RunCartesianContinuous(
    const RobotGaitConfig *config,
    RobotGaitDirection direction,
    const volatile bool *keep_running);

#endif
