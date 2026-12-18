#pragma once

#include "robot_gait.h"

typedef enum {
    ROBOT_LOCKED, ROBOT_ARMING, ROBOT_READY, ROBOT_WALKING,
    ROBOT_STOPPING, ROBOT_HALTED, ROBOT_FAULT
} RobotMode;

typedef struct {
    RobotMode mode;
    uint32_t epoch;
    int owner;
    esp_err_t error;
    uint16_t failed_board;
    bool off_confirmed;
} RobotStatus;

esp_err_t RobotControl_Init(const RobotGaitConfig *config);
RobotStatus RobotControl_Status(void);
bool RobotControl_Arm(int client, uint32_t epoch);
bool RobotControl_Drive(int client, uint32_t epoch, int x, int y, int yaw, int speed);
void RobotControl_Stop(int client);
void RobotControl_EmergencyStop(void);
