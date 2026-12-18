#ifndef ROBOT_KINEMATICS_H
#define ROBOT_KINEMATICS_H

#include <stdint.h>

#include "esp_err.h"
#include "robot_leg_motion.h"

#define ROBOT_LEG_LINK_1_MM             34.0f
#define ROBOT_LEG_LINK_2_MM             43.51f
#define ROBOT_LEG_LINK_3_MM             93.07f
#define ROBOT_BODY_HALF_DIAGONAL_MM     94.93715f
#define ROBOT_BODY_HALF_DIAGONAL_XY_MM  67.1307f
#define ROBOT_BODY_HALF_MIDDLE_MM       50.8f

#define ROBOT_STAND_JOINT_1_DEG         0
#define ROBOT_STAND_JOINT_2_DEG         (-30)
#define ROBOT_STAND_JOINT_3_DEG         30

typedef struct {
    float x_mm;
    float y_mm;
    float z_mm;
} RobotPoint3f;

typedef struct {
    float hip_x_mm;
    float hip_y_mm;
    float outward_yaw_rad;
} RobotLegGeometry;

const RobotLegGeometry *
RobotKinematics_GetLegGeometry(RobotLegId leg);

esp_err_t RobotKinematics_FootToJointAngles(
    RobotLegId leg,
    RobotPoint3f foot_body,
    int16_t joint_angles_deg[ROBOT_JOINTS_PER_LEG]);

esp_err_t RobotKinematics_FootToJointAnglesFloat(
    RobotLegId leg,
    RobotPoint3f foot_body,
    float joint_angles_deg[ROBOT_JOINTS_PER_LEG]);

esp_err_t RobotKinematics_JointAnglesToFoot(
    RobotLegId leg,
    const float joint_angles_deg[ROBOT_JOINTS_PER_LEG],
    RobotPoint3f *foot_body);

esp_err_t RobotKinematics_GetStandFootPosition(
    RobotLegId leg,
    RobotPoint3f *foot_body);

void RobotKinematics_GetStandPose(RobotPose *pose);

esp_err_t RobotKinematics_MoveLegToFoot(
    RobotLegId leg,
    RobotPoint3f foot_body,
    uint32_t duration_ms);

#endif
