#include "robot_kinematics.h"

#include <math.h>
#include <stddef.h>

#define ROBOT_RAD_PER_DEGREE        (3.14159265358979323846f / 180.0f)
#define ROBOT_DEGREE_PER_RADIAN     (180.0f / 3.14159265358979323846f)
#define ROBOT_PI_F                  3.14159265358979323846f
#define ROBOT_HALF_PI_F             (ROBOT_PI_F / 2.0f)
#define ROBOT_KINEMATICS_EPSILON    0.0001f

static const RobotLegGeometry g_leg_geometry[ROBOT_LEG_COUNT] = {
    [ROBOT_LEG_RIGHT_FRONT] = {
        .hip_x_mm = ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .hip_y_mm = -ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .outward_yaw_rad = -45.0f * ROBOT_RAD_PER_DEGREE,
    },
    [ROBOT_LEG_RIGHT_MIDDLE] = {
        .hip_x_mm = 0.0f,
        .hip_y_mm = -ROBOT_BODY_HALF_MIDDLE_MM,
        .outward_yaw_rad = -90.0f * ROBOT_RAD_PER_DEGREE,
    },
    [ROBOT_LEG_RIGHT_REAR] = {
        .hip_x_mm = -ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .hip_y_mm = -ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .outward_yaw_rad = -135.0f * ROBOT_RAD_PER_DEGREE,
    },
    [ROBOT_LEG_LEFT_FRONT] = {
        .hip_x_mm = ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .hip_y_mm = ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .outward_yaw_rad = 45.0f * ROBOT_RAD_PER_DEGREE,
    },
    [ROBOT_LEG_LEFT_MIDDLE] = {
        .hip_x_mm = 0.0f,
        .hip_y_mm = ROBOT_BODY_HALF_MIDDLE_MM,
        .outward_yaw_rad = 90.0f * ROBOT_RAD_PER_DEGREE,
    },
    [ROBOT_LEG_LEFT_REAR] = {
        .hip_x_mm = -ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .hip_y_mm = ROBOT_BODY_HALF_DIAGONAL_XY_MM,
        .outward_yaw_rad = 135.0f * ROBOT_RAD_PER_DEGREE,
    },
};

const RobotLegGeometry *RobotKinematics_GetLegGeometry(RobotLegId leg)
{
    if ((unsigned int)leg >= ROBOT_LEG_COUNT) {
        return NULL;
    }

    return &g_leg_geometry[leg];
}

/* The measured lift servo raises the leg with decreasing command.
 * Reflect changes about the existing stand pose in BOTH FK and IK. */
static float reflect_lift_about_stand(float degrees)
{
    return 2.0f * ROBOT_STAND_JOINT_2_DEG - degrees;
}

static float clamp_unit(float value)
{
    if (value > 1.0f) {
        return 1.0f;
    }
    if (value < -1.0f) {
        return -1.0f;
    }
    return value;
}

static int8_t get_swing_direction(RobotLegId leg)
{
    const RobotJointCalibration *calibration =
        RobotJoint_GetCalibration(
            (RobotJointId)(
                (unsigned int)leg * ROBOT_JOINTS_PER_LEG +
                ROBOT_LEG_AXIS_SWING));

    if (calibration == NULL ||
        (calibration->direction != 1 &&
         calibration->direction != -1)) {
        return 0;
    }

    return calibration->direction;
}

esp_err_t RobotKinematics_FootToJointAnglesFloat(
    RobotLegId leg,
    RobotPoint3f foot_body,
    float joint_angles_deg[ROBOT_JOINTS_PER_LEG])
{
    if ((unsigned int)leg >= ROBOT_LEG_COUNT || joint_angles_deg == NULL ||
        !isfinite(foot_body.x_mm) || !isfinite(foot_body.y_mm) ||
        !isfinite(foot_body.z_mm)) {
        return ESP_ERR_INVALID_ARG;
    }

    const RobotLegGeometry *geometry = &g_leg_geometry[leg];
    int8_t swing_direction = get_swing_direction(leg);
    if (swing_direction == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    float dx = foot_body.x_mm - geometry->hip_x_mm;
    float dy = foot_body.y_mm - geometry->hip_y_mm;
    float horizontal = hypotf(dx, dy);
    if (horizontal < ROBOT_KINEMATICS_EPSILON) {
        return ESP_ERR_INVALID_ARG;
    }

    float radial = horizontal - ROBOT_LEG_LINK_1_MM;
    float z = foot_body.z_mm;
    float distance_sq = radial * radial + z * z;
    const float min_reach = ROBOT_LEG_LINK_3_MM - ROBOT_LEG_LINK_2_MM;
    const float max_reach = ROBOT_LEG_LINK_3_MM + ROBOT_LEG_LINK_2_MM;
    if (distance_sq < min_reach * min_reach ||
        distance_sq > max_reach * max_reach) {
        return ESP_ERR_INVALID_ARG;
    }

    float yaw = atan2f(dy, dx) - geometry->outward_yaw_rad;
    if (yaw > ROBOT_PI_F) {
        yaw -= 2.0f * ROBOT_PI_F;
    } else if (yaw < -ROBOT_PI_F) {
        yaw += 2.0f * ROBOT_PI_F;
    }

    /* The tibia bends downward relative to the femur. */
    float bend_cos = clamp_unit(
        (distance_sq - ROBOT_LEG_LINK_2_MM * ROBOT_LEG_LINK_2_MM -
         ROBOT_LEG_LINK_3_MM * ROBOT_LEG_LINK_3_MM) /
        (2.0f * ROBOT_LEG_LINK_2_MM * ROBOT_LEG_LINK_3_MM));
    float bend = -acosf(bend_cos);
    float bend_sin = -sqrtf(fmaxf(0.0f, 1.0f - bend_cos * bend_cos));
    float lift = atan2f(z, radial) -
        atan2f(ROBOT_LEG_LINK_3_MM * bend_sin,
               ROBOT_LEG_LINK_2_MM + ROBOT_LEG_LINK_3_MM * bend_cos);

    joint_angles_deg[ROBOT_LEG_AXIS_SWING] =
        yaw * ROBOT_DEGREE_PER_RADIAN * swing_direction;
    joint_angles_deg[ROBOT_LEG_AXIS_LIFT] =
        reflect_lift_about_stand(lift * ROBOT_DEGREE_PER_RADIAN);
    joint_angles_deg[ROBOT_LEG_AXIS_KNEE] =
        (bend + ROBOT_HALF_PI_F) * ROBOT_DEGREE_PER_RADIAN;
    return ESP_OK;
}

esp_err_t RobotKinematics_FootToJointAngles(
    RobotLegId leg,
    RobotPoint3f foot_body,
    int16_t joint_angles_deg[ROBOT_JOINTS_PER_LEG])
{
    if (joint_angles_deg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    float angles[ROBOT_JOINTS_PER_LEG];
    esp_err_t err = RobotKinematics_FootToJointAnglesFloat(leg, foot_body, angles);
    if (err != ESP_OK) {
        return err;
    }

    for (unsigned int axis = 0; axis < ROBOT_JOINTS_PER_LEG; axis++) {
        joint_angles_deg[axis] = (int16_t)lroundf(angles[axis]);
    }
    return ESP_OK;
}

esp_err_t RobotKinematics_JointAnglesToFoot(
    RobotLegId leg,
    const float joint_angles_deg[ROBOT_JOINTS_PER_LEG],
    RobotPoint3f *foot_body)
{
    if ((unsigned int)leg >= ROBOT_LEG_COUNT ||
        joint_angles_deg == NULL ||
        foot_body == NULL ||
        !isfinite(joint_angles_deg[ROBOT_LEG_AXIS_SWING]) ||
        !isfinite(joint_angles_deg[ROBOT_LEG_AXIS_LIFT]) ||
        !isfinite(joint_angles_deg[ROBOT_LEG_AXIS_KNEE])) {
        return ESP_ERR_INVALID_ARG;
    }

    const RobotLegGeometry *geometry = &g_leg_geometry[leg];
    int8_t swing_direction = get_swing_direction(leg);
    if (swing_direction == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    float q1 =
        joint_angles_deg[ROBOT_LEG_AXIS_SWING] *
        ROBOT_RAD_PER_DEGREE *
        swing_direction;
    float q2 =
        reflect_lift_about_stand(joint_angles_deg[ROBOT_LEG_AXIS_LIFT]) *
        ROBOT_RAD_PER_DEGREE;
    float q3 =
        joint_angles_deg[ROBOT_LEG_AXIS_KNEE] *
        ROBOT_RAD_PER_DEGREE;
    float tibia_angle = q2 + q3 - ROBOT_HALF_PI_F;
    float radial =
        ROBOT_LEG_LINK_1_MM +
        ROBOT_LEG_LINK_2_MM * cosf(q2) +
        ROBOT_LEG_LINK_3_MM * cosf(tibia_angle);
    float z =
        ROBOT_LEG_LINK_2_MM * sinf(q2) +
        ROBOT_LEG_LINK_3_MM * sinf(tibia_angle);
    float heading = geometry->outward_yaw_rad + q1;

    foot_body->x_mm =
        geometry->hip_x_mm + radial * cosf(heading);
    foot_body->y_mm =
        geometry->hip_y_mm + radial * sinf(heading);
    foot_body->z_mm = z;
    return ESP_OK;
}

esp_err_t RobotKinematics_GetStandFootPosition(
    RobotLegId leg,
    RobotPoint3f *foot_body)
{
    const float stand_angles[ROBOT_JOINTS_PER_LEG] = {
        ROBOT_STAND_JOINT_1_DEG,
        ROBOT_STAND_JOINT_2_DEG,
        ROBOT_STAND_JOINT_3_DEG,
    };

    return RobotKinematics_JointAnglesToFoot(leg, stand_angles, foot_body);
}

void RobotKinematics_GetStandPose(RobotPose *pose)
{
    if (pose == NULL) {
        return;
    }

    for (unsigned int leg = 0; leg < ROBOT_LEG_COUNT; leg++) {
        pose->angle_deg[
            leg * ROBOT_JOINTS_PER_LEG +
            ROBOT_LEG_AXIS_SWING] = ROBOT_STAND_JOINT_1_DEG;
        pose->angle_deg[
            leg * ROBOT_JOINTS_PER_LEG +
            ROBOT_LEG_AXIS_LIFT] = ROBOT_STAND_JOINT_2_DEG;
        pose->angle_deg[
            leg * ROBOT_JOINTS_PER_LEG +
            ROBOT_LEG_AXIS_KNEE] = ROBOT_STAND_JOINT_3_DEG;
    }
}

esp_err_t RobotKinematics_MoveLegToFoot(
    RobotLegId leg,
    RobotPoint3f foot_body,
    uint32_t duration_ms)
{
    int16_t angles[ROBOT_JOINTS_PER_LEG];
    esp_err_t err = RobotKinematics_FootToJointAngles(
        leg,
        foot_body,
        angles);
    if (err != ESP_OK) {
        return err;
    }

    return RobotLegMotion_Move(leg, angles, duration_ms);
}
