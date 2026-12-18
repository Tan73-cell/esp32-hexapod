#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include "LED.h"
#include "IIC.h"
#include "esp_log.h"
#include "PCA9685.h"
#include "robot_joint_calibration.h"
#include "robot_leg_motion.h"
#include "robot_gait.h"
#include "robot_kinematics.h"
#include "robot_control.h"
#include "robot_wifi.h"

static const char *TAG = "ROBOT";

#define JOINT_DIRECTION_TEST_ENABLED      0
#define JOINT_TEST_OFFSET_DEG             3
#define JOINT_TEST_HOLD_MS                800
#define JOINT_TEST_SETTLE_MS              500
#define JOINT_TEST_NEGATIVE_ENABLED       1

#define LEG_COORDINATED_TEST_ENABLED      0
#define LEG_AXIS_TEST_ENABLED             0
#define TRIPOD_GAIT_ENABLED               0
#define WIFI_CONTROL_ENABLED              1
#define KINEMATICS_TEST_ENABLED           0
#define TRIPOD_GAIT_CYCLES                10U
#define LEG_AXIS_TEST_LEG                  ROBOT_LEG_RIGHT_FRONT
#define LEG_AXIS_TEST_ANGLE_DEG           15
#define LEG_AXIS_TEST_NEGATIVE_ENABLED    1
#define LEG_AXIS_TEST_MOVE_MS             700U
#define LEG_AXIS_TEST_HOLD_MS             800U
#define LEG_AXIS_TEST_SETTLE_MS           400U

#define LEG_TEST_MOVE_MS                  1000U
#define LEG_TEST_HOLD_MS                  800U
#define LEG_TEST_SETTLE_MS                500U

#if JOINT_DIRECTION_TEST_ENABLED
static const char *const g_joint_names[ROBOT_JOINT_COUNT] = {
    "RIGHT_FRONT_1",
    "RIGHT_FRONT_2",
    "RIGHT_FRONT_3",
    "RIGHT_MIDDLE_1",
    "RIGHT_MIDDLE_2",
    "RIGHT_MIDDLE_3",
    "RIGHT_REAR_1",
    "RIGHT_REAR_2",
    "RIGHT_REAR_3",
    "LEFT_FRONT_1",
    "LEFT_FRONT_2",
    "LEFT_FRONT_3",
    "LEFT_MIDDLE_1",
    "LEFT_MIDDLE_2",
    "LEFT_MIDDLE_3",
    "LEFT_REAR_1",
    "LEFT_REAR_2",
    "LEFT_REAR_3",
};

static bool test_one_angle(RobotJointId joint, int16_t angle_deg)
{
    const char *joint_name = g_joint_names[joint];

    ESP_LOGI(TAG, "%s: target angle %+d deg",
             joint_name, angle_deg);

    esp_err_t err = RobotJoint_SetAngle(joint, angle_deg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: failed to set angle: %s",
                 joint_name, esp_err_to_name(err));
        (void)RobotJoint_SetNeutral(joint);
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(JOINT_TEST_HOLD_MS));

    err = RobotJoint_SetNeutral(joint);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: failed to return to neutral: %s",
                 joint_name, esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(JOINT_TEST_SETTLE_MS));
    return true;
}

static void run_joint_direction_test(void)
{
    ESP_LOGI(TAG,
             "Starting direction test: offset=%d deg, negative_test=%d",
             JOINT_TEST_OFFSET_DEG,
             JOINT_TEST_NEGATIVE_ENABLED);

    for (unsigned int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        RobotJointId joint = (RobotJointId)i;

        ESP_LOGI(TAG,
                 "Testing joint %u/%u",
                 i + 1U,
                 (unsigned int)ROBOT_JOINT_COUNT);

        if (!test_one_angle(joint, JOINT_TEST_OFFSET_DEG)) {
            ESP_LOGE(TAG, "Direction test stopped");
            return;
        }

#if JOINT_TEST_NEGATIVE_ENABLED
        if (!test_one_angle(joint, -JOINT_TEST_OFFSET_DEG)) {
            ESP_LOGE(TAG, "Direction test stopped");
            return;
        }
#endif
    }

    ESP_LOGI(TAG, "Direction test complete");
}
#endif

#if LEG_COORDINATED_TEST_ENABLED || LEG_AXIS_TEST_ENABLED
static const char *const g_leg_names[ROBOT_LEG_COUNT] = {
    "RIGHT_FRONT",
    "RIGHT_MIDDLE",
    "RIGHT_REAR",
    "LEFT_FRONT",
    "LEFT_MIDDLE",
    "LEFT_REAR",
};
#endif

#if LEG_COORDINATED_TEST_ENABLED
static bool test_single_leg(RobotLegId leg)
{
    /*
     * This is the first coordinated-motion test. Adjust these
     * three values after identifying the lifting joint of each leg.
     */
    const int16_t target_angles[ROBOT_JOINTS_PER_LEG] = {
        3,
        3,
        3,
    };
    const int16_t neutral_angles[ROBOT_JOINTS_PER_LEG] = {
        0,
        0,
        0,
    };

    ESP_LOGI(TAG, "%s: moving three joints together",
             g_leg_names[leg]);

    esp_err_t err = RobotLegMotion_Move(
        leg,
        target_angles,
        LEG_TEST_MOVE_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: move failed: %s",
                 g_leg_names[leg],
                 esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(LEG_TEST_HOLD_MS));

    err = RobotLegMotion_Move(
        leg,
        neutral_angles,
        LEG_TEST_MOVE_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: return failed: %s",
                 g_leg_names[leg],
                 esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(LEG_TEST_SETTLE_MS));
    return true;
}

static void run_single_leg_test(void)
{
    ESP_LOGI(TAG, "Starting single-leg test");

    for (unsigned int i = 0; i < ROBOT_LEG_COUNT; i++) {
        if (!test_single_leg((RobotLegId)i)) {
            ESP_LOGE(TAG, "Single-leg test stopped");
            return;
        }
    }

    ESP_LOGI(TAG, "Single-leg test complete");
}
#endif

#if LEG_AXIS_TEST_ENABLED
static bool test_leg_axis(RobotLegId leg,
                          unsigned int axis,
                          int16_t angle_deg)
{
    int16_t target_angles[ROBOT_JOINTS_PER_LEG] = {0};
    const int16_t neutral_angles[ROBOT_JOINTS_PER_LEG] = {0};
    target_angles[axis] = angle_deg;

    ESP_LOGI(TAG,
             "%s joint _%u: target %+d deg",
             g_leg_names[leg],
             axis + 1U,
             angle_deg);

    esp_err_t err = RobotLegMotion_Move(
        leg,
        target_angles,
        LEG_AXIS_TEST_MOVE_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s joint _%u: move failed: %s",
                 g_leg_names[leg],
                 axis + 1U,
                 esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(LEG_AXIS_TEST_HOLD_MS));

    err = RobotLegMotion_Move(
        leg,
        neutral_angles,
        LEG_AXIS_TEST_MOVE_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s joint _%u: return failed: %s",
                 g_leg_names[leg],
                 axis + 1U,
                 esp_err_to_name(err));
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(LEG_AXIS_TEST_SETTLE_MS));
    return true;
}

static void run_leg_axis_test(void)
{
    const RobotLegId leg = LEG_AXIS_TEST_LEG;

    ESP_LOGI(TAG,
             "Starting joint-role test on %s",
             g_leg_names[leg]);

    for (unsigned int axis = 0;
         axis < ROBOT_JOINTS_PER_LEG;
         axis++) {
        if (!test_leg_axis(
                leg,
                axis,
                LEG_AXIS_TEST_ANGLE_DEG)) {
            ESP_LOGE(TAG, "Joint-role test stopped");
            return;
        }

#if LEG_AXIS_TEST_NEGATIVE_ENABLED
        if (!test_leg_axis(
                leg,
                axis,
                -LEG_AXIS_TEST_ANGLE_DEG)) {
            ESP_LOGE(TAG, "Joint-role test stopped");
            return;
        }
#endif
    }

    ESP_LOGI(TAG, "Joint-role test complete");
}
#endif

void app_main(void)
{
#if WIFI_CONTROL_ENABLED
    // Leave all PWM outputs off until the operator explicitly enables them.
    RobotGaitConfig config;
    RobotGait_GetDefaultConfig(&config);
    esp_err_t err = RobotControl_Init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Motion locked: %s", esp_err_to_name(err));
    }
    err = RobotWifi_Start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Control page unavailable: %s", esp_err_to_name(err));
        RobotControl_EmergencyStop();
    }
    return;
#else
    if (PCA9685_Init() != ESP_OK || RobotLegMotion_Init() != ESP_OK) {
        (void)PCA9685_DisableAll();
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
#endif

#if JOINT_DIRECTION_TEST_ENABLED
    run_joint_direction_test();
#endif
#if LEG_COORDINATED_TEST_ENABLED
    run_single_leg_test();
#endif
#if LEG_AXIS_TEST_ENABLED
    run_leg_axis_test();
#endif
#if KINEMATICS_TEST_ENABLED
    RobotPoint3f foot;
    ESP_ERROR_CHECK(
        RobotKinematics_GetStandFootPosition(
            ROBOT_LEG_RIGHT_FRONT,
            &foot));

    foot.z_mm += 15.0f;
    ESP_ERROR_CHECK(
        RobotKinematics_MoveLegToFoot(
            ROBOT_LEG_RIGHT_FRONT,
            foot,
            1000U));
    vTaskDelay(pdMS_TO_TICKS(800));

    foot.z_mm -= 15.0f;
    ESP_ERROR_CHECK(
        RobotKinematics_MoveLegToFoot(
            ROBOT_LEG_RIGHT_FRONT,
            foot,
            1000U));
#endif
#if TRIPOD_GAIT_ENABLED
    RobotGaitConfig automatic_gait_config;
    RobotGait_GetDefaultConfig(&automatic_gait_config);

    ESP_ERROR_CHECK(
        RobotGait_RunTripod(
            &automatic_gait_config,
            TRIPOD_GAIT_CYCLES));
#endif
}
