#include "robot_leg_motion.h"

#include <stdbool.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "PCA9685.h"

_Static_assert(
    ROBOT_LEG_COUNT * ROBOT_JOINTS_PER_LEG == ROBOT_JOINT_COUNT,
    "Each leg must contain exactly three joints");

static const uint16_t s_board_addresses[] = {
    PCA9685_ADDR_BOARD_0, PCA9685_ADDR_BOARD_1,
};

typedef struct {
    uint16_t pulses_us[PCA9685_CHANNEL_COUNT];
    uint32_t configured;
    uint32_t changed;
} BoardFrame;

static RobotPose s_current_pose;
static uint16_t s_current_pulses[ROBOT_JOINT_COUNT];
static bool s_pose_valid;

static esp_err_t write_board_frame(uint16_t address, const BoardFrame *frame)
{
    uint8_t first = 0U;
    while (first < PCA9685_CHANNEL_COUNT) {
        if (!(frame->changed & (1UL << first))) {
            first++;
            continue;
        }

        /* Include unchanged channels between changes, but skip unwired channels. */
        uint8_t last = first;
        uint8_t channel = first + 1U;
        for (; channel < PCA9685_CHANNEL_COUNT &&
               (frame->configured & (1UL << channel)); channel++) {
            if (frame->changed & (1UL << channel)) {
                last = channel;
            }
        }

        esp_err_t err = PCA9685_SetPulsesUs(address, first,
                                          &frame->pulses_us[first],
                                          last - first + 1U);
        if (err != ESP_OK) {
            return err;
        }

        first = channel;
    }

    return ESP_OK;
}

esp_err_t RobotLegMotion_ApplyPose(const RobotPose *pose)
{
    if (pose == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    BoardFrame frames[PCA9685_BOARD_COUNT] = {0};
    uint16_t pulses[ROBOT_JOINT_COUNT];
    for (unsigned int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        const RobotJointCalibration *joint = RobotJoint_GetCalibration(i);
        size_t board = 0;
        while (board < PCA9685_BOARD_COUNT &&
               s_board_addresses[board] != joint->board_address) {
            board++;
        }
        if (board == PCA9685_BOARD_COUNT || joint->channel >= PCA9685_CHANNEL_COUNT) {
            return ESP_ERR_INVALID_STATE;
        }

        BoardFrame *frame = &frames[board];
        uint32_t channel_mask = 1UL << joint->channel;
        if (frame->configured & channel_mask) {
            return ESP_ERR_INVALID_STATE;
        }

        esp_err_t err = RobotJoint_AngleToPulseUs(i, pose->angle_deg[i], &pulses[i]);
        if (err != ESP_OK) {
            return err;
        }
        frame->pulses_us[joint->channel] = pulses[i];
        frame->configured |= channel_mask;
        if (!s_pose_valid || pulses[i] != s_current_pulses[i]) {
            frame->changed |= channel_mask;
        }
    }

    for (size_t board = 0; board < PCA9685_BOARD_COUNT; board++) {
        esp_err_t err = write_board_frame(s_board_addresses[board], &frames[board]);
        if (err != ESP_OK) {
            /* A partial transfer may have changed individual outputs. */
            s_pose_valid = false;
            return err;
        }
    }

    for (unsigned int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        s_current_pulses[i] = pulses[i];
    }
    s_current_pose = *pose;
    s_pose_valid = true;
    return ESP_OK;
}

esp_err_t RobotLegMotion_Init(void)
{
    const RobotPose neutral = {0};
    s_pose_valid = false;
    return RobotLegMotion_ApplyPose(&neutral);
}

esp_err_t RobotLegMotion_Move(
    RobotLegId leg,
    const int16_t target_angles[ROBOT_JOINTS_PER_LEG],
    uint32_t duration_ms)
{
    if ((unsigned int)leg >= ROBOT_LEG_COUNT || target_angles == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    RobotPose target = s_pose_valid ? s_current_pose : (RobotPose){0};
    for (unsigned int axis = 0; axis < ROBOT_JOINTS_PER_LEG; axis++) {
        target.angle_deg[leg * ROBOT_JOINTS_PER_LEG + axis] = target_angles[axis];
    }

    return RobotLegMotion_MoveTo(&target, duration_ms);
}

void RobotLegMotion_GetPose(RobotPose *pose)
{
    if (pose != NULL) {
        *pose = s_current_pose;
    }
}

esp_err_t RobotLegMotion_MoveTo(const RobotPose *target, uint32_t duration_ms)
{
    if (target == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bool unchanged = true;
    for (unsigned int i = 0; i < ROBOT_JOINT_COUNT; i++) {
        uint16_t pulse_us;
        esp_err_t err = RobotJoint_AngleToPulseUs(i, target->angle_deg[i], &pulse_us);
        if (err != ESP_OK) {
            return err;
        }
        unchanged = unchanged && target->angle_deg[i] == s_current_pose.angle_deg[i];
    }
    if (s_pose_valid && unchanged) {
        return ESP_OK;
    }
    if (!s_pose_valid) {
        esp_err_t err = RobotLegMotion_Init();
        if (err != ESP_OK) {
            return err;
        }
    }

    const RobotPose start = s_current_pose;
    RobotPose next;
    uint32_t elapsed_ms = 0U;
    TickType_t frame_tick = xTaskGetTickCount();

    while (elapsed_ms < duration_ms) {
        uint32_t frame_ms = duration_ms - elapsed_ms;
        if (frame_ms > ROBOT_MOTION_FRAME_MS) {
            frame_ms = ROBOT_MOTION_FRAME_MS;
        }
        if (xTaskDelayUntil(&frame_tick, pdMS_TO_TICKS(frame_ms)) == pdFALSE) {
            frame_tick = xTaskGetTickCount();
        }
        elapsed_ms += frame_ms;
        if (elapsed_ms == duration_ms) {
            break;
        }

        float fraction = RobotMotion_SmootherStep((float)elapsed_ms / duration_ms);
        for (unsigned int i = 0; i < ROBOT_JOINT_COUNT; i++) {
            next.angle_deg[i] = start.angle_deg[i] +
                (target->angle_deg[i] - start.angle_deg[i]) * fraction;
        }

        esp_err_t err = RobotLegMotion_ApplyPose(&next);
        if (err != ESP_OK) {
            return err;
        }
    }

    return RobotLegMotion_ApplyPose(target);
}
