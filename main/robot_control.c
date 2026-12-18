#include "robot_control.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "PCA9685.h"

#define DEADMAN_MS 450U
#define GROUP_FRAMES 8U
#define RISE_FRAMES 75U
#define FILTER_FRAMES 4U
#define MAX_STEP_DEG 3.2f

static const char *TAG = "ROBOT_CONTROL";
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static RobotStatus status = {.mode = ROBOT_LOCKED, .owner = -1, .epoch = 1};
static RobotGaitState gait;
static TickType_t last_command;
typedef struct { int x, y, yaw, speed; } Drive;
static Drive drive;
static unsigned startup_frame;
static RobotPose history[FILTER_FRAMES];
static unsigned cursor;

RobotStatus RobotControl_Status(void)
{
    taskENTER_CRITICAL(&lock);
    RobotStatus copy = status;
    taskEXIT_CRITICAL(&lock);
    return copy;
}

static void halt_locked(RobotMode mode, esp_err_t reason)
{
    status.mode = mode;
    status.error = reason;
    status.owner = -1;
    status.epoch++;
    status.off_confirmed = false;
}

static void stop_locked(void)
{
    if (status.mode == ROBOT_ARMING) {
        halt_locked(ROBOT_HALTED, ESP_OK);
    } else if (status.mode == ROBOT_WALKING) {
        status.mode = ROBOT_STOPPING;
        status.owner = -1;
        status.epoch++;
    }
}

void RobotControl_Stop(int client)
{
    taskENTER_CRITICAL(&lock);
    if (client < 0 || status.owner == client) stop_locked();
    taskEXIT_CRITICAL(&lock);
}

void RobotControl_EmergencyStop(void)
{
    taskENTER_CRITICAL(&lock);
    if (status.mode != ROBOT_FAULT && status.mode != ROBOT_HALTED) {
        halt_locked(ROBOT_HALTED, ESP_OK);
    }
    taskEXIT_CRITICAL(&lock);
}

static void expire_locked(TickType_t now)
{
    if (status.owner >= 0 && now - last_command >= pdMS_TO_TICKS(DEADMAN_MS)) {
        stop_locked();
    }
}

bool RobotControl_Arm(int client, uint32_t epoch)
{
    taskENTER_CRITICAL(&lock);
    TickType_t now = xTaskGetTickCount();
    expire_locked(now);
    bool accept = client >= 0 && status.epoch == epoch &&
        (status.mode == ROBOT_LOCKED ||
         (status.mode == ROBOT_ARMING && status.owner == client));
    if (accept) {
        status.mode = ROBOT_ARMING;
        status.owner = client;
        status.off_confirmed = false;
        last_command = now;
    }
    taskEXIT_CRITICAL(&lock);
    return accept;
}

bool RobotControl_Drive(int client, uint32_t epoch, int x, int y, int yaw, int speed)
{
    if (x < -100 || x > 100 || y < -100 || y > 100 || yaw < -100 || yaw > 100 ||
        speed < 1 || speed > 100 || !(x || y || yaw)) return false;

    taskENTER_CRITICAL(&lock);
    TickType_t now = xTaskGetTickCount();
    expire_locked(now);
    bool accept = client >= 0 && status.epoch == epoch &&
        (status.mode == ROBOT_READY || status.mode == ROBOT_STOPPING ||
         (status.mode == ROBOT_WALKING && status.owner == client));
    if (accept) {
        status.mode = ROBOT_WALKING;
        status.owner = client;
        drive = (Drive){x,y,yaw,speed};
        last_command = now;
    }
    taskEXIT_CRITICAL(&lock);
    return accept;
}

// Only the motion task writes I2C, including during enable and emergency stop.
static void disable_outputs(void)
{
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = PCA9685_DisableAll();
    }
    taskENTER_CRITICAL(&lock);
    status.off_confirmed = err == ESP_OK;
    if (err != ESP_OK && status.error == ESP_OK) status.error = err;
    taskEXIT_CRITICAL(&lock);
    if (err != ESP_OK) ESP_LOGE(TAG, "PWM shutdown unconfirmed");
}

static esp_err_t startup_step(void)
{
    // Alternate sides. Enable one leg at a time, interruptible every frame.
    static const RobotLegId order[] = {
        ROBOT_LEG_RIGHT_FRONT, ROBOT_LEG_LEFT_REAR,
        ROBOT_LEG_RIGHT_REAR, ROBOT_LEG_LEFT_FRONT,
        ROBOT_LEG_RIGHT_MIDDLE, ROBOT_LEG_LEFT_MIDDLE
    };
    unsigned frame = startup_frame++;
    unsigned group = frame / GROUP_FRAMES;
    if (group < ROBOT_LEG_COUNT) {
        if (frame % GROUP_FRAMES) return ESP_OK;
        for (unsigned i = 0; i < ROBOT_JOINTS_PER_LEG; i++) {
            esp_err_t err = RobotJoint_SetNeutral(order[group] * ROBOT_JOINTS_PER_LEG + i);
            if (err != ESP_OK) return err;
        }
        return ESP_OK;
    }

    unsigned elapsed = frame - ROBOT_LEG_COUNT * GROUP_FRAMES + 1;
    float u = RobotMotion_SmootherStep((float)elapsed / RISE_FRAMES);
    RobotPose pose = gait.config.stand_pose;
    for (int j = 0; j < ROBOT_JOINT_COUNT; j++) pose.angle_deg[j] *= u;
    esp_err_t err = RobotLegMotion_ApplyPose(&pose);
    if (err == ESP_OK && elapsed == RISE_FRAMES) {
        for (unsigned i = 0; i < FILTER_FRAMES; i++) history[i] = pose;
        taskENTER_CRITICAL(&lock);
        if (status.mode == ROBOT_ARMING) {
            status.mode = ROBOT_READY;
            status.epoch++;
            status.owner = -1;
        }
        taskEXIT_CRITICAL(&lock);
    }
    return err;
}

// Validate the whole requested frame before limiting it. The moving average
// bounds the change in joint velocity, including during sudden reversals.
static esp_err_t apply_filtered(const RobotPose *target, bool *settled)
{
    RobotPose next = history[cursor], output = {0};
    for (int j = 0; j < ROBOT_JOINT_COUNT; j++) {
        uint16_t pulse;
        esp_err_t err = RobotJoint_AngleToPulseUs(j, target->angle_deg[j], &pulse);
        if (err != ESP_OK) return err;
        float delta = target->angle_deg[j] - next.angle_deg[j];
        next.angle_deg[j] = fabsf(delta) <= MAX_STEP_DEG ? target->angle_deg[j] :
            next.angle_deg[j] + copysignf(MAX_STEP_DEG, delta);
    }
    cursor = (cursor + 1) % FILTER_FRAMES;
    history[cursor] = next;
    *settled = true;
    for (unsigned k = 0; k < FILTER_FRAMES; k++) {
        for (int j = 0; j < ROBOT_JOINT_COUNT; j++) {
            float angle = history[k].angle_deg[j];
            output.angle_deg[j] += angle / FILTER_FRAMES;
            if (angle != target->angle_deg[j]) *settled = false;
        }
    }
    return RobotLegMotion_ApplyPose(&output);
}

static esp_err_t motion_step(void)
{
    taskENTER_CRITICAL(&lock);
    expire_locked(xTaskGetTickCount());
    RobotMode mode = status.mode;
    Drive d = drive;
    taskEXIT_CRITICAL(&lock);

    if (mode == ROBOT_ARMING) return startup_step();
    if (mode == ROBOT_WALKING) {
        esp_err_t err = RobotGait_SetVector(&gait, d.x / 100.f, d.y / 100.f,
                                            d.yaw / 100.f, d.speed / 100.f);
        if (err != ESP_OK) return err;
    } else if (mode == ROBOT_STOPPING) {
        RobotGait_StopMotion(&gait);
    } else {
        return ESP_OK;
    }

    RobotPose target;
    bool settled;
    esp_err_t err = RobotGait_Update(&gait, &target);
    if (err == ESP_OK) err = apply_filtered(&target, &settled);
    if (err == ESP_OK && settled && !RobotGait_IsActive(&gait)) {
        taskENTER_CRITICAL(&lock);
        if (status.mode == ROBOT_STOPPING) status.mode = ROBOT_READY;
        taskEXIT_CRITICAL(&lock);
    }
    return err;
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t tick = xTaskGetTickCount();
    for (;;) {
        esp_err_t err = motion_step();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Output fault: %s", esp_err_to_name(err));
            taskENTER_CRITICAL(&lock);
            halt_locked(ROBOT_FAULT, err);
            taskEXIT_CRITICAL(&lock);
        }
        RobotMode mode = RobotControl_Status().mode;
        if (mode == ROBOT_FAULT || mode == ROBOT_HALTED) {
            disable_outputs();
            vTaskDelete(NULL);
            return;
        }
        if (xTaskDelayUntil(&tick, pdMS_TO_TICKS(ROBOT_MOTION_FRAME_MS)) == pdFALSE) {
            tick = xTaskGetTickCount();
        }
    }
}

esp_err_t RobotControl_Init(const RobotGaitConfig *config)
{
    esp_err_t err = RobotGait_Init(&gait, config);
    const uint16_t boards[] = {PCA9685_ADDR_BOARD_0, PCA9685_ADDR_BOARD_1};
    for (unsigned i = 0; i < PCA9685_BOARD_COUNT; i++) {
        esp_err_t probe = ESP_FAIL;
        for (int retry = 0; retry < 3; retry++) {
            if (retry) vTaskDelay(pdMS_TO_TICKS(150));
            probe = PCA9685_InitDevice(boards[i]);
            if (probe == ESP_OK) break;
            ESP_LOGW(TAG, "Board 0x%02x: %s", boards[i], esp_err_to_name(probe));
        }
        if (probe != ESP_OK && !status.failed_board) {
            status.failed_board = boards[i];
            err = probe;
        }
    }
    if (err == ESP_OK) {
        status.off_confirmed = true;
        if (xTaskCreate(control_task, "robot_control", 5120, NULL, 5, NULL) == pdPASS) {
            return ESP_OK;
        }
        err = ESP_ERR_NO_MEM;
    }
    halt_locked(ROBOT_FAULT, err);
    disable_outputs();
    return err;
}
