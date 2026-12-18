#include "robot_gait.h"

#include <math.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ROBOT_GAIT_TRANSITION_MS   240U
#define ROBOT_GAIT_FAST_HALF_MS    400U
#define ROBOT_GAIT_MAX_STRIDE_MM   36
#define ROBOT_GAIT_RAD_PER_DEG     (3.14159265358979323846f / 180.0f)

static const bool s_tripod_a[ROBOT_LEG_COUNT] = {
    [ROBOT_LEG_RIGHT_FRONT] = true,
    [ROBOT_LEG_RIGHT_REAR] = true,
    [ROBOT_LEG_LEFT_MIDDLE] = true,
};

void RobotGait_GetDefaultConfig(RobotGaitConfig *config)
{
    if (config == NULL) {
        return;
    }

    *config = (RobotGaitConfig){
        .stride_length_mm = ROBOT_GAIT_MAX_STRIDE_MM,
        .swing_height_mm = 11,
        .turn_angle_deg = 9,
        .half_cycle_ms = ROBOT_GAIT_FAST_HALF_MS,
    };

    RobotKinematics_GetStandPose(&config->stand_pose);
}

static bool config_is_valid(const RobotGaitConfig *config)
{
    return config && config->stride_length_mm >= 10 &&
           config->stride_length_mm <= ROBOT_GAIT_MAX_STRIDE_MM &&
           config->swing_height_mm >= 5 && config->swing_height_mm <= 11 &&
           config->turn_angle_deg >= 3 && config->turn_angle_deg <= 9 &&
           config->half_cycle_ms >= ROBOT_GAIT_FAST_HALF_MS && config->half_cycle_ms <= 2000U;
}

esp_err_t RobotGait_Init(RobotGaitState *state, const RobotGaitConfig *config)
{
    if (state == NULL || !config_is_valid(config)) {
        return ESP_ERR_INVALID_ARG;
    }

    *state = (RobotGaitState){
        .config = *config,
        .current.half_cycle_ms = config->half_cycle_ms,
        .transition_ms = ROBOT_GAIT_TRANSITION_MS,
    };
    for (unsigned int leg = 0; leg < ROBOT_LEG_COUNT; leg++) {
        const float *angles =
            &config->stand_pose.angle_deg[leg * ROBOT_JOINTS_PER_LEG];
        esp_err_t err = RobotKinematics_JointAnglesToFoot(
            leg, angles, &state->stand_feet[leg]);
        if (err != ESP_OK) {
            return err;
        }
    }

    return ESP_OK;
}

static esp_err_t set_vector(RobotGaitState *state, const RobotGaitConfig *config,
                            float forward, float left, float turn, float speed)
{
    if (!state || !config_is_valid(config) || !isfinite(forward) || !isfinite(left) ||
        !isfinite(turn) || !isfinite(speed) || fabsf(forward) > 1 || fabsf(left) > 1 ||
        fabsf(turn) > 1 || speed < 0 || speed > 1) {
        return ESP_ERR_INVALID_ARG;
    }

    // Share a single reach budget between translation and yaw.
    float demand = hypotf(forward, left) + fabsf(turn);
    if (demand == 0 || speed == 0) {
        RobotGait_StopMotion(state);
        return ESP_OK;
    }
    float budget = fmaxf(1, demand);
    float scale = (0.40f + 0.60f * speed) / budget;
    // Sideways steps require more knee travel. Allow extra time at high speed
    // so the joint rate limiter does not keep the leg behind the tripod.
    float lateral_ms = 80.0f * speed * fabsf(left) / budget;
    float lift_mm = config->swing_height_mm - 2.0f * speed * speed;
    RobotGaitMotion target = {
        .stride_x_mm = forward * scale * config->stride_length_mm,
        // On this chassis a left command requires negative lateral travel in IK.
        .stride_y_mm = -left * scale * config->stride_length_mm,
        .turn_rad = turn * scale * config->turn_angle_deg * ROBOT_GAIT_RAD_PER_DEG,
        .foot_lift_mm = lift_mm * (0.65f + 0.35f * fminf(demand, 1)),
        .half_cycle_ms = config->half_cycle_ms + 680.0f * (1 - speed) + lateral_ms,
    };
    if (state->moving && target.stride_x_mm == state->target.stride_x_mm &&
        target.stride_y_mm == state->target.stride_y_mm &&
        target.turn_rad == state->target.turn_rad &&
        target.foot_lift_mm == state->target.foot_lift_mm &&
        target.half_cycle_ms == state->target.half_cycle_ms) {
        return ESP_OK;
    }
    state->start = state->current;
    if (!RobotGait_IsActive(state)) {
        state->start.half_cycle_ms = target.half_cycle_ms;
    }
    state->target = target;
    state->transition_ms = 0U;
    state->moving = true;
    return ESP_OK;
}

esp_err_t RobotGait_SetVector(RobotGaitState *state, float forward, float left,
                              float turn, float speed)
{
    if (!state) return ESP_ERR_INVALID_ARG;
    return set_vector(state, &state->config, forward, left, turn, speed);
}

esp_err_t RobotGait_SetMotion(RobotGaitState *state, const RobotGaitConfig *config,
                              RobotGaitDirection direction, bool cartesian)
{
    (void)cartesian; // All directions now use the same Cartesian path.
    static const int8_t axes[][3] = {
        {1,0,0}, {-1,0,0}, {0,0,1}, {0,0,-1}, {0,1,0}, {0,-1,0}
    };
    if ((unsigned)direction > ROBOT_GAIT_STRAFE_RIGHT) return ESP_ERR_INVALID_ARG;
    const int8_t *v = axes[direction];
    return set_vector(state, config, v[0], v[1], v[2], 1.0f);
}

void RobotGait_StopMotion(RobotGaitState *state)
{
    if (!state->moving) {
        return;
    }

    state->start = state->current;
    state->target = (RobotGaitMotion){.half_cycle_ms = state->current.half_cycle_ms};
    state->transition_ms = 0U;
    state->moving = false;
}

bool RobotGait_IsActive(const RobotGaitState *state)
{
    return state->moving || state->transition_ms < ROBOT_GAIT_TRANSITION_MS;
}

static float interpolate(float start, float target, float fraction)
{
    return start + (target - start) * fraction;
}

static void advance_motion(RobotGaitState *state)
{
    if (state->transition_ms >= ROBOT_GAIT_TRANSITION_MS) {
        return;
    }

    state->transition_ms += ROBOT_MOTION_FRAME_MS;
    if (state->transition_ms >= ROBOT_GAIT_TRANSITION_MS) {
        state->current = state->target;
        return;
    }

    float fraction = RobotMotion_SmootherStep(
        (float)state->transition_ms / ROBOT_GAIT_TRANSITION_MS);
    const RobotGaitMotion *start = &state->start;
    const RobotGaitMotion *target = &state->target;
    state->current = (RobotGaitMotion){
        .stride_x_mm = interpolate(start->stride_x_mm, target->stride_x_mm, fraction),
        .stride_y_mm = interpolate(start->stride_y_mm, target->stride_y_mm, fraction),
        .turn_rad = interpolate(start->turn_rad, target->turn_rad, fraction),
        .foot_lift_mm = interpolate(start->foot_lift_mm, target->foot_lift_mm, fraction),
        .half_cycle_ms = interpolate(start->half_cycle_ms, target->half_cycle_ms, fraction),
    };
}

typedef struct {
    float offset;
    float lift;
    float sine;
    float cosine;
} TripodFrame;

static esp_err_t cartesian_leg_pose(const RobotGaitState *state, RobotLegId leg,
                                    const TripodFrame *frame, float *angles)
{
    const RobotGaitMotion *motion = &state->current;
    RobotPoint3f foot = state->stand_feet[leg];

    float rotated_x = foot.x_mm * frame->cosine - foot.y_mm * frame->sine;
    foot.y_mm = foot.x_mm * frame->sine + foot.y_mm * frame->cosine;
    foot.x_mm = rotated_x + motion->stride_x_mm * frame->offset;
    foot.y_mm += motion->stride_y_mm * frame->offset;
    foot.z_mm += motion->foot_lift_mm * frame->lift;
    return RobotKinematics_FootToJointAnglesFloat(leg, foot, angles);
}

// Integral of a smoothstep velocity ramp, constant-speed cruise and mirrored
// deceleration. Spread the swing over the frame budget instead of concentrating
// most of the joint travel near mid-step. ramp is a fraction in (0, 0.5).
static float swing_progress(float t, float ramp)
{
    float edge = fminf(t, 1.0f - t);
    float distance = edge - 0.5f * ramp;
    if (edge < ramp) {
        float u = edge / ramp;
        distance = edge * u * u * (1.0f - 0.5f * u);
    }
    distance /= 1.0f - ramp;
    return t < 0.5f ? distance : 1.0f - distance;
}

esp_err_t RobotGait_Update(RobotGaitState *state, RobotPose *pose)
{
    if (state == NULL || pose == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    advance_motion(state);
    *pose = state->config.stand_pose;

    if (!RobotGait_IsActive(state)) {
        state->phase = 0.0f;
        return ESP_OK;
    }

    bool tripod_a_swings = state->phase < 1.0f;
    float progress = tripod_a_swings ? state->phase : state->phase - 1.0f;
    float eased = swing_progress(progress, 0.20f);
    float lift_phase = 2.0f * fminf(progress, 1.0f - progress);
    const RobotGaitMotion *motion = &state->current;

    /*
     * Matching endpoint velocities keep the body moving as the tripods swap.
     * A brief backswing allows the lifted feet to reverse without a jerk.
     */
    TripodFrame swing = {
        .offset = 2.0f * eased - progress - 0.5f,
        .lift = swing_progress(lift_phase, 0.15f),
        .cosine = 1.0f,
    };
    TripodFrame support = {
        .offset = 0.5f - progress,
        .cosine = 1.0f,
    };
    if (motion->turn_rad != 0.0f) {
        swing.sine = sinf(motion->turn_rad * swing.offset);
        swing.cosine = cosf(motion->turn_rad * swing.offset);
        support.sine = sinf(motion->turn_rad * support.offset);
        support.cosine = cosf(motion->turn_rad * support.offset);
    }

    for (unsigned int leg = 0; leg < ROBOT_LEG_COUNT; leg++) {
        const TripodFrame *frame = s_tripod_a[leg] == tripod_a_swings ? &swing : &support;
        float *angles = &pose->angle_deg[leg * ROBOT_JOINTS_PER_LEG];
        esp_err_t err = cartesian_leg_pose(state, leg, frame, angles);
        if (err != ESP_OK) return err;
    }

    state->phase += ROBOT_MOTION_FRAME_MS / motion->half_cycle_ms;
    if (state->phase >= 2.0f) {
        state->phase -= 2.0f;
    }
    return ESP_OK;
}

static esp_err_t run_gait(const RobotGaitConfig *config, RobotGaitDirection direction,
                          bool cartesian, uint32_t cycles,
                          const volatile bool *keep_running)
{
    RobotGaitState state;
    esp_err_t err = RobotGait_Init(&state, config);
    if (err != ESP_OK) {
        return err;
    }

    err = RobotGait_SetMotion(&state, config, direction, cartesian);
    if (err != ESP_OK || (keep_running != NULL && !*keep_running)) {
        return err;
    }
    err = RobotLegMotion_MoveTo(&config->stand_pose, 1000U);
    if (err != ESP_OK) {
        return err;
    }

    TickType_t frame_tick = xTaskGetTickCount();
    while (RobotGait_IsActive(&state)) {
        if (keep_running != NULL && !*keep_running) {
            RobotGait_StopMotion(&state);
        }

        float phase = state.phase;
        RobotPose pose;
        err = RobotGait_Update(&state, &pose);
        if (err == ESP_OK) {
            err = RobotLegMotion_ApplyPose(&pose);
        }
        if (err != ESP_OK) {
            return err;
        }

        if (cycles > 0U && state.phase < phase && --cycles == 0U) {
            RobotGait_StopMotion(&state);
        }
        if (xTaskDelayUntil(&frame_tick, pdMS_TO_TICKS(ROBOT_MOTION_FRAME_MS)) == pdFALSE) {
            frame_tick = xTaskGetTickCount();
        }
    }
    return ESP_OK;
}

esp_err_t RobotGait_RunTripod(const RobotGaitConfig *config, uint32_t cycles)
{
    if (cycles == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    return run_gait(config, ROBOT_GAIT_FORWARD, false, cycles, NULL);
}

esp_err_t RobotGait_RunContinuous(const RobotGaitConfig *config,
                                 RobotGaitDirection direction,
                                 const volatile bool *keep_running)
{
    if (keep_running == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return run_gait(config, direction, false, 0U, keep_running);
}

esp_err_t RobotGait_RunCartesianContinuous(const RobotGaitConfig *config,
                                          RobotGaitDirection direction,
                                          const volatile bool *keep_running)
{
    if (keep_running == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return run_gait(config, direction, true, 0U, keep_running);
}
