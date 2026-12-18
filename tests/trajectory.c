#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_gait.h"

uint32_t ticks;

static void check_turn(const RobotGaitConfig *config, int sign)
{
    RobotGaitState s;
    RobotPose pose;
    assert(!RobotGait_Init(&s, config));
    RobotGaitDirection dir = sign > 0 ? ROBOT_GAIT_TURN_LEFT : ROBOT_GAIT_TURN_RIGHT;
    assert(!RobotGait_SetMotion(&s, config, dir, true));
    assert(sign * s.target.turn_rad > 0);
    assert(!RobotGait_SetVector(&s, 0, 0, sign, 1));
    // During the first half-cycle the right middle foot is supporting the
    // body. Its angular motion relative to the body must oppose body yaw.
    for (int i = 0; i < 14; i++) assert(!RobotGait_Update(&s, &pose));
    int leg = ROBOT_LEG_RIGHT_MIDDLE;
    RobotPoint3f a, b;
    assert(!RobotKinematics_JointAnglesToFoot(leg, &pose.angle_deg[3*leg], &a));
    assert(!RobotGait_Update(&s, &pose));
    assert(!RobotKinematics_JointAnglesToFoot(leg, &pose.angle_deg[3*leg], &b));
    assert(fabsf(a.z_mm - s.stand_feet[leg].z_mm) < .001f);
    assert(sign * (a.x_mm * b.y_mm - a.y_mm * b.x_mm) < 0);
    assert(!RobotGait_SetVector(&s, 1, 0, sign, 1));
    assert(sign * s.target.turn_rad > 0 && s.target.stride_x_mm > 0);
}

static void check_strafe(const RobotGaitConfig *config, int left)
{
    RobotGaitState s;
    RobotPose pose;
    assert(!RobotGait_Init(&s, config));
    RobotGaitDirection dir = left > 0 ? ROBOT_GAIT_STRAFE_LEFT : ROBOT_GAIT_STRAFE_RIGHT;
    assert(!RobotGait_SetMotion(&s, config, dir, true));
    assert(s.target.stride_y_mm == -left * config->stride_length_mm);
    assert(!RobotGait_SetVector(&s, 0, left, 0, 1));
    assert(s.target.half_cycle_ms == 480 && s.target.turn_rad == 0);
    // A supporting foot travels opposite to the commanded IK stride.
    int leg = ROBOT_LEG_RIGHT_MIDDLE;
    RobotPoint3f a, b;
    for (int i = 0; i < 14; i++) assert(!RobotGait_Update(&s, &pose));
    assert(!RobotKinematics_JointAnglesToFoot(leg, &pose.angle_deg[3*leg], &a));
    assert(!RobotGait_Update(&s, &pose));
    assert(!RobotKinematics_JointAnglesToFoot(leg, &pose.angle_deg[3*leg], &b));
    assert(fabsf(b.x_mm - a.x_mm) < .001f);
    assert(fabsf(b.y_mm - a.y_mm - left * 1.5f) < .001f);
    for (int forward = -1; forward <= 1; forward += 2) {
        for (int yaw = -1; yaw <= 1; yaw++) {
            assert(!RobotGait_SetVector(&s, forward, left, yaw, 1));
            assert(forward * s.target.stride_x_mm > 0 && left * s.target.stride_y_mm < 0);
            assert(yaw ? yaw * s.target.turn_rad > 0 : s.target.turn_rad == 0);
        }
    }
}

int main(void)
{
    RobotGaitConfig config;
    RobotGaitState state;
    RobotPose p;
    RobotGait_GetDefaultConfig(&config);
    check_turn(&config, 1);
    check_turn(&config, -1);
    check_strafe(&config, 1);
    check_strafe(&config, -1);
    assert(RobotGait_Init(&state, &config) == ESP_OK);
    assert(RobotJoint_GetCalibration(ROBOT_JOINT_RIGHT_REAR_2)->neutral_pulse_us == 1450);
    for (int leg = 0; leg < 6; leg++) {
        RobotPoint3f foot = state.stand_feet[leg], check;
        float angles[3];
        foot.z_mm += 10;
        assert(!RobotKinematics_FootToJointAnglesFloat(leg, foot, angles));
        assert(angles[1] < -30);
        assert(!RobotKinematics_JointAnglesToFoot(leg, angles, &check));
        assert(fabsf(check.z_mm - foot.z_mm) < 0.001f);
    }
    uint16_t pulse;
    for (int j = 0; j < 18; j++) {
        const RobotJointCalibration *cal = RobotJoint_GetCalibration(j);
        assert(RobotJoint_AngleToPulseUs(j, cal->min_angle_deg - 1, &pulse) != ESP_OK);
        assert(RobotJoint_AngleToPulseUs(j, cal->max_angle_deg + 1, &pulse) != ESP_OK);
    }
    float previous = 0;
    for (int speed = 10; speed <= 100; speed++) {
        assert(!RobotGait_SetVector(&state, 1, 0, 0, speed / 100.f));
        float mm_s = 1000.f * state.target.stride_x_mm / state.target.half_cycle_ms;
        assert(mm_s > previous);
        if (speed == 10) assert(mm_s > 15 && mm_s < 18);
        previous = mm_s;
    }
    assert(fabsf(previous - 90.f) < .01f);
    assert(!RobotGait_Init(&state, &config));
    // With a steady forward command, every stance foot must advance the
    // same distance in body coordinates, including the two middle legs.
    assert(!RobotGait_SetVector(&state, 1, 0, 0, 1));
    for (int i = 0; i < 31; i++) assert(!RobotGait_Update(&state, &p));
    RobotPose before = p;
    assert(!RobotGait_Update(&state, &p));
    int support = 0;
    for (int leg = 0; leg < 6; leg++) {
        RobotPoint3f a, b;
        assert(!RobotKinematics_JointAnglesToFoot(leg, &before.angle_deg[3*leg], &a));
        assert(!RobotKinematics_JointAnglesToFoot(leg, &p.angle_deg[3*leg], &b));
        if (fabsf(a.z_mm - state.stand_feet[leg].z_mm) < .001f) {
            support++;
            assert(fabsf(b.x_mm - a.x_mm + 90.f * ROBOT_MOTION_FRAME_MS / 1000) < .001f);
            assert(fabsf(a.y_mm - b.y_mm) < .001f);
        } else {
            assert(fabsf(a.z_mm - state.stand_feet[leg].z_mm - 9) < .001f);
        }
    }
    assert(support == 3);
    float low[3] = {100,100,100}, high[3] = {-100,-100,-100};
    int count = 0, failed = 0;
    for (int v = 1; v <= 4; v++)
    for (int a = 0; a <= 36; a++)
    for (int t = -4; t <= 4; t++) {
        for (int frame = 0; frame < 130; frame++) {
            assert(!RobotGait_SetVector(&state, a==36 ? 0 : cosf(a*0.174533f),
                                        a==36 ? 0 : sinf(a*0.174533f),
                                        t/4.f, v/4.f));
            assert(!RobotGait_Update(&state, &p));
            count++;
            for (int j = 0; j < 18; j++) {
                float d = p.angle_deg[j];
                low[j%3] = fminf(low[j%3], d);
                high[j%3] = fmaxf(high[j%3], d);
                uint16_t us;
                if (RobotJoint_AngleToPulseUs(j, d, &us)) failed++;
            }
        }
    }
    RobotGait_StopMotion(&state);
    for (int i = 0; i < 12; i++) assert(!RobotGait_Update(&state, &p));
    assert(!RobotGait_IsActive(&state));
    for (int j = 0; j < 18; j++) assert(p.angle_deg[j] == config.stand_pose.angle_deg[j]);
    printf("%d frames, %d violations\n", count, failed);
    for (int j = 0; j < 3; j++) printf("axis %d %.2f .. %.2f\n", j+1, low[j], high[j]);
    return failed != 0;
}
