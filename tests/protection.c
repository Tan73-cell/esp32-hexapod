#include <assert.h>
#include <stdio.h>
#include "../main/robot_control.c"

TickType_t ticks;
extern int writes, disable_calls, failures, init_calls, off_error;

int main(int argc, char **argv)
{
    RobotGaitConfig config;
    RobotGait_GetDefaultConfig(&config);
    failures = argc > 1 ? 3 : 2;
    if (argc > 1) {
        (void)argv;
        off_error = ESP_ERR_TIMEOUT;
        assert(RobotControl_Init(&config) != ESP_OK);
        assert(status.failed_board == 0x40 && init_calls == 4);
        assert(status.mode == ROBOT_FAULT && !status.off_confirmed);
        assert(!RobotControl_Arm(1, 1) && !writes && disable_calls == 3);
        puts("Failed startup locked, both boards attempted, shutdown unconfirmed");
        return 0;
    }
    assert(!RobotControl_Init(&config));
    assert(init_calls == 4 && !writes && status.off_confirmed);
    assert(!RobotControl_Drive(1, 1, 100, 0, 0, 100));
    assert(RobotControl_Arm(1, 1));
    assert(!RobotControl_Arm(2, 1));
    for (int i = 0; i < 123; i++, ticks += 20) {
        if (!(i%5)) assert(RobotControl_Arm(1, 1));
        assert(!motion_step());
        if (i < 48) assert(writes == 3 * (1 + i/8));
    }
    assert(status.mode == ROBOT_READY && status.epoch == 2);
    assert(!RobotControl_Drive(1, 1, 100, 0, 0, 100));
    assert(!RobotControl_Drive(1, 2, 101, 0, 0, 100));
    ticks = UINT32_MAX - 100;
    assert(RobotControl_Drive(1, 2, 100, 0, 0, 100));
    assert(!RobotControl_Drive(2, 2, -100, 0, 0, 100));
    RobotControl_Stop(2);
    for (int i = 0; i < 23; i++, ticks += 20) {
        assert(!motion_step());
        assert(RobotControl_Status().mode == ROBOT_WALKING);
    }
    assert(!RobotControl_Drive(1, 2, 0, 100, 0, 100));
    assert(status.mode == ROBOT_STOPPING);
    for (int i = 0; i < 24; i++) assert(!motion_step());
    assert(status.mode == ROBOT_READY);
    RobotPose last, pose;
    // Check the actual filtered output in the middle of a full-speed stance.
    for (int i = 0; i < 33; i++, ticks += 20) {
        assert(RobotControl_Drive(1, 3, 100, 0, 0, 100));
        assert(!motion_step());
        if (i == 31) RobotLegMotion_GetPose(&last);
    }
    RobotLegMotion_GetPose(&pose);
    RobotPoint3f a, b;
    assert(!RobotKinematics_JointAnglesToFoot(ROBOT_LEG_RIGHT_FRONT, last.angle_deg, &a));
    assert(!RobotKinematics_JointAnglesToFoot(ROBOT_LEG_RIGHT_FRONT, pose.angle_deg, &b));
    float speed = (a.x_mm - b.x_mm) * 1000 / ROBOT_MOTION_FRAME_MS;
    printf("Filtered mid-stance estimate: %.2f mm/s\n", speed);
    assert(speed > 88 && speed < 92);
    RobotLegMotion_GetPose(&last);
    for (int i = 0; i < 2500; i++, ticks += 20) {
        int d = i % 31 < 15 ? 100 : -100;
        assert(RobotControl_Drive(1, 3, d, d, -d, 100));
        assert(!motion_step());
        RobotLegMotion_GetPose(&pose);
        for (int j = 0; j < 18; j++) assert(fabsf(pose.angle_deg[j]-last.angle_deg[j]) <= MAX_STEP_DEG+.001f);
        last = pose;
    }
    failures = 1;
    control_task(NULL);
    assert(status.mode == ROBOT_FAULT && disable_calls == 1 && status.off_confirmed);
    assert(!RobotControl_Arm(1, status.epoch));
    status.mode = ROBOT_ARMING;
    RobotControl_EmergencyStop();
    control_task(NULL);
    assert(status.mode == ROBOT_HALTED && disable_calls == 2);
    assert(!RobotControl_Drive(1, status.epoch, 100, 0, 0, 100));
    puts("Retries, enable, ownership, rollover timeout, slew, write fault, E-stop OK");
}
