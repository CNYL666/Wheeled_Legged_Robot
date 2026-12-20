/**
 * @file    robot_hal_wheel_motor.c
 * @brief   轮毂电机 HAL 实现（B_RobotAL 被动库）
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "kalman_filter_single_channel.h"
#include "robot_hal_wheel_motor.h"

/* 参考版 Port：200Hz Q=5e-4 R=0.3，减速比换算在驱动侧完成，本层只做滤波 */
#define WHEEL_KF_INIT_P    (5.0f)
#define WHEEL_KF_Q         (0.0005f)
#define WHEEL_KF_R         (0.3f)

static robot_hal_wheel_motor_t s_wheel;
static KalmanFilter_SingleChannel_t s_wheel_kf[ROBOT_WHEEL_NUM];

void Robot_HAL_WheelMotor_ReadRaw(uint8_t id, robot_wheel_raw_fb_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (id >= (uint8_t)ROBOT_WHEEL_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_wheel.raw_fb[id];
    Osal_Critical_Exit(state);
}

void Robot_HAL_WheelMotor_ReadAll(robot_hal_wheel_motor_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_wheel;
    Osal_Critical_Exit(state);
}

void Robot_HAL_WheelMotor_WriteCmd(uint8_t id, const robot_wheel_cmd_t *cmd)
{
    osal_critical_state_t state;

    if ((cmd == NULL) || (id >= (uint8_t)ROBOT_WHEEL_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    s_wheel.direct_cmd[id] = *cmd;
    Osal_Critical_Exit(state);
}

void Robot_HAL_WheelMotor_Reset(void)
{
    osal_critical_state_t state;
    uint8_t i;

    state = Osal_Critical_Enter();
    memset(&s_wheel, 0, sizeof(s_wheel));
    for (i = 0u; i < (uint8_t)ROBOT_WHEEL_NUM; i++) {
        KalmanFilter_Single_Init(&s_wheel_kf[i], 0.0f, WHEEL_KF_INIT_P,
                                 WHEEL_KF_Q, WHEEL_KF_R);
    }
    Osal_Critical_Exit(state);
}

void Robot_HAL_WheelMotor_Port_Update(const robot_wheel_raw_fb_t fb[ROBOT_WHEEL_NUM],
                                      float dt_s)
{
    osal_critical_state_t state;
    uint8_t i;

    if (fb == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    for (i = 0u; i < (uint8_t)ROBOT_WHEEL_NUM; i++) {
        s_wheel.raw_fb[i] = fb[i];
        s_wheel.vel_filtered_rad_s[i] =
            KalmanFilter_Single_Update(&s_wheel_kf[i], fb[i].vel_rad_s, dt_s);
    }
    Osal_Critical_Exit(state);
}

void Robot_HAL_WheelMotor_Port_GetCmd(uint8_t id, robot_wheel_cmd_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (id >= (uint8_t)ROBOT_WHEEL_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_wheel.direct_cmd[id];
    Osal_Critical_Exit(state);
}
