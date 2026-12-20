/**
 * @file    robot_hal_hip_motor.c
 * @brief   髋关节电机 HAL 实现（B_RobotAL 被动库）
 * @note    参考 Robot_HAL_HipMotor.c + Robot_HAL_HipMotor_Port.c 的建模公式，
 *          临界区改为 OSAL；机械限位常量集中于此（仅本层使用）。
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "robot_hal_hip_motor.h"

/*==================== 全局唯一实例（BSS 零初始化） ====================*/
static robot_hal_hip_motor_t s_hip;

/*==================== 机械常量（参考版逐行对齐，rad / deg） ====================*/
#define HIP_RAD2DEG            (57.29577951308232f)
#define HIP_HORIZONTAL_DEG     (0.0f)   /* CHASSIS_LimitUp_Horizontal_Angle_Deg，未实装取 0 */
#define HIP_LIMIT_TRAVEL_DEG   (70.0f)

static const float s_hip_limit_up_rad[ROBOT_HIP_NUM] = {
     0.4438f,  -0.3359f,  -0.7807f,  -1.1141f
};
static const float s_hip_limit_down_rad[ROBOT_HIP_NUM] = {
    -0.9195f,   1.0271f,  -2.1674f,   0.2607f
};
static const float s_hip_limit_min_rad[ROBOT_HIP_NUM] = {
    -0.9195f,  -0.3359f,  -2.1674f,  -1.1141f
};
static const float s_hip_limit_max_rad[ROBOT_HIP_NUM] = {
     0.4438f,   1.0271f,  -0.7807f,   0.2607f
};

static uint8_t s_hip_rx_ok[ROBOT_HIP_NUM];

/*==================== 上层只读 API ====================*/
void Robot_HAL_HipMotor_ReadModel(robot_hip_model_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_hip.model;
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_ReadRaw(uint8_t joint, robot_hip_raw_fb_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (joint >= (uint8_t)ROBOT_HIP_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_hip.raw_fb[joint];
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_ReadAll(robot_hal_hip_motor_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_hip;
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_WriteCmd(uint8_t joint, const robot_hip_cmd_t *cmd)
{
    osal_critical_state_t state;

    if ((cmd == NULL) || (joint >= (uint8_t)ROBOT_HIP_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    s_hip.direct_cmd[joint] = *cmd;
    Osal_Critical_Exit(state);
}

/*==================== 对接层 API ====================*/
void Robot_HAL_HipMotor_Reset(void)
{
    osal_critical_state_t state = Osal_Critical_Enter();
    memset(&s_hip, 0, sizeof(s_hip));
    memset(s_hip_rx_ok, 0, sizeof(s_hip_rx_ok));
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_Port_SetRxOk(uint8_t joint, uint8_t ok)
{
    osal_critical_state_t state;

    if (joint >= (uint8_t)ROBOT_HIP_NUM) {
        return;
    }
    state = Osal_Critical_Enter();
    s_hip_rx_ok[joint] = (ok != 0u) ? 1u : 0u;
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_Port_Update(const robot_hip_raw_fb_t fb[ROBOT_HIP_NUM])
{
    osal_critical_state_t state;
    uint8_t i;
    float horiz = HIP_HORIZONTAL_DEG;
    float fr_i, fl_i, rr_i, rl_i;
    robot_hip_model_t *mdl;

    if (fb == NULL) {
        return;
    }

    state = Osal_Critical_Enter();

    /* 1. 数据赋值 */
    for (i = 0u; i < (uint8_t)ROBOT_HIP_NUM; i++) {
        s_hip.raw_fb[i] = fb[i];
        s_hip.raw_fb[i].online = s_hip_rx_ok[i];
    }

    /* 2. 建模换算：raw(rad) -> model(deg)，公式与参考版逐行一致 */
    mdl = &s_hip.model;
    mdl->Front_Right_Deg_Limitup  = s_hip_limit_up_rad[ROBOT_HIP_FR] * HIP_RAD2DEG;
    mdl->Front_Left_Deg_Limitup   = s_hip_limit_up_rad[ROBOT_HIP_FL] * HIP_RAD2DEG;
    mdl->Rear_Right_Deg_Limitup   = s_hip_limit_up_rad[ROBOT_HIP_RR] * HIP_RAD2DEG;
    mdl->Rear_Left_Deg_Limitup    = s_hip_limit_up_rad[ROBOT_HIP_RL] * HIP_RAD2DEG;

    mdl->Front_Right_Deg_Limitdown = s_hip_limit_down_rad[ROBOT_HIP_FR] * HIP_RAD2DEG;
    mdl->Front_Left_Deg_Limitdown  = s_hip_limit_down_rad[ROBOT_HIP_FL] * HIP_RAD2DEG;
    mdl->Rear_Right_Deg_Limitdown  = s_hip_limit_down_rad[ROBOT_HIP_RR] * HIP_RAD2DEG;
    mdl->Rear_Left_Deg_Limitdown   = s_hip_limit_down_rad[ROBOT_HIP_RL] * HIP_RAD2DEG;

    fr_i = s_hip.raw_fb[ROBOT_HIP_FR].pos_rad * HIP_RAD2DEG
           - mdl->Front_Right_Deg_Limitup + horiz;
    fl_i = s_hip.raw_fb[ROBOT_HIP_FL].pos_rad * HIP_RAD2DEG
           - mdl->Front_Left_Deg_Limitup  - horiz;
    rr_i = s_hip.raw_fb[ROBOT_HIP_RR].pos_rad * HIP_RAD2DEG
           - mdl->Rear_Right_Deg_Limitup  - horiz;
    rl_i = s_hip.raw_fb[ROBOT_HIP_RL].pos_rad * HIP_RAD2DEG
           - mdl->Rear_Left_Deg_Limitup   + horiz;

    mdl->Model_Front_Left_Deg  = 180.0f - fl_i;
    mdl->Model_Rear_Left_Deg   = rl_i + 180.0f;
    mdl->Model_Front_Right_Deg = fr_i + 180.0f;
    mdl->Model_Rear_Right_Deg  = 180.0f - rr_i;

    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_Port_GetCmd(uint8_t joint, robot_hip_cmd_t *out)
{
    osal_critical_state_t state;
    float p_des;

    if ((out == NULL) || (joint >= (uint8_t)ROBOT_HIP_NUM)) {
        return;
    }
    state = Osal_Critical_Enter();
    *out = s_hip.direct_cmd[joint];

    /* 机械位置限位夹取：仅影响发送缓存，影子区保持原值 */
    p_des = out->p_des_rad;
    if (p_des > s_hip_limit_max_rad[joint]) {
        p_des = s_hip_limit_max_rad[joint];
    } else if (p_des < s_hip_limit_min_rad[joint]) {
        p_des = s_hip_limit_min_rad[joint];
    }
    out->p_des_rad = p_des;
    Osal_Critical_Exit(state);
}

void Robot_HAL_HipMotor_Port_CalibLimits(const float pos_rad[ROBOT_HIP_NUM])
{
    osal_critical_state_t state;
    robot_hip_model_t *mdl;

    if (pos_rad == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    mdl = &s_hip.model;

    mdl->Front_Left_Deg_Limitup   = pos_rad[ROBOT_HIP_FL] * HIP_RAD2DEG;
    mdl->Front_Right_Deg_Limitup  = pos_rad[ROBOT_HIP_FR] * HIP_RAD2DEG;
    mdl->Rear_Left_Deg_Limitup    = pos_rad[ROBOT_HIP_RL] * HIP_RAD2DEG;
    mdl->Rear_Right_Deg_Limitup   = pos_rad[ROBOT_HIP_RR] * HIP_RAD2DEG;

    mdl->Front_Left_Deg_Limitdown  = mdl->Front_Left_Deg_Limitup  + HIP_LIMIT_TRAVEL_DEG;
    mdl->Front_Right_Deg_Limitdown = mdl->Front_Right_Deg_Limitup - HIP_LIMIT_TRAVEL_DEG;
    mdl->Rear_Left_Deg_Limitdown   = mdl->Rear_Left_Deg_Limitup   - HIP_LIMIT_TRAVEL_DEG;
    mdl->Rear_Right_Deg_Limitdown  = mdl->Rear_Right_Deg_Limitup  + HIP_LIMIT_TRAVEL_DEG;

    Osal_Critical_Exit(state);
}
