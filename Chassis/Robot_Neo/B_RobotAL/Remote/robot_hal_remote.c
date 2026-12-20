/**
 * @file    robot_hal_remote.c
 * @brief   遥控器 HAL 实现（B_RobotAL 被动库）
 * @note    分类映射、方向取号、归一化、online 判定逐行对齐参考版
 *          Robot_HAL_Remote_Port.c，临界区改为 OSAL。
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "robot_hal_remote.h"

static robot_hal_remote_t s_remote;

/** 居中后计数值 -> 归一化 [-1,1]（纯比例除法 + 限幅） */
static float s_remote_norm_clamp(int16_t raw, float half)
{
    float v = (float)raw / half;
    if (v > 1.0f)  { return 1.0f; }
    if (v < -1.0f) { return -1.0f; }
    return v;
}

/** DBUS 拨杆原始档位 -> -1/0/1 */
static int8_t s_remote_dbus_sw_pos(uint8_t sw)
{
    switch (sw) {
        case ROBOT_RC_DBUS_SW_UP:   return 1;
        case ROBOT_RC_DBUS_SW_DOWN: return -1;
        default:                    return 0;
    }
}

void Robot_HAL_Remote_ReadAll(robot_hal_remote_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) { return; }
    state = Osal_Critical_Enter();
    *out = s_remote;
    Osal_Critical_Exit(state);
}

void Robot_HAL_Remote_ReadStick(uint8_t id, robot_rc_stick_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (id >= (uint8_t)ROBOT_RC_STICK_NUM)) { return; }
    state = Osal_Critical_Enter();
    *out = s_remote.stick[id];
    Osal_Critical_Exit(state);
}

void Robot_HAL_Remote_ReadSwitch(uint8_t id, robot_rc_switch_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (id >= (uint8_t)ROBOT_RC_SW_NUM)) { return; }
    state = Osal_Critical_Enter();
    *out = s_remote.sw[id];
    Osal_Critical_Exit(state);
}

void Robot_HAL_Remote_ReadKnob(uint8_t id, robot_rc_knob_t *out)
{
    osal_critical_state_t state;

    if ((out == NULL) || (id >= (uint8_t)ROBOT_RC_KNOB_NUM)) { return; }
    state = Osal_Critical_Enter();
    *out = s_remote.knob[id];
    Osal_Critical_Exit(state);
}

void Robot_HAL_Remote_Port_Update(const robot_hal_remote_raw_t *raw)
{
    osal_critical_state_t state;
    float half;
    uint8_t i;

    if (raw == NULL) { return; }
    state = Osal_Critical_Enter();

    half = (raw->is_sbus != 0u) ? ROBOT_RC_SBUS_HALF_RANGE
                                : ROBOT_RC_DBUS_HALF_RANGE;

    /* —— 数据赋值：按实测通道分类 —— */
    s_remote.stick[ROBOT_RC_STICK_RIGHT].x_raw = raw->ch[0];
    s_remote.stick[ROBOT_RC_STICK_RIGHT].y_raw = raw->ch[1];
    s_remote.stick[ROBOT_RC_STICK_LEFT ].x_raw = raw->ch[3];
    s_remote.stick[ROBOT_RC_STICK_LEFT ].y_raw = raw->ch[2];

    if (raw->is_sbus != 0u) {
        for (i = 0u; i < (uint8_t)ROBOT_RC_SW_NUM; i++) {
            s_remote.sw[i].pos = (int8_t)raw->ch[4u + i];
        }
        s_remote.knob[ROBOT_RC_KNOB_VRA].raw = raw->ch[8];
        s_remote.knob[ROBOT_RC_KNOB_VRB].raw = raw->ch[9];
    } else {
        s_remote.sw[ROBOT_RC_SW_A].pos = s_remote_dbus_sw_pos(raw->s1);
        s_remote.sw[ROBOT_RC_SW_B].pos = s_remote_dbus_sw_pos(raw->s2);
        s_remote.sw[ROBOT_RC_SW_C].pos = 0;
        s_remote.sw[ROBOT_RC_SW_D].pos = 0;
        s_remote.knob[ROBOT_RC_KNOB_VRA].raw = 0;
        s_remote.knob[ROBOT_RC_KNOB_VRB].raw = 0;
    }

    /* —— 数据处理：raw -> [-1,1] 归一化 —— */
    s_remote.stick[ROBOT_RC_STICK_RIGHT].x =
        s_remote_norm_clamp(s_remote.stick[ROBOT_RC_STICK_RIGHT].x_raw, half);
    s_remote.stick[ROBOT_RC_STICK_RIGHT].y =
        s_remote_norm_clamp(s_remote.stick[ROBOT_RC_STICK_RIGHT].y_raw, half);
    s_remote.stick[ROBOT_RC_STICK_LEFT ].x =
        s_remote_norm_clamp(s_remote.stick[ROBOT_RC_STICK_LEFT ].x_raw, half);
    s_remote.stick[ROBOT_RC_STICK_LEFT ].y =
        s_remote_norm_clamp(s_remote.stick[ROBOT_RC_STICK_LEFT ].y_raw, half);
    s_remote.knob[ROBOT_RC_KNOB_VRA].norm =
        s_remote_norm_clamp(s_remote.knob[ROBOT_RC_KNOB_VRA].raw, half);
    s_remote.knob[ROBOT_RC_KNOB_VRB].norm =
        s_remote_norm_clamp(s_remote.knob[ROBOT_RC_KNOB_VRB].raw, half);

    /* —— 在线标志 —— */
    if (raw->is_sbus != 0u) {
        s_remote.online = (uint8_t)((raw->valid != 0u) &&
                                    (raw->failsafe == 0u) &&
                                    (raw->frame_lost == 0u));
    } else {
        s_remote.online = (uint8_t)((raw->valid != 0u) ? 1u : 0u);
    }

    Osal_Critical_Exit(state);
}

void Robot_HAL_Remote_Port_Clear(void)
{
    osal_critical_state_t state = Osal_Critical_Enter();
    memset(&s_remote, 0, sizeof(s_remote));
    Osal_Critical_Exit(state);
}
