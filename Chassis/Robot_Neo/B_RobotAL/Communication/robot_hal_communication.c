/**
 * @file    robot_hal_communication.c
 * @brief   云台-底盘通信 HAL 实现（B_RobotAL 被动库）
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "robot_hal_communication.h"

static Chassis_Control_Frame_t  s_ctrl_frame;
static Chassis_Feedback_Frame_t s_fb_frame;

void Robot_HAL_Communication_ReadControl(Chassis_Control_Frame_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) { return; }
    state = Osal_Critical_Enter();
    *out = s_ctrl_frame;
    Osal_Critical_Exit(state);
}

void Robot_HAL_Communication_WriteFeedback(const Chassis_Feedback_Frame_t *in)
{
    osal_critical_state_t state;

    if (in == NULL) { return; }
    state = Osal_Critical_Enter();
    s_fb_frame = *in;
    Osal_Critical_Exit(state);
}

void Robot_HAL_Communication_WriteControl(const Chassis_Control_Frame_t *in)
{
    osal_critical_state_t state;

    if (in == NULL) { return; }
    state = Osal_Critical_Enter();
    s_ctrl_frame = *in;
    Osal_Critical_Exit(state);
}

void Robot_HAL_Communication_ReadFeedback(Chassis_Feedback_Frame_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) { return; }
    state = Osal_Critical_Enter();
    *out = s_fb_frame;
    Osal_Critical_Exit(state);
}

void Robot_HAL_Communication_Reset(void)
{
    osal_critical_state_t state = Osal_Critical_Enter();
    memset(&s_ctrl_frame, 0, sizeof(s_ctrl_frame));
    memset(&s_fb_frame, 0, sizeof(s_fb_frame));
    Osal_Critical_Exit(state);
}

uint16_t Robot_HAL_Communication_Port_TxData(uint8_t *out_payload)
{
    osal_critical_state_t state;

    if (out_payload == NULL) { return 0u; }
    state = Osal_Critical_Enter();
    memcpy(out_payload, &s_fb_frame, CHASSIS_FEEDBACK_FRAME_LEN);
    Osal_Critical_Exit(state);
    return (uint16_t)CHASSIS_FEEDBACK_FRAME_LEN;
}
