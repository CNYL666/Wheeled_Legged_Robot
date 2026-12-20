/**
 * @file    app_communication_task.c
 * @brief   云台-底盘板间通信任务体（A_APP，未注册/未实装）
 * @note    适配自 Communication_Task.c：周期发反馈帧 / 收控制帧 /
 *          丢控保护逻辑收口于 C_Device 的 Communication_Port_PollOnce；
 *          未加入 s_app_task_table。
 */
#include "app_tasks.h"
#include "osal_time.h"
#include "communication_port.h"

#define CHASSIS_COMM_START_DELAY_MS  (100u)

void Communication_Task(void *argument)
{
    uint32_t last_wake_ms;

    (void)argument;
    (void)Osal_Time_DelayMs(CHASSIS_COMM_START_DELAY_MS);
    if (Communication_Port_Init() != 0u) {
        return;
    }

    last_wake_ms = Osal_Time_GetMs();
    for (;;) {
        Communication_Port_PollOnce();
        (void)Osal_Time_DelayUntilMs(&last_wake_ms,
                                     CHASSIS_COMM_TASK_PERIOD_MS);
    }
}
