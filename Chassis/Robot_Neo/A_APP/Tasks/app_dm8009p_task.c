/**
 * @file    app_dm8009p_task.c
 * @brief   DM-J8009P-2EC 髋电机任务体（A_APP，未注册/未实装）
 * @note    适配自 DM8009p_Driver_Task.c 的周期体。按 Robot_Neo 规则本层可
 *          通过 OSAL 使用周期调度，但本任务未加入 s_app_task_table，
 *          启动流程不会创建它；Init/PollOnce 均为被动 API。
 */
#include "app_tasks.h"
#include "osal_time.h"
#include "dm8009p_driver.h"

void Dm8009p_Task(void *argument)
{
    uint32_t last_wake_ms;

    (void)argument;
    if (Dm8009p_Driver_Init() != 0u) {
        return;
    }

    last_wake_ms = Osal_Time_GetMs();
    for (;;) {
        Dm8009p_Driver_PollOnce();
        (void)Osal_Time_DelayUntilMs(&last_wake_ms, DM8009P_TASK_PERIOD_MS);
    }
}
