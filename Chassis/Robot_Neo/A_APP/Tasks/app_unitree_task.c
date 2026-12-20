/**
 * @file    app_unitree_task.c
 * @brief   宇树 GO-M8010-6 轮毂电机任务体（A_APP，未注册/未实装）
 * @note    适配自 Unitree_Driver_Task.c 的 200Hz 周期体；未加入 s_app_task_table。
 */
#include "app_tasks.h"
#include "osal_time.h"
#include "unitree_driver.h"

void Unitree_Task(void *argument)
{
    uint32_t last_wake_ms;

    (void)argument;
    if (Unitree_Driver_Init() != 0u) {
        return;
    }

    last_wake_ms = Osal_Time_GetMs();
    for (;;) {
        Unitree_Driver_PollOnce();
        (void)Osal_Time_DelayUntilMs(&last_wake_ms, UNITREE_TASK_PERIOD_MS);
    }
}
