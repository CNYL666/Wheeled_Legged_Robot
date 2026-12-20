/**
 * @file    app_terminal_task.c
 * @brief   Terminal 周期打印任务体（A_APP，未注册/未实装）
 * @note    适配自 Terminal_Printf_Task.c：本任务是唯一调用 Terminal_Printf
 *          的上下文，信号量等待只阻塞自身。跨模块 extern 全局改为 B 层
 *          只读快照 API；未加入 s_app_task_table。
 */
#include "app_tasks.h"
#include "osal_time.h"
#include "terminal.h"
#include "robot_hal_wheel_motor.h"
#include "robot_hal_communication.h"

#define TERM_PRINTF_PERIOD_MS  (10u)

void Terminal_Printf_Task(void *argument)
{
    Terminal_Handle_t *hTerm = (Terminal_Handle_t *)argument;
    uint32_t last_wake_ms;

    (void)Osal_Time_DelayMs(100u);   /* 等本实例 RX 首次挂载完成 */
    if (hTerm == NULL) {
        hTerm = Terminal_GetUart1Handle();
    }

    last_wake_ms = Osal_Time_GetMs();
    for (;;) {
        robot_hal_wheel_motor_t wheel;
        Chassis_Control_Frame_t ctrl;

        Robot_HAL_WheelMotor_ReadAll(&wheel);
        Robot_HAL_Communication_ReadControl(&ctrl);

        (void)Terminal_Printf(hTerm,
                              "%d,%d,%.3f,%.3f\n",
                              (int)ctrl.Chassis_Mode,
                              (int)ctrl.Move_Speed_Ratio,
                              (double)wheel.vel_filtered_rad_s[ROBOT_WHEEL_RIGHT],
                              (double)wheel.vel_filtered_rad_s[ROBOT_WHEEL_LEFT]);

        (void)Osal_Time_DelayUntilMs(&last_wake_ms, TERM_PRINTF_PERIOD_MS);
    }
}
