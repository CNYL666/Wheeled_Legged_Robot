/**
 * @file    app_remote_task.c
 * @brief   遥控器统一任务体（A_APP，未注册/未实装）
 * @note    由原 app_sbus_task.c / app_dbus_task.c 合并而来，二者互斥、只保留一个
 *          remote 任务入口 Remote_Task。方案由 module_config.h 的
 *          USE_SBUS_OR_DBUS 编译期二选一：
 *            - SBUS 分支：新鲜度 / 预热窗 / 稳定门槛 / 帧有效四重门限；
 *            - DBUS 分支：仅新鲜度 + 帧有效（DBUS 无门限设计）。
 *          门限通过则灌 B 层遥控器 HAL，否则清零；未加入 s_app_task_table。
 */
#include "app_tasks.h"
#include "module_config.h"
#include "osal_time.h"
#include "bsp_uart.h"
#include "robot_hal_remote.h"

#if (REMOTE_USE_SBUS == 1)
#include "sbus.h"
#elif (REMOTE_USE_DBUS == 1)
#include "dbus.h"
#else
#error "未选定遥控方案：USE_SBUS_OR_DBUS 必须为 0(SBUS) 或 1(DBUS)"
#endif

#define REMOTE_TASK_PERIOD_MS (10u)

void Remote_Task(void *argument)
{
    uint32_t last_wake_ms;

    (void)argument;

#if (REMOTE_USE_SBUS == 1)
    Sbus_Init(BSP_UART_CH_0);   /* UART5 */
#elif (REMOTE_USE_DBUS == 1)
    Dbus_Init(BSP_UART_CH_0);   /* UART5 */
#endif
    (void)Osal_Time_DelayMs(50u);

    last_wake_ms = Osal_Time_GetMs();
    for (;;) {
        robot_hal_remote_raw_t raw;
        uint32_t now = Osal_Time_GetMs();
        uint8_t usable;

#if (REMOTE_USE_SBUS == 1)
        sbus_output_t out;
        uint8_t fresh, warmed;

        Sbus_GetOutput(&out);

        /* 门限 1：信号新鲜度 */
        fresh = (uint8_t)((out.last_frame_ms != 0u) &&
                          ((uint32_t)(now - out.last_frame_ms)
                               < (uint32_t)SBUS_SIGNAL_TIMEOUT_MS));
        /* 门限 2：上线预热窗 */
        warmed = (uint8_t)((out.online_edge_ms != 0u) &&
                           ((uint32_t)(now - out.online_edge_ms)
                                >= (uint32_t)SBUS_TX_WARMUP_MS));
        /* 门限 3/4：启动稳定门槛 + 帧有效 */
        usable = (uint8_t)(fresh && warmed &&
                           (out.init_stable_frames >= SBUS_INIT_STABLE_FRAMES) &&
                           (out.valid != 0u) &&
                           (out.failsafe == 0u) &&
                           (out.frame_lost == 0u));

        if (usable != 0u) {
            Sbus_BuildRemoteRaw(&raw);
        } else {
            Sbus_Poll();
        }
#elif (REMOTE_USE_DBUS == 1)
        dbus_output_t out;
        uint8_t fresh;

        Dbus_GetOutput(&out);
        fresh  = (uint8_t)((out.last_frame_ms != 0u) &&
                           ((uint32_t)(now - out.last_frame_ms)
                                < (uint32_t)DBUS_SIGNAL_TIMEOUT_MS));
        usable = (uint8_t)(fresh && (out.valid != 0u));

        if (usable != 0u) {
            Dbus_BuildRemoteRaw(&raw);
        } else {
            Dbus_Poll();
        }
#endif

        /* 公共出口：门限通过灌入 B 层 HAL，否则整体清零 */
        if (usable != 0u) {
            Robot_HAL_Remote_Port_Update(&raw);
        } else {
            Robot_HAL_Remote_Port_Clear();
        }

        (void)Osal_Time_DelayUntilMs(&last_wake_ms, REMOTE_TASK_PERIOD_MS);
    }
}
