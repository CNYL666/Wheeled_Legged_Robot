#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TIME_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TIME_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 获取系统运行时间（毫秒） */
uint32_t Osal_Time_GetMs(void);

/** 获取内核 tick 频率（Hz），供周期到秒的换算使用 */
uint32_t Osal_Time_GetTickFreqHz(void);

/** 相对延时（毫秒），仅任务上下文可用 */
osal_status_e Osal_Time_DelayMs(uint32_t delay_ms);

/**
 * @brief 绝对周期延时（毫秒），避免周期漂移
 * @param last_wake_ms 上一次唤醒时间（毫秒），首次调用前初始化为 Osal_Time_GetMs()
 * @param period_ms    周期（毫秒），必须大于 0
 */
osal_status_e Osal_Time_DelayUntilMs(uint32_t *last_wake_ms,
                                     uint32_t period_ms);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TIME_H */
