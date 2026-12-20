/**
  * @file    osal_time_freertos.c
  * @brief   OSAL 时间接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_time.h"

static uint32_t Osal_Time_TicksToMs(TickType_t ticks)
{
    uint64_t ms;

    ms = ((uint64_t)ticks * 1000ULL) / (uint64_t)configTICK_RATE_HZ;
    return (uint32_t)ms;
}

uint32_t Osal_Time_GetMs(void)
{
    return Osal_Time_TicksToMs(osKernelGetTickCount());
}

uint32_t Osal_Time_GetTickFreqHz(void)
{
    return (uint32_t)configTICK_RATE_HZ;
}

osal_status_e Osal_Time_DelayMs(uint32_t delay_ms)
{
    TickType_t ticks;

    if (delay_ms == 0u) {
        return OSAL_OK;
    }

    ticks = pdMS_TO_TICKS(delay_ms);
    if (ticks == 0u) {
        ticks = 1u;
    }
    osDelay((uint32_t)ticks);
    return OSAL_OK;
}

osal_status_e Osal_Time_DelayUntilMs(uint32_t *last_wake_ms,
                                     uint32_t period_ms)
{
    TickType_t last_wake_tick;
    TickType_t period_ticks;

    if ((last_wake_ms == NULL) || (period_ms == 0u)) {
        return OSAL_INVALID_PARAM;
    }

    last_wake_tick = pdMS_TO_TICKS(*last_wake_ms);
    period_ticks = pdMS_TO_TICKS(period_ms);
    if (period_ticks == 0u) {
        period_ticks = 1u;
    }

    vTaskDelayUntil(&last_wake_tick, period_ticks);

    /* 回写为毫秒，保证接口语义与单位一致 */
    *last_wake_ms = Osal_Time_TicksToMs(last_wake_tick);
    return OSAL_OK;
}
