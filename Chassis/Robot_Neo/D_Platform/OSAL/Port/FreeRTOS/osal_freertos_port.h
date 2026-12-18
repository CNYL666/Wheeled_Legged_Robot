#ifndef ROBOT_NEO_D_PLATFORM_OSAL_PORT_FREERTOS_OSAL_FREERTOS_PORT_H
#define ROBOT_NEO_D_PLATFORM_OSAL_PORT_FREERTOS_OSAL_FREERTOS_PORT_H

/* 本文件仅供 OSAL Port/FreeRTOS 内部使用，上层禁止包含 */
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** CMSIS-RTOS2 状态码转换为 OSAL 状态码 */
static inline osal_status_e Osal_Port_StatusFromCmsis(osStatus_t status)
{
    switch (status) {
        case osOK:
            return OSAL_OK;
        case osErrorTimeout:
            return OSAL_TIMEOUT;
        case osErrorResource:
            return OSAL_BUSY;
        case osErrorParameter:
            return OSAL_INVALID_PARAM;
        case osErrorNoMemory:
            return OSAL_NO_MEMORY;
        case osErrorISR:
            return OSAL_INVALID_CONTEXT;
        case osError:
        default:
            return OSAL_ERROR;
    }
}

/** OSAL 毫秒超时转换为内核 tick */
static inline uint32_t Osal_Port_TimeoutToTicks(uint32_t timeout_ms)
{
    uint32_t ticks;

    if (timeout_ms == OSAL_WAIT_FOREVER) {
        return (uint32_t)osWaitForever;
    }
    if (timeout_ms == 0u) {
        return 0u;
    }

    ticks = (uint32_t)pdMS_TO_TICKS(timeout_ms);
    return (ticks == 0u) ? 1u : ticks;
}

/** OSAL 逻辑优先级映射到 CMSIS-RTOS2 优先级 */
static inline osPriority_t Osal_Port_PriorityToCmsis(osal_priority_e priority)
{
    switch (priority) {
        case OSAL_PRIORITY_IDLE:
            return osPriorityIdle;
        case OSAL_PRIORITY_LOW:
            return osPriorityLow;
        case OSAL_PRIORITY_NORMAL:
            return osPriorityNormal;
        case OSAL_PRIORITY_ABOVE_NORMAL:
            return osPriorityAboveNormal;
        case OSAL_PRIORITY_HIGH:
            return osPriorityHigh;
        case OSAL_PRIORITY_REALTIME:
            return osPriorityRealtime;
        default:
            return osPriorityNormal;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_PORT_FREERTOS_OSAL_FREERTOS_PORT_H */
