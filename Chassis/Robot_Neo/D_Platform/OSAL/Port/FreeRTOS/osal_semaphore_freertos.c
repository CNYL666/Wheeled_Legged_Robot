/**
  * @file    osal_semaphore_freertos.c
  * @brief   OSAL 信号量接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_semaphore.h"

osal_status_e Osal_Semaphore_Create(uint32_t initial_count,
                                    uint32_t max_count,
                                    osal_semaphore_t *out_semaphore)
{
    osSemaphoreId_t sem_id;

    if ((out_semaphore == NULL) || (max_count == 0u) ||
        (initial_count > max_count)) {
        return OSAL_INVALID_PARAM;
    }

    sem_id = osSemaphoreNew(max_count, initial_count, NULL);
    if (sem_id == NULL) {
        return OSAL_NO_MEMORY;
    }

    *out_semaphore = (osal_semaphore_t)sem_id;
    return OSAL_OK;
}

osal_status_e Osal_Semaphore_Delete(osal_semaphore_t semaphore)
{
    if (semaphore == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osSemaphoreDelete((osSemaphoreId_t)semaphore));
}

osal_status_e Osal_Semaphore_Acquire(osal_semaphore_t semaphore,
                                     uint32_t timeout_ms)
{
    if (semaphore == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osSemaphoreAcquire((osSemaphoreId_t)semaphore,
                           Osal_Port_TimeoutToTicks(timeout_ms)));
}

osal_status_e Osal_Semaphore_Release(osal_semaphore_t semaphore)
{
    if (semaphore == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osSemaphoreRelease((osSemaphoreId_t)semaphore));
}

osal_status_e Osal_Semaphore_ReleaseFromIsr(osal_semaphore_t semaphore)
{
    if (semaphore == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osSemaphoreRelease((osSemaphoreId_t)semaphore));
}

uint32_t Osal_Semaphore_GetCount(osal_semaphore_t semaphore)
{
    if (semaphore == NULL) {
        return 0u;
    }
    return osSemaphoreGetCount((osSemaphoreId_t)semaphore);
}
