/**
  * @file    osal_mutex_freertos.c
  * @brief   OSAL 互斥量接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_mutex.h"

osal_status_e Osal_Mutex_Create(osal_mutex_t *out_mutex)
{
    osMutexAttr_t attr = {0};
    osMutexId_t mutex_id;

    if (out_mutex == NULL) {
        return OSAL_INVALID_PARAM;
    }

    attr.attr_bits = osMutexRecursive | osMutexPrioInherit;
    mutex_id = osMutexNew(&attr);
    if (mutex_id == NULL) {
        return OSAL_NO_MEMORY;
    }

    *out_mutex = (osal_mutex_t)mutex_id;
    return OSAL_OK;
}

osal_status_e Osal_Mutex_Delete(osal_mutex_t mutex)
{
    if (mutex == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(osMutexDelete((osMutexId_t)mutex));
}

osal_status_e Osal_Mutex_Lock(osal_mutex_t mutex, uint32_t timeout_ms)
{
    if (mutex == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osMutexAcquire((osMutexId_t)mutex,
                       Osal_Port_TimeoutToTicks(timeout_ms)));
}

osal_status_e Osal_Mutex_Unlock(osal_mutex_t mutex)
{
    if (mutex == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(osMutexRelease((osMutexId_t)mutex));
}
