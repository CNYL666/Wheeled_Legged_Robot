/**
  * @file    osal_thread_freertos.c
  * @brief   OSAL 线程接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  * @note    仅本 Port 允许接触 FreeRTOS/CMSIS-RTOS2 类型
  */

#include "osal_freertos_port.h"
#include "osal_thread.h"

osal_status_e Osal_Thread_Create(const osal_thread_config_t *config,
                                 osal_thread_t *out_thread)
{
    osThreadAttr_t attr = {0};
    osThreadId_t thread_id;

    if ((config == NULL) || (config->entry == NULL) || (out_thread == NULL)) {
        return OSAL_INVALID_PARAM;
    }
    if (config->stack_size_bytes == 0u) {
        return OSAL_INVALID_PARAM;
    }

    attr.name = config->name;
    attr.stack_size = config->stack_size_bytes;
    attr.priority = Osal_Port_PriorityToCmsis(config->priority);

    thread_id = osThreadNew((osThreadFunc_t)config->entry,
                            config->argument,
                            &attr);
    if (thread_id == NULL) {
        return OSAL_NO_MEMORY;
    }

    *out_thread = (osal_thread_t)thread_id;
    return OSAL_OK;
}

osal_status_e Osal_Thread_Delete(osal_thread_t thread)
{
    if (thread == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(osThreadTerminate((osThreadId_t)thread));
}

osal_status_e Osal_Thread_Suspend(osal_thread_t thread)
{
    if (thread == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(osThreadSuspend((osThreadId_t)thread));
}

osal_status_e Osal_Thread_Resume(osal_thread_t thread)
{
    if (thread == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(osThreadResume((osThreadId_t)thread));
}
