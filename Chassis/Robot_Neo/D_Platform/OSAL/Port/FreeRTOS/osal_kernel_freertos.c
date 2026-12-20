/**
  * @file    osal_kernel_freertos.c
  * @brief   OSAL 内核启动接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_kernel.h"

osal_status_e Osal_Kernel_Init(void)
{
    return Osal_Port_StatusFromCmsis(osKernelInitialize());
}

osal_status_e Osal_Kernel_Start(void)
{
    return Osal_Port_StatusFromCmsis(osKernelStart());
}

osal_kernel_state_e Osal_Kernel_GetState(void)
{
    switch (osKernelGetState()) {
        case osKernelInactive:  return OSAL_KERNEL_INACTIVE;
        case osKernelReady:     return OSAL_KERNEL_READY;
        case osKernelRunning:   return OSAL_KERNEL_RUNNING;
        case osKernelSuspended: return OSAL_KERNEL_SUSPENDED;
        case osKernelLocked:    return OSAL_KERNEL_LOCKED;
        case osKernelError:
        default:                return OSAL_KERNEL_INVALID;
    }
}

uint8_t Osal_Kernel_IsInIsr(void)
{
    return (xPortIsInsideInterrupt() != pdFALSE) ? 1u : 0u;
}
