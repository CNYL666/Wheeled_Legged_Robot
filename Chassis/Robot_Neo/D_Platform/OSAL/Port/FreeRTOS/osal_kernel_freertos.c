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
