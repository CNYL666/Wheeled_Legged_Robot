/**
  * @file    osal_critical_freertos.c
  * @brief   OSAL 临界区接口的 FreeRTOS 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_critical.h"

osal_critical_state_t Osal_Critical_Enter(void)
{
    taskENTER_CRITICAL();
    return 0u;
}

void Osal_Critical_Exit(osal_critical_state_t state)
{
    (void)state;
    taskEXIT_CRITICAL();
}

osal_critical_state_t Osal_Critical_EnterFromIsr(void)
{
    return (osal_critical_state_t)taskENTER_CRITICAL_FROM_ISR();
}

void Osal_Critical_ExitFromIsr(osal_critical_state_t state)
{
    taskEXIT_CRITICAL_FROM_ISR((UBaseType_t)state);
}
