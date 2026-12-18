/**
  * @file    osal_queue_freertos.c
  * @brief   OSAL 队列接口的 FreeRTOS/CMSIS-RTOS2 适配实现
  */

#include "osal_freertos_port.h"
#include "osal_queue.h"

osal_status_e Osal_Queue_Create(uint32_t item_count,
                                uint32_t item_size,
                                osal_queue_t *out_queue)
{
    osMessageQueueId_t queue_id;

    if ((out_queue == NULL) || (item_count == 0u) || (item_size == 0u)) {
        return OSAL_INVALID_PARAM;
    }

    queue_id = osMessageQueueNew(item_count, item_size, NULL);
    if (queue_id == NULL) {
        return OSAL_NO_MEMORY;
    }

    *out_queue = (osal_queue_t)queue_id;
    return OSAL_OK;
}

osal_status_e Osal_Queue_Delete(osal_queue_t queue)
{
    if (queue == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osMessageQueueDelete((osMessageQueueId_t)queue));
}

osal_status_e Osal_Queue_Put(osal_queue_t queue,
                             const void *item,
                             uint32_t timeout_ms)
{
    if ((queue == NULL) || (item == NULL)) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osMessageQueuePut((osMessageQueueId_t)queue,
                          item,
                          0u,
                          Osal_Port_TimeoutToTicks(timeout_ms)));
}

osal_status_e Osal_Queue_Get(osal_queue_t queue,
                             void *item,
                             uint32_t timeout_ms)
{
    if ((queue == NULL) || (item == NULL)) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osMessageQueueGet((osMessageQueueId_t)queue,
                          item,
                          NULL,
                          Osal_Port_TimeoutToTicks(timeout_ms)));
}

osal_status_e Osal_Queue_PutFromIsr(osal_queue_t queue, const void *item)
{
    if ((queue == NULL) || (item == NULL)) {
        return OSAL_INVALID_PARAM;
    }
    /* ISR 中不允许阻塞，timeout 固定为 0 */
    return Osal_Port_StatusFromCmsis(
        osMessageQueuePut((osMessageQueueId_t)queue, item, 0u, 0u));
}

osal_status_e Osal_Queue_Reset(osal_queue_t queue)
{
    if (queue == NULL) {
        return OSAL_INVALID_PARAM;
    }
    return Osal_Port_StatusFromCmsis(
        osMessageQueueReset((osMessageQueueId_t)queue));
}
