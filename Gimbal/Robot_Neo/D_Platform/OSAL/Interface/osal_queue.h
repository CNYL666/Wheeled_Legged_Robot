#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_QUEUE_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_QUEUE_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 队列不透明句柄 */
typedef struct osal_queue_obj *osal_queue_t;

osal_status_e Osal_Queue_Create(uint32_t item_count,
                                uint32_t item_size,
                                osal_queue_t *out_queue);

osal_status_e Osal_Queue_Delete(osal_queue_t queue);

osal_status_e Osal_Queue_Put(osal_queue_t queue,
                             const void *item,
                             uint32_t timeout_ms);

osal_status_e Osal_Queue_Get(osal_queue_t queue,
                             void *item,
                             uint32_t timeout_ms);

/** 中断上下文安全入队（不阻塞） */
osal_status_e Osal_Queue_PutFromIsr(osal_queue_t queue, const void *item);

/** 清空队列 */
osal_status_e Osal_Queue_Reset(osal_queue_t queue);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_QUEUE_H */
