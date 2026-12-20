#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_SEMAPHORE_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_SEMAPHORE_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 信号量不透明句柄 */
typedef struct osal_semaphore_obj *osal_semaphore_t;

/**
 * @brief 创建二值/计数信号量
 * @param initial_count 初始计数
 * @param max_count     最大计数（至少为 1）
 */
osal_status_e Osal_Semaphore_Create(uint32_t initial_count,
                                    uint32_t max_count,
                                    osal_semaphore_t *out_semaphore);

osal_status_e Osal_Semaphore_Delete(osal_semaphore_t semaphore);

osal_status_e Osal_Semaphore_Acquire(osal_semaphore_t semaphore,
                                     uint32_t timeout_ms);

osal_status_e Osal_Semaphore_Release(osal_semaphore_t semaphore);

/** 中断上下文安全释放 */
osal_status_e Osal_Semaphore_ReleaseFromIsr(osal_semaphore_t semaphore);

/** 获取当前计数（用于清理残留 token；无效句柄返回 0） */
uint32_t Osal_Semaphore_GetCount(osal_semaphore_t semaphore);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_SEMAPHORE_H */
