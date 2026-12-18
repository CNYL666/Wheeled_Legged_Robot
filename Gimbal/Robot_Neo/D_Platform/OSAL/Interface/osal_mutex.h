#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_MUTEX_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_MUTEX_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 互斥量不透明句柄 */
typedef struct osal_mutex_obj *osal_mutex_t;

/** 创建互斥量（支持递归加锁，具体由 Port 保证） */
osal_status_e Osal_Mutex_Create(osal_mutex_t *out_mutex);

/** 删除互斥量 */
osal_status_e Osal_Mutex_Delete(osal_mutex_t mutex);

/** 加锁，timeout_ms 为 OSAL_WAIT_FOREVER 或毫秒数 */
osal_status_e Osal_Mutex_Lock(osal_mutex_t mutex, uint32_t timeout_ms);

/** 解锁 */
osal_status_e Osal_Mutex_Unlock(osal_mutex_t mutex);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_MUTEX_H */
