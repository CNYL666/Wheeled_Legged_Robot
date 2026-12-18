#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TYPES_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TYPES_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** OSAL 统一返回状态 */
typedef enum {
    OSAL_OK = 0,
    OSAL_ERROR = -1,
    OSAL_TIMEOUT = -2,
    OSAL_BUSY = -3,
    OSAL_INVALID_PARAM = -4,
    OSAL_NO_MEMORY = -5,
    OSAL_FULL = -6,
    OSAL_EMPTY = -7,
    OSAL_INVALID_CONTEXT = -8,
    OSAL_UNSUPPORTED = -9
} osal_status_e;

/** 无限等待超时值 */
#define OSAL_WAIT_FOREVER    (0xFFFFFFFFu)

/** OSAL 逻辑优先级（具体数值由 Port 映射到内核优先级） */
typedef enum {
    OSAL_PRIORITY_IDLE = 0,
    OSAL_PRIORITY_LOW,
    OSAL_PRIORITY_NORMAL,
    OSAL_PRIORITY_ABOVE_NORMAL,
    OSAL_PRIORITY_HIGH,
    OSAL_PRIORITY_REALTIME
} osal_priority_e;

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_TYPES_H */
