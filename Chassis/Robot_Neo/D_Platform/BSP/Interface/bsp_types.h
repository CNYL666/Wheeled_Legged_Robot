#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TYPES_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TYPES_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** BSP 统一返回状态 */
typedef enum {
    BSP_OK = 0,
    BSP_ERROR = -1,
    BSP_TIMEOUT = -2,
    BSP_BUSY = -3,
    BSP_EMPTY = -4,
    BSP_INVALID_PARAM = -5,
    BSP_UNSUPPORTED = -6,
    BSP_NOT_INIT = -7,
    BSP_OVERFLOW = -8
} bsp_status_e;

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TYPES_H */
