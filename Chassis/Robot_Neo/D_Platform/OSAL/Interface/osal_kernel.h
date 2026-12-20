#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 调度器状态（屏蔽 CMSIS-RTOS2 原生枚举） */
typedef enum {
    OSAL_KERNEL_INVALID = -1,   /* 未知/错误 */
    OSAL_KERNEL_INACTIVE = 0,   /* 未初始化 */
    OSAL_KERNEL_READY,          /* 已初始化，调度器未启动 */
    OSAL_KERNEL_RUNNING,        /* 调度器运行中 */
    OSAL_KERNEL_SUSPENDED,      /* 调度器已挂起 */
    OSAL_KERNEL_LOCKED          /* 调度器被锁住 */
} osal_kernel_state_e;

/** 初始化内核（调度器启动前调用） */
osal_status_e Osal_Kernel_Init(void);

/** 启动调度器（正常情况下不返回） */
osal_status_e Osal_Kernel_Start(void);

/** 获取调度器状态，供被动库在 Init 阶段做守卫判断 */
osal_kernel_state_e Osal_Kernel_GetState(void);

/** 当前是否处于中断上下文（仅做上下文判断，不涉及调度） */
uint8_t Osal_Kernel_IsInIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H */
