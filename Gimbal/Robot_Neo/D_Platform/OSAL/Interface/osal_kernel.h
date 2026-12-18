#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化内核（调度器启动前调用） */
osal_status_e Osal_Kernel_Init(void);

/** 启动调度器（正常情况下不返回） */
osal_status_e Osal_Kernel_Start(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_KERNEL_H */
