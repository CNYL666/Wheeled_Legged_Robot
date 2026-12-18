#ifndef ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_CRITICAL_H
#define ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_CRITICAL_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 临界区保存的状态（具体编码由 Port 定义） */
typedef uint32_t osal_critical_state_t;

/** 任务上下文临界区：进入/退出必须配对 */
osal_critical_state_t Osal_Critical_Enter(void);
void Osal_Critical_Exit(osal_critical_state_t state);

/** 中断上下文临界区：进入/退出必须配对 */
osal_critical_state_t Osal_Critical_EnterFromIsr(void);
void Osal_Critical_ExitFromIsr(osal_critical_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_OSAL_INTERFACE_OSAL_CRITICAL_H */
