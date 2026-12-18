#ifndef ROBOT_NEO_A_APP_TASKS_APP_TASKS_H
#define ROBOT_NEO_A_APP_TASKS_APP_TASKS_H

#include "osal_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 创建启动任务 StartDefaultTask（调度器启动前由 main 调用一次）
 * @note  这里只创建启动任务本身；后续所有业务任务由 StartDefaultTask
 *        在调度器启动后统一创建，创建完成后启动任务删除自身
 */
osal_status_e App_Tasks_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_A_APP_TASKS_APP_TASKS_H */
