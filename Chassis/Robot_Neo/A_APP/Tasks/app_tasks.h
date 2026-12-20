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

/** IMU 周期任务入口（在 A_APP/Tasks 内登记与调度，唯一已注册业务任务） */
void Imu_Task(void *argument);

/*
 * 以下为 C_Robot_MOD 移植过来的任务体（适配+可编译，不实装）：
 *   - 全部只使用 OSAL/BSP/下层被动 API，不自行创建线程；
 *   - 均未加入 s_app_task_table，启动流程不会创建、不会调用其初始化；
 *   - 未来实装时由 A_APP 统一经 OSAL 注册，并补齐对应模块的 Init 调用。
 */
void Dm8009p_Task(void *argument);
void Unitree_Task(void *argument);
/* 单一遥控任务：SBUS / DBUS 由 USE_SBUS_OR_DBUS 编译期互斥，只存在一个 */
void Remote_Task(void *argument);
void Terminal_Printf_Task(void *argument);
void Communication_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_A_APP_TASKS_APP_TASKS_H */
