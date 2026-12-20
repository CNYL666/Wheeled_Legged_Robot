/**
 * @file    dm8009p_driver.h
 * @brief   DM-J8009P-2EC 髋电机驱动逻辑（C_Device 被动库）
 * @note    适配自参考工程 Robot_DM_Motor/DM8009p_Driver_Task.c/.h。
 *          按 Robot_Neo 规则：
 *            - FDCAN2/FreeRTOS/cmsis_os2 -> CanRouter(C_Device) + OSAL；
 *            - 不再创建任务：原 DM8009p_Driver_Task 周期体拆为 PollOnce，
 *              由 A_APP/Tasks 的任务函数在注册后调用（本阶段不注册）；
 *            - 不再直接 extern B 层全局，改走 robot_hal_hip_motor 对接 API。
 */
#ifndef ROBOT_NEO_C_DEVICE_ACTUATOR_DM8009P_DM8009P_DRIVER_H
#define ROBOT_NEO_C_DEVICE_ACTUATOR_DM8009P_DM8009P_DRIVER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DM8009P_TASK_PERIOD_MS   (1u)
#define DM8009P_JOINT_NUM        (4u)

/**
 * @brief 被动初始化：FDCAN2 Router + 四电机 Consumer 注册 + 协议实例初始化
 * @retval 0=成功；1=未实装/内核状态不允许；2=Router 失败；3=Consumer 失败
 * @note   不创建任何线程；仅在本模块被显式启用时由 A_APP 调用。
 */
uint8_t Dm8009p_Driver_Init(void);

/** 查询初始化状态 */
uint8_t Dm8009p_Driver_IsReady(void);

/**
 * @brief 执行一轮控制（Flush -> 四电机 MIT 请求应答 -> 使能巡检 -> HAL 灌入）
 * @note  由 A_APP 的 DM8009 任务按 DM8009P_TASK_PERIOD_MS 周期调用；
 *        本函数仅在任务上下文可用。
 */
void Dm8009p_Driver_PollOnce(void);

/** 读取错误缓存快照（每关节 last / seen_mask / count[16]） */
void Dm8009p_Driver_GetErrors(uint8_t last[DM8009P_JOINT_NUM],
                              uint16_t seen_mask[DM8009P_JOINT_NUM],
                              uint16_t count[DM8009P_JOINT_NUM][16]);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_ACTUATOR_DM8009P_DM8009P_DRIVER_H */
