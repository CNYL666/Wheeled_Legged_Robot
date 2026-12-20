/**
 * @file    unitree_driver.h
 * @brief   宇树 GO-M8010-6 轮毂电机驱动逻辑（C_Device 被动库）
 * @note    适配自参考工程 Robot_Unitree_Motor/Unitree_Driver_Task.c/.h。
 *          按 Robot_Neo 规则：USART3/HAL/FreeRTOS/cmsis_os2 -> BSP UART +
 *          RS485 驱动(C_Device) + OSAL；不再创建任务，周期体拆为 PollOnce
 *          由 A_APP/Tasks 的任务函数调用（本阶段不注册）；
 *          不再 extern B 层全局，改走 robot_hal_wheel_motor 对接 API。
 */
#ifndef ROBOT_NEO_C_DEVICE_ACTUATOR_UNITREE8010_UNITREE_DRIVER_H
#define ROBOT_NEO_C_DEVICE_ACTUATOR_UNITREE8010_UNITREE_DRIVER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UNITREE_TASK_PERIOD_MS   (5u)   /* 200Hz */

/**
 * @brief 被动初始化：OSAL 同步对象 + RS485 总线绑定 + 协议实例初始化
 * @retval 0=成功；1=内核状态不允许；2/3=信号量失败；4=互斥量失败；5=总线失败
 * @note   不创建任何线程；仅在本模块被显式启用时由 A_APP 调用。
 */
uint8_t Unitree_Driver_Init(void);

uint8_t Unitree_Driver_IsReady(void);

/** 一轮控制（由 A_APP 的 Unitree 任务按 UNITREE_TASK_PERIOD_MS 周期调用） */
void Unitree_Driver_PollOnce(void);

/** 读取两轮最近一轮 OS 状态（RS485_OK 表示收发成功） */
void Unitree_Driver_GetOsStatus(uint8_t out_status[2]);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_ACTUATOR_UNITREE8010_UNITREE_DRIVER_H */
