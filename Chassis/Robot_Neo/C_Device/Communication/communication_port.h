/**
 * @file    communication_port.h
 * @brief   云台-底盘通信端口逻辑（C_Device 被动库，FDCAN1 / 64B 帧）
 * @note    适配自参考工程 A_Robot_Gimbal_Communication/Communication_Task.c/h
 *          与 Communication_Port.c/h。按 Robot_Neo 规则：
 *            - FDCAN1/FreeRTOS/cmsis_os2 -> CanRouter(C_Device) + OSAL；
 *            - 全局帧变量改为 robot_hal_communication 的临界区快照 API；
 *            - 不再创建线程，周期体拆为 PollOnce 由 A_APP 任务调用（本阶段不注册）。
 */
#ifndef ROBOT_NEO_C_DEVICE_COMMUNICATION_COMMUNICATION_PORT_H
#define ROBOT_NEO_C_DEVICE_COMMUNICATION_COMMUNICATION_PORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_COMM_TASK_PERIOD_MS      (1u)
#define CHASSIS_COMM_RX_LOSS_COUNT_MAX  (100u)

typedef struct {
    uint32_t tx_ok_cnt;
    uint32_t tx_err_cnt;
    uint32_t rx_ok_cnt;
    uint32_t rx_timeout_cnt;
    uint32_t rx_loss_cnt;
    uint32_t rx_loss_clear_cnt;
    uint8_t  ctrl_frame_lost;
} communication_stats_t;

/** 被动初始化：FDCAN1 Router + Consumer 注册；不创建任务 */
uint8_t Communication_Port_Init(void);
uint8_t Communication_Port_IsReady(void);

/** 一轮通信：填反馈帧 -> 发送 -> 收控制帧 -> 丢控保护 */
void Communication_Port_PollOnce(void);

/** 读取运行统计 */
void Communication_Port_GetStats(communication_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_COMMUNICATION_COMMUNICATION_PORT_H */
