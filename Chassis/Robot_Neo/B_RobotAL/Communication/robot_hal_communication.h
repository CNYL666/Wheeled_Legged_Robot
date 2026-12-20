/**
 * @file    robot_hal_communication.h
 * @brief   云台-底盘通信 HAL（B_RobotAL 被动库）
 * @note    适配自参考工程 A_Robot_Gimbal_Communication/Communication_Task.c/h
 *          与 Communication_Port.c/h 中的全局帧变量与端口发送逻辑。
 *          按 Robot_Neo 规则：不暴露跨层 extern 全局帧变量，一律走临界区快照 API；
 *          本层为被动库，不创建任务。
 */
#ifndef ROBOT_NEO_B_ROBOTAL_COMMUNICATION_ROBOT_HAL_COMMUNICATION_H
#define ROBOT_NEO_B_ROBOTAL_COMMUNICATION_ROBOT_HAL_COMMUNICATION_H

#include <stdint.h>

#include "communication_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 通信帧 ID（云台 <-> 底盘，FDCAN1） */
#define ROBOT_COMM_CTRL_RX_ID       (0x101u)
#define ROBOT_COMM_FB_TX_ID         (0x102u)
#define ROBOT_COMM_TASK_PERIOD_MS   (2u)

/*==================== 帧快照读写（OSAL 临界区） ====================*/
/** 业务侧读取云台->底盘控制帧（只读） */
void Robot_HAL_Communication_ReadControl(Chassis_Control_Frame_t *out);
/** 业务侧写入底盘->云台反馈帧 */
void Robot_HAL_Communication_WriteFeedback(const Chassis_Feedback_Frame_t *in);
/** 通信对接侧写入解析后的控制帧 */
void Robot_HAL_Communication_WriteControl(const Chassis_Control_Frame_t *in);
/** 通信对接侧读取待发送的反馈帧 */
void Robot_HAL_Communication_ReadFeedback(Chassis_Feedback_Frame_t *out);

/** 整体清零（初始化/复位时用） */
void Robot_HAL_Communication_Reset(void);

/**
 * @brief 端口发送钩子：取反馈帧快照到调用方缓冲
 * @param out_payload 至少 CHASSIS_FEEDBACK_FRAME_LEN(64) 字节
 * @retval 帧长度 64；参数非法返回 0
 * @note   对应参考版 Chassis_Communication_Port_Tx_Data()，实际 CAN 发送由
 *         A_APP 通信任务经 CanRouter 完成，本层只负责快照交付。
 */
uint16_t Robot_HAL_Communication_Port_TxData(uint8_t *out_payload);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_B_ROBOTAL_COMMUNICATION_ROBOT_HAL_COMMUNICATION_H */
