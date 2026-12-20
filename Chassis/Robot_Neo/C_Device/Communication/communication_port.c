/**
 * @file    communication_port.c
 * @brief   云台-底盘通信端口逻辑实现（C_Device 被动库）
 * @note    反馈帧填充、周期发送、控制帧接收与丢控保护逐行对齐参考版
 *          Communication_Task.c / Communication_Port.c；CAN 改用 CanRouter，
 *          帧存储改用 robot_hal_communication 快照 API，姿态来源改用 B 层 HAL。
 */
#include <stddef.h>
#include <string.h>

#include "can_router.h"
#include "can1_router.h"
#include "communication_frame.h"
#include "robot_hal_communication.h"
#include "robot_hal_attitude.h"
#include "communication_port.h"

#define CHASSIS_COMM_CTRL_CAN_ID         (0x110u)
#define CHASSIS_COMM_FB_CAN_ID           (0x111u)
#define CHASSIS_COMM_RX_TIMEOUT_MS       (1u)
#define CHASSIS_COMM_CONSUMER_Q_DEPTH    (4u)
#define CHASSIS_COMM_TX_ENQ_TIMEOUT_MS   (5u)

static can_router_consumer_t s_comm_consumer;
static uint8_t s_tx_buf[CHASSIS_FEEDBACK_FRAME_LEN];
static uint8_t s_rx_buf[CHASSIS_CONTROL_FRAME_LEN];
static communication_stats_t s_stats;
static uint8_t s_initialized;

/**
 * @brief 反馈帧填充（对应参考版 Chassis_Communication_Port_Tx_Data）
 * @note  姿态从 B 层只读快照取得；控制帧相关字段从通信 HAL 快照取得。
 */
static void communication_fill_feedback(void)
{
    Chassis_Feedback_Frame_t fb;
    Chassis_Control_Frame_t  ctrl;
    chassis_hal_attitude_data_t att;

    Robot_HAL_Communication_ReadFeedback(&fb);
    Robot_HAL_Communication_ReadControl(&ctrl);
    Robot_HAL_Attitude_ReadModel(&att);

    /* 参考版直接写 rad 值到 int16 字段（100=1rad 标定由业务侧另行约定） */
    fb.Chassis_Pitch = (int16_t)att.pitch_rad;
    fb.Chassis_Yaw   = (int16_t)att.yaw_rad;
    fb.Chassis_Roll  = (int16_t)att.roll_rad;
    fb.Current_Chassis_Mode = ctrl.Chassis_Mode;
    fb.Current_Move_Speed   = (int16_t)ctrl.Move_Speed_Ratio;
    fb.Current_Gimbal_Relative_Move_Dir =
        (Gimbal_Relative_Dir_t)ctrl.Gimbal_Relative_Move_Dir;

    Robot_HAL_Communication_WriteFeedback(&fb);
}

uint8_t Communication_Port_Init(void)
{
    can_router_t *router;
    can_router_consumer_cfg_t cfg;

    if (s_initialized != 0u) { return 0u; }
    if (Can1Router_Init() != CAN_ROUTER_OK) { return 2u; }
    router = Can1Router_GetInstance();
    if (router == NULL) { return 2u; }

    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.rx_id          = CHASSIS_COMM_CTRL_CAN_ID;
    cfg.rx_mask        = 0u;               /* 0 = 精确 11bit 匹配 */
    cfg.tx_id          = CHASSIS_COMM_FB_CAN_ID;
    cfg.rx_timeout_ms  = CHASSIS_COMM_RX_TIMEOUT_MS;
    cfg.rx_queue_depth = CHASSIS_COMM_CONSUMER_Q_DEPTH;

    if (CanRouter_Consumer_Init(&s_comm_consumer, router, &cfg) != CAN_ROUTER_OK) {
        return 3u;
    }

    (void)memset(s_tx_buf, 0, sizeof(s_tx_buf));
    (void)memset(s_rx_buf, 0, sizeof(s_rx_buf));
    (void)memset(&s_stats, 0, sizeof(s_stats));
    Robot_HAL_Communication_Reset();
    s_initialized = 1u;
    return 0u;
}

uint8_t Communication_Port_IsReady(void)
{
    return s_initialized;
}

void Communication_Port_PollOnce(void)
{
    can_router_status_e ret;
    Chassis_Control_Frame_t ctrl;

    if (s_initialized == 0u) { return; }

    /* 1. 填反馈帧并发送 */
    communication_fill_feedback();
    (void)Robot_HAL_Communication_Port_TxData(s_tx_buf);
    ret = CanRouter_Send(&s_comm_consumer, CAN_ROUTER_ID_DEFAULT,
                         s_tx_buf, (uint16_t)sizeof(s_tx_buf),
                         CHASSIS_COMM_TX_ENQ_TIMEOUT_MS);
    if (ret == CAN_ROUTER_OK) {
        s_stats.tx_ok_cnt++;
    } else {
        s_stats.tx_err_cnt++;
    }

    /* 2. 接收控制帧（非阻塞），带丢控保护 */
    (void)memset(s_rx_buf, 0, sizeof(s_rx_buf));
    if (CanRouter_Receive(&s_comm_consumer,
                          s_rx_buf, (uint16_t)sizeof(s_rx_buf),
                          0u) == CAN_ROUTER_OK) {
        (void)memcpy(&ctrl, s_rx_buf, sizeof(ctrl));
        Robot_HAL_Communication_WriteControl(&ctrl);
        s_stats.rx_ok_cnt++;
        s_stats.rx_loss_cnt = 0u;
        s_stats.ctrl_frame_lost = 0u;
    } else {
        s_stats.rx_timeout_cnt++;
        if (s_stats.rx_loss_cnt < CHASSIS_COMM_RX_LOSS_COUNT_MAX) {
            s_stats.rx_loss_cnt++;
        }
        if ((s_stats.rx_loss_cnt >= CHASSIS_COMM_RX_LOSS_COUNT_MAX) &&
            (s_stats.ctrl_frame_lost == 0u)) {
            (void)memset(&ctrl, 0, sizeof(ctrl));
            Robot_HAL_Communication_WriteControl(&ctrl);
            s_stats.ctrl_frame_lost = 1u;
            s_stats.rx_loss_clear_cnt++;
        }
    }
}

void Communication_Port_GetStats(communication_stats_t *out)
{
    if (out == NULL) { return; }
    *out = s_stats;
}
