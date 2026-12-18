#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_CAN_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_CAN_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_CAN_MAX_DATA_LEN    (64u)

/** 逻辑 CAN 通道号（具体控制器实例由 BSP/Board 映射） */
typedef enum {
    BSP_CAN_CH_1 = 0,
    BSP_CAN_CH_2,
    BSP_CAN_CH_3,
    BSP_CAN_CH_NUM
} bsp_can_ch_e;

/** CAN/FDCAN 帧 */
typedef struct {
    uint32_t id;                            /* 标准帧 11 位 / 扩展帧 29 位 */
    uint8_t  data[BSP_CAN_MAX_DATA_LEN];    /* 数据区，长度由 len 决定 */
    uint8_t  len;                           /* 数据长度：0..64，经典帧最大 8 */
    uint8_t  is_extended;                   /* 0=标准帧，1=扩展帧 */
    uint8_t  is_fd;                         /* 0=经典 CAN，1=FDCAN */
    uint8_t  bit_rate_switch;               /* 0=不切换波特率，1=BRS */
} bsp_can_frame_t;

/** 接收回调（由 BSP 在中断上下文或解包上下文触发，上层需保持短小） */
typedef void (*bsp_can_rx_callback_t)(bsp_can_ch_e channel, void *user_ctx);

/** 校验并登记通道（不启动控制器） */
bsp_status_e Bsp_Can_Init(bsp_can_ch_e channel);

/** 启动控制器并开启 Rx FIFO0 新消息通知 */
bsp_status_e Bsp_Can_Start(bsp_can_ch_e channel);

/** 停止控制器 */
bsp_status_e Bsp_Can_Stop(bsp_can_ch_e channel);

/** 非阻塞发送：FIFO 满返回 BSP_BUSY */
bsp_status_e Bsp_Can_Send(bsp_can_ch_e channel,
                          const bsp_can_frame_t *frame);

/** 非阻塞接收：无报文返回 BSP_EMPTY */
bsp_status_e Bsp_Can_Receive(bsp_can_ch_e channel,
                             bsp_can_frame_t *out_frame);

/** 注册接收回调，ctx 在回调时原样带回 */
bsp_status_e Bsp_Can_RegisterRxCallback(bsp_can_ch_e channel,
                                        bsp_can_rx_callback_t callback,
                                        void *user_ctx);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_CAN_H */
