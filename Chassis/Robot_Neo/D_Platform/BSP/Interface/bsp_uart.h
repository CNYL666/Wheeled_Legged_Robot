#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_UART_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_UART_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 逻辑串口通道号（具体 USART/UART 实例由 BSP/Board 映射） */
typedef enum {
    BSP_UART_CH_0 = 0,
    BSP_UART_CH_1,
    BSP_UART_CH_2,
    BSP_UART_CH_3,
    BSP_UART_CH_4,
    BSP_UART_CH_5,
    BSP_UART_CH_NUM
} bsp_uart_ch_e;

/** 通道校验（外设初始化由 CubeMX 完成） */
bsp_status_e Bsp_Uart_Init(bsp_uart_ch_e channel);

/** 轮询阻塞发送（内部带超时保护） */
bsp_status_e Bsp_Uart_Send(bsp_uart_ch_e channel,
                           const uint8_t *data,
                           uint16_t len);

/** 轮询非阻塞读取单字节：无数据返回 BSP_EMPTY */
bsp_status_e Bsp_Uart_RecvByte(bsp_uart_ch_e channel, uint8_t *out_byte);

/* ==================== DMA 非阻塞接口（模仿 HAL_UART_xxx_DMA） ==================== */

/** UART DMA 事件 */
typedef enum {
    BSP_UART_EVENT_TX_CPLT = 0,     /* 发送完成（最后一个字节已移出） */
    BSP_UART_EVENT_RX_CPLT,         /* 接收完成（达到指定长度） */
    BSP_UART_EVENT_ERROR            /* DMA 传输错误 */
} bsp_uart_event_e;

/** UART 事件回调（在中断上下文调用，须保持短小） */
typedef void (*bsp_uart_callback_t)(bsp_uart_ch_e channel,
                                    bsp_uart_event_e event,
                                    bsp_status_e status,
                                    void *user_ctx);

/** UART DMA 状态 */
typedef enum {
    BSP_UART_DMA_STATE_READY = 0,
    BSP_UART_DMA_STATE_BUSY_TX,
    BSP_UART_DMA_STATE_BUSY_RX,
    BSP_UART_DMA_STATE_BUSY_TX_RX
} bsp_uart_dma_state_e;

/**
 * @brief 非阻塞 DMA 发送（对应 HAL_UART_Transmit_DMA）
 * @param data 发送缓冲区，调用期间必须保持有效直到 TX_CPLT 回调
 * @return BSP_OK 已启动；BSP_BUSY 通道忙；BSP_UNSUPPORTED 该通道无 TX DMA
 * @note  发送完成事件在 UART TC 中断中通知
 */
bsp_status_e Bsp_Uart_Transmit_DMA(bsp_uart_ch_e channel,
                                   const uint8_t *data,
                                   uint16_t len);

/**
 * @brief 非阻塞 DMA 接收（对应 HAL_UART_Receive_DMA）
 * @param data 接收缓冲区，调用期间必须保持有效直到 RX_CPLT 回调
 */
bsp_status_e Bsp_Uart_Receive_DMA(bsp_uart_ch_e channel,
                                  uint8_t *data,
                                  uint16_t len);

/**
 * @brief 非阻塞 DMA 全双工收发（对应 HAL_UART_TransmitReceive_DMA）
 * @note  TX/RX 分别完成时分别触发 TX_CPLT / RX_CPLT 回调
 */
bsp_status_e Bsp_Uart_TransmitReceive_DMA(bsp_uart_ch_e channel,
                                          const uint8_t *tx_data,
                                          uint8_t *rx_data,
                                          uint16_t len);

/** 中止正在进行的 DMA 收发（对应 HAL_UART_Abort_DMA） */
bsp_status_e Bsp_Uart_Abort_DMA(bsp_uart_ch_e channel);

/** 注册事件回调；callback 传 NULL 表示注销 */
bsp_status_e Bsp_Uart_RegisterCallback(bsp_uart_ch_e channel,
                                       bsp_uart_event_e event,
                                       bsp_uart_callback_t callback,
                                       void *user_ctx);

/** 获取当前 DMA 状态（对应 HAL_UART_GetState） */
bsp_uart_dma_state_e Bsp_Uart_GetDmaState(bsp_uart_ch_e channel);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_UART_H */
