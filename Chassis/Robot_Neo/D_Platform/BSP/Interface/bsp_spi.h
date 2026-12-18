#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_SPI_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_SPI_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 逻辑 SPI 通道号（具体 SPI 实例由 BSP/Board 映射） */
typedef enum {
    BSP_SPI_CH_IMU = 0,     /* BMI088 加速度计/陀螺仪 */
    BSP_SPI_CH_NUM
} bsp_spi_ch_e;

/** 通道校验（外设初始化由 CubeMX 完成） */
bsp_status_e Bsp_Spi_Init(bsp_spi_ch_e channel);

/**
 * @brief 全双工轮询传输
 * @param tx_data 发送缓冲区，NULL 时发送 0xFF
 * @param rx_data 接收缓冲区，NULL 时不保存
 * @param len     字节数
 */
bsp_status_e Bsp_Spi_Transfer(bsp_spi_ch_e channel,
                              const uint8_t *tx_data,
                              uint8_t *rx_data,
                              uint16_t len);

/* ==================== DMA 非阻塞接口（模仿 HAL_SPI_xxx_DMA） ==================== */

/** SPI DMA 事件 */
typedef enum {
    BSP_SPI_EVENT_TX_CPLT = 0,      /* 只发模式发送完成 */
    BSP_SPI_EVENT_RX_CPLT,          /* 只收模式接收完成 */
    BSP_SPI_EVENT_TX_RX_CPLT,       /* 全双工收发完成 */
    BSP_SPI_EVENT_ERROR             /* DMA 传输错误 */
} bsp_spi_event_e;

/** SPI 事件回调（在中断上下文调用，须保持短小） */
typedef void (*bsp_spi_callback_t)(bsp_spi_ch_e channel,
                                   bsp_spi_event_e event,
                                   bsp_status_e status,
                                   void *user_ctx);

/** SPI DMA 状态 */
typedef enum {
    BSP_SPI_DMA_STATE_READY = 0,
    BSP_SPI_DMA_STATE_BUSY_TX,
    BSP_SPI_DMA_STATE_BUSY_RX,
    BSP_SPI_DMA_STATE_BUSY_TX_RX
} bsp_spi_dma_state_e;

/**
 * @brief 非阻塞 DMA 发送（对应 HAL_SPI_Transmit_DMA）
 * @note  全双工硬件上仅使用 TX DMA，RX FIFO 数据忽略
 */
bsp_status_e Bsp_Spi_Transmit_DMA(bsp_spi_ch_e channel,
                                  const uint8_t *data,
                                  uint16_t len);

/**
 * @brief 非阻塞 DMA 接收（对应 HAL_SPI_Receive_DMA）
 * @note  内部自动发送 0xFF 产生时钟，单次长度有限制（见实现常量）
 */
bsp_status_e Bsp_Spi_Receive_DMA(bsp_spi_ch_e channel,
                                 uint8_t *data,
                                 uint16_t len);

/**
 * @brief 非阻塞 DMA 全双工收发（对应 HAL_SPI_TransmitReceive_DMA）
 * @param tx_data 发送缓冲区
 * @param rx_data 接收缓冲区
 */
bsp_status_e Bsp_Spi_TransmitReceive_DMA(bsp_spi_ch_e channel,
                                         const uint8_t *tx_data,
                                         uint8_t *rx_data,
                                         uint16_t len);

/** 中止正在进行的 DMA 收发（对应 HAL_SPI_Abort / HAL_SPI_Abort_DMA） */
bsp_status_e Bsp_Spi_Abort_DMA(bsp_spi_ch_e channel);

/** 注册事件回调；callback 传 NULL 表示注销 */
bsp_status_e Bsp_Spi_RegisterCallback(bsp_spi_ch_e channel,
                                      bsp_spi_event_e event,
                                      bsp_spi_callback_t callback,
                                      void *user_ctx);

/** 获取当前 DMA 状态（对应 HAL_SPI_GetState） */
bsp_spi_dma_state_e Bsp_Spi_GetDmaState(bsp_spi_ch_e channel);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_SPI_H */
