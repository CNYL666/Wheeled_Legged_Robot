#ifndef ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_DMA_H
#define ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_DMA_H

/* 本文件仅供 BSP/Port/STM32H7 内部使用，上层禁止包含 */
#include "main.h"
#include "bsp_types.h"
#include "board_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** DMA 传输完成/错误回调（在中断上下文调用，须保持短小） */
typedef void (*bsp_dma_cplt_callback_t)(void *user_ctx, bsp_status_e status);

/**
 * @brief 配置并启动一个 DMA 流（单次 Normal，字节模式，存储器地址自增）
 * @param channel   板级 DMA 通道描述
 * @param direction LL_DMA_DIRECTION_MEMORY_TO_PERIPH 等方向常量
 * @param src_addr  源地址
 * @param dst_addr  目的地址
 * @param length    数据长度（1..65535 字节）
 * @param callback  完成/错误回调
 * @param user_ctx  回调上下文
 */
bsp_status_e Bsp_Stm32h7_DmaStart(const board_dma_channel_t *channel,
                                  uint32_t direction,
                                  uint32_t src_addr,
                                  uint32_t dst_addr,
                                  uint16_t length,
                                  bsp_dma_cplt_callback_t callback,
                                  void *user_ctx);

/** 停止并清理指定 DMA 流（不触发回调） */
bsp_status_e Bsp_Stm32h7_DmaStop(const board_dma_channel_t *channel);

/** 读取 DMA 流剩余传输计数（NDT），用于空闲接收推算已收字节数 */
uint16_t Bsp_Stm32h7_DmaGetRemaining(const board_dma_channel_t *channel);

/** 由 CubeMX 生成的中断入口转发调用 */
void Bsp_Stm32h7_DmaIrqHandler(DMA_TypeDef *dma, uint32_t stream);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_DMA_H */
