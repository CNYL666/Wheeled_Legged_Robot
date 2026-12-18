/**
  * @file    bsp_irq_port.c
  * @brief   STM32H7 中断向量入口与 HAL 回调桥接（Robot_Neo 唯一中断入口层）
  * @note    原 Core/Src/stm32h7xx_it.c 的全部中断服务函数已迁移至此；
  *          CubeMX 重新生成代码时需将 Core/Src/stm32h7xx_it.c 整体注释/禁用，
  *          避免与 BSP IRQ 层重复定义。
  *          本文件只做中断事件向 BSP 分发或调用 HAL 公共中断处理函数，
  *          不直接调用 A/B/C 上层业务 API。
  */

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_tim.h"
#include "stm32h7xx_it.h"
#include "bsp_stm32h7_port.h"
#include "fdcan.h"

/* 来自 CubeMX 生成的 stm32h7xx_hal_timebase_tim.c */
extern TIM_HandleTypeDef htim7;

/* ============================================================================
 * Cortex 处理器异常/中断入口
 * ========================================================================== */

void NMI_Handler(void)
{
    while (1) {
    }
}

void HardFault_Handler(void)
{
    while (1) {
    }
}

void MemManage_Handler(void)
{
    while (1) {
    }
}

void BusFault_Handler(void)
{
    while (1) {
    }
}

void UsageFault_Handler(void)
{
    while (1) {
    }
}

void DebugMon_Handler(void)
{
}

/* ============================================================================
 * DMA 中断入口 -> 通用 DMA 分发（UART/SPI Port 的 DMA 完成/错误回调）
 * ========================================================================== */

void DMA1_Stream0_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_0);
}

void DMA1_Stream1_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_1);
}

void DMA1_Stream2_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_2);
}

void DMA1_Stream3_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_3);
}

void DMA1_Stream4_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_4);
}

void DMA1_Stream5_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_5);
}

void DMA1_Stream6_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_6);
}

void DMA1_Stream7_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA1, LL_DMA_STREAM_7);
}

void DMA2_Stream0_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA2, LL_DMA_STREAM_0);
}

void DMA2_Stream1_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA2, LL_DMA_STREAM_1);
}

void DMA2_Stream2_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA2, LL_DMA_STREAM_2);
}

void DMA2_Stream3_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA2, LL_DMA_STREAM_3);
}

void DMA2_Stream4_IRQHandler(void)
{
    Bsp_Stm32h7_DmaIrqHandler(DMA2, LL_DMA_STREAM_4);
}

/* ============================================================================
 * FDCAN 中断入口 -> HAL FDCAN 中断处理 -> HAL_FDCAN_RxFifo0Callback 分发
 * ========================================================================== */

void FDCAN1_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan1);
}

void FDCAN2_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan2);
}

void FDCAN1_IT1_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan1);
}

void FDCAN2_IT1_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan2);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs)
{
    bsp_can_ch_e channel;

    if ((hfdcan == NULL) ||
        ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u)) {
        return;
    }

    channel = Bsp_Stm32h7_CanChannelFromHandle(hfdcan);
    if ((uint32_t)channel < (uint32_t)BSP_CAN_CH_NUM) {
        Bsp_Stm32h7_CanNotifyRxFromIsr(channel);
    }
}

/* ============================================================================
 * UART/USART 中断入口 -> BSP UART DMA TC 完成分发
 * ========================================================================== */

void USART1_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(USART1);
}

void USART2_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(USART2);
}

void USART3_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(USART3);
}

void UART5_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(UART5);
}

void UART7_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(UART7);
}

void USART10_IRQHandler(void)
{
    Bsp_Stm32h7_UartIrqHandler(USART10);
}

/* ============================================================================
 * SPI2 中断入口 -> BSP SPI 只发模式 EOT 完成分发
 * ========================================================================== */

void SPI2_IRQHandler(void)
{
    Bsp_Stm32h7_SpiIrqHandler(SPI2);
}

/* ============================================================================
 * HAL 时基 TIM7 中断入口
 * ========================================================================== */

void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}
