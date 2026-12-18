#ifndef ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_PORT_H
#define ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_PORT_H

/* 本文件仅供 BSP/Port/STM32H7 内部使用，上层禁止包含 */
#include "main.h"
#include "bsp_types.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "bsp_spi.h"
#include "bsp_pwm.h"
#include "board_config.h"
#include "bsp_stm32h7_dma.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- CAN 内部对接 ---------------- */
FDCAN_HandleTypeDef *Bsp_Stm32h7_CanGetHandle(bsp_can_ch_e channel);
bsp_can_ch_e Bsp_Stm32h7_CanChannelFromHandle(const FDCAN_HandleTypeDef *handle);
void Bsp_Stm32h7_CanNotifyRxFromIsr(bsp_can_ch_e channel);

/* ---------------- UART 内部对接 ---------------- */
USART_TypeDef *Bsp_Stm32h7_UartGetInstance(bsp_uart_ch_e channel);
void Bsp_Stm32h7_UartIrqHandler(USART_TypeDef *usart);

/* ---------------- SPI 内部对接 ---------------- */
SPI_TypeDef *Bsp_Stm32h7_SpiGetInstance(bsp_spi_ch_e channel);
void Bsp_Stm32h7_SpiIrqHandler(SPI_TypeDef *spi);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_PORT_STM32H7_BSP_STM32H7_PORT_H */
