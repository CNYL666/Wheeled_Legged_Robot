#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_BOARD_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_BOARD_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 板级底层初始化：HAL、系统时钟、外设（GPIO/DMA/SPI/TIM/UART/FDCAN）
 * @note  对应原 Core/Src/main.c 中的硬件初始化部分，供应用入口在调度器启动前调用
 */
bsp_status_e Bsp_Board_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_BOARD_H */
