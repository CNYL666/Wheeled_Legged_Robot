#ifndef ROBOT_NEO_D_PLATFORM_BSP_BOARD_BOARD_CONFIG_H
#define ROBOT_NEO_D_PLATFORM_BSP_BOARD_BOARD_CONFIG_H

#include "bsp_types.h"
#include "bsp_gpio.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "bsp_spi.h"
#include "bsp_pwm.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 板级 GPIO 描述（不暴露 HAL 类型） */
typedef struct {
    uint8_t port_index;     /* 0=GPIOA ... 6=GPIOG */
    uint8_t pin_number;     /* 0..15 */
} board_gpio_desc_t;

/** 板级 DMA 通道描述（不暴露 HAL/LL 类型） */
typedef struct {
    uint8_t dma_instance;   /* 0=无此通道，1=DMA1，2=DMA2 */
    uint8_t stream;         /* DMA stream 编号 0..7 */
    uint8_t request;        /* DMAMUX1 请求编号 */
} board_dma_channel_t;

/**
 * @brief 获取逻辑 GPIO 对应的板级引脚描述
 * @note  具体引脚号来自当前 CubeMX 工程 main.h 的 USER 配置
 */
bsp_status_e Board_Config_GetGpio(bsp_gpio_id_e id,
                                  board_gpio_desc_t *out_desc);

/** 逻辑 CAN 通道 -> STM32 FDCAN 实例编号（1/2/3） */
bsp_status_e Board_Config_GetCanInstance(bsp_can_ch_e channel,
                                         uint8_t *out_instance);

/** 逻辑 UART 通道 -> STM32 USART/UART 实例编号（1/5/7/10 等） */
bsp_status_e Board_Config_GetUartInstance(bsp_uart_ch_e channel,
                                          uint8_t *out_instance);

/** 逻辑 SPI 通道 -> STM32 SPI 实例编号（如 2=SPI2） */
bsp_status_e Board_Config_GetSpiInstance(bsp_spi_ch_e channel,
                                         uint8_t *out_instance);

/**
 * @brief 逻辑 PWM 通道 -> STM32 TIM 实例与通道号
 * @param out_tim_instance TIM 实例编号（如 3/12）
 * @param out_channel      TIM 通道号（1..4）
 */
bsp_status_e Board_Config_GetPwmInstance(bsp_pwm_ch_e channel,
                                         uint8_t *out_tim_instance,
                                         uint8_t *out_channel);

/** 逻辑 UART 通道的 TX/RX DMA 资源映射（dma_instance=0 表示无该方向 DMA） */
bsp_status_e Board_Config_GetUartDma(bsp_uart_ch_e channel,
                                     board_dma_channel_t *out_tx,
                                     board_dma_channel_t *out_rx);

/** 逻辑 SPI 通道的 TX/RX DMA 资源映射 */
bsp_status_e Board_Config_GetSpiDma(bsp_spi_ch_e channel,
                                    board_dma_channel_t *out_tx,
                                    board_dma_channel_t *out_rx);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_BOARD_BOARD_CONFIG_H */
