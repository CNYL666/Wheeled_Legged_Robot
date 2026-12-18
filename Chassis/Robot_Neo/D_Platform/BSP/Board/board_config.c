/**
  * @file    board_config.c
  * @brief   板级资源映射表（不依赖 HAL/LL，只提供硬件中立的描述）
  * @note    修改硬件引脚/外设分配时只需修改本文件与 BSP/Port 映射
  */

#include "board_config.h"

/* ---------------- GPIO 描述表：逻辑 ID -> 端口索引/引脚号 ---------------- */
/* 端口索引：0=GPIOA, 1=GPIOB, 2=GPIOC, 3=GPIOD, 4=GPIOE, 5=GPIOF, 6=GPIOG */
static const board_gpio_desc_t s_board_gpio_map[BSP_GPIO_ID_NUM] = {
    [BSP_GPIO_ID_ACC_CS]    = { 2u, 0u },   /* PC0  ACC_CS */
    [BSP_GPIO_ID_GYRO_CS]   = { 2u, 3u },   /* PC3  GYRO_CS */
    [BSP_GPIO_ID_DO]        = { 0u, 2u },   /* PA2  DO */
    [BSP_GPIO_ID_CS]        = { 4u, 9u },   /* PE9  CS */
    [BSP_GPIO_ID_ACC_INT]   = { 4u, 10u },  /* PE10 ACC_INT */
    [BSP_GPIO_ID_GYRO_INT]  = { 4u, 12u },  /* PE12 GYRO_INT */
    [BSP_GPIO_ID_CLK]       = { 4u, 13u },  /* PE13 CLK */
};

/* ---------------- 外设实例映射表 ---------------- */
static const uint8_t s_board_can_instance_map[BSP_CAN_CH_NUM] = {
    [BSP_CAN_CH_1] = 1u,    /* FDCAN1 */
    [BSP_CAN_CH_2] = 2u,    /* FDCAN2 */
    [BSP_CAN_CH_3] = 3u,    /* FDCAN3 */
};

/* UART5 / UART7 / USART1 / USART2 / USART3 / USART10 */
static const uint8_t s_board_uart_instance_map[BSP_UART_CH_NUM] = {
    [BSP_UART_CH_0] = 5u,   /* UART5  */
    [BSP_UART_CH_1] = 7u,   /* UART7  */
    [BSP_UART_CH_2] = 1u,   /* USART1 */
    [BSP_UART_CH_3] = 2u,   /* USART2 */
    [BSP_UART_CH_4] = 3u,   /* USART3 */
    [BSP_UART_CH_5] = 10u,  /* USART10 */
};

static const uint8_t s_board_spi_instance_map[BSP_SPI_CH_NUM] = {
    [BSP_SPI_CH_IMU] = 2u,  /* SPI2 */
};

typedef struct {
    uint8_t tim_instance;   /* TIM 实例编号 */
    uint8_t channel;        /* TIM 通道号 1..4 */
} board_pwm_map_t;

static const board_pwm_map_t s_board_pwm_map[BSP_PWM_CH_NUM] = {
    [BSP_PWM_CH_0] = { 3u, 4u },    /* TIM3_CH4  (PB1)  */
    [BSP_PWM_CH_1] = { 12u, 2u },   /* TIM12_CH2 (PB15) */
};

typedef struct {
    board_dma_channel_t tx;
    board_dma_channel_t rx;
} board_dma_pair_t;

/*
 * UART DMA 资源表，与 CubeMX usart.c 中的 DMA 分配保持一致：
 *   UART5  : RX DMA2 Stream0 (LL_DMAMUX1_REQ_UART5_RX = 65)，无 TX DMA（仅 RX 方向）
 *   UART7  : TX DMA2 Stream2 (req 80)，RX DMA2 Stream1 (req 79)
 *   USART1 : TX DMA1 Stream0 (req 42)，RX DMA1 Stream1 (req 41)
 *   USART2 : TX DMA1 Stream5 (req 44)，RX DMA1 Stream4 (req 43)
 *   USART3 : TX DMA1 Stream7 (req 46)，RX DMA1 Stream6 (req 45)
 *   USART10: TX DMA1 Stream3 (req 119)，RX DMA1 Stream2 (req 118)
 */
static const board_dma_pair_t s_board_uart_dma_map[BSP_UART_CH_NUM] = {
    [BSP_UART_CH_0] = { .tx = { 0u, 0u, 0u },   .rx = { 2u, 0u, 65u } },
    [BSP_UART_CH_1] = { .tx = { 2u, 2u, 80u },  .rx = { 2u, 1u, 79u } },
    [BSP_UART_CH_2] = { .tx = { 1u, 0u, 42u },  .rx = { 1u, 1u, 41u } },
    [BSP_UART_CH_3] = { .tx = { 1u, 5u, 44u },  .rx = { 1u, 4u, 43u } },
    [BSP_UART_CH_4] = { .tx = { 1u, 7u, 46u },  .rx = { 1u, 6u, 45u } },
    [BSP_UART_CH_5] = { .tx = { 1u, 3u, 119u }, .rx = { 1u, 2u, 118u } },
};

/*
 * SPI DMA 资源表：
 *   SPI2 TX DMA2 Stream3 (LL_DMAMUX1_REQ_SPI2_TX = 40)
 *   SPI2 RX DMA2 Stream4 (LL_DMAMUX1_REQ_SPI2_RX = 39)
 */
static const board_dma_pair_t s_board_spi_dma_map[BSP_SPI_CH_NUM] = {
    [BSP_SPI_CH_IMU] = { .tx = { 2u, 3u, 40u }, .rx = { 2u, 4u, 39u } },
};

bsp_status_e Board_Config_GetGpio(bsp_gpio_id_e id,
                                  board_gpio_desc_t *out_desc)
{
    if ((out_desc == NULL) || ((uint32_t)id >= (uint32_t)BSP_GPIO_ID_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_desc = s_board_gpio_map[id];
    return BSP_OK;
}

bsp_status_e Board_Config_GetCanInstance(bsp_can_ch_e channel,
                                         uint8_t *out_instance)
{
    if ((out_instance == NULL) || ((uint32_t)channel >= (uint32_t)BSP_CAN_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_instance = s_board_can_instance_map[channel];
    return BSP_OK;
}

bsp_status_e Board_Config_GetUartInstance(bsp_uart_ch_e channel,
                                          uint8_t *out_instance)
{
    if ((out_instance == NULL) || ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_instance = s_board_uart_instance_map[channel];
    return BSP_OK;
}

bsp_status_e Board_Config_GetSpiInstance(bsp_spi_ch_e channel,
                                         uint8_t *out_instance)
{
    if ((out_instance == NULL) || ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_instance = s_board_spi_instance_map[channel];
    return BSP_OK;
}

bsp_status_e Board_Config_GetPwmInstance(bsp_pwm_ch_e channel,
                                         uint8_t *out_tim_instance,
                                         uint8_t *out_channel)
{
    if ((out_tim_instance == NULL) || (out_channel == NULL) ||
        ((uint32_t)channel >= (uint32_t)BSP_PWM_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_tim_instance = s_board_pwm_map[channel].tim_instance;
    *out_channel = s_board_pwm_map[channel].channel;
    return BSP_OK;
}

bsp_status_e Board_Config_GetUartDma(bsp_uart_ch_e channel,
                                     board_dma_channel_t *out_tx,
                                     board_dma_channel_t *out_rx)
{
    if ((out_tx == NULL) || (out_rx == NULL) ||
        ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_tx = s_board_uart_dma_map[channel].tx;
    *out_rx = s_board_uart_dma_map[channel].rx;
    return BSP_OK;
}

bsp_status_e Board_Config_GetSpiDma(bsp_spi_ch_e channel,
                                    board_dma_channel_t *out_tx,
                                    board_dma_channel_t *out_rx)
{
    if ((out_tx == NULL) || (out_rx == NULL) ||
        ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    *out_tx = s_board_spi_dma_map[channel].tx;
    *out_rx = s_board_spi_dma_map[channel].rx;
    return BSP_OK;
}
