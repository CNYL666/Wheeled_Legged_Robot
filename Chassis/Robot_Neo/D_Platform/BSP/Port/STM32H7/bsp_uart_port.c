/**
  * @file    bsp_uart_port.c
  * @brief   BSP UART 接口的 STM32H7 LL 适配实现
  *          - 轮询收发：Bsp_Uart_Send / Bsp_Uart_RecvByte
  *          - DMA 非阻塞收发：模仿 HAL_UART_xxx_DMA 的调用与回调语义
  * @note    当前工程串口由 CubeMX 完成引脚/波特率初始化；
  *          DMA 流与请求编号由 Board_Config_GetUartDma() 统一给出
  */

#include "bsp_stm32h7_port.h"
#include "bsp_uart.h"
#include "board_config.h"

#define BSP_UART_POLL_SPIN_LIMIT    (200000u)
#define BSP_UART_EVENT_NUM          (3u)

typedef struct {
    bsp_uart_callback_t callback;
    void *user_ctx;
} uart_cb_entry_t;

typedef struct {
    uart_cb_entry_t entries[BSP_UART_EVENT_NUM];
} uart_cb_table_t;

typedef struct {
    uint8_t tx_busy;
    uint8_t rx_busy;
    uint8_t tx_wait_tc;
    uint8_t rx_idle_mode;       /* 1=当前 RX 为 ReceiveToIdle 模式 */
    bsp_uart_rx_event_e rx_event;  /* 最近一次接收事件类型 */
    uint16_t rx_total_len;      /* ReceiveToIdle 挂载时的缓冲长度 */
    uint32_t error_code;        /* 累计 UART 错误码，供 TakeErrorCode 读取 */
} uart_dma_flag_t;

typedef struct {
    bsp_uart_ch_e channel;
    uint8_t is_tx;
} uart_dma_ctx_t;

static uart_cb_table_t s_uart_cb[BSP_UART_CH_NUM];
static uart_dma_flag_t s_uart_dma[BSP_UART_CH_NUM];
static uart_dma_ctx_t s_uart_dma_ctx[BSP_UART_CH_NUM][2u];

/* ---------------- 内部工具 ---------------- */

static bsp_uart_ch_e Bsp_Uart_ChannelFromInstance(const USART_TypeDef *usart)
{
    uint32_t ch;

    for (ch = 0u; ch < (uint32_t)BSP_UART_CH_NUM; ch++) {
        if (Bsp_Stm32h7_UartGetInstance((bsp_uart_ch_e)ch) == usart) {
            return (bsp_uart_ch_e)ch;
        }
    }
    return BSP_UART_CH_NUM; /* 非法通道标记 */
}

static void Bsp_Uart_Notify(bsp_uart_ch_e channel,
                            bsp_uart_event_e event,
                            bsp_status_e status)
{
    bsp_uart_callback_t callback;

    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        ((uint32_t)event >= (uint32_t)BSP_UART_EVENT_NUM)) {
        return;
    }

    callback = s_uart_cb[channel].entries[event].callback;
    if (callback != NULL) {
        callback(channel, event, status,
                 s_uart_cb[channel].entries[event].user_ctx);
    }
}

static void Bsp_Uart_DmaCpltCallback(void *user_ctx, bsp_status_e status)
{
    uart_dma_ctx_t *ctx = (uart_dma_ctx_t *)user_ctx;
    bsp_uart_ch_e channel;
    USART_TypeDef *usart;

    if (ctx == NULL) {
        return;
    }
    channel = ctx->channel;
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return;
    }

    if (status != BSP_OK) {
        if (ctx->is_tx != 0u) {
            LL_USART_DisableDMAReq_TX(usart);
            LL_USART_DisableIT_TC(usart);
            s_uart_dma[channel].tx_wait_tc = 0u;
            s_uart_dma[channel].tx_busy = 0u;
        } else {
            LL_USART_DisableDMAReq_RX(usart);
            s_uart_dma[channel].rx_busy = 0u;
        }
        Bsp_Uart_Notify(channel, BSP_UART_EVENT_ERROR, status);
        return;
    }

    if (ctx->is_tx != 0u) {
        /* DMA 仅把最后一字节写入 TDR，需等 UART TC 才能通知上层发送完成 */
        LL_USART_DisableDMAReq_TX(usart);
        s_uart_dma[channel].tx_wait_tc = 1u;
        LL_USART_EnableIT_TC(usart);
    } else {
        LL_USART_DisableDMAReq_RX(usart);
        LL_USART_DisableIT_IDLE(usart);
        s_uart_dma[channel].rx_busy = 0u;
        s_uart_dma[channel].rx_idle_mode = 0u;
        s_uart_dma[channel].rx_event = BSP_UART_RXEVENT_TC;
        Bsp_Uart_Notify(channel, BSP_UART_EVENT_RX_CPLT, BSP_OK);
    }
}

/* ---------------- 底层实例映射 ---------------- */

USART_TypeDef *Bsp_Stm32h7_UartGetInstance(bsp_uart_ch_e channel)
{
    uint8_t instance = 0u;

    if (Board_Config_GetUartInstance(channel, &instance) != BSP_OK) {
        return NULL;
    }

    switch (instance) {
        case 1u:  return USART1;
        case 2u:  return USART2;
        case 3u:  return USART3;
        case 5u:  return UART5;
        case 7u:  return UART7;
        case 10u: return USART10;
        default:  return NULL;
    }
}

/** 由 stm32h7xx_it.c 的 USARTx_IRQHandler 转发，处理 TC / IDLE / 错误中断 */
void Bsp_Stm32h7_UartIrqHandler(USART_TypeDef *usart)
{
    bsp_uart_ch_e channel;

    if (usart == NULL) {
        return;
    }

    channel = Bsp_Uart_ChannelFromInstance(usart);
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return;
    }

    if ((s_uart_dma[channel].tx_wait_tc != 0u) &&
        (LL_USART_IsActiveFlag_TC(usart) != 0u)) {
        LL_USART_ClearFlag_TC(usart);
        LL_USART_DisableIT_TC(usart);
        s_uart_dma[channel].tx_wait_tc = 0u;
        s_uart_dma[channel].tx_busy = 0u;
        Bsp_Uart_Notify(channel, BSP_UART_EVENT_TX_CPLT, BSP_OK);
    }

    /* 接收空闲中断：通知上层读取剩余计数后自行重挂 DMA */
    if ((s_uart_dma[channel].rx_idle_mode != 0u) &&
        (LL_USART_IsActiveFlag_IDLE(usart) != 0u)) {
        LL_USART_ClearFlag_IDLE(usart);
        LL_USART_DisableDMAReq_RX(usart);
        LL_USART_DisableIT_IDLE(usart);
        s_uart_dma[channel].rx_busy = 0u;
        s_uart_dma[channel].rx_idle_mode = 0u;
        s_uart_dma[channel].rx_event = BSP_UART_RXEVENT_IDLE;
        Bsp_Uart_Notify(channel, BSP_UART_EVENT_RX_CPLT, BSP_OK);
    }

    /* 错误标志：记录错误码并通知上层 */
    {
        uint32_t err = 0u;
        if (LL_USART_IsActiveFlag_ORE(usart)) { err |= 0x08u; LL_USART_ClearFlag_ORE(usart); }
        if (LL_USART_IsActiveFlag_NE(usart))  { err |= 0x04u; LL_USART_ClearFlag_NE(usart); }
        if (LL_USART_IsActiveFlag_PE(usart))  { err |= 0x02u; LL_USART_ClearFlag_PE(usart); }
        if (LL_USART_IsActiveFlag_FE(usart))  { err |= 0x01u; LL_USART_ClearFlag_FE(usart); }
        if (err != 0u) {
            s_uart_dma[channel].error_code |= err;
            Bsp_Uart_Notify(channel, BSP_UART_EVENT_ERROR, BSP_ERROR);
        }
    }
}

/* ---------------- 初始化与轮询模式 ---------------- */

bsp_status_e Bsp_Uart_Init(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Bsp_Stm32h7_UartGetInstance(channel) == NULL) {
        return BSP_NOT_INIT;
    }
    return BSP_OK;
}

bsp_status_e Bsp_Uart_Send(bsp_uart_ch_e channel,
                           const uint8_t *data,
                           uint16_t len)
{
    USART_TypeDef *uart = Bsp_Stm32h7_UartGetInstance(channel);
    uint16_t index;
    uint32_t spin;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if ((s_uart_dma[channel].tx_busy != 0u) ||
        (s_uart_dma[channel].tx_wait_tc != 0u)) {
        return BSP_BUSY;
    }
    if ((uart == NULL) || ((data == NULL) && (len != 0u))) {
        return BSP_INVALID_PARAM;
    }

    for (index = 0u; index < len; index++) {
        spin = BSP_UART_POLL_SPIN_LIMIT;
        while (LL_USART_IsActiveFlag_TXE(uart) == 0u) {
            if (--spin == 0u) {
                return BSP_TIMEOUT;
            }
        }
        LL_USART_TransmitData8(uart, data[index]);
    }

    spin = BSP_UART_POLL_SPIN_LIMIT;
    while (LL_USART_IsActiveFlag_TC(uart) == 0u) {
        if (--spin == 0u) {
            return BSP_TIMEOUT;
        }
    }
    return BSP_OK;
}

bsp_status_e Bsp_Uart_RecvByte(bsp_uart_ch_e channel, uint8_t *out_byte)
{
    USART_TypeDef *uart = Bsp_Stm32h7_UartGetInstance(channel);

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (s_uart_dma[channel].rx_busy != 0u) {
        return BSP_BUSY;
    }
    if ((uart == NULL) || (out_byte == NULL)) {
        return BSP_INVALID_PARAM;
    }
    if (LL_USART_IsActiveFlag_RXNE(uart) == 0u) {
        return BSP_EMPTY;
    }

    *out_byte = LL_USART_ReceiveData8(uart);
    return BSP_OK;
}

/* ---------------- DMA 非阻塞模式 ---------------- */

bsp_status_e Bsp_Uart_Transmit_DMA(bsp_uart_ch_e channel,
                                   const uint8_t *data,
                                   uint16_t len)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;
    uart_dma_ctx_t *ctx;
    bsp_status_e status;

    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        (data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if (tx_dma.dma_instance == 0u) {
        return BSP_UNSUPPORTED;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    if ((s_uart_dma[channel].tx_busy != 0u) ||
        (s_uart_dma[channel].tx_wait_tc != 0u)) {
        return BSP_BUSY;
    }

    ctx = &s_uart_dma_ctx[channel][1u];
    ctx->channel = channel;
    ctx->is_tx = 1u;

    LL_USART_ClearFlag_TC(usart);
    s_uart_dma[channel].tx_busy = 1u;
    status = Bsp_Stm32h7_DmaStart(&tx_dma,
                                  LL_DMA_DIRECTION_MEMORY_TO_PERIPH,
                                  (uint32_t)(uintptr_t)data,
                                  (uint32_t)(uintptr_t)&usart->TDR,
                                  len,
                                  Bsp_Uart_DmaCpltCallback,
                                  ctx);
    if (status != BSP_OK) {
        s_uart_dma[channel].tx_busy = 0u;
        return status;
    }

    LL_USART_EnableDMAReq_TX(usart);
    return BSP_OK;
}

bsp_status_e Bsp_Uart_Receive_DMA(bsp_uart_ch_e channel,
                                  uint8_t *data,
                                  uint16_t len)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;
    uart_dma_ctx_t *ctx;
    bsp_status_e status;

    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        (data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if (rx_dma.dma_instance == 0u) {
        return BSP_UNSUPPORTED;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    if (s_uart_dma[channel].rx_busy != 0u) {
        return BSP_BUSY;
    }

    ctx = &s_uart_dma_ctx[channel][0u];
    ctx->channel = channel;
    ctx->is_tx = 0u;

    s_uart_dma[channel].rx_busy = 1u;
    status = Bsp_Stm32h7_DmaStart(&rx_dma,
                                  LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                                  (uint32_t)(uintptr_t)&usart->RDR,
                                  (uint32_t)(uintptr_t)data,
                                  len,
                                  Bsp_Uart_DmaCpltCallback,
                                  ctx);
    if (status != BSP_OK) {
        s_uart_dma[channel].rx_busy = 0u;
        return status;
    }

    LL_USART_EnableDMAReq_RX(usart);
    return BSP_OK;
}

bsp_status_e Bsp_Uart_TransmitReceive_DMA(bsp_uart_ch_e channel,
                                          const uint8_t *tx_data,
                                          uint8_t *rx_data,
                                          uint16_t len)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;
    uart_dma_ctx_t *ctx_tx;
    uart_dma_ctx_t *ctx_rx;
    bsp_status_e status;

    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        (tx_data == NULL) || (rx_data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if ((tx_dma.dma_instance == 0u) || (rx_dma.dma_instance == 0u)) {
        return BSP_UNSUPPORTED;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    if ((s_uart_dma[channel].tx_busy != 0u) ||
        (s_uart_dma[channel].tx_wait_tc != 0u) ||
        (s_uart_dma[channel].rx_busy != 0u)) {
        return BSP_BUSY;
    }

    ctx_rx = &s_uart_dma_ctx[channel][0u];
    ctx_rx->channel = channel;
    ctx_rx->is_tx = 0u;
    ctx_tx = &s_uart_dma_ctx[channel][1u];
    ctx_tx->channel = channel;
    ctx_tx->is_tx = 1u;

    LL_USART_ClearFlag_TC(usart);

    s_uart_dma[channel].rx_busy = 1u;
    status = Bsp_Stm32h7_DmaStart(&rx_dma,
                                  LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                                  (uint32_t)(uintptr_t)&usart->RDR,
                                  (uint32_t)(uintptr_t)rx_data,
                                  len,
                                  Bsp_Uart_DmaCpltCallback,
                                  ctx_rx);
    if (status != BSP_OK) {
        s_uart_dma[channel].rx_busy = 0u;
        return status;
    }
    LL_USART_EnableDMAReq_RX(usart);

    s_uart_dma[channel].tx_busy = 1u;
    status = Bsp_Stm32h7_DmaStart(&tx_dma,
                                  LL_DMA_DIRECTION_MEMORY_TO_PERIPH,
                                  (uint32_t)(uintptr_t)tx_data,
                                  (uint32_t)(uintptr_t)&usart->TDR,
                                  len,
                                  Bsp_Uart_DmaCpltCallback,
                                  ctx_tx);
    if (status != BSP_OK) {
        LL_USART_DisableDMAReq_RX(usart);
        (void)Bsp_Stm32h7_DmaStop(&rx_dma);
        s_uart_dma[channel].rx_busy = 0u;
        s_uart_dma[channel].tx_busy = 0u;
        return status;
    }
    LL_USART_EnableDMAReq_TX(usart);
    return BSP_OK;
}

bsp_status_e Bsp_Uart_Abort_DMA(bsp_uart_ch_e channel)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }

    if ((s_uart_dma[channel].tx_busy != 0u) ||
        (s_uart_dma[channel].tx_wait_tc != 0u)) {
        if (tx_dma.dma_instance != 0u) {
            (void)Bsp_Stm32h7_DmaStop(&tx_dma);
        }
        LL_USART_DisableDMAReq_TX(usart);
        LL_USART_DisableIT_TC(usart);
        LL_USART_ClearFlag_TC(usart);
        s_uart_dma[channel].tx_busy = 0u;
        s_uart_dma[channel].tx_wait_tc = 0u;
    }

    if (s_uart_dma[channel].rx_busy != 0u) {
        if (rx_dma.dma_instance != 0u) {
            (void)Bsp_Stm32h7_DmaStop(&rx_dma);
        }
        LL_USART_DisableDMAReq_RX(usart);
        s_uart_dma[channel].rx_busy = 0u;
    }
    return BSP_OK;
}

bsp_status_e Bsp_Uart_RegisterCallback(bsp_uart_ch_e channel,
                                       bsp_uart_event_e event,
                                       bsp_uart_callback_t callback,
                                       void *user_ctx)
{
    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        ((uint32_t)event >= (uint32_t)BSP_UART_EVENT_NUM)) {
        return BSP_INVALID_PARAM;
    }

    s_uart_cb[channel].entries[event].callback = callback;
    s_uart_cb[channel].entries[event].user_ctx = user_ctx;
    return BSP_OK;
}

bsp_uart_dma_state_e Bsp_Uart_GetDmaState(bsp_uart_ch_e channel)
{
    uint8_t tx_busy;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_UART_DMA_STATE_READY;
    }

    tx_busy = ((s_uart_dma[channel].tx_busy != 0u) ||
               (s_uart_dma[channel].tx_wait_tc != 0u)) ? 1u : 0u;

    if ((tx_busy != 0u) && (s_uart_dma[channel].rx_busy != 0u)) {
        return BSP_UART_DMA_STATE_BUSY_TX_RX;
    }
    if (tx_busy != 0u) {
        return BSP_UART_DMA_STATE_BUSY_TX;
    }
    if (s_uart_dma[channel].rx_busy != 0u) {
        return BSP_UART_DMA_STATE_BUSY_RX;
    }
    return BSP_UART_DMA_STATE_READY;
}

/* ==================== 空闲帧接收与控制 ==================== */

bsp_status_e Bsp_Uart_ReceiveToIdle_DMA(bsp_uart_ch_e channel,
                                        uint8_t *data,
                                        uint16_t len)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;
    uart_dma_ctx_t *ctx;
    bsp_status_e status;

    if (((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) ||
        (data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if (rx_dma.dma_instance == 0u) {
        return BSP_UNSUPPORTED;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    if (s_uart_dma[channel].rx_busy != 0u) {
        return BSP_BUSY;
    }

    ctx = &s_uart_dma_ctx[channel][0u];
    ctx->channel = channel;
    ctx->is_tx = 0u;

    s_uart_dma[channel].rx_event = BSP_UART_RXEVENT_NONE;
    s_uart_dma[channel].rx_total_len = len;
    s_uart_dma[channel].rx_busy = 1u;
    s_uart_dma[channel].rx_idle_mode = 1u;

    status = Bsp_Stm32h7_DmaStart(&rx_dma,
                                  LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                                  (uint32_t)(uintptr_t)&usart->RDR,
                                  (uint32_t)(uintptr_t)data,
                                  len,
                                  Bsp_Uart_DmaCpltCallback,
                                  ctx);
    if (status != BSP_OK) {
        s_uart_dma[channel].rx_busy = 0u;
        s_uart_dma[channel].rx_idle_mode = 0u;
        return status;
    }

    LL_USART_ClearFlag_IDLE(usart);
    LL_USART_EnableIT_IDLE(usart);
    LL_USART_EnableDMAReq_RX(usart);
    return BSP_OK;
}

bsp_uart_rx_event_e Bsp_Uart_GetRxEvent(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_UART_RXEVENT_NONE;
    }
    return s_uart_dma[channel].rx_event;
}

bsp_status_e Bsp_Uart_GetRxCounter(bsp_uart_ch_e channel, uint16_t *out_remaining)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;

    if ((out_remaining == NULL) ||
        ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM)) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    *out_remaining = Bsp_Stm32h7_DmaGetRemaining(&rx_dma);
    return BSP_OK;
}

bsp_status_e Bsp_Uart_ClearIdleFlag(bsp_uart_ch_e channel)
{
    USART_TypeDef *usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    LL_USART_ClearFlag_IDLE(usart);
    return BSP_OK;
}

bsp_status_e Bsp_Uart_ClearErrorFlags(bsp_uart_ch_e channel)
{
    USART_TypeDef *usart = Bsp_Stm32h7_UartGetInstance(channel);
    if (usart == NULL) {
        return BSP_NOT_INIT;
    }
    LL_USART_ClearFlag_ORE(usart);
    LL_USART_ClearFlag_NE(usart);
    LL_USART_ClearFlag_PE(usart);
    LL_USART_ClearFlag_FE(usart);
    LL_USART_ClearFlag_IDLE(usart);
    s_uart_dma[channel].error_code = 0u;
    return BSP_OK;
}

uint32_t Bsp_Uart_TakeErrorCode(bsp_uart_ch_e channel)
{
    uint32_t err;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return 0u;
    }
    err = s_uart_dma[channel].error_code;
    s_uart_dma[channel].error_code = 0u;
    return err;
}

bsp_status_e Bsp_Uart_AbortReceive_IT(bsp_uart_ch_e channel)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if (s_uart_dma[channel].rx_busy == 0u) {
        return BSP_OK;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    (void)Bsp_Stm32h7_DmaStop(&rx_dma);
    if (usart != NULL) {
        LL_USART_DisableDMAReq_RX(usart);
        LL_USART_DisableIT_IDLE(usart);
    }
    s_uart_dma[channel].rx_busy = 0u;
    s_uart_dma[channel].rx_idle_mode = 0u;
    return BSP_OK;
}

bsp_status_e Bsp_Uart_AbortTransmit_IT(bsp_uart_ch_e channel)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    USART_TypeDef *usart;

    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetUartDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if ((s_uart_dma[channel].tx_busy == 0u) &&
        (s_uart_dma[channel].tx_wait_tc == 0u)) {
        return BSP_OK;
    }
    usart = Bsp_Stm32h7_UartGetInstance(channel);
    (void)Bsp_Stm32h7_DmaStop(&tx_dma);
    if (usart != NULL) {
        LL_USART_DisableDMAReq_TX(usart);
        LL_USART_DisableIT_TC(usart);
        LL_USART_ClearFlag_TC(usart);
    }
    s_uart_dma[channel].tx_busy = 0u;
    s_uart_dma[channel].tx_wait_tc = 0u;
    return BSP_OK;
}

bsp_status_e Bsp_Uart_Abort_IT(bsp_uart_ch_e channel)
{
    (void)Bsp_Uart_AbortReceive_IT(channel);
    (void)Bsp_Uart_AbortTransmit_IT(channel);
    return BSP_OK;
}

uint8_t Bsp_Uart_IsTxBusy(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return 0u;
    }
    return ((s_uart_dma[channel].tx_busy != 0u) ||
            (s_uart_dma[channel].tx_wait_tc != 0u)) ? 1u : 0u;
}

uint8_t Bsp_Uart_IsRxBusy(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) {
        return 0u;
    }
    return (s_uart_dma[channel].rx_busy != 0u) ? 1u : 0u;
}
