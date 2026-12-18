/**
  * @file    bsp_spi_port.c
  * @brief   BSP SPI 接口的 STM32H7 LL 适配实现
  *          - 轮询收发：Bsp_Spi_Transfer
  *          - DMA 非阻塞收发：模仿 HAL_SPI_xxx_DMA 的调用与回调语义
  * @note    SPI2 的 TX/RX DMA 流与请求编号由 Board_Config_GetSpiDma() 给出
  */

#include "bsp_stm32h7_port.h"
#include "bsp_spi.h"
#include "board_config.h"

#define BSP_SPI_POLL_SPIN_LIMIT         (200000u)
#define BSP_SPI_EVENT_NUM               (4u)
#define BSP_SPI_DMA_RX_DUMMY_MAX_LEN    (64u)
#define BSP_SPI_MODE_NONE               (0u)
#define BSP_SPI_MODE_TX_ONLY            (1u)
#define BSP_SPI_MODE_RX_ONLY            (2u)
#define BSP_SPI_MODE_TX_RX              (3u)

typedef struct {
    bsp_spi_callback_t callback;
    void *user_ctx;
} spi_cb_entry_t;

typedef struct {
    spi_cb_entry_t entries[BSP_SPI_EVENT_NUM];
} spi_cb_table_t;

typedef struct {
    uint8_t mode;
    uint8_t tx_done;
    uint8_t rx_done;
    uint8_t wait_eot;
} spi_dma_flag_t;

typedef struct {
    bsp_spi_ch_e channel;
    uint8_t is_tx;
} spi_dma_ctx_t;

static spi_cb_table_t s_spi_cb[BSP_SPI_CH_NUM];
static spi_dma_flag_t s_spi_dma[BSP_SPI_CH_NUM];
static spi_dma_ctx_t s_spi_dma_ctx[BSP_SPI_CH_NUM][2u];
static uint8_t s_spi_rx_dummy[BSP_SPI_DMA_RX_DUMMY_MAX_LEN];
static uint8_t s_spi_dummy_ready;
static uint8_t s_spi_irq_ready;

/* ---------------- 内部工具 ---------------- */

static void Bsp_Spi_EnsureIrqEnabled(void)
{
    if (s_spi_irq_ready != 0u) {
        return;
    }

    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
    HAL_NVIC_SetPriority(SPI2_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);

    s_spi_irq_ready = 1u;
}

static void Bsp_Spi_DummyInit(void)
{
    uint32_t i;

    if (s_spi_dummy_ready != 0u) {
        return;
    }
    for (i = 0u; i < BSP_SPI_DMA_RX_DUMMY_MAX_LEN; i++) {
        s_spi_rx_dummy[i] = 0xFFu;
    }
    s_spi_dummy_ready = 1u;
}

static bsp_spi_ch_e Bsp_Spi_ChannelFromInstance(const SPI_TypeDef *spi)
{
    uint32_t ch;

    for (ch = 0u; ch < (uint32_t)BSP_SPI_CH_NUM; ch++) {
        if (Bsp_Stm32h7_SpiGetInstance((bsp_spi_ch_e)ch) == spi) {
            return (bsp_spi_ch_e)ch;
        }
    }
    return BSP_SPI_CH_NUM; /* 非法通道标记 */
}

static void Bsp_Spi_Notify(bsp_spi_ch_e channel,
                           bsp_spi_event_e event,
                           bsp_status_e status)
{
    bsp_spi_callback_t callback;

    if (((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) ||
        ((uint32_t)event >= (uint32_t)BSP_SPI_EVENT_NUM)) {
        return;
    }

    callback = s_spi_cb[channel].entries[event].callback;
    if (callback != NULL) {
        callback(channel, event, status,
                 s_spi_cb[channel].entries[event].user_ctx);
    }
}

static void Bsp_Spi_CleanupDma(bsp_spi_ch_e channel)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    SPI_TypeDef *spi = Bsp_Stm32h7_SpiGetInstance(channel);

    if (spi != NULL) {
        LL_SPI_DisableDMAReq_TX(spi);
        LL_SPI_DisableDMAReq_RX(spi);
        LL_SPI_DisableIT_EOT(spi);
        LL_SPI_Disable(spi);
        LL_SPI_ClearFlag_EOT(spi);
        LL_SPI_ClearFlag_OVR(spi);
        LL_SPI_ClearFlag_UDR(spi);
        LL_SPI_ClearFlag_TXTF(spi);
    }

    if (Board_Config_GetSpiDma(channel, &tx_dma, &rx_dma) == BSP_OK) {
        if (tx_dma.dma_instance != 0u) {
            (void)Bsp_Stm32h7_DmaStop(&tx_dma);
        }
        if (rx_dma.dma_instance != 0u) {
            (void)Bsp_Stm32h7_DmaStop(&rx_dma);
        }
    }

    if ((uint32_t)channel < (uint32_t)BSP_SPI_CH_NUM) {
        s_spi_dma[channel].mode = BSP_SPI_MODE_NONE;
        s_spi_dma[channel].tx_done = 0u;
        s_spi_dma[channel].rx_done = 0u;
        s_spi_dma[channel].wait_eot = 0u;
    }
}

static void Bsp_Spi_DmaCpltCallback(void *user_ctx, bsp_status_e status)
{
    spi_dma_ctx_t *ctx = (spi_dma_ctx_t *)user_ctx;
    bsp_spi_ch_e channel;
    SPI_TypeDef *spi;
    uint8_t mode;

    if (ctx == NULL) {
        return;
    }
    channel = ctx->channel;
    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return;
    }

    spi = Bsp_Stm32h7_SpiGetInstance(channel);
    if (spi == NULL) {
        return;
    }

    if (status != BSP_OK) {
        Bsp_Spi_CleanupDma(channel);
        Bsp_Spi_Notify(channel, BSP_SPI_EVENT_ERROR, status);
        return;
    }

    if (ctx->is_tx != 0u) {
        s_spi_dma[channel].tx_done = 1u;
    } else {
        s_spi_dma[channel].rx_done = 1u;
    }

    mode = s_spi_dma[channel].mode;

    if (mode == BSP_SPI_MODE_TX_ONLY) {
        if (ctx->is_tx != 0u) {
            /* DMA TC 表示最后一个字节已写入 TXDR，等待 SPI EOT 才算真正发送完成 */
            LL_SPI_DisableDMAReq_TX(spi);
            s_spi_dma[channel].wait_eot = 1u;
            LL_SPI_ClearFlag_EOT(spi);
            LL_SPI_EnableIT_EOT(spi);
        }
    } else if ((mode == BSP_SPI_MODE_RX_ONLY) ||
               (mode == BSP_SPI_MODE_TX_RX)) {
        if ((s_spi_dma[channel].tx_done != 0u) &&
            (s_spi_dma[channel].rx_done != 0u)) {
            bsp_spi_event_e event = (mode == BSP_SPI_MODE_RX_ONLY)
                                        ? BSP_SPI_EVENT_RX_CPLT
                                        : BSP_SPI_EVENT_TX_RX_CPLT;
            Bsp_Spi_CleanupDma(channel);
            Bsp_Spi_Notify(channel, event, BSP_OK);
        }
    } else {
        /* 已被中止或状态异常，忽略 */
    }
}

static bsp_status_e Bsp_Spi_DmaStartInternal(bsp_spi_ch_e channel,
                                            const uint8_t *tx_data,
                                            uint8_t *rx_data,
                                            uint16_t len,
                                            uint8_t mode)
{
    board_dma_channel_t tx_dma;
    board_dma_channel_t rx_dma;
    SPI_TypeDef *spi;
    spi_dma_ctx_t *ctx_tx;
    spi_dma_ctx_t *ctx_rx;
    bsp_status_e status;

    if (((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) ||
        (len == 0u) || (tx_data == NULL) ||
        ((mode != BSP_SPI_MODE_TX_ONLY) && (rx_data == NULL))) {
        return BSP_INVALID_PARAM;
    }
    if (Board_Config_GetSpiDma(channel, &tx_dma, &rx_dma) != BSP_OK) {
        return BSP_INVALID_PARAM;
    }
    if ((tx_dma.dma_instance == 0u) ||
        ((rx_data != NULL) && (rx_dma.dma_instance == 0u))) {
        return BSP_UNSUPPORTED;
    }
    spi = Bsp_Stm32h7_SpiGetInstance(channel);
    if (spi == NULL) {
        return BSP_NOT_INIT;
    }
    if (s_spi_dma[channel].mode != BSP_SPI_MODE_NONE) {
        return BSP_BUSY;
    }

    Bsp_Spi_Init(channel);

    s_spi_dma[channel].mode = mode;
    s_spi_dma[channel].tx_done = 0u;
    s_spi_dma[channel].rx_done = 0u;
    s_spi_dma[channel].wait_eot = 0u;

    LL_SPI_Disable(spi);
    LL_SPI_ClearFlag_EOT(spi);
    LL_SPI_ClearFlag_OVR(spi);
    LL_SPI_ClearFlag_UDR(spi);
    LL_SPI_ClearFlag_TXTF(spi);
    LL_SPI_DisableDMAReq_TX(spi);
    LL_SPI_DisableDMAReq_RX(spi);
    LL_SPI_SetTransferSize(spi, (uint32_t)len);

    ctx_tx = &s_spi_dma_ctx[channel][1u];
    ctx_tx->channel = channel;
    ctx_tx->is_tx = 1u;
    ctx_rx = &s_spi_dma_ctx[channel][0u];
    ctx_rx->channel = channel;
    ctx_rx->is_tx = 0u;

    if (rx_data != NULL) {
        status = Bsp_Stm32h7_DmaStart(&rx_dma,
                                      LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                                      (uint32_t)(uintptr_t)&spi->RXDR,
                                      (uint32_t)(uintptr_t)rx_data,
                                      len,
                                      Bsp_Spi_DmaCpltCallback,
                                      ctx_rx);
        if (status != BSP_OK) {
            s_spi_dma[channel].mode = BSP_SPI_MODE_NONE;
            return status;
        }
        LL_SPI_EnableDMAReq_RX(spi);
    }

    status = Bsp_Stm32h7_DmaStart(&tx_dma,
                                  LL_DMA_DIRECTION_MEMORY_TO_PERIPH,
                                  (uint32_t)(uintptr_t)tx_data,
                                  (uint32_t)(uintptr_t)&spi->TXDR,
                                  len,
                                  Bsp_Spi_DmaCpltCallback,
                                  ctx_tx);
    if (status != BSP_OK) {
        LL_SPI_DisableDMAReq_RX(spi);
        if (rx_data != NULL) {
            (void)Bsp_Stm32h7_DmaStop(&rx_dma);
        }
        s_spi_dma[channel].mode = BSP_SPI_MODE_NONE;
        return status;
    }
    LL_SPI_EnableDMAReq_TX(spi);

    LL_SPI_Enable(spi);
    LL_SPI_StartMasterTransfer(spi);
    return BSP_OK;
}

/* ---------------- 底层实例映射与中断 ---------------- */

SPI_TypeDef *Bsp_Stm32h7_SpiGetInstance(bsp_spi_ch_e channel)
{
    uint8_t instance = 0u;

    if (Board_Config_GetSpiInstance(channel, &instance) != BSP_OK) {
        return NULL;
    }

    switch (instance) {
        case 2u: return SPI2;
        default: return NULL;
    }
}

/** 由 IRQ/ 中的 SPI2_IRQHandler 转发，处理只发模式 EOT 完成中断 */
void Bsp_Stm32h7_SpiIrqHandler(SPI_TypeDef *spi)
{
    bsp_spi_ch_e channel;

    if (spi == NULL) {
        return;
    }
    channel = Bsp_Spi_ChannelFromInstance(spi);
    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return;
    }

    if ((s_spi_dma[channel].mode == BSP_SPI_MODE_TX_ONLY) &&
        (s_spi_dma[channel].wait_eot != 0u) &&
        (LL_SPI_IsActiveFlag_EOT(spi) != 0u)) {
        LL_SPI_ClearFlag_EOT(spi);
        LL_SPI_DisableIT_EOT(spi);
        Bsp_Spi_CleanupDma(channel);
        Bsp_Spi_Notify(channel, BSP_SPI_EVENT_TX_CPLT, BSP_OK);
    }
}

/* ---------------- 初始化与轮询模式 ---------------- */

bsp_status_e Bsp_Spi_Init(bsp_spi_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Bsp_Stm32h7_SpiGetInstance(channel) == NULL) {
        return BSP_NOT_INIT;
    }

    Bsp_Spi_EnsureIrqEnabled();
    Bsp_Spi_DummyInit();
    return BSP_OK;
}

bsp_status_e Bsp_Spi_Transfer(bsp_spi_ch_e channel,
                              const uint8_t *tx_data,
                              uint8_t *rx_data,
                              uint16_t len)
{
    SPI_TypeDef *spi = Bsp_Stm32h7_SpiGetInstance(channel);
    uint16_t index;
    uint32_t spin;
    uint8_t tx_byte;
    uint8_t rx_byte;

    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (s_spi_dma[channel].mode != BSP_SPI_MODE_NONE) {
        return BSP_BUSY;
    }
    if ((spi == NULL) || ((tx_data == NULL) && (rx_data == NULL) && (len != 0u))) {
        return BSP_INVALID_PARAM;
    }
    if (len == 0u) {
        return BSP_OK;
    }

    LL_SPI_Disable(spi);
    LL_SPI_ClearFlag_EOT(spi);
    LL_SPI_ClearFlag_OVR(spi);
    LL_SPI_ClearFlag_UDR(spi);
    LL_SPI_ClearFlag_TXTF(spi);
    LL_SPI_SetTransferSize(spi, (uint32_t)len);
    LL_SPI_Enable(spi);
    LL_SPI_StartMasterTransfer(spi);

    for (index = 0u; index < len; index++) {
        tx_byte = (tx_data != NULL) ? tx_data[index] : 0xFFu;

        spin = BSP_SPI_POLL_SPIN_LIMIT;
        while (LL_SPI_IsActiveFlag_TXP(spi) == 0u) {
            if (--spin == 0u) {
                LL_SPI_Disable(spi);
                return BSP_TIMEOUT;
            }
        }
        LL_SPI_TransmitData8(spi, tx_byte);

        spin = BSP_SPI_POLL_SPIN_LIMIT;
        while (LL_SPI_IsActiveFlag_RXP(spi) == 0u) {
            if (--spin == 0u) {
                LL_SPI_Disable(spi);
                return BSP_TIMEOUT;
            }
        }
        rx_byte = LL_SPI_ReceiveData8(spi);
        if (rx_data != NULL) {
            rx_data[index] = rx_byte;
        }
    }

    spin = BSP_SPI_POLL_SPIN_LIMIT;
    while (LL_SPI_IsActiveFlag_EOT(spi) == 0u) {
        if (--spin == 0u) {
            LL_SPI_Disable(spi);
            return BSP_TIMEOUT;
        }
    }
    LL_SPI_ClearFlag_EOT(spi);
    LL_SPI_Disable(spi);
    return BSP_OK;
}

/* ---------------- DMA 非阻塞模式 ---------------- */

bsp_status_e Bsp_Spi_Transmit_DMA(bsp_spi_ch_e channel,
                                  const uint8_t *data,
                                  uint16_t len)
{
    if ((data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    return Bsp_Spi_DmaStartInternal(channel, data, NULL, len,
                                    BSP_SPI_MODE_TX_ONLY);
}

bsp_status_e Bsp_Spi_Receive_DMA(bsp_spi_ch_e channel,
                                 uint8_t *data,
                                 uint16_t len)
{
    if ((data == NULL) || (len == 0u) ||
        (len > BSP_SPI_DMA_RX_DUMMY_MAX_LEN)) {
        return BSP_INVALID_PARAM;
    }
    Bsp_Spi_DummyInit();
    return Bsp_Spi_DmaStartInternal(channel, s_spi_rx_dummy, data, len,
                                    BSP_SPI_MODE_RX_ONLY);
}

bsp_status_e Bsp_Spi_TransmitReceive_DMA(bsp_spi_ch_e channel,
                                         const uint8_t *tx_data,
                                         uint8_t *rx_data,
                                         uint16_t len)
{
    if ((tx_data == NULL) || (rx_data == NULL) || (len == 0u)) {
        return BSP_INVALID_PARAM;
    }
    return Bsp_Spi_DmaStartInternal(channel, tx_data, rx_data, len,
                                    BSP_SPI_MODE_TX_RX);
}

bsp_status_e Bsp_Spi_Abort_DMA(bsp_spi_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    Bsp_Spi_CleanupDma(channel);
    return BSP_OK;
}

bsp_status_e Bsp_Spi_RegisterCallback(bsp_spi_ch_e channel,
                                      bsp_spi_event_e event,
                                      bsp_spi_callback_t callback,
                                      void *user_ctx)
{
    if (((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) ||
        ((uint32_t)event >= (uint32_t)BSP_SPI_EVENT_NUM)) {
        return BSP_INVALID_PARAM;
    }

    s_spi_cb[channel].entries[event].callback = callback;
    s_spi_cb[channel].entries[event].user_ctx = user_ctx;
    return BSP_OK;
}

bsp_spi_dma_state_e Bsp_Spi_GetDmaState(bsp_spi_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_SPI_CH_NUM) {
        return BSP_SPI_DMA_STATE_READY;
    }

    switch (s_spi_dma[channel].mode) {
        case BSP_SPI_MODE_TX_ONLY:
            return BSP_SPI_DMA_STATE_BUSY_TX;
        case BSP_SPI_MODE_RX_ONLY:
            return BSP_SPI_DMA_STATE_BUSY_RX;
        case BSP_SPI_MODE_TX_RX:
            return BSP_SPI_DMA_STATE_BUSY_TX_RX;
        default:
            return BSP_SPI_DMA_STATE_READY;
    }
}
