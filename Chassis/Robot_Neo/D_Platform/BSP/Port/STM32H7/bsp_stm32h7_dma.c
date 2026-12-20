/**
  * @file    bsp_stm32h7_dma.c
  * @brief   BSP 内部通用 DMA 通道管理与中断分发（STM32H7 LL 实现）
  * @note    维护 2 个控制器 × 8 条流的最小占用表，供 UART/SPI Port 复用
  */

#include "bsp_stm32h7_dma.h"

#define BSP_DMA_CTRL_NUM        (2u)
#define BSP_DMA_STREAM_NUM      (8u)

typedef struct {
    bsp_dma_cplt_callback_t callback;
    void *user_ctx;
    uint8_t active;
} bsp_dma_slot_t;

static bsp_dma_slot_t s_dma_slots[BSP_DMA_CTRL_NUM][BSP_DMA_STREAM_NUM];

static DMA_TypeDef *Bsp_Dma_GetController(uint8_t instance)
{
    switch (instance) {
        case 1u: return DMA1;
        case 2u: return DMA2;
        default: return NULL;
    }
}

static int8_t Bsp_Dma_GetControllerIndex(const DMA_TypeDef *dma)
{
    if (dma == DMA1) {
        return 0;
    }
    if (dma == DMA2) {
        return 1;
    }
    return -1;
}

static uint32_t Bsp_Dma_IsFlagTc(const DMA_TypeDef *dma, uint32_t stream)
{
    switch (stream) {
        case 0u: return LL_DMA_IsActiveFlag_TC0(dma);
        case 1u: return LL_DMA_IsActiveFlag_TC1(dma);
        case 2u: return LL_DMA_IsActiveFlag_TC2(dma);
        case 3u: return LL_DMA_IsActiveFlag_TC3(dma);
        case 4u: return LL_DMA_IsActiveFlag_TC4(dma);
        case 5u: return LL_DMA_IsActiveFlag_TC5(dma);
        case 6u: return LL_DMA_IsActiveFlag_TC6(dma);
        case 7u: return LL_DMA_IsActiveFlag_TC7(dma);
        default: return 0u;
    }
}

static void Bsp_Dma_ClearFlagTc(DMA_TypeDef *dma, uint32_t stream)
{
    switch (stream) {
        case 0u: LL_DMA_ClearFlag_TC0(dma); break;
        case 1u: LL_DMA_ClearFlag_TC1(dma); break;
        case 2u: LL_DMA_ClearFlag_TC2(dma); break;
        case 3u: LL_DMA_ClearFlag_TC3(dma); break;
        case 4u: LL_DMA_ClearFlag_TC4(dma); break;
        case 5u: LL_DMA_ClearFlag_TC5(dma); break;
        case 6u: LL_DMA_ClearFlag_TC6(dma); break;
        case 7u: LL_DMA_ClearFlag_TC7(dma); break;
        default: break;
    }
}

static uint32_t Bsp_Dma_IsFlagTe(const DMA_TypeDef *dma, uint32_t stream)
{
    switch (stream) {
        case 0u: return LL_DMA_IsActiveFlag_TE0(dma);
        case 1u: return LL_DMA_IsActiveFlag_TE1(dma);
        case 2u: return LL_DMA_IsActiveFlag_TE2(dma);
        case 3u: return LL_DMA_IsActiveFlag_TE3(dma);
        case 4u: return LL_DMA_IsActiveFlag_TE4(dma);
        case 5u: return LL_DMA_IsActiveFlag_TE5(dma);
        case 6u: return LL_DMA_IsActiveFlag_TE6(dma);
        case 7u: return LL_DMA_IsActiveFlag_TE7(dma);
        default: return 0u;
    }
}

static void Bsp_Dma_ClearFlagTe(DMA_TypeDef *dma, uint32_t stream)
{
    switch (stream) {
        case 0u: LL_DMA_ClearFlag_TE0(dma); break;
        case 1u: LL_DMA_ClearFlag_TE1(dma); break;
        case 2u: LL_DMA_ClearFlag_TE2(dma); break;
        case 3u: LL_DMA_ClearFlag_TE3(dma); break;
        case 4u: LL_DMA_ClearFlag_TE4(dma); break;
        case 5u: LL_DMA_ClearFlag_TE5(dma); break;
        case 6u: LL_DMA_ClearFlag_TE6(dma); break;
        case 7u: LL_DMA_ClearFlag_TE7(dma); break;
        default: break;
    }
}

bsp_status_e Bsp_Stm32h7_DmaStart(const board_dma_channel_t *channel,
                                  uint32_t direction,
                                  uint32_t src_addr,
                                  uint32_t dst_addr,
                                  uint16_t length,
                                  bsp_dma_cplt_callback_t callback,
                                  void *user_ctx)
{
    DMA_TypeDef *dma;
    bsp_dma_slot_t *slot;
    int8_t ctrl_index;

    if ((channel == NULL) || (callback == NULL) || (length == 0u)) {
        return BSP_INVALID_PARAM;
    }
    if ((channel->dma_instance == 0u) || (channel->stream >= BSP_DMA_STREAM_NUM)) {
        return BSP_UNSUPPORTED;
    }

    dma = Bsp_Dma_GetController(channel->dma_instance);
    ctrl_index = Bsp_Dma_GetControllerIndex(dma);
    if ((dma == NULL) || (ctrl_index < 0)) {
        return BSP_UNSUPPORTED;
    }

    slot = &s_dma_slots[ctrl_index][channel->stream];
    if (slot->active != 0u) {
        return BSP_BUSY;
    }

    LL_DMA_DisableStream(dma, channel->stream);
    Bsp_Dma_ClearFlagTc(dma, channel->stream);
    Bsp_Dma_ClearFlagTe(dma, channel->stream);
    LL_DMA_DisableIT_TC(dma, channel->stream);
    LL_DMA_DisableIT_TE(dma, channel->stream);

    LL_DMA_SetDataTransferDirection(dma, channel->stream, direction);
    LL_DMA_SetStreamPriorityLevel(dma, channel->stream, LL_DMA_PRIORITY_HIGH);
    LL_DMA_SetMode(dma, channel->stream, LL_DMA_MODE_NORMAL);
    LL_DMA_SetPeriphIncMode(dma, channel->stream, LL_DMA_PERIPH_NOINCREMENT);
    LL_DMA_SetMemoryIncMode(dma, channel->stream, LL_DMA_MEMORY_INCREMENT);
    LL_DMA_SetPeriphSize(dma, channel->stream, LL_DMA_PDATAALIGN_BYTE);
    LL_DMA_SetMemorySize(dma, channel->stream, LL_DMA_MDATAALIGN_BYTE);
    LL_DMA_SetPeriphRequest(dma, channel->stream, (uint32_t)channel->request);
    LL_DMA_ConfigAddresses(dma, channel->stream, src_addr, dst_addr, direction);
    LL_DMA_SetDataLength(dma, channel->stream, (uint32_t)length);

    slot->callback = callback;
    slot->user_ctx = user_ctx;
    slot->active = 1u;

    LL_DMA_EnableIT_TC(dma, channel->stream);
    LL_DMA_EnableIT_TE(dma, channel->stream);
    LL_DMA_EnableStream(dma, channel->stream);
    return BSP_OK;
}

bsp_status_e Bsp_Stm32h7_DmaStop(const board_dma_channel_t *channel)
{
    DMA_TypeDef *dma;
    bsp_dma_slot_t *slot;
    int8_t ctrl_index;

    if ((channel == NULL) || (channel->dma_instance == 0u) ||
        (channel->stream >= BSP_DMA_STREAM_NUM)) {
        return BSP_INVALID_PARAM;
    }

    dma = Bsp_Dma_GetController(channel->dma_instance);
    ctrl_index = Bsp_Dma_GetControllerIndex(dma);
    if ((dma == NULL) || (ctrl_index < 0)) {
        return BSP_UNSUPPORTED;
    }

    LL_DMA_DisableStream(dma, channel->stream);
    LL_DMA_DisableIT_TC(dma, channel->stream);
    LL_DMA_DisableIT_TE(dma, channel->stream);
    Bsp_Dma_ClearFlagTc(dma, channel->stream);
    Bsp_Dma_ClearFlagTe(dma, channel->stream);

    slot = &s_dma_slots[ctrl_index][channel->stream];
    slot->active = 0u;
    slot->callback = NULL;
    slot->user_ctx = NULL;
    return BSP_OK;
}

uint16_t Bsp_Stm32h7_DmaGetRemaining(const board_dma_channel_t *channel)
{
    DMA_TypeDef *dma;

    if ((channel == NULL) || (channel->dma_instance == 0u) ||
        (channel->stream >= BSP_DMA_STREAM_NUM)) {
        return 0u;
    }

    dma = Bsp_Dma_GetController(channel->dma_instance);
    if (dma == NULL) {
        return 0u;
    }

    return (uint16_t)LL_DMA_GetDataLength(dma, channel->stream);
}

void Bsp_Stm32h7_DmaIrqHandler(DMA_TypeDef *dma, uint32_t stream)
{
    bsp_dma_slot_t *slot;
    bsp_dma_cplt_callback_t callback;
    void *user_ctx;
    int8_t ctrl_index;
    bsp_status_e status = BSP_OK;

    if ((dma == NULL) || (stream >= BSP_DMA_STREAM_NUM)) {
        return;
    }
    ctrl_index = Bsp_Dma_GetControllerIndex(dma);
    if (ctrl_index < 0) {
        return;
    }

    slot = &s_dma_slots[ctrl_index][stream];

    if (Bsp_Dma_IsFlagTe(dma, stream) != 0u) {
        Bsp_Dma_ClearFlagTe(dma, stream);
        status = BSP_ERROR;
    } else if (Bsp_Dma_IsFlagTc(dma, stream) != 0u) {
        Bsp_Dma_ClearFlagTc(dma, stream);
        status = BSP_OK;
    } else {
        return;
    }

    LL_DMA_DisableStream(dma, stream);
    LL_DMA_DisableIT_TC(dma, stream);
    LL_DMA_DisableIT_TE(dma, stream);

    if (slot->active == 0u) {
        return;
    }

    callback = slot->callback;
    user_ctx = slot->user_ctx;
    slot->active = 0u;
    slot->callback = NULL;
    slot->user_ctx = NULL;

    if (callback != NULL) {
        callback(user_ctx, status);
    }
}
