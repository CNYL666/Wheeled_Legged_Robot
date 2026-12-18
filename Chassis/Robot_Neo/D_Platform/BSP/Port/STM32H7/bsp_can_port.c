/**
  * @file    bsp_can_port.c
  * @brief   BSP CAN/FDCAN 接口的 STM32H7 HAL 适配实现
  */

#include "bsp_stm32h7_port.h"
#include "bsp_can.h"
#include "board_config.h"
#include "fdcan.h"
#include <string.h>

typedef struct {
    bsp_can_rx_callback_t callback;
    void *user_ctx;
} bsp_can_callback_entry_t;

static bsp_can_callback_entry_t s_can_rx_callbacks[BSP_CAN_CH_NUM];

static bsp_status_e Bsp_Can_DataLenToDlc(uint8_t len, uint32_t *out_dlc)
{
    if (out_dlc == NULL) {
        return BSP_INVALID_PARAM;
    }

    if (len <= 8u) {
        *out_dlc = (uint32_t)len;   /* FDCAN_DLC_BYTES_0..8 数值与长度一致 */
        return BSP_OK;
    }

    switch (len) {
        case 12u: *out_dlc = FDCAN_DLC_BYTES_12; return BSP_OK;
        case 16u: *out_dlc = FDCAN_DLC_BYTES_16; return BSP_OK;
        case 20u: *out_dlc = FDCAN_DLC_BYTES_20; return BSP_OK;
        case 24u: *out_dlc = FDCAN_DLC_BYTES_24; return BSP_OK;
        case 32u: *out_dlc = FDCAN_DLC_BYTES_32; return BSP_OK;
        case 48u: *out_dlc = FDCAN_DLC_BYTES_48; return BSP_OK;
        case 64u: *out_dlc = FDCAN_DLC_BYTES_64; return BSP_OK;
        default:  return BSP_INVALID_PARAM;
    }
}

static uint8_t Bsp_Can_DlcToDataLen(uint32_t dlc)
{
    if (dlc <= 8u) {
        return (uint8_t)dlc;
    }

    switch (dlc) {
        case FDCAN_DLC_BYTES_12: return 12u;
        case FDCAN_DLC_BYTES_16: return 16u;
        case FDCAN_DLC_BYTES_20: return 20u;
        case FDCAN_DLC_BYTES_24: return 24u;
        case FDCAN_DLC_BYTES_32: return 32u;
        case FDCAN_DLC_BYTES_48: return 48u;
        case FDCAN_DLC_BYTES_64: return 64u;
        default:                 return 0u;
    }
}

FDCAN_HandleTypeDef *Bsp_Stm32h7_CanGetHandle(bsp_can_ch_e channel)
{
    uint8_t instance = 0u;

    if (Board_Config_GetCanInstance(channel, &instance) != BSP_OK) {
        return NULL;
    }

    switch (instance) {
        case 1u: return &hfdcan1;
        case 2u: return &hfdcan2;
        case 3u: return &hfdcan3;
        default: return NULL;
    }
}

bsp_can_ch_e Bsp_Stm32h7_CanChannelFromHandle(const FDCAN_HandleTypeDef *handle)
{
    if (handle == &hfdcan1) {
        return BSP_CAN_CH_1;
    }
    if (handle == &hfdcan2) {
        return BSP_CAN_CH_2;
    }
    if (handle == &hfdcan3) {
        return BSP_CAN_CH_3;
    }
    return BSP_CAN_CH_NUM;  /* 非法通道标记 */
}

void Bsp_Stm32h7_CanNotifyRxFromIsr(bsp_can_ch_e channel)
{
    bsp_can_callback_entry_t *entry;

    if ((uint32_t)channel >= (uint32_t)BSP_CAN_CH_NUM) {
        return;
    }

    entry = &s_can_rx_callbacks[channel];
    if (entry->callback != NULL) {
        entry->callback(channel, entry->user_ctx);
    }
}

bsp_status_e Bsp_Can_Init(bsp_can_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_CAN_CH_NUM) {
        return BSP_INVALID_PARAM;
    }
    if (Bsp_Stm32h7_CanGetHandle(channel) == NULL) {
        return BSP_NOT_INIT;
    }
    return BSP_OK;
}

bsp_status_e Bsp_Can_Start(bsp_can_ch_e channel)
{
    FDCAN_HandleTypeDef *handle = Bsp_Stm32h7_CanGetHandle(channel);

    if (handle == NULL) {
        return BSP_INVALID_PARAM;
    }

    if (HAL_FDCAN_Start(handle) != HAL_OK) {
        return BSP_ERROR;
    }

    /* 使能 Rx FIFO0 新消息中断通知，由 Irq/ 分发到注册的回调 */
    (void)HAL_FDCAN_ActivateNotification(handle,
                                          FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                          0u);
    return BSP_OK;
}

bsp_status_e Bsp_Can_Stop(bsp_can_ch_e channel)
{
    FDCAN_HandleTypeDef *handle = Bsp_Stm32h7_CanGetHandle(channel);

    if (handle == NULL) {
        return BSP_INVALID_PARAM;
    }
    return (HAL_FDCAN_Stop(handle) == HAL_OK) ? BSP_OK : BSP_ERROR;
}

bsp_status_e Bsp_Can_Send(bsp_can_ch_e channel,
                          const bsp_can_frame_t *frame)
{
    FDCAN_HandleTypeDef *handle = Bsp_Stm32h7_CanGetHandle(channel);
    FDCAN_TxHeaderTypeDef header = {0};
    uint32_t dlc = 0u;
    bsp_status_e status;

    if ((handle == NULL) || (frame == NULL)) {
        return BSP_INVALID_PARAM;
    }
    if ((frame->len > BSP_CAN_MAX_DATA_LEN) ||
        ((frame->is_fd == 0u) && (frame->len > 8u))) {
        return BSP_INVALID_PARAM;
    }
    if ((frame->is_fd == 0u) && (frame->bit_rate_switch != 0u)) {
        return BSP_INVALID_PARAM;
    }

    status = Bsp_Can_DataLenToDlc(frame->len, &dlc);
    if (status != BSP_OK) {
        return status;
    }

    header.Identifier = frame->id;
    header.IdType = (frame->is_extended != 0u) ? FDCAN_EXTENDED_ID
                                               : FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = (frame->bit_rate_switch != 0u) ? FDCAN_BRS_ON
                                                          : FDCAN_BRS_OFF;
    if (frame->is_fd == 0u) {
        header.FDFormat = FDCAN_FRAME_CLASSIC;
    } else {
        header.FDFormat = (frame->bit_rate_switch != 0u)
                              ? FDCAN_FRAME_FD_BRS
                              : FDCAN_FRAME_FD_NO_BRS;
    }
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0u;

    if (HAL_FDCAN_GetTxFifoFreeLevel(handle) == 0u) {
        return BSP_BUSY;
    }

    return (HAL_FDCAN_AddMessageToTxFifoQ(handle, &header, frame->data) == HAL_OK)
               ? BSP_OK
               : BSP_ERROR;
}

bsp_status_e Bsp_Can_Receive(bsp_can_ch_e channel,
                             bsp_can_frame_t *out_frame)
{
    FDCAN_HandleTypeDef *handle = Bsp_Stm32h7_CanGetHandle(channel);
    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t data[BSP_CAN_MAX_DATA_LEN] = {0};

    if ((handle == NULL) || (out_frame == NULL)) {
        return BSP_INVALID_PARAM;
    }
    if (HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0) == 0u) {
        return BSP_EMPTY;
    }
    if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &rx_header, data) != HAL_OK) {
        return BSP_ERROR;
    }

    out_frame->id = rx_header.Identifier;
    out_frame->is_extended = (rx_header.IdType == FDCAN_EXTENDED_ID) ? 1u : 0u;
    out_frame->len = Bsp_Can_DlcToDataLen(rx_header.DataLength);
    out_frame->is_fd = (rx_header.FDFormat == FDCAN_FRAME_CLASSIC) ? 0u : 1u;
    out_frame->bit_rate_switch = (rx_header.BitRateSwitch == FDCAN_BRS_ON) ? 1u : 0u;
    (void)memcpy(out_frame->data, data, out_frame->len);
    return BSP_OK;
}

bsp_status_e Bsp_Can_RegisterRxCallback(bsp_can_ch_e channel,
                                        bsp_can_rx_callback_t callback,
                                        void *user_ctx)
{
    if ((uint32_t)channel >= (uint32_t)BSP_CAN_CH_NUM) {
        return BSP_INVALID_PARAM;
    }

    s_can_rx_callbacks[channel].callback = callback;
    s_can_rx_callbacks[channel].user_ctx = user_ctx;
    return BSP_OK;
}
