/**
 * @file    dbus.c
 * @brief   DJI DR16 DBUS 协议层 + ISR 直处理驱动实现（C_Device 被动库）
 * @note    通道范围校验、18B 帧解析、超时清零逐行对齐参考版 DBUS.c；
 *          串口与 tick 分别改用 BSP UART / OSAL Time。
 */
#include <stddef.h>
#include <string.h>

#include "module_config.h"
#include "osal_time.h"
#include "dbus.h"

/* 遥控方案互斥：仅在 USE_SBUS_OR_DBUS=1（选用 DBUS）时编译本驱动实现 */
#if (REMOTE_USE_DBUS == 1)

/* DMA 缓冲需位于 DMA 可访问区并 32 字节对齐（与 BSP/Board 映射一致） */
/* UART5(DBUS 遥控) 独立静态 DMA 接收缓冲，位于 .ramD1_mem(RAM_D1, DMA 可访问) */
static uint8_t s_dma_buf[DBUS_DMA_BUF_LEN] BSP_UART_DMA_BUFFER;

static bsp_uart_ch_e s_channel = BSP_UART_CH_NUM;
static volatile dbus_output_t s_out;
static volatile uint32_t s_last_frame_ms;
static dbus_error_stats_t s_err_stats;

/*==================== BSP UART 回调（中断上下文） ====================*/
static void dbus_uart_callback(bsp_uart_ch_e channel,
                               bsp_uart_event_e event,
                               bsp_status_e status,
                               void *user_ctx)
{
    (void)status;
    (void)user_ctx;
    if (channel != s_channel) { return; }

    if (event == BSP_UART_EVENT_RX_CPLT) {
        Dbus_OnRxEvent(channel, 0u);
    } else if (event == BSP_UART_EVENT_ERROR) {
        Dbus_OnError(channel);
    }
}

/*==================== 内部工具 ====================*/
/** 帧对齐合理性校验：无帧头，用 4 个通道是否都落在 364~1684 判断 */
static bool dbus_frame_plausible(const uint8_t *b)
{
    uint16_t ch0 = (uint16_t)((b[0] | ((uint16_t)b[1] << 8)) & 0x07FFU);
    uint16_t ch1 = (uint16_t)((((uint16_t)b[1] >> 3) | ((uint16_t)b[2] << 5)) & 0x07FFU);
    uint16_t ch2 = (uint16_t)((((uint16_t)b[2] >> 6) | ((uint16_t)b[3] << 2) |
                               ((uint16_t)b[4] << 10)) & 0x07FFU);
    uint16_t ch3 = (uint16_t)((((uint16_t)b[4] >> 1) | ((uint16_t)b[5] << 7)) & 0x07FFU);

    return (bool)((ch0 >= DBUS_CH_VALUE_MIN) && (ch0 <= DBUS_CH_VALUE_MAX) &&
                  (ch1 >= DBUS_CH_VALUE_MIN) && (ch1 <= DBUS_CH_VALUE_MAX) &&
                  (ch2 >= DBUS_CH_VALUE_MIN) && (ch2 <= DBUS_CH_VALUE_MAX) &&
                  (ch3 >= DBUS_CH_VALUE_MIN) && (ch3 <= DBUS_CH_VALUE_MAX));
}

/** ISR 内重挂 RX：先非阻塞中止方向 DMA，再挂 ReceiveToIdle */
static void dbus_rearm_rx(void)
{
    if (Bsp_Uart_IsRxBusy(s_channel)) {
        if (Bsp_Uart_AbortReceive_IT(s_channel) != BSP_OK) {
            s_err_stats.rearm_fail_cnt++;
            return;
        }
    }
    if (Bsp_Uart_ReceiveToIdle_DMA(s_channel, s_dma_buf, DBUS_DMA_BUF_LEN) != BSP_OK) {
        s_err_stats.rearm_fail_cnt++;
    }
}

static void dbus_frame_apply(const dbus_data_simple_t *frm)
{
    s_out.ch[0] = (int16_t)frm->ch[0] - (int16_t)DBUS_CH_VALUE_OFFSET;
    s_out.ch[1] = (int16_t)frm->ch[1] - (int16_t)DBUS_CH_VALUE_OFFSET;
    s_out.ch[2] = (int16_t)frm->ch[2] - (int16_t)DBUS_CH_VALUE_OFFSET;
    s_out.ch[3] = (int16_t)frm->ch[3] - (int16_t)DBUS_CH_VALUE_OFFSET;

    s_out.s1      = frm->s1;
    s_out.s2      = frm->s2;
    s_out.mouse_x = frm->mouse_x;
    s_out.mouse_y = frm->mouse_y;
    s_out.mouse_z = frm->mouse_z;
    s_out.press_l = frm->press_l;
    s_out.press_r = frm->press_r;
    s_out.key     = frm->key;
    s_out.valid   = 1u;

    s_last_frame_ms = Osal_Time_GetMs();
    s_out.last_frame_ms = s_last_frame_ms;
}

static void dbus_clear_output(void)
{
    uint8_t i;
    for (i = 0u; i < 4u; i++) { s_out.ch[i] = 0; }
    s_out.s1 = s_out.s2 = 0u;
    s_out.mouse_x = s_out.mouse_y = s_out.mouse_z = 0;
    s_out.press_l = s_out.press_r = 0u;
    s_out.key = 0u;
    s_out.valid = 0u;
}

/*==================== 生命周期 ====================*/
void Dbus_Init(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) { return; }
    if (s_channel != BSP_UART_CH_NUM) { return; }  /* 幂等 */

    s_channel = channel;
    dbus_clear_output();
    s_last_frame_ms = 0u;
    memset(&s_err_stats, 0, sizeof(s_err_stats));

    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_RX_CPLT,
                                    dbus_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_ERROR,
                                    dbus_uart_callback, NULL);
    (void)Bsp_Uart_ReceiveToIdle_DMA(channel, s_dma_buf, DBUS_DMA_BUF_LEN);
}

void Dbus_DeInit(void)
{
    if (s_channel == BSP_UART_CH_NUM) { return; }
    (void)Bsp_Uart_RegisterCallback(s_channel, BSP_UART_EVENT_RX_CPLT, NULL, NULL);
    (void)Bsp_Uart_RegisterCallback(s_channel, BSP_UART_EVENT_ERROR, NULL, NULL);
    (void)Bsp_Uart_AbortReceive_IT(s_channel);
    s_channel = BSP_UART_CH_NUM;
    dbus_clear_output();
}

/*==================== ISR 分发 ====================*/
void Dbus_OnRxEvent(bsp_uart_ch_e channel, uint16_t size)
{
    dbus_data_simple_t frm;
    bsp_uart_rx_event_e evt;
    uint16_t remaining, rx_len;

    (void)size;
    if (channel != s_channel) { return; }

    evt = Bsp_Uart_GetRxEvent(channel);
    if ((evt != BSP_UART_RXEVENT_IDLE) && (evt != BSP_UART_RXEVENT_TC)) { return; }

    if (Bsp_Uart_GetRxCounter(channel, &remaining) != BSP_OK) { return; }
    rx_len = (remaining <= DBUS_DMA_BUF_LEN)
           ? (uint16_t)(DBUS_DMA_BUF_LEN - remaining) : 0u;

    if ((rx_len >= DBUS_FRAME_LENGTH) && (dbus_frame_plausible(s_dma_buf) != false)) {
        if (Dbus_ParseSimple(s_dma_buf, DBUS_DMA_BUF_LEN, rx_len, &frm)) {
            dbus_frame_apply(&frm);
        } else {
            s_err_stats.parse_fail_cnt++;
        }
    } else if (rx_len > 0u) {
        s_err_stats.parse_fail_cnt++;
    }

    (void)Bsp_Uart_ClearIdleFlag(channel);
    dbus_rearm_rx();
}

void Dbus_OnError(bsp_uart_ch_e channel)
{
    if (channel != s_channel) { return; }
    s_err_stats.uart_err_cnt++;
    (void)Bsp_Uart_TakeErrorCode(channel);
    (void)Bsp_Uart_ClearErrorFlags(channel);
    dbus_rearm_rx();
}

/*==================== 任务侧 API ====================*/
void Dbus_Poll(void)
{
    uint32_t now = Osal_Time_GetMs();

    if ((s_last_frame_ms != 0u) &&
        ((uint32_t)(now - s_last_frame_ms) < (uint32_t)DBUS_SIGNAL_TIMEOUT_MS)) {
        return;
    }
    dbus_clear_output();
}

void Dbus_GetOutput(dbus_output_t *out)
{
    uint8_t i;

    if (out == NULL) { return; }
    for (i = 0u; i < 4u; i++) { out->ch[i] = s_out.ch[i]; }
    out->s1 = s_out.s1;
    out->s2 = s_out.s2;
    out->mouse_x = s_out.mouse_x;
    out->mouse_y = s_out.mouse_y;
    out->mouse_z = s_out.mouse_z;
    out->press_l = s_out.press_l;
    out->press_r = s_out.press_r;
    out->key = s_out.key;
    out->valid = s_out.valid;
    out->last_frame_ms = s_last_frame_ms;
}

void Dbus_BuildRemoteRaw(robot_hal_remote_raw_t *out)
{
    uint8_t i;

    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    for (i = 0u; i < 4u; i++) { out->ch[i] = s_out.ch[i]; }
    out->s1 = s_out.s1;
    out->s2 = s_out.s2;
    out->is_sbus = 0u;
    out->valid   = s_out.valid;
}

const dbus_error_stats_t *Dbus_GetErrorStats(void)
{
    return &s_err_stats;
}

/*==================== 协议层：18 字节帧解析 ====================*/
bool Dbus_ParseSimple(uint8_t *buffer, uint16_t buffer_size,
                      uint16_t data_len, dbus_data_simple_t *out)
{
    uint8_t sw;

    if ((buffer == NULL) || (out == NULL) || (buffer_size < DBUS_FRAME_LENGTH)) {
        return false;
    }
    if (data_len < DBUS_FRAME_LENGTH) { return false; }

    out->ch[0] = (uint16_t)((buffer[0] | ((uint16_t)buffer[1] << 8)) & 0x07FFU);
    out->ch[1] = (uint16_t)((((uint16_t)buffer[1] >> 3) | ((uint16_t)buffer[2] << 5)) & 0x07FFU);
    out->ch[2] = (uint16_t)((((uint16_t)buffer[2] >> 6) | ((uint16_t)buffer[3] << 2) |
                             ((uint16_t)buffer[4] << 10)) & 0x07FFU);
    out->ch[3] = (uint16_t)((((uint16_t)buffer[4] >> 1) | ((uint16_t)buffer[5] << 7)) & 0x07FFU);

    sw      = (uint8_t)(((uint16_t)buffer[5] >> 4) & 0x0CU);
    out->s1 = (uint8_t)(sw >> 2);
    out->s2 = (uint8_t)(sw & 0x03U);

    out->mouse_x = (int16_t)((uint16_t)buffer[6]  | ((uint16_t)buffer[7]  << 8));
    out->mouse_y = (int16_t)((uint16_t)buffer[8]  | ((uint16_t)buffer[9]  << 8));
    out->mouse_z = (int16_t)((uint16_t)buffer[10] | ((uint16_t)buffer[11] << 8));

    out->press_l = buffer[12];
    out->press_r = buffer[13];
    out->key = (uint16_t)((uint16_t)buffer[14] | ((uint16_t)buffer[15] << 8));
    out->valid = 1u;
    return true;
}

#else
/* 当前配置选用 SBUS，DBUS 驱动不参与编译；保留合法声明避免空翻译单元 */
typedef int dbus_disabled_when_sbus_selected_t;
#endif /* REMOTE_USE_DBUS */
