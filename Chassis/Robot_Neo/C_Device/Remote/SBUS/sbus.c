/**
 * @file    sbus.c
 * @brief   HotRC SBUS 协议层 + ISR 直处理驱动实现（C_Device 被动库）
 * @note    开机锁定/运行期突变门限/映射逻辑逐行对齐参考版 SBUS.c；
 *          tick 改用 OSAL 毫秒时间，串口改用 BSP UART。
 */
#include <stddef.h>
#include <string.h>

#include "module_config.h"
#include "osal_time.h"
#include "sbus.h"

/* 遥控方案互斥：仅在 USE_SBUS_OR_DBUS=0（选用 SBUS）时编译本驱动实现 */
#if (REMOTE_USE_SBUS == 1)

/* UART5(SBUS 遥控) 独立静态 DMA 接收缓冲，位于 .ramD1_mem(RAM_D1, DMA 可访问) */
static uint8_t s_dma_buf[SBUS_DMA_BUF_LEN] BSP_UART_DMA_BUFFER;

static bsp_uart_ch_e s_channel = BSP_UART_CH_NUM;
static volatile sbus_output_t s_out;
static volatile uint32_t s_last_frame_ms;
static volatile uint8_t  s_init_stable_frames;
static volatile uint32_t s_online_edge_ms;

/* 门限状态（仅 ISR 访问） */
static sbus_data_simple_t s_last_good;
static sbus_data_simple_t s_candidate;
static uint8_t s_ref_valid;
static uint8_t s_have_candidate;
static uint8_t s_agree_cnt;
static uint8_t s_jump_cnt;

static sbus_error_stats_t s_err_stats;

/*==================== BSP UART 回调（中断上下文） ====================*/
static void sbus_uart_callback(bsp_uart_ch_e channel,
                               bsp_uart_event_e event,
                               bsp_status_e status,
                               void *user_ctx)
{
    (void)status;
    (void)user_ctx;
    if (channel != s_channel) { return; }
    if (event == BSP_UART_EVENT_RX_CPLT) {
        Sbus_OnRxEvent(channel, 0u);
    } else if (event == BSP_UART_EVENT_ERROR) {
        Sbus_OnError(channel);
    }
}

/*==================== 内部工具 ====================*/
static uint8_t sbus_sticks_close(const sbus_data_simple_t *a,
                                 const sbus_data_simple_t *b, uint16_t limit)
{
    uint8_t i;
    for (i = 0u; i < 4u; i++) {
        uint16_t diff = (a->ch[i] >= b->ch[i])
                      ? (uint16_t)(a->ch[i] - b->ch[i])
                      : (uint16_t)(b->ch[i] - a->ch[i]);
        if (diff > limit) { return 0u; }
    }
    return 1u;
}

static void sbus_rearm_rx(void)
{
    if (Bsp_Uart_IsRxBusy(s_channel)) {
        if (Bsp_Uart_AbortReceive_IT(s_channel) != BSP_OK) {
            s_err_stats.rearm_fail_cnt++;
            return;
        }
    }
    if (Bsp_Uart_ReceiveToIdle_DMA(s_channel, s_dma_buf, SBUS_DMA_BUF_LEN) != BSP_OK) {
        s_err_stats.rearm_fail_cnt++;
    }
}

/** ISR 内处理一帧：门限 + 映射（无阻塞） */
static void sbus_frame_process(const sbus_data_simple_t *frm)
{
    uint32_t now = Osal_Time_GetMs();

    /* 长时间无帧：视为重新上线，退回开机锁定 */
    if ((s_ref_valid != 0u) &&
        ((uint32_t)(now - s_last_frame_ms) >= (uint32_t)SBUS_SIGNAL_TIMEOUT_MS)) {
        s_ref_valid       = 0u;
        s_have_candidate  = 0u;
        s_agree_cnt       = 0u;
        s_jump_cnt        = 0u;
        s_init_stable_frames = 0u;
        s_online_edge_ms  = 0u;
    }

    if (s_ref_valid == 0u) {
        /* 开机锁定阶段 */
        if ((s_have_candidate != 0u) &&
            (sbus_sticks_close(&s_candidate, frm, SBUS_JUMP_DELTA) != 0u)) {
            s_candidate = *frm;
            if (s_agree_cnt < 255u) { s_agree_cnt++; }
        } else {
            s_candidate      = *frm;
            s_have_candidate = 1u;
            s_agree_cnt      = 1u;
        }
        if (s_agree_cnt < SBUS_BOOT_AGREE_FRAMES) { return; }

        s_ref_valid          = 1u;
        s_last_good          = *frm;
        s_jump_cnt           = 0u;
        s_init_stable_frames = SBUS_INIT_STABLE_FRAMES;
        s_online_edge_ms     = now;
    } else {
        /* 运行期突变门限 */
        if (sbus_sticks_close(&s_last_good, frm, SBUS_JUMP_DELTA) != 0u) {
            s_last_good = *frm;
            s_jump_cnt  = 0u;
        } else {
            if (s_jump_cnt < 255u) { s_jump_cnt++; }
            if (s_jump_cnt < SBUS_FORCE_ACCEPT_CNT) {
                s_err_stats.jump_reject_cnt++;
                return;
            }
            s_last_good = *frm;
            s_jump_cnt  = 0u;
        }
    }

    s_last_frame_ms = now;

    if ((frm->failsafe != 0u) || (frm->frame_lost != 0u)) {
        s_out.valid     = 0u;
        s_out.failsafe  = frm->failsafe;
        s_out.frame_lost = frm->frame_lost;
        return;
    }

    /* 映射：ch0~3 / ch8~15 居中；ch4~7 拨杆归一化 -1/0/1 */
    {
        uint8_t i;
        for (i = 0u; i < 16u; i++) {
            if ((i >= 4u) && (i <= 7u)) {
                s_out.ch[i] = (int16_t)(((int32_t)frm->ch[i] - SBUS_CH_OFFSET) / SBUS_SW_DIVIDER);
            } else {
                s_out.ch[i] = (int16_t)((int32_t)frm->ch[i] - SBUS_CH_OFFSET);
            }
        }
    }
    s_out.ch17       = frm->ch17;
    s_out.ch18       = frm->ch18;
    s_out.failsafe   = frm->failsafe;
    s_out.frame_lost = frm->frame_lost;
    s_out.valid      = frm->valid;
}

static void sbus_clear_output(void)
{
    uint8_t i;
    for (i = 0u; i < 16u; i++) { s_out.ch[i] = 0; }
    s_out.ch17 = s_out.ch18 = 0u;
    s_out.frame_lost = s_out.failsafe = 0u;
    s_out.valid = 0u;
}

/*==================== 生命周期 ====================*/
void Sbus_Init(bsp_uart_ch_e channel)
{
    if ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM) { return; }
    if (s_channel != BSP_UART_CH_NUM) { return; }

    s_channel = channel;
    sbus_clear_output();
    s_last_frame_ms = 0u;
    s_init_stable_frames = 0u;
    s_online_edge_ms = 0u;
    s_ref_valid = s_have_candidate = s_agree_cnt = s_jump_cnt = 0u;
    memset(&s_err_stats, 0, sizeof(s_err_stats));

    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_RX_CPLT,
                                    sbus_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_ERROR,
                                    sbus_uart_callback, NULL);
    (void)Bsp_Uart_ReceiveToIdle_DMA(channel, s_dma_buf, SBUS_DMA_BUF_LEN);
}

void Sbus_DeInit(void)
{
    if (s_channel == BSP_UART_CH_NUM) { return; }
    (void)Bsp_Uart_RegisterCallback(s_channel, BSP_UART_EVENT_RX_CPLT, NULL, NULL);
    (void)Bsp_Uart_RegisterCallback(s_channel, BSP_UART_EVENT_ERROR, NULL, NULL);
    (void)Bsp_Uart_AbortReceive_IT(s_channel);
    s_channel = BSP_UART_CH_NUM;
    sbus_clear_output();
}

/*==================== ISR 分发 ====================*/
void Sbus_OnRxEvent(bsp_uart_ch_e channel, uint16_t size)
{
    sbus_data_simple_t frm;
    bsp_uart_rx_event_e evt;
    uint16_t remaining, rx_len;

    (void)size;
    if (channel != s_channel) { return; }

    evt = Bsp_Uart_GetRxEvent(channel);
    if ((evt != BSP_UART_RXEVENT_IDLE) && (evt != BSP_UART_RXEVENT_TC)) { return; }

    if (Bsp_Uart_GetRxCounter(channel, &remaining) != BSP_OK) { return; }
    rx_len = (remaining <= SBUS_DMA_BUF_LEN)
           ? (uint16_t)(SBUS_DMA_BUF_LEN - remaining) : 0u;

    if ((rx_len >= SBUS_SIMPLE_FRAME_LEN) &&
        (s_dma_buf[0] == SBUS_SIMPLE_HEADER) &&
        (s_dma_buf[SBUS_SIMPLE_FRAME_LEN - 1u] == SBUS_SIMPLE_FOOTER)) {
        if (Sbus_ParseSimple(s_dma_buf, SBUS_DMA_BUF_LEN, rx_len, &frm)) {
            sbus_frame_process(&frm);
        } else {
            s_err_stats.parse_fail_cnt++;
        }
    } else if (rx_len > 0u) {
        s_err_stats.parse_fail_cnt++;
    }

    (void)Bsp_Uart_ClearIdleFlag(channel);
    sbus_rearm_rx();
}

void Sbus_OnError(bsp_uart_ch_e channel)
{
    if (channel != s_channel) { return; }
    s_err_stats.uart_err_cnt++;
    (void)Bsp_Uart_TakeErrorCode(channel);
    (void)Bsp_Uart_ClearErrorFlags(channel);
    sbus_rearm_rx();
}

/*==================== 任务侧 API ====================*/
void Sbus_Poll(void)
{
    uint32_t now = Osal_Time_GetMs();

    if ((s_last_frame_ms == 0u) ||
        ((uint32_t)(now - s_last_frame_ms) < (uint32_t)SBUS_SIGNAL_TIMEOUT_MS)) {
        return;
    }
    sbus_clear_output();
}

void Sbus_GetOutput(sbus_output_t *out)
{
    uint8_t i;

    if (out == NULL) { return; }
    for (i = 0u; i < 16u; i++) { out->ch[i] = s_out.ch[i]; }
    out->ch17 = s_out.ch17;
    out->ch18 = s_out.ch18;
    out->frame_lost = s_out.frame_lost;
    out->failsafe = s_out.failsafe;
    out->valid = s_out.valid;
    out->last_frame_ms = s_last_frame_ms;
    out->init_stable_frames = s_init_stable_frames;
    out->online_edge_ms = s_online_edge_ms;
}

void Sbus_BuildRemoteRaw(robot_hal_remote_raw_t *out)
{
    uint8_t i;

    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    for (i = 0u; i < 16u; i++) { out->ch[i] = s_out.ch[i]; }
    out->is_sbus    = 1u;
    out->valid      = s_out.valid;
    out->failsafe   = s_out.failsafe;
    out->frame_lost = s_out.frame_lost;
}

const sbus_error_stats_t *Sbus_GetErrorStats(void)
{
    return &s_err_stats;
}

/*==================== 协议层：25 字节帧解析 ====================*/
bool Sbus_ParseSimple(uint8_t *buffer, uint16_t buffer_size,
                      uint16_t data_len, sbus_data_simple_t *out)
{
    uint8_t *f;

    if ((buffer == NULL) || (out == NULL) || (buffer_size < SBUS_SIMPLE_FRAME_LEN)) {
        return false;
    }
    if (data_len < SBUS_SIMPLE_FRAME_LEN) { return false; }
    if ((buffer[0] != SBUS_SIMPLE_HEADER) ||
        (buffer[SBUS_SIMPLE_FRAME_LEN - 1u] != SBUS_SIMPLE_FOOTER)) {
        return false;
    }

    f = buffer;
    out->ch[0]  = (uint16_t)((f[1]  | (f[2]  << 8)) & 0x07FF);
    out->ch[1]  = (uint16_t)(((f[2] >> 3) | (f[3]  << 5)) & 0x07FF);
    out->ch[2]  = (uint16_t)(((f[3] >> 6) | (f[4]  << 2) | (f[5]  << 10)) & 0x07FF);
    out->ch[3]  = (uint16_t)(((f[5] >> 1) | (f[6]  << 7)) & 0x07FF);
    out->ch[4]  = (uint16_t)(((f[6] >> 4) | (f[7]  << 4)) & 0x07FF);
    out->ch[5]  = (uint16_t)(((f[7] >> 7) | (f[8]  << 1) | (f[9]  << 9)) & 0x07FF);
    out->ch[6]  = (uint16_t)(((f[9] >> 2) | (f[10] << 6)) & 0x07FF);
    out->ch[7]  = (uint16_t)(((f[10] >> 5) | (f[11] << 3)) & 0x07FF);
    out->ch[8]  = (uint16_t)((f[12] | (f[13] << 8)) & 0x07FF);
    out->ch[9]  = (uint16_t)(((f[13] >> 3) | (f[14] << 5)) & 0x07FF);
    out->ch[10] = (uint16_t)(((f[14] >> 6) | (f[15] << 2) | (f[16] << 10)) & 0x07FF);
    out->ch[11] = (uint16_t)(((f[16] >> 1) | (f[17] << 7)) & 0x07FF);
    out->ch[12] = (uint16_t)(((f[17] >> 4) | (f[18] << 4)) & 0x07FF);
    out->ch[13] = (uint16_t)(((f[18] >> 7) | (f[19] << 1) | (f[20] << 9)) & 0x07FF);
    out->ch[14] = (uint16_t)(((f[20] >> 2) | (f[21] << 6)) & 0x07FF);
    out->ch[15] = (uint16_t)(((f[21] >> 5) | (f[22] << 3)) & 0x07FF);

    out->ch17       = (uint8_t)((f[23] >> 0) & 0x01u);
    out->ch18       = (uint8_t)((f[23] >> 1) & 0x01u);
    out->frame_lost = (uint8_t)((f[23] >> 2) & 0x01u);
    out->failsafe   = (uint8_t)((f[23] >> 3) & 0x01u);
    out->valid      = 1u;
    return true;
}

#else
/* 当前配置选用 DBUS，SBUS 驱动不参与编译；保留合法声明避免空翻译单元 */
typedef int sbus_disabled_when_dbus_selected_t;
#endif /* REMOTE_USE_SBUS */
