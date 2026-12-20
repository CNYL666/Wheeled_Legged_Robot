/**
 * @file    terminal.c
 * @brief   多实例串口终端核心实现（C_Device 被动库）
 * @note    TX/RX 隔离、逐字节 FeedByte、错误分方向中止逐行对齐参考版
 *          Terminal_Funtion.c；同步与串口改用 OSAL / BSP，
 *          osThreadNew 打印任务创建已移除。
 */
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "terminal.h"

/*==================== 多实例注册表 ====================*/
static Terminal_Handle_t *volatile s_term_tbl[TERM_MAX_INSTANCES];
static volatile uint8_t s_term_cnt;

static Terminal_Handle_t *term_find(bsp_uart_ch_e channel)
{
    uint8_t i;
    for (i = 0u; i < s_term_cnt; i++) {
        if ((s_term_tbl[i] != NULL) && (s_term_tbl[i]->channel == channel)) {
            return s_term_tbl[i];
        }
    }
    return NULL;
}

/* RX 重挂：只操作 RX 侧 */
static void term_rx_mount(Terminal_Handle_t *hTerm)
{
    (void)Bsp_Uart_ClearErrorFlags(hTerm->channel);
    (void)Bsp_Uart_ClearIdleFlag(hTerm->channel);

    if (Bsp_Uart_ReceiveToIdle_DMA(hTerm->channel,
                                   hTerm->dma_rx_buf,
                                   (uint16_t)TERM_DMA_BUF_SIZE) == BSP_OK) {
        hTerm->rx_is_active = 1u;
        hTerm->stats.rx_restart_cnt++;
    } else {
        hTerm->rx_is_active = 0u;
    }
}

static uint32_t term_tx_calc_timeout(const Terminal_Handle_t *hTerm, uint16_t len)
{
    /* 波特率取固定 115200（与 CubeMX USART1 一致）；len*10bit/115200 + 20ms */
    uint32_t t_ms = ((uint32_t)len * 10u * 1000u) / 115200u + 20u;
    (void)hTerm;
    return (t_ms < (uint32_t)TERM_TX_BASE_TIMEOUT_MS)
         ? (uint32_t)TERM_TX_BASE_TIMEOUT_MS : t_ms;
}

static void term_clear_semaphore(osal_semaphore_t sem)
{
    uint32_t guard = 0u;
    while ((guard < 8u) && (Osal_Semaphore_Acquire(sem, 0u) == OSAL_OK)) {
        guard++;
    }
}

static void term_uart_callback(bsp_uart_ch_e channel,
                               bsp_uart_event_e event,
                               bsp_status_e status,
                               void *user_ctx)
{
    (void)status;
    (void)user_ctx;
    if (event == BSP_UART_EVENT_RX_CPLT) {
        Terminal_OnRxEvent(channel, 0u);
    } else if (event == BSP_UART_EVENT_ERROR) {
        Terminal_OnError(channel);
    } else if (event == BSP_UART_EVENT_TX_CPLT) {
        Terminal_OnTxCplt(channel);
    }
}

/*==================== 对外接口 ====================*/
Terminal_Ret_t Terminal_Init(Terminal_Handle_t *hTerm,
                             bsp_uart_ch_e channel,
                             const Terminal_Cfg_t *cfg)
{
    uint8_t i;

    if ((hTerm == NULL) || (cfg == NULL) ||
        ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM)) {
        return TERM_ERR_ARG;
    }
    if (s_term_cnt >= TERM_MAX_INSTANCES) { return TERM_ERR_ARG; }

    for (i = 0u; i < s_term_cnt; i++) {
        if ((s_term_tbl[i] == hTerm) || (s_term_tbl[i]->channel == channel)) {
            return TERM_ERR_ARG;
        }
    }

    (void)memset(hTerm, 0, sizeof(Terminal_Handle_t));
    hTerm->channel = channel;
    hTerm->rx_is_active = 0u;
    hTerm->tx_aborted = 0u;

    Terminal_StringParse_Init(&hTerm->parser, cfg->cmd_names, cfg->cmd_num,
                              cfg->cmd_dispatch, cfg->parse_user);

    if ((Osal_Semaphore_Create(1u, 1u, &hTerm->hTxTokenSem) != OSAL_OK) ||
        (Osal_Semaphore_Create(0u, 1u, &hTerm->hTxDoneSem)  != OSAL_OK) ||
        (Osal_Semaphore_Create(0u, 1u, &hTerm->hRxAbortSem) != OSAL_OK) ||
        (Osal_Semaphore_Create(0u, 1u, &hTerm->hTxAbortSem) != OSAL_OK)) {
        return TERM_ERR_ARG;
    }

    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_RX_CPLT,
                                    term_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_ERROR,
                                    term_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(channel, BSP_UART_EVENT_TX_CPLT,
                                    term_uart_callback, NULL);

    s_term_tbl[s_term_cnt] = hTerm;
    s_term_cnt++;
    term_rx_mount(hTerm);
    return TERM_OK;
}

Terminal_Ret_t Terminal_DeInit(Terminal_Handle_t *hTerm)
{
    uint8_t i;

    if (hTerm == NULL) { return TERM_ERR_ARG; }
    (void)Bsp_Uart_RegisterCallback(hTerm->channel, BSP_UART_EVENT_RX_CPLT, NULL, NULL);
    (void)Bsp_Uart_RegisterCallback(hTerm->channel, BSP_UART_EVENT_ERROR, NULL, NULL);
    (void)Bsp_Uart_RegisterCallback(hTerm->channel, BSP_UART_EVENT_TX_CPLT, NULL, NULL);
    (void)Bsp_Uart_AbortReceive_IT(hTerm->channel);
    (void)Osal_Semaphore_Delete(hTerm->hTxAbortSem);
    (void)Osal_Semaphore_Delete(hTerm->hRxAbortSem);
    (void)Osal_Semaphore_Delete(hTerm->hTxDoneSem);
    (void)Osal_Semaphore_Delete(hTerm->hTxTokenSem);

    for (i = 0u; i < s_term_cnt; i++) {
        if (s_term_tbl[i] == hTerm) {
            s_term_tbl[i] = s_term_tbl[s_term_cnt - 1u];
            s_term_cnt--;
            break;
        }
    }
    hTerm->rx_is_active = 0u;
    return TERM_OK;
}

Terminal_Ret_t Terminal_Printf(Terminal_Handle_t *hTerm, const char *format, ...)
{
    va_list ap;
    int32_t len;

    if ((hTerm == NULL) || (format == NULL)) { return TERM_ERR_ARG; }

    if (Osal_Semaphore_Acquire(hTerm->hTxTokenSem,
                               (uint32_t)TERM_TX_TOKEN_TIMEOUT_MS) != OSAL_OK) {
        return TERM_ERR_TOKEN;
    }

    va_start(ap, format);
    len = vsnprintf(hTerm->tx_print_buf, (size_t)(TERM_TX_PRINT_BUF_SIZE - 1u),
                    format, ap);
    va_end(ap);

    if (len <= 0) {
        hTerm->stats.tx_drop_cnt++;
        hTerm->tx_pending_len = 0u;
        (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
        return TERM_ERR_TX_FMT;
    }
    if (len >= (int32_t)(TERM_TX_PRINT_BUF_SIZE - 1)) {
        len = (int32_t)(TERM_TX_PRINT_BUF_SIZE - 2);
    }
    hTerm->tx_print_buf[len] = '\0';
    hTerm->tx_pending_len = (uint16_t)len;

    /* TX 侧异常或上次被中止 -> 跳过本次，不触碰 RX */
    if (hTerm->tx_aborted != 0u) {
        hTerm->tx_aborted = 0u;
        hTerm->stats.tx_skip_cnt++;
        hTerm->tx_pending_len = 0u;
        (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
        return TERM_ERR_TX_SKIP;
    }

    term_clear_semaphore(hTerm->hTxDoneSem);
    term_clear_semaphore(hTerm->hTxAbortSem);

    if (Bsp_Uart_Transmit_DMA(hTerm->channel,
                              (const uint8_t *)hTerm->tx_print_buf,
                              hTerm->tx_pending_len) != BSP_OK) {
        hTerm->stats.tx_drop_cnt++;
        hTerm->tx_pending_len = 0u;
        (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
        return TERM_ERR_TX_DMA;
    }

    if (Osal_Semaphore_Acquire(hTerm->hTxDoneSem,
                               term_tx_calc_timeout(hTerm, hTerm->tx_pending_len)) != OSAL_OK) {
        (void)Bsp_Uart_AbortTransmit_IT(hTerm->channel);
        hTerm->stats.tx_drop_cnt++;
        hTerm->tx_pending_len = 0u;
        (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
        return TERM_ERR_TX_TIMEOUT;
    }
    if (hTerm->tx_aborted != 0u) {
        hTerm->tx_aborted = 0u;
        hTerm->stats.tx_skip_cnt++;
        hTerm->tx_pending_len = 0u;
        (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
        return TERM_ERR_TX_ABORTED;
    }

    hTerm->tx_pending_len = 0u;
    (void)Osal_Semaphore_Release(hTerm->hTxTokenSem);
    return TERM_OK;
}

Terminal_Stats_t Terminal_GetStats(Terminal_Handle_t *hTerm)
{
    Terminal_Stats_t empty;
    if (hTerm == NULL) {
        (void)memset(&empty, 0, sizeof(empty));
        return empty;
    }
    return hTerm->stats;
}

/*==================== 默认实例 ====================*/
/* USART1(终端) 独立静态实例，内含 dma_rx_buf / tx_print_buf，
 * 整体位于 .ramD1_mem(RAM_D1, DMA 可访问)，与其他串口设备缓冲区互不共享 */
static Terminal_Handle_t s_terminal_uart1 BSP_UART_DMA_BUFFER;

Terminal_Handle_t *Terminal_GetUart1Handle(void)
{
    return &s_terminal_uart1;
}

Terminal_Ret_t Terminal_InitUart1(void)
{
    Terminal_Cfg_t cfg;

    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.cmd_names    = g_term_cmd_names;
    cfg.cmd_num      = (uint8_t)TERM_CMD_NUM;
    cfg.cmd_dispatch = Terminal_DefaultCmdDispatch;
    cfg.parse_user   = NULL;
    return Terminal_Init(&s_terminal_uart1, BSP_UART_CH_2, &cfg);
}

/*==================== ISR 分发 ====================*/
void Terminal_OnRxEvent(bsp_uart_ch_e channel, uint16_t size)
{
    Terminal_Handle_t *hTerm = term_find(channel);
    bsp_uart_rx_event_e evt;
    uint16_t i, remaining;

    if (hTerm == NULL) { return; }
    evt = Bsp_Uart_GetRxEvent(channel);

    if (evt == BSP_UART_RXEVENT_TC) {
        size = (uint16_t)TERM_DMA_BUF_SIZE;
    } else if (evt != BSP_UART_RXEVENT_IDLE) {
        return;
    } else if (Bsp_Uart_GetRxCounter(channel, &remaining) == BSP_OK) {
        size = (uint16_t)((remaining <= TERM_DMA_BUF_SIZE)
                        ? (TERM_DMA_BUF_SIZE - remaining) : 0u);
    }

    if (size > (uint16_t)TERM_DMA_BUF_SIZE) { size = (uint16_t)TERM_DMA_BUF_SIZE; }
    for (i = 0u; i < size; i++) {
        Terminal_StringParse_FeedByte(&hTerm->parser, hTerm->dma_rx_buf[i]);
    }
    (void)Bsp_Uart_ClearIdleFlag(channel);
    term_rx_mount(hTerm);
}

void Terminal_OnError(bsp_uart_ch_e channel)
{
    Terminal_Handle_t *hTerm = term_find(channel);
    uint32_t err;

    if (hTerm == NULL) { return; }
    hTerm->stats.err_cnt++;
    err = Bsp_Uart_TakeErrorCode(channel);
    hTerm->stats.last_hal_err = err;

    /* 先判方向，只中止出错侧 DMA */
    if (Bsp_Uart_IsTxBusy(channel)) {
        hTerm->stats.err_tx_cnt++;
        (void)Bsp_Uart_AbortTransmit_IT(channel);
        hTerm->tx_aborted = 1u;
        (void)Osal_Semaphore_ReleaseFromIsr(hTerm->hTxAbortSem);
        (void)Osal_Semaphore_ReleaseFromIsr(hTerm->hTxDoneSem);
    }
    if (Bsp_Uart_IsRxBusy(channel)) {
        hTerm->stats.err_rx_cnt++;
        Terminal_StringParse_Reset(&hTerm->parser);
        (void)Bsp_Uart_AbortReceive_IT(channel);
    }
    if ((!Bsp_Uart_IsTxBusy(channel)) && (!Bsp_Uart_IsRxBusy(channel))) {
        Terminal_StringParse_Reset(&hTerm->parser);
        (void)Osal_Semaphore_ReleaseFromIsr(hTerm->hRxAbortSem);
        term_rx_mount(hTerm);
    }
    (void)Bsp_Uart_ClearErrorFlags(channel);
}

void Terminal_OnTxCplt(bsp_uart_ch_e channel)
{
    Terminal_Handle_t *hTerm = term_find(channel);
    if (hTerm == NULL) { return; }
    (void)Osal_Semaphore_ReleaseFromIsr(hTerm->hTxDoneSem);
}
