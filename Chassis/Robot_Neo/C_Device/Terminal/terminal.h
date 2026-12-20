/**
 * @file    terminal.h
 * @brief   多实例串口终端核心（C_Device 被动库，DMA 普通模式，TX/RX 隔离）
 * @note    适配自参考工程 Robot_Terminal/Terminal_NormalDMA/Terminal_Funtion.c/.h。
 *          按 Robot_Neo 规则：osSemaphore/cmsis_os2/FreeRTOS -> OSAL，
 *          HAL_UART_* -> BSP UART；
 *          不再创建打印任务（原 Terminal_Init 内 osThreadNew 移除），
 *          打印任务体位于 A_APP/Tasks（本阶段不注册）。
 */
#ifndef ROBOT_NEO_C_DEVICE_TERMINAL_TERMINAL_H
#define ROBOT_NEO_C_DEVICE_TERMINAL_TERMINAL_H

#include <stdint.h>
#include <stdarg.h>

#include "bsp_uart.h"
#include "osal_semaphore.h"
#include "terminal_string_parse.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TERM_MAX_INSTANCES       (4U)
#define TERM_DMA_BUF_SIZE        (128U)
#define TERM_TX_PRINT_BUF_SIZE   (512U)
#define TERM_TX_BASE_TIMEOUT_MS  (100U)
#define TERM_TX_TOKEN_TIMEOUT_MS (1000U)

typedef enum {
    TERM_OK = 0,
    TERM_ERR_TOKEN      = -1,
    TERM_ERR_ARG        = -2,
    TERM_ERR_TX_DMA     = -3,
    TERM_ERR_TX_TIMEOUT = -4,
    TERM_ERR_TX_SKIP    = -5,
    TERM_ERR_TX_ABORTED = -6,
    TERM_ERR_TX_FMT     = -7
} Terminal_Ret_t;

typedef struct {
    uint32_t err_cnt;
    uint32_t err_tx_cnt;
    uint32_t err_rx_cnt;
    uint32_t rx_restart_cnt;
    uint32_t tx_drop_cnt;
    uint32_t tx_skip_cnt;
    uint32_t last_hal_err;
} Terminal_Stats_t;

typedef struct Terminal_Handle Terminal_Handle_t;

struct Terminal_Handle
{
    bsp_uart_ch_e channel;

    /* 以下 RX/TX 缓冲随所属 Terminal_Handle_t 实例整体落在 .ramD1_mem
     * (RAM_D1, DMA 可访问)；结构体成员不能带 section 属性，故由实例统一声明。
     * 32 字节对齐对应 D-Cache line。 */
    uint8_t  dma_rx_buf[TERM_DMA_BUF_SIZE] __attribute__((aligned(32)));
    volatile uint8_t rx_is_active;

    char     tx_print_buf[TERM_TX_PRINT_BUF_SIZE] __attribute__((aligned(32)));
    uint16_t tx_pending_len;
    volatile uint8_t tx_aborted;

    osal_semaphore_t hTxTokenSem;
    osal_semaphore_t hTxDoneSem;
    osal_semaphore_t hRxAbortSem;
    osal_semaphore_t hTxAbortSem;

    Terminal_StringParse_t parser;
    Terminal_Stats_t stats;
};

typedef struct {
    const char *const *cmd_names;
    uint8_t     cmd_num;
    Terminal_SP_CmdDispatch_t cmd_dispatch;
    void       *parse_user;
} Terminal_Cfg_t;

/*==================== 生命周期与业务接口 ====================*/
/** 被动初始化：创建 OSAL 信号量 + 注册 BSP UART 回调 + 首次挂载 RX；不创建任务 */
Terminal_Ret_t Terminal_Init(Terminal_Handle_t *hTerm,
                             bsp_uart_ch_e channel,
                             const Terminal_Cfg_t *cfg);
Terminal_Ret_t Terminal_DeInit(Terminal_Handle_t *hTerm);

Terminal_Ret_t Terminal_Printf(Terminal_Handle_t *hTerm, const char *format, ...);
Terminal_Stats_t Terminal_GetStats(Terminal_Handle_t *hTerm);

/** 默认实例（USART1 -> BSP_UART_CH_2）；不创建打印任务 */
Terminal_Handle_t *Terminal_GetUart1Handle(void);
Terminal_Ret_t Terminal_InitUart1(void);

/*==================== ISR 分发（由 BSP UART 回调转发） ====================*/
void Terminal_OnRxEvent(bsp_uart_ch_e channel, uint16_t size);
void Terminal_OnError(bsp_uart_ch_e channel);
void Terminal_OnTxCplt(bsp_uart_ch_e channel);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_TERMINAL_TERMINAL_H */
