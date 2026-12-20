/**
 * @file    sbus.h
 * @brief   HotRC SBUS 协议层 + ISR 直处理驱动（C_Device 被动库）
 * @note    适配自参考工程 Robot_HotRC_SBUS/RC_NormalDMA/SBUS.c/.h。
 *          按 Robot_Neo 规则：UART5/HAL/FreeRTOS/cmsis_os2 -> BSP UART + OSAL；
 *          开机锁定/突变拒绝/预热窗等门限状态经快照 API 交付任务层；
 *          不创建任务、不暴露跨层 extern 全局。
 */
#ifndef ROBOT_NEO_C_DEVICE_REMOTE_SBUS_SBUS_H
#define ROBOT_NEO_C_DEVICE_REMOTE_SBUS_SBUS_H

#include <stdint.h>
#include <stdbool.h>

#include "bsp_uart.h"
#include "robot_hal_remote.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 帧常量 ====================*/
#define SBUS_SIMPLE_FRAME_LEN   (25u)
#define SBUS_SIMPLE_HEADER      (0x0Fu)
#define SBUS_SIMPLE_FOOTER      (0x00u)
#define SBUS_DMA_BUF_LEN        (128u)
#define SBUS_CH_OFFSET          (992)
#define SBUS_SW_DIVIDER         (800)

/*==================== 门限参数 ====================*/
#define SBUS_SIGNAL_TIMEOUT_MS   (100U)
#define SBUS_JUMP_DELTA          (450U)
#define SBUS_BOOT_AGREE_FRAMES   (10U)
#define SBUS_FORCE_ACCEPT_CNT    (20U)
#define SBUS_INIT_STABLE_FRAMES  (10U)
#define SBUS_TX_WARMUP_MS        (1000U)

/*==================== 原始帧 ====================*/
typedef struct {
    uint16_t ch[16];
    uint8_t  ch17;
    uint8_t  ch18;
    uint8_t  frame_lost;
    uint8_t  failsafe;
    uint8_t  valid;
} sbus_data_simple_t;

typedef struct {
    volatile uint32_t uart_err_cnt;
    volatile uint32_t rearm_fail_cnt;
    volatile uint32_t parse_fail_cnt;
    volatile uint32_t jump_reject_cnt;
} sbus_error_stats_t;

/** 处理后输出快照 */
typedef struct {
    int16_t  ch[16];
    uint8_t  ch17;
    uint8_t  ch18;
    uint8_t  frame_lost;
    uint8_t  failsafe;
    uint8_t  valid;
    uint32_t last_frame_ms;
    uint8_t  init_stable_frames;
    uint32_t online_edge_ms;
} sbus_output_t;

/*==================== 生命周期（被动初始化，不建任务） ====================*/
void Sbus_Init(bsp_uart_ch_e channel);
void Sbus_DeInit(void);

/*==================== ISR 分发（由 BSP UART 回调转发） ====================*/
void Sbus_OnRxEvent(bsp_uart_ch_e channel, uint16_t size);
void Sbus_OnError(bsp_uart_ch_e channel);

/*==================== 任务侧 API ====================*/
void Sbus_Poll(void);
void Sbus_GetOutput(sbus_output_t *out);
void Sbus_BuildRemoteRaw(robot_hal_remote_raw_t *out);
const sbus_error_stats_t *Sbus_GetErrorStats(void);

/*==================== 协议工具 ====================*/
bool Sbus_ParseSimple(uint8_t *buffer, uint16_t buffer_size,
                      uint16_t data_len, sbus_data_simple_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_REMOTE_SBUS_SBUS_H */
