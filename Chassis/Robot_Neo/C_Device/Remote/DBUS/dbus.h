/**
 * @file    dbus.h
 * @brief   DJI DR16 DBUS 协议层 + ISR 直处理驱动（C_Device 被动库）
 * @note    适配自参考工程 Robot_DJI_RC_DBUS/RC_NormalDMA/DBUS.c/.h。
 *          按 Robot_Neo 规则：UART5/HAL/FreeRTOS/cmsis_os2 -> BSP UART + OSAL；
 *          不再暴露跨层 extern 全局，输出经快照 API 交付；不创建任务。
 */
#ifndef ROBOT_NEO_C_DEVICE_REMOTE_DBUS_DBUS_H
#define ROBOT_NEO_C_DEVICE_REMOTE_DBUS_DBUS_H

#include <stdint.h>
#include <stdbool.h>

#include "bsp_uart.h"
#include "robot_hal_remote.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 帧常量 ====================*/
#define DBUS_FRAME_LENGTH       (18U)
#define DBUS_CH_VALUE_MIN       (364U)
#define DBUS_CH_VALUE_OFFSET    (1024U)
#define DBUS_CH_VALUE_MAX       (1684U)
#define DBUS_CH_HALF_RANGE      (660U)

#define DBUS_SW_UP              (1U)
#define DBUS_SW_DOWN            (2U)
#define DBUS_SW_MID             (3U)

#define DBUS_KEY_W              (0x01U << 0)
#define DBUS_KEY_S              (0x01U << 1)
#define DBUS_KEY_A              (0x01U << 2)
#define DBUS_KEY_D              (0x01U << 3)
#define DBUS_KEY_Q              (0x01U << 4)
#define DBUS_KEY_E              (0x01U << 5)
#define DBUS_KEY_SHIFT          (0x01U << 6)
#define DBUS_KEY_CTRL           (0x01U << 7)

#define DBUS_SIGNAL_TIMEOUT_MS  (100U)
#define DBUS_DMA_BUF_LEN        (64U)

/*==================== 原始帧 ====================*/
typedef struct {
    uint16_t ch[4];
    uint8_t  s1;
    uint8_t  s2;
    int16_t  mouse_x;
    int16_t  mouse_y;
    int16_t  mouse_z;
    uint8_t  press_l;
    uint8_t  press_r;
    uint16_t key;
    uint8_t  valid;
} dbus_data_simple_t;

typedef struct {
    volatile uint32_t uart_err_cnt;
    volatile uint32_t rearm_fail_cnt;
    volatile uint32_t parse_fail_cnt;
} dbus_error_stats_t;

/** 处理后输出快照（ISR 写，任务只读） */
typedef struct {
    int16_t  ch[4];
    uint8_t  s1;
    uint8_t  s2;
    int16_t  mouse_x;
    int16_t  mouse_y;
    int16_t  mouse_z;
    uint8_t  press_l;
    uint8_t  press_r;
    uint16_t key;
    uint8_t  valid;
    uint32_t last_frame_ms;
} dbus_output_t;

/*==================== 生命周期（被动初始化，不建任务） ====================*/
void Dbus_Init(bsp_uart_ch_e channel);
void Dbus_DeInit(void);

/*==================== ISR 分发（由 BSP UART 回调转发） ====================*/
void Dbus_OnRxEvent(bsp_uart_ch_e channel, uint16_t size);
void Dbus_OnError(bsp_uart_ch_e channel);

/*==================== 任务侧 API ====================*/
/** 超时巡检：超过 DBUS_SIGNAL_TIMEOUT_MS 无有效帧则清零输出 */
void Dbus_Poll(void);
/** 读取输出快照（临界区外逐字段拷贝，配合 Poll 使用） */
void Dbus_GetOutput(dbus_output_t *out);
/** 生成 B_RobotAL 遥控器对接原始数据 */
void Dbus_BuildRemoteRaw(robot_hal_remote_raw_t *out);
/** 读取错误统计 */
const dbus_error_stats_t *Dbus_GetErrorStats(void);

/*==================== 协议工具 ====================*/
bool Dbus_ParseSimple(uint8_t *buffer, uint16_t buffer_size,
                      uint16_t data_len, dbus_data_simple_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_REMOTE_DBUS_DBUS_H */
