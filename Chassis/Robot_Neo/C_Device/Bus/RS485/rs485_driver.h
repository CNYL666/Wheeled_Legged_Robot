/**
 * @file    rs485_driver.h
 * @brief   RS485 总线收发同步驱动（C_Device 被动库）
 * @note    适配自参考工程 Robot_BSP_OS/RS485_Driver_OS.c/.h。
 *          按 Robot_Neo 规则：osMutex/osSemaphore -> OSAL，
 *          HAL_UART_* -> BSP UART，FreeRTOS.h/task.h/portYIELD 全部去除；
 *          本层不创建任务，ISR 侧只做回调分发。
 */
#ifndef ROBOT_NEO_C_DEVICE_BUS_RS485_RS485_DRIVER_H
#define ROBOT_NEO_C_DEVICE_BUS_RS485_RS485_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

#include "bsp_uart.h"
#include "osal_mutex.h"
#include "osal_semaphore.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 配置宏 ====================*/
#define RS485_TX_TIMEOUT_MS      (5u)
#define RS485_RX_TIMEOUT_MS      (3u)
#define RS485_MUTEX_TIMEOUT_MS   (100u)
#define RS485_SEM_CLEAR_MAX      (10u)

/*==================== 错误码 / 状态 / 模式 ====================*/
typedef enum {
    RS485_OK = 0,
    RS485_ERR_MUTEX,
    RS485_ERR_TX_TIMEOUT,
    RS485_ERR_RX_TIMEOUT,
    RS485_ERR_SEM_INVALID,
    RS485_ERR_BUS_BUSY,
    RS485_ERR_PARAM,
    RS485_ERR_DMA,
    RS485_ERR_BUFFER_ALIGN,
    RS485_ERR_BUFFER_ACCESS,
    RS485_ERR_PARTIAL,
    RS485_ERR_HW_ERROR
} rs485_status_e;

typedef enum {
    RS485_STATE_IDLE = 0,
    RS485_STATE_TX_WAIT,
    RS485_STATE_RX_WAIT,
    RS485_STATE_ERROR
} rs485_state_e;

typedef enum {
    RS485_MODE_RX = 0,
    RS485_MODE_TX = 1
} rs485_mode_e;

/*==================== 总线结构体 ====================*/
typedef struct {
    bsp_uart_ch_e    channel;       /* 逻辑串口通道（USART3 -> BSP_UART_CH_4） */

    osal_mutex_t     bus_mutex;
    osal_semaphore_t tx_sem;
    osal_semaphore_t rx_sem;

    uint32_t tx_timeout_ms;
    uint32_t rx_timeout_ms;
    uint32_t mutex_timeout_ms;

    void (*set_tx_mode)(void);
    void (*set_rx_mode)(void);
    rs485_mode_e  current_mode;

    rs485_state_e state;
    bool          is_busy;

    uint8_t  *rx_buffer;
    uint16_t  rx_buffer_size;
    uint16_t  rx_received_len;
} rs485_bus_t;

/*==================== 生命周期（被动初始化，不建任务） ====================*/
rs485_status_e Rs485_Init(rs485_bus_t *bus,
                          bsp_uart_ch_e channel,
                          osal_mutex_t bus_mutex,
                          osal_semaphore_t tx_sem,
                          osal_semaphore_t rx_sem,
                          void (*set_tx_mode)(void),
                          void (*set_rx_mode)(void));

/*==================== 公共 API ====================*/
rs485_status_e Rs485_SendAndReceive(rs485_bus_t *bus,
                                    const uint8_t *tx_data,
                                    uint16_t tx_len,
                                    uint8_t *rx_buffer,
                                    uint16_t rx_buffer_size,
                                    uint16_t *rx_len,
                                    uint32_t timeout_ms);
rs485_status_e Rs485_SendOnly(rs485_bus_t *bus, const uint8_t *data, uint16_t len);
rs485_status_e Rs485_Abort(rs485_bus_t *bus);
rs485_status_e Rs485_Reset(rs485_bus_t *bus);

/*==================== ISR 分发入口（由 BSP UART 回调转发） ====================*/
void Rs485_OnTxComplete(rs485_bus_t *bus);
void Rs485_OnRxIdle(rs485_bus_t *bus, uint16_t data_len);
void Rs485_OnError(rs485_bus_t *bus);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_BUS_RS485_RS485_DRIVER_H */
