/**
 * @file    rs485_driver.c
 * @brief   RS485 总线收发同步驱动实现（C_Device 被动库）
 * @note    事务状态机、超时/部分数据/硬件错误处理逐行对齐参考版
 *          RS485_Driver_OS.c；同步对象与串口操作分别改用 OSAL / BSP。
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "rs485_driver.h"

/*==================== 内部辅助 ====================*/

/** 安全清空信号量（有限尝试，返回是否清空成功） */
static bool rs485_clear_semaphore(osal_semaphore_t sem)
{
    uint32_t attempts = 0u;

    if (sem == NULL) { return false; }
    while (attempts < RS485_SEM_CLEAR_MAX) {
        if (Osal_Semaphore_GetCount(sem) == 0u) { return true; }
        (void)Osal_Semaphore_Acquire(sem, 0u);
        attempts++;
    }
    return (Osal_Semaphore_GetCount(sem) == 0u);
}

/**
 * @brief DMA 缓冲区合法性检查（对齐 + 可访问区域）
 * @note  缓存维护由 BSP/Port 层负责（D-Cache 未使能时为空操作），
 *        本层不直接访问 SCB 寄存器，避免 C_Device 层耦合 CMSIS 内核寄存器。
 */
static rs485_status_e rs485_check_buffer(const uint8_t *buffer, uint32_t size)
{
    uint32_t addr;
    bool in_d1, in_d2, in_d3;

    if ((buffer == NULL) || (size == 0u)) { return RS485_ERR_PARAM; }
    addr = (uint32_t)(uintptr_t)buffer;
    if ((addr & 0x1Fu) != 0u) { return RS485_ERR_BUFFER_ALIGN; }

    /* RAM_D1 0x24000000~0x24050000 / RAM_D2 0x30000000~0x30008000
     * RAM_D3 0x38000000~0x38004000 */
    in_d1 = (addr >= 0x24000000u) && (addr < 0x24050000u);
    in_d2 = (addr >= 0x30000000u) && (addr < 0x30008000u);
    in_d3 = (addr >= 0x38000000u) && (addr < 0x38004000u);
    if (!(in_d1 || in_d2 || in_d3)) { return RS485_ERR_BUFFER_ACCESS; }
    return RS485_OK;
}

static void rs485_apply_rx_mode(rs485_bus_t *bus)
{
    if (bus->set_rx_mode != NULL) { bus->set_rx_mode(); }
    bus->current_mode = RS485_MODE_RX;
}

/** 统一错误退出：清残留、回接收模式、释放互斥 */
static rs485_status_e rs485_error_release(rs485_bus_t *bus, rs485_status_e result)
{
    (void)Bsp_Uart_Abort_IT(bus->channel);
    (void)rs485_clear_semaphore(bus->tx_sem);
    (void)rs485_clear_semaphore(bus->rx_sem);
    (void)Bsp_Uart_ClearIdleFlag(bus->channel);
    rs485_apply_rx_mode(bus);
    bus->is_busy = false;
    bus->state   = RS485_STATE_ERROR;
    (void)Osal_Mutex_Unlock(bus->bus_mutex);
    return result;
}

/*==================== 生命周期 ====================*/
rs485_status_e Rs485_Init(rs485_bus_t *bus,
                          bsp_uart_ch_e channel,
                          osal_mutex_t bus_mutex,
                          osal_semaphore_t tx_sem,
                          osal_semaphore_t rx_sem,
                          void (*set_tx_mode)(void),
                          void (*set_rx_mode)(void))
{
    if ((bus == NULL) || ((uint32_t)channel >= (uint32_t)BSP_UART_CH_NUM)) {
        return RS485_ERR_PARAM;
    }
    if ((bus_mutex == NULL) || (tx_sem == NULL) || (rx_sem == NULL)) {
        return RS485_ERR_PARAM;
    }

    memset(bus, 0, sizeof(rs485_bus_t));

    if (!rs485_clear_semaphore(tx_sem) || !rs485_clear_semaphore(rx_sem)) {
        return RS485_ERR_SEM_INVALID;
    }

    bus->channel         = channel;
    bus->bus_mutex       = bus_mutex;
    bus->tx_sem          = tx_sem;
    bus->rx_sem          = rx_sem;
    bus->set_tx_mode     = set_tx_mode;
    bus->set_rx_mode     = set_rx_mode;
    bus->tx_timeout_ms   = RS485_TX_TIMEOUT_MS;
    bus->rx_timeout_ms   = RS485_RX_TIMEOUT_MS;
    bus->mutex_timeout_ms = RS485_MUTEX_TIMEOUT_MS;
    bus->state           = RS485_STATE_IDLE;
    bus->is_busy         = false;
    bus->rx_received_len = 0u;

    rs485_apply_rx_mode(bus);
    return RS485_OK;
}

/*==================== 核心 API：发送并接收响应 ====================*/
rs485_status_e Rs485_SendAndReceive(rs485_bus_t *bus,
                                    const uint8_t *tx_data,
                                    uint16_t tx_len,
                                    uint8_t *rx_buffer,
                                    uint16_t rx_buffer_size,
                                    uint16_t *rx_len,
                                    uint32_t timeout_ms)
{
    rs485_status_e ret;
    uint32_t timeout;
    uint16_t remaining;

    if ((bus == NULL) || (tx_data == NULL) || (tx_len == 0u) ||
        (rx_buffer == NULL) || (rx_buffer_size == 0u) || (rx_len == NULL)) {
        return RS485_ERR_PARAM;
    }
    ret = rs485_check_buffer(tx_data, tx_len);
    if (ret != RS485_OK) { return ret; }
    ret = rs485_check_buffer(rx_buffer, rx_buffer_size);
    if (ret != RS485_OK) { return ret; }

    timeout = (timeout_ms > 0u) ? timeout_ms : bus->rx_timeout_ms;
    *rx_len = 0u;

    if (Osal_Mutex_Lock(bus->bus_mutex, bus->mutex_timeout_ms) != OSAL_OK) {
        return RS485_ERR_MUTEX;
    }

    /* 清理上次残留 */
    (void)Bsp_Uart_AbortReceive_IT(bus->channel);
    (void)Bsp_Uart_AbortTransmit_IT(bus->channel);
    if (!rs485_clear_semaphore(bus->tx_sem) || !rs485_clear_semaphore(bus->rx_sem)) {
        (void)Osal_Mutex_Unlock(bus->bus_mutex);
        return RS485_ERR_SEM_INVALID;
    }
    (void)Bsp_Uart_ClearIdleFlag(bus->channel);

    bus->rx_received_len = 0u;
    bus->state = RS485_STATE_IDLE;
    if (bus->is_busy) {
        (void)Osal_Mutex_Unlock(bus->bus_mutex);
        return RS485_ERR_BUS_BUSY;
    }
    bus->is_busy = true;

    /* 阶段 1：切发送模式 */
    if (bus->set_tx_mode != NULL) { bus->set_tx_mode(); }
    bus->current_mode = RS485_MODE_TX;

    /* 阶段 2：先挂 DMA 接收（TX 模式下安全启动） */
    if (Bsp_Uart_ReceiveToIdle_DMA(bus->channel, rx_buffer, rx_buffer_size) != BSP_OK) {
        return rs485_error_release(bus, RS485_ERR_DMA);
    }
    bus->rx_buffer      = rx_buffer;
    bus->rx_buffer_size = rx_buffer_size;
    (void)Bsp_Uart_ClearIdleFlag(bus->channel);

    /* 阶段 3：启动 DMA 发送 */
    if (Bsp_Uart_Transmit_DMA(bus->channel, tx_data, tx_len) != BSP_OK) {
        return rs485_error_release(bus, RS485_ERR_DMA);
    }
    bus->state = RS485_STATE_TX_WAIT;

    /* 阶段 4：等待发送完成（短超时） */
    if (Osal_Semaphore_Acquire(bus->tx_sem, bus->tx_timeout_ms) != OSAL_OK) {
        (void)Bsp_Uart_AbortTransmit_IT(bus->channel);
        (void)Bsp_Uart_AbortReceive_IT(bus->channel);
        return rs485_error_release(bus, RS485_ERR_TX_TIMEOUT);
    }
    if (bus->state == RS485_STATE_ERROR) {
        return rs485_error_release(bus, RS485_ERR_HW_ERROR);
    }
    if (bus->current_mode != RS485_MODE_RX) { rs485_apply_rx_mode(bus); }

    /* 阶段 5：等待接收完成（主超时） */
    bus->state = RS485_STATE_RX_WAIT;
    if (Osal_Semaphore_Acquire(bus->rx_sem, timeout) != OSAL_OK) {
        (void)Bsp_Uart_AbortReceive_IT(bus->channel);
        if (bus->rx_received_len > 0u) {
            *rx_len = bus->rx_received_len;
            bus->is_busy = false;
            bus->state   = RS485_STATE_IDLE;
            (void)Osal_Mutex_Unlock(bus->bus_mutex);
            return RS485_ERR_PARTIAL;
        }
        return rs485_error_release(bus, RS485_ERR_RX_TIMEOUT);
    }
    if (bus->state == RS485_STATE_ERROR) {
        return rs485_error_release(bus, RS485_ERR_HW_ERROR);
    }

    /* 阶段 6：处理接收数据 */
    if ((bus->rx_received_len == 0u) &&
        (Bsp_Uart_GetRxCounter(bus->channel, &remaining) == BSP_OK) &&
        (bus->rx_buffer_size > remaining)) {
        bus->rx_received_len = (uint16_t)(bus->rx_buffer_size - remaining);
    }
    *rx_len = bus->rx_received_len;
    if (bus->current_mode != RS485_MODE_RX) { rs485_apply_rx_mode(bus); }

    bus->is_busy = false;
    bus->state   = RS485_STATE_IDLE;
    (void)Osal_Mutex_Unlock(bus->bus_mutex);
    return RS485_OK;
}

/*==================== 仅发送 ====================*/
rs485_status_e Rs485_SendOnly(rs485_bus_t *bus, const uint8_t *data, uint16_t len)
{
    rs485_status_e ret;

    if ((bus == NULL) || (data == NULL) || (len == 0u)) { return RS485_ERR_PARAM; }
    ret = rs485_check_buffer(data, len);
    if (ret != RS485_OK) { return ret; }

    if (Osal_Mutex_Lock(bus->bus_mutex, bus->mutex_timeout_ms) != OSAL_OK) {
        return RS485_ERR_MUTEX;
    }
    if (bus->is_busy) {
        (void)Osal_Mutex_Unlock(bus->bus_mutex);
        return RS485_ERR_BUS_BUSY;
    }

    (void)Bsp_Uart_AbortReceive_IT(bus->channel);
    (void)Bsp_Uart_AbortTransmit_IT(bus->channel);
    if (!rs485_clear_semaphore(bus->tx_sem) || !rs485_clear_semaphore(bus->rx_sem)) {
        (void)Osal_Mutex_Unlock(bus->bus_mutex);
        return RS485_ERR_SEM_INVALID;
    }

    bus->is_busy = true;
    bus->state   = RS485_STATE_TX_WAIT;
    if (bus->set_tx_mode != NULL) { bus->set_tx_mode(); }
    bus->current_mode = RS485_MODE_TX;

    if (Bsp_Uart_Transmit_DMA(bus->channel, data, len) != BSP_OK) {
        return rs485_error_release(bus, RS485_ERR_DMA);
    }
    if (Osal_Semaphore_Acquire(bus->tx_sem, bus->tx_timeout_ms) != OSAL_OK) {
        (void)Bsp_Uart_AbortTransmit_IT(bus->channel);
        return rs485_error_release(bus, RS485_ERR_TX_TIMEOUT);
    }
    if (bus->state == RS485_STATE_ERROR) {
        return rs485_error_release(bus, RS485_ERR_HW_ERROR);
    }

    rs485_apply_rx_mode(bus);
    bus->is_busy = false;
    bus->state   = RS485_STATE_IDLE;
    (void)Osal_Mutex_Unlock(bus->bus_mutex);
    return RS485_OK;
}

/*==================== 中止 / 复位 ====================*/
rs485_status_e Rs485_Abort(rs485_bus_t *bus)
{
    if (bus == NULL) { return RS485_ERR_PARAM; }
    if (Osal_Mutex_Lock(bus->bus_mutex, bus->mutex_timeout_ms) != OSAL_OK) {
        return RS485_ERR_MUTEX;
    }

    (void)Bsp_Uart_Abort_IT(bus->channel);
    (void)rs485_clear_semaphore(bus->tx_sem);
    (void)rs485_clear_semaphore(bus->rx_sem);
    (void)Bsp_Uart_ClearIdleFlag(bus->channel);
    rs485_apply_rx_mode(bus);

    bus->is_busy         = false;
    bus->state           = RS485_STATE_IDLE;
    bus->rx_received_len = 0u;
    (void)Osal_Mutex_Unlock(bus->bus_mutex);
    return RS485_OK;
}

rs485_status_e Rs485_Reset(rs485_bus_t *bus)
{
    rs485_bus_t snapshot;
    rs485_status_e ret;

    if (bus == NULL) { return RS485_ERR_PARAM; }
    if (Osal_Mutex_Lock(bus->bus_mutex, bus->mutex_timeout_ms) != OSAL_OK) {
        return RS485_ERR_MUTEX;
    }
    snapshot = *bus;
    ret = Rs485_Init(bus, snapshot.channel, snapshot.bus_mutex,
                     snapshot.tx_sem, snapshot.rx_sem,
                     snapshot.set_tx_mode, snapshot.set_rx_mode);
    (void)Osal_Mutex_Unlock(bus->bus_mutex);
    return ret;
}

/*==================== ISR 分发 ====================*/
void Rs485_OnTxComplete(rs485_bus_t *bus)
{
    if (bus == NULL) { return; }
    rs485_apply_rx_mode(bus);
    (void)Osal_Semaphore_ReleaseFromIsr(bus->tx_sem);
}

void Rs485_OnRxIdle(rs485_bus_t *bus, uint16_t data_len)
{
    if (bus == NULL) { return; }
    bus->rx_received_len = data_len;
    /* ISR 内只允许非阻塞方向中止，避免阻塞式 Abort 依赖 HAL_GetTick 死锁 */
    (void)Bsp_Uart_AbortReceive_IT(bus->channel);
    (void)Bsp_Uart_ClearIdleFlag(bus->channel);
    (void)Osal_Semaphore_ReleaseFromIsr(bus->rx_sem);
}

void Rs485_OnError(rs485_bus_t *bus)
{
    if (bus == NULL) { return; }
    (void)Bsp_Uart_Abort_IT(bus->channel);
    rs485_apply_rx_mode(bus);
    bus->state = RS485_STATE_ERROR;
    (void)Osal_Semaphore_ReleaseFromIsr(bus->tx_sem);
    (void)Osal_Semaphore_ReleaseFromIsr(bus->rx_sem);
}
