/**
 * @file    can_router.c
 * @brief   CAN 总线共享路由器（C_Device 被动库）
 *          - 统一发送队列 + 被动排空接口（不内部创建任务）
 *          - ISR 按 Consumer 路由表分发帧到各消费者私有队列
 *          - 队列/信号量/临界区统一走 OSAL，硬件收发统一走 BSP
 */

#include <string.h>

#include "can_router.h"
#include "osal_kernel.h"

/*------------------------------------------------------------------
 * 内部默认值
 *----------------------------------------------------------------*/
#define CAN_ROUTER_DEF_TX_Q_DEPTH      16u
#define CAN_ROUTER_DEF_ORPHAN_Q_DEPTH   8u
#define CAN_ROUTER_DEF_RX_Q_DEPTH       4u
#define CAN_ROUTER_DEF_RX_TIMEOUT_MS  100u
#define CAN_ROUTER_DEF_TX_ENQ_TO_MS    50u

/*------------------------------------------------------------------
 * 内部工具
 *----------------------------------------------------------------*/
static can_router_status_e can_router_check_task_ctx(void)
{
    return (Osal_Kernel_IsInIsr() != 0u) ? CAN_ROUTER_ERR_INVALID_CONTEXT
                                         : CAN_ROUTER_OK;
}

static void can_router_drain_consumer(can_router_consumer_t *c)
{
    can_router_frame_t dummy;

    while (Osal_Queue_Get(c->rx_queue, &dummy, 0u) == OSAL_OK) {
        /* 排空私有队列 */
    }
    while (Osal_Semaphore_GetCount(c->rx_sem) > 0u) {
        if (Osal_Semaphore_Acquire(c->rx_sem, 0u) != OSAL_OK) {
            break;
        }
    }
}

/*------------------------------------------------------------------
 * 被动发送队列排空：从统一发送队列取帧写硬件 FIFO
 * @note  仅任务上下文；由 A_APP 中的 CAN TX 任务周期性/事件驱动调用
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_TxPollOnce(can_router_t *router, uint32_t timeout_ms)
{
    can_router_frame_t item;
    bsp_can_frame_t frame;
    bsp_status_e st;

    if (router == NULL) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }
    if (Osal_Queue_Get(router->tx_queue, &item, timeout_ms) != OSAL_OK) {
        return CAN_ROUTER_ERR_TIMEOUT;
    }

    (void)memset(&frame, 0, sizeof(frame));
    frame.id = item.id;
    frame.len = item.len;
    (void)memcpy(frame.data, item.data, item.len);
    /* 经典/FD 与 BRS 由 BSP 板级配置决定，此处按数据长度选择 */
    frame.is_fd = (item.len > 8u) ? 1u : 0u;
    frame.bit_rate_switch = frame.is_fd;

    st = Bsp_Can_Send(router->channel, &frame);
    if (st != BSP_OK) {
        router->tx_fail_cnt++;
        return CAN_ROUTER_ERR_HAL;
    }
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 总线初始化
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Init(can_router_t *router,
                                   bsp_can_ch_e channel,
                                   const can_router_bus_cfg_t *cfg)
{
    can_router_bus_cfg_t c;
    bsp_status_e bsp_st;

    if (router == NULL) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }
    if ((uint32_t)channel >= (uint32_t)BSP_CAN_CH_NUM) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }

    if (cfg != NULL) {
        c = *cfg;
    } else {
        (void)memset(&c, 0, sizeof(c));
    }
    if (c.tx_queue_depth == 0u) {
        c.tx_queue_depth = CAN_ROUTER_DEF_TX_Q_DEPTH;
    }
    if (c.orphan_queue_depth == 0u) {
        c.orphan_queue_depth = CAN_ROUTER_DEF_ORPHAN_Q_DEPTH;
    }

    (void)memset(router, 0, sizeof(*router));
    router->channel = channel;

    bsp_st = Bsp_Can_Init(channel);
    if (bsp_st != BSP_OK) {
        return CAN_ROUTER_ERR_HAL;
    }

    if (Osal_Queue_Create(c.tx_queue_depth, sizeof(can_router_frame_t),
                          &router->tx_queue) != OSAL_OK) {
        return CAN_ROUTER_ERR_HAL;
    }

    if (c.orphan_queue_depth != CAN_ROUTER_ORPHAN_OFF) {
        if (Osal_Queue_Create(c.orphan_queue_depth, sizeof(can_router_frame_t),
                              &router->orphan_queue) != OSAL_OK) {
            goto fail;
        }
    }

    router->initialized = CAN_ROUTER_INIT_MAGIC;
    return CAN_ROUTER_OK;

fail:
    if (router->orphan_queue != NULL) {
        (void)Osal_Queue_Delete(router->orphan_queue);
    }
    if (router->tx_queue != NULL) {
        (void)Osal_Queue_Delete(router->tx_queue);
    }
    (void)memset(router, 0, sizeof(*router));
    return CAN_ROUTER_ERR_HAL;
}

/*------------------------------------------------------------------
 * 总线反初始化
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_DeInit(can_router_t *router)
{
    if ((router == NULL) || (router->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    for (uint32_t i = 0u; i < CAN_ROUTER_MAX_CONSUMERS; i++) {
        router->consumers[i] = NULL;
    }
    router->consumer_cnt = 0u;

    if (router->tx_queue != NULL) {
        (void)Osal_Queue_Delete(router->tx_queue);
        router->tx_queue = NULL;
    }
    if (router->orphan_queue != NULL) {
        (void)Osal_Queue_Delete(router->orphan_queue);
        router->orphan_queue = NULL;
    }

    router->initialized = 0u;
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 消费者初始化
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Consumer_Init(can_router_consumer_t *consumer,
                                            can_router_t *router,
                                            const can_router_consumer_cfg_t *cfg)
{
    uint32_t mask;
    uint32_t depth;
    uint32_t slot;

    if ((consumer == NULL) || (router == NULL) || (cfg == NULL)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (router->initialized != CAN_ROUTER_INIT_MAGIC) {
        return CAN_ROUTER_ERR_NOT_INIT;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }
    if (consumer->used != 0u) {
        return CAN_ROUTER_ERR_ALREADY_INIT;
    }

    (void)memset(consumer, 0, sizeof(*consumer));
    consumer->bus = router;
    consumer->tx_id = cfg->tx_id;
    consumer->rx_timeout_ms = (cfg->rx_timeout_ms != 0u)
                                  ? cfg->rx_timeout_ms
                                  : CAN_ROUTER_DEF_RX_TIMEOUT_MS;
    mask = (cfg->rx_mask == 0u) ? 0x7FFu : cfg->rx_mask;
    consumer->rx_mask = mask;
    consumer->rx_id = cfg->rx_id & mask;
    depth = (cfg->rx_queue_depth != 0u) ? cfg->rx_queue_depth
                                        : CAN_ROUTER_DEF_RX_Q_DEPTH;

    if (Osal_Queue_Create(depth, sizeof(can_router_frame_t),
                          &consumer->rx_queue) != OSAL_OK) {
        return CAN_ROUTER_ERR_HAL;
    }
    if (Osal_Semaphore_Create(depth, 0u, &consumer->rx_sem) != OSAL_OK) {
        (void)Osal_Queue_Delete(consumer->rx_queue);
        (void)memset(consumer, 0, sizeof(*consumer));
        return CAN_ROUTER_ERR_HAL;
    }

    for (slot = 0u; slot < CAN_ROUTER_MAX_CONSUMERS; slot++) {
        if (router->consumers[slot] == NULL) {
            break;
        }
    }
    if (slot == CAN_ROUTER_MAX_CONSUMERS) {
        (void)Osal_Semaphore_Delete(consumer->rx_sem);
        (void)Osal_Queue_Delete(consumer->rx_queue);
        (void)memset(consumer, 0, sizeof(*consumer));
        return CAN_ROUTER_ERR_NO_SLOT;
    }

    consumer->used = 1u;
    router->consumers[slot] = consumer;
    router->consumer_cnt++;
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 消费者反初始化
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Consumer_DeInit(can_router_consumer_t *consumer)
{
    can_router_t *router;
    uint32_t i;
    osal_critical_state_t state;

    if (consumer == NULL) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if ((consumer->bus == NULL) || (consumer->used == 0u)) {
        return CAN_ROUTER_ERR_NOT_INIT;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    router = consumer->bus;
    state = Osal_Critical_Enter();
    consumer->used = 0u;
    for (i = 0u; i < CAN_ROUTER_MAX_CONSUMERS; i++) {
        if (router->consumers[i] == consumer) {
            router->consumers[i] = NULL;
            router->consumer_cnt--;
            break;
        }
    }
    Osal_Critical_Exit(state);

    can_router_drain_consumer(consumer);
    if (consumer->rx_sem != NULL) {
        (void)Osal_Semaphore_Delete(consumer->rx_sem);
        consumer->rx_sem = NULL;
    }
    if (consumer->rx_queue != NULL) {
        (void)Osal_Queue_Delete(consumer->rx_queue);
        consumer->rx_queue = NULL;
    }
    consumer->bus = NULL;
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 发送（异步入统一发送队列）
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Send(can_router_consumer_t *consumer,
                                   uint32_t tx_id,
                                   const uint8_t *tx_buf, uint16_t tx_len,
                                   uint32_t timeout_ms)
{
    can_router_frame_t item;
    uint32_t to;

    if ((consumer == NULL) || (consumer->bus == NULL) ||
        (consumer->bus->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if ((tx_buf == NULL) || (tx_len == 0u) ||
        (tx_len > CAN_ROUTER_FRAME_DATA_MAX)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    item.id = (tx_id == CAN_ROUTER_ID_DEFAULT) ? consumer->tx_id : tx_id;
    item.len = (uint8_t)tx_len;
    (void)memcpy(item.data, tx_buf, tx_len);

    to = (timeout_ms == CAN_ROUTER_WAIT_FOREVER) ? OSAL_WAIT_FOREVER : timeout_ms;
    if (Osal_Queue_Put(consumer->bus->tx_queue, &item, to) != OSAL_OK) {
        consumer->bus->tx_drop_cnt++;
        return CAN_ROUTER_ERR_TX_QUEUE_FULL;
    }
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 接收（等私有信号量 + 读私有队列）
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Receive(can_router_consumer_t *consumer,
                                      uint8_t *rx_buf, uint16_t rx_buf_size,
                                      uint32_t timeout_ms)
{
    can_router_frame_t frame;
    uint32_t to;
    uint16_t copy_len;

    if ((consumer == NULL) || (consumer->bus == NULL) ||
        (consumer->bus->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if ((rx_buf == NULL) || (rx_buf_size == 0u)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    to = (timeout_ms == 0u) ? consumer->rx_timeout_ms : timeout_ms;
    if (to == CAN_ROUTER_WAIT_FOREVER) {
        to = OSAL_WAIT_FOREVER;
    }
    if (Osal_Semaphore_Acquire(consumer->rx_sem, to) != OSAL_OK) {
        return CAN_ROUTER_ERR_TIMEOUT;
    }
    if (Osal_Queue_Get(consumer->rx_queue, &frame, 0u) != OSAL_OK) {
        return CAN_ROUTER_ERR_TIMEOUT;
    }

    copy_len = frame.len;
    if (copy_len > rx_buf_size) {
        (void)memcpy(rx_buf, frame.data, rx_buf_size);
        return CAN_ROUTER_ERR_RX_BUF_SMALL;
    }
    (void)memcpy(rx_buf, frame.data, copy_len);
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 请求-应答
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_SendReceive(can_router_consumer_t *consumer,
                                          uint32_t tx_id,
                                          const uint8_t *tx_buf, uint16_t tx_len,
                                          uint8_t *rx_buf, uint16_t rx_buf_size,
                                          uint32_t timeout_ms)
{
    can_router_status_e ret;

    if ((consumer == NULL) || (consumer->bus == NULL) ||
        (consumer->bus->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if ((tx_buf == NULL) || (tx_len == 0u) ||
        (tx_len > CAN_ROUTER_FRAME_DATA_MAX)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if ((rx_buf == NULL) || (rx_buf_size == 0u)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    can_router_drain_consumer(consumer);
    ret = CanRouter_Send(consumer, tx_id, tx_buf, tx_len,
                         CAN_ROUTER_DEF_TX_ENQ_TO_MS);
    if (ret != CAN_ROUTER_OK) {
        return ret;
    }
    can_router_drain_consumer(consumer);
    return CanRouter_Receive(consumer, rx_buf, rx_buf_size, timeout_ms);
}

/*------------------------------------------------------------------
 * ISR：BSP CAN FIFO → 按 rx_id 路由到各消费者私有队列
 *----------------------------------------------------------------*/
void CanRouter_OnRxFromIsr(can_router_t *router)
{
    bsp_can_frame_t bsp_frame;
    can_router_frame_t frame;
    bsp_status_e st;

    if ((router == NULL) || (router->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return;
    }

    for (uint32_t loop = 0u; loop < CAN_ROUTER_ISR_RX_LOOP_MAX; loop++) {
        st = Bsp_Can_Receive(router->channel, &bsp_frame);
        if (st != BSP_OK) {
            break;
        }

        frame.id = bsp_frame.id;
        frame.len = (bsp_frame.len > CAN_ROUTER_FRAME_DATA_MAX)
                        ? CAN_ROUTER_FRAME_DATA_MAX : bsp_frame.len;
        (void)memcpy(frame.data, bsp_frame.data, frame.len);

        uint8_t matched = 0u;
        for (uint32_t i = 0u; i < CAN_ROUTER_MAX_CONSUMERS; i++) {
            can_router_consumer_t *c = router->consumers[i];
            if ((c == NULL) || (c->used == 0u)) {
                continue;
            }
            if ((frame.id & c->rx_mask) != c->rx_id) {
                continue;
            }

            matched = 1u;
            c->rx_matched_cnt++;
            if (Osal_Queue_PutFromIsr(c->rx_queue, &frame) == OSAL_OK) {
                (void)Osal_Semaphore_ReleaseFromIsr(c->rx_sem);
            } else {
                c->rx_overflow_cnt++;
            }
            /* 不 break：支持一帧多播到多个消费者 */
        }

        if (matched == 0u) {
            router->orphan_cnt++;
            if (router->orphan_queue != NULL) {
                (void)Osal_Queue_PutFromIsr(router->orphan_queue, &frame);
            }
        }
    }
}

/*------------------------------------------------------------------
 * 错误中断
 *----------------------------------------------------------------*/
void CanRouter_OnErrorFromIsr(can_router_t *router, uint32_t events)
{
    if ((router == NULL) || (events == 0u)) {
        return;
    }

    router->last_evt = events;
    router->err_cnt++;
    if ((events & CAN_ROUTER_EVT_BUS_OFF) != 0u) {
        router->bus_off_cnt++;
        router->recovery_req = 1u;
    }
    CanRouter_UserErrorHook(router, events);
}

/*------------------------------------------------------------------
 * 总线硬恢复
 *----------------------------------------------------------------*/
can_router_status_e CanRouter_Recover(can_router_t *router)
{
    can_router_frame_t dummy;

    if ((router == NULL) || (router->initialized != CAN_ROUTER_INIT_MAGIC)) {
        return CAN_ROUTER_ERR_NULL_PARAM;
    }
    if (can_router_check_task_ctx() != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    router->recovery_req = 0u;

    if (Bsp_Can_Stop(router->channel) != BSP_OK) {
        return CAN_ROUTER_ERR_HAL;
    }
    if (Bsp_Can_Start(router->channel) != BSP_OK) {
        return CAN_ROUTER_ERR_HAL;
    }

    while (Osal_Queue_Get(router->tx_queue, &dummy, 0u) == OSAL_OK) {
        /* 清空发送队列 */
    }
    for (uint32_t i = 0u; i < CAN_ROUTER_MAX_CONSUMERS; i++) {
        if (router->consumers[i] != NULL) {
            can_router_drain_consumer(router->consumers[i]);
        }
    }
    if (router->orphan_queue != NULL) {
        while (Osal_Queue_Get(router->orphan_queue, &dummy, 0u) == OSAL_OK) {
            /* 清空孤儿队列 */
        }
    }
    return CAN_ROUTER_OK;
}

/*------------------------------------------------------------------
 * 弱定义用户钩子
 *----------------------------------------------------------------*/
__attribute__((weak)) void CanRouter_UserErrorHook(can_router_t *router,
                                                   uint32_t events)
{
    (void)router;
    (void)events;
}
