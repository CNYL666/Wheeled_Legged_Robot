#ifndef ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN_ROUTER_H
#define ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN_ROUTER_H

#include <stdint.h>

#include "bsp_can.h"
#include "osal_critical.h"
#include "osal_queue.h"
#include "osal_semaphore.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * 配置常量
 *============================================================================*/
#define CAN_ROUTER_FRAME_DATA_MAX       (64u)
#define CAN_ROUTER_MAX_CONSUMERS        (8u)
#define CAN_ROUTER_ISR_RX_LOOP_MAX      (32u)
#define CAN_ROUTER_INIT_MAGIC           (0x5Au)
#define CAN_ROUTER_ID_DEFAULT           (0xFFFFFFFFu)
#define CAN_ROUTER_WAIT_FOREVER         (0xFFFFFFFFu)

/* 错误事件位（与硬件错误解耦，由 BSP/IRQ 层翻译成这些抽象位） */
#define CAN_ROUTER_EVT_BUS_OFF          (1UL << 0)
#define CAN_ROUTER_EVT_BUS_ERR_STATE    (1UL << 1)
#define CAN_ROUTER_EVT_PROTOCOL         (1UL << 2)
#define CAN_ROUTER_EVT_RX_OVERRUN       (1UL << 3)
#define CAN_ROUTER_EVT_INTERNAL         (1UL << 7)

typedef enum {
    CAN_ROUTER_OK = 0,
    CAN_ROUTER_ERR_NULL_PARAM,
    CAN_ROUTER_ERR_NOT_INIT,
    CAN_ROUTER_ERR_NO_SLOT,
    CAN_ROUTER_ERR_TX_QUEUE_FULL,
    CAN_ROUTER_ERR_TIMEOUT,
    CAN_ROUTER_ERR_RX_BUF_SMALL,
    CAN_ROUTER_ERR_HAL,
    CAN_ROUTER_ERR_ALREADY_INIT,
    CAN_ROUTER_ERR_INVALID_CONTEXT
} can_router_status_e;

typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  data[CAN_ROUTER_FRAME_DATA_MAX];
} can_router_frame_t;

typedef struct {
    uint32_t tx_queue_depth;        /* 0 = 默认 16 */
    uint32_t orphan_queue_depth;    /* 0 = 默认 8；CAN_ROUTER_ORPHAN_OFF = 关闭 */
} can_router_bus_cfg_t;

#define CAN_ROUTER_ORPHAN_OFF          (0xFFFFFFFFu)

typedef struct {
    uint32_t rx_id;                 /* 关注的接收 ID */
    uint32_t rx_mask;               /* 0 = 精确 11bit 匹配 */
    uint32_t tx_id;                 /* 默认发送 ID */
    uint32_t rx_timeout_ms;         /* 0 = 默认 100ms */
    uint32_t rx_queue_depth;        /* 0 = 默认 4 */
} can_router_consumer_cfg_t;

typedef struct can_router_s      can_router_t;
typedef struct can_router_consumer_s can_router_consumer_t;

struct can_router_s {
    bsp_can_ch_e channel;

    osal_queue_t tx_queue;
    osal_queue_t orphan_queue;
    volatile uint32_t tx_drop_cnt;
    volatile uint32_t tx_fail_cnt;

    can_router_consumer_t *consumers[CAN_ROUTER_MAX_CONSUMERS];
    volatile uint32_t consumer_cnt;

    volatile uint32_t orphan_cnt;
    volatile uint32_t last_evt;
    volatile uint32_t err_cnt;
    volatile uint32_t bus_off_cnt;
    volatile uint8_t  recovery_req;

    uint8_t initialized;
};

struct can_router_consumer_s {
    can_router_t *bus;

    uint32_t rx_id;
    uint32_t rx_mask;

    osal_queue_t rx_queue;
    osal_semaphore_t rx_sem;

    uint32_t tx_id;
    uint32_t rx_timeout_ms;

    uint8_t used;
    volatile uint32_t rx_matched_cnt;
    volatile uint32_t rx_overflow_cnt;
};

/*---------------- 生命周期 ----------------*/
can_router_status_e CanRouter_Init(can_router_t *router,
                                   bsp_can_ch_e channel,
                                   const can_router_bus_cfg_t *cfg);
can_router_status_e CanRouter_DeInit(can_router_t *router);
can_router_status_e CanRouter_Consumer_Init(can_router_consumer_t *consumer,
                                            can_router_t *router,
                                            const can_router_consumer_cfg_t *cfg);
can_router_status_e CanRouter_Consumer_DeInit(can_router_consumer_t *consumer);

/*---------------- 被动发送队列排空（由 A_APP 任务调用；本层不建任务） ----------------*/
can_router_status_e CanRouter_TxPollOnce(can_router_t *router, uint32_t timeout_ms);

/*---------------- 收发三件套（仅任务上下文） ----------------*/
can_router_status_e CanRouter_SendReceive(can_router_consumer_t *consumer,
                                          uint32_t tx_id,
                                          const uint8_t *tx_buf, uint16_t tx_len,
                                          uint8_t *rx_buf, uint16_t rx_buf_size,
                                          uint32_t timeout_ms);
can_router_status_e CanRouter_Send(can_router_consumer_t *consumer,
                                   uint32_t tx_id,
                                   const uint8_t *tx_buf, uint16_t tx_len,
                                   uint32_t timeout_ms);
can_router_status_e CanRouter_Receive(can_router_consumer_t *consumer,
                                      uint8_t *rx_buf, uint16_t rx_buf_size,
                                      uint32_t timeout_ms);

/*---------------- ISR / 恢复 / 钩子 ----------------*/
void CanRouter_OnRxFromIsr(can_router_t *router);
void CanRouter_OnErrorFromIsr(can_router_t *router, uint32_t events);
can_router_status_e CanRouter_Recover(can_router_t *router);
void CanRouter_UserErrorHook(can_router_t *router, uint32_t events);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN_ROUTER_H */
