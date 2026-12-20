#ifndef ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN1_ROUTER_H
#define ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN1_ROUTER_H

#include <stdint.h>

#include "can_router.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 获取 FDCAN1 共享 Router 实例（单例，不直接暴露全局对象） */
can_router_t *Can1Router_GetInstance(void);

/** 初始化 FDCAN1 Router（幂等：BSP 启动 + Router 建队列） */
can_router_status_e Can1Router_Init(void);

/** BSP CAN 接收回调钩子（由 D_Platform IRQ 转发调用） */
void Can1Router_OnRx(void);

/** 错误通知入口：events 为 CAN_ROUTER_EVT_* 抽象位 */
void Can1Router_OnError(uint32_t events);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN1_ROUTER_H */
