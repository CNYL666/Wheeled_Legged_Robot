#ifndef ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN2_ROUTER_H
#define ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN2_ROUTER_H

#include <stdint.h>

#include "can_router.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 获取 FDCAN2 共享 Router 实例（单例，不直接暴露全局对象） */
can_router_t *Can2Router_GetInstance(void);

/** 初始化 FDCAN2 Router（幂等：BSP 启动 + Router 建队列） */
can_router_status_e Can2Router_Init(void);

/** BSP CAN 接收回调钩子（由 D_Platform IRQ 转发调用） */
void Can2Router_OnRx(void);

/** 错误通知入口：events 为 CAN_ROUTER_EVT_* 抽象位 */
void Can2Router_OnError(uint32_t events);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_BUS_CANROUTER_CAN2_ROUTER_H */
