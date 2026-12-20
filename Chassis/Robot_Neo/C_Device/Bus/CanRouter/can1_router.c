/**
 * @file    can1_router.c
 * @brief   FDCAN1 共享 Router 单例（C_Device 被动库）
 *          负责 Bsp_Can_Start + CanRouter_Init + ISR 统一入口
 */

#include <string.h>

#include "can1_router.h"
#include "osal_kernel.h"

static can_router_t s_can1_router;
static uint8_t s_router_inited = 0u;

can_router_t *Can1Router_GetInstance(void)
{
    return &s_can1_router;
}

can_router_status_e Can1Router_Init(void)
{
    can_router_bus_cfg_t cfg;
    osal_kernel_state_e kst;
    bsp_status_e bsp_st;

    if (s_router_inited != 0u) {
        return CAN_ROUTER_OK;
    }

    kst = Osal_Kernel_GetState();
    if ((kst != OSAL_KERNEL_INACTIVE) && (kst != OSAL_KERNEL_READY)) {
        return CAN_ROUTER_ERR_INVALID_CONTEXT;
    }

    (void)memset(&cfg, 0, sizeof(cfg));
    bsp_st = Bsp_Can_Start(BSP_CAN_CH_1);
    if (bsp_st != BSP_OK) {
        return CAN_ROUTER_ERR_HAL;
    }
    if (CanRouter_Init(&s_can1_router, BSP_CAN_CH_1, &cfg) != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_HAL;
    }

    s_router_inited = 1u;
    return CAN_ROUTER_OK;
}

void Can1Router_OnRx(void)
{
    CanRouter_OnRxFromIsr(&s_can1_router);
}

void Can1Router_OnError(uint32_t events)
{
    CanRouter_OnErrorFromIsr(&s_can1_router, events);
}
