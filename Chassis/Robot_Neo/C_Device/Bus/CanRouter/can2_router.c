/**
 * @file    can2_router.c
 * @brief   FDCAN2 共享 Router 单例（C_Device 被动库）
 *          负责 Bsp_Can_Start + CanRouter_Init + ISR 统一入口
 */

#include <string.h>

#include "can2_router.h"
#include "osal_kernel.h"

static can_router_t s_can2_router;
static uint8_t s_router_inited = 0u;

can_router_t *Can2Router_GetInstance(void)
{
    return &s_can2_router;
}

can_router_status_e Can2Router_Init(void)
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
    bsp_st = Bsp_Can_Start(BSP_CAN_CH_2);
    if (bsp_st != BSP_OK) {
        return CAN_ROUTER_ERR_HAL;
    }
    if (CanRouter_Init(&s_can2_router, BSP_CAN_CH_2, &cfg) != CAN_ROUTER_OK) {
        return CAN_ROUTER_ERR_HAL;
    }

    s_router_inited = 1u;
    return CAN_ROUTER_OK;
}

void Can2Router_OnRx(void)
{
    CanRouter_OnRxFromIsr(&s_can2_router);
}

void Can2Router_OnError(uint32_t events)
{
    CanRouter_OnErrorFromIsr(&s_can2_router, events);
}
