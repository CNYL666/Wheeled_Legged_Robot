#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TIME_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TIME_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化微秒时基（DWT CYCCNT），由 Bsp_Board_Init 调用，幂等
 */
bsp_status_e Bsp_Time_Init(void);

/** 微秒时间戳（32 位回绕约 71 分钟，适用于短周期差分） */
uint32_t Bsp_Time_GetUs32(void);

/** 微秒时间戳（64 位，适用于长时间戳/超时判断） */
uint64_t Bsp_Time_GetUs64(void);

/** 忙等微秒延时（仅短延时；不依赖 OS，任务上下文使用） */
void Bsp_Time_DelayUs(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_TIME_H */
