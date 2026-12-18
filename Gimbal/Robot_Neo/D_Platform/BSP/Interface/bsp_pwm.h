#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_PWM_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_PWM_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 逻辑 PWM 通道号（具体 TIM 实例与通道由 BSP/Board 映射） */
typedef enum {
    BSP_PWM_CH_0 = 0,       /* 当前板映射为 TIM3_CH4 */
    BSP_PWM_CH_1,           /* 当前板映射为 TIM12_CH2 */
    BSP_PWM_CH_NUM
} bsp_pwm_ch_e;

/** 校验 PWM 通道资源 */
bsp_status_e Bsp_Pwm_Init(bsp_pwm_ch_e channel);

/** 启动 PWM 输出并设置占空比（0..1000，对应 0..100%） */
bsp_status_e Bsp_Pwm_Start(bsp_pwm_ch_e channel, uint16_t duty_permille);

/** 运行中修改占空比（0..1000） */
bsp_status_e Bsp_Pwm_SetDuty(bsp_pwm_ch_e channel, uint16_t duty_permille);

/** 停止 PWM 输出 */
bsp_status_e Bsp_Pwm_Stop(bsp_pwm_ch_e channel);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_PWM_H */
