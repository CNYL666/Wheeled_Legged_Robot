/**
  * @file    bsp_pwm_port.c
  * @brief   BSP PWM 接口的 STM32H7 LL 适配实现
  */

#include "bsp_stm32h7_port.h"
#include "bsp_pwm.h"
#include "board_config.h"

typedef struct {
    TIM_TypeDef *timer;
    uint32_t ll_channel;
    uint8_t timer_instance;
    uint8_t channel_number;
} bsp_pwm_res_t;

static bsp_status_e Bsp_Pwm_Resolve(bsp_pwm_ch_e channel, bsp_pwm_res_t *out_res)
{
    uint8_t tim_instance = 0u;
    uint8_t channel_number = 0u;
    bsp_status_e status;

    if (out_res == NULL) {
        return BSP_INVALID_PARAM;
    }

    status = Board_Config_GetPwmInstance(channel, &tim_instance, &channel_number);
    if (status != BSP_OK) {
        return status;
    }

    out_res->timer_instance = tim_instance;
    out_res->channel_number = channel_number;

    switch (tim_instance) {
        case 3u:  out_res->timer = TIM3;  break;
        case 12u: out_res->timer = TIM12; break;
        default:  return BSP_UNSUPPORTED;
    }

    switch (channel_number) {
        case 2u: out_res->ll_channel = LL_TIM_CHANNEL_CH2; break;
        case 4u: out_res->ll_channel = LL_TIM_CHANNEL_CH4; break;
        default: return BSP_UNSUPPORTED;
    }

    return BSP_OK;
}

static void Bsp_Pwm_WriteCompare(const bsp_pwm_res_t *res, uint16_t duty_permille)
{
    uint32_t arr = LL_TIM_GetAutoReload(res->timer);
    uint32_t compare = (uint32_t)(((uint64_t)(arr + 1u) * duty_permille) / 1000u);

    if (compare > (arr + 1u)) {
        compare = arr + 1u;
    }

    if (res->channel_number == 4u) {
        LL_TIM_OC_SetCompareCH4(res->timer, compare);
    } else {
        LL_TIM_OC_SetCompareCH2(res->timer, compare);
    }
}

bsp_status_e Bsp_Pwm_Init(bsp_pwm_ch_e channel)
{
    bsp_pwm_res_t res;
    return Bsp_Pwm_Resolve(channel, &res);
}

bsp_status_e Bsp_Pwm_Start(bsp_pwm_ch_e channel, uint16_t duty_permille)
{
    bsp_pwm_res_t res;
    bsp_status_e status;

    if (duty_permille > 1000u) {
        return BSP_INVALID_PARAM;
    }
    status = Bsp_Pwm_Resolve(channel, &res);
    if (status != BSP_OK) {
        return status;
    }

    Bsp_Pwm_WriteCompare(&res, duty_permille);
    LL_TIM_CC_EnableChannel(res.timer, res.ll_channel);
    LL_TIM_EnableCounter(res.timer);
    return BSP_OK;
}

bsp_status_e Bsp_Pwm_SetDuty(bsp_pwm_ch_e channel, uint16_t duty_permille)
{
    bsp_pwm_res_t res;
    bsp_status_e status;

    if (duty_permille > 1000u) {
        return BSP_INVALID_PARAM;
    }
    status = Bsp_Pwm_Resolve(channel, &res);
    if (status != BSP_OK) {
        return status;
    }

    Bsp_Pwm_WriteCompare(&res, duty_permille);
    return BSP_OK;
}

bsp_status_e Bsp_Pwm_Stop(bsp_pwm_ch_e channel)
{
    bsp_pwm_res_t res;
    bsp_status_e status;

    status = Bsp_Pwm_Resolve(channel, &res);
    if (status != BSP_OK) {
        return status;
    }

    LL_TIM_CC_DisableChannel(res.timer, res.ll_channel);
    LL_TIM_DisableCounter(res.timer);
    return BSP_OK;
}
