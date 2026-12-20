/**
 * @file    bsp_time_port.c
 * @brief   BSP 微秒时基的 STM32H7 实现（DWT CYCCNT）
 * @note    仅本 Port 允许访问 Cortex-M7 的 DWT/CoreDebug 寄存器
 */
#include "bsp_stm32h7_port.h"
#include "bsp_time.h"

/** DWT 单周期计数对应的频率换算：CPU 时钟 MHz（240 MHz 时为 240） */
static uint32_t s_bsp_time_cycles_per_us;
static volatile uint8_t s_bsp_time_ready;
static volatile uint32_t s_bsp_time_overflow;
static volatile uint32_t s_bsp_time_last_cyccnt;

bsp_status_e Bsp_Time_Init(void)
{
    if (s_bsp_time_ready != 0u) {
        return BSP_OK;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (SystemCoreClock < 1000000UL) {
        return BSP_ERROR;
    }
    s_bsp_time_cycles_per_us = SystemCoreClock / 1000000UL;
    s_bsp_time_last_cyccnt = 0UL;
    s_bsp_time_overflow = 0UL;
    s_bsp_time_ready = 1u;
    return BSP_OK;
}

uint64_t Bsp_Time_GetUs64(void)
{
    uint32_t cnt_now;
    uint64_t cycles;

    if (s_bsp_time_ready == 0u) {
        if (Bsp_Time_Init() != BSP_OK) {
            return 0ULL;
        }
    }

    cnt_now = DWT->CYCCNT;
    if (cnt_now < s_bsp_time_last_cyccnt) {
        s_bsp_time_overflow++;
    }
    s_bsp_time_last_cyccnt = cnt_now;

    cycles = ((uint64_t)s_bsp_time_overflow << 32) | (uint64_t)cnt_now;
    return cycles / (uint64_t)s_bsp_time_cycles_per_us;
}

uint32_t Bsp_Time_GetUs32(void)
{
    return (uint32_t)Bsp_Time_GetUs64();
}

void Bsp_Time_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t wait_cycles;

    if (s_bsp_time_ready == 0u) {
        if (Bsp_Time_Init() != BSP_OK) {
            return;
        }
    }
    if (us == 0u) {
        return;
    }

    start = DWT->CYCCNT;
    wait_cycles = us * s_bsp_time_cycles_per_us;
    while ((DWT->CYCCNT - start) < wait_cycles) {
    }
}
