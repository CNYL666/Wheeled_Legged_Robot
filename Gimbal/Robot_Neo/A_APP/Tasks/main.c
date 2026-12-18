/**
  * @file    main.c
  * @brief   应用入口（组合根）：仅按顺序调用 BSP 板级初始化、OSAL 内核启动与应用任务初始化
  * @note    本文件不直接包含 HAL/LL 或 FreeRTOS/CMSIS-RTOS2 头文件
  */

#include "bsp_board.h"
#include "osal_kernel.h"
#include "app_tasks.h"

int main(void)
{
    if (Bsp_Board_Init() != BSP_OK) {
        for (;;) {
        }
    }

    if (Osal_Kernel_Init() != OSAL_OK) {
        for (;;) {
        }
    }

    if (App_Tasks_Init() != OSAL_OK) {
        for (;;) {
        }
    }

    (void)Osal_Kernel_Start();

    /* 正常情况下调度器启动后不会返回 */
    for (;;) {
    }
}
