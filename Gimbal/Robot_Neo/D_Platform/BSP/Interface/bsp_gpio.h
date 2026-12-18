#ifndef ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_GPIO_H
#define ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_GPIO_H

#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 逻辑 GPIO 编号（具体引脚映射由 BSP/Board 定义） */
typedef enum {
    BSP_GPIO_ID_ACC_CS = 0,     /* 加速度计片选 */
    BSP_GPIO_ID_GYRO_CS,        /* 陀螺仪片选 */
    BSP_GPIO_ID_DO,             /* 预留控制脚 */
    BSP_GPIO_ID_CS,             /* 预留片选/控制脚 */
    BSP_GPIO_ID_ACC_INT,        /* 加速度计中断输入 */
    BSP_GPIO_ID_GYRO_INT,       /* 陀螺仪中断输入 */
    BSP_GPIO_ID_CLK,            /* 预留时钟/控制脚 */
    BSP_GPIO_ID_NUM
} bsp_gpio_id_e;

/** GPIO 电平 */
typedef enum {
    BSP_GPIO_LEVEL_LOW = 0,
    BSP_GPIO_LEVEL_HIGH = 1
} bsp_gpio_level_e;

/**
 * @brief BSP GPIO 初始化（幂等）
 * @note  当前板级引脚复用由 CubeMX MX_GPIO_Init 完成，本函数只做状态确认
 */
bsp_status_e Bsp_Gpio_Init(void);

bsp_status_e Bsp_Gpio_Write(bsp_gpio_id_e id, bsp_gpio_level_e level);

bsp_status_e Bsp_Gpio_Read(bsp_gpio_id_e id, bsp_gpio_level_e *out_level);

bsp_status_e Bsp_Gpio_Toggle(bsp_gpio_id_e id);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_D_PLATFORM_BSP_INTERFACE_BSP_GPIO_H */
