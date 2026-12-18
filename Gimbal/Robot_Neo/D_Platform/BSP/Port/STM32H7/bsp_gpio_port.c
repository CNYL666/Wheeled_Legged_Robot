/**
  * @file    bsp_gpio_port.c
  * @brief   BSP GPIO 接口的 STM32H7 LL 适配实现
  * @note    仅本 Port 允许出现 HAL/LL、GPIO_TypeDef 等平台类型
  */

#include "bsp_stm32h7_port.h"
#include "bsp_gpio.h"
#include "board_config.h"

static GPIO_TypeDef *Bsp_Gpio_GetPort(uint8_t port_index)
{
    switch (port_index) {
        case 0u: return GPIOA;
        case 1u: return GPIOB;
        case 2u: return GPIOC;
        case 3u: return GPIOD;
        case 4u: return GPIOE;
        case 5u: return GPIOF;
        case 6u: return GPIOG;
        default: return NULL;
    }
}

static bsp_status_e Bsp_Gpio_Resolve(bsp_gpio_id_e id,
                                     GPIO_TypeDef **out_port,
                                     uint32_t *out_pin_mask)
{
    board_gpio_desc_t desc;
    GPIO_TypeDef *port;
    bsp_status_e status;

    if ((out_port == NULL) || (out_pin_mask == NULL)) {
        return BSP_INVALID_PARAM;
    }

    status = Board_Config_GetGpio(id, &desc);
    if (status != BSP_OK) {
        return status;
    }
    if ((desc.port_index > 6u) || (desc.pin_number > 15u)) {
        return BSP_ERROR;
    }

    port = Bsp_Gpio_GetPort(desc.port_index);
    if (port == NULL) {
        return BSP_ERROR;
    }

    *out_port = port;
    *out_pin_mask = (1UL << desc.pin_number);
    return BSP_OK;
}

bsp_status_e Bsp_Gpio_Init(void)
{
    /* 当前板级上电配置由 CubeMX MX_GPIO_Init 完成，此处只做接口占位 */
    return BSP_OK;
}

bsp_status_e Bsp_Gpio_Write(bsp_gpio_id_e id, bsp_gpio_level_e level)
{
    GPIO_TypeDef *port = NULL;
    uint32_t pin_mask = 0u;
    bsp_status_e status;

    status = Bsp_Gpio_Resolve(id, &port, &pin_mask);
    if (status != BSP_OK) {
        return status;
    }

    if (level == BSP_GPIO_LEVEL_HIGH) {
        LL_GPIO_SetOutputPin(port, pin_mask);
    } else {
        LL_GPIO_ResetOutputPin(port, pin_mask);
    }
    return BSP_OK;
}

bsp_status_e Bsp_Gpio_Read(bsp_gpio_id_e id, bsp_gpio_level_e *out_level)
{
    GPIO_TypeDef *port = NULL;
    uint32_t pin_mask = 0u;
    bsp_status_e status;
    uint32_t state;

    if (out_level == NULL) {
        return BSP_INVALID_PARAM;
    }

    status = Bsp_Gpio_Resolve(id, &port, &pin_mask);
    if (status != BSP_OK) {
        return status;
    }

    state = LL_GPIO_IsInputPinSet(port, pin_mask);
    *out_level = (state != 0u) ? BSP_GPIO_LEVEL_HIGH : BSP_GPIO_LEVEL_LOW;
    return BSP_OK;
}

bsp_status_e Bsp_Gpio_Toggle(bsp_gpio_id_e id)
{
    GPIO_TypeDef *port = NULL;
    uint32_t pin_mask = 0u;
    bsp_status_e status;

    status = Bsp_Gpio_Resolve(id, &port, &pin_mask);
    if (status != BSP_OK) {
        return status;
    }

    LL_GPIO_TogglePin(port, pin_mask);
    return BSP_OK;
}
