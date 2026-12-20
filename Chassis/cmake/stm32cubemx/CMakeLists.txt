cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
# Platform symbols (macros)
set(MX_Defines_Syms 
	USE_FULL_LL_DRIVER 
	USE_PWR_LDO_SUPPLY 
	USE_HAL_DRIVER 
	STM32H723xx
    $<$<CONFIG:Debug>:DEBUG>
)

# Platform include paths（原 CubeMX 生成代码已拆分迁入 Robot_Neo 对应层级）
set(MX_Include_Dirs
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Interface
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Board
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Interface
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/CMSIS_RTOS_V2
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/portable/GCC/ARM_CM4F
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/E_Common/ThirdParty/CMSIS/RTOS2/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/E_Common/ThirdParty/CMSIS/Device/ST/STM32H7xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/E_Common/ThirdParty/CMSIS/Include
)

# Platform initialization sources（A_APP 业务层由顶层 SCAN_AUTO_DIRS 扫描）
set(MX_Application_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/fdcan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/usart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/bsp_board_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/stm32h7xx_hal_msp.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/stm32h7xx_hal_timebase_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/Runtime/sysmem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/Runtime/syscalls.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_kernel_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_thread_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_mutex_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_semaphore_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_queue_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_event_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_time_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/osal_critical_freertos.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Board/board_config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_gpio_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_can_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_uart_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_spi_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_pwm_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_time_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/bsp_stm32h7_dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Startup/startup_stm32h723xx.s
)

# STM32 HAL/LL Drivers（第三方平台库）
set(STM32_Drivers_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Src/system_stm32h7xx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_exti.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_rcc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_utils.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/BSP/Port/STM32H7/ThirdParty/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usart.c
)

# FreeRTOS（OSAL 的第三方实现）
set(FreeRTOS_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/portable/Common/mpu_wrappers_v2.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/croutine.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/event_groups.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/list.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/queue.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/stream_buffer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/tasks.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/timers.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/portable/MemMang/heap_4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Robot_Neo/D_Platform/OSAL/Port/FreeRTOS/ThirdParty/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

# Link directories setup
set(MX_LINK_DIRS

)
# Project static libraries
set(MX_LINK_LIBS 
    STM32_Drivers
    ${TOOLCHAIN_LINK_LIBRARIES}
    FreeRTOS
)
# Interface library for includes and symbols
add_library(stm32cubemx INTERFACE)
target_include_directories(stm32cubemx INTERFACE ${MX_Include_Dirs})
target_compile_definitions(stm32cubemx INTERFACE ${MX_Defines_Syms})

# Create STM32_Drivers static library
add_library(STM32_Drivers OBJECT)
target_sources(STM32_Drivers PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers PUBLIC stm32cubemx)


# Create FreeRTOS static library
add_library(FreeRTOS OBJECT)
target_sources(FreeRTOS PRIVATE ${FreeRTOS_Src})
target_link_libraries(FreeRTOS PUBLIC stm32cubemx)

# Add platform/application sources to the project
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE ${MX_LINK_DIRS})

# Add libraries to the project
target_link_libraries(${CMAKE_PROJECT_NAME} ${MX_LINK_LIBS})

# Add the map file to the list of files to be removed with 'clean' target
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map)

# Validate code compatibility with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()
