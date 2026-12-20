/**
 * @file    bmi088_driver.h
 * @brief   BMI088 加速度计/陀螺仪驱动（C_Device 层）
 * @note    硬件访问全部走 BSP（SPI2 逻辑通道 + GPIO 片选），延时走 OSAL；
 *          不暴露任何 HAL/LL 类型，也不在模块内部创建任务。
 */
#ifndef ROBOT_NEO_C_DEVICE_SENSOR_BMI088_BMI088_DRIVER_H
#define ROBOT_NEO_C_DEVICE_SENSOR_BMI088_BMI088_DRIVER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 单次读取的姿态原始数据（国际单位：m/s^2、rad/s、摄氏度） */
typedef struct {
    float accel[3];
    float gyro[3];
    float temperature;
} bmi088_data_t;

typedef enum {
    BMI088_OK = 0,
    BMI088_ERR_NO_SENSOR = 1,
    BMI088_ERR_CONFIG = 2,
    BMI088_ERR_SPI = 3
} bmi088_status_e;

/**
 * @brief 初始化 BMI088（幂等；重复调用不重复标定）
 * @param use_offset 1=扣除标定偏置，0=仅做比例换算
 * @note  内部使用 BSP_SPI_CH_IMU 与 BSP_GPIO_ID_ACC_CS/GYRO_CS
 */
bmi088_status_e Bmi088_Init(uint8_t use_offset);

/** 读取一组加速度/角速度/温度数据；失败时 out 清零并返回错误码 */
bmi088_status_e Bmi088_Read(bmi088_data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_C_DEVICE_SENSOR_BMI088_BMI088_DRIVER_H */
