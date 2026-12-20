/**
 * @file    app_imu_task.c
 * @brief   IMU 周期任务：BMI088 数据采集 + 姿态解算刷新
 * @note    仅使用 OSAL/BSP/下层公开接口；周期 1ms，绝对节拍延时避免漂移。
 */
#include "app_tasks.h"
#include "imu_config.h"
#include "bmi088_driver.h"
#include "bsp_time.h"
#include "osal_time.h"
#include "robot_hal_attitude.h"

void Imu_Task(void *argument)
{
    (void)argument;

    bmi088_data_t raw;
    uint32_t last_wake_ms;
    uint32_t last_us;
    uint32_t now_us;
    float dt;
    bmi088_status_e status;

    Robot_HAL_Attitude_Init();

    /* 硬件初始化失败时限时重试，避免原实现的无延时死循环 */
    status = Bmi088_Init(IMU_CALI_OFFSET_ENABLED);
    while (status != BMI088_OK) {
        (void)Osal_Time_DelayMs(IMU_INIT_RETRY_MS);
        status = Bmi088_Init(IMU_CALI_OFFSET_ENABLED);
    }

    last_wake_ms = Osal_Time_GetMs();
    last_us = Bsp_Time_GetUs32();

    for (;;) {
        (void)Osal_Time_DelayUntilMs(&last_wake_ms, IMU_TASK_PERIOD_MS);

        now_us = Bsp_Time_GetUs32();
        dt = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;
        if ((dt <= 0.0f) || (dt > IMU_DT_MAX_S)) {
            dt = IMU_DT_DEFAULT_S;
        }

        status = Bmi088_Read(&raw);
        if (status == BMI088_OK) {
            Robot_HAL_Attitude_Update(raw.gyro, raw.accel, dt);
        } else {
            /* 单次读取失败：跳过本周期，不喂入脏数据 */
        }
    }
}
