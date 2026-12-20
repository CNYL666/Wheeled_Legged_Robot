/**
 * @file    imu_config.h
 * @brief   IMU（BMI088 + 姿态解算）集中配置：标定常量、滤波参数、任务参数
 * @note    仅放板级映射之外的功能开关与可调参数；引脚/外设映射在 D_Platform/BSP/Board
 */
#ifndef ROBOT_NEO_E_COMMON_CONFIG_IMU_CONFIG_H
#define ROBOT_NEO_E_COMMON_CONFIG_IMU_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- BMI088 标定与灵敏度（来自原 Robot_IMU） ---------------- */
#define IMU_ACC_SEN_6G              (0.00179443359375f)
#define IMU_GYRO_SEN_2000           (0.00106526443603169529841533860381f)

#define IMU_GYRO_OFFSET_X           (-0.000681414269f)
#define IMU_GYRO_OFFSET_Y           (-0.00134240754f)
#define IMU_GYRO_OFFSET_Z           (-0.00143384014f)
#define IMU_ACCEL_OFFSET_X          (0.299675316f)
#define IMU_ACCEL_OFFSET_Y          (0.0720675737f)
#define IMU_ACCEL_OFFSET_Z          (0.0f)
#define IMU_GNORM_DEFAULT           (9.84484291f)

/** 1=上电标定并扣除偏置；0=使用预置标定值（与原 Robot_IMU 默认行为一致） */
#define IMU_CALI_OFFSET_ENABLED     (0u)

/* ---------------- 标定流程 ---------------- */
#define IMU_CALI_SAMPLE_COUNT       (6000u)
#define IMU_CALI_TIMEOUT_US         (10000000ULL)   /* 10 s */
#define IMU_CALI_SETTLE_DELAY_US    (500u)
#define IMU_CALI_GNORM_JITTER_MAX   (0.5f)
#define IMU_CALI_GYRO_JITTER_MAX    (0.15f)
#define IMU_CALI_GYRO_BIAS_MAX      (0.01f)
#define IMU_CALI_GNORM_TARGET       (9.8f)
#define IMU_CALI_TEMP_CALI          (40.0f)
#define IMU_TEMP_FACTOR             (0.125f)
#define IMU_TEMP_OFFSET             (23.0f)

/* ---------------- 通信与初始化 ---------------- */
#define IMU_SPI_TIMEOUT_MS          (1000u)
#define IMU_RESET_DELAY_MS          (80u)
#define IMU_REG_WRITE_DELAY_MS      (1u)
#define IMU_INIT_RETRY_MS           (10u)

/* ---------------- INS / 姿态解算 ---------------- */
#define IMU_GRAVITY_M_S2            (9.81f)
#define IMU_MAHONY_KP               (1.0f)
#define IMU_MAHONY_KI               (0.0f)
#define IMU_MAHONY_DT_INIT_S        (0.001f)
#define IMU_ACCEL_LPF_TAU_S         (0.0089f)

#define IMU_MOTION_EPS_XY           (0.02f)
#define IMU_MOTION_EPS_Z            (0.04f)
#define IMU_YAW_WRAP_THRESHOLD      (3.1415926f)
#define IMU_YAW_TOTAL_FACTOR        (6.283f)        /* 2*pi，与原实现一致 */

#define IMU_QEKF_PROCESS_NOISE      (10.0f)
#define IMU_QEKF_BIAS_NOISE         (0.001f)
#define IMU_QEKF_MEASURE_NOISE      (10000000.0f)
#define IMU_QEKF_LAMBDA             (1.0f)
#define IMU_QEKF_LPF_COEF           (0.0f)
#define IMU_QEKF_CHI2_THRESHOLD     (1e-8f)

/* ---------------- 任务 ---------------- */
#define IMU_TASK_PERIOD_MS          (1u)
#define IMU_TASK_STACK_BYTES        (1024u * 4u)
#define IMU_DT_DEFAULT_S            (0.001f)
#define IMU_DT_MAX_S                (0.010f)
#define IMU_WARMUP_TICKS            (3000u)

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_E_COMMON_CONFIG_IMU_CONFIG_H */
