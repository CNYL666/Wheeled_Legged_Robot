/**
 * @file    robot_hal_attitude.h
 * @brief   底盘姿态 HAL（B_RobotAL）：INS 解算 + 底盘系快照只读接口
 * @note    原 Robot_HAL_Attitude.c / Robot_HAL_Attitude_Port.c / INS_Driver_Task.c
 *          中的姿态解算与对接逻辑收口于此；不再使用跨层 extern 全局变量。
 */
#ifndef ROBOT_NEO_B_ROBOTAL_ATTITUDE_ROBOT_HAL_ATTITUDE_H
#define ROBOT_NEO_B_ROBOTAL_ATTITUDE_ROBOT_HAL_ATTITUDE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CHASSIS_ATT_AXIS_X = 0,     /* 底盘 X（前） */
    CHASSIS_ATT_AXIS_Y,         /* 底盘 Y（左） */
    CHASSIS_ATT_AXIS_Z,         /* 底盘 Z（上） */
    CHASSIS_ATT_AXIS_NUM
} chassis_attitude_axis_e;

/** 底盘系姿态快照（单位：rad / rad/s / m/s²） */
typedef struct {
    float gyro_rad_s[CHASSIS_ATT_AXIS_NUM];
    float accel_m_s2[CHASSIS_ATT_AXIS_NUM];
    float motion_accel_n[CHASSIS_ATT_AXIS_NUM];
    float q[4];
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float yaw_total_angle;
    float v_n;
    float x_n;
    uint8_t online;             /* 预热完成后为 1，否则快照清零 */
} chassis_hal_attitude_data_t;

/** 初始化姿态解算状态（幂等，由 IMU 任务在启动时调用一次） */
void Robot_HAL_Attitude_Init(void);

/**
 * @brief 刷新姿态解算（由 A_APP 的 IMU 任务每周期调用一次）
 * @param gyro  机体陀螺仪角速度 rad/s（3 轴）
 * @param accel 机体加速度计 m/s²（3 轴）
 * @param dt_s  采样周期（秒）
 */
void Robot_HAL_Attitude_Update(const float *gyro, const float *accel, float dt_s);

/** 读取底盘姿态快照；online=0（预热中/未初始化）时输出全零 */
void Robot_HAL_Attitude_ReadModel(chassis_hal_attitude_data_t *out);

/** 复位解算状态与预热计数（IMU 重新初始化失败时调用） */
void Robot_HAL_Attitude_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_B_ROBOTAL_ATTITUDE_ROBOT_HAL_ATTITUDE_H */
