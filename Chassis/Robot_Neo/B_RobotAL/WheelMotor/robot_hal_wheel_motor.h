/**
 * @file    robot_hal_wheel_motor.h
 * @brief   轮毂电机 HAL（B_RobotAL 被动库）
 * @note    适配自参考工程 B_Robot_AL/FAL/Robot_HAL_WheelMotor(.c/.h) 与
 *          Robot_HAL_WheelMotor_Port.c；临界区改用 OSAL，无跨层 extern 全局。
 */
#ifndef ROBOT_NEO_B_ROBOTAL_WHEELMOTOR_ROBOT_HAL_WHEEL_MOTOR_H
#define ROBOT_NEO_B_ROBOTAL_WHEELMOTOR_ROBOT_HAL_WHEEL_MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 轮端编号（与 Unitree 物理 ID 顺序一致） ====================*/
typedef enum {
    ROBOT_WHEEL_RIGHT = 0,
    ROBOT_WHEEL_LEFT,
    ROBOT_WHEEL_NUM
} robot_wheel_id_e;

/*==================== 工作模式（数值与 GOM 协议 ctrl_mode 一致） ====================*/
#define ROBOT_WHEEL_MODE_LOCK   (0U)
#define ROBOT_WHEEL_MODE_FOC    (1U)
#define ROBOT_WHEEL_MODE_CALIB  (2U)

/*==================== 数据类 ====================*/
typedef struct {
    float    pos_rad;
    float    vel_rad_s;
    float    torque_nm;
    float    temp_c;
    uint16_t foot_force;
    uint8_t  err_code;
    uint8_t  online;
} robot_wheel_raw_fb_t;

typedef struct {
    float   tau_des_nm;
    float   spd_des_rad_s;
    float   pos_des_rad;
    float   k_pos;
    float   k_spd;
    uint8_t ctrl_mode;
} robot_wheel_cmd_t;

typedef struct {
    robot_wheel_raw_fb_t raw_fb[ROBOT_WHEEL_NUM];
    robot_wheel_cmd_t    direct_cmd[ROBOT_WHEEL_NUM];
    float                vel_filtered_rad_s[ROBOT_WHEEL_NUM];
} robot_hal_wheel_motor_t;

/*==================== 上层只读 API ====================*/
void Robot_HAL_WheelMotor_ReadRaw(uint8_t id, robot_wheel_raw_fb_t *out);
void Robot_HAL_WheelMotor_ReadAll(robot_hal_wheel_motor_t *out);
void Robot_HAL_WheelMotor_WriteCmd(uint8_t id, const robot_wheel_cmd_t *cmd);

/*==================== 对接层 API（由 C_Device 驱动调用） ====================*/
void Robot_HAL_WheelMotor_Reset(void);

/**
 * @brief 反馈侧：驱动每轮灌入两轮原始反馈，内部完成减速比换算与速度卡尔曼滤波
 * @param fb      两轮原始反馈数组
 * @param dt_s    采样周期（秒），用于 200Hz Q=5e-4 R=0.3 单通道卡尔曼
 */
void Robot_HAL_WheelMotor_Port_Update(const robot_wheel_raw_fb_t fb[ROBOT_WHEEL_NUM],
                                      float dt_s);

/** 指令侧：驱动组帧前取出单轮指令（已按减速比换算为协议缓存量） */
void Robot_HAL_WheelMotor_Port_GetCmd(uint8_t id, robot_wheel_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_B_ROBOTAL_WHEELMOTOR_ROBOT_HAL_WHEEL_MOTOR_H */
