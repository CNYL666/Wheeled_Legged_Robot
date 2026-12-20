/**
 * @file    robot_hal_hip_motor.h
 * @brief   髋关节电机 HAL（B_RobotAL 被动库）
 * @note    适配自参考工程 B_Robot_AL/FAL/Robot_HAL_HipMotor(.c/.h) 与
 *          Robot_HAL_HipMotor_Port.c。按 Robot_Neo 规则：
 *            - 不使用 cmsis_os2.h 原生临界区，改用 OSAL 临界区；
 *            - 不暴露跨层 extern 全局变量，反馈/指令一律走 API；
 *            - 本层为被动库，不创建任务、不调用初始化入口。
 */
#ifndef ROBOT_NEO_B_ROBOTAL_HIPMOTOR_ROBOT_HAL_HIP_MOTOR_H
#define ROBOT_NEO_B_ROBOTAL_HIPMOTOR_ROBOT_HAL_HIP_MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 关节编号（与 DM8009 物理安装/ID 顺序一致） ====================*/
typedef enum {
    ROBOT_HIP_FR = 0,   /* 前右 */
    ROBOT_HIP_FL,       /* 前左 */
    ROBOT_HIP_RL,       /* 后左 */
    ROBOT_HIP_RR,       /* 后右 */
    ROBOT_HIP_NUM
} robot_hip_joint_e;

/*==================== 数据类 ====================*/
/** 原始反馈（电机坐标系，SI 单位，逐字段对应反馈帧） */
typedef struct {
    float   pos_rad;
    float   vel_rad_s;
    float   torque_nm;
    float   temp_mos_c;
    float   temp_coil_c;
    uint8_t err_code;
    uint8_t online;
} robot_hip_raw_fb_t;

/** 建模数据（经机械安装角/电子限位换算，deg） */
typedef struct {
    float Model_Front_Right_Deg;
    float Model_Front_Left_Deg;
    float Model_Rear_Right_Deg;
    float Model_Rear_Left_Deg;

    float Front_Right_Deg_Limitup;
    float Front_Left_Deg_Limitup;
    float Rear_Right_Deg_Limitup;
    float Rear_Left_Deg_Limitup;

    float Front_Right_Deg_Limitdown;
    float Front_Left_Deg_Limitdown;
    float Rear_Right_Deg_Limitdown;
    float Rear_Left_Deg_Limitdown;
} robot_hip_model_t;

/** 直接控制量（寄存器式，语义等同 MIT 控制寄存器） */
typedef struct {
    float p_des_rad;
    float v_des_rad_s;
    float kp;
    float kd;
    float t_ff_nm;
} robot_hip_cmd_t;

/** HAL 总容器 */
typedef struct {
    robot_hip_raw_fb_t raw_fb[ROBOT_HIP_NUM];
    robot_hip_model_t  model;
    robot_hip_cmd_t    direct_cmd[ROBOT_HIP_NUM];
} robot_hal_hip_motor_t;

/*==================== 上层只读 API（OSAL 临界区快照） ====================*/
void Robot_HAL_HipMotor_ReadModel(robot_hip_model_t *out);
void Robot_HAL_HipMotor_ReadRaw(uint8_t joint, robot_hip_raw_fb_t *out);
void Robot_HAL_HipMotor_ReadAll(robot_hal_hip_motor_t *out);

/** 指令下发：临界区写 direct_cmd 影子区 */
void Robot_HAL_HipMotor_WriteCmd(uint8_t joint, const robot_hip_cmd_t *cmd);

/*==================== 对接层 API（由 C_Device 驱动调用，本层不建任务） ====================*/
/** 复位内部状态（BSS 之外不做非常量初始化，仅供需要时显式清零） */
void Robot_HAL_HipMotor_Reset(void);

/** 反馈侧：驱动每轮把四关节原始反馈灌入 HAL，并完成 raw->model 建模换算 */
void Robot_HAL_HipMotor_Port_Update(const robot_hip_raw_fb_t fb[ROBOT_HIP_NUM]);

/** 在线状态：驱动每轮按 MIT 请求-应答结果逐关节写入 */
void Robot_HAL_HipMotor_Port_SetRxOk(uint8_t joint, uint8_t ok);

/**
 * @brief 指令侧：驱动组帧前取出单关节指令（含机械限位夹取）
 * @param joint 关节号
 * @param out   输出指令（已夹取 pos），NULL 忽略
 */
void Robot_HAL_HipMotor_Port_GetCmd(uint8_t joint, robot_hip_cmd_t *out);

/** 电子限位标定：以当前输出轴位置为基准写 Limitup/Limitdown */
void Robot_HAL_HipMotor_Port_CalibLimits(const float pos_rad[ROBOT_HIP_NUM]);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_B_ROBOTAL_HIPMOTOR_ROBOT_HAL_HIP_MOTOR_H */
