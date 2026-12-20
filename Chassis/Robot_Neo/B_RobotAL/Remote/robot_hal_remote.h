/**
 * @file    robot_hal_remote.h
 * @brief   遥控器 HAL（B_RobotAL 被动库）
 * @note    适配自参考工程 B_Robot_AL/FAL/Robot_HAL_Remote(.c/.h) 与
 *          Robot_HAL_Remote_Port.c。按 Robot_Neo 规则：
 *            - 临界区改用 OSAL；不在头文件声明跨层 extern 全局变量；
 *            - 底层驱动的扁平输出经 robot_hal_remote_raw_t 主动灌入 Port_Update；
 *            - 本层为被动库，不创建任务。
 */
#ifndef ROBOT_NEO_B_ROBOTAL_REMOTE_ROBOT_HAL_REMOTE_H
#define ROBOT_NEO_B_ROBOTAL_REMOTE_ROBOT_HAL_REMOTE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==================== 分类编号 ====================*/
typedef enum {
    ROBOT_RC_STICK_RIGHT = 0,
    ROBOT_RC_STICK_LEFT,
    ROBOT_RC_STICK_NUM
} robot_rc_stick_e;

typedef enum {
    ROBOT_RC_SW_A = 0,
    ROBOT_RC_SW_B,
    ROBOT_RC_SW_C,
    ROBOT_RC_SW_D,
    ROBOT_RC_SW_NUM
} robot_rc_switch_e;

typedef enum {
    ROBOT_RC_KNOB_VRA = 0,
    ROBOT_RC_KNOB_VRB,
    ROBOT_RC_KNOB_NUM
} robot_rc_knob_e;

/*==================== 分类数据类 ====================*/
typedef struct {
    int16_t x_raw;
    int16_t y_raw;
    float   x;
    float   y;
} robot_rc_stick_t;

typedef struct {
    int8_t pos;
} robot_rc_switch_t;

typedef struct {
    int16_t raw;
    float   norm;
} robot_rc_knob_t;

typedef struct {
    robot_rc_stick_t  stick[ROBOT_RC_STICK_NUM];
    robot_rc_switch_t sw[ROBOT_RC_SW_NUM];
    robot_rc_knob_t   knob[ROBOT_RC_KNOB_NUM];
    uint8_t           online;
} robot_hal_remote_t;

/*==================== 归一化常量 ====================*/
#define ROBOT_RC_SBUS_HALF_RANGE   (819.0f)
#define ROBOT_RC_DBUS_HALF_RANGE   (660.0f)
#define ROBOT_RC_DBUS_SW_UP        (1U)
#define ROBOT_RC_DBUS_SW_DOWN      (2U)
#define ROBOT_RC_DBUS_SW_MID       (3U)

/**
 * @brief 底层驱动扁平原始输出（由 C_Device 的 SBUS/DBUS 驱动填充后传入）
 * @note  通道已做居中/三档化预处理：SBUS 摇杆/旋钮居中后约 [-820,819]，
 *        ch4~7 已三档化为 -1/0/1；DBUS ch0~3 居中 [-660,660]。
 */
typedef struct {
    int16_t ch[16];         /* 通道原始/预处理值 */
    uint8_t s1;             /* DBUS 拨杆 S1（1 上 / 2 下 / 3 中），SBUS 填 0 */
    uint8_t s2;             /* DBUS 拨杆 S2 */
    uint8_t is_sbus;        /* 1=SBUS（20 通道带旋钮），0=DBUS（4 通道 + 2 拨杆） */
    uint8_t valid;          /* 有效帧 */
    uint8_t failsafe;       /* 失控保护（SBUS） */
    uint8_t frame_lost;     /* 丢帧（SBUS） */
} robot_hal_remote_raw_t;

/*==================== 上层只读 API（OSAL 临界区快照） ====================*/
void Robot_HAL_Remote_ReadAll(robot_hal_remote_t *out);
void Robot_HAL_Remote_ReadStick(uint8_t id, robot_rc_stick_t *out);
void Robot_HAL_Remote_ReadSwitch(uint8_t id, robot_rc_switch_t *out);
void Robot_HAL_Remote_ReadKnob(uint8_t id, robot_rc_knob_t *out);

/*==================== 对接层 API（由 C_Device 驱动周期调用） ====================*/
/** 门限/新鲜度通过后调用：数据赋值 + 归一化 + online */
void Robot_HAL_Remote_Port_Update(const robot_hal_remote_raw_t *raw);
/** 门限不通过时调用：临界区整体清零 */
void Robot_HAL_Remote_Port_Clear(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_B_ROBOTAL_REMOTE_ROBOT_HAL_REMOTE_H */
