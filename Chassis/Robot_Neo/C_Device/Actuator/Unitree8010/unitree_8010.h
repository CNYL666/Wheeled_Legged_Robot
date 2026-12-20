/**
 * @file    Unitree_8010.h
 * @brief   宇树 GO-M8010-6 电机协议层（RS485 通信，GOM 协议）
 *--------------------------------------------------------------------------
 * 协议帧格式（GOM 协议，CRC-CCITT）：
 *
 *   控制帧（主机→电机）17 Byte：
 *     head[2]  0xFE 0xEE
 *     mode[1]  id[3:0] | status[6:4] | reserve[7]
 *     comd[12] tor_des(int16,q8) spd_des(int16,q8) pos_des(int32,q15)
 *              k_pos(int16,q15)  k_spd(int16,q15)
 *     crc16[2] CRC-CCITT over head+mode+comd (15 bytes)
 *
 *   反馈帧（电机→主机）16 Byte：
 *     head[2]  0xFD 0xEE
 *     mode[1]  id[3:0] | status[6:4] | reserve[7]
 *     fbk[11]  torque(int16,q8) speed(int16,q8) pos(int32,q15)
 *              temp(int8) MError(3bit) force(12bit) none(1bit)
 *     crc16[2] CRC-CCITT over head+mode+fbk (14 bytes)
 *
 * 量化规则：
 *   T  (Nm)     raw = T * 256           范围 [-127.99, 127.99]
 *   W  (rad/s)  raw = W / 2π * 256      范围 [-804, 804]
 *   Pos(rad)    raw = Pos / 2π * 32768   范围 [-411774, 411774]
 *   K_P         raw = K_P / 25.6 * 32768 范围 [0, 25.599]
 *   K_W         raw = K_W / 25.6 * 32768 范围 [0, 25.599]
 *--------------------------------------------------------------------------
 * 构建/解析方法参考 Robo_Module/Robo_DM_Motor/dm8009p.c
 *   - 全部使用缓冲区指针输入输出，无全局变量
 *   - 函数命名 unitree_8010_<动作>_<对象>
 */
#ifndef __UNITREE_8010_H
#define __UNITREE_8010_H

#include <stdint.h>
#include <stdbool.h>

/*--------------------------------------------------------------------------
 * 帧大小常量
 *--------------------------------------------------------------------------*/
#define UNITREE_8010_TX_FRAME_SIZE     17U   /* 控制帧固定 17 字节 */
#define UNITREE_8010_RX_FRAME_SIZE     16U   /* 反馈帧固定 16 字帧 */
#define UNITREE_8010_CRC_PAYLOAD_TX     15U   /* 控制帧 CRC 覆盖前 15 字节 */
#define UNITREE_8010_CRC_PAYLOAD_RX    14U   /* 反馈帧 CRC 覆盖前 14 字节 */

/*--------------------------------------------------------------------------
 * 协议常量
 *--------------------------------------------------------------------------*/
#define UNITREE_8010_TX_HEAD0          0xFEU
#define UNITREE_8010_TX_HEAD1          0xEEU
#define UNITREE_8010_RX_HEAD0          0xFDU
#define UNITREE_8010_RX_HEAD1          0xEEU

/* 电机工作模式 */
#define UNITREE_8010_MODE_LOCK         0U   /* 锁定 */
#define UNITREE_8010_MODE_FOC          1U   /* FOC 闭环 */
#define UNITREE_8010_MODE_CALIB       2U   /* 编码器校准 */

/* 量化标量 */
#define UNITREE_8010_T_SCALE           256.0f         /* q8 */
#define UNITREE_8010_W_SCALE           (256.0f / 6.28318f)
#define UNITREE_8010_POS_SCALE         (32768.0f / 6.28318f)
#define UNITREE_8010_K_SCALE           (32768.0f / 25.6f)

/* 限幅 */
#define UNITREE_8010_T_MAX             127.99f
#define UNITREE_8010_T_MIN             (-127.99f)
#define UNITREE_8010_W_MAX             804.0f
#define UNITREE_8010_W_MIN             (-804.0f)
#define UNITREE_8010_POS_MAX           411774.0f
#define UNITREE_8010_POS_MIN           (-411774.0f)
#define UNITREE_8010_K_MAX             25.599f
#define UNITREE_8010_K_MIN             0.0f

/*--------------------------------------------------------------------------
 * 返回错误码
 *--------------------------------------------------------------------------*/
typedef enum
{
    UNITREE_8010_OK = 0,
    UNITREE_8010_ERR_NULLPTR = -1,
    UNITREE_8010_ERR_BUF_LEN = -2,
    UNITREE_8010_ERR_HEAD = -3,      /* 包头不匹配 */
    UNITREE_8010_ERR_CRC = -4,       /* CRC 校验失败 */
} Unitree_8010_Err_t;

/*--------------------------------------------------------------------------
 * GO-M8010-6 电机实例结构体：所有非临时变量全部在这里
 *--------------------------------------------------------------------------*/
typedef struct
{
    /* 通信配置 */
    uint8_t  motor_id;          /* 电机 ID 0~14，15 为广播 */
    /* 控制参数缓存（float 物理量，构建帧时量化） */
    float    tau_des;           /* 期望力矩 Nm */
    float    spd_des;           /* 期望速度 rad/s */
    float    pos_des;           /* 期望位置 rad */
    float    k_pos;             /* 刚度系数 [0, 25.599] */
    float    k_spd;             /* 阻尼系数 [0, 25.599] */
    uint8_t  ctrl_mode;         /* 工作模式 LOCK/FOC/CALIB */
    /* 反馈解析结果 */
    uint8_t  fbk_motor_id;      /* 反馈电机 ID */
    uint8_t  fbk_mode;          /* 反馈工作模式 */
    int8_t   fbk_temp;          /* 电机温度 ℃ */
    uint8_t  fbk_err;           /* 电机错误码 0正常 1过热 2过流 3过压 4编码器故障 5母线欠压 6绕组过热 7保留 */
    uint16_t fbk_foot_force;    /* 足端力传感器原始值 0~4095 */
    float    fbk_torque;        /* 实际力矩 Nm */
    float    fbk_speed;         /* 实际速度 rad/s */
    float    fbk_pos;           /* 实际位置 rad */
    /* 诊断 */
    uint32_t bad_msg_cnt;       /* CRC/包头错误计数 */
} Unitree_8010_t;

/*--------------------------------------------------------------------------
 * 对外 API：全部使用缓冲区指针输入输出，无全局变量
 *--------------------------------------------------------------------------*/

/**
 * @brief 电机实例初始化
 * @param p_motor 电机实例指针
 * @param motor_id 电机 ID (0~14)
 * @retval UNITREE_8010_OK 成功; UNITREE_8010_ERR_NULLPTR 空指针
 */
Unitree_8010_Err_t unitree_8010_motor_init(Unitree_8010_t *p_motor, uint8_t motor_id);

/**
 * @brief 构建 GO-M8010-6 FOC 控制帧（力矩+速度+位置+刚度+阻尼）
 * @param p_motor[in]  电机实例，读取 tau/spd/pos/k_* 参数
 * @param tx_buf[out]  输出发送缓冲区
 * @param tx_len       tx_buf 缓冲区容量，>=UNITREE_8010_TX_FRAME_SIZE
 * @retval UNITREE_8010_OK 成功；错误码失败
 */
Unitree_8010_Err_t unitree_8010_build_foc_ctrl_frame(const Unitree_8010_t *p_motor,
                                                       uint8_t *tx_buf, uint16_t tx_len);

/**
 * @brief 构建纯力矩控制帧（K_P=K_W=Pos=W=0，仅给力矩）
 * @param p_motor[in]  电机实例，读取 tau_des 与 motor_id
 * @param tx_buf[out]  输出发送缓冲区
 * @param tx_len       tx_buf 容量
 * @retval UNITREE_8010_OK 成功；错误码失败
 */
Unitree_8010_Err_t unitree_8010_build_torque_ctrl_frame(const Unitree_8010_t *p_motor,
                                                         uint8_t *tx_buf, uint16_t tx_len);

/**
 * @brief 构建锁定（停机）命令帧
 * @param p_motor[in]  电机实例，读取 motor_id
 * @param tx_buf[out]  输出缓冲区
 * @param tx_len       容量
 * @retval UNITREE_8010_OK 成功；错误码失败
 */
Unitree_8010_Err_t unitree_8010_build_lock_frame(const Unitree_8010_t *p_motor,
                                                  uint8_t *tx_buf, uint16_t tx_len);

/**
 * @brief 解析 GO-M8010-6 反馈帧
 * @param p_motor[out] 电机实例，解析结果写入
 * @param rx_buf[in]   接收缓冲区
 * @param rx_len       rx_buf 长度，>=UNITREE_8010_RX_FRAME_SIZE
 * @retval UNITREE_8010_OK 成功；UNITREE_8010_ERR_HEAD 包头错；UNITREE_8010_ERR_CRC 校验失败
 */
Unitree_8010_Err_t unitree_8010_parse_feedback_frame(Unitree_8010_t *p_motor,
                                                      const uint8_t *rx_buf, uint16_t rx_len);

#endif /* __UNITREE_8010_H */
