#ifndef __DM_J8009P2EC_H
#define __DM_J8009P2EC_H
#include <stdint.h>
#include <stdbool.h>

#define DM_J8009P2EC_CAN_FRAME_BUF_SIZE     8U  /* CAN报文固定8字节缓冲区 */

/* ---------------- DM‑J8009P‑2EC 手册定义常量 ---------------- */
#define DM_J8009P2EC_MIT_MODE             1U
#define DM_J8009P2EC_POS_VEL_MODE         2U
#define DM_J8009P2EC_VEL_MODE             3U
// 命令特殊数据段
#define DM_J8009P2EC_ENABLE_DATA0        0xFFU
#define DM_J8009P2EC_ENABLE_DATA7        0xFCU
#define DM_J8009P2EC_DISABLE_DATA0        0xFFU
#define DM_J8009P2EC_DISABLE_DATA7        0xFDU
#define DM_J8009P2EC_SAVE_ZERO_DATA7      0xFEU
#define DM_J8009P2EC_CLR_ERR_DATA7        0xFBU
// 反馈帧 err_code 定义（手册表，取值范围 0~0xF）
#define DM_J8009P2EC_ERRCODE_DISABLE      0U   /* 失能 */
#define DM_J8009P2EC_ERRCODE_ENABLE       1U   /* 使能 */
#define DM_J8009P2EC_ERRCODE_OVERVOLT     8U   /* 超压 */
#define DM_J8009P2EC_ERRCODE_UNDERVOLT    9U   /* 欠压 */
#define DM_J8009P2EC_ERRCODE_OVERCURR     0x0AU /* 过流 */
#define DM_J8009P2EC_ERRCODE_MOS_OVERTEMP 0x0BU /* MOS 过温 */
#define DM_J8009P2EC_ERRCODE_COIL_OVERTEMP 0x0CU /* 线圈过温 */
#define DM_J8009P2EC_ERRCODE_COMM_LOST    0x0DU /* 通讯丢失 */
#define DM_J8009P2EC_ERRCODE_OVERLOAD     0x0EU /* 过载 */
// CAN ID偏移
#define DM_J8009P2EC_OFFSET_POSVEL        0x100U
#define DM_J8009P2EC_OFFSET_VEL           0x200U
// 寄存器地址(HEX转DEC)，协议寄存器地址与4310系列通用
#define DM_J8009P2EC_REG_CTRL_MODE        10U     //0x0A 控制模式
#define DM_J8009P2EC_REG_PMAX             21U     //0x15
#define DM_J8009P2EC_REG_VMAX             22U     //0x16
#define DM_J8009P2EC_REG_TMAX             23U     //0x17
#define DM_J8009P2EC_REG_CAN_BR           35U     //0x23 CAN波特率
#define DM_J8009P2EC_REG_CUR_POS          80U     //0x50 电机当前位置rad
#define DM_J8009P2EC_REG_OUT_POS          81U     //0x51 输出轴位置rad
// CAN读写参数报文ID
#define DM_J8009P2EC_CAN_RW_REG_ID        0x7FFU
#define DM_J8009P2EC_READ_REG_CMD         0x33U
#define DM_J8009P2EC_WRITE_REG_CMD        0x55U
#define DM_J8009P2EC_SAVE_FLASH_CMD       0xAAU

/* 返回错误码 */
typedef enum
{
    DM_J8009P2EC_OK = 0,
    DM_J8009P2EC_ERR_NULLPTR = -1,
    DM_J8009P2EC_ERR_BUF_LEN = -2,
}DM_J8009P2EC_Err_t;

/* ----------------DM‑J8009P‑2EC电机实例结构体：所有非临时变量全部在这里 ----------------*/
typedef struct
{
    // 通信配置
    uint16_t can_id;            //DM‑J8009P‑2EC电机接收ID ESC_ID
    uint16_t master_id;         //DM‑J8009P‑2EC反馈帧MST_ID
    // 运行配置
    uint8_t  ctrl_mode;         //控制模式 DM_J8009P2EC_MIT_MODE / DM_J8009P2EC_POS_VEL_MODE / DM_J8009P2EC_VEL_MODE
    float    p_max;             //DM‑J8009P‑2EC位置映射范围
    float    v_max;             //DM‑J8009P‑2EC速度映射范围
    float    t_max;             //DM‑J8009P‑2EC扭矩映射范围
    // 反馈解析结果，解析完存这里
    uint8_t  err_code;          //错误码 0失能 1使能 8超压 9欠压 A过流 B MOS过温 C线圈过温 D通讯丢失 E过载
    float    pos_out_rad;       //输出轴位置 rad
    float    vel_rad_s;         //速度 rad/s
    float    torque_nm;         //扭矩 Nm
    float    temp_mos;          //驱动MOS温度 ℃
    float    temp_rotor;        //电机线圈温度 ℃
    // MIT模式参数缓存
    float mit_p_des;
    float mit_v_des;
    float mit_kp;
    float mit_kd;
    float mit_t_ff;
    //位置速度模式
    float pos_des_rad;
    float vel_lim_rad_s;
} DM_J8009P2EC_t;

/* ---------------- DM‑J8009P‑2EC对外API，全部使用缓冲区指针输入输出，无全局 ---------------- */
/**
 * @brief DM‑J8009P‑2EC电机初始化结构体参数
 * @param p_motor 电机实例指针
 * @param can_id 电机CAN接收ID
 * @param master_id 反馈帧ID
 * @retval DM_J8009P2EC_OK 成功; DM_J8009P2EC_ERR_NULLPTR 空指针
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_motor_init(DM_J8009P2EC_t *p_motor, uint16_t can_id, uint16_t master_id);

/**
 * @brief 解析DM‑J8009P‑2EC电机CAN反馈帧，输入原始8字节can数据buf，输出到motor结构体
 * @param p_motor 电机实例
 * @param rx_buf 输入：CAN接收缓冲区
 * @param rx_len rx_buf缓冲区长度，>=DM_J8009P2EC_CAN_FRAME_BUF_SIZE
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_parse_feedback_frame(DM_J8009P2EC_t *p_motor, const uint8_t *rx_buf, uint8_t rx_len);

/**
 * @brief 判断 err_code 是否为手册已定义错误码
 * @param err_code 反馈帧解析出的错误码（p_motor->err_code）
 * @retval true 已定义（0失能/1使能/8超压/9欠压/A过流/B MOS过温/C线圈过温/D通讯丢失/E过载）
 *         false 未定义（保留值 2~7、0xF），需发送清除错误帧
 */
bool dm_j8009p2ec_err_code_is_known(uint8_t err_code);

/**
 * @brief 生成DM‑J8009P‑2EC MIT模式控制帧，输出到tx_buf
 * @param p_motor[in] 电机实例，读取mit_xxx参数
 * @param tx_buf[out] 输出发送缓冲区
 * @param tx_len tx_buf缓冲区长度 >=DM_J8009P2EC_CAN_FRAME_BUF_SIZE
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_mit_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 生成DM‑J8009P‑2EC位置速度模式控制帧
 * @param p_motor[in]
 * @param tx_buf[out] 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @param out_can_id[out] 返回要发送的CAN ID
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_posvel_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len, uint16_t *out_can_id);

/**
 * @brief 生成DM‑J8009P‑2EC速度模式控制帧
 * @param p_motor
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @param out_can_id[out] 输出CAN ID
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_vel_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len, uint16_t *out_can_id);

/**
 * @brief 生成DM‑J8009P‑2EC【使能】命令帧
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_enable_frame(uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 生成DM‑J8009P‑2EC【失能】命令帧
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_disable_frame(uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 生成DM‑J8009P‑2EC【保存零点】命令帧
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_save_zero_frame(uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 生成DM‑J8009P‑2EC【清除错误】命令帧
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_clear_err_frame(uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 构建DM‑J8009P‑2EC读寄存器CAN报文
 * @param p_motor
 * @param reg_addr 寄存器地址DEC
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_read_reg_frame(const DM_J8009P2EC_t *p_motor, uint16_t reg_addr, uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 构建DM‑J8009P‑2EC写寄存器CAN报文(float参数)
 * @param p_motor
 * @param reg_addr
 * @param val 待写入浮点数
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_write_reg_float_frame(const DM_J8009P2EC_t *p_motor, uint16_t reg_addr, float val, uint8_t *tx_buf, uint8_t tx_len);

/**
 * @brief 构建DM‑J8009P‑2EC保存参数到Flash报文
 * @param p_motor
 * @param tx_buf out 输出缓冲区
 * @param tx_len tx_buf缓冲区长度 >=8
 * @retval DM_J8009P2EC_OK 成功；错误码失败
 */
DM_J8009P2EC_Err_t dm_j8009p2ec_build_store_param_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len);

/* 外部实现：DM‑J8009P‑2EC CAN标准帧发送，用户对接硬件CAN */
extern int dm_j8009p2ec_can_send_std(uint16_t id, const uint8_t *data, uint8_t len);

#endif
