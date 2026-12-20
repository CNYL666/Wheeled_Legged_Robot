/**
 * @file    Unitree_8010.c
 * @brief   宇树 GO-M8010-6 电机协议层实现
 *--------------------------------------------------------------------------
 * 构建/解析方法参考 Robo_Module/Robo_DM_Motor/dm8009p.c：
 *   - 全部使用缓冲区指针输入输出，无全局变量
 *   - 防御性设计：空指针 + 缓冲区长度校验
 *   - float→int16/int32 量化 + 限幅在构建函数内完成
 *
 * CRC 依赖：CRC-CCITT 查表实现已内置于本文件（源自 linux/lib/crc-ccitt.c）
 */
#include "unitree_8010.h"
#include <string.h>
#include <stddef.h>

/*============================================================================
 * 内部辅助：CRC-CCITT 查表实现（原 8010/crc_ccitt.c）
 *============================================================================*/
/*
 * This mysterious table is just the CRC of each possible byte. It can be
 * computed using the standard bit-at-a-time methods. The polynomial can
 * be seen in entry 128, 0x8408. This corresponds to x^0 + x^5 + x^12.
 * Add the implicit x^16, and you have the standard CRC-CCITT.
 * https://github.com/torvalds/linux/blob/5bfc75d92efd494db37f5c4c173d3639d4772966/lib/crc-ccitt.c
 */
static const uint16_t crc_ccitt_table[256] = {
	0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
	0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
	0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
	0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
	0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
	0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
	0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
	0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
	0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
	0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
	0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
	0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
	0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
	0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
	0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
	0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
	0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
	0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
	0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
	0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
	0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
	0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
	0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
	0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
	0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
	0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
	0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
	0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
	0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
	0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
	0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
	0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
};

static uint16_t crc_ccitt_byte(uint16_t crc, const uint8_t c)
{
	return (crc >> 8) ^ crc_ccitt_table[(crc ^ c) & 0xff];
}

/**
 *	crc_ccitt - recompute the CRC (CRC-CCITT variant) for the data buffer
 *	@crc: previous CRC value
 *	@buffer: data pointer
 *	@len: number of bytes in the buffer
 */
static uint16_t crc_ccitt(uint16_t crc, uint8_t const *buffer, size_t len)
{
	while (len--)
		crc = crc_ccitt_byte(crc, *buffer++);
	return crc;
}

/*============================================================================
 * 内部辅助：限幅
 *============================================================================*/
static inline float unitree_8010_clamp(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

/*============================================================================
 * 内部辅助：float → int16 量化（限幅后乘标量，四舍五入）
 *============================================================================*/
static inline int16_t unitree_8010_float_to_int16(float val, float lo, float hi, float scale)
{
    float clamped = unitree_8010_clamp(val, lo, hi);
    float raw = clamped * scale;
    if (raw > 32767.0f) raw = 32767.0f;
    if (raw < -32768.0f) raw = -32768.0f;
    return (int16_t)(raw >= 0.0f ? (raw + 0.5f) : (raw - 0.5f));
}

/*============================================================================
 * 内部辅助：float → int32 量化（限幅后乘标量，四舍五入）
 *============================================================================*/
static inline int32_t unitree_8010_float_to_int32(float val, float lo, float hi, float scale)
{
    float clamped = unitree_8010_clamp(val, lo, hi);
    float raw = clamped * scale;
    if (raw > 2147483647.0f) raw = 2147483647.0f;
    if (raw < -2147483648.0f) raw = -2147483648.0f;
    return (int32_t)(raw >= 0.0f ? (raw + 0.5f) : (raw - 0.5f));
}

/*============================================================================
 * 内部辅助：向 tx_buf 写入控制帧公共部分（head + mode + comd），返回已写入长度
 *============================================================================*/
static uint16_t unitree_8010_write_ctrl_payload(const Unitree_8010_t *p_motor,
                                                 uint8_t *tx_buf)
{
    /* 包头 */
    tx_buf[0] = UNITREE_8010_TX_HEAD0;
    tx_buf[1] = UNITREE_8010_TX_HEAD1;

    /* mode 字节：id[3:0] | status[6:4] | reserve[7]=0 */
    uint8_t id = p_motor->motor_id & 0x0FU;
    uint8_t mode = p_motor->ctrl_mode & 0x07U;
    tx_buf[2] = id | (mode << 4);

    /* 量化控制参数 */
    int16_t tor_raw = unitree_8010_float_to_int16(
        p_motor->tau_des, UNITREE_8010_T_MIN, UNITREE_8010_T_MAX, UNITREE_8010_T_SCALE);
    int16_t spd_raw = unitree_8010_float_to_int16(
        p_motor->spd_des, UNITREE_8010_W_MIN, UNITREE_8010_W_MAX, UNITREE_8010_W_SCALE);
    int32_t pos_raw = unitree_8010_float_to_int32(
        p_motor->pos_des, UNITREE_8010_POS_MIN, UNITREE_8010_POS_MAX, UNITREE_8010_POS_SCALE);
    int16_t kp_raw = unitree_8010_float_to_int16(
        p_motor->k_pos, UNITREE_8010_K_MIN, UNITREE_8010_K_MAX, UNITREE_8010_K_SCALE);
    int16_t kw_raw = unitree_8010_float_to_int16(
        p_motor->k_spd, UNITREE_8010_K_MIN, UNITREE_8010_K_MAX, UNITREE_8010_K_SCALE);

    /* comd 12 字节小端排列：tor(2) spd(2) pos(4) kp(2) kw(2) */
    /* tor_des int16 */
    tx_buf[3] = (uint8_t)(tor_raw & 0xFF);
    tx_buf[4] = (uint8_t)((tor_raw >> 8) & 0xFF);
    /* spd_des int16 */
    tx_buf[5] = (uint8_t)(spd_raw & 0xFF);
    tx_buf[6] = (uint8_t)((spd_raw >> 8) & 0xFF);
    /* pos_des int32 */
    tx_buf[7]  = (uint8_t)(pos_raw & 0xFF);
    tx_buf[8]  = (uint8_t)((pos_raw >> 8) & 0xFF);
    tx_buf[9]  = (uint8_t)((pos_raw >> 16) & 0xFF);
    tx_buf[10] = (uint8_t)((pos_raw >> 24) & 0xFF);
    /* k_pos int16 */
    tx_buf[11] = (uint8_t)(kp_raw & 0xFF);
    tx_buf[12] = (uint8_t)((kp_raw >> 8) & 0xFF);
    /* k_spd int16 */
    tx_buf[13] = (uint8_t)(kw_raw & 0xFF);
    tx_buf[14] = (uint8_t)((kw_raw >> 8) & 0xFF);

    return UNITREE_8010_CRC_PAYLOAD_TX;   /* 已写入 15 字节 */
}

/*============================================================================
 * 内部辅助：追加 CRC16 到 tx_buf 末尾 2 字节
 *============================================================================*/
static void unitree_8010_append_crc(uint8_t *tx_buf, uint16_t payload_len)
{
    uint16_t crc = crc_ccitt(0, tx_buf, payload_len);   /* 移植点(crc_ccitt) */
    tx_buf[payload_len]     = (uint8_t)(crc & 0xFF);
    tx_buf[payload_len + 1] = (uint8_t)((crc >> 8) & 0xFF);
}

/*============================================================================
 * 电机实例初始化
 *============================================================================*/
Unitree_8010_Err_t unitree_8010_motor_init(Unitree_8010_t *p_motor, uint8_t motor_id)
{
    if (p_motor == NULL)
    {
        return UNITREE_8010_ERR_NULLPTR;
    }
    memset(p_motor, 0, sizeof(Unitree_8010_t));
    p_motor->motor_id  = motor_id;
    p_motor->ctrl_mode = UNITREE_8010_MODE_FOC;
    return UNITREE_8010_OK;
}

/*============================================================================
 * 构建 FOC 控制帧（完整力矩+速度+位置+刚度+阻尼）
 *============================================================================*/
Unitree_8010_Err_t unitree_8010_build_foc_ctrl_frame(const Unitree_8010_t *p_motor,
                                                     uint8_t *tx_buf, uint16_t tx_len)
{
    if ((p_motor == NULL) || (tx_buf == NULL))
    {
        return UNITREE_8010_ERR_NULLPTR;
    }
    if (tx_len < UNITREE_8010_TX_FRAME_SIZE)
    {
        return UNITREE_8010_ERR_BUF_LEN;
    }

    uint16_t written = unitree_8010_write_ctrl_payload(p_motor, tx_buf);
    unitree_8010_append_crc(tx_buf, written);

    return UNITREE_8010_OK;
}

/*============================================================================
 * 构建纯力矩控制帧（K_P=K_W=Pos=W=0，仅力矩）
 *============================================================================*/
Unitree_8010_Err_t unitree_8010_build_torque_ctrl_frame(const Unitree_8010_t *p_motor,
                                                         uint8_t *tx_buf, uint16_t tx_len)
{
    if ((p_motor == NULL) || (tx_buf == NULL))
    {
        return UNITREE_8010_ERR_NULLPTR;
    }
    if (tx_len < UNITREE_8010_TX_FRAME_SIZE)
    {
        return UNITREE_8010_ERR_BUF_LEN;
    }

    /* 临时构建：力矩取 p_motor->tau_des，其余清零 */
    Unitree_8010_t tmp = *p_motor;   /* 栈上副本，不修改原实例 */
    tmp.spd_des = 0.0f;
    tmp.pos_des = 0.0f;
    tmp.k_pos   = 0.0f;
    tmp.k_spd   = 0.0f;
    tmp.ctrl_mode = UNITREE_8010_MODE_FOC;

    uint16_t written = unitree_8010_write_ctrl_payload(&tmp, tx_buf);
    unitree_8010_append_crc(tx_buf, written);

    return UNITREE_8010_OK;
}

/*============================================================================
 * 构建锁定（停机）命令帧
 *============================================================================*/
Unitree_8010_Err_t unitree_8010_build_lock_frame(const Unitree_8010_t *p_motor,
                                                 uint8_t *tx_buf, uint16_t tx_len)
{
    if ((p_motor == NULL) || (tx_buf == NULL))
    {
        return UNITREE_8010_ERR_NULLPTR;
    }
    if (tx_len < UNITREE_8010_TX_FRAME_SIZE)
    {
        return UNITREE_8010_ERR_BUF_LEN;
    }

    Unitree_8010_t tmp = *p_motor;
    tmp.ctrl_mode = UNITREE_8010_MODE_LOCK;
    tmp.tau_des = 0.0f;
    tmp.spd_des = 0.0f;
    tmp.pos_des = 0.0f;
    tmp.k_pos   = 0.0f;
    tmp.k_spd   = 0.0f;

    uint16_t written = unitree_8010_write_ctrl_payload(&tmp, tx_buf);
    unitree_8010_append_crc(tx_buf, written);

    return UNITREE_8010_OK;
}

/*============================================================================
 * 解析反馈帧
 *============================================================================*/
Unitree_8010_Err_t unitree_8010_parse_feedback_frame(Unitree_8010_t *p_motor,
                                                      const uint8_t *rx_buf, uint16_t rx_len)
{
    if ((p_motor == NULL) || (rx_buf == NULL))
    {
        return UNITREE_8010_ERR_NULLPTR;
    }
    if (rx_len < UNITREE_8010_RX_FRAME_SIZE)
    {
        return UNITREE_8010_ERR_BUF_LEN;
    }

    /* 包头校验 */
    if ((rx_buf[0] != UNITREE_8010_RX_HEAD0) || (rx_buf[1] != UNITREE_8010_RX_HEAD1))
    {
        p_motor->bad_msg_cnt++;
        return UNITREE_8010_ERR_HEAD;
    }

    /* CRC 校验（前 14 字节） */
    uint16_t calc_crc = crc_ccitt(0, rx_buf, UNITREE_8010_CRC_PAYLOAD_RX);  /* 移植点(crc_ccitt) */
    uint16_t recv_crc = (uint16_t)rx_buf[14] | ((uint16_t)rx_buf[15] << 8);
    if (calc_crc != recv_crc)
    {
        p_motor->bad_msg_cnt++;
        return UNITREE_8010_ERR_CRC;
    }

    /* mode 字节：id[3:0] | status[6:4] */
    p_motor->fbk_motor_id = rx_buf[2] & 0x0FU;
    p_motor->fbk_mode     = (rx_buf[2] >> 4) & 0x07U;

    /* 反馈数据 11 字节，小端排列：
     * [3..4]  torque  int16 q8
     * [5..6]  speed   int16 q8
     * [7..10] pos     int32 q15
     * [11]    temp    int8
     * [12]    MError(3bit) | force_hi(5bit)
     * [13]    force_lo(8bit)
     *   force = force_hi<<8 | force_lo (12 bit total)
     */
    int16_t tor_raw = (int16_t)((uint16_t)rx_buf[3] | ((uint16_t)rx_buf[4] << 8));
    int16_t spd_raw = (int16_t)((uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8));
    int32_t pos_raw = (int32_t)((uint32_t)rx_buf[7] |
                                ((uint32_t)rx_buf[8] << 8)  |
                                ((uint32_t)rx_buf[9] << 16) |
                                ((uint32_t)rx_buf[10] << 24));
    p_motor->fbk_temp   = (int8_t)rx_buf[11];
    /* PDF 表2 位编号：MError=bits96-98(byte12 低3位)，FORCE=bits99-110(byte12高5位+byte13低7位) */
    p_motor->fbk_err    = rx_buf[12] & 0x07U;                          /* MError 低 3 位 */
    uint16_t force_lo   = (rx_buf[12] >> 3) & 0x1FU;                   /* force 低 5 位 */
    uint16_t force_hi   = rx_buf[13] & 0x7FU;                          /* force 高 7 位 */
    p_motor->fbk_foot_force = (force_hi << 5) | force_lo;              /* 12 bit */

    /* 反量化 */
    p_motor->fbk_torque = (float)tor_raw / UNITREE_8010_T_SCALE;                    /* /256 → Nm */
    p_motor->fbk_speed  = (float)spd_raw / UNITREE_8010_T_SCALE * 6.28318f;        /* /256*2π → rad/s */
    p_motor->fbk_pos    = 6.28318f * (float)pos_raw / 32768.0f;                      /* 2π*raw/32768 → rad */

    return UNITREE_8010_OK;
}
