#include "dm8009p.h"
#include <string.h>
#include <math.h>

static inline uint16_t dm_j8009p2ec_float_to_u16_linear(float f, float f_min, float f_max, uint16_t bit_max)
{
    float ratio = (f - f_min)/(f_max - f_min);
    if(ratio>1.0f) ratio=1.0f;
    if(ratio<0.0f) ratio=0.0f;
    return (uint16_t)(ratio * bit_max);
}

static inline float dm_j8009p2ec_u16_to_float_linear(uint16_t raw, float f_min, float f_max, uint16_t bit_max)
{
    float ratio = (float)raw / (float)bit_max;
    return f_min + ratio*(f_max - f_min);
}

static void dm_j8009p2ec_float_to_bytes(float f, uint8_t *buf4)
{
    memcpy(buf4, &f, 4);
}

DM_J8009P2EC_Err_t dm_j8009p2ec_motor_init(DM_J8009P2EC_t *p_motor, uint16_t can_id, uint16_t master_id)
{
    if(p_motor == NULL)
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    memset(p_motor, 0, sizeof(DM_J8009P2EC_t));
    p_motor->can_id = can_id;
    p_motor->master_id = master_id;
    p_motor->ctrl_mode = DM_J8009P2EC_MIT_MODE;
    p_motor->p_max = 12.5f;
    p_motor->v_max = 30.0f;
    p_motor->t_max =40.0f;      //J8009P‑2EC峰值扭矩40Nm
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_parse_feedback_frame(DM_J8009P2EC_t *p_motor, const uint8_t *rx_buf, uint8_t rx_len)
{
    /* DM‑J8009P‑2EC反馈帧格式(与4310协议一致)
    D0:ID低8位 | ERR<<4
    D1 POS[15:8], D2 POS[7:0]
    D3 VEL[11:4], D4 VEL[3:0] | T[11:8]
    D5 T[7:0]
    D6 T_MOS
    D7 T_Rotor
    */
    if((p_motor == NULL) || (rx_buf == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(rx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }

    p_motor->err_code = (rx_buf[0] >>4) & 0x0FU;
    uint16_t pos_raw = ((uint16_t)rx_buf[1] <<8) | rx_buf[2];
    /* 反馈帧位布局（手册第6页）：
     * D3=VEL[11:4]（VEL高8位），D4高半字节=VEL[3:0]，D4低半字节=T[11:8]，D5=T[7:0] */
    uint16_t vel_raw = ((uint16_t)rx_buf[3] << 4) | (rx_buf[4] >> 4);
    uint16_t tor_raw = ((uint16_t)(rx_buf[4] & 0x0FU) << 8) | rx_buf[5];
    p_motor->pos_out_rad = dm_j8009p2ec_u16_to_float_linear(pos_raw, -p_motor->p_max, p_motor->p_max, 0xFFFFU);
    p_motor->vel_rad_s   = dm_j8009p2ec_u16_to_float_linear(vel_raw, -p_motor->v_max, p_motor->v_max, 0x0FFFU);
    p_motor->torque_nm   = dm_j8009p2ec_u16_to_float_linear(tor_raw, -p_motor->t_max, p_motor->t_max, 0x0FFFU);
    p_motor->temp_mos  = (float)rx_buf[6];
    p_motor->temp_rotor= (float)rx_buf[7];
    return DM_J8009P2EC_OK;
}

bool dm_j8009p2ec_err_code_is_known(uint8_t err_code)
{
    switch (err_code)
    {
        case DM_J8009P2EC_ERRCODE_DISABLE:
        case DM_J8009P2EC_ERRCODE_ENABLE:
        case DM_J8009P2EC_ERRCODE_OVERVOLT:
        case DM_J8009P2EC_ERRCODE_UNDERVOLT:
        case DM_J8009P2EC_ERRCODE_OVERCURR:
        case DM_J8009P2EC_ERRCODE_MOS_OVERTEMP:
        case DM_J8009P2EC_ERRCODE_COIL_OVERTEMP:
        case DM_J8009P2EC_ERRCODE_COMM_LOST:
        case DM_J8009P2EC_ERRCODE_OVERLOAD:
            return true;
        default:
            return false;
    }
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_mit_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len)
{
    if((p_motor == NULL) || (tx_buf == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf, 0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    // DM‑J8009P‑2EC MIT帧位压缩：pos16bit, vel12bit, kp12bit, kd12bit, t_ff12bit
    uint16_t pos_raw = dm_j8009p2ec_float_to_u16_linear(p_motor->mit_p_des, -p_motor->p_max, p_motor->p_max, 0xFFFFU);
    uint16_t vel_raw = dm_j8009p2ec_float_to_u16_linear(p_motor->mit_v_des, -p_motor->v_max, p_motor->v_max, 0x0FFFU);
    uint16_t kp_raw  = dm_j8009p2ec_float_to_u16_linear(p_motor->mit_kp, 0, 500.0f, 0x0FFFU);
    uint16_t kd_raw  = dm_j8009p2ec_float_to_u16_linear(p_motor->mit_kd, 0,5.0f,0x0FFFU);
    uint16_t tff_raw = dm_j8009p2ec_float_to_u16_linear(p_motor->mit_t_ff, -p_motor->t_max, p_motor->t_max,0x0FFFU);

    tx_buf[0] = pos_raw >> 8;
    tx_buf[1] = pos_raw & 0xFFU;
    tx_buf[2] = (vel_raw >>4) &0xFFU;
    tx_buf[3] = (uint8_t)(((vel_raw &0x0FU)<<4)| ((kp_raw>>8)&0x0F));
    tx_buf[4] = kp_raw &0xFFU;
    tx_buf[5] = (kd_raw >>4)&0xFFU;
    tx_buf[6] = (uint8_t)(((kd_raw&0x0FU)<<4)| ((tff_raw>>8)&0x0F));
    tx_buf[7] = tff_raw &0xFFU;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_posvel_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len, uint16_t *out_can_id)
{
    if((p_motor == NULL) || (tx_buf == NULL) || (out_can_id == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf,0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    dm_j8009p2ec_float_to_bytes(p_motor->pos_des_rad, tx_buf);
    dm_j8009p2ec_float_to_bytes(p_motor->vel_lim_rad_s, tx_buf+4);
    *out_can_id = p_motor->can_id + DM_J8009P2EC_OFFSET_POSVEL;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_vel_ctrl_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len, uint16_t *out_can_id)
{
    if((p_motor == NULL) || (tx_buf == NULL) || (out_can_id == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf,0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    dm_j8009p2ec_float_to_bytes(p_motor->vel_lim_rad_s, tx_buf);
    *out_can_id = p_motor->can_id + DM_J8009P2EC_OFFSET_VEL;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_disable_frame(uint8_t *tx_buf, uint8_t tx_len)
{
    if(tx_buf == NULL)
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    for(int i=0;i<7;i++) tx_buf[i]=DM_J8009P2EC_DISABLE_DATA0;
    tx_buf[7]=DM_J8009P2EC_DISABLE_DATA7;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_enable_frame(uint8_t *tx_buf, uint8_t tx_len)
{
    if(tx_buf == NULL)
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    for(int i=0;i<7;i++) tx_buf[i]=DM_J8009P2EC_ENABLE_DATA0;
    tx_buf[7]=DM_J8009P2EC_ENABLE_DATA7;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_save_zero_frame(uint8_t *tx_buf, uint8_t tx_len)
{
    if(tx_buf == NULL)
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    for(int i=0;i<7;i++) tx_buf[i]=0xFFU;
    tx_buf[7]=DM_J8009P2EC_SAVE_ZERO_DATA7;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_clear_err_frame(uint8_t *tx_buf, uint8_t tx_len)
{
    if(tx_buf == NULL)
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    for(int i=0;i<7;i++) tx_buf[i]=0xFFU;
    tx_buf[7]=DM_J8009P2EC_CLR_ERR_DATA7;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_read_reg_frame(const DM_J8009P2EC_t *p_motor, uint16_t reg_addr, uint8_t *tx_buf, uint8_t tx_len)
{
    if((p_motor == NULL) || (tx_buf == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf,0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    tx_buf[0] = p_motor->can_id &0xFFU;
    tx_buf[1] = (p_motor->can_id>>8)&0xFFU;
    tx_buf[2] = DM_J8009P2EC_READ_REG_CMD;
    tx_buf[3] = reg_addr &0xFFU;
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_write_reg_float_frame(const DM_J8009P2EC_t *p_motor, uint16_t reg_addr, float val, uint8_t *tx_buf, uint8_t tx_len)
{
    if((p_motor == NULL) || (tx_buf == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf,0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    tx_buf[0] = p_motor->can_id &0xFFU;
    tx_buf[1] = (p_motor->can_id>>8)&0xFFU;
    tx_buf[2] = DM_J8009P2EC_WRITE_REG_CMD;
    tx_buf[3] = reg_addr &0xFFU;
    dm_j8009p2ec_float_to_bytes(val, tx_buf+4);
    return DM_J8009P2EC_OK;
}

DM_J8009P2EC_Err_t dm_j8009p2ec_build_store_param_frame(const DM_J8009P2EC_t *p_motor, uint8_t *tx_buf, uint8_t tx_len)
{
    if((p_motor == NULL) || (tx_buf == NULL))
    {
        return DM_J8009P2EC_ERR_NULLPTR;
    }
    if(tx_len < DM_J8009P2EC_CAN_FRAME_BUF_SIZE)
    {
        return DM_J8009P2EC_ERR_BUF_LEN;
    }
    memset(tx_buf,0, DM_J8009P2EC_CAN_FRAME_BUF_SIZE);
    tx_buf[0] = p_motor->can_id &0xFFU;
    tx_buf[1] = (p_motor->can_id>>8)&0xFFU;
    tx_buf[2] = DM_J8009P2EC_SAVE_FLASH_CMD;
    tx_buf[3] = 0x01U;
    return DM_J8009P2EC_OK;
}
