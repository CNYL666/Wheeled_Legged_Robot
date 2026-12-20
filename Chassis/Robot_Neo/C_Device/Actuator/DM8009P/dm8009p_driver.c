/**
 * @file    dm8009p_driver.c
 * @brief   DM-J8009P-2EC 髋电机驱动逻辑实现（C_Device 被动库）
 * @note    使能巡检、错误缓存、MIT 请求-应答逐行对齐参考版
 *          DM8009p_Driver_Task.c；CAN 改用 CanRouter，临界区改用 OSAL，
 *          HAL 对接改用 robot_hal_hip_motor API。
 */
#include <stddef.h>
#include <string.h>

#include "osal_critical.h"
#include "dm8009p.h"
#include "can_router.h"
#include "can2_router.h"
#include "robot_hal_hip_motor.h"
#include "dm8009p_driver.h"

#define DM8009_ENABLE_RX_TIMEOUT_MS  (100u)
#define DM8009_CTRL_RX_TIMEOUT_MS    (2u)
#define DM8009_RX_QUEUE_DEPTH        (4u)

/* 电机实例（[FR, FL, RL, RR]） */
static DM_J8009P2EC_t s_dm_motor[ROBOT_HIP_NUM];
static can_router_consumer_t s_dm_consumer[ROBOT_HIP_NUM];
static uint8_t s_tx_buf[DM_J8009P2EC_CAN_FRAME_BUF_SIZE];
static uint8_t s_rx_buf[DM_J8009P2EC_CAN_FRAME_BUF_SIZE];

static const uint16_t s_dm_can_id[ROBOT_HIP_NUM]    = { 0x01u, 0x02u, 0x03u, 0x04u };
static const uint16_t s_dm_master_id[ROBOT_HIP_NUM] = { 0x11u, 0x22u, 0x33u, 0x44u };

/* 错误类型缓存 */
static uint8_t  s_err_last[ROBOT_HIP_NUM];
static uint16_t s_err_seen_mask[ROBOT_HIP_NUM];
static uint16_t s_err_count[ROBOT_HIP_NUM][16];

static uint8_t s_initialized;

/*==================== 单电机 MIT 请求-应答 ====================*/
static can_router_status_e dm8009p_mit_ctrl_one(uint8_t idx, robot_hip_cmd_t *cmd_out)
{
    DM_J8009P2EC_t *motor = &s_dm_motor[idx];
    osal_critical_state_t state;
    can_router_status_e ret;

    /* HAL 指令（含机械限位夹取）-> MIT 缓存 */
    Robot_HAL_HipMotor_Port_GetCmd(idx, cmd_out);
    state = Osal_Critical_Enter();
    motor->mit_p_des = cmd_out->p_des_rad;
    motor->mit_v_des = cmd_out->v_des_rad_s;
    motor->mit_kp    = cmd_out->kp;
    motor->mit_kd    = cmd_out->kd;
    motor->mit_t_ff  = cmd_out->t_ff_nm;
    Osal_Critical_Exit(state);

    (void)dm_j8009p2ec_build_mit_ctrl_frame(motor, s_tx_buf, sizeof(s_tx_buf));

    ret = CanRouter_SendReceive(&s_dm_consumer[idx], CAN_ROUTER_ID_DEFAULT,
                                s_tx_buf, (uint16_t)sizeof(s_tx_buf),
                                s_rx_buf, (uint16_t)sizeof(s_rx_buf),
                                DM8009_CTRL_RX_TIMEOUT_MS);
    if (ret == CAN_ROUTER_OK) {
        state = Osal_Critical_Enter();
        (void)dm_j8009p2ec_parse_feedback_frame(motor, s_rx_buf,
                                                (uint8_t)sizeof(s_rx_buf));
        Osal_Critical_Exit(state);
    }
    return ret;
}

static void dm8009p_send_enable_one(uint8_t idx)
{
    osal_critical_state_t state;

    (void)dm_j8009p2ec_build_enable_frame(s_tx_buf, sizeof(s_tx_buf));
    if (CanRouter_SendReceive(&s_dm_consumer[idx], CAN_ROUTER_ID_DEFAULT,
                              s_tx_buf, (uint16_t)sizeof(s_tx_buf),
                              s_rx_buf, (uint16_t)sizeof(s_rx_buf),
                              DM8009_CTRL_RX_TIMEOUT_MS) == CAN_ROUTER_OK) {
        state = Osal_Critical_Enter();
        (void)dm_j8009p2ec_parse_feedback_frame(&s_dm_motor[idx], s_rx_buf,
                                                (uint8_t)sizeof(s_rx_buf));
        Osal_Critical_Exit(state);
    }
}

static void dm8009p_send_clear_err_one(uint8_t idx)
{
    (void)dm_j8009p2ec_build_clear_err_frame(s_tx_buf, sizeof(s_tx_buf));
    (void)CanRouter_SendReceive(&s_dm_consumer[idx], CAN_ROUTER_ID_DEFAULT,
                                s_tx_buf, (uint16_t)sizeof(s_tx_buf),
                                s_rx_buf, (uint16_t)sizeof(s_rx_buf),
                                DM8009_CTRL_RX_TIMEOUT_MS);
}

/*==================== 生命周期（被动，不建任务） ====================*/
uint8_t Dm8009p_Driver_Init(void)
{
    can_router_t *router;
    uint8_t i;

    if (s_initialized != 0u) { return 0u; }

    if (Can2Router_Init() != CAN_ROUTER_OK) { return 2u; }
    router = Can2Router_GetInstance();
    if (router == NULL) { return 2u; }

    for (i = 0u; i < (uint8_t)ROBOT_HIP_NUM; i++) {
        can_router_consumer_cfg_t cfg;

        (void)dm_j8009p2ec_motor_init(&s_dm_motor[i],
                                      s_dm_can_id[i], s_dm_master_id[i]);
        memset(&cfg, 0, sizeof(cfg));
        cfg.rx_id          = s_dm_master_id[i];
        cfg.rx_mask        = 0u;
        cfg.tx_id          = s_dm_can_id[i];
        cfg.rx_timeout_ms  = DM8009_ENABLE_RX_TIMEOUT_MS;
        cfg.rx_queue_depth = DM8009_RX_QUEUE_DEPTH;

        if (CanRouter_Consumer_Init(&s_dm_consumer[i], router, &cfg) != CAN_ROUTER_OK) {
            while (i > 0u) {
                i--;
                (void)CanRouter_Consumer_DeInit(&s_dm_consumer[i]);
            }
            return 3u;
        }
    }

    memset(s_err_last, 0, sizeof(s_err_last));
    memset(s_err_seen_mask, 0, sizeof(s_err_seen_mask));
    memset(s_err_count, 0, sizeof(s_err_count));
    Robot_HAL_HipMotor_Reset();
    s_initialized = 1u;
    return 0u;
}

uint8_t Dm8009p_Driver_IsReady(void)
{
    return s_initialized;
}

/*==================== 一轮控制 ====================*/
void Dm8009p_Driver_PollOnce(void)
{
    can_router_status_e rx_ok[ROBOT_HIP_NUM];
    robot_hip_cmd_t cmd;
    robot_hip_raw_fb_t fb[ROBOT_HIP_NUM];
    uint8_t i;

    if (s_initialized == 0u) { return; }

    /* 四电机顺序 MIT 请求-应答 */
    for (i = 0u; i < (uint8_t)ROBOT_HIP_NUM; i++) {
        rx_ok[i] = dm8009p_mit_ctrl_one(i, &cmd);
    }

    /* 使能巡检：失能 / 通讯丢失 / 未定义错误码自动恢复 */
    for (i = 0u; i < (uint8_t)ROBOT_HIP_NUM; i++) {
        uint8_t err_code;

        if (rx_ok[i] != CAN_ROUTER_OK) { continue; }

        err_code = (uint8_t)(s_dm_motor[i].err_code & 0x0Fu);
        if (err_code != (uint8_t)DM_J8009P2EC_ERRCODE_ENABLE) {
            s_err_last[i] = err_code;
            s_err_seen_mask[i] |= (uint16_t)(1uL << err_code);
            if (s_err_count[i][err_code] != 0xFFFFu) {
                s_err_count[i][err_code]++;
            }
        }

        if (!dm_j8009p2ec_err_code_is_known(s_dm_motor[i].err_code)) {
            dm8009p_send_clear_err_one(i);
            dm8009p_send_enable_one(i);
        } else if (s_dm_motor[i].err_code == DM_J8009P2EC_ERRCODE_DISABLE) {
            dm8009p_send_enable_one(i);
        } else if (s_dm_motor[i].err_code == DM_J8009P2EC_ERRCODE_COMM_LOST) {
            dm8009p_send_clear_err_one(i);
            dm8009p_send_enable_one(i);
        }
    }

    /* 在线状态 + 反馈灌入 B 层 HAL */
    for (i = 0u; i < (uint8_t)ROBOT_HIP_NUM; i++) {
        osal_critical_state_t state = Osal_Critical_Enter();
        fb[i].pos_rad     = s_dm_motor[i].pos_out_rad;
        fb[i].vel_rad_s   = s_dm_motor[i].vel_rad_s;
        fb[i].torque_nm   = s_dm_motor[i].torque_nm;
        fb[i].temp_mos_c  = s_dm_motor[i].temp_mos;
        fb[i].temp_coil_c = s_dm_motor[i].temp_rotor;
        fb[i].err_code    = s_dm_motor[i].err_code;
        fb[i].online      = 0u;
        Osal_Critical_Exit(state);

        Robot_HAL_HipMotor_Port_SetRxOk(i, (rx_ok[i] == CAN_ROUTER_OK) ? 1u : 0u);
    }
    Robot_HAL_HipMotor_Port_Update(fb);
}

void Dm8009p_Driver_GetErrors(uint8_t last[DM8009P_JOINT_NUM],
                              uint16_t seen_mask[DM8009P_JOINT_NUM],
                              uint16_t count[DM8009P_JOINT_NUM][16])
{
    if (last != NULL)     { memcpy(last, s_err_last, sizeof(s_err_last)); }
    if (seen_mask != NULL) { memcpy(seen_mask, s_err_seen_mask, sizeof(s_err_seen_mask)); }
    if (count != NULL)    { memcpy(count, s_err_count, sizeof(s_err_count)); }
}
