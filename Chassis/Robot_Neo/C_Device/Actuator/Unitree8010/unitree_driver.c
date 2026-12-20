/**
 * @file    unitree_driver.c
 * @brief   宇树 GO-M8010-6 轮毂电机驱动逻辑实现（C_Device 被动库）
 * @note    ctrl_mode 组帧选择、两轮顺序收发、在线判据、减速比换算逐行对齐
 *          参考版 Unitree_Driver_Task.c；同步与串口改用 OSAL / BSP / RS485 驱动，
 *          速度卡尔曼滤波收口于 robot_hal_wheel_motor 的 Port_Update。
 */
#include <stddef.h>
#include <string.h>

#include "bsp_uart.h"
#include "bsp_gpio.h"
#include "osal_critical.h"
#include "osal_mutex.h"
#include "osal_semaphore.h"
#include "rs485_driver.h"
#include "unitree_8010.h"
#include "robot_hal_wheel_motor.h"
#include "unitree_driver.h"

#define UNITREE_UART_CH             (BSP_UART_CH_4)   /* USART3 */
#define UNITREE_REDUCTION_RATIO     (6.33f)

static osal_mutex_t     s_rs485_mutex;
static osal_semaphore_t s_tx_sem;
static osal_semaphore_t s_rx_sem;
static rs485_bus_t      s_rs485_bus;

static Unitree_8010_t s_motor[ROBOT_WHEEL_NUM];
/* USART3(经 RS485 驱动 Unitree 轮毂电机) 独立静态 DMA 收/发缓冲，
 * 位于 .ramD1_mem(RAM_D1, DMA 可访问)，与其他串口设备缓冲区互不共享 */
static uint8_t s_tx_buf[UNITREE_8010_TX_FRAME_SIZE] BSP_UART_DMA_BUFFER;
static uint8_t s_rx_buf[UNITREE_8010_RX_FRAME_SIZE] BSP_UART_DMA_BUFFER;

static uint8_t s_os_status[ROBOT_WHEEL_NUM];
static uint8_t s_initialized;

/*==================== RS485 方向控制 ====================*/
static void unitree_set_tx_mode(void)
{
    (void)Bsp_Gpio_Write(BSP_GPIO_ID_DO, BSP_GPIO_LEVEL_HIGH);
}

static void unitree_set_rx_mode(void)
{
    (void)Bsp_Gpio_Write(BSP_GPIO_ID_DO, BSP_GPIO_LEVEL_LOW);
}

/*==================== BSP UART 回调 -> RS485 ISR 分发 ====================*/
static void unitree_uart_callback(bsp_uart_ch_e channel,
                                  bsp_uart_event_e event,
                                  bsp_status_e status,
                                  void *user_ctx)
{
    uint16_t remaining, data_len;

    (void)status;
    (void)user_ctx;
    if ((channel != UNITREE_UART_CH) || (s_initialized == 0u)) { return; }

    if (event == BSP_UART_EVENT_TX_CPLT) {
        Rs485_OnTxComplete(&s_rs485_bus);
    } else if (event == BSP_UART_EVENT_RX_CPLT) {
        data_len = 0u;
        if ((Bsp_Uart_GetRxCounter(channel, &remaining) == BSP_OK) &&
            (s_rs485_bus.rx_buffer_size > remaining)) {
            data_len = (uint16_t)(s_rs485_bus.rx_buffer_size - remaining);
        }
        Rs485_OnRxIdle(&s_rs485_bus, data_len);
    } else if (event == BSP_UART_EVENT_ERROR) {
        Rs485_OnError(&s_rs485_bus);
    }
}

/*==================== 组帧（按 ctrl_mode 选择） ====================*/
static Unitree_8010_Err_t unitree_build_frame_by_mode(const Unitree_8010_t *p_motor,
                                                       uint8_t *tx_buf,
                                                       uint16_t tx_buf_size)
{
    if (p_motor->ctrl_mode == UNITREE_8010_MODE_FOC) {
        return unitree_8010_build_foc_ctrl_frame(p_motor, tx_buf, tx_buf_size);
    }
    return unitree_8010_build_lock_frame(p_motor, tx_buf, tx_buf_size);
}

/*==================== 生命周期（被动，不建任务） ====================*/
uint8_t Unitree_Driver_Init(void)
{
    if (s_initialized != 0u) { return 0u; }

    if (Osal_Semaphore_Create(0u, 1u, &s_tx_sem) != OSAL_OK) { return 2u; }
    if (Osal_Semaphore_Create(0u, 1u, &s_rx_sem) != OSAL_OK) {
        (void)Osal_Semaphore_Delete(s_tx_sem);
        s_tx_sem = NULL;
        return 3u;
    }
    if (Osal_Mutex_Create(&s_rs485_mutex) != OSAL_OK) {
        (void)Osal_Semaphore_Delete(s_rx_sem);
        (void)Osal_Semaphore_Delete(s_tx_sem);
        s_rx_sem = NULL;
        s_tx_sem = NULL;
        return 4u;
    }

    (void)Bsp_Gpio_Init();
    (void)unitree_8010_motor_init(&s_motor[ROBOT_WHEEL_RIGHT], 1u);
    (void)unitree_8010_motor_init(&s_motor[ROBOT_WHEEL_LEFT], 2u);

    if (Rs485_Init(&s_rs485_bus, UNITREE_UART_CH, s_rs485_mutex,
                   s_tx_sem, s_rx_sem,
                   unitree_set_tx_mode, unitree_set_rx_mode) != RS485_OK) {
        (void)Osal_Mutex_Delete(s_rs485_mutex);
        (void)Osal_Semaphore_Delete(s_rx_sem);
        (void)Osal_Semaphore_Delete(s_tx_sem);
        s_rs485_mutex = NULL;
        s_rx_sem = NULL;
        s_tx_sem = NULL;
        return 5u;
    }

    (void)Bsp_Uart_RegisterCallback(UNITREE_UART_CH, BSP_UART_EVENT_TX_CPLT,
                                    unitree_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(UNITREE_UART_CH, BSP_UART_EVENT_RX_CPLT,
                                    unitree_uart_callback, NULL);
    (void)Bsp_Uart_RegisterCallback(UNITREE_UART_CH, BSP_UART_EVENT_ERROR,
                                    unitree_uart_callback, NULL);
    /* 上电残留标志清理（等价于参考版读 RDR + 清错误标志） */
    (void)Bsp_Uart_ClearErrorFlags(UNITREE_UART_CH);
    (void)Bsp_Uart_ClearIdleFlag(UNITREE_UART_CH);

    memset(s_os_status, 0, sizeof(s_os_status));
    Robot_HAL_WheelMotor_Reset();
    s_initialized = 1u;
    return 0u;
}

uint8_t Unitree_Driver_IsReady(void)
{
    return s_initialized;
}

/*==================== 一轮控制 ====================*/
void Unitree_Driver_PollOnce(void)
{
    robot_wheel_cmd_t cmd;
    robot_wheel_raw_fb_t fb[ROBOT_WHEEL_NUM];
    uint16_t rx_len;
    uint8_t i;

    if (s_initialized == 0u) { return; }

    /* HAL 指令（输出轴口径）-> Unitree 控制缓存（电机轴口径，乘减速比） */
    for (i = 0u; i < (uint8_t)ROBOT_WHEEL_NUM; i++) {
        osal_critical_state_t state;

        Robot_HAL_WheelMotor_Port_GetCmd(i, &cmd);
        state = Osal_Critical_Enter();
        s_motor[i].tau_des  = cmd.tau_des_nm / UNITREE_REDUCTION_RATIO;
        s_motor[i].spd_des  = cmd.spd_des_rad_s * UNITREE_REDUCTION_RATIO;
        s_motor[i].pos_des  = cmd.pos_des_rad * UNITREE_REDUCTION_RATIO;
        s_motor[i].k_pos    = cmd.k_pos;
        s_motor[i].k_spd    = cmd.k_spd;
        s_motor[i].ctrl_mode = cmd.ctrl_mode;
        Osal_Critical_Exit(state);
    }

    for (i = 0u; i < (uint8_t)ROBOT_WHEEL_NUM; i++) {
        osal_critical_state_t state;

        (void)unitree_build_frame_by_mode(&s_motor[i], s_tx_buf, sizeof(s_tx_buf));
        rx_len = 0u;
        s_os_status[i] = (uint8_t)Rs485_SendAndReceive(
            &s_rs485_bus,
            s_tx_buf, (uint16_t)UNITREE_8010_TX_FRAME_SIZE,
            s_rx_buf, (uint16_t)sizeof(s_rx_buf),
            &rx_len, RS485_RX_TIMEOUT_MS);

        if ((s_os_status[i] == RS485_OK) &&
            (rx_len >= (uint16_t)UNITREE_8010_RX_FRAME_SIZE)) {
            state = Osal_Critical_Enter();
            (void)unitree_8010_parse_feedback_frame(&s_motor[i], s_rx_buf, rx_len);
            Osal_Critical_Exit(state);
        }
    }

    /* 反馈（电机轴口径）-> HAL raw_fb（输出轴口径，除减速比） */
    for (i = 0u; i < (uint8_t)ROBOT_WHEEL_NUM; i++) {
        osal_critical_state_t state = Osal_Critical_Enter();

        fb[i].pos_rad    = s_motor[i].fbk_pos / UNITREE_REDUCTION_RATIO;
        fb[i].vel_rad_s  = s_motor[i].fbk_speed / UNITREE_REDUCTION_RATIO;
        fb[i].torque_nm  = s_motor[i].fbk_torque * UNITREE_REDUCTION_RATIO;
        fb[i].temp_c     = (float)s_motor[i].fbk_temp;
        fb[i].foot_force = s_motor[i].fbk_foot_force;
        fb[i].err_code   = s_motor[i].fbk_err;
        fb[i].online     = (uint8_t)((s_os_status[i] == RS485_OK) ? 1u : 0u);
        Osal_Critical_Exit(state);
    }
    Robot_HAL_WheelMotor_Port_Update(fb, (float)UNITREE_TASK_PERIOD_MS / 1000.0f);
}

void Unitree_Driver_GetOsStatus(uint8_t out_status[2])
{
    if (out_status == NULL) { return; }
    memcpy(out_status, s_os_status, sizeof(s_os_status));
}
