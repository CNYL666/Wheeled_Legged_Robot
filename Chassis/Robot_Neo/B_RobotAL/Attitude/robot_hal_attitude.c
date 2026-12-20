/**
 * @file    robot_hal_attitude.c
 * @brief   底盘姿态 HAL 实现：Mahony 解算 + 运动加速度 + 底盘方向映射
 * @note    移植自 Robot_IMU/INS_Driver_Task.c 与 Robot_HAL_Attitude*.c；
 *          临界区统一使用 OSAL，快照通过 ReadModel 对外输出。
 */
#include "robot_hal_attitude.h"
#include "mahony_filter.h"
#include "imu_config.h"
#include "osal_critical.h"
#include <math.h>
#include <string.h>

/* ---------------- 私有状态 ---------------- */

typedef struct {
    mahony_filter_t mahony;
    float q[4];
    float gyro[3];
    float accel[3];
    float motion_accel_b[3];
    float motion_accel_n[3];
    float roll;
    float pitch;
    float yaw;
    float yaw_total_angle;
    float yaw_last;
    float yaw_round_count;
    float v_n;
    float x_n;
    float accel_lpf;
    uint32_t warmup_ticks;
    uint8_t ready;
} robot_attitude_ins_t;

static robot_attitude_ins_t s_ins;
static chassis_hal_attitude_data_t s_attitude;

/* ---------------- 坐标系变换（原 INS_Driver_Task.c） ---------------- */

static void Attitude_BodyToEarth(const float *vec_b, float *vec_e, const float *q)
{
    vec_e[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vec_b[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vec_b[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vec_b[2]);
    vec_e[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vec_b[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vec_b[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vec_b[2]);
    vec_e[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vec_b[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vec_b[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vec_b[2]);
}

static void Attitude_EarthToBody(const float *vec_e, float *vec_b, const float *q)
{
    vec_b[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vec_e[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vec_e[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vec_e[2]);
    vec_b[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vec_e[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vec_e[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vec_e[2]);
    vec_b[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vec_e[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vec_e[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vec_e[2]);
}

/* ---------------- 状态刷新 ---------------- */

static void Attitude_ResetInsState(void)
{
    memset(&s_ins, 0, sizeof(s_ins));
    s_ins.q[0] = 1.0f;
    s_ins.accel_lpf = IMU_ACCEL_LPF_TAU_S;
    mahony_init(&s_ins.mahony, IMU_MAHONY_KP, IMU_MAHONY_KI, IMU_MAHONY_DT_INIT_S);
}

void Robot_HAL_Attitude_Init(void)
{
    Robot_HAL_Attitude_Reset();
}

void Robot_HAL_Attitude_Reset(void)
{
    osal_critical_state_t state = Osal_Critical_Enter();

    Attitude_ResetInsState();
    memset(&s_attitude, 0, sizeof(s_attitude));
    Osal_Critical_Exit(state);
}

void Robot_HAL_Attitude_Update(const float *gyro, const float *accel, float dt_s)
{
    static const float gravity[3] = { 0.0f, 0.0f, IMU_GRAVITY_M_S2 };
    Axis3f gyro_axis;
    Axis3f accel_axis;
    float gravity_b[3];
    float dt;
    uint8_t i;
    osal_critical_state_t state;

    if ((gyro == NULL) || (accel == NULL)) {
        return;
    }
    dt = (dt_s > 0.0f) ? dt_s : IMU_DT_DEFAULT_S;

    state = Osal_Critical_Enter();

    for (i = 0u; i < 3u; i++) {
        s_ins.gyro[i] = gyro[i];
        s_ins.accel[i] = accel[i];
    }
    gyro_axis.x = gyro[0];
    gyro_axis.y = gyro[1];
    gyro_axis.z = gyro[2];
    accel_axis.x = accel[0];
    accel_axis.y = accel[1];
    accel_axis.z = accel[2];

    s_ins.mahony.dt = dt;
    mahony_input(&s_ins.mahony, gyro_axis, accel_axis);
    mahony_update(&s_ins.mahony);
    mahony_output(&s_ins.mahony);
    RotationMatrix_update(&s_ins.mahony);

    s_ins.q[0] = s_ins.mahony.q0;
    s_ins.q[1] = s_ins.mahony.q1;
    s_ins.q[2] = s_ins.mahony.q2;
    s_ins.q[3] = s_ins.mahony.q3;

    Attitude_EarthToBody(gravity, gravity_b, s_ins.q);
    for (i = 0u; i < 3u; i++) {
        s_ins.motion_accel_b[i] =
            (s_ins.accel[i] - gravity_b[i]) * dt / (s_ins.accel_lpf + dt) +
            s_ins.motion_accel_b[i] * s_ins.accel_lpf / (s_ins.accel_lpf + dt);
    }
    Attitude_BodyToEarth(s_ins.motion_accel_b, s_ins.motion_accel_n, s_ins.q);

    if (fabsf(s_ins.motion_accel_n[0]) < IMU_MOTION_EPS_XY) {
        s_ins.motion_accel_n[0] = 0.0f;
    }
    if (fabsf(s_ins.motion_accel_n[1]) < IMU_MOTION_EPS_XY) {
        s_ins.motion_accel_n[1] = 0.0f;
    }
    if (fabsf(s_ins.motion_accel_n[2]) < IMU_MOTION_EPS_Z) {
        s_ins.motion_accel_n[2] = 0.0f;
    }

    if (s_ins.warmup_ticks < IMU_WARMUP_TICKS) {
        s_ins.warmup_ticks++;
    } else {
        s_ins.v_n += s_ins.motion_accel_n[1] * dt;
        s_ins.x_n += s_ins.v_n * dt;

        s_ins.roll = s_ins.mahony.roll;
        s_ins.pitch = s_ins.mahony.pitch;
        s_ins.yaw = s_ins.mahony.yaw;

        if (s_ins.yaw - s_ins.yaw_last > IMU_YAW_WRAP_THRESHOLD) {
            s_ins.yaw_round_count--;
        } else if (s_ins.yaw - s_ins.yaw_last < -IMU_YAW_WRAP_THRESHOLD) {
            s_ins.yaw_round_count++;
        }
        s_ins.yaw_total_angle = IMU_YAW_TOTAL_FACTOR * s_ins.yaw_round_count + s_ins.yaw;
        s_ins.yaw_last = s_ins.yaw;
        s_ins.ready = 1u;
    }

    /* 底盘方向映射：X 轴与 IMU 反向，Roll 取号；Y/Z 同向 */
    s_attitude.gyro_rad_s[CHASSIS_ATT_AXIS_X] = -s_ins.gyro[0];
    s_attitude.gyro_rad_s[CHASSIS_ATT_AXIS_Y] =  s_ins.gyro[1];
    s_attitude.gyro_rad_s[CHASSIS_ATT_AXIS_Z] =  s_ins.gyro[2];
    s_attitude.accel_m_s2[CHASSIS_ATT_AXIS_X] = -s_ins.accel[0];
    s_attitude.accel_m_s2[CHASSIS_ATT_AXIS_Y] =  s_ins.accel[1];
    s_attitude.accel_m_s2[CHASSIS_ATT_AXIS_Z] =  s_ins.accel[2];
    for (i = 0u; i < 3u; i++) {
        s_attitude.motion_accel_n[i] = s_ins.motion_accel_n[i];
        s_attitude.q[i + 1u] = s_ins.q[i + 1u];
    }
    s_attitude.q[0] = s_ins.q[0];
    s_attitude.roll_rad = -s_ins.roll;
    s_attitude.pitch_rad = s_ins.pitch;
    s_attitude.yaw_rad = s_ins.yaw;
    s_attitude.yaw_total_angle = s_ins.yaw_total_angle;
    s_attitude.v_n = s_ins.v_n;
    s_attitude.x_n = s_ins.x_n;
    s_attitude.online = s_ins.ready;

    Osal_Critical_Exit(state);
}

void Robot_HAL_Attitude_ReadModel(chassis_hal_attitude_data_t *out)
{
    osal_critical_state_t state;

    if (out == NULL) {
        return;
    }
    state = Osal_Critical_Enter();
    if (s_attitude.online != 0u) {
        *out = s_attitude;
    } else {
        memset(out, 0, sizeof(*out));
    }
    Osal_Critical_Exit(state);
}
