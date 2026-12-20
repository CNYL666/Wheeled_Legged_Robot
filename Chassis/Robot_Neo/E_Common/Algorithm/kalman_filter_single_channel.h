/**
  * @file    KalmanFilter_SingleChannel.h
  * @brief   单通道标量卡尔曼滤波器（多实例 + 动态采样频率）
  *--------------------------------------------------------------------------
  * 数学模型：随机游走（Random Walk）模型——适合"信号本身近似恒定、只有测量噪声"
  *           的场景（如电机速度反馈、传感器单通道值等）。
  *
  *           预测步：x_pred = x(k-1)     （假设信号不变）
  *                    P_pred = P(k-1) + Q * dt   （过程噪声随时间增长 Q·dt）
  *           更新步：K = P_pred / (P_pred + R)  （卡尔曼增益）
  *                    x(k) = x_pred + K * (z - x_pred)   （测量 z 融合）
  *                    P(k) = (1 - K) * P_pred
  *
  *           Q（过程噪声功率密度，连续值）：越大→滤波器越相信测量 z（响应快但抖）；
  *                                         越小→滤波器越相信历史 x_hat（平滑但滞后）。
  *           R（测量噪声方差）：越大→测量越不可信→K 越小→越平滑；
  *                             越小→测量越可信→K 越大→响应越快。
  *
  *           dt（采样间隔，秒）：每次 Update 调用时传入，支持变周期任务复用同一套 KF。
  *
  * 使用示例（200Hz 电机速度滤波，dt=5ms）：
  *   KalmanFilter_SingleChannel_t kf_right;
  *   KalmanFilter_Single_Init(&kf_right, 0.0f, 5.0f, 0.0005f, 0.3f);
  *   // 每周期：
  *   float v_filtered = KalmanFilter_Single_Update(&kf_right, vel_rad_s, 0.005f);
  *--------------------------------------------------------------------------
  * 命名约束：结构体 typedef 改为 KalmanFilter_SingleChannel_t （原 _SingleChannel 作别名）
  *          避免与同名函数 KalmanFilter_Single_Init / KalmanFilter_Single_Update 混淆。
  */
#ifndef __KALMAN_FILTER_SINGLE_CHANNEL_H
#define __KALMAN_FILTER_SINGLE_CHANNEL_H

#include <stdint.h>
#include <stddef.h>   /* NULL */

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 单通道卡尔曼滤波器实例——每实例独立维护状态（多任务/多通道各建一个）
  */
typedef struct {
    float x_hat;    /*!< 状态估计值（滤波输出） */
    float P;        /*!< 估计误差协方差（状态的不确定性，越大=越不确定） */
    float Q;        /*!< 过程噪声功率密度（连续值，单位：状态量²/秒） */
    float R;        /*!< 测量噪声方差（固定值，单位：测量量²） */
} KalmanFilter_SingleChannel_t;

/* 向后兼容别名（旧代码若用 `KalmanFilter_SingleChannel` 作结构体类型名） */
typedef KalmanFilter_SingleChannel_t KalmanFilter_SingleChannel;

/**
  * @brief 初始化单通道卡尔曼滤波器实例
  * @param  kf      实例指针（NULL 直接返回）
  * @param  init_x  初始状态估计值（一般填 0 或首次测量值）
  * @param  init_P  初始估计误差协方差（一般填 1.0~10.0 表示"完全不确定"；收敛后会自动降到 R 量级）
  * @param  Q       过程噪声功率密度（越大响应越快但抖，典型值 0.0001~0.01）
  * @param  R       测量噪声方差（越大越平滑但滞后，典型值 0.01~1.0）
  * @note   本函数不记录采样间隔——dt 在每次 KalmanFilter_Single_Update 时传入，
  *         故支持变周期任务复用。固定周期场景（如电机任务 5ms）直接在 Update 调用点
  *         填死 dt 即可。
  */
void KalmanFilter_Single_Init(KalmanFilter_SingleChannel_t *kf,
                              float init_x, float init_P, float Q, float R);

/**
  * @brief 执行一次滤波：读取测量值 z，推进 dt 秒，返回更新后的 x_hat
  * @param  kf        实例指针（NULL 直接返回 z_measure 原样，不修改任何值）
  * @param  z_measure 本次测量值（含噪声的原始读数）
  * @param  dt_s      距上次 Update 的时间间隔（秒）；<=0 时自动用 1ms 兜底
  * @retval 滤波后的估计值（= kf->x_hat）
  * @note   Q 是连续过程噪声功率密度，每次预测步 P_pred = P + Q * dt_s；
  *         变周期调用 dt_s 传真实间隔即可。
  */
float KalmanFilter_Single_Update(KalmanFilter_SingleChannel_t *kf,
                                 float z_measure, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* __KALMAN_FILTER_SINGLE_CHANNEL_H */
