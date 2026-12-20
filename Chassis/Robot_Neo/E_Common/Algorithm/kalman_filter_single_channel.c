/**
  * @file    KalmanFilter_SingleChannel.c
  * @brief   单通道标量卡尔曼滤波器实现（Random Walk 模型，多实例，动态采样频率）
  *--------------------------------------------------------------------------
  * 数学（离散形式，每个采样周期 k）：
  *
  *   预测（时间更新）：
  *     x_pred(k) = x_hat(k-1)              —— 假设信号在一步内不变（随机游走）
  *     P_pred(k) = P(k-1) + Q * dt         —— 过程噪声 Q 随时间 dt 线性增长
  *                                            （Q 是连续噪声功率密度，量纲 [x²/s]）
  *
  *   更新（测量更新）：
  *     K(k)      = P_pred(k) / (P_pred(k) + R)    —— 卡尔曼增益
  *     x_hat(k)  = x_pred(k) + K(k) * (z(k) - x_pred(k))  —— 融合测量 z
  *     P(k)      = (1 - K(k)) * P_pred(k)          —— 协方差收缩
  *
  * 响应调参经验：
  *   想让滤波器"跟得快"——增大 Q（让 P_pred 变大 → K 变大 → 更信测量）
  *   想让滤波器"更平滑"——增大 R（让 K 变小 → 更信历史估计）
  *   Q/R 的比值决定稳态 K 的大小：K_ss ≈ √(Q·dt) / (√(Q·dt) + √R)（当 P 收敛后）
  *   一个实用调参起点：Q = 0.001 * R / dt（让 Q*dt 约为 R 的 0.1%），然后按需调整
  *
  *   例：电机速度滤波，R=0.3（rad/s）²（实测测量抖动方差），dt=0.005s（200Hz）
  *       → Q ≈ 0.001 * 0.3 / 0.005 = 0.06，但实际用户给的是 Q=0.0005
  *       → Q*dt = 2.5e-6，远小于 R=0.3 → 滤波器会非常平滑但滞后大
  *       → 建议实测调整；用户给的 Q=0.0005 是保守起点
  */

#include "kalman_filter_single_channel.h"

/* dt 安全下限（秒）：避免除零或极端 P_pred */
#define KF_DT_MIN_S   (1e-4f)   /* 0.1ms */

void KalmanFilter_Single_Init(KalmanFilter_SingleChannel_t *kf,
                              float init_x, float init_P, float Q, float R)
{
    if (kf == NULL)
    {
        return;
    }

    kf->x_hat = init_x;
    kf->P     = init_P;
    kf->Q     = Q;
    kf->R     = R;
}

float KalmanFilter_Single_Update(KalmanFilter_SingleChannel_t *kf,
                                 float z_measure, float dt_s)
{
    if (kf == NULL)
    {
        return z_measure;   /* 无实例则直接透传测量值 */
    }

    /* dt 安全兜底：<=0 或极端值用最小步长 */
    if (dt_s < KF_DT_MIN_S)
    {
        dt_s = KF_DT_MIN_S;
    }

    /* ========== 1. 预测步（时间更新） ========== */
    /* 状态预测：随机游走模型——假设信号不变 */
    const float x_pred = kf->x_hat;
    /* 协方差预测：P_pred = P(k-1) + Q * dt
     * Q 是连续过程噪声功率密度，离散化需乘 dt（dt 越大，过程噪声积累越多） */
    const float P_pred = kf->P + kf->Q * dt_s;

    /* ========== 2. 更新步（测量更新） ========== */
    /* 卡尔曼增益：K → 1 时完全信任测量；K → 0 时完全信任历史 */
    const float K = P_pred / (P_pred + kf->R);
    /* 融合测量得到新估计 */
    kf->x_hat = x_pred + K * (z_measure - x_pred);
    /* 协方差收缩：测量融合后不确定性降低 */
    kf->P = (1.0f - K) * P_pred;

    return kf->x_hat;
}
