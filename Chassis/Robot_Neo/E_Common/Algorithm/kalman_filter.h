#ifndef ROBOT_NEO_E_COMMON_ALGORITHM_KALMAN_FILTER_H
#define ROBOT_NEO_E_COMMON_ALGORITHM_KALMAN_FILTER_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "matrix_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 矩阵类型与运算（替换原 CMSIS-DSP arm_mat_* 依赖） */
#define KF_Mat                  matrix_f32_t
#define KF_Matrix_Init          MatrixF32_Init
#define KF_Matrix_Add           MatrixF32_Add
#define KF_Matrix_Subtract      MatrixF32_Subtract
#define KF_Matrix_Multiply      MatrixF32_Multiply
#define KF_Matrix_Transpose     MatrixF32_Transpose
#define KF_Matrix_Inverse       MatrixF32_Inverse
#define KF_Alloc(bytes)         malloc((size_t)(bytes))

typedef struct kf_t
{
    float *FilteredValue;
    float *MeasuredVector;
    float *ControlVector;

    uint8_t xhatSize;
    uint8_t uSize;
    uint8_t zSize;

    uint8_t UseAutoAdjustment;
    uint8_t MeasurementValidNum;

    uint8_t *MeasurementMap;      //  how measurement relates to the state
    float *MeasurementDegree;     //  elements of each measurement in H
    float *MatR_DiagonalElements; //  variance for each measurement
    float *StateMinVariance;      //  suppress filter excessive convergence
    uint8_t *temp;

    uint8_t SkipEq1, SkipEq2, SkipEq3, SkipEq4, SkipEq5;

    /* 矩阵实例：行数、列数、数据指针（类型定义见 matrix_math.h） */
    KF_Mat xhat;      // x(k|k)
    KF_Mat xhatminus; // x(k|k-1)
    KF_Mat u;         // control vector u
    KF_Mat z;         // measurement vector z
    KF_Mat P;         // covariance matrix P(k|k)
    KF_Mat Pminus;    // covariance matrix P(k|k-1)
    KF_Mat F, FT, temp_F;     // state transition matrix F FT
    KF_Mat B;         // control matrix B
    KF_Mat H, HT;     // measurement matrix H
    KF_Mat Q;         // process noise covariance matrix Q
    KF_Mat R;         // measurement noise covariance matrix R
    KF_Mat K;         // kalman gain K
    KF_Mat S, temp_matrix, temp_matrix1, temp_vector, temp_vector1;

    int8_t MatStatus;

    void (*User_Func0_f)(struct kf_t *kf);
    void (*User_Func1_f)(struct kf_t *kf);
    void (*User_Func2_f)(struct kf_t *kf);
    void (*User_Func3_f)(struct kf_t *kf);
    void (*User_Func4_f)(struct kf_t *kf);
    void (*User_Func5_f)(struct kf_t *kf);
    void (*User_Func6_f)(struct kf_t *kf);
    
    float *xhat_data, *xhatminus_data;
    float *u_data;
    float *z_data;
    float *P_data, *Pminus_data;
    float *F_data, *FT_data,*temp_F_data;
    float *B_data;
    float *H_data, *HT_data;
    float *Q_data;
    float *R_data;
    float *K_data;
    float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;
} KalmanFilter_t;

void Kalman_Filter_Init(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);
void Kalman_Filter_Measure(KalmanFilter_t *kf);
void Kalman_Filter_xhatMinusUpdate(KalmanFilter_t *kf);
void Kalman_Filter_PminusUpdate(KalmanFilter_t *kf);
void Kalman_Filter_SetK(KalmanFilter_t *kf);
void Kalman_Filter_xhatUpdate(KalmanFilter_t *kf);
void Kalman_Filter_P_Update(KalmanFilter_t *kf);
float *Kalman_Filter_Update(KalmanFilter_t *kf);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_E_COMMON_ALGORITHM_KALMAN_FILTER_H */

