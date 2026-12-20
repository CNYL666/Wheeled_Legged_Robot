/**
 * @file    matrix_math.h
 * @brief   小型浮点矩阵运算（E_Common 纯算法，不依赖 RTOS / 外设 / CMSIS-DSP 库）
 * @note    原 Robot_IMU 使用 CMSIS-DSP 的 arm_mat_* 函数；此处以等价的紧凑实现替代，
 *          矩阵规模上限由 IMU_MATRIX_MAX_DIM 给出（QuaternionEKF 最大为 6x6）。
 */
#ifndef ROBOT_NEO_E_COMMON_ALGORITHM_MATRIX_MATH_H
#define ROBOT_NEO_E_COMMON_ALGORITHM_MATRIX_MATH_H

#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_MATRIX_MAX_DIM          (6u)

/** 行主序浮点矩阵：nRows x nCols，数据由调用方提供 */
typedef struct {
    uint16_t numRows;
    uint16_t numCols;
    float *pData;
} matrix_f32_t;

/** 成功返回 0，参数非法返回 -1，奇异矩阵返回 -2 */
static inline int8_t MatrixF32_Init(matrix_f32_t *mat,
                                    uint16_t rows,
                                    uint16_t cols,
                                    float *data)
{
    if ((mat == NULL) || (data == NULL) ||
        (rows == 0u) || (cols == 0u) ||
        (rows > IMU_MATRIX_MAX_DIM) || (cols > IMU_MATRIX_MAX_DIM)) {
        return -1;
    }
    mat->numRows = rows;
    mat->numCols = cols;
    mat->pData = data;
    return 0;
}

static inline int8_t MatrixF32_Add(const matrix_f32_t *a,
                                   const matrix_f32_t *b,
                                   matrix_f32_t *out)
{
    uint16_t i;

    if ((a == NULL) || (b == NULL) || (out == NULL) ||
        (a->pData == NULL) || (b->pData == NULL) || (out->pData == NULL) ||
        (a->numRows != b->numRows) || (a->numCols != b->numCols) ||
        (a->numRows != out->numRows) || (a->numCols != out->numCols)) {
        return -1;
    }
    for (i = 0u; i < (uint16_t)(a->numRows * a->numCols); i++) {
        out->pData[i] = a->pData[i] + b->pData[i];
    }
    return 0;
}

static inline int8_t MatrixF32_Subtract(const matrix_f32_t *a,
                                        const matrix_f32_t *b,
                                        matrix_f32_t *out)
{
    uint16_t i;

    if ((a == NULL) || (b == NULL) || (out == NULL) ||
        (a->pData == NULL) || (b->pData == NULL) || (out->pData == NULL) ||
        (a->numRows != b->numRows) || (a->numCols != b->numCols) ||
        (a->numRows != out->numRows) || (a->numCols != out->numCols)) {
        return -1;
    }
    for (i = 0u; i < (uint16_t)(a->numRows * a->numCols); i++) {
        out->pData[i] = a->pData[i] - b->pData[i];
    }
    return 0;
}

static inline int8_t MatrixF32_Multiply(const matrix_f32_t *a,
                                        const matrix_f32_t *b,
                                        matrix_f32_t *out)
{
    float tmp[(IMU_MATRIX_MAX_DIM * IMU_MATRIX_MAX_DIM)];
    float *dst;
    uint16_t i, j, k;
    uint16_t m, n, p;

    if ((a == NULL) || (b == NULL) || (out == NULL) ||
        (a->pData == NULL) || (b->pData == NULL) || (out->pData == NULL) ||
        (a->numCols != b->numRows) ||
        (a->numRows != out->numRows) || (b->numCols != out->numCols) ||
        (a->numRows > IMU_MATRIX_MAX_DIM) ||
        (a->numCols > IMU_MATRIX_MAX_DIM) ||
        (b->numCols > IMU_MATRIX_MAX_DIM)) {
        return -1;
    }

    m = a->numRows;
    n = a->numCols;
    p = b->numCols;
    /* 输出矩阵可能与输入共用缓冲，先写入临时区 */
    dst = ((out == a) || (out == b) || (out->pData == a->pData) ||
           (out->pData == b->pData)) ? tmp : out->pData;

    for (i = 0u; i < m; i++) {
        for (j = 0u; j < p; j++) {
            float sum = 0.0f;
            for (k = 0u; k < n; k++) {
                sum += a->pData[(uint16_t)(i * n + k)] *
                       b->pData[(uint16_t)(k * p + j)];
            }
            dst[(uint16_t)(i * p + j)] = sum;
        }
    }
    if (dst == tmp) {
        for (i = 0u; i < (uint16_t)(m * p); i++) {
            out->pData[i] = tmp[i];
        }
    }
    return 0;
}

static inline int8_t MatrixF32_Transpose(const matrix_f32_t *src,
                                         matrix_f32_t *out)
{
    float tmp[(IMU_MATRIX_MAX_DIM * IMU_MATRIX_MAX_DIM)];
    float *dst;
    uint16_t i, j;

    if ((src == NULL) || (out == NULL) ||
        (src->pData == NULL) || (out->pData == NULL) ||
        (src->numRows != out->numCols) || (src->numCols != out->numRows) ||
        (src->numRows > IMU_MATRIX_MAX_DIM) ||
        (src->numCols > IMU_MATRIX_MAX_DIM)) {
        return -1;
    }

    dst = ((out == src) || (out->pData == src->pData)) ? tmp : out->pData;
    for (i = 0u; i < src->numRows; i++) {
        for (j = 0u; j < src->numCols; j++) {
            dst[(uint16_t)(j * src->numRows + i)] =
                src->pData[(uint16_t)(i * src->numCols + j)];
        }
    }
    if (dst == tmp) {
        for (i = 0u; i < (uint16_t)(src->numRows * src->numCols); i++) {
            out->pData[i] = tmp[i];
        }
    }
    return 0;
}

/** Gauss-Jordan 消元（带主元选取），结果写入 out */
static inline int8_t MatrixF32_Inverse(const matrix_f32_t *src,
                                       matrix_f32_t *out)
{
    float aug[IMU_MATRIX_MAX_DIM][2u * IMU_MATRIX_MAX_DIM];
    uint16_t n, i, j, col, pivot, r;
    float max_val, val, factor;

    if ((src == NULL) || (out == NULL) ||
        (src->pData == NULL) || (out->pData == NULL) ||
        (src->numRows != src->numCols) ||
        (src->numRows != out->numRows) ||
        (src->numCols != out->numCols) ||
        (src->numRows == 0u) ||
        (src->numRows > IMU_MATRIX_MAX_DIM)) {
        return -1;
    }

    n = src->numRows;
    for (i = 0u; i < n; i++) {
        for (j = 0u; j < (uint16_t)(2u * n); j++) {
            aug[i][j] = 0.0f;
        }
        for (j = 0u; j < n; j++) {
            aug[i][j] = src->pData[(uint16_t)(i * n + j)];
        }
        aug[i][(uint16_t)(n + i)] = 1.0f;
    }

    for (col = 0u; col < n; col++) {
        pivot = col;
        max_val = fabsf(aug[col][col]);
        for (r = (uint16_t)(col + 1u); r < n; r++) {
            val = fabsf(aug[r][col]);
            if (val > max_val) {
                max_val = val;
                pivot = r;
            }
        }
        if (max_val < 1e-12f) {
            return -2;
        }
        if (pivot != col) {
            for (j = 0u; j < (uint16_t)(2u * n); j++) {
                val = aug[col][j];
                aug[col][j] = aug[pivot][j];
                aug[pivot][j] = val;
            }
        }

        val = aug[col][col];
        for (j = 0u; j < (uint16_t)(2u * n); j++) {
            aug[col][j] /= val;
        }
        for (r = 0u; r < n; r++) {
            if (r == col) {
                continue;
            }
            factor = aug[r][col];
            for (j = 0u; j < (uint16_t)(2u * n); j++) {
                aug[r][j] -= factor * aug[col][j];
            }
        }
    }

    for (i = 0u; i < n; i++) {
        for (j = 0u; j < n; j++) {
            out->pData[(uint16_t)(i * n + j)] = aug[i][(uint16_t)(n + j)];
        }
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NEO_E_COMMON_ALGORITHM_MATRIX_MATH_H */
