/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Hatrix 3113624526@qq.com
 * @LastEditTime: 2024-02-12 14:39:38
 */

#ifndef ALG_KF_H
#define ALG_KF_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "math.h"
#include "lib_matrix.h"
#include "lib_math.h"
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

    typedef struct kf_t
    {
        /* Embedded QEKF and ballistic filters need at most 6 states and 3
         * measurements. Keep their working storage with the filter instead
         * of relying on the small startup heap for dozens of allocations. */
        float storage_filtered[6];
        float storage_measure[3];
        float storage_control[1];
        float storage_xhat[6];
        float storage_xhatminus[6];
        float storage_z[3];
        float storage_p[36];
        float storage_pminus[36];
        float storage_f[36];
        float storage_ft[36];
        float storage_b[6];
        float storage_h[18];
        float storage_ht[18];
        float storage_q[36];
        float storage_r[9];
        float storage_k[18];
        float storage_s[36];
        float storage_temp_matrix1[36];
        float storage_temp_matrix2[36];
        float storage_temp_vector1[6];
        float storage_temp_vector2[6];

        float *FilteredValue;
        float *MeasureVector;
        float *ControlVector;

        uint8_t xhatSize;
        uint8_t uSize;
        uint8_t zSize;

        int8_t MatStatus;
        uint8_t SkipEq1, SkipEq2, SkipEq3, SkipEq4, SkipEq5;

        Matrix xhat;      // x(k|k)
        Matrix xhatminus; // x(k|k-1)
        Matrix u;         // control vector u
        Matrix z;         // measurement vector z
        Matrix P;         // covariance matrix P(k|k)
        Matrix Pminus;    // covariance matrix P(k|k-1)
        Matrix F, FT;     // state transition matrix F FT
        Matrix B;         // control matrix B
        Matrix H, HT;     // measurement matrix H
        Matrix Q;         // process noise covariance matrix Q
        Matrix R;         // measurement noise covariance matrix R
        Matrix K;         // kalman gain  K
        Matrix S, temp_matrix1, temp_matrix2, temp_vector1, temp_vector2;

        float *xhat_data, *xhatminus_data;
        float *u_data;
        float *z_data;
        float *P_data, *Pminus_data;
        float *F_data, *FT_data;
        float *B_data;
        float *H_data, *HT_data;
        float *Q_data;
        float *R_data;
        float *K_data;
        float *S_data;
        float *temp_matrix_data1, *temp_matrix_data2, *temp_vector_data1, *temp_vector_data2;
    } KF_DataTypeDef;

    void KF_Update(KF_DataTypeDef *kf);
    void KF_xhatminus_Update(KF_DataTypeDef *kf);
    void KF_Pminus_Update(KF_DataTypeDef *kf);
    void KF_K_Update(KF_DataTypeDef *kf);
    void KF_xhat_Update(KF_DataTypeDef *kf);
    void KF_P_Update(KF_DataTypeDef *kf);

    uint8_t KF_Init(KF_DataTypeDef *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);
    void KF_Watch(KF_DataTypeDef *kf);

#ifdef __cplusplus
}
#endif

#endif
