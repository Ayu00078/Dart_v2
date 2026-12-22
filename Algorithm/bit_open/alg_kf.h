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

    /*
     * 离散线性 Kalman 滤波器的完整运行状态。状态向量、观测向量和控制向量
     * 的长度分别为 xhatSize、zSize、uSize；固定数组容量对应 6/3/1，
     * 适配当前嵌入式调用，不需要在滤波循环中动态分配内存。
     */
    typedef struct kf_t
    {
        /* 当前嵌入式 QEKF 和弹道滤波最多使用 6 个状态、3 个观测。
         * 工作数组直接随滤波器对象保存，避免启动时小容量堆空间承受大量分配。 */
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

        Matrix xhat;      // 后验状态估计 x(k|k)，已融合当前观测。
        Matrix xhatminus; // 先验状态估计 x(k|k-1)，由上一状态预测得到。
        Matrix u;         // 外部控制输入 u(k)，无控制量时不使用。
        Matrix z;         // 当前观测 z(k)，KF_Watch 从 MeasureVector 复制到此处。
        Matrix P;         // 后验误差协方差，表示当前状态估计的不确定度。
        Matrix Pminus;    // 先验误差协方差，表示融合观测前的预测不确定度。
        Matrix F, FT;     // 状态转移矩阵 F 及其转置 Fᵀ。
        Matrix B;         // 控制输入矩阵，将 u(k) 映射到状态变化量。
        Matrix H, HT;     // 观测矩阵 H 及其转置 Hᵀ。
        Matrix Q;         // 过程噪声协方差，描述状态模型的不确定度。
        Matrix R;         // 观测噪声协方差，描述传感器观测的不确定度。
        Matrix K;         // Kalman 增益，决定观测对先验估计的修正程度。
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

    /* 执行完整一轮：预测状态/协方差、计算增益、修正状态/协方差。 */
    void KF_Update(KF_DataTypeDef *kf);
    void KF_xhatminus_Update(KF_DataTypeDef *kf);
    void KF_Pminus_Update(KF_DataTypeDef *kf);
    void KF_K_Update(KF_DataTypeDef *kf);
    void KF_xhat_Update(KF_DataTypeDef *kf);
    void KF_P_Update(KF_DataTypeDef *kf);

    /* 创建固定容量工作区的矩阵视图；尺寸超出容量时返回 0。 */
    uint8_t KF_Init(KF_DataTypeDef *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);
    /* 快照观测/控制输入，并清空 MeasureVector，避免重复消费同一观测。 */
    void KF_Watch(KF_DataTypeDef *kf);

#ifdef __cplusplus
}
#endif

#endif
