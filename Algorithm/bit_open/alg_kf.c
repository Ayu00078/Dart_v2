/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-02-26 07:53:04
 */

#include "alg_kf.h"

/* 执行一轮离散 Kalman 滤波：先预测，再计算增益并融合当前观测。 */
void KF_Update(KF_DataTypeDef *kf)
{
    /* 先消费调用方刚写入的测量/控制量，再逐步执行标准 KF 五个方程。 */
    KF_Watch(kf);

    // 第一步：用状态转移矩阵 F（以及可选控制输入 B·u）预测状态。
    /* 状态预测：x⁻ = F x + B u（没有控制输入时省略 B u）。 */
    KF_xhatminus_Update(kf);

    // 第二步：传播预测误差协方差，并加入过程噪声 Q。
    /* 不确定度预测：P⁻ = F P Fᵀ + Q。 */
    KF_Pminus_Update(kf);

    // 第三步：结合预测协方差、观测矩阵 H 和观测噪声 R 计算增益 K。
    /* 创新协方差不可逆时，增益无法计算，本周期保持已有后验状态。 */
    KF_K_Update(kf);
    if (kf->MatStatus != 0)
    {
        return;
    }

    // 第四步：按观测残差修正预测状态，得到融合后的状态估计。
    KF_xhat_Update(kf);

    // 第五步：按本次观测降低状态不确定度，得到后验协方差。
    KF_P_Update(kf);

    memcpy(kf->FilteredValue, kf->xhat_data, sizeof(float) * kf->xhatSize);
}

/* 当前移植的滤波器观测矩阵最大为 3×3。逆矩阵工作区放在栈上，
 * 避免调用通用矩阵库中每次运算都会申请临时堆节点的高斯消元函数。 */
static uint8_t KF_InvertMeasurementMatrix(Matrix *out, const Matrix *in)
{
    /* 测量维数最多为 3；增广矩阵采用带列主元的 Gauss-Jordan 消元。 */
    double augmented[3][6] = {{0.0}};
    int n;
    int row;
    int col;
    int pivot_col;

    if (out == NULL || in == NULL || in->row <= 0 || in->row > 3 ||
        in->row != in->column || in->data == NULL || out->data == NULL)
    {
        return 0U;
    }

    n = in->row;
    for (row = 0; row < n; ++row)
    {
        for (col = 0; col < n; ++col)
        {
            augmented[row][col] = in->data[row * n + col];
        }
        augmented[row][n + row] = 1.0;
    }

    for (pivot_col = 0; pivot_col < n; ++pivot_col)
    {
        int pivot_row = pivot_col;
        double pivot_abs = fabs(augmented[pivot_row][pivot_col]);
        for (row = pivot_col + 1; row < n; ++row)
        {
            double candidate = fabs(augmented[row][pivot_col]);
            if (candidate > pivot_abs)
            {
                pivot_abs = candidate;
                pivot_row = row;
            }
        }
        /* 主元过小意味着矩阵奇异或病态，拒绝产生不可信的逆矩阵。 */
        if (!isfinite(pivot_abs) || pivot_abs <= 1.0e-12)
        {
            return 0U;
        }
        if (pivot_row != pivot_col)
        {
            for (col = 0; col < 2 * n; ++col)
            {
                double temp = augmented[pivot_col][col];
                augmented[pivot_col][col] = augmented[pivot_row][col];
                augmented[pivot_row][col] = temp;
            }
        }

        {
            double reciprocal = 1.0 / augmented[pivot_col][pivot_col];
            for (col = 0; col < 2 * n; ++col)
            {
                augmented[pivot_col][col] *= reciprocal;
            }
        }

        for (row = 0; row < n; ++row)
        {
            if (row != pivot_col)
            {
                double factor = augmented[row][pivot_col];
                for (col = 0; col < 2 * n; ++col)
                {
                    augmented[row][col] -= factor * augmented[pivot_col][col];
                }
            }
        }
    }

    out->row = n;
    out->column = n;
    for (row = 0; row < n; ++row)
    {
        for (col = 0; col < n; ++col)
        {
            double value = augmented[row][n + col];
            if (!isfinite(value))
            {
                return 0U;
            }
            out->data[row * n + col] = (float)value;
        }
    }
    return 1U;
}


/* 根据 x⁻ = F·x + B·u 计算先验状态；没有控制输入时只计算 F·x。 */
void KF_xhatminus_Update(KF_DataTypeDef *kf)
{
    /* SkipEq1 允许特定滤波器复用已经准备好的先验状态。 */
    if (!kf->SkipEq1)
    {
        if (kf->uSize > 0)
        {
            kf->temp_vector1.row = kf->xhatSize;
            kf->temp_vector1.column = 1;
            kf->MatStatus = M_mul(&kf->temp_vector1, &kf->F, &kf->xhat);
            kf->temp_vector2.row = kf->xhatSize;
            kf->temp_vector2.column = 1;
            kf->MatStatus = M_mul(&kf->temp_vector2, &kf->B, &kf->u);
            kf->MatStatus = M_add(&kf->xhatminus, &kf->temp_vector1, &kf->temp_vector2);
        }
        else
        {
            kf->MatStatus = M_mul(&kf->xhatminus, &kf->F, &kf->xhat);
        }
    }
}

/* 根据 P⁻ = F·P·Fᵀ + Q 传播先验误差协方差。 */
void KF_Pminus_Update(KF_DataTypeDef *kf)
{
    /* 由状态转移模型传播协方差，并叠加过程噪声 Q。 */
    //printf("KF_Pminus_Update\n");
    if (!kf->SkipEq2)
    {
        //printf("F:");
        //M_print(&kf->F);
        kf->MatStatus = M_T(&kf->FT, &kf->F);
        //printf("FT:");
        //M_print(&kf->FT);
        //printf("P:");
        //M_print(&kf->P);
        kf->MatStatus = M_mul(&kf->Pminus, &kf->F, &kf->P);
        //printf("FP:");
        //M_print(&kf->Pminus);
        kf->temp_matrix1.row = kf->Pminus.row;
        kf->temp_matrix1.column = kf->FT.column;
        kf->MatStatus = M_mul(&kf->temp_matrix1, &kf->Pminus, &kf->FT); // temp_matrix1 = F P(k-1) FT
        //printf("F P(k-1) FT");
        //M_print(&kf->temp_matrix1);
        kf->MatStatus = M_add(&kf->Pminus, &kf->temp_matrix1, &kf->Q);
        //printf("Pminus:");
        //M_print(&kf->Pminus);
    }
    //printf("KF_Pminus_Update end\n");
}

/* 计算创新协方差 S，并据此求 Kalman 增益 K。 */
void KF_K_Update(KF_DataTypeDef *kf)
{
    /* K = P⁻Hᵀ(H P⁻ Hᵀ + R)⁻¹；中间的 S 是观测创新协方差。 */
    if (!kf->SkipEq3)
    {
        kf->MatStatus = M_T(&kf->HT, &kf->H); // z|x => x|z
        kf->temp_matrix1.row = kf->H.row;
        kf->temp_matrix1.column = kf->Pminus.column;
        kf->MatStatus = M_mul(&kf->temp_matrix1, &kf->H, &kf->Pminus); // temp_matrix1 = H·P'(k)
        kf->temp_matrix2.row = kf->temp_matrix1.row;
        kf->temp_matrix2.column = kf->HT.column;
        kf->MatStatus = M_mul(&kf->temp_matrix2, &kf->temp_matrix1, &kf->HT); // temp_matrix2 = H·P'(k)·HT
        kf->S.row = kf->R.row;
        kf->S.column = kf->R.column;
        kf->MatStatus = M_add(&kf->S, &kf->temp_matrix2, &kf->R); // S = H P'(k) HT + R
        kf->MatStatus = KF_InvertMeasurementMatrix(&kf->temp_matrix2, &kf->S)
                          ? 0 : -1; // temp_matrix2 = inv(H·P'(k)·HT + R)
        if (kf->MatStatus != 0) return;
        kf->temp_matrix1.row = kf->Pminus.row;
        kf->temp_matrix1.column = kf->HT.column;
        kf->MatStatus = M_mul(&kf->temp_matrix1, &kf->Pminus, &kf->HT); // temp_matrix1 = P'(k)·HT
        kf->MatStatus = M_mul(&kf->K, &kf->temp_matrix1, &kf->temp_matrix2);
    }
}

/* 以观测残差 z-Hx⁻ 修正先验状态，写入后验估计 x。 */
void KF_xhat_Update(KF_DataTypeDef *kf)
{
    /* innovation = z - Hx⁻；用 K·innovation 修正预测状态。 */
    if (!kf->SkipEq4)
    {
        kf->temp_vector1.row = kf->H.row;
        kf->temp_vector1.column = 1;
        kf->MatStatus = M_mul(&kf->temp_vector1, &kf->H, &kf->xhatminus); // temp_vector1 = H xhat'(k)
        kf->temp_vector2.row = kf->z.row;
        kf->temp_vector2.column = 1;
        kf->MatStatus = M_sub(&kf->temp_vector2, &kf->z, &kf->temp_vector1); // temp_vector2 = z(k) - H·xhat'(k)
        kf->temp_vector1.row = kf->K.row;
        kf->temp_vector1.column = 1;
        kf->MatStatus = M_mul(&kf->temp_vector1, &kf->K, &kf->temp_vector2); // temp_vector1 = K(k)·(z(k) - H·xhat'(k))
        kf->MatStatus = M_add(&kf->xhat, &kf->xhatminus, &kf->temp_vector1);
    }
}

/* 根据观测增益更新后验误差协方差；配置跳过时复制先验协方差。 */
void KF_P_Update(KF_DataTypeDef *kf)
{
    /* P = P⁻ - K H P⁻；跳过时仅把先验协方差复制为后验协方差。 */
    if (!kf->SkipEq5)
    {
        kf->temp_matrix1.row = kf->K.row;
        kf->temp_matrix1.column = kf->H.column;
        kf->temp_matrix2.row = kf->temp_matrix1.row;
        kf->temp_matrix2.column = kf->Pminus.column;
        kf->MatStatus = M_mul(&kf->temp_matrix1, &kf->K, &kf->H);                 // temp_matrix1 = K(k)·H
        kf->MatStatus = M_mul(&kf->temp_matrix2, &kf->temp_matrix1, &kf->Pminus); // temp_matrix2 = K(k)·H·P'(k)
        kf->MatStatus = M_sub(&kf->P, &kf->Pminus, &kf->temp_matrix2);
    }
    else
    {
        for(int i=0; i<kf->xhatSize*kf->xhatSize; i++)
        {
            kf->P_data[i] = kf->Pminus_data[i];
        }
    }
}

/* 初始化 Kalman 滤波器。尺寸必须满足结构体内固定工作区的容量限制。 */
uint8_t KF_Init(KF_DataTypeDef *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize)
{
    /* 先验证静态工作区容量，再建立指向结构体内数组的矩阵描述符。 */
    if (kf == NULL || xhatSize == 0U || xhatSize > 6U ||
        zSize == 0U || zSize > 3U || uSize > 1U)
    {
        return 0U;
    }

    kf->xhatSize = xhatSize;
    kf->uSize = uSize;
    kf->zSize = zSize;

    /* 所有滤波矩阵都指向结构体内容量固定的工作区，避免多次 malloc
     * 中途失败后留下无效指针，也让每次滤波更新不依赖堆分配。 */
    kf->FilteredValue = kf->storage_filtered;
    kf->MeasureVector = kf->storage_measure;
    kf->ControlVector = (uSize != 0U) ? kf->storage_control : NULL;
    kf->xhat_data = kf->storage_xhat;
    kf->xhatminus_data = kf->storage_xhatminus;
    kf->u_data = (uSize != 0U) ? kf->storage_control : NULL;
    kf->z_data = kf->storage_z;
    kf->P_data = kf->storage_p;
    kf->Pminus_data = kf->storage_pminus;
    kf->F_data = kf->storage_f;
    kf->FT_data = kf->storage_ft;
    kf->B_data = (uSize != 0U) ? kf->storage_b : NULL;
    kf->H_data = kf->storage_h;
    kf->HT_data = kf->storage_ht;
    kf->Q_data = kf->storage_q;
    kf->R_data = kf->storage_r;
    kf->K_data = kf->storage_k;
    kf->S_data = kf->storage_s;
    kf->temp_matrix_data1 = kf->storage_temp_matrix1;
    kf->temp_matrix_data2 = kf->storage_temp_matrix2;
    kf->temp_vector_data1 = kf->storage_temp_vector1;
    kf->temp_vector_data2 = kf->storage_temp_vector2;

    /* 先清零底层数组，再建立矩阵描述符，确保首次更新从确定状态开始。 */
    memset(kf->storage_filtered, 0, sizeof(kf->storage_filtered));
    memset(kf->storage_measure, 0, sizeof(kf->storage_measure));
    memset(kf->storage_control, 0, sizeof(kf->storage_control));
    memset(kf->storage_xhat, 0, sizeof(kf->storage_xhat));
    memset(kf->storage_xhatminus, 0, sizeof(kf->storage_xhatminus));
    memset(kf->storage_z, 0, sizeof(kf->storage_z));
    memset(kf->storage_p, 0, sizeof(kf->storage_p));
    memset(kf->storage_pminus, 0, sizeof(kf->storage_pminus));
    memset(kf->storage_f, 0, sizeof(kf->storage_f));
    memset(kf->storage_ft, 0, sizeof(kf->storage_ft));
    memset(kf->storage_b, 0, sizeof(kf->storage_b));
    memset(kf->storage_h, 0, sizeof(kf->storage_h));
    memset(kf->storage_ht, 0, sizeof(kf->storage_ht));
    memset(kf->storage_q, 0, sizeof(kf->storage_q));
    memset(kf->storage_r, 0, sizeof(kf->storage_r));
    memset(kf->storage_k, 0, sizeof(kf->storage_k));
    memset(kf->storage_s, 0, sizeof(kf->storage_s));
    memset(kf->storage_temp_matrix1, 0, sizeof(kf->storage_temp_matrix1));
    memset(kf->storage_temp_matrix2, 0, sizeof(kf->storage_temp_matrix2));
    memset(kf->storage_temp_vector1, 0, sizeof(kf->storage_temp_vector1));
    memset(kf->storage_temp_vector2, 0, sizeof(kf->storage_temp_vector2));

    /* 为状态、观测、协方差和工作区建立矩阵视图；矩阵描述符不拥有数据。 */
    // xhat：融合当前观测后的状态估计 x(k|k)
    Matrix_gen(&kf->xhat, kf->xhatSize, 1, (float *)kf->xhat_data);

    // xhatminus：融合当前观测前的预测状态 x(k|k-1)
    Matrix_gen(&kf->xhatminus, kf->xhatSize, 1, (float *)kf->xhatminus_data);

    if (uSize != 0)
    {
        // 控制输入向量 u；uSize 为 0 时不建立该视图
        Matrix_gen(&kf->u, kf->uSize, 1, (float *)kf->u_data);
    }
    else
    {
        kf->u.data = NULL;
        kf->B.data = NULL;
    }

    // 当前观测向量 z
    Matrix_gen(&kf->z, kf->zSize, 1, (float *)kf->z_data);

    // 后验误差协方差 P(k|k)
    Matrix_gen(&kf->P, kf->xhatSize, kf->xhatSize, (float *)kf->P_data);

    // 先验误差协方差 P(k|k-1)
    Matrix_gen(&kf->Pminus, kf->xhatSize, kf->xhatSize, (float *)kf->Pminus_data);

    // 状态转移矩阵 F 及转置矩阵 Fᵀ
    Matrix_gen(&kf->F, kf->xhatSize, kf->xhatSize, (float *)kf->F_data);
    Matrix_gen(&kf->FT, kf->xhatSize, kf->xhatSize, (float *)kf->FT_data);

    if (uSize != 0)
    {
        // 控制输入矩阵 B
        Matrix_gen(&kf->B, kf->xhatSize, kf->uSize, (float *)kf->B_data);
    }

    // 观测矩阵 H 及转置矩阵 Hᵀ
    Matrix_gen(&kf->H, kf->zSize, kf->xhatSize, (float *)kf->H_data);
    Matrix_gen(&kf->HT, kf->xhatSize, kf->zSize, (float *)kf->HT_data);

    // 过程噪声协方差 Q
    Matrix_gen(&kf->Q, kf->xhatSize, kf->xhatSize, (float *)kf->Q_data);

    // 观测噪声协方差 R
    Matrix_gen(&kf->R, kf->zSize, kf->zSize, (float *)kf->R_data);

    // Kalman 增益 K；S 保存观测创新协方差及其逆矩阵的临时结果
    Matrix_gen(&kf->K, kf->xhatSize, kf->zSize, (float *)kf->K_data);

    Matrix_gen(&kf->S, kf->xhatSize, kf->xhatSize, (float *)kf->S_data);
    Matrix_gen(&kf->temp_matrix1, kf->xhatSize, kf->xhatSize, (float *)kf->temp_matrix_data1);
    Matrix_gen(&kf->temp_matrix2, kf->xhatSize, kf->xhatSize, (float *)kf->temp_matrix_data2);
    Matrix_gen(&kf->temp_vector1, kf->xhatSize, 1, (float *)kf->temp_vector_data1);
    Matrix_gen(&kf->temp_vector2, kf->xhatSize, 1, (float *)kf->temp_vector_data2);

    kf->SkipEq1 = 0;
    kf->SkipEq2 = 0;
    kf->SkipEq3 = 0;
    kf->SkipEq4 = 0;
    kf->SkipEq5 = 0;
    return 1U;
}

/* 将调用方写入的观测和控制输入复制到本轮工作区；观测邮箱随后清零。 */
void KF_Watch(KF_DataTypeDef *kf)
{
    /* MeasureVector 是面向调用者的输入邮箱；复制后清零表示该样本已消费。 */
    memcpy(kf->z_data, kf->MeasureVector, sizeof(float) * kf->zSize);
    memset(kf->MeasureVector, 0, sizeof(float) * kf->zSize);
    if (kf->uSize != 0U)
    {
        memcpy(kf->u_data, kf->ControlVector, sizeof(float) * kf->uSize);
    }
}
