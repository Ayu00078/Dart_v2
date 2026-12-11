/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-02-26 07:53:04
 */

#include "alg_kf.h"

/**
 * @brief      Update data with Kalman filter
 * @param      kf :Structure pointer of Kalman filter
 * @retval     Filtered data pointer
 */
void KF_Update(KF_DataTypeDef *kf)
{
    KF_Watch(kf);

    // 1. xhat'(k)= A·xhat(k-1) + B·u
    KF_xhatminus_Update(kf);

    // 2. P'(k) = A·P(k-1)·AT + Q
    KF_Pminus_Update(kf);

    // 3. K(k) = P'(k)·HT / (H·P'(k)·HT + R)
    KF_K_Update(kf);
    if (kf->MatStatus != 0)
    {
        return;
    }

    // 4. xhat(k) = xhat'(k) + K(k)·(z(k) - H·xhat'(k))
    KF_xhat_Update(kf);

    // 5. P(k) = (1-K(k)·H)·P'(k) ==> P(k) = P'(k)-K(k)·H·P'(k)
    KF_P_Update(kf);

    memcpy(kf->FilteredValue, kf->xhat_data, sizeof(float) * kf->xhatSize);
}

/* The imported estimator only uses measurement matrices up to 3x3. Invert
 * these on the stack instead of calling the general matrix package, whose
 * Gaussian-elimination helpers allocate temporary heap nodes every sample. */
static uint8_t KF_InvertMeasurementMatrix(Matrix *out, const Matrix *in)
{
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


/**
 * @brief         Kalman Filter xhat Minus Update
 * @param *kf
 * @retval
 */
void KF_xhatminus_Update(KF_DataTypeDef *kf)
{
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

/**
 * @brief         Kalman Filter Pminus Update
 * @param *kf
 * @retval
 */
void KF_Pminus_Update(KF_DataTypeDef *kf)
{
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

/**
 * @brief         Kalman Filter Set K
 * @param *kf
 * @retval
 */
void KF_K_Update(KF_DataTypeDef *kf)
{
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

/**
 * @brief         Kalman Filter xhat Update
 * @param *kf
 * @retval
 */
void KF_xhat_Update(KF_DataTypeDef *kf)
{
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

/**
 * @brief         Kalman Filter P Update
 * @param 		  *kf
 * @retval
 */
void KF_P_Update(KF_DataTypeDef *kf)
{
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

/**
 * @brief      Initialization of Kalman filter
 * @param      kf :Structure pointer of Kalman filter
 * @param      xhatSize :State variable matrix size
 * @param      uSize :Control matrix size
 * @param      zSize :Observation matrix size
 * @retval     NULL
 */
uint8_t KF_Init(KF_DataTypeDef *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize)
{
    if (kf == NULL || xhatSize == 0U || xhatSize > 6U ||
        zSize == 0U || zSize > 3U || uSize > 1U)
    {
        return 0U;
    }

    kf->xhatSize = xhatSize;
    kf->uSize = uSize;
    kf->zSize = zSize;

    /* Point all filter matrices at owned, bounded static storage. This avoids
     * partial malloc failure leaving matrix routines with invalid pointers. */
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

    /* Clear buffers before creating the matrix views. */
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

    /* filter data */
    // xhat x(k|k)
    Matrix_gen(&kf->xhat, kf->xhatSize, 1, (float *)kf->xhat_data);

    // xhatminus x(k|k-1)
    Matrix_gen(&kf->xhatminus, kf->xhatSize, 1, (float *)kf->xhatminus_data);

    if (uSize != 0)
    {
        // control vector u
        Matrix_gen(&kf->u, kf->uSize, 1, (float *)kf->u_data);
    }
    else
    {
        kf->u.data = NULL;
        kf->B.data = NULL;
    }

    // measurement vector z
    Matrix_gen(&kf->z, kf->zSize, 1, (float *)kf->z_data);

    // covariance matrix P(k|k)
    Matrix_gen(&kf->P, kf->xhatSize, kf->xhatSize, (float *)kf->P_data);

    // create covariance matrix P(k|k-1)
    Matrix_gen(&kf->Pminus, kf->xhatSize, kf->xhatSize, (float *)kf->Pminus_data);

    // state transition matrix F FT
    Matrix_gen(&kf->F, kf->xhatSize, kf->xhatSize, (float *)kf->F_data);
    Matrix_gen(&kf->FT, kf->xhatSize, kf->xhatSize, (float *)kf->FT_data);

    if (uSize != 0)
    {
        // control matrix B
        Matrix_gen(&kf->B, kf->xhatSize, kf->uSize, (float *)kf->B_data);
    }

    // measurement matrix H
    Matrix_gen(&kf->H, kf->zSize, kf->xhatSize, (float *)kf->H_data);
    Matrix_gen(&kf->HT, kf->xhatSize, kf->zSize, (float *)kf->HT_data);

    // process noise covariance matrix Q
    Matrix_gen(&kf->Q, kf->xhatSize, kf->xhatSize, (float *)kf->Q_data);

    // measurement noise covariance matrix R
    Matrix_gen(&kf->R, kf->zSize, kf->zSize, (float *)kf->R_data);

    // kalman gain K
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

/**
 * @brief      Matrix H K R auto adjustment
 * @param      *kf ：
 * @retval
 */
void KF_Watch(KF_DataTypeDef *kf)
{
    memcpy(kf->z_data, kf->MeasureVector, sizeof(float) * kf->zSize);
    memset(kf->MeasureVector, 0, sizeof(float) * kf->zSize);
    if (kf->uSize != 0U)
    {
        memcpy(kf->u_data, kf->ControlVector, sizeof(float) * kf->uSize);
    }
}

