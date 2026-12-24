/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Please set LastEditors
 * @LastEditTime: 2024-02-26 07:55:20
 */

#include "alg_qekf.h"
#include "lib_matrix.h"

#include "config.h"

#include <math.h>

#if IMU_NAN_DIAG
#include <math.h>
#include <stdio.h>
#endif

extern float QEKF_F[36];
extern float QEKF_P[36];

/* 仅本文件使用的更新步骤；前置声明放在实现文件内，避免头文件把 static 函数
 * 暴露给每个包含者并触发未使用告警。 */
static void QEKF_F_Linearization_P_Fading(Quaternion_DataTypeDef *quaternion);
static void QEKF_SetH(Quaternion_DataTypeDef *quaternion);
static void QEKF_xhatUpdate(Quaternion_DataTypeDef *quaternion);

static inline int qekf_isfinitef(float x)
{
    return isfinite(x);
}

static int qekf_inv3x3(float out9[9], const float in9[9])
{
    /* 行优先 3×3 矩阵的伴随矩阵求逆；双精度中间量降低行列式消减误差。 */
    /* 对行优先 3×3 矩阵使用伴随矩阵/行列式公式求逆。 */
    const double a = in9[0], b = in9[1], c = in9[2];
    const double d = in9[3], e = in9[4], f = in9[5];
    const double g = in9[6], h = in9[7], i = in9[8];

    const double A =  (e * i - f * h);
    const double B = -(d * i - f * g);
    const double C =  (d * h - e * g);
    const double D = -(b * i - c * h);
    const double E =  (a * i - c * g);
    const double F = -(a * h - b * g);
    const double G =  (b * f - c * e);
    const double H = -(a * f - c * d);
    const double I =  (a * e - b * d);

    const double det = a * A + b * B + c * C;
    /* 创新协方差奇异或病态时拒绝更新，避免把 Inf/NaN 写进姿态状态。 */
    if (!isfinite(det) || fabs(det) < 1e-12)
    {
        return -1;
    }

    const double invdet = 1.0 / det;

    /* 伴随矩阵是代数余子式矩阵的转置。 */
    out9[0] = (float)(A * invdet);
    out9[1] = (float)(D * invdet);
    out9[2] = (float)(G * invdet);
    out9[3] = (float)(B * invdet);
    out9[4] = (float)(E * invdet);
    out9[5] = (float)(H * invdet);
    out9[6] = (float)(C * invdet);
    out9[7] = (float)(F * invdet);
    out9[8] = (float)(I * invdet);

    for (int k = 0; k < 9; k++)
    {
        if (!qekf_isfinitef(out9[k]))
        {
            return -1;
        }
    }
    return 0;
}

static void QEKF_ResetState(Quaternion_DataTypeDef *quaternion)
{
    /* 复位滤波器数值状态但保留已分配的静态矩阵工作区。 */
    /* 复位状态，但保留已经初始化的 KF 静态缓冲区和矩阵指针。 */
    quaternion->ekf.xhat_data[0] = 1.0f;
    quaternion->ekf.xhat_data[1] = 0.0f;
    quaternion->ekf.xhat_data[2] = 0.0f;
    quaternion->ekf.xhat_data[3] = 0.0f;
    quaternion->ekf.xhat_data[4] = 0.0f;
    quaternion->ekf.xhat_data[5] = 0.0f;

    for (uint8_t i = 0; i < quaternion->ekf.xhatSize; i++)
    {
        quaternion->ekf.xhatminus_data[i] = quaternion->ekf.xhat_data[i];
    }

    memcpy(quaternion->ekf.F_data, QEKF_F, sizeof(QEKF_F));
    memcpy(quaternion->ekf.P_data, QEKF_P, sizeof(QEKF_P));

    quaternion->gyro_bias[0] = 0.0f;
    quaternion->gyro_bias[1] = 0.0f;
    quaternion->gyro_bias[2] = 0.0f;
    quaternion->converge_flag = 0;
    quaternion->error_count = 0;
    quaternion->gain_scale = 1.0f;
    quaternion->chisquare_data[0] = 0.0f;
    quaternion->reset_count++;
}

static inline float qekf_clampf(float x, float lo, float hi)
{
    if (x < lo)
    {
        return lo;
    }
    if (x > hi)
    {
        return hi;
    }
    return x;
}

float QEKF_F[36] = {1, 0, 0, 0, 0, 0,
                    0, 1, 0, 0, 0, 0,
                    0, 0, 1, 0, 0, 0,
                    0, 0, 0, 1, 0, 0,
                    0, 0, 0, 0, 1, 0,
                    0, 0, 0, 0, 0, 1};

float QEKF_P[36] = {1e5, 0.1, 0.1, 0.1, 0.1, 0.1,
                    0.1, 1e5, 0.1, 0.1, 0.1, 0.1,
                    0.1, 0.1, 1e5, 0.1, 0.1, 0.1,
                    0.1, 0.1, 0.1, 1e5, 0.1, 0.1,
                    0.1, 0.1, 0.1, 0.1, 1e2, 0.1,
                    0.1, 0.1, 0.1, 0.1, 0.1, 1e2};

/**
 * @brief 四元数扩展 Kalman 滤波更新
 * @param[in] gx/gy/gz 机体系角速度，单位 rad/s
 * @param[in] ax/ay/az 机体系加速度，单位 m/s²
 * @param[in] dt 本次样本的实际间隔，单位 s
 */

/**         Z (上)
 *       |
 *       |
 *       |________ Y (前/机头方向)
 *      /
 *     /
 *    X (右)
 *
 * 旋转方向：
 * 偏航 (Yaw,Z) → 俯仰 (Pitch,X) → 横滚 (Roll,Y)
 * 奇点位置：Pitch(X) = ±90°
 */

void QEKF_Update(Quaternion_DataTypeDef *quaternion, float gx, float gy, float gz, float ax, float ay, float az, float dt, uint8_t use_imu)
{
    /* 本函数按实际采样周期传播四元数，再在加速度可信时进行观测修正。 */
    /* 四元数微分离散项为 0.5·(角速度-偏置)·dt。 */
    static float halfgxdt = 0.0f, halfgydt = 0.0f, halfgzdt = 0.0f;
    if (!quaternion->init_flag)
    {
        if (!QEKF_Init(quaternion, 10, 0.01f, 1000, 1, 0.03f)) return;
    }

    /* F 为 6×6 行优先状态转移矩阵；星号标出本函数将写入的元素：
     *  0      1*     2*     3*     4     5
     *  6*     7      8*     9*    10    11
     * 12*    13*    14     15*    16    17
     * 18*    19*    20*    21     22    23
     * 24     25     26     27     28    29
     * 30     31     32     33     34    35
    */
    quaternion->dt = dt;

    /* 过滤非正或过大的采样间隔，防止一次长间隔破坏离散状态模型。 */
    if (!(quaternion->dt > 0.0f) || quaternion->dt > 0.1f)
    {
#if IMU_NAN_DIAG
        static uint32_t qekf_dt_warn_cnt = 0;
        if (qekf_dt_warn_cnt++ < 10)
        {
            fprintf(stderr, "[QEKF] abnormal dt=%f (gx=%f gy=%f gz=%f ax=%f ay=%f az=%f), clamped to 0.001\n",
                    quaternion->dt, gx, gy, gz, ax, ay, az);
        }
#endif
        quaternion->dt = 0.001f;
    }

#if IMU_NAN_DIAG
    if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz) || !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    {
        fprintf(stderr, "[QEKF] input non-finite dt=%f gx=%f gy=%f gz=%f ax=%f ay=%f az=%f\n",
                quaternion->dt, gx, gy, gz, ax, ay, az);
    }
#endif

    /* 先扣除上轮估计的陀螺偏置，再用角速度的一阶离散模型建立 F。 */
    quaternion->gyro[0] = gx - quaternion->gyro_bias[0];
    quaternion->gyro[1] = gy - quaternion->gyro_bias[1];
    quaternion->gyro[2] = gz - quaternion->gyro_bias[2];

    /* 偏置出现非有限值时立即复位，阻止 NaN 沿滤波矩阵继续传播。 */
    if (!qekf_isfinitef(quaternion->gyro_bias[0]) || !qekf_isfinitef(quaternion->gyro_bias[1]) || !qekf_isfinitef(quaternion->gyro_bias[2]))
    {
#if IMU_NAN_DIAG
        fprintf(stderr, "[QEKF] gyro_bias corrupted, resetting state\n");
#endif
        QEKF_ResetState(quaternion);
    }

#if IMU_NAN_DIAG
    if (!isfinite(quaternion->gyro_bias[0]) || !isfinite(quaternion->gyro_bias[1]) || !isfinite(quaternion->gyro_bias[2]))
    {
        fprintf(stderr, "[QEKF] gyro_bias non-finite b=[%f %f %f]\n",
                quaternion->gyro_bias[0], quaternion->gyro_bias[1], quaternion->gyro_bias[2]);
    }
#endif

    /* 建立由本周期角速度决定的四元数状态转移矩阵 F。 */
    halfgxdt = 0.5f * quaternion->gyro[0] * dt;
    halfgydt = 0.5f * quaternion->gyro[1] * dt;
    halfgzdt = 0.5f * quaternion->gyro[2] * dt;

    memcpy(quaternion->ekf.F_data, QEKF_F, sizeof(QEKF_F));

    quaternion->ekf.F_data[1] = -halfgxdt;
    quaternion->ekf.F_data[2] = -halfgydt;
    quaternion->ekf.F_data[3] = -halfgzdt;

    quaternion->ekf.F_data[6] = halfgxdt;
    quaternion->ekf.F_data[8] = halfgzdt;
    quaternion->ekf.F_data[9] = -halfgydt;

    quaternion->ekf.F_data[12] = halfgydt;
    quaternion->ekf.F_data[13] = -halfgzdt;
    quaternion->ekf.F_data[15] = halfgxdt;

    quaternion->ekf.F_data[18] = halfgzdt;
    quaternion->ekf.F_data[19] = halfgydt;
    quaternion->ekf.F_data[20] = -halfgxdt;

    //printf("set kf:F");
    //M_print(&quaternion->ekf.F);

    /* 三轴加速度先分别经过二阶 IIR；截止频率由 accLPFcoef 时间常数换算。 */
    quaternion->accel[0] = Filter_IIRLowpassN(ax, &quaternion->accel_lpf_iir2[0]);
    quaternion->accel[1] = Filter_IIRLowpassN(ay, &quaternion->accel_lpf_iir2[1]);
    quaternion->accel[2] = Filter_IIRLowpassN(az, &quaternion->accel_lpf_iir2[2]);

    const float acc2 = quaternion->accel[0] * quaternion->accel[0] +
                       quaternion->accel[1] * quaternion->accel[1] +
                       quaternion->accel[2] * quaternion->accel[2];

    /* use_imu 关闭或加速度模长接近零时，不把无效重力方向送入更新。 */
    const uint8_t fuse_acc = (use_imu && (acc2 > 1e-12f));
    if (fuse_acc)
    {
        const float inv = Math_InvSqrt(acc2);
        quaternion->accl_norm = acc2 * inv; // 由快速倒平方根恢复加速度模长。
        for (uint8_t i = 0; i < 3; i++)
        {
            quaternion->ekf.MeasureVector[i] = quaternion->accel[i] / quaternion->accl_norm;
        }
    }
    else
    {
        quaternion->accl_norm = 0.0f;
        quaternion->ekf.MeasureVector[0] = 0.0f;
        quaternion->ekf.MeasureVector[1] = 0.0f;
        quaternion->ekf.MeasureVector[2] = 0.0f;
    }

    /* 计算当前去偏置角速度模长，并识别静止/低动态样本。 */
    const float gyro2 = quaternion->gyro[0] * quaternion->gyro[0] +
                        quaternion->gyro[1] * quaternion->gyro[1] +
                        quaternion->gyro[2] * quaternion->gyro[2];
    if (gyro2 > 1e-12f)
    {
        const float inv = Math_InvSqrt(gyro2);
        quaternion->gyro_norm = gyro2 * inv; // 由快速倒平方根恢复角速度模长。
    }
    else
    {
        quaternion->gyro_norm = 0.0f;
    }

    /* 稳定标志供卡方异常计数使用：低角速度且加速度模长接近重力。 */
    if (quaternion->gyro_norm < 0.3f && quaternion->accl_norm > 9.8f - 0.5f && quaternion->accl_norm < 9.8f + 0.5f)
    {
        quaternion->stable_flag = 1;
    }
    else
    {
        quaternion->stable_flag = 0;
    }

    /* 按本次 dt 更新过程噪声 Q，对角观测噪声 R 保持固定配置。 */
    /*   噪声矩阵 Q R, # 为需要修改的值
     *  a = _q1 * dt, b = _q2 * dt
     *        [0]    [1]    [2]    [3]    [4]    [5]
     * [0]     a      0      0      0      0      0
     * [1]     0      a      0      0      0      0
     * [2]     0      0      a      0      0      0
     * [3]     0      0      0      a      0      0
     * [4]     0      0      0      0      b      0
     * [5]     0      0      0      0      0      b
     * R: r = _r
     *        [0]    [1]    [2]
     * [0]     r      0      0
     * [1]     0      r      0
     * [2]     0      0      r
     */
    quaternion->ekf.Q_data[0] = quaternion->Q1 * quaternion->dt;
    quaternion->ekf.Q_data[7] = quaternion->Q1 * quaternion->dt;
    quaternion->ekf.Q_data[14] = quaternion->Q1 * quaternion->dt;
    quaternion->ekf.Q_data[21] = quaternion->Q1 * quaternion->dt;
    quaternion->ekf.Q_data[28] = quaternion->Q2 * quaternion->dt;
    quaternion->ekf.Q_data[35] = quaternion->Q2 * quaternion->dt;
    quaternion->ekf.R_data[0] = quaternion->R;
    quaternion->ekf.R_data[4] = quaternion->R;
    quaternion->ekf.R_data[8] = quaternion->R;

    //printf("Q:");
    //M_print(&quaternion->ekf.Q);
    //printf("R:");
    //M_print(&quaternion->ekf.R);

    KF_Watch(&quaternion->ekf); // 将本次加速度方向快照到 EKF 观测向量 z。

    KF_xhatminus_Update(&quaternion->ekf);

    /* 预测状态已非有限时停止本轮更新并回到单位四元数初态。 */
    for (uint8_t i = 0; i < quaternion->ekf.xhatSize; i++)
    {
        if (!qekf_isfinitef(quaternion->ekf.xhatminus_data[i]))
        {
#if IMU_NAN_DIAG
            fprintf(stderr, "[QEKF] xhatminus non-finite, resetting state (idx=%u val=%f)\n", i, quaternion->ekf.xhatminus_data[i]);
#endif
            QEKF_ResetState(quaternion);
            return;
        }
    }

    QEKF_F_Linearization_P_Fading(quaternion);

    KF_Pminus_Update(&quaternion->ekf);

    if (!fuse_acc)
    {
        /* 没有有效加速度方向时仅提交预测值，不运行观测更新。 */
        /* 未融合加速度时只提交陀螺预测，避免无观测仍受 R 矩阵影响。 */
        memcpy(quaternion->ekf.xhat_data, quaternion->ekf.xhatminus_data, sizeof(float) * quaternion->ekf.xhatSize);
        memcpy(quaternion->ekf.P_data, quaternion->ekf.Pminus_data, sizeof(float) * quaternion->ekf.xhatSize * quaternion->ekf.xhatSize);
        memcpy(quaternion->ekf.FilteredValue, quaternion->ekf.xhat_data, sizeof(float) * quaternion->ekf.xhatSize);
    }
    else
    {
        QEKF_SetH(quaternion);

        // KF_K_Update(&quaternion->ekf);
        QEKF_xhatUpdate(quaternion);

        // KF_xhat_Update(&quaternion->ekf);

        // KF_P_Update(&quaternion->ekf);

        memcpy(quaternion->ekf.FilteredValue, quaternion->ekf.xhat_data, sizeof(float) * quaternion->ekf.xhatSize);
    }

    /* 再检查后验状态，避免一次异常把非有限数永久留在滤波器中。 */
    for (uint8_t i = 0; i < quaternion->ekf.xhatSize; i++)
    {
        if (!qekf_isfinitef(quaternion->ekf.xhat_data[i]))
        {
#if IMU_NAN_DIAG
            fprintf(stderr, "[QEKF] xhat non-finite, resetting state (idx=%u val=%f)\n", i, quaternion->ekf.xhat_data[i]);
#endif
            QEKF_ResetState(quaternion);
            memcpy(quaternion->ekf.FilteredValue, quaternion->ekf.xhat_data, sizeof(float) * quaternion->ekf.xhatSize);
            break;
        }
    }

    /* 从六维 EKF 状态拆出四元数和可估计的两个陀螺偏置分量。 */
    quaternion->q[0] = quaternion->ekf.FilteredValue[0];
    quaternion->q[1] = quaternion->ekf.FilteredValue[1];
    quaternion->q[2] = quaternion->ekf.FilteredValue[2];
    quaternion->q[3] = quaternion->ekf.FilteredValue[3];
    quaternion->gyro_bias[0] = quaternion->ekf.FilteredValue[4];
    quaternion->gyro_bias[1] = quaternion->ekf.FilteredValue[5];
    quaternion->gyro_bias[2] = 0;

    /* 按 Z-X-Y 顺序从四元数计算欧拉角；俯仰 X 轴 ±90° 是表示奇点。 */

    /* 绕导航 Z 轴的偏航角。 */
    quaternion->yaw = atan2f(2.0f * (quaternion->q[0] * quaternion->q[3] - quaternion->q[1] * quaternion->q[2]),
                             1.0f - 2.0f * (quaternion->q[1] * quaternion->q[1] + quaternion->q[3] * quaternion->q[3])) * 57.295779513f;

    /* 绕 X 轴的俯仰角，先钳位反三角函数输入。 */
    float sin_pitch = 2.0f * (quaternion->q[0] * quaternion->q[1] + quaternion->q[2] * quaternion->q[3]);
    sin_pitch = qekf_clampf(sin_pitch, -1.0f, 1.0f);
    quaternion->pitch = asinf(sin_pitch) * 57.295779513f;

    /* 绕 Y 轴的滚转角。 */
    quaternion->roll = atan2f(2.0f * (quaternion->q[0] * quaternion->q[2] - quaternion->q[1] * quaternion->q[3]),
                              1.0f - 2.0f * (quaternion->q[1] * quaternion->q[1] + quaternion->q[2] * quaternion->q[2])) * 57.295779513f;
    // quaternion->roll = atan2f(2.0f * (quaternion->q[0] * quaternion->q[2] - quaternion->q[1] * quaternion->q[3]),
    //                           1.0f - 2.0f * (quaternion->q[1] * quaternion->q[1] + quaternion->q[2] * quaternion->q[2])) * 57.295779513f + 180.0f;
    // if(quaternion->roll > 180.0f)
    // {
    //     quaternion->roll -= 360.0f;
    // }

    /* 将 atan2 的 [-180°,180°] 输出展开为连续角，跨越边界时累加圈数。 */
    if (quaternion->yaw - quaternion->yaw_last > 180.0f)
    {
        quaternion->yaw_round_count--;
    }
    else if (quaternion->yaw - quaternion->yaw_last < -180.0f)
    {
        quaternion->yaw_round_count++;
    }
    quaternion->yaw_consequent = 360.0f * quaternion->yaw_round_count + quaternion->yaw;
    quaternion->yaw_last = quaternion->yaw;

    if (quaternion->roll - quaternion->roll_last > 180.0f)
    {
        quaternion->roll_round_count--;
    }
    else if (quaternion->roll - quaternion->roll_last < -180.0f)
    {
        quaternion->roll_round_count++;
    }
    quaternion->roll_consequent = 360.0f * quaternion->roll_round_count + quaternion->roll;
    quaternion->roll_last = quaternion->roll;

    if (quaternion->pitch - quaternion->pitch_last > 180.0f)
    {
        quaternion->pitch_round_count--;
    }
    else if (quaternion->pitch - quaternion->pitch_last < -180.0f)
    {
        quaternion->pitch_round_count++;
    }
    quaternion->pitch_consequent = 360.0f * quaternion->pitch_round_count + quaternion->pitch;
    quaternion->pitch_last = quaternion->pitch;

    quaternion->update_count++;

#if IMU_NAN_DIAG
    if (!isfinite(quaternion->q[0]) || !isfinite(quaternion->q[1]) || !isfinite(quaternion->q[2]) || !isfinite(quaternion->q[3]) ||
        !isfinite(quaternion->yaw) || !isfinite(quaternion->pitch) || !isfinite(quaternion->roll) ||
        !isfinite(quaternion->accl_norm) || !isfinite(quaternion->gyro_norm))
    {
        fprintf(stderr,
                "[QEKF] state non-finite dt=%f q=[%f %f %f %f] rpy=[%f %f %f] acc_norm=%f gyro_norm=%f chi=%f MatStatus=%d\n",
                quaternion->dt,
                quaternion->q[0], quaternion->q[1], quaternion->q[2], quaternion->q[3],
                quaternion->roll, quaternion->pitch, quaternion->yaw,
                quaternion->accl_norm, quaternion->gyro_norm,
                quaternion->chisquare_data[0],
                quaternion->ekf.MatStatus);
    }
#endif
}

/**
 * @brief 更新线性化 F 中四元数/陀螺偏置耦合块，并对偏置协方差施加遗忘。
 * 归一化先验四元数后重算耦合项；偏置方差按 lambda 放大并限幅，避免过度收敛。
 *
 * @param kf
 */
static void QEKF_F_Linearization_P_Fading(Quaternion_DataTypeDef *quaternion)
{
    /* 归一化先验四元数，更新偏置状态对四元数模型的雅可比项，并施加遗忘因子。 */
    static float q0 = 0.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    static float qInvNorm = 0.0f;

    q0 = quaternion->ekf.xhatminus_data[0];
    q1 = quaternion->ekf.xhatminus_data[1];
    q2 = quaternion->ekf.xhatminus_data[2];
    q3 = quaternion->ekf.xhatminus_data[3];

    /* 先验四元数归一化；模长过小时回到单位四元数，避免零除。 */
    const float q2sum = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (q2sum > 1e-12f)
    {
        qInvNorm = Math_InvSqrt(q2sum);
        for (uint8_t i = 0; i < 4; i++)
        {
            quaternion->ekf.xhatminus_data[i] *= qInvNorm;
        }
    }
    else
    {
        quaternion->ekf.xhatminus_data[0] = 1.0f;
        quaternion->ekf.xhatminus_data[1] = 0.0f;
        quaternion->ekf.xhatminus_data[2] = 0.0f;
        quaternion->ekf.xhatminus_data[3] = 0.0f;
        quaternion->reset_count++;
    }
    /* F 为 6×6 行优先状态转移矩阵；星号标出与陀螺偏置相关的元素：
     *  0     1     2     3     4*     5*
     *  6     7     8     9    10*    11*
     * 12    13    14    15    16*    17*
     * 18    19    20    21    22*    23*
     * 24    25    26    27    28     29
     * 30    31    32    33    34     35
    */
    /* 四元数状态对陀螺偏置的线性化偏导写入 F 的右上耦合块。 */
    quaternion->ekf.F_data[4] = q1 * quaternion->dt / 2;
    quaternion->ekf.F_data[5] = q2 * quaternion->dt / 2;

    quaternion->ekf.F_data[10] = -q0 * quaternion->dt / 2;
    quaternion->ekf.F_data[11] = q3 * quaternion->dt / 2;

    quaternion->ekf.F_data[16] = -q3 * quaternion->dt / 2;
    quaternion->ekf.F_data[17] = -q0 * quaternion->dt / 2;

    quaternion->ekf.F_data[22] = q2 * quaternion->dt / 2;
    quaternion->ekf.F_data[23] = -q1 * quaternion->dt / 2;

    /* lambda 小于等于 1 时放大偏置协方差，给后续观测留出修正空间。 */
    quaternion->ekf.P_data[28] /= quaternion->lambda;
    quaternion->ekf.P_data[35] /= quaternion->lambda;

    LimitMax(quaternion->ekf.P_data[28], 10000);
    LimitMax(quaternion->ekf.P_data[35], 10000);
}

/**
 * @brief 在当前先验四元数处计算重力方向观测函数 h(x) 的雅可比矩阵 H。
 *
 * @param kf
 */
static void QEKF_SetH(Quaternion_DataTypeDef *quaternion)
{
    /* H 是重力方向观测函数对四元数状态的雅可比；偏置列保持为零。 */
    static float doubleq0 = 0.0f, doubleq1 = 0.0f, doubleq2 = 0.0f, doubleq3 = 0.0f;
    uint8_t sizeof_float = sizeof(float);
    /* H 为 3×6 观测雅可比矩阵，按行优先排列；最后两列（偏置状态）为零：
     *  0     1     2     3     4     5
     *  6     7     8     9    10    11
     * 12    13    14    15    16    17
    */
    /* 只观测四元数对应的三轴重力方向；偏置状态不直接进入 H。 */
    doubleq0 = 2 * quaternion->ekf.xhatminus_data[0];
    doubleq1 = 2 * quaternion->ekf.xhatminus_data[1];
    doubleq2 = 2 * quaternion->ekf.xhatminus_data[2];
    doubleq3 = 2 * quaternion->ekf.xhatminus_data[3];

    memset(quaternion->ekf.H_data, 0, sizeof_float * quaternion->ekf.zSize * quaternion->ekf.xhatSize);

    quaternion->ekf.H_data[0] = -doubleq2;
    quaternion->ekf.H_data[1] = doubleq3;
    quaternion->ekf.H_data[2] = -doubleq0;
    quaternion->ekf.H_data[3] = doubleq1;

    quaternion->ekf.H_data[6] = doubleq1;
    quaternion->ekf.H_data[7] = doubleq0;
    quaternion->ekf.H_data[8] = doubleq3;
    quaternion->ekf.H_data[9] = doubleq2;

    quaternion->ekf.H_data[12] = doubleq0;
    quaternion->ekf.H_data[13] = -doubleq1;
    quaternion->ekf.H_data[14] = -doubleq2;
    quaternion->ekf.H_data[15] = doubleq3;
}

/**
 * @brief 使用加速度方向和先验估计更新后验状态。
 * 先做卡方残差门控，再对可接受观测使用自适应 Kalman 增益；奇异或发散时回退预测值。
 *
 * @param kf
 */
static void QEKF_xhatUpdate(Quaternion_DataTypeDef *quaternion)
{
    /* 完成非线性观测更新：S、创新、卡方门控、自适应 K、状态和协方差修正。 */
    static float q0 = 0.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    uint8_t sizeof_float = sizeof(float);

    quaternion->ekf.MatStatus = M_T(&quaternion->ekf.HT, &quaternion->ekf.H); // z|x => x|z
    //printf("H:");
    //M_print(&quaternion->ekf.H);
    //printf("Pminus:");
    //M_print(&quaternion->ekf.Pminus);
    quaternion->ekf.temp_matrix1.row = quaternion->ekf.H.row;
    quaternion->ekf.temp_matrix1.column = quaternion->ekf.Pminus.column;
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.temp_matrix1, &quaternion->ekf.H, &quaternion->ekf.Pminus); // temp_matrix1 = H·P'(k)
    //printf("H·P'(k):");
    //M_print(&quaternion->ekf.temp_matrix1);
    quaternion->ekf.temp_matrix2.row = quaternion->ekf.temp_matrix1.row;
    quaternion->ekf.temp_matrix2.column = quaternion->ekf.HT.column;
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.temp_matrix2, &quaternion->ekf.temp_matrix1, &quaternion->ekf.HT); // temp_matrix2 = H·P'(k)·HT
    //printf("H·P'(k)·HT:");
    //M_print(&quaternion->ekf.temp_matrix2);
    quaternion->ekf.S.row = quaternion->ekf.R.row;
    quaternion->ekf.S.column = quaternion->ekf.R.column;
    quaternion->ekf.MatStatus = M_add(&quaternion->ekf.S, &quaternion->ekf.temp_matrix2, &quaternion->ekf.R); // S = H P'(k) HT + R

    /* 理论上 S 对称；平均对应项可减小浮点运算造成的非对称误差。 */
    {
        float *S = quaternion->ekf.S.data;
        const float s01 = 0.5f * (S[1] + S[3]);
        const float s02 = 0.5f * (S[2] + S[6]);
        const float s12 = 0.5f * (S[5] + S[7]);
        S[1] = S[3] = s01;
        S[2] = S[6] = s02;
        S[5] = S[7] = s12;
    }
    //printf("H P'(k) HT + R:");
    //M_print(&quaternion->ekf.S);
    /* 计算创新协方差 S 的逆；不可逆时只保留预测状态。 */
    quaternion->ekf.MatStatus = qekf_inv3x3(quaternion->ekf.temp_matrix2.data, quaternion->ekf.S.data);
    if (quaternion->ekf.MatStatus != 0)
    {
        /* S 奇异或病态时跳过观测更新，避免产生 Inf/NaN。 */
        memcpy(quaternion->ekf.xhat_data, quaternion->ekf.xhatminus_data, sizeof_float * quaternion->ekf.xhatSize);
        quaternion->ekf.SkipEq5 = 1;
        return;
    }
    //printf("inv(H·P'(k)·HT + R):");
    //M_print(&quaternion->ekf.temp_matrix2);

    q0 = quaternion->ekf.xhatminus_data[0];
    q1 = quaternion->ekf.xhatminus_data[1];
    q2 = quaternion->ekf.xhatminus_data[2];
    q3 = quaternion->ekf.xhatminus_data[3];

    quaternion->ekf.temp_vector1.row = quaternion->ekf.H.row;
    quaternion->ekf.temp_vector1.column = 1;

    quaternion->ekf.temp_vector_data1[0] = 2 * (q1 * q3 - q0 * q2);
    quaternion->ekf.temp_vector_data1[1] = 2 * (q0 * q1 + q2 * q3);
    quaternion->ekf.temp_vector_data1[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3; // temp_vector1 = h(xhat'(k))

    for (uint8_t i = 0; i < 3; i++)
    {
        float c = fabsf(quaternion->ekf.temp_vector_data1[i]);
        c = qekf_clampf(c, 0.0f, 1.0f);
        quaternion->orientation[i] = acosf(c);
    }

    quaternion->ekf.temp_vector2.row = quaternion->ekf.z.row;
    quaternion->ekf.temp_vector2.column = 1;
    quaternion->ekf.MatStatus = M_sub(&quaternion->ekf.temp_vector2, &quaternion->ekf.z, &quaternion->ekf.temp_vector1); // temp_vector2 = z(k) - h(xhat'(k))

    /* rᵀS⁻¹r 衡量本次加速度观测与预测重力方向是否相符。 */
    /* 计算 rᵀS⁻¹r；该标量用于判断加速度方向与预测重力是否相容。 */
    quaternion->ekf.temp_matrix1.row = quaternion->ekf.temp_vector2.row;
    quaternion->ekf.temp_matrix1.column = 1;
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.temp_matrix1, &quaternion->ekf.temp_matrix2, &quaternion->ekf.temp_vector2); // temp_matrix1 = inv(H·P'(k)·HT + R)·(z(k) - h(xhat'(k)))
    quaternion->ekf.temp_vector1.row = 1;
    quaternion->ekf.temp_vector1.column = quaternion->ekf.temp_vector2.row;
    quaternion->ekf.MatStatus = M_T(&quaternion->ekf.temp_vector1, &quaternion->ekf.temp_vector2); // temp_vector = z(k) - h(xhat'(k))'
    quaternion->ekf.MatStatus = M_mul(&quaternion->ChiSquare, &quaternion->ekf.temp_vector1, &quaternion->ekf.temp_matrix1);

    if (!qekf_isfinitef(quaternion->chisquare_data[0]))
    {
#if IMU_NAN_DIAG
        fprintf(stderr, "[QEKF] ChiSquare non-finite, skip update\n");
#endif
        memcpy(quaternion->ekf.xhat_data, quaternion->ekf.xhatminus_data, sizeof_float * quaternion->ekf.xhatSize);
        quaternion->ekf.SkipEq5 = 1;
        return;
    }
    /* 卡方值足够小时，认为滤波已进入或正在进入收敛状态。 */
    /* 小残差表示滤波进入收敛区；持续大残差时先冻结观测修正并统计异常。 */
    if (quaternion->chisquare_data[0] < 0.5f * quaternion->chisquare_test_threshold)
    {
        quaternion->converge_flag = 1;
    }
    /* 已收敛后若持续大残差，累计稳定状态下的异常次数并暂时冻结修正。 */
    if (quaternion->chisquare_data[0] > quaternion->chisquare_test_threshold && quaternion->converge_flag)
    {
        // if (quaternion->stable_flag)
        // {
        //     quaternion->error_count++;
        // }
        // else
        // {
        //     quaternion->error_count = 0;
        // }
        quaternion->error_count += quaternion->stable_flag;

        if (quaternion->error_count > 50)
        {
            quaternion->converge_flag = 0;
            quaternion->ekf.SkipEq5 = 0; // step-5 is cov mat P updating
        }
        else
        {
            //  xhat(k) = xhat'(k)
            //  P(k) = P'(k)
            memcpy(quaternion->ekf.xhat_data, quaternion->ekf.xhatminus_data, sizeof_float * quaternion->ekf.xhatSize);
            // memcpy(quaternion->ekf.P_data, quaternion->ekf.Pminus_data, sizeof_float * quaternion->ekf.xhatSize * quaternion->ekf.xhatSize);
            quaternion->ekf.SkipEq5 = 1; // part5 is P updating
            return;
        }
    }
    else
    { // if divergent or rk is not that big/acceptable,use adaptive gain
        /* 中等残差时按卡方值缩小增益，降低异常重力观测对姿态的拉动。 */
        /* 中等残差时缩放增益；较小残差恢复完整增益。 */
        if (quaternion->chisquare_data[0] > 0.1f * quaternion->chisquare_test_threshold && quaternion->converge_flag)
        {
            quaternion->gain_scale = (quaternion->chisquare_test_threshold - quaternion->chisquare_data[0]) / (0.9f * quaternion->chisquare_test_threshold);
        }
        else
        {
            quaternion->gain_scale = 1;
        }
        quaternion->error_count = 0;
        quaternion->ekf.SkipEq5 = 0;
    }

    /* K = P⁻HᵀS⁻¹；再分别缩放整体增益及偏置状态的观测修正量。 */
    /* 用 P⁻HᵀS⁻¹ 计算 Kalman 增益 K。 */
    quaternion->ekf.temp_matrix1.row = quaternion->ekf.Pminus.row;
    quaternion->ekf.temp_matrix1.column = quaternion->ekf.HT.column;
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.temp_matrix1, &quaternion->ekf.Pminus, &quaternion->ekf.HT); // temp_matrix1 = P'(k)·HT
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.K, &quaternion->ekf.temp_matrix1, &quaternion->ekf.temp_matrix2);

    /* 先按卡方值缩放全矩阵，再按姿态可观测程度调整偏置行增益。 */
    for (uint8_t i = 0; i < quaternion->ekf.K.row * quaternion->ekf.K.column; i++)
    {
        quaternion->ekf.K_data[i] *= quaternion->gain_scale;
    }
    for (uint8_t i = 4; i < quaternion->ekf.K.row; i++)
    {
        for (uint8_t j = 0; j < quaternion->ekf.K.column; j++)
        {
            quaternion->ekf.K_data[i * quaternion->ekf.K.column + j] *= quaternion->orientation[i - 4] / 1.5707963f; // 以 1 rad 为归一化参考。
        }
    }

    quaternion->ekf.temp_vector1.row = quaternion->ekf.K.row;
    quaternion->ekf.temp_vector1.column = 1;
    quaternion->ekf.MatStatus = M_mul(&quaternion->ekf.temp_vector1, &quaternion->ekf.K, &quaternion->ekf.temp_vector2); // temp_vector1 = K(k)·(z(k) - H·xhat'(k))

    if (quaternion->converge_flag)
    {
        for (uint8_t i = 4; i < 6; i++)
        {
            LimitMaxMin(quaternion->ekf.temp_vector1.data[i], 1e-2f * quaternion->dt, -1e-2f * quaternion->dt);
        }
    }

    quaternion->ekf.temp_vector1.data[3] = 0;
    quaternion->ekf.MatStatus = M_add(&quaternion->ekf.xhat, &quaternion->ekf.xhatminus, &quaternion->ekf.temp_vector1);

    KF_P_Update(&quaternion->ekf);
}

/**
 * @brief 初始化四元数 EKF 与参考噪声参数。
 * @param[in] process_noise1 四元数过程噪声参数
 * @param[in] process_noise2 陀螺偏置过程噪声参数
 * @param[in] measure_noise 加速度方向观测噪声
 * @param[in] lambda 偏置协方差遗忘因子
 * @param[in] lpf 加速度低通时间常数参数；非正值保留不滤波行为
 */
uint8_t QEKF_Init(Quaternion_DataTypeDef *quaternion, float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf)
{
    /* 初始化状态向量、噪声矩阵、初始协方差和三轴加速度滤波器。 */
    if (quaternion == NULL) return 0U;
    quaternion->init_flag = 0U;
    quaternion->Q1 = process_noise1;
    quaternion->Q2 = process_noise2;
    quaternion->R = measure_noise;
    quaternion->chisquare_test_threshold = 1e-8;
    quaternion->converge_flag = 0;
    quaternion->error_count = 0;
    quaternion->update_count = 0;
    quaternion->reset_count = 0U;
    LimitMax(lambda, 1);
    quaternion->lambda = lambda;
    quaternion->accLPFcoef = lpf;

    /* 初始化三轴二阶 IIR；为兼容移植参数，lpf<=0 时设为不滤波。 */
    float accel_cutoff_hz = 0.0f;
    if (quaternion->accLPFcoef > 0.0f)
    {
        accel_cutoff_hz = 1.0f / (2.0f * PI * quaternion->accLPFcoef);
    }
    for (uint8_t i = 0; i < 3; i++)
    {
        Filter_IIRLowpassN_Init(accel_cutoff_hz, 2, &quaternion->accel_lpf_iir2[i]);
    }

    if (!KF_Init(&quaternion->ekf, 6, 0, 3)) return 0U;
    Matrix_gen(&quaternion->ChiSquare, 1, 1, (float *)quaternion->chisquare_data);

    quaternion->ekf.xhat_data[0] = 1;
    quaternion->ekf.xhat_data[1] = 0;
    quaternion->ekf.xhat_data[2] = 0;
    quaternion->ekf.xhat_data[3] = 0;

    quaternion->ekf.SkipEq3 = 1;
    quaternion->ekf.SkipEq4 = 1;

    memcpy(quaternion->ekf.F_data, QEKF_F, sizeof(QEKF_F));
    memcpy(quaternion->ekf.P_data, QEKF_P, sizeof(QEKF_P));
    quaternion->init_flag = 1U;
    return 1U;
}
