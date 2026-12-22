/*
 * @Project: Infantry Code
 *
 * @Author: GDDG08
 * @Date: 2021-12-31 17:37:14
 * @LastEditors: Hatrix
 * @LastEditTime: 2024-07-25 10:57:48
 */

#ifndef ALG_QEKF_H
#define ALG_QEKF_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "alg_kf.h"
#include "lib_filter.h"

    /*
     * 四元数扩展 Kalman 滤波器（QEKF）的状态与诊断量。
     * ekf.xhat 的六个状态依次为 q0、q1、q2、q3、gyro_bias_x、gyro_bias_y；
     * 当前移植实现将 Z 轴陀螺偏置固定为 0。加速度观测为机体系三轴单位方向。
     */
    typedef struct
    {
        float roll;
        float pitch;
        float yaw;

        float q[4];
        float accel[3];
        float gyro[3];
        float gyro_bias[3];
        float orientation[3];

        KF_DataTypeDef ekf;
        uint8_t init_flag;
        uint8_t converge_flag;
        uint8_t stable_flag;
        uint64_t error_count;
        uint64_t update_count;

        float Q1; /* 四元数状态过程噪声密度，构造 Q 时乘以 dt。 */
        float Q2; /* 陀螺偏置状态过程噪声密度，构造 Q 时乘以 dt。 */
        float R;  /* 三轴加速度方向观测的对角噪声。 */

        float dt;
        float lambda;
        float accLPFcoef;
        float gyro_norm;
        float accl_norm;
        float gain_scale; /* 卡方检验后的自适应观测增益缩放系数。 */

        /* 加速度三轴各自使用的二阶 IIR 低通滤波器状态。 */
        Filter_IIRLowpassN_TypeDef accel_lpf_iir2[3];

        int16_t yaw_round_count;
        float yaw_consequent;
        float yaw_last;

        int16_t roll_round_count;
        float roll_consequent;
        float roll_last;

        int16_t pitch_round_count;
        float pitch_consequent;
        float pitch_last;

        Matrix ChiSquare;
        float chisquare_data[1];
        float chisquare_test_threshold;
    } Quaternion_DataTypeDef;

    /* 输入角速度 rad/s、加速度 m/s² 和实际采样间隔 s；use_imu=0 时只做预测。 */
    void QEKF_Update(Quaternion_DataTypeDef *quaternion, float gx, float gy, float gz, float ax, float ay, float az, float dt, uint8_t use_imu);
    static void QEKF_F_Linearization_P_Fading(Quaternion_DataTypeDef *quaternion);
    static void QEKF_SetH(Quaternion_DataTypeDef *quaternion);
    static void QEKF_xhatUpdate(Quaternion_DataTypeDef *quaternion);

    /* 配置噪声、协方差衰减和加速度低通；成功返回 1。 */
    uint8_t QEKF_Init(Quaternion_DataTypeDef *quaternion, float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf);

#endif

#ifdef __cplusplus
}
#endif
