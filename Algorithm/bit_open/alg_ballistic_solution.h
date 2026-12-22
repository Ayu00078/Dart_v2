#ifndef ALG_BALLISTIC_SOLUTION_H
#define ALG_BALLISTIC_SOLUTION_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

#include "alg_kf.h"
#include "ins.h"
#include "lib_filter.h"

#define ACC_LP_CUTOFF_FRQ_HZ 50.0f
#define BALLISTIC_SHOOTING_SPEED_MPS 16.0f
#define BALLISTIC_SHOOTING_INIT_HORIZONTAL_OFFSET_DEG 0.0f
#define BALLISTIC_SHOOTING_INIT_VERTICAL_OFFSET_DEG 0.0f

/*
 * 包含飞镖朝向与速度方向估计（只估计方向，不估计速度大小）。
 * 坐标约定：欧拉角按 yaw(Z) -> pitch(X) -> roll(Y) 组合，角度单位为度；
 * 加速度按同一姿态从机体系变换到导航系；use_imu 非零时补偿导航系 +Z 重力。
 */
typedef struct
{
	float face_dir_nav[3];      // 机体系 +Y 朝向在导航系中的单位向量。
	float face_horizontal_angle; // 朝向水平角 atan2(x,y)，导航 +Y 为零度，单位度。
	float face_vertical_angle;   // 朝向相对 XY 平面的仰角，单位度。
	float face_horizontal_angle_cont; // 展开后的连续水平角，避免跨越 ±180° 时跳变。
	float face_vertical_angle_cont;   // 展开后的连续垂直角，单位度。
	float omega_face_horizontal; // 朝向水平角速度，单位度/秒。
	float omega_face_vertical;   // 朝向垂直角速度，单位度/秒。
	float vel_dir_nav[3];       // 滤波估计的导航系速度方向单位向量。
	float vel_horizontal_angle;  // 速度水平角 atan2(x,y)，导航 +Y 为零度，单位度。
	float vel_vertical_angle;    // 速度相对 XY 平面的仰角，单位度。
	float vel_horizontal_angle_cont; // 展开后的连续速度水平角，单位度。
	float omega_vel_horizontal;  // 速度水平角变化率，单位度/秒。
	float omega_vel_vertical;    // 速度垂直角变化率，单位度/秒。
	float vel_face_horizontal_angle_diff; // 连续速度水平角减连续朝向水平角，单位度。
	float vel_face_vertical_angle_diff;   // 速度垂直角减朝向垂直角，单位度。
	float shooting_speed;        // 使用 omega=a_perp/v 估算方向变化时采用的速度，单位 m/s。

	float accel_nav[3];         // 原始加速度从机体系旋转到导航系后的结果。
	float accel_lin_nav[3];     // 可选重力补偿后的导航系线加速度。
	float accel_horizontal;     // 水平加速度分量，按当前算法的标量投影定义。
	float accel_vertical;       // 垂直加速度分量，按当前算法的标量投影定义。
	float accel_horizontal_filtered; // 目标有效且处于发射时的水平加速度滤波结果。
	float accel_vertical_filtered;   // 目标有效且处于发射时的垂直加速度滤波结果。

	Filter_Lowpass_TypeDef acc_lp_horizontal; // 水平加速度一阶低通状态。
	Filter_Lowpass_TypeDef acc_lp_vertical;   // 垂直加速度一阶低通状态。

	float gyro_nav[3];          // 机体系角速度变换到导航系后的分量，单位沿用 INS。
	float R_nb[9];              // 机体系到导航系的行优先旋转矩阵。

	KF_DataTypeDef vel_dir_kf;  // 三状态随机游走 Kalman 滤波器，用于平滑方向观测。
	uint8_t kf_inited;
	uint8_t face_angle_cont_inited;
	uint8_t vel_angle_cont_inited;
	uint8_t shooting_speed_inited;

	float q;                    // 过程噪声密度，更新时按实际 dt 缩放。
	float r;                    // 方向观测噪声。
} Alg_BallisticDirTypeDef;

void alg_ballistic_mat3_T_mul_vec3(const float R[9], const float v[3], float out[3]);
void alg_ballistic_reset_shooting_speed(Alg_BallisticDirTypeDef *dir);

uint8_t Alg_BallisticDir_Init(Alg_BallisticDirTypeDef *dir, float q, float r);
void Alg_BallisticDir_UpdateFromINS(Alg_BallisticDirTypeDef *dir, const INS_DataTypeDef *ins, uint8_t use_imu);

/* 假设机体滚转角速度为零，把朝向水平/垂直角速度反解为 IMU 偏航/俯仰角速度。
 * 成功返回 0；映射接近奇异或参数无效时返回非零值。
 */
int Alg_BallisticDir_InversePlaneOmegaToImuYawPitch(const Alg_BallisticDirTypeDef *dir,
													  float omega_face_vertical_deg_s,
													  float omega_face_horizontal_deg_s,
													  float *imu_yaw_deg_s,
													  float *imu_pitch_deg_s);

#ifdef __cplusplus
}
#endif

#endif
