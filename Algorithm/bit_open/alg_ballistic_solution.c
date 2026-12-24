/* 本文件把 INS 状态转换为飞镖朝向、速度方向及其角速度估计。 */
#include "alg_ballistic_solution.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include "FSM_Config.h"

extern FSM_ShootingConfigTypeDef shooting_fsm;

#include "lib_math.h" // PI

static float alg_ballistic_norm3(const float v[3])
{
	/* 三轴向量欧氏模；这里用于方向有效性判断及归一化。 */
	return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void alg_ballistic_normalize3(float v[3])
{
	/* 零附近向量保持原值，避免除以接近零的模长。 */
	const float n = alg_ballistic_norm3(v);
	if (n > 1e-6f)
	{
		v[0] /= n;
		v[1] /= n;
		v[2] /= n;
	}
}

/* 按 Z-X-Y 欧拉顺序构造机体系到导航系旋转矩阵，输入角度单位为度。 */
static void alg_ballistic_rotmat_zxy_deg(float yaw_deg, float pitch_deg, float roll_deg, float R_nb[9])
{
	/* 将欧拉角转成机体系到导航系的旋转矩阵，角度输入为度。 */
	const float yaw = yaw_deg * (PI / 180.0f);
	const float pitch = pitch_deg * (PI / 180.0f);
	const float roll = roll_deg * (PI / 180.0f);

	const float cpsi = cosf(yaw);
	const float spsi = sinf(yaw);
	const float cphi = cosf(roll);
	const float sphi = sinf(roll);
	const float cth = cosf(pitch);
	const float sth = sinf(pitch);

	/* 总变换为 Rz(yaw)·Rx(pitch)·Ry(roll)，矩阵采用行优先存储。 */
	R_nb[0] = cpsi * cphi - spsi * sth * sphi;
	R_nb[1] = -spsi * cth;
	R_nb[2] = cpsi * sphi + spsi * sth * cphi;

	R_nb[3] = spsi * cphi + cpsi * sth * sphi;
	R_nb[4] = cpsi * cth;
	R_nb[5] = spsi * sphi - cpsi * sth * cphi;

	R_nb[6] = -cth * sphi;
	R_nb[7] = sth;
	R_nb[8] = cth * cphi;
}

static void alg_ballistic_mat3_mul_vec3(const float R[9], const float v[3], float out[3])
{
	/* 按行优先矩阵计算导航系向量 Rv。 */
	out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
	out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
	out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

void alg_ballistic_mat3_T_mul_vec3(const float R[9], const float v[3], float out[3])
{
	/* 计算 Rᵀv，常用于把导航系重力投影回机体系。 */
	out[0] = R[0] * v[0] + R[3] * v[1] + R[6] * v[2];
	out[1] = R[1] * v[0] + R[4] * v[1] + R[7] * v[2];
	out[2] = R[2] * v[0] + R[5] * v[1] + R[8] * v[2];
}

static void alg_ballistic_vec_to_hv_deg(const float v[3], float *h_deg, float *v_deg)
{
	/* 水平零度沿导航 +Y，水平正向由 atan2(x,y) 决定；俯仰相对 XY 面。 */
	const float h_rad = atan2f(v[0], v[1]);
	const float xy = sqrtf(v[0] * v[0] + v[1] * v[1]);
	const float v_rad = atan2f(v[2], xy);

	if (h_deg)
	{
		*h_deg = h_rad * (180.0f / PI);
	}
	if (v_deg)
	{
		*v_deg = v_rad * (180.0f / PI);
	}
}

static void alg_ballistic_hv_deg_to_vec(float h_deg, float v_deg, float out[3])
{
	/* 将水平/垂直角还原为导航系单位方向向量。 */
	const float h_rad = h_deg * (PI / 180.0f);
	const float v_rad = v_deg * (PI / 180.0f);
	const float cv = cosf(v_rad);

	out[0] = sinf(h_rad) * cv;
	out[1] = cosf(h_rad) * cv;
	out[2] = sinf(v_rad);
	alg_ballistic_normalize3(out);
}

static void alg_ballistic_cross3(const float a[3], const float b[3], float out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

static void alg_ballistic_face_hv_angle_rates_rad_s(const float face_dir_nav[3],
										const float omega_nav_rad_s[3],
										float *horizontal_dot_rad_s,
										float *vertical_dot_rad_s)
{
	/* 先用 u_dot=omega×u 得到方向导数，再对 atan2 角度公式求导。 */
	/* face_dir_nav 应为单位向量；刚体转动满足 u_dot = omega × u。 */
	float u_dot[3];
	alg_ballistic_cross3(omega_nav_rad_s, face_dir_nav, u_dot);

	const float x = face_dir_nav[0];
	const float y = face_dir_nav[1];
	const float z = face_dir_nav[2];

	const float x_dot = u_dot[0];
	const float y_dot = u_dot[1];
	const float z_dot = u_dot[2];

	/* 水平角 psi=atan2(x,y)，分母趋近零时不计算不可用的角速度。 */
	const float denom_h = x * x + y * y;
	float psi_dot = 0.0f;
	if (denom_h > 1e-12f)
	{
		psi_dot = (x_dot * y - y_dot * x) / denom_h;
	}

	/* 垂直角 theta=atan2(z,sqrt(x²+y²))，在极点附近保护水平模长。 */
	const float a2 = x * x + y * y;
	const float a = sqrtf(a2);
	const float denom_theta = a2 + z * z;

	float theta_dot = 0.0f;
	if (denom_theta > 1e-12f)
	{
		const float a_safe = (a > 1e-6f) ? a : 1e-6f;
		const float a_dot = (x * x_dot + y * y_dot) / a_safe;
		theta_dot = (a * z_dot - z * a_dot) / denom_theta;
	}

	if (horizontal_dot_rad_s)
	{
		*horizontal_dot_rad_s = psi_dot;
	}
	if (vertical_dot_rad_s)
	{
		*vertical_dot_rad_s = theta_dot;
	}
}

static void alg_ballistic_face_hv_angle_rates_deg_s(const float face_dir_nav[3],
									const float gyro_nav_deg_s[3],
									float *omega_horizontal_deg_s,
									float *omega_vertical_deg_s)
{
	const float omega_rad[3] = {
		gyro_nav_deg_s[0] * (PI / 180.0f),
		gyro_nav_deg_s[1] * (PI / 180.0f),
		gyro_nav_deg_s[2] * (PI / 180.0f),
	};

	float horizontal_dot = 0.0f;
	float vertical_dot = 0.0f;
	alg_ballistic_face_hv_angle_rates_rad_s(face_dir_nav, omega_rad, &horizontal_dot, &vertical_dot);

	if (omega_horizontal_deg_s)
	{
		*omega_horizontal_deg_s = horizontal_dot * (180.0f / PI);
	}
	if (omega_vertical_deg_s)
	{
		*omega_vertical_deg_s = vertical_dot * (180.0f / PI);
	}
}

static float alg_ballistic_wrap_deg_180(float a)
{
	/* 归一化角度差，避免跨越 ±180° 时把小变化误认为整圈跳变。 */
	/* 将角度折返到 (-180°,180°]，供相邻角度差消除整圈跳变。 */
	while (a > 180.0f)
	{
		a -= 360.0f;
	}
	while (a <= -180.0f)
	{
		a += 360.0f;
	}
	return a;
}

static void alg_ballistic_update_velocity_angle_outputs(Alg_BallisticDirTypeDef *dir)
{
	/* 从滤波后的方向向量刷新角度、连续水平角及速度/朝向夹角。 */
	alg_ballistic_vec_to_hv_deg(dir->vel_dir_nav, &dir->vel_horizontal_angle, &dir->vel_vertical_angle);

	if (!dir->vel_angle_cont_inited)
	{
		dir->vel_horizontal_angle_cont = dir->vel_horizontal_angle;
		dir->vel_angle_cont_inited = 1;
	}
	else
	{
		const float h_ref = alg_ballistic_wrap_deg_180(dir->vel_horizontal_angle_cont);
		float dh = dir->vel_horizontal_angle - h_ref;
		if (dh > 180.0f)
		{
			dh -= 360.0f;
		}
		else if (dh < -180.0f)
		{
			dh += 360.0f;
		}
		dir->vel_horizontal_angle_cont += dh;
	}

	dir->vel_face_horizontal_angle_diff =
		alg_ballistic_wrap_deg_180(dir->vel_horizontal_angle_cont - dir->face_horizontal_angle_cont);
	dir->vel_face_vertical_angle_diff =
		alg_ballistic_wrap_deg_180(dir->vel_vertical_angle - dir->face_vertical_angle);
}

static void alg_ballistic_update_velocity_angle_rates(Alg_BallisticDirTypeDef *dir,
													  float prev_h_cont,
													  float prev_v,
													  float dt)
{
	/* 用相邻方向角差除以实际 dt 得到角速率，时间过短时输出零。 */
	if (dt > 1e-6f)
	{
		dir->omega_vel_horizontal = (dir->vel_horizontal_angle_cont - prev_h_cont) / dt;
		dir->omega_vel_vertical =
			alg_ballistic_wrap_deg_180(dir->vel_vertical_angle - prev_v) / dt;
	}
	else
	{
		dir->omega_vel_horizontal = 0.0f;
		dir->omega_vel_vertical = 0.0f;
	}
}

void alg_ballistic_reset_shooting_speed(Alg_BallisticDirTypeDef *dir)
{
	/* 发射状态刚开始时，按配置初始偏角重置速度方向和标称速度。 */
	if (dir == NULL)
	{
		return;
	}

	const float vel_h =
		dir->face_horizontal_angle_cont + BALLISTIC_SHOOTING_INIT_HORIZONTAL_OFFSET_DEG;
	const float vel_v =
		dir->face_vertical_angle + BALLISTIC_SHOOTING_INIT_VERTICAL_OFFSET_DEG;

	alg_ballistic_hv_deg_to_vec(vel_h, vel_v, dir->vel_dir_nav);
	dir->shooting_speed = BALLISTIC_SHOOTING_SPEED_MPS;
	dir->vel_angle_cont_inited = 0;
	alg_ballistic_update_velocity_angle_outputs(dir);
	dir->omega_vel_horizontal = 0.0f;
	dir->omega_vel_vertical = 0.0f;
	dir->shooting_speed_inited = 1;
}

uint8_t Alg_BallisticDir_Init(Alg_BallisticDirTypeDef *dir, float q, float r)
{
	/* 准备方向状态、三维随机游走 KF 以及水平/垂直加速度低通器。 */
	if (dir == NULL)
	{
		return 0U;
	}

	memset(dir, 0, sizeof(*dir));
	dir->q = q;
	dir->r = r;

	/* 默认朝向沿导航 +Y，初始速度方向沿导航 +X。 */
	dir->face_dir_nav[1] = 1.0f;
	dir->vel_dir_nav[0] = 1.0f;
	alg_ballistic_vec_to_hv_deg(dir->face_dir_nav, &dir->face_horizontal_angle, &dir->face_vertical_angle);
	dir->face_horizontal_angle_cont = dir->face_horizontal_angle;
	dir->face_vertical_angle_cont = dir->face_vertical_angle;
	alg_ballistic_vec_to_hv_deg(dir->vel_dir_nav, &dir->vel_horizontal_angle, &dir->vel_vertical_angle);
	dir->vel_horizontal_angle_cont = dir->vel_horizontal_angle;
	dir->shooting_speed = BALLISTIC_SHOOTING_SPEED_MPS;

	/* 三状态、三观测、无控制输入；先清零结构，保证可选控制指针保持 NULL。 */
	memset(&dir->vel_dir_kf, 0, sizeof(dir->vel_dir_kf));
	if (!KF_Init(&dir->vel_dir_kf, 3, 0, 3)) return 0U;

	// F = I, H = I
	for (int i = 0; i < 3; i++)
	{
		dir->vel_dir_kf.F_data[i * 3 + i] = 1.0f;
		dir->vel_dir_kf.H_data[i * 3 + i] = 1.0f;

		/* 初始方向协方差设为中等不确定度，允许首批观测修正状态。 */
		dir->vel_dir_kf.P_data[i * 3 + i] = 1.0f;
		dir->vel_dir_kf.Q_data[i * 3 + i] = q;
		dir->vel_dir_kf.R_data[i * 3 + i] = r;
	}

	dir->kf_inited = 0;
	dir->face_angle_cont_inited = 0;
	dir->vel_angle_cont_inited = 0;
	dir->shooting_speed_inited = 0;

	Filter_Lowpass_Init(ACC_LP_CUTOFF_FRQ_HZ, &dir->acc_lp_horizontal);
	Filter_Lowpass_Init(ACC_LP_CUTOFF_FRQ_HZ, &dir->acc_lp_vertical);
	return 1U;
}

uint8_t last_is_weightlessness = 0;
extern uint8_t shooting_start_state;

void Alg_BallisticDir_UpdateFromINS(Alg_BallisticDirTypeDef *dir, const INS_DataTypeDef *ins, uint8_t use_imu)
{
	/* 输入姿态、角速度和加速度，更新朝向；发射时积分速度方向，其他时段滤波估计。 */
	if (dir == NULL || ins == NULL)
	{
		return;
	}

	float R_nb[9];
	/* 姿态旋转顺序与矩阵构造一致：yaw(Z) -> pitch(X) -> roll(Y)。 */
	alg_ballistic_rotmat_zxy_deg(ins->yaw, ins->pitch, ins->roll, R_nb);
	memcpy(dir->R_nb, R_nb, sizeof(R_nb));

	/* 镖体朝向约定为机体系 +Y，因此取 R_nb 第二列并归一化。 */
	dir->face_dir_nav[0] = R_nb[1];
	dir->face_dir_nav[1] = R_nb[4];
	dir->face_dir_nav[2] = R_nb[7];
	alg_ballistic_normalize3(dir->face_dir_nav);

	alg_ballistic_vec_to_hv_deg(dir->face_dir_nav, &dir->face_horizontal_angle, &dir->face_vertical_angle);

	/* 原始线加速度由机体系旋转到导航系；角速度使用同一姿态变换。 */
	alg_ballistic_mat3_mul_vec3(R_nb, ins->accel, dir->accel_nav);

	/* 把机体系角速度旋转到导航系，再由方向导数计算朝向角速度。 */
	alg_ballistic_mat3_mul_vec3(R_nb, ins->gyro, dir->gyro_nav);
	alg_ballistic_face_hv_angle_rates_deg_s(dir->face_dir_nav, dir->gyro_nav,
									  &dir->omega_face_horizontal, &dir->omega_face_vertical);

	/* 检测单圈角的 ±180° 跳变并累加连续角；水平角尤其需要此处理。 */
	if (!dir->face_angle_cont_inited)
	{
		dir->face_horizontal_angle_cont = dir->face_horizontal_angle;
		dir->face_vertical_angle_cont = dir->face_vertical_angle;
		dir->face_angle_cont_inited = 1;
	}
	else
	{
		const float h_ref = alg_ballistic_wrap_deg_180(dir->face_horizontal_angle_cont);
		float dh = dir->face_horizontal_angle - h_ref;
		if (dh > 180.0f)
		{
			dh -= 360.0f;
		}
		else if (dh < -180.0f)
		{
			dh += 360.0f;
		}
		dir->face_horizontal_angle_cont += dh;

		const float v_ref = alg_ballistic_wrap_deg_180(dir->face_vertical_angle_cont);
		float dv = dir->face_vertical_angle - v_ref;
		if (dv > 180.0f)
		{
			dv -= 360.0f;
		}
		else if (dv < -180.0f)
		{
			dv += 360.0f;
		}
		dir->face_vertical_angle_cont += dv;
	}

	if (use_imu)
	{
		/* 从机体系原始加速度减去投影重力，再变换回导航系得到线加速度。 */
		/* 重力假定在导航系为 [0,0,g]；先用 R_nbᵀ 投影到机体系并从传感器值扣除，
		 * 再用 R_nb 转回导航系，得到线加速度。
		 */
		const float g_nav[3] = {0.0f, 0.0f, GRAVITY};
		float g_body[3];
		alg_ballistic_mat3_T_mul_vec3(R_nb, g_nav, g_body);

		float a_lin_body[3] = {ins->accel[0] - g_body[0],
							  ins->accel[1] - g_body[1],
							  ins->accel[2] - g_body[2]};
		alg_ballistic_mat3_mul_vec3(R_nb, a_lin_body, dir->accel_lin_nav);
	}
	else
	{
		/* 未请求重力补偿时，线加速度字段直接沿用原始导航系加速度。 */
		dir->accel_lin_nav[0] = dir->accel_nav[0];
		dir->accel_lin_nav[1] = dir->accel_nav[1];
		dir->accel_lin_nav[2] = dir->accel_nav[2];
	}

	/* 额外计算控制律使用的水平/垂直标量加速度投影。 */
	float cos_roll = cosf(ins->roll * (PI / 180.0f));
	float sin_roll = sinf(ins->roll * (PI / 180.0f));
	dir->accel_horizontal = cos_roll * ins->accel[X_AXIS] + sin_roll * ins->accel[Z_AXIS];
	dir->accel_vertical = cos_roll * ins->accel[Z_AXIS] - sin_roll * ins->accel[X_AXIS];

	/* 只有目标有效且处于发射状态才输出滤波加速度；退出时清空滤波历史。 */
	if(shooting_fsm.get_target_state == GetTarget && shooting_fsm.shooting_state == SHOOTING)
	{
		/* 低通接口与新 PID 共用调用方步长；此遗留弹道模块不参与当前控制路径。 */
		float filter_dt = (ins->update_dt > 0.0f) ? ins->update_dt : 0.001f;
		if (!(filter_dt <= 0.02f)) filter_dt = 0.02f;
		dir->accel_horizontal_filtered =
			Filter_Lowpass(dir->accel_horizontal, &dir->acc_lp_horizontal, filter_dt);
		dir->accel_vertical_filtered =
			Filter_Lowpass(dir->accel_vertical, &dir->acc_lp_vertical, filter_dt);
	}
	else
	{
		dir->accel_horizontal_filtered = 0.0f;
		dir->accel_vertical_filtered = 0.0f;
		Filter_Lowpass_Init(ACC_LP_CUTOFF_FRQ_HZ, &dir->acc_lp_horizontal);
		Filter_Lowpass_Init(ACC_LP_CUTOFF_FRQ_HZ, &dir->acc_lp_vertical);
	}

	if (shooting_fsm.shooting_state == SHOOTING)
	{
		/* 发射阶段按 a_perp/v 改变方向；平行加速度不改变速度方向。 */
		if (shooting_start_state == 3 && !dir->shooting_speed_inited)
		{
			alg_ballistic_reset_shooting_speed(dir);
			// 保留原移植代码中的历史调试标记，不参与运行逻辑。
			return;
		}

		float dt = (ins->update_dt > 0.0f) ? ins->update_dt : 0.001f;
		if (dt > 0.02f)
		{
			dt = 0.02f;
		}

		float speed = dir->shooting_speed;
		if (!(speed > 1e-3f))
		{
			speed = BALLISTIC_SHOOTING_SPEED_MPS;
			dir->shooting_speed = speed;
		}

		const float prev_h_cont = dir->vel_horizontal_angle_cont;
		const float prev_v = dir->vel_vertical_angle;
		const float accel_for_velocity[3] = {
			dir->accel_lin_nav[0],
			dir->accel_lin_nav[1],
			dir->accel_lin_nav[2] - (use_imu ? 0.0f : GRAVITY),
		};
		const float a_parallel =
			accel_for_velocity[0] * dir->vel_dir_nav[0] +
			accel_for_velocity[1] * dir->vel_dir_nav[1] +
			accel_for_velocity[2] * dir->vel_dir_nav[2];
		const float a_perp[3] = {
			accel_for_velocity[0] - a_parallel * dir->vel_dir_nav[0],
			accel_for_velocity[1] - a_parallel * dir->vel_dir_nav[1],
			accel_for_velocity[2] - a_parallel * dir->vel_dir_nav[2],
		};

		dir->vel_dir_nav[0] += (a_perp[0] / speed) * dt;
		dir->vel_dir_nav[1] += (a_perp[1] / speed) * dt;
		dir->vel_dir_nav[2] += (a_perp[2] / speed) * dt;
		alg_ballistic_normalize3(dir->vel_dir_nav);
		alg_ballistic_update_velocity_angle_outputs(dir);
		alg_ballistic_update_velocity_angle_rates(dir, prev_h_cont, prev_v, dt);
		return;
	}
	else
	{
		last_is_weightlessness = 0;
		dir->shooting_speed_inited = 0;
		dir->omega_vel_horizontal = 0.0f;
		dir->omega_vel_vertical = 0.0f;
	}

	/* 非发射阶段以线加速度方向作为观测，供随机游走 KF 平滑。 */
	const float a_norm = alg_ballistic_norm3(dir->accel_lin_nav);
	if (!(a_norm > 1e-4f))
	{
		/* 加速度模长太小时方向对噪声敏感，本次不更新方向滤波器。 */
		return;
	}

	float z_dir[3] = {dir->accel_lin_nav[0] / a_norm,
					  dir->accel_lin_nav[1] / a_norm,
					  dir->accel_lin_nav[2] / a_norm};

	if (!dir->kf_inited)
	{
		/* 第一条有效方向观测直接设为初值，避免滤波器从零向量慢速收敛。 */
		/* 首条有效方向直接初始化状态和输出，避免从零向量开始缓慢收敛。 */
		memcpy(dir->vel_dir_kf.xhat_data, z_dir, sizeof(z_dir));
		memcpy(dir->vel_dir_kf.FilteredValue, z_dir, sizeof(z_dir));
		dir->vel_dir_nav[0] = z_dir[0];
		dir->vel_dir_nav[1] = z_dir[1];
		dir->vel_dir_nav[2] = z_dir[2];
		alg_ballistic_update_velocity_angle_outputs(dir);
		dir->kf_inited = 1;
		return;
	}

	/* 过程噪声按实际 dt 缩放，使不同 IMU 更新频率下的模型噪声含义接近。 */
	const float dt = (ins->update_dt > 0.0f) ? ins->update_dt : 0.001f;
	const float q_dt = dir->q * dt;
	for (int i = 0; i < 3; i++)
	{
		dir->vel_dir_kf.Q_data[i * 3 + i] = q_dt;
		dir->vel_dir_kf.R_data[i * 3 + i] = dir->r;
		dir->vel_dir_kf.MeasureVector[i] = z_dir[i];
	}

	KF_Update(&dir->vel_dir_kf);

	dir->vel_dir_nav[0] = dir->vel_dir_kf.FilteredValue[0];
	dir->vel_dir_nav[1] = dir->vel_dir_kf.FilteredValue[1];
	dir->vel_dir_nav[2] = dir->vel_dir_kf.FilteredValue[2];
	alg_ballistic_normalize3(dir->vel_dir_nav);
	alg_ballistic_update_velocity_angle_outputs(dir);
}

int Alg_BallisticDir_InversePlaneOmegaToImuYawPitch(const Alg_BallisticDirTypeDef *dir,
													  float omega_face_vertical_deg_s,
													  float omega_face_horizontal_deg_s,
													  float *imu_yaw_deg_s,
													  float *imu_pitch_deg_s)
{
	/* 已知期望的朝向水平/垂直角速度，假设机体滚转角速度为零，反解机体俯仰/偏航。 */
	if (dir == NULL || imu_yaw_deg_s == NULL || imu_pitch_deg_s == NULL)
	{
		return -1;
	}

	/* 假设机体滚转角速度为零，仅用机体 X 轴俯仰率与 Z 轴偏航率构成未知量；
	 * 导航系角速度由 omega_nav = R_nb·omega_body 得到。
	 */
	const float col_x[3] = {dir->R_nb[0], dir->R_nb[3], dir->R_nb[6]};
	const float col_z[3] = {dir->R_nb[2], dir->R_nb[5], dir->R_nb[8]};

	/* 先将期望朝向角速度从度/秒换成弧度/秒参与线性方程求解。 */
	const float vertical_dot = omega_face_vertical_deg_s * (PI / 180.0f);
	const float horizontal_dot = omega_face_horizontal_deg_s * (PI / 180.0f);

	/* 建立 [水平角速度;垂直角速度]=M·[机体俯仰率;机体偏航率] 的 2×2 映射。 */
	float m11 = 0.0f, m21 = 0.0f;
	float m12 = 0.0f, m22 = 0.0f;
	alg_ballistic_face_hv_angle_rates_rad_s(dir->face_dir_nav, col_x, &m11, &m21);
	alg_ballistic_face_hv_angle_rates_rad_s(dir->face_dir_nav, col_z, &m12, &m22);

	const float det = m11 * m22 - m12 * m21;
	/* 姿态接近几何奇异位形时 2×2 映射不可稳定求逆，返回错误并清零输出。 */
	if (fabsf(det) < 1e-6f)
	{
		*imu_yaw_deg_s = 0.0f;
		*imu_pitch_deg_s = 0.0f;
		return -2;
	}

	const float pitch_rate = (horizontal_dot * m22 - m12 * vertical_dot) / det;
	const float yaw_rate = (m11 * vertical_dot - horizontal_dot * m21) / det;

	*imu_pitch_deg_s = pitch_rate * (180.0f / PI);
	*imu_yaw_deg_s = yaw_rate * (180.0f / PI);
	return 0;
}
