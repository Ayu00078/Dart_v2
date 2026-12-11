// This file implements ballistic solution algorithms for direction computation.
#include "alg_ballistic_solution.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include "control.h"
#include "FSM_Config.h"

extern FSM_ShootingConfigTypeDef shooting_fsm;

#include "lib_math.h" // PI

static float alg_ballistic_norm3(const float v[3])
{
	return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void alg_ballistic_normalize3(float v[3])
{
	const float n = alg_ballistic_norm3(v);
	if (n > 1e-6f)
	{
		v[0] /= n;
		v[1] /= n;
		v[2] /= n;
	}
}

// Rotation matrix body->nav for Z-X-Y euler sequence (yaw around Z, pitch around X, roll around Y).
// Angles in degrees.
static void alg_ballistic_rotmat_zxy_deg(float yaw_deg, float pitch_deg, float roll_deg, float R_nb[9])
{
	const float yaw = yaw_deg * (PI / 180.0f);
	const float pitch = pitch_deg * (PI / 180.0f);
	const float roll = roll_deg * (PI / 180.0f);

	const float cpsi = cosf(yaw);
	const float spsi = sinf(yaw);
	const float cphi = cosf(roll);
	const float sphi = sinf(roll);
	const float cth = cosf(pitch);
	const float sth = sinf(pitch);

	// R = Rz(yaw) * Rx(pitch) * Ry(roll)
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
	out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
	out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
	out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

void alg_ballistic_mat3_T_mul_vec3(const float R[9], const float v[3], float out[3])
{
	out[0] = R[0] * v[0] + R[3] * v[1] + R[6] * v[2];
	out[1] = R[1] * v[0] + R[4] * v[1] + R[7] * v[2];
	out[2] = R[2] * v[0] + R[5] * v[1] + R[8] * v[2];
}

static void alg_ballistic_vec_to_hv_deg(const float v[3], float *h_deg, float *v_deg)
{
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
	// face_dir_nav is expected to be unit-length.
	// Vector kinematics: d/dt(u) = omega x u.
	float u_dot[3];
	alg_ballistic_cross3(omega_nav_rad_s, face_dir_nav, u_dot);

	const float x = face_dir_nav[0];
	const float y = face_dir_nav[1];
	const float z = face_dir_nav[2];

	const float x_dot = u_dot[0];
	const float y_dot = u_dot[1];
	const float z_dot = u_dot[2];

	// Horizontal angle: psi = atan2(x, y).
	const float denom_h = x * x + y * y;
	float psi_dot = 0.0f;
	if (denom_h > 1e-12f)
	{
		psi_dot = (x_dot * y - y_dot * x) / denom_h;
	}

	// 1) Vertical angle vs XY plane: theta = atan2(z, sqrt(x^2+y^2)).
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
	// Map angle to (-180, 180].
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
	if (dir == NULL)
	{
		return;
	}

	const float vel_h =
		dir->face_horizontal_angle_cont + BALLISTIC_SHOOTING_INIT_HORIZONTAL_OFFSET_DEG;
		// shooting_target.shooting_start_horizontal_angle + BALLISTIC_SHOOTING_INIT_HORIZONTAL_OFFSET_DEG;
	const float vel_v =
		dir->face_vertical_angle + BALLISTIC_SHOOTING_INIT_VERTICAL_OFFSET_DEG;
		// shooting_target.shooting_start_vertical_angle + BALLISTIC_SHOOTING_INIT_VERTICAL_OFFSET_DEG;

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
	if (dir == NULL)
	{
		return 0U;
	}

	memset(dir, 0, sizeof(*dir));
	dir->q = q;
	dir->r = r;

	// Default directions.
	dir->face_dir_nav[1] = 1.0f;
	dir->vel_dir_nav[0] = 1.0f;
	alg_ballistic_vec_to_hv_deg(dir->face_dir_nav, &dir->face_horizontal_angle, &dir->face_vertical_angle);
	dir->face_horizontal_angle_cont = dir->face_horizontal_angle;
	dir->face_vertical_angle_cont = dir->face_vertical_angle;
	alg_ballistic_vec_to_hv_deg(dir->vel_dir_nav, &dir->vel_horizontal_angle, &dir->vel_vertical_angle);
	dir->vel_horizontal_angle_cont = dir->vel_horizontal_angle;
	dir->shooting_speed = BALLISTIC_SHOOTING_SPEED_MPS;

	// KF init: 3-state, 3-measurement, no control.
	// Important: zero-init KF struct so internal optional pointers stay NULL for uSize=0.
	memset(&dir->vel_dir_kf, 0, sizeof(dir->vel_dir_kf));
	if (!KF_Init(&dir->vel_dir_kf, 3, 0, 3)) return 0U;

	// F = I, H = I
	for (int i = 0; i < 3; i++)
	{
		dir->vel_dir_kf.F_data[i * 3 + i] = 1.0f;
		dir->vel_dir_kf.H_data[i * 3 + i] = 1.0f;

		// Start with moderate uncertainty.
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
	if (dir == NULL || ins == NULL)
	{
		return;
	}

	float R_nb[9];
	// Rotation order: yaw(Z) -> pitch(X) -> roll(Y)
	alg_ballistic_rotmat_zxy_deg(ins->yaw, ins->pitch, ins->roll, R_nb);
	memcpy(dir->R_nb, R_nb, sizeof(R_nb));

	// Facing direction: body +Y axis in nav frame is the second column of R_nb.
	dir->face_dir_nav[0] = R_nb[1];
	dir->face_dir_nav[1] = R_nb[4];
	dir->face_dir_nav[2] = R_nb[7];
	alg_ballistic_normalize3(dir->face_dir_nav);

	alg_ballistic_vec_to_hv_deg(dir->face_dir_nav, &dir->face_horizontal_angle, &dir->face_vertical_angle);

	// Acceleration: body->nav.
	alg_ballistic_mat3_mul_vec3(R_nb, ins->accel, dir->accel_nav);

	// Angular velocity: body->nav (world frame).
	alg_ballistic_mat3_mul_vec3(R_nb, ins->gyro, dir->gyro_nav);
	alg_ballistic_face_hv_angle_rates_deg_s(dir->face_dir_nav, dir->gyro_nav,
									  &dir->omega_face_horizontal, &dir->omega_face_vertical);

	// Continuous angles: unwrap the single-turn angles by detecting ±180° jumps.
	// Horizontal angle (atan2) is in (-180, 180]; vertical is typically [-90, 90] but we unwrap both.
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
		// Use Euler angles to split gravity into 3-axis components.
		// 1) Gravity is assumed constant in navigation frame: g_nav = [0, 0, GRAVITY].
		// 2) Rotate into body frame: g_body = R_bn * g_nav = R_nb^T * g_nav.
		// 3) Subtract in body frame to obtain linear acceleration, then rotate to nav.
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
		// Not compensating gravity: use raw transformed acceleration.
		dir->accel_lin_nav[0] = dir->accel_nav[0];
		dir->accel_lin_nav[1] = dir->accel_nav[1];
		dir->accel_lin_nav[2] = dir->accel_nav[2];
	}

	// Scalar acceleration components in navigation frame.
	float cos_roll = cosf(ins->roll * (PI / 180.0f));
	float sin_roll = sinf(ins->roll * (PI / 180.0f));
	dir->accel_horizontal = cos_roll * ins->accel[X_AXIS] + sin_roll * ins->accel[Z_AXIS];
	dir->accel_vertical = cos_roll * ins->accel[Z_AXIS] - sin_roll * ins->accel[X_AXIS];

	if(shooting_fsm.get_target_state == GetTarget && shooting_fsm.shooting_state == SHOOTING)
	{
		dir->accel_horizontal_filtered = Filter_Lowpass(dir->accel_horizontal, &dir->acc_lp_horizontal);
		dir->accel_vertical_filtered = Filter_Lowpass(dir->accel_vertical, &dir->acc_lp_vertical);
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
		if (shooting_start_state == 3 && !dir->shooting_speed_inited)
		{
			alg_ballistic_reset_shooting_speed(dir);
			// last_is_weightlessness = 1;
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

	// Direction measurement from (linear) acceleration.
	const float a_norm = alg_ballistic_norm3(dir->accel_lin_nav);
	if (!(a_norm > 1e-4f))
	{
		// Too small to provide a reliable direction measurement.
		return;
	}

	float z_dir[3] = {dir->accel_lin_nav[0] / a_norm,
					  dir->accel_lin_nav[1] / a_norm,
					  dir->accel_lin_nav[2] / a_norm};

	if (!dir->kf_inited)
	{
		// Bootstrap KF state with first valid measurement.
		memcpy(dir->vel_dir_kf.xhat_data, z_dir, sizeof(z_dir));
		memcpy(dir->vel_dir_kf.FilteredValue, z_dir, sizeof(z_dir));
		dir->vel_dir_nav[0] = z_dir[0];
		dir->vel_dir_nav[1] = z_dir[1];
		dir->vel_dir_nav[2] = z_dir[2];
		alg_ballistic_update_velocity_angle_outputs(dir);
		dir->kf_inited = 1;
		return;
	}

	// Tune Q with dt to keep behavior consistent across variable update rates.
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
	if (dir == NULL || imu_yaw_deg_s == NULL || imu_pitch_deg_s == NULL)
	{
		return -1;
	}

	// Assume body roll rate = 0, solve for body pitch-rate (about +X) and yaw-rate (about +Z).
	// omega_nav = R_nb * omega_body.
	const float col_x[3] = {dir->R_nb[0], dir->R_nb[3], dir->R_nb[6]};
	const float col_z[3] = {dir->R_nb[2], dir->R_nb[5], dir->R_nb[8]};

	// Desired face angle rates in rad/s.
	const float vertical_dot = omega_face_vertical_deg_s * (PI / 180.0f);
	const float horizontal_dot = omega_face_horizontal_deg_s * (PI / 180.0f);

	// Build 2x2 mapping M such that [horizontal_dot; vertical_dot] = M * [pitch_rate; yaw_rate], in rad/s.
	float m11 = 0.0f, m21 = 0.0f;
	float m12 = 0.0f, m22 = 0.0f;
	alg_ballistic_face_hv_angle_rates_rad_s(dir->face_dir_nav, col_x, &m11, &m21);
	alg_ballistic_face_hv_angle_rates_rad_s(dir->face_dir_nav, col_z, &m12, &m22);

	const float det = m11 * m22 - m12 * m21;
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
