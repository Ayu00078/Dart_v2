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

// Contains facing direction and velocity direction estimation (direction only).
// Coordinate convention used here:
// - Euler rotation order: yaw(Z) -> roll(Y) -> pitch(X), angles in degrees.
// - Acceleration is transformed from body to navigation frame using the same Euler angles.
// - Gravity compensation (when use_imu=1) subtracts +GRAVITY on navigation +Z.
typedef struct
{
	float face_dir_nav[3];      // Unit vector: body +Y axis expressed in navigation frame.
	float face_horizontal_angle; // Facing horizontal angle in nav frame (deg): atan2(x, y), zero at +Y.
	float face_vertical_angle;   // Facing vertical angle vs XY plane (deg): atan2(z, sqrt(x^2+y^2)).
	float face_horizontal_angle_cont; // Continuous (unwrapped) horizontal angle in nav frame (deg).
	float face_vertical_angle_cont;   // Continuous vertical angle in nav frame (deg).
	float omega_face_horizontal; // Angular rate of face_horizontal_angle (deg/s).
	float omega_face_vertical;   // Angular rate of face_vertical_angle (deg/s).
	float vel_dir_nav[3];       // Unit vector: estimated velocity direction in navigation frame.
	float vel_horizontal_angle;  // Velocity horizontal angle in nav frame (deg): atan2(x, y), zero at +Y.
	float vel_vertical_angle;    // Velocity vertical angle in nav frame (deg): atan2(z, sqrt(x^2+y^2)).
	float vel_horizontal_angle_cont; // Continuous (unwrapped) velocity horizontal angle in nav frame (deg).
	float omega_vel_horizontal;  // Angular rate of vel_horizontal_angle (deg/s).
	float omega_vel_vertical;    // Angular rate of vel_vertical_angle (deg/s).
	float vel_face_horizontal_angle_diff; // vel_horizontal_angle_cont - face_horizontal_angle_cont (deg).
	float vel_face_vertical_angle_diff;   // vel_vertical_angle - face_vertical_angle (deg).
	float shooting_speed;        // Preset speed used by omega_v = a_perp / v (m/s).

	float accel_nav[3];         // Raw accel (body->nav transformed).
	float accel_lin_nav[3];     // After optional gravity compensation.
	float accel_horizontal;     // Horizontal acceleration magnitude in nav XY plane.
	float accel_vertical;       // Vertical acceleration in nav Z axis.
	float accel_horizontal_filtered;     // Horizontal acceleration magnitude in nav XY plane.
	float accel_vertical_filtered;       // Vertical acceleration in nav Z axis.

	Filter_Lowpass_TypeDef acc_lp_horizontal; // Low-pass filter for horizontal acceleration.
	Filter_Lowpass_TypeDef acc_lp_vertical;   // Low-pass filter for vertical acceleration

	float gyro_nav[3];          // Angular velocity (body->nav transformed), unit follows INS gyro.
	float R_nb[9];              // Rotation matrix from body frame to navigation frame (row-major).

	KF_DataTypeDef vel_dir_kf;  // 3-state KF (random-walk) to smooth direction measurement.
	uint8_t kf_inited;
	uint8_t face_angle_cont_inited;
	uint8_t vel_angle_cont_inited;
	uint8_t shooting_speed_inited;

	float q;                    // Process noise density (scaled by dt internally).
	float r;                    // Measurement noise.
} Alg_BallisticDirTypeDef;

void alg_ballistic_mat3_T_mul_vec3(const float R[9], const float v[3], float out[3]);
void alg_ballistic_reset_shooting_speed(Alg_BallisticDirTypeDef *dir);

uint8_t Alg_BallisticDir_Init(Alg_BallisticDirTypeDef *dir, float q, float r);
void Alg_BallisticDir_UpdateFromINS(Alg_BallisticDirTypeDef *dir, const INS_DataTypeDef *ins, uint8_t use_imu);

// Inverse solve (assumes body roll-rate = 0):
// Convert face horizontal/vertical angle rates back to IMU/body yaw & pitch angular velocity.
// Returns 0 on success; non-zero if the mapping is near-singular.
int Alg_BallisticDir_InversePlaneOmegaToImuYawPitch(const Alg_BallisticDirTypeDef *dir,
													  float omega_face_vertical_deg_s,
													  float omega_face_horizontal_deg_s,
													  float *imu_yaw_deg_s,
													  float *imu_pitch_deg_s);

#ifdef __cplusplus
}
#endif

#endif
