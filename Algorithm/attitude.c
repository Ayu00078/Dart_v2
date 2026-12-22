#include "attitude.h"
#include <math.h>

#define ATTITUDE_RAD_TO_DEG       57.2957795131f
#define ATTITUDE_GRAVITY          9.80665f
#define ATTITUDE_KP               2.0f
#define ATTITUDE_KI               0.05f
#define ATTITUDE_ACCEL_MIN_SQ     (0.70f * 0.70f * ATTITUDE_GRAVITY * ATTITUDE_GRAVITY)
#define ATTITUDE_ACCEL_MAX_SQ     (1.30f * 1.30f * ATTITUDE_GRAVITY * ATTITUDE_GRAVITY)

static void UpdateEuler(Attitude *attitude)
{
  /* 四元数转欧拉角；pitch 的 asin 输入先钳位，避免浮点舍入越过 [-1,1]。 */
  float sin_pitch = 2.0f * (attitude->q0 * attitude->q2 -
                            attitude->q3 * attitude->q1);
  if (sin_pitch > 1.0f)
  {
    sin_pitch = 1.0f;
  }
  else if (sin_pitch < -1.0f)
  {
    sin_pitch = -1.0f;
  }
  attitude->roll_deg = atan2f(2.0f * (attitude->q0 * attitude->q1 +
                                      attitude->q2 * attitude->q3),
                              1.0f - 2.0f * (attitude->q1 * attitude->q1 +
                                             attitude->q2 * attitude->q2)) *
                       ATTITUDE_RAD_TO_DEG;
  attitude->pitch_deg = asinf(sin_pitch) * ATTITUDE_RAD_TO_DEG;
  attitude->yaw_deg = atan2f(2.0f * (attitude->q0 * attitude->q3 +
                                    attitude->q1 * attitude->q2),
                            1.0f - 2.0f * (attitude->q2 * attitude->q2 +
                                           attitude->q3 * attitude->q3)) *
                      ATTITUDE_RAD_TO_DEG;
}

void Attitude_Init(Attitude *attitude, const float accel_mps2[3])
{
  /* 静止加速度近似表示重力方向；它能确定 roll/pitch，不能观测 yaw。 */
  float roll = atan2f(accel_mps2[1], accel_mps2[2]);
  float pitch = atan2f(-accel_mps2[0],
                       sqrtf(accel_mps2[1] * accel_mps2[1] +
                             accel_mps2[2] * accel_mps2[2]));
  float cr = cosf(roll * 0.5f);
  float sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f);
  float sp = sinf(pitch * 0.5f);

  attitude->q0 = cr * cp;
  attitude->q1 = sr * cp;
  attitude->q2 = cr * sp;
  attitude->q3 = -sr * sp;
  attitude->integral_x = 0.0f;
  attitude->integral_y = 0.0f;
  attitude->integral_z = 0.0f;
  UpdateEuler(attitude);
}

void Attitude_Update(Attitude *attitude, const float gyro_rps[3],
                     const float accel_mps2[3], float dt)
{
  (void)Attitude_UpdateMode(attitude, gyro_rps, accel_mps2, dt, 1U);
}

uint8_t Attitude_UpdateMode(Attitude *attitude, const float gyro_rps[3],
                            const float accel_mps2[3], float dt,
                            uint8_t gravity_feedback)
{
  float gx, gy, gz;
  float qn0, qn1, qn2, qn3;
  float accel_sq, q0, q1, q2, q3, reciprocal_norm;

  /* 无效指针、采样间隔或 NaN 都立即拒绝，失败时不推进姿态状态。 */
  if (attitude==0 || gyro_rps==0 || accel_mps2==0 || dt<=0.0f || dt>=0.020f ||
      dt!=dt || gyro_rps[0]!=gyro_rps[0] || gyro_rps[1]!=gyro_rps[1] ||
      gyro_rps[2]!=gyro_rps[2] || accel_mps2[0]!=accel_mps2[0] ||
      accel_mps2[1]!=accel_mps2[1] || accel_mps2[2]!=accel_mps2[2]) return 0U;
  gx=gyro_rps[0]; gy=gyro_rps[1]; gz=gyro_rps[2];
  accel_sq=accel_mps2[0]*accel_mps2[0]+accel_mps2[1]*accel_mps2[1]+accel_mps2[2]*accel_mps2[2];
  q0=attitude->q0; q1=attitude->q1; q2=attitude->q2; q3=attitude->q3;

  if ((gravity_feedback != 0U) && (accel_sq > ATTITUDE_ACCEL_MIN_SQ) &&
      (accel_sq < ATTITUDE_ACCEL_MAX_SQ))
  {
    float ax;
    float ay;
    float az;
    float vx;
    float vy;
    float vz;
    float ex;
    float ey;
    float ez;

    /* 实测重力方向与四元数预测方向的叉积，转换成陀螺角速度反馈误差。 */
    reciprocal_norm = 1.0f / sqrtf(accel_sq);
    ax = accel_mps2[0] * reciprocal_norm;
    ay = accel_mps2[1] * reciprocal_norm;
    az = accel_mps2[2] * reciprocal_norm;
    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;
    ez = ax * vy - ay * vx;
    attitude->integral_x += ATTITUDE_KI * ex * dt;
    attitude->integral_y += ATTITUDE_KI * ey * dt;
    attitude->integral_z += ATTITUDE_KI * ez * dt;
    gx += ATTITUDE_KP * ex + attitude->integral_x;
    gy += ATTITUDE_KP * ey + attitude->integral_y;
    gz += ATTITUDE_KP * ez + attitude->integral_z;
  }

  /* q̇ = 1/2 q⊗ω；显式欧拉积分后再归一化，抑制数值误差累积。 */
  gx *= 0.5f * dt;
  gy *= 0.5f * dt;
  gz *= 0.5f * dt;
  qn0=q0-q1*gx-q2*gy-q3*gz;
  qn1=q1+q0*gx+q2*gz-q3*gy;
  qn2=q2+q0*gy-q1*gz+q3*gx;
  qn3=q3+q0*gz+q1*gy-q2*gx;
  reciprocal_norm=sqrtf(qn0*qn0+qn1*qn1+qn2*qn2+qn3*qn3);
  if(reciprocal_norm!=reciprocal_norm||reciprocal_norm<1.0e-6f) return 0U;
  reciprocal_norm=1.0f/reciprocal_norm;
  attitude->q0=qn0*reciprocal_norm; attitude->q1=qn1*reciprocal_norm;
  attitude->q2=qn2*reciprocal_norm; attitude->q3=qn3*reciprocal_norm;
  UpdateEuler(attitude);
  return 1U;
}
