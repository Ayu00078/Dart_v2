#include "attitude.h"
#include <math.h>
#include <string.h>

#define ATTITUDE_RAD_TO_DEG       57.2957795131f
/* 与开源 INS_Init 的 QEKF_Init 参数一致：Q1=10、Q2=0.01、R=1000、lambda=1、
 * 加速度二阶 IIR 时间常数 0.03 s（由滤波库按 HAL_GetTick 实测间隔计算）。 */
#define ATTITUDE_QEKF_Q1          10.0f
#define ATTITUDE_QEKF_Q2          0.01f
#define ATTITUDE_QEKF_R           1000.0f
#define ATTITUDE_QEKF_LAMBDA      1.0f
#define ATTITUDE_QEKF_ACCEL_LPF   0.03f
/* 静止标定后的残余偏置远小于此值（校准判据本身限制 <0.15 rad/s）；超出说明
 * QEKF 偏置状态已数值发散，不能把该输出当有效偏置/姿态继续使用。 */
#define ATTITUDE_BIAS_LIMIT_RPS   1.0f

static uint8_t IsFiniteVector(const float v[3])
{
  return (isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2])) ? 1U : 0U;
}

static void UpdateEuler(Attitude *attitude)
{
  /* 四元数转欧拉角，沿用当前固件口径：Roll 绕 X、Pitch 绕 Y、Yaw 绕 Z（Z-Y-X）。
   * 不使用 QEKF 内部按 Z-X-Y 命名/顺序算出的 q.pitch/q.roll/q.yaw。 */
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

static uint8_t SeedFilter(Attitude *attitude, const float seed_q[4])
{
  Quaternion_DataTypeDef *qekf = &attitude->qekf;
  uint8_t i;

  /* QEKF_Init 不负责清零整个对象；先清空，避免残留旧偏置/滤波状态。
   * 成功后再把当前姿态写入状态与预测状态，作为协方差仍为初始值的种子。 */
  memset(qekf, 0, sizeof(*qekf));
  attitude->filter_ready = 0U;
  if (!QEKF_Init(qekf, ATTITUDE_QEKF_Q1, ATTITUDE_QEKF_Q2, ATTITUDE_QEKF_R,
                 ATTITUDE_QEKF_LAMBDA, ATTITUDE_QEKF_ACCEL_LPF))
  {
    return 0U;
  }
  for (i = 0U; i < 4U; i++)
  {
    qekf->ekf.xhat_data[i] = seed_q[i];
    qekf->ekf.xhatminus_data[i] = seed_q[i];
    qekf->ekf.FilteredValue[i] = seed_q[i];
    qekf->q[i] = seed_q[i];
  }
  attitude->filter_ready = 1U;
  return 1U;
}

static void RestoreSeed(Attitude *attitude, const float seed_q[4])
{
  /* 滤波器内部发生数值异常后回到上一有效姿态；下一有效样本从该姿态继续。 */
  attitude->q0 = seed_q[0];
  attitude->q1 = seed_q[1];
  attitude->q2 = seed_q[2];
  attitude->q3 = seed_q[3];
  UpdateEuler(attitude);
  (void)SeedFilter(attitude, seed_q);
}

void Attitude_Init(Attitude *attitude, const float accel_mps2[3])
{
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  float roll = 0.0f, pitch = 0.0f;
  float cr, sr, cp, sp;
  float seed[4];

  if (attitude == 0)
  {
    return;
  }
  /* 无效加速度不能确定初始姿态；此时退回水平单位四元数，但不接受 NaN/Inf。 */
  if (accel_mps2 != 0 && IsFiniteVector(accel_mps2))
  {
    ax = accel_mps2[0];
    ay = accel_mps2[1];
    az = accel_mps2[2];
    roll = atan2f(ay, az);
    pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    if (!isfinite(roll) || !isfinite(pitch))
    {
      roll = 0.0f;
      pitch = 0.0f;
    }
  }
  cr = cosf(roll * 0.5f);
  sr = sinf(roll * 0.5f);
  cp = cosf(pitch * 0.5f);
  sp = sinf(pitch * 0.5f);

  attitude->q0 = cr * cp;
  attitude->q1 = sr * cp;
  attitude->q2 = cr * sp;
  attitude->q3 = -sr * sp;
  UpdateEuler(attitude);
  seed[0] = attitude->q0;
  seed[1] = attitude->q1;
  seed[2] = attitude->q2;
  seed[3] = attitude->q3;
  if (!SeedFilter(attitude, seed))
  {
    /* 初始化失败时保留 Euler 初值，但 Update 会拒绝推进。 */
    attitude->filter_ready = 0U;
  }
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
  float old_q[4];
  float norm_sq;
  float reciprocal_norm;
  uint64_t update_count_before;
  uint32_t reset_count_before;
  uint8_t i;

  /* 无效参数、未初始化的滤波器或非有限输入均立即拒绝，失败时不推进姿态状态。
   * Dart_v2 由 IMU 按 flight_mode 决定 gravity_feedback：发射前融合；检测发射后
   * （发射保护/飞行）仅陀螺预测，结束后可恢复融合。QEKF 内部另有零加速度向量不融合、
   * 卡方门控与自适应增益，这里不另加 Mahony 时代的 0.7–1.3 g 或失重模长门限。 */
  if (attitude == 0 || gyro_rps == 0 || accel_mps2 == 0 ||
      attitude->filter_ready == 0U || !(dt > 0.0f && dt < 0.020f) || !isfinite(dt) ||
      !IsFiniteVector(gyro_rps) || !IsFiniteVector(accel_mps2))
  {
    return 0U;
  }
  old_q[0] = attitude->q0;
  old_q[1] = attitude->q1;
  old_q[2] = attitude->q2;
  old_q[3] = attitude->q3;
  update_count_before = attitude->qekf.update_count;
  reset_count_before = attitude->qekf.reset_count;

  QEKF_Update(&attitude->qekf, gyro_rps[0], gyro_rps[1], gyro_rps[2],
              accel_mps2[0], accel_mps2[1], accel_mps2[2], dt,
              gravity_feedback != 0U ? 1U : 0U);

  /* QEKF_Update 在先验状态异常等提前返回路径不会递增 update_count / 写入 q.q；
   * 后验/偏置非有限或先验四元数退回单位时，内部 ResetState/q2sum 分支会递增
   * reset_count。两类情况都不能把内部重置后的单位四元数当有效新姿态。 */
  if (attitude->qekf.update_count != update_count_before + 1ULL ||
      attitude->qekf.reset_count != reset_count_before)
  {
    RestoreSeed(attitude, old_q);
    return 0U;
  }

  /* 先检查六维状态均为有限值（四元数 + X/Y 陀螺偏置），再检查四元数模长。 */
  for (i = 0U; i < attitude->qekf.ekf.xhatSize; i++)
  {
    if (!isfinite(attitude->qekf.ekf.xhat_data[i]))
    {
      RestoreSeed(attitude, old_q);
      return 0U;
    }
  }
  if (fabsf(attitude->qekf.ekf.xhat_data[4]) > ATTITUDE_BIAS_LIMIT_RPS ||
      fabsf(attitude->qekf.ekf.xhat_data[5]) > ATTITUDE_BIAS_LIMIT_RPS)
  {
    RestoreSeed(attitude, old_q);
    return 0U;
  }
  norm_sq = attitude->qekf.ekf.xhat_data[0] * attitude->qekf.ekf.xhat_data[0] +
            attitude->qekf.ekf.xhat_data[1] * attitude->qekf.ekf.xhat_data[1] +
            attitude->qekf.ekf.xhat_data[2] * attitude->qekf.ekf.xhat_data[2] +
            attitude->qekf.ekf.xhat_data[3] * attitude->qekf.ekf.xhat_data[3];
  if (!isfinite(norm_sq) || !(norm_sq > 1.0e-12f) || norm_sq > 4.0f)
  {
    RestoreSeed(attitude, old_q);
    return 0U;
  }
  reciprocal_norm = 1.0f / sqrtf(norm_sq);
  attitude->q0 = attitude->qekf.ekf.xhat_data[0] * reciprocal_norm;
  attitude->q1 = attitude->qekf.ekf.xhat_data[1] * reciprocal_norm;
  attitude->q2 = attitude->qekf.ekf.xhat_data[2] * reciprocal_norm;
  attitude->q3 = attitude->qekf.ekf.xhat_data[3] * reciprocal_norm;
  UpdateEuler(attitude);
  if (!isfinite(attitude->roll_deg) || !isfinite(attitude->pitch_deg) ||
      !isfinite(attitude->yaw_deg))
  {
    RestoreSeed(attitude, old_q);
    return 0U;
  }
  return 1U;
}
