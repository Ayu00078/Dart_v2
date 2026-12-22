#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /* q0..q3 为姿态四元数；积分项保存重力方向反馈的慢速偏差修正。 */
  float q0;
  float q1;
  float q2;
  float q3;
  float integral_x;
  float integral_y;
  float integral_z;
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
} Attitude;

/* 用静止时的重力方向建立初始横滚/俯仰，航向初值取零。 */
void Attitude_Init(Attitude *attitude, const float accel_mps2[3]);
/* 兼容接口：执行一次带重力反馈的姿态积分，但不返回失败状态。 */
void Attitude_Update(Attitude *attitude, const float gyro_rps[3],
                     const float accel_mps2[3], float dt);
/* 由陀螺积分姿态；加速度接近 1g 且允许时才用重力方向校正漂移。 */
uint8_t Attitude_UpdateMode(Attitude *attitude, const float gyro_rps[3],
                            const float accel_mps2[3], float dt,
                            uint8_t gravity_feedback);

#ifdef __cplusplus
}
#endif

#endif
