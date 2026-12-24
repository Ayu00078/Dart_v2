#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>
#include "alg_qekf.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /* q0..q3 为与当前机体轴一致的四元数（w, x, y, z）。 */
  float q0;
  float q1;
  float q2;
  float q3;
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  /* 本工程独立的 QEKF 状态；随 Attitude 实例保存，不与其他实例共享。
   * QEKF 内部矩阵持有指向本结构体的自引用指针，不能按值拷贝后继续作为滤波器使用。 */
  Quaternion_DataTypeDef qekf;
  uint8_t filter_ready;
} Attitude;

/* 用静止时的重力方向建立初始横滚/俯仰/四元数，并以该四元数初始化 QEKF。 */
void Attitude_Init(Attitude *attitude, const float accel_mps2[3]);
/* 兼容接口：执行一次融合加速度的 QEKF 更新，不返回失败状态。 */
void Attitude_Update(Attitude *attitude, const float gyro_rps[3],
                     const float accel_mps2[3], float dt);
/* QEKF 更新；gravity_feedback 非零时融合（归一化后的）加速度方向，为零时仅用陀螺预测。
 * Dart_v2 的 IMU 在发射前（flight_mode=0）传 1 融合；检测到发射触发后
 * （flight_mode=1，发射保护/飞行）传 0 仅陀螺预测，但保留 QEKF 偏置/协方差/IIR 状态，
 * 结束后可重新启用加速度融合。 */
uint8_t Attitude_UpdateMode(Attitude *attitude, const float gyro_rps[3],
                            const float accel_mps2[3], float dt,
                            uint8_t gravity_feedback);

#ifdef __cplusplus
}
#endif

#endif
