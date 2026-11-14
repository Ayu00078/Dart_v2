#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H
#include "flight_config.h"

typedef struct
{
  /* 串级控制器的滤波、积分和上一周期状态；当前算法仅供流程参考。 */
  FlightVec3 integral;
  FlightVec3 previous_omega_sp;
  FlightVec3 previous_gyro;
  FlightVec3 gyro_filtered;
  FlightVec3 accel_filtered;
  FlightVec3 omega_sp_accel_filtered;
  FlightVec3 half_turn_axis;
  FlightQuat previous_q_nb;
  uint8_t derivative_valid;
} FlightControlState;

void FlightControl_Reset(FlightControlState *state);
/* 姿态四元数误差 -> 角速度设定 -> 三轴控制请求。不会产生目标视线控制。 */
uint8_t FlightControl_Update(const FlightConfig *config,const IMU_Sample *imu,
                             const AttitudeReference *ref,
                             const ActuatorFeedback *previous,float dt_s,
                             FlightControlState *state,ControlRequest *out);

#endif
