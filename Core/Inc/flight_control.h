#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H
#include "flight_config.h"

typedef struct
{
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
uint8_t FlightControl_Update(const FlightConfig *config,const IMU_Sample *imu,
                             const AttitudeReference *ref,
                             const ActuatorFeedback *previous,float dt_s,
                             FlightControlState *state,ControlRequest *out);

#endif
