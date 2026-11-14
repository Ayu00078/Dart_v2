#ifndef FLIGHT_REFERENCE_H
#define FLIGHT_REFERENCE_H
#include "flight_config.h"

typedef struct
{
  FlightQuat q_ref;
  FlightQuat previous_q_ref;
  FlightVec3 omega_ref;
  float launch_roll_rad;
  float launch_pitch_rad;
  float launch_yaw_rad;
  uint8_t anchor_valid;
  uint8_t initialized;
} FlightReferenceState;

uint8_t FlightReference_SetAnchor(FlightReferenceState *state, FlightQuat measured);
void FlightReference_ClearAnchor(FlightReferenceState *state);
void FlightReference_Reset(FlightReferenceState *state, FlightQuat measured);
uint8_t FlightReference_Update(const FlightConfig *config,
                              FlightReferenceState *state,
                              float dt_s, float flight_time_s,
                              AttitudeReference *out);

#endif
