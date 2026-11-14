#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include "flight_types.h"

typedef struct
{
  uint16_t time_ms;
  float pitch_bias_deg;
  float left_bias_deg;
} FlightProfilePoint;

typedef struct
{
  float v0_mps;
  float theta0_rad;
  float gravity_mps2;
  float roll_trim_rad;
  float release_offset_s;
  float reference_k_s;
  float reference_omega_max_rps;
  float reference_alpha_max_rps2;
  float attitude_kp_per_s[3];
  float rate_kp[3];
  float rate_ki[3];
  float rate_kd[3];
  float rate_kaw_per_s[3];
  float gyro_lpf_hz;
  float derivative_lpf_hz;
  float accel_limit_rps2[3];
  float omega_sp_limit_rps[3];
  float omega_sp_slew_rps2[3];
  float aero_damping[3];
  float sensor_to_body[3][3];
  float servo_e[3][4];
  float servo_trim_us[4];
  float servo_min_us[4];
  float servo_max_us[4];
  float servo_us_per_rad_pos[4];
  float servo_us_per_rad_neg[4];
  float servo_direction[4];
  float fin_min_rad[4];
  float fin_max_rad[4];
  float fin_rate_max_rps[4];
  float servo_delay_s[4];
  float servo_tau_s[4];
  float allocator_lambda;
  float axis_accel_scale[3];
  uint8_t calibrated;
  uint8_t profile_count;
  FlightProfilePoint profile[FLIGHT_PROFILE_MAX_POINTS];
} FlightConfig;

void FlightConfig_LoadExample(FlightConfig *config);
uint8_t FlightConfig_Validate(const FlightConfig *config);
uint32_t FlightConfig_Fingerprint(const FlightConfig *config);

#endif
