#include "flight_config.h"
#include "flight_math.h"
#include "servo_limits.h"
#include <string.h>
#include <math.h>

static uint8_t ModelWellConditioned(const float e[3][4])
{
  float a[3][3]={{0}};
  uint8_t i,j,k,iteration;
  for(i=0U;i<3U;i++) for(j=0U;j<3U;j++)
    for(k=0U;k<4U;k++) a[i][j]+=e[i][k]*e[j][k];
  for(iteration=0U;iteration<24U;iteration++)
  {
    uint8_t p=0U,q=1U;
    float largest=fabsf(a[0][1]);
    if(fabsf(a[0][2])>largest) { p=0U;q=2U;largest=fabsf(a[0][2]); }
    if(fabsf(a[1][2])>largest) { p=1U;q=2U;largest=fabsf(a[1][2]); }
    if(largest<1.0e-7f) break;
    {
      float tau=(a[q][q]-a[p][p])/(2.0f*a[p][q]);
      float t=((tau>=0.0f)?1.0f:-1.0f)/(fabsf(tau)+sqrtf(1.0f+tau*tau));
      float c=1.0f/sqrtf(1.0f+t*t),s=t*c;
      float app=a[p][p],aqq=a[q][q],apq=a[p][q];
      for(k=0U;k<3U;k++) if(k!=p && k!=q)
      {
        float akp=a[k][p],akq=a[k][q];
        a[k][p]=a[p][k]=c*akp-s*akq;
        a[k][q]=a[q][k]=s*akp+c*akq;
      }
      a[p][p]=c*c*app-2.0f*s*c*apq+s*s*aqq;
      a[q][q]=s*s*app+2.0f*s*c*apq+c*c*aqq;
      a[p][q]=a[q][p]=0.0f;
    }
  }
  {
    float minv=fminf(a[0][0],fminf(a[1][1],a[2][2]));
    float maxv=fmaxf(a[0][0],fmaxf(a[1][1],a[2][2]));
    return (minv>0.0f && maxv/minv<=10000.0f)?1U:0U;
  }
}

void FlightConfig_LoadExample(FlightConfig *c)
{
  uint8_t i;
  if (c == 0) return;
  memset(c,0,sizeof(*c));
  c->v0_mps=8.5f; c->theta0_rad=0.64577182f; c->gravity_mps2=9.80665f;
  c->reference_k_s=1.0f; c->reference_omega_max_rps=1.0f;
  c->reference_alpha_max_rps2=3.0f; c->gyro_lpf_hz=35.0f;
  c->derivative_lpf_hz=20.0f; c->allocator_lambda=0.01f;
  /* Raw BMI088 sensor axes -> dart/body axes. Confirmed installation:
   * body X = -sensor X, body Y = -sensor Y, body Z = sensor Z. */
  c->sensor_to_body[0][0]=-1.0f;
  c->sensor_to_body[1][1]=-1.0f;
  c->sensor_to_body[2][2]=1.0f;
  for (i=0U;i<3U;i++)
  {
    c->attitude_kp_per_s[i]=1.0f; c->rate_kp[i]=0.5f;
    c->rate_ki[i]=0.05f; c->rate_kd[i]=0.01f;
    c->rate_kaw_per_s[i]=1.0f; c->accel_limit_rps2[i]=3.0f;
    c->omega_sp_limit_rps[i]=1.0f; c->omega_sp_slew_rps2[i]=4.0f;
    c->axis_accel_scale[i]=1.0f;
  }
  /* Illustrative full-rank model only; calibrated is set for local trials. */
  /* Xdeg increases: inferred fin signs, not measured aerodynamic gains. */
  c->servo_e[0][0]=1.0f; c->servo_e[0][1]=-1.0f;
  c->servo_e[0][2]=-1.0f; c->servo_e[0][3]=1.0f;
  /* Ydeg increases. */
  c->servo_e[1][0]=1.0f; c->servo_e[1][1]=1.0f;
  c->servo_e[1][2]=1.0f; c->servo_e[1][3]=1.0f;
  /* Zdeg increases. */
  c->servo_e[2][0]=1.0f; c->servo_e[2][1]=-1.0f;
  c->servo_e[2][2]=1.0f; c->servo_e[2][3]=-1.0f;
  for (i=0U;i<4U;i++)
  {
    c->servo_trim_us[i]=(float)SERVO_PWM_CENTER_US;
    c->servo_min_us[i]=(float)SERVO_PWM_MIN_US;
    c->servo_max_us[i]=(float)SERVO_PWM_MAX_US;
    c->servo_us_per_rad_pos[i]=SERVO_US_PER_RAD;
    c->servo_us_per_rad_neg[i]=SERVO_US_PER_RAD; c->servo_direction[i]=1.0f;
    c->fin_min_rad[i]=SERVO_FIN_MIN_RAD;
    c->fin_max_rad[i]=SERVO_FIN_MAX_RAD;
    c->fin_rate_max_rps[i]=2.0f; c->servo_tau_s[i]=0.10f;
    c->axis_accel_scale[i]=1.0f;
  }
  c->profile_count=1U; c->profile[0].time_ms=0U;
  c->calibrated=1U;
}

uint8_t FlightConfig_Validate(const FlightConfig *c)
{
  uint8_t i,j;
  if (c == 0 || c->calibrated == 0U || c->profile_count==0U ||
      c->profile_count>FLIGHT_PROFILE_MAX_POINTS ||
      !FlightMath_IsFinite(c->allocator_lambda) || c->allocator_lambda<=0.0f)
    return 0U;
  if (!FlightMath_IsFinite(c->v0_mps) || c->v0_mps<=0.0f ||
      !FlightMath_IsFinite(c->theta0_rad) || !FlightMath_IsFinite(c->gravity_mps2) ||
      c->gravity_mps2<=0.0f || !FlightMath_IsFinite(c->release_offset_s) ||
      !FlightMath_IsFinite(c->roll_trim_rad) || !FlightMath_IsFinite(c->reference_k_s) ||
      c->reference_k_s<0.0f || !FlightMath_IsFinite(c->reference_omega_max_rps) ||
      c->reference_omega_max_rps<=0.0f ||
      !FlightMath_IsFinite(c->reference_alpha_max_rps2) ||
      c->reference_alpha_max_rps2<=0.0f || !FlightMath_IsFinite(c->gyro_lpf_hz) ||
      c->gyro_lpf_hz<=0.0f || c->gyro_lpf_hz>=500.0f ||
      !FlightMath_IsFinite(c->derivative_lpf_hz) ||
      c->derivative_lpf_hz<=0.0f || c->derivative_lpf_hz>=500.0f ||
      c->profile[0].time_ms!=0U) return 0U;
  for (i=0U;i<3U;i++)
  {
    if (!FlightMath_IsFinite(c->attitude_kp_per_s[i]) ||
        !FlightMath_IsFinite(c->rate_kp[i]) ||
        !FlightMath_IsFinite(c->rate_ki[i]) || !FlightMath_IsFinite(c->rate_kd[i]) ||
        !FlightMath_IsFinite(c->rate_kaw_per_s[i]) ||
        !FlightMath_IsFinite(c->aero_damping[i]) ||
        !FlightMath_IsFinite(c->axis_accel_scale[i]) ||
        !FlightMath_IsFinite(c->accel_limit_rps2[i]) ||
        !FlightMath_IsFinite(c->omega_sp_limit_rps[i]) ||
        !FlightMath_IsFinite(c->omega_sp_slew_rps2[i]) ||
        c->attitude_kp_per_s[i]<0.0f || c->rate_kp[i]<0.0f ||
        c->rate_ki[i]<0.0f || c->rate_kd[i]<0.0f || c->rate_kaw_per_s[i]<0.0f ||
        c->aero_damping[i]<0.0f || c->axis_accel_scale[i]<=0.0f ||
        c->accel_limit_rps2[i]<=0.0f || c->omega_sp_limit_rps[i]<=0.0f ||
        c->omega_sp_slew_rps2[i]<=0.0f)
      return 0U;
  }
  for (i=0U;i<4U;i++)
  {
    float p0,p1;
    if (!FlightMath_IsFinite(c->servo_trim_us[i]) ||
        !FlightMath_IsFinite(c->servo_min_us[i]) || !FlightMath_IsFinite(c->servo_max_us[i]) ||
        !FlightMath_IsFinite(c->servo_us_per_rad_pos[i]) ||
        !FlightMath_IsFinite(c->servo_us_per_rad_neg[i]) ||
        !FlightMath_IsFinite(c->servo_direction[i]) ||
        !FlightMath_IsFinite(c->fin_min_rad[i]) || !FlightMath_IsFinite(c->fin_max_rad[i]) ||
        !FlightMath_IsFinite(c->fin_rate_max_rps[i]) ||
        !FlightMath_IsFinite(c->servo_delay_s[i]) || !FlightMath_IsFinite(c->servo_tau_s[i]) ||
        c->servo_trim_us[i]!=(float)SERVO_PWM_CENTER_US ||
        c->servo_min_us[i]!=(float)SERVO_PWM_MIN_US ||
        c->servo_max_us[i]!=(float)SERVO_PWM_MAX_US ||
        c->servo_min_us[i]<1.0f || c->servo_max_us[i]>=20000.0f ||
        c->servo_min_us[i]>=c->servo_max_us[i] ||
        c->servo_trim_us[i]<c->servo_min_us[i] ||
        c->servo_trim_us[i]>c->servo_max_us[i] ||
        c->fin_min_rad[i]>=c->fin_max_rad[i] || c->fin_rate_max_rps[i]<=0.0f ||
        c->servo_tau_s[i]<=0.0f || c->servo_delay_s[i]<0.0f || c->servo_delay_s[i]>0.15f || c->servo_us_per_rad_pos[i]<=0.0f ||
        c->servo_us_per_rad_neg[i]<=0.0f || fabsf(c->servo_direction[i])!=1.0f)
      return 0U;
    p0=c->servo_trim_us[i]+c->servo_direction[i]*c->fin_min_rad[i]*
       c->servo_us_per_rad_neg[i];
    p1=c->servo_trim_us[i]+c->servo_direction[i]*c->fin_max_rad[i]*
       c->servo_us_per_rad_pos[i];
    if(fabsf(fminf(p0,p1)-c->servo_min_us[i])>0.05f ||
       fabsf(fmaxf(p0,p1)-c->servo_max_us[i])>0.05f) return 0U;
  }
  for (i=1U;i<c->profile_count;i++)
    if (c->profile[i].time_ms<=c->profile[i-1U].time_ms) return 0U;
  for (i=0U;i<c->profile_count;i++)
    if (!FlightMath_IsFinite(c->profile[i].pitch_bias_deg) ||
        !FlightMath_IsFinite(c->profile[i].left_bias_deg) ||
        fabsf(c->profile[i].pitch_bias_deg)>30.0f ||
        fabsf(c->profile[i].left_bias_deg)>30.0f) return 0U;
  for (i=0U;i<3U;i++) for (j=0U;j<4U;j++)
    if (!FlightMath_IsFinite(c->servo_e[i][j])) return 0U;
  if (!FlightMath_IsRotationMatrix(c->sensor_to_body)) return 0U;
  if (!ModelWellConditioned(c->servo_e)) return 0U;
  /* Example coefficients are not evidence of installed hardware calibration. */
  return 1U;
}

uint32_t FlightConfig_Fingerprint(const FlightConfig *c)
{
  const uint8_t *p=(const uint8_t *)c; uint32_t crc=0xFFFFFFFFUL; uint32_t i;
  if (c==0) return 0UL;
  for (i=0U;i<(uint32_t)sizeof(*c);i++)
  {
    uint8_t b=p[i]; uint8_t k;
    crc^=b;
    for (k=0U;k<8U;k++) crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0UL);
  }
  return crc^0xFFFFFFFFUL;
}
