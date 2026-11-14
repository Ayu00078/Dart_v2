#include "flight_reference.h"
#include "flight_math.h"
#include <math.h>

#define FLIGHT_PI 3.14159265358979323846f
#define FLIGHT_DEG_TO_RAD (FLIGHT_PI/180.0f)

/*
 * 当前参考器只生成名义姿态参考：发射姿态锚点、弹道角变化和配置偏置。
 * 它没有相机目标、机头方向 face_dir_nav 或实际速度方向输入，不能视为制导器。
 */

static float ProfileValue(const FlightConfig *c,float t,uint8_t pitch)
{
  uint8_t i;
  if (t*1000.0f<=c->profile[0].time_ms)
    return pitch?c->profile[0].pitch_bias_deg:c->profile[0].left_bias_deg;
  for (i=0U;i+1U<c->profile_count;i++)
  {
    float t0=(float)c->profile[i].time_ms*0.001f;
    float t1=(float)c->profile[i+1U].time_ms*0.001f;
    if (t<=t1)
    {
      float s=FlightMath_Clamp((t-t0)/(t1-t0),0.0f,1.0f);
      float h=s*s*s*(10.0f+s*(-15.0f+6.0f*s));
      float a=pitch?c->profile[i].pitch_bias_deg:c->profile[i].left_bias_deg;
      float b=pitch?c->profile[i+1U].pitch_bias_deg:c->profile[i+1U].left_bias_deg;
      return a+(b-a)*h;
    }
  }
  i=(uint8_t)(c->profile_count-1U);
  return pitch?c->profile[i].pitch_bias_deg:c->profile[i].left_bias_deg;
}

uint8_t FlightReference_SetAnchor(FlightReferenceState *s,FlightQuat q)
{
  float sin_pitch;
  if(!s || !FlightMath_QuatNormalize(&q)) return 0U;
  sin_pitch=2.0f*(q.w*q.y-q.z*q.x);
  s->launch_roll_rad=atan2f(2.0f*(q.w*q.x+q.y*q.z),
                              1.0f-2.0f*(q.x*q.x+q.y*q.y));
  s->launch_pitch_rad=asinf(FlightMath_Clamp(sin_pitch,-1.0f,1.0f));
  s->launch_yaw_rad=atan2f(2.0f*(q.w*q.z+q.x*q.y),
                             1.0f-2.0f*(q.y*q.y+q.z*q.z));
  s->anchor_valid=1U;
  return 1U;
}

void FlightReference_ClearAnchor(FlightReferenceState *s)
{
  if(!s) return;
  s->anchor_valid=0U; s->initialized=0U;
}

void FlightReference_Reset(FlightReferenceState *s,FlightQuat q)
{
  if (!s) return;
  s->q_ref=q; (void)FlightMath_QuatNormalize(&s->q_ref);
  s->previous_q_ref=s->q_ref;
  s->omega_ref=(FlightVec3){0.0f,0.0f,0.0f}; s->initialized=1U;
}

uint8_t FlightReference_Update(const FlightConfig *c,FlightReferenceState *s,
                               float dt,float time,AttitudeReference *out)
{
  float t,vh,vz,theta,theta_dot,pitch,psi,roll;
  float pprev,lprev,dPitch,dLeft,roll_rate,yaw_rate;
  float h=dt; FlightQuat raw,err,q_old,q_delta; FlightVec3 e,target,prevDelta,omega_raw,previous_rate;
  FlightQuat dq;
  if (!c||!s||!out||!s->anchor_valid||dt<=0.0f||!FlightMath_IsFinite(time)||
     !FlightMath_IsFinite(c->reference_omega_max_rps)||c->reference_omega_max_rps<=0.0f||
     !FlightMath_IsFinite(c->reference_alpha_max_rps2)||c->reference_alpha_max_rps2<=0.0f)
    return 0U;
  /* 以发射后的飞行时间计算名义弹道；time 单位为秒。 */
  t=fmaxf(0.0f,time+c->release_offset_s);
  vh=c->v0_mps*cosf(c->theta0_rad);
  vz=c->v0_mps*sinf(c->theta0_rad)-c->gravity_mps2*t;
  theta=atan2f(vz,vh); theta_dot=-c->gravity_mps2*vh/(vh*vh+vz*vz);
  pprev=ProfileValue(c,fmaxf(0.0f,t-h),1U);
  lprev=ProfileValue(c,fmaxf(0.0f,t-h),0U);
  pitch=s->launch_pitch_rad;
  psi=s->launch_yaw_rad-ProfileValue(c,t,0U)*FLIGHT_DEG_TO_RAD;
  dPitch=(ProfileValue(c,t+h,1U)-pprev)*FLIGHT_DEG_TO_RAD/(2.0f*h);
  dLeft=(ProfileValue(c,t+h,0U)-lprev)*FLIGHT_DEG_TO_RAD/(2.0f*h);
  /* 当前方案把弹道仰角变化映射到 roll；该约定已被实飞证明不可直接使用。 */
  roll=s->launch_roll_rad+(c->theta0_rad-theta)+
       ProfileValue(c,t,1U)*FLIGHT_DEG_TO_RAD+c->roll_trim_rad;
  roll_rate=-theta_dot+dPitch;
  yaw_rate=-dLeft;
  raw=FlightMath_QuatZYX(psi,pitch,roll);
  if (!s->initialized) FlightReference_Reset(s,raw);
  err=FlightMath_QuatMultiply(FlightMath_QuatConjugate(s->q_ref),raw);
  if (!FlightMath_QuatLog(err,&e,(FlightVec3){1,0,0})) return 0U;
  /* ZYX body rates for varying R (roll) and optional yaw bias, fixed P. */
  omega_raw.x=roll_rate-yaw_rate*sinf(pitch);
  omega_raw.y=yaw_rate*sinf(roll)*cosf(pitch);
  omega_raw.z=yaw_rate*cosf(roll)*cosf(pitch);
  target=FlightMath_QuatRotate(err,omega_raw);
  target=FlightMath_VecAdd(target,FlightMath_VecScale(e,c->reference_k_s));
  target=FlightMath_VecScale(target,c->reference_omega_max_rps/
    fmaxf(FlightMath_VecNorm(target),c->reference_omega_max_rps));
  q_old=s->q_ref;
  q_delta=FlightMath_QuatMultiply(FlightMath_QuatConjugate(q_old),s->previous_q_ref);
  previous_rate=FlightMath_QuatRotate(q_delta,s->omega_ref);
  if(!FlightMath_IsFinite(previous_rate.x)||!FlightMath_IsFinite(previous_rate.y)||
     !FlightMath_IsFinite(previous_rate.z)||!FlightMath_IsFinite(target.x)||
     !FlightMath_IsFinite(target.y)||!FlightMath_IsFinite(target.z)) return 0U;
  if(FlightMath_VecNorm(previous_rate)>c->reference_omega_max_rps+1.0e-4f) return 0U;
  prevDelta=FlightMath_VecAdd(target,FlightMath_VecScale(previous_rate,-1.0f));
  {
    float maxd=c->reference_alpha_max_rps2*dt, n=FlightMath_VecNorm(prevDelta);
    if (n>maxd) prevDelta=FlightMath_VecScale(prevDelta,maxd/n);
  }
  s->previous_q_ref=q_old;
  s->omega_ref=FlightMath_VecAdd(previous_rate,prevDelta);
  if(FlightMath_VecNorm(s->omega_ref)>c->reference_omega_max_rps+1.0e-4f) return 0U;
  dq=FlightMath_QuatExp(FlightMath_VecScale(s->omega_ref,dt));
  s->q_ref=FlightMath_QuatMultiply(s->q_ref,dq);
  if (!FlightMath_QuatNormalize(&s->q_ref)) return 0U;
  out->q_nb=s->q_ref; out->omega_ref_rps=s->omega_ref;
  return 1U;
}
