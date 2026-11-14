#include "flight_control.h"
#include "flight_math.h"
#include <math.h>

/*
 * 这是姿态四元数误差到角速度、再到三轴控制请求的串级框架。
 * prev->accel_applied_model 来自执行器模型，不是舵机位置传感器反馈。
 * 当前实飞已表明该控制算法不可用；修改前必须先核对坐标、符号和舵效矩阵。
 */

static FlightVec3 V(float x,float y,float z) { FlightVec3 a={x,y,z}; return a; }
static float Filter(float old,float value,float hz,float dt)
{ float a=1.0f-expf(-6.28318530718f*hz*dt); return old+a*(value-old); }
static float Component(FlightVec3 v,uint8_t i)
{ return (i==0U)?v.x:((i==1U)?v.y:v.z); }
static void SetComponent(FlightVec3 *v,uint8_t i,float x)
{ if(i==0U)v->x=x; else if(i==1U)v->y=x; else v->z=x; }

void FlightControl_Reset(FlightControlState *s)
{
  if(!s) return;
  s->integral=V(0,0,0); s->previous_omega_sp=V(0,0,0);
  s->previous_gyro=V(0,0,0); s->gyro_filtered=V(0,0,0);
  s->accel_filtered=V(0,0,0); s->omega_sp_accel_filtered=V(0,0,0);
  s->half_turn_axis=V(1,0,0); s->derivative_valid=0U;
  s->previous_q_nb.w=1.0f; s->previous_q_nb.x=0.0f;
  s->previous_q_nb.y=0.0f; s->previous_q_nb.z=0.0f;
}

uint8_t FlightControl_Update(const FlightConfig *c,const IMU_Sample *imu,
                             const AttitudeReference *ref,const ActuatorFeedback *prev,
                             float dt,FlightControlState *s,ControlRequest *out)
{
  FlightQuat q,qe,qdelta; FlightVec3 e,ff,sp,oldsp,dsp,ameas,err,request;
  uint8_t i;
  if(!c||!imu||!ref||!prev||!s||!out||dt<=0.0f||dt>0.010f||
     !(imu->flags&IMU_FLAG_VALID)) return 0U;
  q=imu->q_nb; if(!FlightMath_QuatNormalize(&q)) return 0U;
  /* qe 表示当前姿态到参考姿态的误差；四元数方向必须与 q_nb 约定一致。 */
  qe=FlightMath_QuatMultiply(FlightMath_QuatConjugate(q),ref->q_nb);
  if(!FlightMath_QuatLog(qe,&e,s->half_turn_axis)) return 0U;
  if(FlightMath_VecNorm(e)>1.0e-4f)
    s->half_turn_axis=FlightMath_VecScale(e,1.0f/FlightMath_VecNorm(e));
  ff=FlightMath_QuatRotate(qe,ref->omega_ref_rps);
  sp=V(ff.x+c->attitude_kp_per_s[0]*e.x,
       ff.y+c->attitude_kp_per_s[1]*e.y,
       ff.z+c->attitude_kp_per_s[2]*e.z);
  qdelta=FlightMath_QuatMultiply(FlightMath_QuatConjugate(q),s->previous_q_nb);
  oldsp=FlightMath_QuatRotate(qdelta,s->previous_omega_sp);
  for(i=0U;i<3U;i++)
  {
    float target=FlightMath_Clamp(Component(sp,i),-c->omega_sp_limit_rps[i],c->omega_sp_limit_rps[i]);
    float d=FlightMath_Clamp(target-Component(oldsp,i),
                 -c->omega_sp_slew_rps2[i]*dt,c->omega_sp_slew_rps2[i]*dt);
    SetComponent(&sp,i,Component(oldsp,i)+d);
  }
  dsp=FlightMath_VecScale(FlightMath_VecAdd(sp,FlightMath_VecScale(oldsp,-1.0f)),1.0f/dt);
  dsp=FlightMath_VecAdd(dsp,FlightMath_VecScale(
       FlightMath_VecCross(imu->gyro_rps,sp),-1.0f));
  s->omega_sp_accel_filtered=V(Filter(s->omega_sp_accel_filtered.x,dsp.x,c->derivative_lpf_hz,dt),
                               Filter(s->omega_sp_accel_filtered.y,dsp.y,c->derivative_lpf_hz,dt),
                               Filter(s->omega_sp_accel_filtered.z,dsp.z,c->derivative_lpf_hz,dt));
  s->gyro_filtered=V(Filter(s->gyro_filtered.x,imu->gyro_rps.x,c->gyro_lpf_hz,dt),
                     Filter(s->gyro_filtered.y,imu->gyro_rps.y,c->gyro_lpf_hz,dt),
                     Filter(s->gyro_filtered.z,imu->gyro_rps.z,c->gyro_lpf_hz,dt));
  err=FlightMath_VecAdd(sp,FlightMath_VecScale(s->gyro_filtered,-1.0f));
  if(s->derivative_valid)
    ameas=FlightMath_VecScale(FlightMath_VecAdd(imu->gyro_rps,FlightMath_VecScale(s->previous_gyro,-1.0f)),1.0f/dt);
  else ameas=V(0,0,0);
  s->accel_filtered=V(Filter(s->accel_filtered.x,ameas.x,c->derivative_lpf_hz,dt),
                      Filter(s->accel_filtered.y,ameas.y,c->derivative_lpf_hz,dt),
                      Filter(s->accel_filtered.z,ameas.z,c->derivative_lpf_hz,dt));
  /* 角速度内环：前馈 + 阻尼 + P/I - 测量角加速度 D。 */
  request=V(s->omega_sp_accel_filtered.x+c->aero_damping[0]*sp.x+c->rate_kp[0]*err.x+s->integral.x-c->rate_kd[0]*s->accel_filtered.x,
            s->omega_sp_accel_filtered.y+c->aero_damping[1]*sp.y+c->rate_kp[1]*err.y+s->integral.y-c->rate_kd[1]*s->accel_filtered.y,
            s->omega_sp_accel_filtered.z+c->aero_damping[2]*sp.z+c->rate_kp[2]*err.z+s->integral.z-c->rate_kd[2]*s->accel_filtered.z);
  for(i=0U;i<3U;i++)
  {
    float raw=Component(request,i);
    float applied=Component(prev->accel_applied_model,i);
    float sat=FlightMath_Clamp(raw,-c->accel_limit_rps2[i],c->accel_limit_rps2[i]);
    float integ=Component(s->integral,i)+dt*(c->rate_ki[i]*Component(err,i)+
                c->rate_kaw_per_s[i]*(applied-raw));
    SetComponent(&s->integral,i,FlightMath_Clamp(integ,-10.0f,10.0f));
    SetComponent(&request,i,sat);
  }
  s->previous_omega_sp=sp; s->previous_gyro=imu->gyro_rps;
  s->previous_q_nb=q; s->derivative_valid=1U;
  out->omega_sp_rps=sp; out->accel_request=request; return 1U;
}
