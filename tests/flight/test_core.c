#include "flight_math.h"
#include "flight_config.h"
#include "flight_reference.h"
#include "flight_control.h"
#include "control_allocator.h"
#include "flight_log.h"
#include "flight_log_csv.h"
#include "servo_limits.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static int closef(float a,float b,float e) { return fabsf(a-b)<e; }

static void TestAnchorWithoutWindow(const FlightConfig *c)
{
  FlightReferenceState s={0}; AttitudeReference ref;
  FlightQuat q=FlightMath_QuatZYX(-0.99f,0.05f,-c->theta0_rad);
  uint8_t i; float previous_rate=0.0f;
  FlightReference_ClearAnchor(&s);
  assert(FlightReference_SetAnchor(&s,q));
  assert(closef(s.launch_roll_rad,-c->theta0_rad,0.001f));
  assert(closef(s.launch_yaw_rad,-0.99f,0.001f));
  FlightReference_Reset(&s,q);
  assert(closef(FlightMath_VecNorm(s.omega_ref),0.0f,1.0e-6f));
  for(i=0U;i<100U;i++)
  {
    float rate;
    assert(FlightReference_Update(c,&s,0.005f,0.08f+(float)i*0.005f,&ref));
    rate=FlightMath_VecNorm(s.omega_ref);
    assert(rate<=c->reference_omega_max_rps+1.0e-4f);
    assert(rate-previous_rate<=c->reference_alpha_max_rps2*0.005f+1.0e-4f);
    previous_rate=rate;
  }
  FlightReference_ClearAnchor(&s);
  assert(!s.anchor_valid && !s.initialized);
  assert(!FlightReference_SetAnchor(&s,(FlightQuat){0}));
  assert(FlightReference_SetAnchor(&s,q));
  assert(s.anchor_valid);
}

static void TestReferenceAxis(const FlightConfig *c)
{
  FlightReferenceState state={0}; AttitudeReference target;
  FlightQuat anchor=FlightMath_QuatZYX(0.2f,0.1f,-c->theta0_rad);
  FlightQuat q; float roll,pitch,yaw,previous_roll=-c->theta0_rad;
  uint16_t step;
  assert(!FlightReference_Update(c,&state,0.005f,0.0f,&target));
  assert(FlightReference_SetAnchor(&state,anchor));
  FlightReference_Reset(&state,anchor);
  for(step=0U;step<=800U;step++)
  {
    assert(FlightReference_Update(c,&state,0.005f,(float)step*0.005f,&target));
    q=target.q_nb;
    roll=atan2f(2.0f*(q.w*q.x+q.y*q.z),1.0f-2.0f*(q.x*q.x+q.y*q.y));
    pitch=asinf(fmaxf(-1.0f,fminf(1.0f,2.0f*(q.w*q.y-q.z*q.x))));
    yaw=atan2f(2.0f*(q.w*q.z+q.x*q.y),1.0f-2.0f*(q.y*q.y+q.z*q.z));
    assert(closef(pitch,0.1f,0.025f));
    assert(closef(yaw,0.2f,0.025f));
    assert(roll>=previous_roll-0.002f);
    assert(FlightMath_VecNorm(target.omega_ref_rps)<=c->reference_omega_max_rps+0.001f);
    previous_roll=roll;
  }
  assert(previous_roll>0.0f);
  assert(closef(state.launch_pitch_rad,0.1f,1.0e-5f));
  assert(closef(state.launch_yaw_rad,0.2f,1.0e-5f));
  FlightReference_Reset(&state,FlightMath_QuatZYX(-0.4f,-0.3f,0.0f));
  assert(closef(state.launch_pitch_rad,0.1f,1.0e-5f));
  assert(closef(state.launch_yaw_rad,0.2f,1.0e-5f));
  assert(FlightReference_Update(c,&state,0.005f,0.0f,&target));
  assert(closef(state.launch_pitch_rad,0.1f,1.0e-5f));
  assert(closef(state.launch_yaw_rad,0.2f,1.0e-5f));
  assert(FlightReference_SetAnchor(&state,FlightMath_QuatZYX(3.124f,0.0f,-c->theta0_rad)));
  FlightReference_Reset(&state,FlightMath_QuatZYX(3.124f,0.0f,-c->theta0_rad));
  for(step=0U;step<200U;step++)
    assert(FlightReference_Update(c,&state,0.005f,(float)step*0.005f,&target));
  q=target.q_nb;
  yaw=atan2f(2.0f*(q.w*q.z+q.x*q.y),1.0f-2.0f*(q.y*q.y+q.z*q.z));
  assert(closef(yaw,3.124f,0.025f));
}

int main(void)
{
  FlightQuat q,qn; FlightVec3 v,logv;
  FlightConfig c; FlightReferenceState rs; AttitudeReference ref;
  FlightControlState cs; IMU_Sample imu; ActuatorFeedback fb; ControlRequest cr;
  AllocationResult ar; float previous[4]={0,0,0,0}; uint8_t i;
  q=FlightMath_QuatZYX(0.0f,0.0f,0.0f); qn=q;
  assert(FlightMath_QuatNormalize(&qn)); assert(closef(qn.w,1.0f,1.0e-6f));
  v.x=0.0f; v.y=0.0f; v.z=1.0f;
  q=FlightMath_QuatExp(v); assert(FlightMath_QuatLog(q,&logv,(FlightVec3){1,0,0}));
  assert(closef(logv.z,1.0f,1.0e-5f));
  q.w=-q.w; q.x=-q.x; q.y=-q.y; q.z=-q.z;
  assert(FlightMath_QuatLog(q,&logv,(FlightVec3){1,0,0})); assert(closef(logv.z,1.0f,1.0e-5f));

  FlightConfig_LoadExample(&c); assert(FlightConfig_Validate(&c));
  TestAnchorWithoutWindow(&c);
  TestReferenceAxis(&c);
  {
    const float expected[3][4]={{1.0f,-1.0f,-1.0f,1.0f},
                                {1.0f,1.0f,1.0f,1.0f},
                                {1.0f,-1.0f,1.0f,-1.0f}};
    const FlightVec3 single[3]={{0.08f,0.0f,0.0f},
                                {0.0f,0.08f,0.0f},
                                {0.0f,0.0f,0.08f}};
    AllocationResult mixed; float fin_sum[4]={0}; uint8_t axis,j;
    for(axis=0U;axis<3U;axis++)
    {
      assert(ControlAllocator_Update(&c,single[axis],0.005f,previous,0.1f,&ar));
      for(j=0U;j<4U;j++)
      {
        assert(c.servo_e[axis][j]==expected[axis][j]);
        assert(ar.fin_rad[j]*expected[axis][j]>0.0f);
        fin_sum[j]+=ar.fin_rad[j];
      }
    }
    assert(ControlAllocator_Update(&c,(FlightVec3){0.08f,0.08f,0.08f},
                                   0.005f,previous,0.1f,&mixed));
    for(j=0U;j<4U;j++)
    {
      assert(closef(mixed.fin_rad[j],fin_sum[j],1.0e-4f));
      assert(mixed.fin_rad[j]>=c.fin_min_rad[j] && mixed.fin_rad[j]<=c.fin_max_rad[j]);
    }
    assert(mixed.achieved.x>0.0f && mixed.achieved.y>0.0f && mixed.achieved.z>0.0f);
  }
  c.calibrated=0U; assert(!FlightConfig_Validate(&c));
  c.calibrated=1U;
  for(i=0U;i<4U;i++)
  {
    float low=c.servo_trim_us[i]+c.servo_direction[i]*c.fin_min_rad[i]*c.servo_us_per_rad_neg[i];
    float high=c.servo_trim_us[i]+c.servo_direction[i]*c.fin_max_rad[i]*c.servo_us_per_rad_pos[i];
    assert(closef(c.servo_min_us[i],(float)SERVO_PWM_MIN_US,1.0e-4f));
    assert(closef(c.servo_max_us[i],(float)SERVO_PWM_MAX_US,1.0e-4f));
    assert(closef(fminf(low,high),(float)SERVO_PWM_MIN_US,1.0e-4f));
    assert(closef(fmaxf(low,high),(float)SERVO_PWM_MAX_US,1.0e-4f));
  }
  c.servo_direction[0]=-1.0f; assert(FlightConfig_Validate(&c));
  assert(FlightReference_SetAnchor(&rs,FlightMath_QuatZYX(0.0f,0.0f,-c.theta0_rad)));
  FlightReference_Reset(&rs,FlightMath_QuatZYX(0.0f,0.0f,-c.theta0_rad));
  for(i=0U;i<20U;i++) assert(FlightReference_Update(&c,&rs,0.005f,(float)i*0.005f,&ref));
  assert(FlightMath_IsFinite(ref.q_nb.w));

  memset(&imu,0,sizeof(imu)); memset(&fb,0,sizeof(fb));
  imu.flags=IMU_FLAG_VALID; imu.q_nb=FlightMath_QuatZYX(0,0,0); imu.gyro_rps=(FlightVec3){0,0,0};
  ref.q_nb=FlightMath_QuatZYX(0,0.05f,0); ref.omega_ref_rps=(FlightVec3){0,0,0};
  FlightControl_Reset(&cs); assert(FlightControl_Update(&c,&imu,&ref,&fb,0.005f,&cs,&cr));
  assert(cr.omega_sp_rps.y>0.0f);

  assert(ControlAllocator_Update(&c,(FlightVec3){0.1f,-0.1f,0.05f},0.005f,previous,0.1f,&ar));
  for(i=0U;i<4U;i++) assert(ar.fin_rad[i]>=c.fin_min_rad[i]&&ar.fin_rad[i]<=c.fin_max_rad[i]);
  assert(FlightMath_IsFinite(ar.residual.x));
  {
    FlightConfig bad=c;
    memset(bad.servo_e,0,sizeof(bad.servo_e));
    assert(!FlightConfig_Validate(&bad));
  }
  {
    FlightLogRecord r,got; uint8_t bytes[64]; char csv[256]; uint16_t csv_length;
    FlightLog_Init();
    for(i=0U;i<40U;i++)
    { memset(&r,0,sizeof(r)); r.time_us=i; r.face_measured_deg_x10[0]=(int16_t)i;
      r.applied_pulse_us[0]=1620U; FlightLog_Append(&r); }
    assert(FlightLog_Count()==FLIGHT_LOG_PRETRIGGER); assert(FlightLog_Get(0U,&got)); assert(got.time_us==8U);
    FlightLog_Trigger(); memset(&r,0,sizeof(r)); r.time_us=40U;
    r.applied_pulse_us[0]=1620U; FlightLog_Append(&r);
    assert(FlightLog_Get(0U,&got)); assert(got.time_us==8U);
    assert(got.face_measured_deg_x10[0]==8 && got.applied_pulse_us[0]==1620U);
    assert(FlightLogCsv_FormatRow(&got,0U,100U,csv,sizeof(csv),&csv_length));
    assert(csv_length>0U && strstr(csv,"0,0,8,0,0,0,0,8,")==csv);
    assert(FlightLog_Count()==33U); assert(FlightLog_Get(32U,&got)); assert(got.time_us==40U);
    assert(FlightLog_SerializeRecord(32U,bytes));
    assert(bytes[0]==40U&&bytes[1]==0U&&bytes[2]==0U&&bytes[3]==0U);
    assert(bytes[52]==(uint8_t)(1620U&0xFFU)&&bytes[53]==(uint8_t)(1620U>>8));
    FlightLog_SetLastError((uint8_t)FLIGHT_ERROR_ALLOCATOR);
    assert(FlightLog_Get(32U,&got)&&got.error_code==(uint8_t)FLIGHT_ERROR_ALLOCATOR);
  }
  return 0;
}
