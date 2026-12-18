#include "bit_open_control.h"
#include "alg_qekf.h"
#include "flight_math.h"
#include "alg_pid.h"
#include "alg_ballistic_solution.h"
#include "wing.h"
#include "ins.h"
#include "config.h"
#include <math.h>
#include <string.h>

#define BIT_QEKF_XHAT_SIZE 6U
#define BIT_QEKF_Z_SIZE 3U
typedef struct
{
  INS_DataTypeDef ins;
  float ekf_FilteredValue[BIT_QEKF_XHAT_SIZE];
  float ekf_MeasureVector[BIT_QEKF_Z_SIZE];
  float ekf_xhat_data[BIT_QEKF_XHAT_SIZE];
  float ekf_xhatminus_data[BIT_QEKF_XHAT_SIZE];
  float ekf_z_data[BIT_QEKF_Z_SIZE];
  float ekf_P_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_Pminus_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_F_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_FT_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_H_data[BIT_QEKF_Z_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_HT_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_Z_SIZE];
  float ekf_Q_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_R_data[BIT_QEKF_Z_SIZE*BIT_QEKF_Z_SIZE];
  float ekf_K_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_Z_SIZE];
  float ekf_S_data[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_temp_matrix_data1[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_temp_matrix_data2[BIT_QEKF_XHAT_SIZE*BIT_QEKF_XHAT_SIZE];
  float ekf_temp_vector_data1[BIT_QEKF_XHAT_SIZE];
  float ekf_temp_vector_data2[BIT_QEKF_XHAT_SIZE];
  uint8_t valid;
} BitSnapshot;
static Quaternion_DataTypeDef qekf;
static BMI088_DataTypeDef bmi;
static INS_DataTypeDef ins;
static Alg_BallisticDirTypeDef ballistic;
static wing_typedef wing;
static servo_typedef servos[4];
static int dirs[4]={1,1,1,1};
static BitSnapshot snapshots[2];
static uint8_t snapshot_head,snapshot_count;
static PID_TypeDef pid_v,pid_h,pid_r;
static PID_TypeDef pid_v_omega;
static FuzzyPID_TypeDef fuzzy_v_omega,fuzzy_h_omega,fuzzy_r_omega;
static float fuzzy_h_kp[7]={2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};
static float fuzzy_h_ki[7]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
static float fuzzy_h_kd[7]={0.003f,0.0025f,0.0015f,0.001f,0.0015f,0.0025f,0.003f};
static float fuzzy_v_kp[7]={2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};
static float fuzzy_v_ki[7]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
static float fuzzy_v_kd[7]={0.003f,0.0025f,0.0015f,0.001f,0.0015f,0.0025f,0.003f};
static float fuzzy_r_kp[7]={0.2f,0.08f,0.05f,0.03f,0.05f,0.08f,0.2f};
static float fuzzy_r_ki[7]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};
static float fuzzy_r_kd[7]={0.001f,0.001f,0.001f,0.001f,0.001f,0.001f,0.001f};
static Interval fuzzy_h_range,fuzzy_h_change_range;
static Interval fuzzy_v_range,fuzzy_v_change_range;
static Interval fuzzy_r_range,fuzzy_r_change_range;
static uint8_t table_ready;
static BitOpenControlLog control_log;

static float clampf(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}

uint8_t BitOpenControl_Init(BitOpenControl *c)
{
  if (c == NULL) return 0U;
  memset(c,0,sizeof(*c)); c->phase=BIT_OPEN_PHASE_GUARD;
  memset(&control_log,0,sizeof(control_log));
  c->last_sequence=0xFFFFFFFFUL;
  memset(&ins,0,sizeof(ins)); memset(&bmi,0,sizeof(bmi));
  if (!QEKF_Init(&qekf,10.0f,0.01f,1000.0f,1.0f,0.03f)) return 0U;
  ins.q=qekf; ins.bmi088=&bmi; ins.Correction_Matrix[0]=-1.0f; ins.Correction_Matrix[4]=-1.0f; ins.Correction_Matrix[8]=1.0f;
  if (!Alg_BallisticDir_Init(&ballistic,0.01f,0.1f)) return 0U;
  wing_init(&wing,servos,dirs); table_ready=1U; snapshot_head=0U; snapshot_count=0U;
  PID_Init(&pid_v,0.25f,0.0f,0.001f,0.0f,1.0f,10.0f,50.0f,100.0f);
  PID_Init(&pid_h,0.15f,0.0f,0.001f,0.0f,1.0f,10.0f,50.0f,100.0f);
  PID_Init(&pid_r,0.10f,0.0f,0.001f,0.0f,0.2f,7.0f,50.0f,100.0f);
  PID_Init(&pid_v_omega,0.0f,0.0f,0.001f,0.0f,1.0f,10.0f,50.0f,100.0f);
  fuzzy_h_range.left=-0.5f; fuzzy_h_range.right=0.5f;
  fuzzy_h_change_range.left=-0.01f; fuzzy_h_change_range.right=0.01f;
  fuzzy_v_range.left=-1.0f; fuzzy_v_range.right=1.0f;
  fuzzy_v_change_range.left=-0.01f; fuzzy_v_change_range.right=0.01f;
  fuzzy_r_range.left=-0.5f; fuzzy_r_range.right=0.5f;
  fuzzy_r_change_range.left=-0.01f; fuzzy_r_change_range.right=0.01f;
  FuzzyPID_Init(&fuzzy_h_omega,fuzzy_h_kp,fuzzy_h_ki,fuzzy_h_kd,&fuzzy_h_range,&fuzzy_h_change_range,0.0f,1.0f,5.0f,50.0f,100.0f);
  FuzzyPID_Init(&fuzzy_v_omega,fuzzy_v_kp,fuzzy_v_ki,fuzzy_v_kd,&fuzzy_v_range,&fuzzy_v_change_range,0.0f,1.0f,5.0f,50.0f,100.0f);
  FuzzyPID_Init(&fuzzy_r_omega,fuzzy_r_kp,fuzzy_r_ki,fuzzy_r_kd,&fuzzy_r_range,&fuzzy_r_change_range,0.0f,1.0f,3.0f,50.0f,100.0f);
  c->initialized=1U;
  return 1U;
}
void BitOpenControl_Reset(BitOpenControl *c)
{
  if(c)
  {
    c->phase=BIT_OPEN_PHASE_GUARD; c->target_captured=0U; c->snapshot_valid=0U;
    c->last_sequence=0xFFFFFFFFUL; c->last_snapshot_ms=0U;
    c->initial_horizontal_deg=0.0f; c->initial_vertical_deg=0.0f;
    c->initial_roll_deg=0.0f; c->target_roll_deg=0.0f;
    memset(c->fin_deg,0,sizeof(c->fin_deg));
  }
  PID_Clear(&pid_v); PID_Clear(&pid_h); PID_Clear(&pid_r); PID_Clear(&pid_v_omega);
  FuzzyPID_Clear(&fuzzy_v_omega); FuzzyPID_Clear(&fuzzy_h_omega); FuzzyPID_Clear(&fuzzy_r_omega);
  memset(&control_log,0,sizeof(control_log)); snapshot_head=0U; snapshot_count=0U;
}
uint8_t BitOpenControl_RollbackReady(const BitOpenControl *c){return (c&&c->snapshot_valid)?1U:0U;}
void BitOpenControl_GetLogData(const BitOpenControl *c,BitOpenControlLog *d)
{
  if(!c||!d) return;
  /* QEKF Euler angles, including continuous roll, are already degrees. */
  control_log.measured_deg[0]=ins.roll_consequent;
  control_log.measured_deg[1]=ballistic.face_vertical_angle;
  control_log.measured_deg[2]=ballistic.face_horizontal_angle_cont;
  control_log.target_deg[0]=c->target_roll_deg;
  control_log.target_deg[1]=c->initial_vertical_deg;
  control_log.target_deg[2]=c->initial_horizontal_deg;
  *d=control_log;
}
static void save_snapshot(void)
{
  BitSnapshot *s=&snapshots[snapshot_head];
  s->ins=ins;
  memcpy(s->ekf_FilteredValue,ins.q.ekf.FilteredValue,sizeof(s->ekf_FilteredValue));
  memcpy(s->ekf_MeasureVector,ins.q.ekf.MeasureVector,sizeof(s->ekf_MeasureVector));
  memcpy(s->ekf_xhat_data,ins.q.ekf.xhat_data,sizeof(s->ekf_xhat_data));
  memcpy(s->ekf_xhatminus_data,ins.q.ekf.xhatminus_data,sizeof(s->ekf_xhatminus_data));
  memcpy(s->ekf_z_data,ins.q.ekf.z_data,sizeof(s->ekf_z_data));
  memcpy(s->ekf_P_data,ins.q.ekf.P_data,sizeof(s->ekf_P_data));
  memcpy(s->ekf_Pminus_data,ins.q.ekf.Pminus_data,sizeof(s->ekf_Pminus_data));
  memcpy(s->ekf_F_data,ins.q.ekf.F_data,sizeof(s->ekf_F_data));
  memcpy(s->ekf_FT_data,ins.q.ekf.FT_data,sizeof(s->ekf_FT_data));
  memcpy(s->ekf_H_data,ins.q.ekf.H_data,sizeof(s->ekf_H_data));
  memcpy(s->ekf_HT_data,ins.q.ekf.HT_data,sizeof(s->ekf_HT_data));
  memcpy(s->ekf_Q_data,ins.q.ekf.Q_data,sizeof(s->ekf_Q_data));
  memcpy(s->ekf_R_data,ins.q.ekf.R_data,sizeof(s->ekf_R_data));
  memcpy(s->ekf_K_data,ins.q.ekf.K_data,sizeof(s->ekf_K_data));
  memcpy(s->ekf_S_data,ins.q.ekf.S_data,sizeof(s->ekf_S_data));
  memcpy(s->ekf_temp_matrix_data1,ins.q.ekf.temp_matrix_data1,sizeof(s->ekf_temp_matrix_data1));
  memcpy(s->ekf_temp_matrix_data2,ins.q.ekf.temp_matrix_data2,sizeof(s->ekf_temp_matrix_data2));
  memcpy(s->ekf_temp_vector_data1,ins.q.ekf.temp_vector_data1,sizeof(s->ekf_temp_vector_data1));
  memcpy(s->ekf_temp_vector_data2,ins.q.ekf.temp_vector_data2,sizeof(s->ekf_temp_vector_data2));
  s->valid=1U; snapshot_head=(uint8_t)((snapshot_head+1U)%2U); if(snapshot_count<2U) snapshot_count++;
}
static uint8_t rollback_latest(void)
{
  uint8_t i; BitSnapshot *s;
  if(snapshot_count==0U)return 0U;
  i=(uint8_t)((snapshot_head+1U)%2U); s=&snapshots[i];
  if(!s->valid)return 0U;
  ins=s->ins;
  memcpy(ins.q.ekf.FilteredValue,s->ekf_FilteredValue,sizeof(s->ekf_FilteredValue));
  memcpy(ins.q.ekf.MeasureVector,s->ekf_MeasureVector,sizeof(s->ekf_MeasureVector));
  memcpy(ins.q.ekf.xhat_data,s->ekf_xhat_data,sizeof(s->ekf_xhat_data));
  memcpy(ins.q.ekf.xhatminus_data,s->ekf_xhatminus_data,sizeof(s->ekf_xhatminus_data));
  memcpy(ins.q.ekf.z_data,s->ekf_z_data,sizeof(s->ekf_z_data));
  memcpy(ins.q.ekf.P_data,s->ekf_P_data,sizeof(s->ekf_P_data));
  memcpy(ins.q.ekf.Pminus_data,s->ekf_Pminus_data,sizeof(s->ekf_Pminus_data));
  memcpy(ins.q.ekf.F_data,s->ekf_F_data,sizeof(s->ekf_F_data));
  memcpy(ins.q.ekf.FT_data,s->ekf_FT_data,sizeof(s->ekf_FT_data));
  memcpy(ins.q.ekf.H_data,s->ekf_H_data,sizeof(s->ekf_H_data));
  memcpy(ins.q.ekf.HT_data,s->ekf_HT_data,sizeof(s->ekf_HT_data));
  memcpy(ins.q.ekf.Q_data,s->ekf_Q_data,sizeof(s->ekf_Q_data));
  memcpy(ins.q.ekf.R_data,s->ekf_R_data,sizeof(s->ekf_R_data));
  memcpy(ins.q.ekf.K_data,s->ekf_K_data,sizeof(s->ekf_K_data));
  memcpy(ins.q.ekf.S_data,s->ekf_S_data,sizeof(s->ekf_S_data));
  memcpy(ins.q.ekf.temp_matrix_data1,s->ekf_temp_matrix_data1,sizeof(s->ekf_temp_matrix_data1));
  memcpy(ins.q.ekf.temp_matrix_data2,s->ekf_temp_matrix_data2,sizeof(s->ekf_temp_matrix_data2));
  memcpy(ins.q.ekf.temp_vector_data1,s->ekf_temp_vector_data1,sizeof(s->ekf_temp_vector_data1));
  memcpy(ins.q.ekf.temp_vector_data2,s->ekf_temp_vector_data2,sizeof(s->ekf_temp_vector_data2));
  qekf=ins.q; return 1U;
}
static void update_ins(const IMU_Sample *s,uint8_t use_imu){ uint8_t i; bmi.accel.x=s->accel_mps2.x; bmi.accel.y=s->accel_mps2.y; bmi.accel.z=s->accel_mps2.z; bmi.gyro.pitch=s->gyro_rps.x; bmi.gyro.roll=s->gyro_rps.y; bmi.gyro.yaw=s->gyro_rps.z; QEKF_Update(&qekf,bmi.gyro.pitch,bmi.gyro.roll,bmi.gyro.yaw,bmi.accel.x,bmi.accel.y,bmi.accel.z,0.001f,use_imu); ins.q=qekf; for(i=0U;i<3U;i++){ins.gyro[i]=((i==0U)?bmi.gyro.pitch:(i==1U?bmi.gyro.roll:bmi.gyro.yaw))*ins.Correction_Matrix[i*3+i]; ins.accel[i]=((i==0U)?bmi.accel.x:(i==1U?bmi.accel.y:bmi.accel.z))*ins.Correction_Matrix[i*3+i];} ins.pitch=ins.q.pitch* -1.0f; ins.roll=ins.q.roll* -1.0f; ins.yaw=ins.q.yaw; ins.pitch_consequent=ins.q.pitch_consequent*-1.0f; ins.roll_consequent=ins.q.roll_consequent*-1.0f; ins.yaw_consequent=ins.q.yaw_consequent; }
void BitOpenControl_ObservePrelaunch(BitOpenControl *c,const IMU_Sample *s)
{
  uint32_t now_ms;
  if(!c||!s||!c->initialized||s->sequence==c->last_sequence)return;
  c->last_sequence=s->sequence;
  update_ins(s,1U);
  Alg_BallisticDir_UpdateFromINS(&ballistic,&ins,1U);
  now_ms=s->time_us/1000U;
  if(snapshot_count==0U || (uint32_t)(now_ms-c->last_snapshot_ms)>=500U)
  { save_snapshot(); c->last_snapshot_ms=now_ms; }
}
uint8_t BitOpenControl_Update(BitOpenControl *c,const IMU_Sample *s,const FlightConfig *cfg,uint32_t elapsed_ms,uint8_t weightless,float out[4])
{
  float alpha_yaw,alpha_pitch,alpha_roll,imu_yaw,imu_pitch;
  uint8_t i;
  (void)cfg;
  if(!c||!s||!out||!c->initialized||!table_ready)return 0U;
  if(!FlightMath_IsFinite(s->gyro_rps.x)||!FlightMath_IsFinite(s->gyro_rps.y)||
     !FlightMath_IsFinite(s->gyro_rps.z)||!FlightMath_IsFinite(s->accel_mps2.x)||
     !FlightMath_IsFinite(s->accel_mps2.y)||!FlightMath_IsFinite(s->accel_mps2.z)) return 0U;
  if(s->sequence==c->last_sequence){memset(out,0,4U*sizeof(float)); return 1U;}
  c->last_sequence=s->sequence;
  update_ins(s,weightless?0U:1U);
  Alg_BallisticDir_UpdateFromINS(&ballistic,&ins,weightless?0U:1U);
  if(!c->target_captured && (weightless || elapsed_ms>100U))
  {
    if(!rollback_latest()){c->snapshot_valid=0U; return 0U;}
    Alg_BallisticDir_UpdateFromINS(&ballistic,&ins,0U);
    c->initial_horizontal_deg=ballistic.face_horizontal_angle_cont;
    c->initial_vertical_deg=ballistic.face_vertical_angle;
    c->initial_roll_deg=ins.roll_consequent;
    c->target_roll_deg=(c->initial_roll_deg>=0.0f)?(float)((long)(c->initial_roll_deg/360.0f + 0.5f))*360.0f:(float)((long)(c->initial_roll_deg/360.0f - 0.5f))*360.0f;
    c->target_captured=1U; c->snapshot_valid=1U;
  }
  if(!c->target_captured || (elapsed_ms<=100U && !weightless))
  { c->phase=BIT_OPEN_PHASE_GUARD; memset(out,0,4*sizeof(float)); return 1U; }
  if(elapsed_ms<4000U)
    c->phase=(elapsed_ms<=500U)?BIT_OPEN_PHASE_STAGE1:BIT_OPEN_PHASE_STAGE2;
  else
  { c->phase=BIT_OPEN_PHASE_FINISHED; memset(out,0,4*sizeof(float)); return 1U; }

  PID_SetRef(&pid_h,c->initial_horizontal_deg);
  PID_SetFdb(&pid_h,ballistic.face_horizontal_angle_cont);
  FuzzyPID_SetRef(&fuzzy_h_omega,PID_Calc(&pid_h));
  FuzzyPID_SetFdb(&fuzzy_h_omega,ballistic.omega_face_horizontal);
  alpha_yaw=FuzzyPID_Calc(&fuzzy_h_omega);

  PID_SetRef(&pid_r,c->target_roll_deg);
  PID_SetFdb(&pid_r,ins.roll_consequent);
  FuzzyPID_SetRef(&fuzzy_r_omega,PID_Calc(&pid_r));
  FuzzyPID_SetFdb(&fuzzy_r_omega,ins.gyro[1]);
  alpha_roll=FuzzyPID_Calc(&fuzzy_r_omega);
  control_log.output[0]=alpha_roll; control_log.kp[0]=fuzzy_r_omega.kp;
  control_log.error_deg[0]=fuzzy_r_omega.ref-fuzzy_r_omega.fdb;

  if(c->phase==BIT_OPEN_PHASE_STAGE1)
  {
    PID_SetRef(&pid_v,c->initial_vertical_deg);
    PID_SetFdb(&pid_v,ballistic.face_vertical_angle);
    FuzzyPID_SetRef(&fuzzy_v_omega,PID_Calc(&pid_v));
    FuzzyPID_SetFdb(&fuzzy_v_omega,ballistic.omega_face_vertical);
    alpha_pitch=FuzzyPID_Calc(&fuzzy_v_omega);
  }
  else
  {
    PID_Clear(&pid_v); FuzzyPID_Clear(&fuzzy_v_omega);
    PID_SetRef(&pid_v_omega,0.0f);
    PID_SetFdb(&pid_v_omega,ballistic.omega_face_vertical);
    alpha_pitch=PID_Calc(&pid_v_omega);
  }
  control_log.output[1]=alpha_pitch;
  control_log.kp[1]=(c->phase==BIT_OPEN_PHASE_STAGE1)?fuzzy_v_omega.kp:pid_v_omega.kp;
  control_log.output[2]=alpha_yaw; control_log.kp[2]=fuzzy_h_omega.kp;
  control_log.error_deg[1]=(c->phase==BIT_OPEN_PHASE_STAGE1)?
    (fuzzy_v_omega.ref-fuzzy_v_omega.fdb):(pid_v_omega.ref-pid_v_omega.fdb);
  control_log.error_deg[2]=fuzzy_h_omega.ref-fuzzy_h_omega.fdb;
  if(!FlightMath_IsFinite(alpha_roll)||!FlightMath_IsFinite(alpha_pitch)||
     !FlightMath_IsFinite(alpha_yaw)) return 0U;
  if(Alg_BallisticDir_InversePlaneOmegaToImuYawPitch(&ballistic,alpha_pitch,alpha_yaw,&imu_yaw,&imu_pitch)!=0)return 0U;
  if(!FlightMath_IsFinite(imu_yaw)||!FlightMath_IsFinite(imu_pitch)) return 0U;
  wing_set_alpha(&wing,clampf(imu_yaw,-10.0f,10.0f),clampf(imu_pitch,-10.0f,10.0f),clampf(alpha_roll,-10.0f,10.0f));
  for(i=0U;i<4U;i++){c->fin_deg[i]=wing.angle[i]; out[i]=c->fin_deg[i]*0.0174532925199433f;}
  return 1U;
}

