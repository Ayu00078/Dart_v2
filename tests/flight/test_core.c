#include "flight_math.h"
#include "flight_config.h"
#include "flight_log.h"
#include "flight_log_csv.h"
#include "servo_limits.h"
#include <assert.h>
#include <math.h>
#include <string.h>

/* 浮点结果使用容差比较，避免测试依赖二进制浮点的精确相等。 */
static int closef(float a,float b,float e) { return fabsf(a-b)<e; }

int main(void)
{
  /* 四元数归一化：有效输入变为单位四元数，零向量和 NaN 必须被拒绝。 */
  FlightConfig c;
  uint8_t i;
  FlightQuat q={2.0f,0,0,0};
  assert(FlightMath_QuatNormalize(&q) && closef(q.w,1.0f,1.0e-6f));
  assert(!FlightMath_QuatNormalize(&(FlightQuat){0}));
  assert(!FlightMath_QuatNormalize(&(FlightQuat){NAN,0,0,0}));
  {
    /* 示例配置默认未标定；只有测试显式构造“已标定”副本才允许验证。 */
    FlightConfig example;
    FlightConfig_LoadExample(&example);
    assert(!example.calibrated && !FlightConfig_Validate(&example));
    c=example;
 c.calibrated=1U; /* 仅为主机数学测试构造的模拟配置。 */
    assert(FlightConfig_Validate(&c));
  }
  c.calibrated=0U; assert(!FlightConfig_Validate(&c));
  c.calibrated=1U;
  for(i=0U;i<4U;i++)
  {
    /* 舵面正负端点经过方向与角度斜率换算后，应覆盖 PWM 总边界。 */
    float low=c.servo.trim_us[i]+c.servo.direction[i]*c.servo.fin_min_rad[i]*c.servo.us_per_rad_neg[i];
    float high=c.servo.trim_us[i]+c.servo.direction[i]*c.servo.fin_max_rad[i]*c.servo.us_per_rad_pos[i];
    assert(closef(c.servo.min_us[i],(float)SERVO_PWM_MIN_US,1.0e-4f));
    assert(closef(c.servo.max_us[i],(float)SERVO_PWM_MAX_US,1.0e-4f));
    assert(closef(fminf(low,high),(float)SERVO_PWM_MIN_US,1.0e-4f));
    assert(closef(fmaxf(low,high),(float)SERVO_PWM_MAX_US,1.0e-4f));
  }
  c.servo.direction[SERVO_RIGHT_UP]=-1.0f; assert(FlightConfig_Validate(&c));
  {
    /* 负向舵机方向合法；坏安装矩阵、NaN 中位值和非法行程必须拒绝。 */
    FlightConfig bad=c;
    bad.sensor_to_body[0][0]=1.0f;
    assert(!FlightConfig_Validate(&bad));
    bad=c; bad.servo.trim_us[SERVO_LEFT_UP]=NAN;
    assert(!FlightConfig_Validate(&bad));
    bad=c; bad.servo.fin_max_rad[SERVO_LEFT_DOWN]+=0.1f;
    assert(!FlightConfig_Validate(&bad));
    bad=c; bad.servo.direction[SERVO_RIGHT_DOWN]=0;
    assert(!FlightConfig_Validate(&bad));
  }
  {
    /* 触发前为环形缓存：写入 40 条后，32 条窗口从时间 8 开始。 */
    FlightLogRecord r,got; uint8_t bytes[64]; char csv[256]; uint16_t csv_length;
    FlightLog_Init();
    for(i=0U;i<40U;i++)
    { memset(&r,0,sizeof(r)); r.time_us=i; r.face_measured_deg_x10[0]=(int16_t)i;
      r.applied_pulse_us[SERVO_RIGHT_UP]=1620U; FlightLog_Append(&r); }
    assert(FlightLog_Count()==FLIGHT_LOG_PRETRIGGER); assert(FlightLog_Get(0U,&got)); assert(got.time_us==8U);
    /* 触发后顺序追加，继续检查 CSV、二进制小端序及末条错误码更新。 */
    FlightLog_Trigger(); memset(&r,0,sizeof(r)); r.time_us=40U;
    r.applied_pulse_us[SERVO_RIGHT_UP]=1620U; FlightLog_Append(&r);
    assert(FlightLog_Get(0U,&got)); assert(got.time_us==8U);
    assert(got.face_measured_deg_x10[0]==8 && got.applied_pulse_us[SERVO_RIGHT_UP]==1620U);
    assert(FlightLogCsv_FormatRow(&got,0U,100U,csv,sizeof(csv),&csv_length));
    assert(csv_length>0U && strstr(csv,"0,0,8,0,0,0,0,8,")==csv);
    assert(FlightLog_Count()==33U); assert(FlightLog_Get(32U,&got)); assert(got.time_us==40U);
    assert(FlightLog_SerializeRecord(32U,bytes));
    assert(bytes[0]==40U&&bytes[1]==0U&&bytes[2]==0U&&bytes[3]==0U);
    assert(bytes[52]==(uint8_t)(1620U&0xFFU)&&bytes[53]==(uint8_t)(1620U>>8));
    FlightLog_SetLastError((uint8_t)FLIGHT_ERROR_SERVO);
    assert(FlightLog_Get(32U,&got)&&got.error_code==(uint8_t)FLIGHT_ERROR_SERVO);
    {
      /* 冻结后数据和统计量不可变；追加与新故障都不能修改已完成日志快照。 */
      uint8_t frozen_bytes[64],after[64]; uint32_t clips=FlightLog_QuantizationClips();
      assert(FlightLog_SerializeRecord(32U,frozen_bytes));
      FlightLog_Freeze(2U);
      FlightLog_SetLastError((uint8_t)FLIGHT_ERROR_ACCEL_OVERLOAD);
      FlightLog_NoteQuantizationClip();
      FlightLog_NoteQuantizationClip();
      assert(FlightLog_Get(32U,&got)&&got.error_code==(uint8_t)FLIGHT_ERROR_SERVO);
      assert(FlightLog_SerializeRecord(32U,after));
      assert(memcmp(frozen_bytes,after,64U)==0);
      assert(FlightLog_QuantizationClips()==clips);
      memset(&r,0,sizeof(r)); r.time_us=99U; FlightLog_Append(&r);
      assert(FlightLog_Count()==33U);
    }
  }
  return 0;
}
