#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "imu_task.h"
#include "flight_config.h"

HostDwt host_dwt;
static uint32_t tick;
static BMI088_RawVector raw_accel = {0, 0, 5461};
static BMI088_RawVector raw_gyro = {0, 0, 0};

uint32_t HAL_GetTick(void) { return tick; }
BMI088_Status BMI088_Init(BMI088_Device *d, SPI_HandleTypeDef *s)
{
  (void)d; (void)s;
  return BMI088_OK;
}
BMI088_Status BMI088_ReadAccel(BMI088_Device *d, BMI088_RawVector *r)
{
  (void)d;
  *r = raw_accel;
  return BMI088_OK;
}
BMI088_Status BMI088_ReadGyro(BMI088_Device *d, BMI088_RawVector *r)
{
  (void)d;
  *r = raw_gyro;
  return BMI088_OK;
}

static void event(unsigned ms, int gyro, int accel)
{
  tick += ms;
  host_dwt.CYCCNT += ms * (HAL_RCC_GetHCLKFreq() / 1000U);
  if (gyro) IMU_OnDataReady(BMI088_GYRO_INT_Pin);
  if (accel) IMU_OnDataReady(BMI088_ACCEL_INT_Pin);
  IMU_Task();
}

static float quat_norm(const IMU_Sample *s)
{
  return sqrtf(s->q_nb.w * s->q_nb.w + s->q_nb.x * s->q_nb.x +
               s->q_nb.y * s->q_nb.y + s->q_nb.z * s->q_nb.z);
}

static float sample_roll_deg(const IMU_Sample *s)
{
  return atan2f(2.0f * (s->q_nb.w * s->q_nb.x + s->q_nb.y * s->q_nb.z),
                1.0f - 2.0f * (s->q_nb.x * s->q_nb.x + s->q_nb.y * s->q_nb.y)) *
         57.2957795131f;
}

static float sample_pitch_deg(const IMU_Sample *s)
{
  float sin_pitch = 2.0f * (s->q_nb.w * s->q_nb.y - s->q_nb.z * s->q_nb.x);
  if (sin_pitch > 1.0f) sin_pitch = 1.0f;
  if (sin_pitch < -1.0f) sin_pitch = -1.0f;
  return asinf(sin_pitch) * 57.2957795131f;
}

static void check_running_sample(const IMU_Sample *s, const IMU_Status *st)
{
  assert(st->state == IMU_STATE_RUNNING && st->error == BMI088_OK);
  assert(IMU_CopyLatest((IMU_Sample *)s));
  assert(isfinite(s->q_nb.w) && isfinite(s->q_nb.x) &&
         isfinite(s->q_nb.y) && isfinite(s->q_nb.z));
  assert(fabsf(quat_norm(s) - 1.0f) < 1.0e-5f);
  assert(fabsf(sample_roll_deg(s) - st->roll_deg) < 1.0e-3f);
  assert(fabsf(sample_pitch_deg(s) - st->pitch_deg) < 1.0e-3f);
}

int main(int argc, char **argv)
{
  FlightConfig cfg;
  IMU_Sample s;
  const IMU_Status *st;
  unsigned i;
  int gated;

  assert(argc == 2);
  gated = strcmp(argv[1], "gated") == 0;
  assert(gated || strcmp(argv[1], "prelaunch") == 0);

  /* 水平静止、1000 个 1 ms 样本完成上电零偏/种子。 */
  FlightConfig_LoadExample(&cfg);
  assert(IMU_SetInstallMatrix((const float (*)[3])cfg.sensor_to_body));
  IMU_Init(NULL);
  for (i = 0; i < 1001U; ++i)
  {
    event(1U, 1, 1);
  }
  st = IMU_GetStatus();
  assert(st->state == IMU_STATE_RUNNING && st->error == BMI088_OK);
  assert(fabsf(st->roll_deg) < 0.05f && fabsf(st->pitch_deg) < 0.05f);

  /* 注入校准后残余 X/Y 陀螺偏置：原始 (-20,+15,0) -> 机体系约 (+0.0213,-0.0160) rad/s。
   * flight_mode=0（发射前）阶段实时融合加速度：2 s 后姿态应保持在水平附近并学习偏置。 */
  raw_gyro = (BMI088_RawVector){-20, 15, 0};
  for (i = 0; i < 400U; ++i)
  {
    event(5U, 1, 1);
  }
  st = IMU_GetStatus();
  check_running_sample(&s, st);
  assert(fabsf(st->roll_deg) < 0.5f);
  assert(fabsf(st->pitch_deg) < 0.4f);
  printf("%s prelaunch: roll=%.4f pitch=%.4f yaw=%.4f\n",
         argv[1], st->roll_deg, st->pitch_deg, st->yaw_deg);
  assert(fabsf(st->yaw_deg) < 0.2f);
  if (!gated)
  {
    puts("IMU prelaunch QEKF PASS: flight_mode=0 fuses accel and bounds residual gyro drift");
    return 0;
  }

  /* 发射触发：Dart_v2 的 WaitForLaunch 在设置 LAUNCH_GUARD 的同轮调用
   * IMU_SetFlightMode(1)。之后为发射保护/飞行，QEKF 仅用陀螺预测；但必须保留
   * 发射前已收敛的 X/Y 偏置/协方差，不能重置回单位/当前加速度种子。 */
  IMU_SetFlightMode(1U);
  for (i = 0; i < 400U; ++i)
  {
    event(5U, 1, 1);
  }
  st = IMU_GetStatus();
  check_running_sample(&s, st);
  printf("gated flight: roll=%.4f pitch=%.4f yaw=%.4f\n",
         st->roll_deg, st->pitch_deg, st->yaw_deg);
  /* 若发射后仍融合，Roll/Pitch 会被拉回约 0.1°；若 reset 清掉偏置/引入当前种子，
   * 2 s 纯陀螺会再漂约 2.4°/-1.8°。保留偏置的纯预测应只剩约 0.5～0.8° 残余漂移。 */
  assert(st->roll_deg > 0.35f && st->roll_deg < 1.2f);
  assert(st->pitch_deg < -0.2f && st->pitch_deg > -1.0f);

  /* 结束后回到 BENCH/非飞行（flight_mode=0）且陀螺为零：QEKF 恢复加速度融合，
   * 在保留原 P/偏置状态下把倾斜姿态拉回水平附近，验证门控可逆、状态未被重建。 */
  IMU_SetFlightMode(0U);
  raw_gyro = (BMI088_RawVector){0, 0, 0};
  for (i = 0; i < 400U; ++i)
  {
    event(5U, 1, 1);
  }
  st = IMU_GetStatus();
  check_running_sample(&s, st);
  printf("recovered: roll=%.4f pitch=%.4f yaw=%.4f\n",
         st->roll_deg, st->pitch_deg, st->yaw_deg);
  assert(fabsf(st->roll_deg) < 0.5f);
  assert(fabsf(st->pitch_deg) < 0.4f);
  puts("IMU QEKF flight-mode PASS: prelaunch fusion -> flight_mode=1 pure prediction keeps bias -> mode=0 resumes fusion");
  return 0;
}
