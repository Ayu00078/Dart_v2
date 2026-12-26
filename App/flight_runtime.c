#include "flight_runtime.h"
#include "flight_config.h"
#include "flight_math.h"
#include "imu_task.h"
#include "servo_control.h"
#include "buzzer.h"
#include "telemetry.h"
#include "flight_log.h"
#include "main.h"

#include <string.h>

#define FLIGHT_AUTO_ARM_DELAY_MS 3000UL
#define FLIGHT_GUARD_MS 80U
#define FLIGHT_LAUNCH_ACCEL_MPS2 15.0f
#define FLIGHT_LAUNCH_CONFIRM_MS 6U
#define FLIGHT_LAUNCH_MIN_SEQUENCE_DELTA 5U

/* 这是飞行流程状态机中心；状态变量只由主循环上下文修改。 */
/* 运行状态只由主循环修改。调度使用无符号毫秒差，日志时间戳使用微秒。 */
static PwmState pwm_state;
static FlightConfig flight_config;
static FlightStateCode flight_state = FLIGHT_STATE_BOOT_INIT;
static FlightError flight_error = FLIGHT_ERROR_NONE;
static uint32_t imu_ready_tick;
static uint8_t auto_arm_attempted;
static uint32_t last_control_tick;
static uint32_t last_imu_sequence;
static uint32_t last_sample_tick;
static uint32_t last_log_sequence;
static uint32_t candidate_tick;
static uint32_t candidate_sequence;
static uint32_t launch_tick;
static uint8_t candidate;
static float previous_fin[SERVO_COUNT];
static uint32_t log_tick;
static uint32_t finish_tick;
static uint8_t tail_active;
static uint32_t launch_time_us;
static uint8_t control_valid;
static BitOpenControl bit_open_control;
static uint8_t prelaunch_attitude_valid;
/* 相邻有效控制更新的 DWT 周期差，换算为 PID/滤波共用的实测步长。 */
static uint32_t last_control_cycles;
static uint32_t control_clock_hz;
static uint8_t control_clock_valid;

void Flight_Init(void)
{
  /* 初始化顺序：默认配置与轴变换、RAM 日志、算法；有效标定时才启动 PWM。 */
  FlightConfig_LoadExample(&flight_config);
  control_clock_hz = HAL_RCC_GetHCLKFreq();
  last_control_cycles = DWT->CYCCNT;
  control_clock_valid = 0U;
  if (!IMU_SetInstallMatrix((const float (*)[3])flight_config.sensor_to_body))
  {
    Error_Handler();
  }
  FlightLog_Init();
  if (!BitOpenControl_Init(&bit_open_control))
  {
    Error_Handler();
  }
  if (FlightConfig_Validate(&flight_config))
  {
    ServoControl_Init(&flight_config.servo);
    /* 在 HAL 启动前置位，确保部分通道启动失败时也会尝试停止全部通道。 */
    pwm_state = PWM_STARTED;
    if (!ServoControl_Start()) Error_Handler();
  }
}

FlightStateCode Flight_State(void)
{
  return flight_state;
}
FlightError Flight_Error(void)
{
  return flight_error;
}
PwmState Flight_PwmState(void)
{
  return pwm_state;
}
uint8_t Flight_ConfigValid(void)
{
  return FlightConfig_Validate(&flight_config);
}
uint32_t Flight_Fingerprint(void)
{
  return FlightConfig_Fingerprint(&flight_config);
}

uint8_t Flight_BenchPulse(ServoPosition position, uint16_t pulse_us)
{
  /* 命令语法正确仍不够；在最终控制边界复核状态和配置门控。 */
  if (flight_state != FLIGHT_STATE_BENCH || pwm_state != PWM_STARTED || !Flight_ConfigValid()) return 0U;
  return ServoControl_SetPulse(position, pulse_us);
}

void Flight_StopOutput(void)
{
  if (pwm_state == PWM_STARTED) pwm_state = ServoControl_Stop() ? PWM_STOPPED : PWM_STOP_FAILED;
}

static void ReportFault(FlightError error)
{
  if (flight_state == FLIGHT_STATE_LAUNCH_GUARD || flight_state == FLIGHT_STATE_FLIGHT ||
      flight_state == FLIGHT_STATE_FINISHED)
  {
    /* 飞行软故障撤销本轮控制有效性并保持上一帧；截止/过载由外层优先处理。 */
    uint8_t i;
    /* 空中数据异常时保持上一帧；截止与过载仍由外层优先处理。 */
    flight_error = error;
    control_valid = 0U;
    for (i = 0U; i < SERVO_COUNT; i++)
      bit_open_control.fin_deg[i] = previous_fin[i] * 57.295779513f;
    return;
  }
  flight_state = FLIGHT_STATE_FAULT;
  flight_error = error;
  Buzzer_CancelArm();
  Flight_StopOutput();
  if (!FlightLog_IsFrozen()) FlightLog_SetLastError((uint8_t)error);
  IMU_SetFlightMode(0U);
  FlightLog_Freeze((uint8_t)error);
}

static void FinishFlight(uint32_t now)
{
  if (flight_state != FLIGHT_STATE_LAUNCH_GUARD && flight_state != FLIGHT_STATE_FLIGHT) return;
  /* 正常结束、过载和时间截止汇合到此处：停输出后再保留短日志尾段。 */
  flight_state = FLIGHT_STATE_FINISHED;
  bit_open_control.phase = BIT_OPEN_PHASE_FINISHED;
  control_valid = 0U;
  Buzzer_CancelArm();
  finish_tick = now;
  log_tick = now - FLIGHT_LOG_PERIOD_MS;
  tail_active = 1U;
  Flight_StopOutput();
  IMU_SetFlightMode(0U);
}

/* 初始化中途也可能失败，先停所有已启动或部分启动的输出。 */
void Flight_Fatal(void)
{
  Flight_StopOutput();
  flight_state = FLIGHT_STATE_FAULT;
  ReportFault(flight_error == FLIGHT_ERROR_NONE ? FLIGHT_ERROR_CONFIG : flight_error);
}

uint8_t Flight_Arm(uint32_t now)
{
  const IMU_Status *status = IMU_GetStatus();

  /* 布防要求台架态、配置通过、PWM 已启动、日志为空且 IMU 正常运行。 */
  if ((flight_state != FLIGHT_STATE_BENCH) || !FlightConfig_Validate(&flight_config) ||
      (pwm_state != PWM_STARTED) || FlightLog_IsFrozen() || (FlightLog_Count() != 0U) ||
      status->state != IMU_STATE_RUNNING)
    return 0U;
  {
    /* 进入 F3 时先整帧排入初始舵机姿态；提交失败就不进入 F3、不改任何状态。 */
    static const uint32_t f3_pulse[SERVO_COUNT] = {
        SERVO_F3_RU_PULSE_US, SERVO_F3_LU_PULSE_US, SERVO_F3_LD_PULSE_US, SERVO_F3_RD_PULSE_US};
    if (!ServoControl_PublishPulseUS(f3_pulse)) return 0U;
  }
  flight_state = FLIGHT_STATE_WAIT_LAUNCH;
  flight_error = FLIGHT_ERROR_NONE;
  control_valid = 0U;
  control_clock_valid = 0U;
  last_control_cycles = DWT->CYCCNT;
  auto_arm_attempted = 1U;
  Buzzer_Arm(now);
  candidate = 0U;
  last_imu_sequence = 0UL;
  last_sample_tick = now;
  last_log_sequence = 0UL;
  memset(previous_fin, 0, sizeof(previous_fin));
  prelaunch_attitude_valid = 0U;
  BitOpenControl_Reset(&bit_open_control);
  return 1U;
}

uint8_t Flight_Disarm(void)
{
  /* 提前取消本次上电的自动尝试；进入保护期后走统一结束路径。 */
  /* 用户主动取消后，本次上电不再自动重新布防。 */
  auto_arm_attempted = 1U;
  Buzzer_CancelArm();
  if (flight_state == FLIGHT_STATE_WAIT_LAUNCH)
  {
    flight_state = FLIGHT_STATE_BENCH;
    FlightLog_Freeze(3U);
  }
  else if (flight_state == FLIGHT_STATE_LAUNCH_GUARD || flight_state == FLIGHT_STATE_FLIGHT)
    FinishFlight(HAL_GetTick());
  return (flight_state == FLIGHT_STATE_BOOT_INIT || flight_state == FLIGHT_STATE_CALIBRATING ||
          flight_state == FLIGHT_STATE_BENCH || flight_state == FLIGHT_STATE_FINISHED)
             ? 1U
             : 0U;
}

/* 控制暂停时记录仍按自身周期推进，缺失样本显式标记为无效。 */
static void RecordFlight(uint32_t now)
{
  IMU_Sample sample;
  uint8_t fresh;
  /* 日志节拍独立于控制节拍；没有新样本就写 GAP 无效记录，不能复制旧测量。 */
  if (flight_state != FLIGHT_STATE_LAUNCH_GUARD && flight_state != FLIGHT_STATE_FLIGHT &&
      !(flight_state == FLIGHT_STATE_FINISHED && tail_active))
    return;
  if (FlightLog_IsFrozen() || (uint32_t)(now - log_tick) < FLIGHT_LOG_PERIOD_MS) return;
  memset(&sample, 0, sizeof(sample));
  fresh = IMU_CopyLatest(&sample);
  fresh = (uint8_t)(fresh && sample.sequence != last_log_sequence &&
                    IMU_GetStatus()->state == IMU_STATE_RUNNING && IMU_GetStatus()->error == BMI088_OK);
  last_log_sequence = sample.sequence;
  if (!fresh)
  {
    sample.flags &= ~IMU_FLAG_VALID;
    sample.flags |= IMU_FLAG_SAMPLE_GAP;
    sample.dt_s = 0.0f;
  }
  /* IMU 时间戳可能停止更新，日志时间轴仍跟随主循环时钟。 */
  sample.time_us = launch_time_us + (uint32_t)(now - launch_tick) * 1000UL;
  Telemetry_Record(&sample, flight_state, flight_error, &bit_open_control,
                   (uint8_t)(fresh && control_valid));
  log_tick = now;
}

static void WaitForLaunch(uint32_t now)
{
  IMU_Sample sample;
  if ((uint32_t)(now - log_tick) >= FLIGHT_LOG_PERIOD_MS)
  {
    IMU_Sample log_sample;
    if (IMU_CopyLatest(&log_sample) && log_sample.sequence != last_log_sequence)
    {
      Telemetry_Record(&log_sample, flight_state, flight_error, &bit_open_control, 0U);
      last_log_sequence = log_sample.sequence;
    }
    log_tick = now;
  }
  /* 序号未变化代表没有新样本，不能重复用一个峰值累计触发条件。 */
  if (!IMU_CopyLatest(&sample) || sample.sequence == last_imu_sequence) return;
  last_imu_sequence = sample.sequence;
  last_sample_tick = now;
  BitOpenControl_ObservePrelaunch(&bit_open_control, &sample);
  /* 超过加速度门槛后还要满足持续时间和新样本数，降低单点冲击误触发。 */
  if (FlightMath_VecNorm(sample.accel_mps2) >= FLIGHT_LAUNCH_ACCEL_MPS2)
  {
    if (!candidate)
    {
      /* 仅保留原有的四元数有效性门槛；姿态数据由移植层管理。 */
      if (!(sample.flags & IMU_FLAG_VALID) ||
          (!prelaunch_attitude_valid && !FlightMath_QuatNormalize(&sample.q_nb)))
      {
        ReportFault(FLIGHT_ERROR_MATH);
        return;
      }
      candidate = 1U;
      candidate_tick = now;
      candidate_sequence = sample.sequence;
    }
    else if ((uint32_t)(now - candidate_tick) >= FLIGHT_LAUNCH_CONFIRM_MS &&
             (uint32_t)(sample.sequence - candidate_sequence) >= FLIGHT_LAUNCH_MIN_SEQUENCE_DELTA)
    {
      candidate = 0U;
      launch_tick = now;
      flight_state = FLIGHT_STATE_LAUNCH_GUARD;
      launch_time_us = sample.time_us;
      FlightLog_Trigger();
      /* 当轮立即写入保护期起点，下一轮即使收到 disarm 也能导出。 */
      log_tick = now - FLIGHT_LOG_PERIOD_MS;
      IMU_SetFlightMode(1U);
      bit_open_control.last_sequence = 0xFFFFFFFFUL;
    }
  }
  else
  {
    candidate = 0U;
    prelaunch_attitude_valid = (sample.flags & IMU_FLAG_VALID) && FlightMath_QuatNormalize(&sample.q_nb);
    if (!prelaunch_attitude_valid)
    {
      ReportFault(FLIGHT_ERROR_MATH);
      return;
    }
  }
}

/* 沿用 TryChange/LpfSweep/HandleFlight_v2 的实测步长定义：只统计相邻有效
 * PID 更新之间的时间；门控拒绝/等待新样本不推进 PID 时钟，而由下一次步长
 * 覆盖。首次有效更新使用本轮 5–10 ms 门控间隔；后续用 DWT 周期差除以 HCLK。
 * 与已验证实现一致，不额外限制控制间隔上限；IMU 样本自身 dt<20 ms 仍由
 * 原采样门槛强制。 */
static uint8_t ControlStepDt(uint32_t gate_ms, uint32_t begin_cycles, float *dt_s)
{
  uint32_t cycles;
  if (!dt_s) return 0U;
  if (!control_clock_valid)
  {
    if (gate_ms == 0U) return 0U;
    *dt_s = (float)gate_ms * 0.001f;
    return FlightMath_IsFinite(*dt_s) && *dt_s > 0.0f;
  }
  if (control_clock_hz == 0U) control_clock_hz = HAL_RCC_GetHCLKFreq();
  if (control_clock_hz == 0U) return 0U;
  cycles = begin_cycles - last_control_cycles;
  if (cycles == 0U) return 0U;
  *dt_s = (float)cycles / (float)control_clock_hz;
  return FlightMath_IsFinite(*dt_s) && *dt_s > 0.0f;
}

static void UpdateState(uint32_t now)
{
  IMU_Sample sample;
  /* 传感器错误优先处理并立即返回，避免同一轮消费错误发生前的缓存数据。 */
  if ((flight_state == FLIGHT_STATE_WAIT_LAUNCH || flight_state == FLIGHT_STATE_LAUNCH_GUARD ||
       flight_state == FLIGHT_STATE_FLIGHT) &&
      (IMU_GetStatus()->state != IMU_STATE_RUNNING || IMU_GetStatus()->error != BMI088_OK))
  {
    last_control_tick = now;
    ReportFault(IMU_GetStatus()->error == BMI088_ERROR_GYRO_CLIPPED ? FLIGHT_ERROR_IMU_CLIPPED
                                                                    : FLIGHT_ERROR_IMU_STALE);
    /* 同一轮不能再消费故障发生前缓存的样本。 */
    return;
  }
  if (flight_state == FLIGHT_STATE_FINISHED)
  {
    return;
  }
  if (flight_state == FLIGHT_STATE_BOOT_INIT || flight_state == FLIGHT_STATE_CALIBRATING)
  {
    if (IMU_GetStatus()->state == IMU_STATE_RUNNING)
    {
      flight_state = FLIGHT_STATE_BENCH;
      imu_ready_tick = now;
    }
    else if (IMU_GetStatus()->state == IMU_STATE_CALIBRATING)
      flight_state = FLIGHT_STATE_CALIBRATING;
    else if (IMU_GetStatus()->state == IMU_STATE_ERROR)
    {
      ReportFault(FLIGHT_ERROR_IMU_STALE);
    }
    return;
  }
  if (flight_state == FLIGHT_STATE_BENCH && IMU_GetStatus()->state == IMU_STATE_ERROR)
  {
    ReportFault(FLIGHT_ERROR_IMU_STALE);
    return;
  }
  if (flight_state == FLIGHT_STATE_BENCH && !auto_arm_attempted &&
      FLIGHT_AUTO_ARM_DELAY_MS != 0xFFFFFFFFUL &&
      (uint32_t)(now - imu_ready_tick) >= FLIGHT_AUTO_ARM_DELAY_MS)
  {
    auto_arm_attempted = 1U;
    (void)Flight_Arm(now);
    return;
  }
  if (flight_state == FLIGHT_STATE_WAIT_LAUNCH)
  {
    WaitForLaunch(now);
    return;
  }
  if (flight_state == FLIGHT_STATE_LAUNCH_GUARD)
  {
    if ((uint32_t)(now - launch_tick) >= FLIGHT_GUARD_MS)
    {
      /* 保护期边界必须拿到新序号且有效样本；发射触发样本不能重复使用。 */
      if (!IMU_CopyLatest(&sample) || (sample.sequence == last_imu_sequence) ||
          !(sample.flags & IMU_FLAG_VALID))
      {
        ReportFault(FLIGHT_ERROR_IMU_STALE);
        return;
      }
      last_imu_sequence = sample.sequence;
      last_sample_tick = now;
      last_control_tick = now;
      control_clock_valid = 0U;
      last_control_cycles = DWT->CYCCNT;
      flight_state = FLIGHT_STATE_FLIGHT;
    }
    return;
  }
  if (flight_state != FLIGHT_STATE_FLIGHT) return;
  /* 控制每 5 ms 至多推进一次；明显超时故障，轻微延迟则跳过而非追赶积分。 */
  if ((uint32_t)(now - last_control_tick) < 5U) return;
  {
    uint32_t elapsed = (uint32_t)(now - last_control_tick);
    last_control_tick = now;
    if (elapsed >= 20U)
    {
      ReportFault(FLIGHT_ERROR_IMU_STALE);
      return;
    }
    if (elapsed > 10U) return;
    if (!IMU_CopyLatest(&sample) || sample.sequence == last_imu_sequence)
    {
      if ((uint32_t)(now - last_sample_tick) >= 20U)
      {
        ReportFault(FLIGHT_ERROR_IMU_STALE);
      }
      return;
    }
    last_sample_tick = now;
    if (!(sample.flags & IMU_FLAG_VALID))
    {
      ReportFault(FLIGHT_ERROR_IMU_STALE);
      return;
    }
    if (sample.flags & IMU_FLAG_GYRO_CLIPPED)
    {
      ReportFault(FLIGHT_ERROR_IMU_CLIPPED);
      return;
    }
    last_imu_sequence = sample.sequence;
    {
      /* 先算完四路，再一次性发布整帧；计算或提交失败时不写部分通道。 */
      float bit_fin[SERVO_COUNT];
      float control_dt_s;
      uint32_t begin_cycles;
      uint8_t weightless =
          (sample.accel_mps2.x * sample.accel_mps2.x + sample.accel_mps2.y * sample.accel_mps2.y +
               sample.accel_mps2.z * sample.accel_mps2.z <
           4.0f)
              ? 1U
              : 0U;
      begin_cycles = DWT->CYCCNT;
      if (!ControlStepDt(elapsed, begin_cycles, &control_dt_s))
      {
        ReportFault(FLIGHT_ERROR_MATH);
        return;
      }
      if (!BitOpenControl_Update(&bit_open_control, &sample, (uint32_t)(now - launch_tick),
                                 control_dt_s, weightless, bit_fin))
      {
        ReportFault(FLIGHT_ERROR_MATH);
        return;
      }
      last_control_cycles = begin_cycles;
      control_clock_valid = 1U;
      if (bit_open_control.phase == BIT_OPEN_PHASE_FINISHED)
      {
        FinishFlight(now);
        return;
      }
      if (!ServoControl_Publish(bit_fin))
      {
        ReportFault(FLIGHT_ERROR_SERVO);
        return;
      }
      memcpy(previous_fin, bit_fin, sizeof(previous_fin));
      control_valid = 1U;
      return;
    }
  }
}

void Flight_Run(uint32_t now)
{
  /* 先做不依赖控制器的过载/截止检查，再更新状态和补写停止后的日志尾段。 */
  if (flight_state == FLIGHT_STATE_LAUNCH_GUARD || flight_state == FLIGHT_STATE_FLIGHT)
  {
    uint32_t elapsed = (uint32_t)(now - launch_tick);
    if (elapsed >= FLIGHT_GUARD_MS && IMU_GetStatus()->accel_overload)
    {
      flight_error = FLIGHT_ERROR_ACCEL_OVERLOAD;
      FinishFlight(now);
    }
    else if (elapsed >= 4000U)
      FinishFlight(now);
  }
  UpdateState(now);
  RecordFlight(now);
  if (tail_active && (FlightLog_IsFrozen() || (uint32_t)(now - finish_tick) >= 500U))
  {
    tail_active = 0U;
    if (!FlightLog_IsFrozen()) FlightLog_Freeze(2U);
  }
}
