#include "bit_open_control.h"
#include "flight_math.h"
#include "alg_pid.h"
#include "wing.h"

#include <math.h>
#include <string.h>

#define BIT_RAD_TO_DEG 57.295779513f
#define BIT_DEG_TO_RAD 0.0174532925199433f

/*
 * 本适配器负责把 IMU 样本送入飞行控制器，并将角速度环输出交给四翼分配。
 * 姿态角直接由 IMU 样本 q_nb 计算，公式与 Algorithm/attitude.c 完全一致，
 * 因而这里的 Roll/Pitch/Yaw 与 USART2 调试行使用同一份姿态估计和符号。
 *
 * 北理工移植中的 QEKF、弹道方向估计和弹道平面反解不再作为这条控制路径的
 * 第二套姿态反馈。那些模块仍保留在工程中供其他功能或后续学习使用。
 */
typedef struct
{
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  uint8_t valid;
} AttitudeSnapshot;

static AttitudeSnapshot attitude_now;
static AttitudeSnapshot snapshots[2];
static uint8_t snapshot_head;
static uint8_t snapshot_count;
static BitOpenControlLog control_log;
static wing_typedef wing;

/* 姿态角外环：角度误差换算为期望角速度。 */
static PID_TypeDef pid_v, pid_h, pid_r;

/* 角速度内环：期望角速度和陀螺仪反馈换算成三轴混控输入。 */
static PID_TypeDef pid_v_omega;
static FuzzyPID_TypeDef fuzzy_v_omega, fuzzy_h_omega, fuzzy_r_omega;

/* 水平、垂直模糊 PID 系数沿用原移植值；本次只校正坐标来源和舵面方向。 */
static float fuzzy_h_kp[7] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
static float fuzzy_h_ki[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static float fuzzy_h_kd[7] = {0.003f, 0.0025f, 0.0015f, 0.001f, 0.0015f, 0.0025f, 0.003f};
static float fuzzy_v_kp[7] = {2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f, 2.0f};
static float fuzzy_v_ki[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static float fuzzy_v_kd[7] = {0.003f, 0.0025f, 0.0015f, 0.001f, 0.0015f, 0.0025f, 0.003f};
static float fuzzy_r_kp[7] = {0.2f, 0.08f, 0.05f, 0.03f, 0.05f, 0.08f, 0.2f};
static float fuzzy_r_ki[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static float fuzzy_r_kd[7] = {0.001f, 0.001f, 0.001f, 0.001f, 0.001f, 0.001f, 0.001f};
static Interval fuzzy_h_range, fuzzy_h_change_range;
static Interval fuzzy_v_range, fuzzy_v_change_range;
static Interval fuzzy_r_range, fuzzy_r_change_range;

static float clampf(float value, float low, float high)
{
  /* 限制查表输入，保证平方根翼面表的索引始终有效。 */
  return value < low ? low : (value > high ? high : value);
}

static float wrap_angle_deg(float angle)
{
  /* 对角度差取最短方向，避免跨越 ±180° 时产生接近 360° 的误差。 */
  while (angle >= 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

static uint8_t update_attitude_from_sample(const IMU_Sample *sample)
{
  /*
   * 这些欧拉角公式与 Algorithm/attitude.c::UpdateEuler 相同。
   * IMU 状态串口行也是由同一个 q_nb 生成，所以控制和串口不会各自套一套
   * 轴交换、QEKF 修正或符号取反。
   */
  FlightQuat q;
  float sin_pitch;
  if (!sample) return 0U;
  q = sample->q_nb;
  if (!FlightMath_QuatNormalize(&q)) return 0U;

  sin_pitch = 2.0f * (q.w * q.y - q.z * q.x);
  sin_pitch = clampf(sin_pitch, -1.0f, 1.0f);
  attitude_now.roll_deg =
      atan2f(2.0f * (q.w * q.x + q.y * q.z),
             1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * BIT_RAD_TO_DEG;
  attitude_now.pitch_deg = asinf(sin_pitch) * BIT_RAD_TO_DEG;
  attitude_now.yaw_deg =
      atan2f(2.0f * (q.w * q.z + q.x * q.y),
             1.0f - 2.0f * (q.y * q.y + q.z * q.z)) * BIT_RAD_TO_DEG;
  attitude_now.valid = (uint8_t)(FlightMath_IsFinite(attitude_now.roll_deg) &&
                                 FlightMath_IsFinite(attitude_now.pitch_deg) &&
                                 FlightMath_IsFinite(attitude_now.yaw_deg));
  return attitude_now.valid;
}

static void save_attitude_snapshot(void)
{
  /* 两槽环形缓存只保存串口同源 R/P/Y，用作发射前的控制目标。 */
  snapshots[snapshot_head] = attitude_now;
  snapshots[snapshot_head].valid = 1U;
  snapshot_head = (uint8_t)((snapshot_head + 1U) % 2U);
  if (snapshot_count < 2U) snapshot_count++;
}

static uint8_t get_latest_attitude_snapshot(AttitudeSnapshot *snapshot)
{
  uint8_t index;
  if (!snapshot || snapshot_count == 0U) return 0U;
  index = (uint8_t)((snapshot_head + 1U) % 2U);
  if (!snapshots[index].valid) return 0U;
  *snapshot = snapshots[index];
  return 1U;
}

static void clear_controllers(void)
{
  PID_Clear(&pid_v);
  PID_Clear(&pid_h);
  PID_Clear(&pid_r);
  PID_Clear(&pid_v_omega);
  FuzzyPID_Clear(&fuzzy_v_omega);
  FuzzyPID_Clear(&fuzzy_h_omega);
  FuzzyPID_Clear(&fuzzy_r_omega);
}

uint8_t BitOpenControl_Init(BitOpenControl *control)
{
  if (!control) return 0U;
  memset(control, 0, sizeof(*control));
  memset(&control_log, 0, sizeof(control_log));
  memset(&attitude_now, 0, sizeof(attitude_now));
  memset(snapshots, 0, sizeof(snapshots));
  snapshot_head = 0U;
  snapshot_count = 0U;

  /* PID 采样周期沿用开源代码的 1 ms；主循环真实频率仍须另行测量和整定。 */
  PID_Init(&pid_v, 0.25f, 0.0f, 0.001f, 0.0f, 1.0f, 10.0f, 50.0f, 100.0f);
  PID_Init(&pid_h, 0.15f, 0.0f, 0.001f, 0.0f, 1.0f, 10.0f, 50.0f, 100.0f);
  PID_Init(&pid_r, 0.10f, 0.0f, 0.001f, 0.0f, 0.2f, 7.0f, 50.0f, 100.0f);
  PID_Init(&pid_v_omega, 0.0f, 0.0f, 0.001f, 0.0f, 1.0f, 10.0f, 50.0f, 100.0f);

  fuzzy_h_range.left = -0.5f;
  fuzzy_h_range.right = 0.5f;
  fuzzy_h_change_range.left = -0.01f;
  fuzzy_h_change_range.right = 0.01f;
  fuzzy_v_range.left = -1.0f;
  fuzzy_v_range.right = 1.0f;
  fuzzy_v_change_range.left = -0.01f;
  fuzzy_v_change_range.right = 0.01f;
  fuzzy_r_range.left = -0.5f;
  fuzzy_r_range.right = 0.5f;
  fuzzy_r_change_range.left = -0.01f;
  fuzzy_r_change_range.right = 0.01f;
  FuzzyPID_Init(&fuzzy_h_omega, fuzzy_h_kp, fuzzy_h_ki, fuzzy_h_kd, &fuzzy_h_range,
                &fuzzy_h_change_range, 0.0f, 1.0f, 5.0f, 50.0f, 100.0f);
  FuzzyPID_Init(&fuzzy_v_omega, fuzzy_v_kp, fuzzy_v_ki, fuzzy_v_kd, &fuzzy_v_range,
                &fuzzy_v_change_range, 0.0f, 1.0f, 5.0f, 50.0f, 100.0f);
  FuzzyPID_Init(&fuzzy_r_omega, fuzzy_r_kp, fuzzy_r_ki, fuzzy_r_kd, &fuzzy_r_range,
                &fuzzy_r_change_range, 0.0f, 1.0f, 3.0f, 50.0f, 100.0f);
  wing_init_decode_function();

  control->phase = BIT_OPEN_PHASE_GUARD;
  control->last_sequence = 0xFFFFFFFFUL;
  control->initialized = 1U;
  return 1U;
}

void BitOpenControl_Reset(BitOpenControl *control)
{
  /* 每次布防清除本轮目标、历史快照和三个方向控制器的内部状态。 */
  if (control)
  {
    control->phase = BIT_OPEN_PHASE_GUARD;
    control->target_captured = 0U;
    control->last_sequence = 0xFFFFFFFFUL;
    control->last_snapshot_ms = 0U;
    control->initial_horizontal_deg = 0.0f;
    control->initial_vertical_deg = 0.0f;
    control->initial_roll_deg = 0.0f;
    control->target_roll_deg = 0.0f;
    memset(control->fin_deg, 0, sizeof(control->fin_deg));
  }
  memset(&control_log, 0, sizeof(control_log));
  memset(&attitude_now, 0, sizeof(attitude_now));
  memset(snapshots, 0, sizeof(snapshots));
  snapshot_head = 0U;
  snapshot_count = 0U;
  clear_controllers();
}

void BitOpenControl_GetLogData(const BitOpenControl *control, BitOpenControlLog *data)
{
  if (!control || !data) return;
  /* 遥测数组固定为 roll、pitch、yaw，与串口 R/P/Y 的语义和正方向一致。 */
  control_log.measured_deg[0] = attitude_now.roll_deg;
  control_log.measured_deg[1] = attitude_now.pitch_deg;
  control_log.measured_deg[2] = attitude_now.yaw_deg;
  control_log.target_deg[0] = control->target_roll_deg;
  control_log.target_deg[1] = control->initial_vertical_deg;
  control_log.target_deg[2] = control->initial_horizontal_deg;
  *data = control_log;
}

void BitOpenControl_ObservePrelaunch(BitOpenControl *control, const IMU_Sample *sample)
{
  uint32_t now_ms;
  if (!control || !sample || !control->initialized || sample->sequence == control->last_sequence)
    return;
  control->last_sequence = sample->sequence;
  if (!(sample->flags & IMU_FLAG_VALID) || !update_attitude_from_sample(sample)) return;

  now_ms = sample->time_us / 1000U;
  if (snapshot_count == 0U || (uint32_t)(now_ms - control->last_snapshot_ms) >= 500U)
  {
    save_attitude_snapshot();
    control->last_snapshot_ms = now_ms;
  }
}

uint8_t BitOpenControl_Update(BitOpenControl *control, const IMU_Sample *sample,
                              uint32_t elapsed_ms, uint8_t weightless,
                              float fin_rad[SERVO_COUNT])
{
  float alpha_yaw;
  float alpha_pitch;
  float alpha_roll;
  AttitudeSnapshot reference;
  uint8_t i;

  if (!control || !sample || !fin_rad || !control->initialized) return 0U;
  if (!FlightMath_IsFinite(sample->gyro_rps.x) || !FlightMath_IsFinite(sample->gyro_rps.y) ||
      !FlightMath_IsFinite(sample->gyro_rps.z) || !FlightMath_IsFinite(sample->accel_mps2.x) ||
      !FlightMath_IsFinite(sample->accel_mps2.y) || !FlightMath_IsFinite(sample->accel_mps2.z) ||
      !FlightMath_IsFinite(sample->dt_s) || sample->dt_s <= 0.0f || sample->dt_s >= 0.020f ||
      !(sample->flags & IMU_FLAG_VALID) || sample->sequence == control->last_sequence)
    return 0U;

  control->last_sequence = sample->sequence;
  if (!update_attitude_from_sample(sample)) return 0U;

  /* 首次失重或发射超过 100 ms 时，锁定最近一次预发射 R/P/Y 为控制目标。 */
  if (!control->target_captured && (weightless || elapsed_ms > 100U))
  {
    if (!get_latest_attitude_snapshot(&reference)) return 0U;
    control->initial_horizontal_deg = reference.yaw_deg;
    control->initial_vertical_deg = reference.pitch_deg;
    control->initial_roll_deg = reference.roll_deg;
    control->target_roll_deg = control->initial_roll_deg;
    control->target_captured = 1U;
  }

  if (!control->target_captured || (elapsed_ms <= 100U && !weightless))
  {
    control->phase = BIT_OPEN_PHASE_GUARD;
    memset(fin_rad, 0, SERVO_COUNT * sizeof(float));
    return 1U;
  }
  if (elapsed_ms >= 4000U)
  {
    control->phase = BIT_OPEN_PHASE_FINISHED;
    memset(fin_rad, 0, SERVO_COUNT * sizeof(float));
    return 1U;
  }
  control->phase = (elapsed_ms <= 500U) ? BIT_OPEN_PHASE_STAGE1 : BIT_OPEN_PHASE_STAGE2;

  /*
   * 外环误差明确采用“目标角度 - 串口同源实际角度”。内环陀螺轴在小角度
   * 下与同源姿态四元数的 X/Y/Z 旋转分量对应：Roll=X、Pitch=Y、Yaw=Z。
   */
  PID_SetRef(&pid_h, control->initial_horizontal_deg);
  PID_SetFdb(&pid_h, control->initial_horizontal_deg -
                         wrap_angle_deg(control->initial_horizontal_deg - attitude_now.yaw_deg));
  FuzzyPID_SetRef(&fuzzy_h_omega, PID_Calc(&pid_h));
  FuzzyPID_SetFdb(&fuzzy_h_omega, sample->gyro_rps.z * BIT_RAD_TO_DEG);
  alpha_yaw = FuzzyPID_Calc(&fuzzy_h_omega);

  PID_SetRef(&pid_r, control->target_roll_deg);
  PID_SetFdb(&pid_r, control->target_roll_deg -
                         wrap_angle_deg(control->target_roll_deg - attitude_now.roll_deg));
  FuzzyPID_SetRef(&fuzzy_r_omega, PID_Calc(&pid_r));
  FuzzyPID_SetFdb(&fuzzy_r_omega, sample->gyro_rps.x * BIT_RAD_TO_DEG);
  alpha_roll = FuzzyPID_Calc(&fuzzy_r_omega);

  if (control->phase == BIT_OPEN_PHASE_STAGE1)
  {
    PID_SetRef(&pid_v, control->initial_vertical_deg);
    PID_SetFdb(&pid_v, control->initial_vertical_deg -
                           wrap_angle_deg(control->initial_vertical_deg - attitude_now.pitch_deg));
    FuzzyPID_SetRef(&fuzzy_v_omega, PID_Calc(&pid_v));
    FuzzyPID_SetFdb(&fuzzy_v_omega, sample->gyro_rps.y * BIT_RAD_TO_DEG);
    alpha_pitch = FuzzyPID_Calc(&fuzzy_v_omega);
    control_log.kp[1] = fuzzy_v_omega.kp;
  }
  else
  {
    /* 第二阶段沿用原策略：垂直角环关闭，只控制垂直角速度目标为零。 */
    PID_Clear(&pid_v);
    FuzzyPID_Clear(&fuzzy_v_omega);
    PID_SetRef(&pid_v_omega, 0.0f);
    PID_SetFdb(&pid_v_omega, sample->gyro_rps.y * BIT_RAD_TO_DEG);
    alpha_pitch = PID_Calc(&pid_v_omega);
    control_log.kp[1] = pid_v_omega.kp;
  }

  control_log.error_deg[0] = wrap_angle_deg(control->target_roll_deg - attitude_now.roll_deg);
  control_log.error_deg[1] = wrap_angle_deg(control->initial_vertical_deg - attitude_now.pitch_deg);
  control_log.error_deg[2] = wrap_angle_deg(control->initial_horizontal_deg - attitude_now.yaw_deg);
  control_log.output[0] = alpha_roll;
  control_log.output[1] = alpha_pitch;
  control_log.output[2] = alpha_yaw;
  control_log.kp[0] = fuzzy_r_omega.kp;
  control_log.kp[2] = fuzzy_h_omega.kp;

  if (!FlightMath_IsFinite(alpha_roll) || !FlightMath_IsFinite(alpha_pitch) ||
      !FlightMath_IsFinite(alpha_yaw))
    return 0U;

  /* 控制输入已是串口 R/P/Y 正方向，直接按已确认混控关系生成四路舵角。 */
  wing_set_alpha(&wing, clampf(alpha_yaw, -10.0f, 10.0f),
                 clampf(alpha_pitch, -10.0f, 10.0f),
                 clampf(alpha_roll, -10.0f, 10.0f));
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    control->fin_deg[i] = wing.angle[i];
    fin_rad[i] = control->fin_deg[i] * BIT_DEG_TO_RAD;
  }
  return 1U;
}
