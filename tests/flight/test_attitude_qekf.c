#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "attitude.h"
#include "lib_time.h"

HostDwt host_dwt;
static uint32_t now_ms;
uint32_t HAL_GetTick(void) { return now_ms; }

#define TEST_DT_S 0.005f
#define TEST_GRAVITY 9.80665f
#define TEST_RAD_TO_DEG 57.2957795131f
#define TEST_DEG_TO_RAD 0.0174532925199433f

static void step(Attitude *a, const float gyro[3], const float accel[3], uint8_t feedback)
{
  now_ms += 5U;
  assert(Attitude_UpdateMode(a, gyro, accel, TEST_DT_S, feedback));
}

static float norm4(const Attitude *a)
{
  return sqrtf(a->q0 * a->q0 + a->q1 * a->q1 + a->q2 * a->q2 + a->q3 * a->q3);
}

static void check_finite(const Attitude *a)
{
  assert(isfinite(a->q0) && isfinite(a->q1) && isfinite(a->q2) && isfinite(a->q3));
  assert(isfinite(a->roll_deg) && isfinite(a->pitch_deg) && isfinite(a->yaw_deg));
  assert(isfinite(norm4(a)) && fabsf(norm4(a) - 1.0f) < 1.0e-5f);
}

static void test_init_seed_and_parameters(void)
{
  Attitude a, b;
  static const float accel_seed[3] = {0.0f, 1.0f, 9.75f};
  static const float accel_tilt[3] = {-1.0f, 2.0f, 9.0f};
  static const float bad_accel[3] = {NAN, 0.0f, TEST_GRAVITY};
  float expected_roll, expected_pitch, expected_yaw;
  uint8_t i;

  memset(&a, 0xA5, sizeof(a));
  Attitude_Init(&a, accel_seed);
  assert(a.filter_ready == 1U);
  /* 用户确认的“开源默认参数 + 当前加速度种子”：参数必须与 INS_Init 一致。 */
  assert(a.qekf.Q1 == 10.0f);
  assert(a.qekf.Q2 == 0.01f);
  assert(a.qekf.R == 1000.0f);
  assert(a.qekf.lambda == 1.0f);
  assert(a.qekf.accLPFcoef == 0.03f);
  assert(a.qekf.init_flag == 1U);
  expected_roll = atan2f(accel_seed[1], accel_seed[2]) * TEST_RAD_TO_DEG;
  expected_pitch = atan2f(-accel_seed[0],
                          sqrtf(accel_seed[1] * accel_seed[1] +
                                accel_seed[2] * accel_seed[2])) * TEST_RAD_TO_DEG;
  assert(fabsf(a.roll_deg - expected_roll) < 1.0e-4f);
  assert(fabsf(a.pitch_deg - expected_pitch) < 1.0e-4f);
  assert(fabsf(a.yaw_deg) < 1.0e-4f);
  check_finite(&a);
  /* 初始四元数必须同时写入后验、先验与滤波输出，且偏置从 0 开始。 */
  for (i = 0U; i < 4U; i++)
  {
    assert(a.qekf.ekf.xhat_data[i] == a.qekf.ekf.xhatminus_data[i]);
    assert(a.qekf.ekf.FilteredValue[i] == a.qekf.q[i]);
  }
  assert(fabsf(a.qekf.q[0] - a.q0) < 1.0e-7f);
  assert(fabsf(a.qekf.q[1] - a.q1) < 1.0e-7f);
  assert(fabsf(a.qekf.q[2] - a.q2) < 1.0e-7f);
  assert(fabsf(a.qekf.q[3] - a.q3) < 1.0e-7f);
  assert(a.qekf.ekf.xhat_data[4] == 0.0f && a.qekf.ekf.xhat_data[5] == 0.0f);
  assert(a.qekf.update_count == 0ULL);

  /* 非零 Roll/Pitch 的种子同样应保持当前固件 Euler 口径，Yaw 为 0。 */
  now_ms = 1000U;
  Attitude_Init(&b, accel_tilt);
  expected_yaw = 0.0f;
  expected_roll = atan2f(2.0f, 9.0f) * TEST_RAD_TO_DEG;
  expected_pitch = atan2f(1.0f, sqrtf(4.0f + 81.0f)) * TEST_RAD_TO_DEG;
  assert(fabsf(b.roll_deg - expected_roll) < 1.0e-4f);
  assert(fabsf(b.pitch_deg - expected_pitch) < 1.0e-4f);
  assert(fabsf(b.yaw_deg - expected_yaw) < 1.0e-4f);
  assert(fabsf(b.qekf.q[1] - b.q1) < 1.0e-7f);

  /* 非法初值不得把 NaN/Inf 带进姿态或滤波器；退回水平单位四元数。 */
  Attitude_Init(&a, bad_accel);
  assert(a.filter_ready == 1U);
  assert(a.q0 == 1.0f && a.q1 == 0.0f && a.q2 == 0.0f && a.q3 == 0.0f);
  assert(a.roll_deg == 0.0f && a.pitch_deg == 0.0f && a.yaw_deg == 0.0f);
  Attitude_Init(&a, NULL);
  assert(a.filter_ready == 1U && a.q0 == 1.0f);
  Attitude_Init(NULL, accel_seed); /* 空指针安全 */
  puts("QEKF attitude PASS: open-source parameters, accel seed, Euler convention, invalid-init fallback");
}

static void test_static_hold(void)
{
  Attitude a, tilted;
  static const float accel_level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  const float roll = 12.0f * TEST_DEG_TO_RAD;
  const float pitch = -7.0f * TEST_DEG_TO_RAD;
  float accel_tilt[3];
  float roll0, pitch0;
  int i;

  now_ms = 1000U;
  Attitude_Init(&a, accel_level);
  for (i = 0; i < 400; ++i)
  {
    step(&a, zero, accel_level, 1U);
  }
  assert(a.qekf.update_count == 400ULL);
  assert(fabsf(a.roll_deg) < 0.01f && fabsf(a.pitch_deg) < 0.01f);
  assert(fabsf(a.yaw_deg) < 0.01f);
  assert(fabsf(a.qekf.ekf.xhat_data[4]) < 1.0e-4f);
  assert(fabsf(a.qekf.ekf.xhat_data[5]) < 1.0e-4f);
  check_finite(&a);

  /* 由 Roll=12°、Pitch=-7° 生成静止重力方向，以同方向种子初始化并保持 2 s。 */
  accel_tilt[0] = -sinf(pitch) * TEST_GRAVITY;
  accel_tilt[1] = cosf(pitch) * sinf(roll) * TEST_GRAVITY;
  accel_tilt[2] = cosf(pitch) * cosf(roll) * TEST_GRAVITY;
  Attitude_Init(&tilted, accel_tilt);
  assert(fabsf(tilted.roll_deg - 12.0f) < 1.0e-3f);
  assert(fabsf(tilted.pitch_deg + 7.0f) < 1.0e-3f);
  roll0 = tilted.roll_deg;
  pitch0 = tilted.pitch_deg;
  for (i = 0; i < 400; ++i)
  {
    step(&tilted, zero, accel_tilt, 1U);
  }
  assert(fabsf(tilted.roll_deg - roll0) < 0.05f);
  assert(fabsf(tilted.pitch_deg - pitch0) < 0.05f);
  assert(fabsf(tilted.yaw_deg) < 0.05f);
  check_finite(&tilted);
  puts("QEKF attitude PASS: 2 s static hold at level and Roll/Pitch-tilted seed");
}

static void test_accel_fusion_vs_pure_prediction(void)
{
  Attitude fused, pure;
  static const float accel_level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  static const float residual_gyro[3] = {0.02f, -0.015f, 0.0f};
  int i;

  /* Attitude 层 feedback=1 模拟发射前融合，feedback=0 模拟发射后仅陀螺预测。
   * 常量 X/Y 残余角速度 + 水平静止加速度：纯陀螺 2 s 必漂 2.29°/-1.72°，
   * 融合应通过加速度观测把姿态拉回并估计出大部分 X/Y 陀螺偏置。
   * IMU 按 flight_mode 选择 1/0 的门控由 IMU 级测试单独覆盖。 */
  now_ms = 1000U;
  Attitude_Init(&fused, accel_level);
  for (i = 0; i < 400; ++i)
  {
    step(&fused, residual_gyro, accel_level, 1U);
  }
  assert(fabsf(fused.roll_deg) < 0.5f);
  assert(fabsf(fused.pitch_deg) < 0.4f);
  assert(fused.qekf.ekf.xhat_data[4] > 0.010f &&
         fused.qekf.ekf.xhat_data[4] < 0.020f);
  assert(fused.qekf.ekf.xhat_data[5] < -0.008f &&
         fused.qekf.ekf.xhat_data[5] > -0.020f);
  check_finite(&fused);

  Attitude_Init(&pure, accel_level);
  for (i = 0; i < 400; ++i)
  {
    step(&pure, residual_gyro, accel_level, 0U);
  }
  assert(pure.roll_deg > 2.0f && pure.pitch_deg < -1.5f);
  assert(pure.qekf.ekf.xhat_data[4] == 0.0f &&
         pure.qekf.ekf.xhat_data[5] == 0.0f);
  assert(fabsf(fused.roll_deg) < 0.2f * fabsf(pure.roll_deg));
  assert(fabsf(fused.pitch_deg) < 0.2f * fabsf(pure.pitch_deg));
  check_finite(&pure);
  puts("QEKF attitude PASS: feedback=1 accel fusion bounds residual X/Y drift vs feedback=0 pure prediction");
}

static void test_accel_tracking_and_zero_guard(void)
{
  Attitude a, low_g;
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  static const float accel_level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  const float roll = 5.0f * TEST_DEG_TO_RAD;
  const float pitch = 10.0f * TEST_DEG_TO_RAD;
  float accel_tilt[3];
  float accel_low_g[3];
  int i;

  accel_tilt[0] = -sinf(pitch) * TEST_GRAVITY;
  accel_tilt[1] = cosf(pitch) * sinf(roll) * TEST_GRAVITY;
  accel_tilt[2] = cosf(pitch) * cosf(roll) * TEST_GRAVITY;

  now_ms = 1000U;
  Attitude_Init(&a, accel_level);
  for (i = 0; i < 20; ++i)
  {
    step(&a, zero, accel_level, 1U);
  }
  for (i = 0; i < 400; ++i)
  {
    step(&a, zero, accel_tilt, 1U);
  }
  /* 重力只直接观测 Roll/Pitch；2 s 后应跟到约 5°/10°。Yaw 不可由重力直接观测，
   * 沿用开源 QEKF 时这里只作宽松约束（实测约 0.44°），不宣称航向可观测。 */
  assert(fabsf(a.roll_deg - 5.0f) < 0.2f);
  assert(fabsf(a.pitch_deg - 10.0f) < 0.2f);
  assert(fabsf(a.yaw_deg) < 1.0f);
  check_finite(&a);

  /* 显式 feedback=0 才关闭加速度观测；仅陀螺预测不会立刻倒回水平。 */
  for (i = 0; i < 100; ++i)
  {
    step(&a, zero, accel_level, 0U);
  }
  assert(a.roll_deg > 4.0f && a.pitch_deg > 8.0f);
  check_finite(&a);

  /* 不沿用 Mahony 的 0.7–1.3 g 门控：仅方向有效的 0.5 g 观测仍应被融合。 */
  for (i = 0; i < 3; ++i)
  {
    accel_low_g[i] = accel_tilt[i] * 0.5f;
  }
  Attitude_Init(&low_g, accel_level);
  for (i = 0; i < 400; ++i)
  {
    step(&low_g, zero, accel_low_g, 1U);
  }
  assert(fabsf(low_g.roll_deg - 5.0f) < 0.2f);
  assert(fabsf(low_g.pitch_deg - 10.0f) < 0.2f);
  check_finite(&low_g);

  /* QEKF 内部对零加速度方向不融合；全零输入不应除零或产生 NaN。 */
  Attitude_Init(&low_g, zero);
  for (i = 0; i < 20; ++i)
  {
    step(&low_g, zero, zero, 1U);
  }
  assert(fabsf(low_g.q0 - 1.0f) < 1.0e-5f);
  assert(fabsf(low_g.q1) < 1.0e-6f && fabsf(low_g.q2) < 1.0e-6f &&
         fabsf(low_g.q3) < 1.0e-6f);
  assert(fabsf(low_g.roll_deg) < 1.0e-4f && fabsf(low_g.pitch_deg) < 1.0e-4f &&
         fabsf(low_g.yaw_deg) < 1.0e-4f);
  assert(low_g.qekf.accl_norm == 0.0f);
  check_finite(&low_g);
  puts("QEKF attitude PASS: accel tracking (full and 0.5 g), zero-vector guard, pure-pred mode");
}

static void test_accel_iir_timebase(void)
{
  Attitude a;
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  static const float accel_level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  static const float accel_jump[3] = {0.0f, 2.0f, TEST_GRAVITY};
  float y1, y2;
  int i;

  now_ms = 1000U;
  assert(get_time_ms() == (float)now_ms);
  Attitude_Init(&a, accel_level);
  for (i = 0; i < 20; ++i)
  {
    step(&a, zero, accel_level, 1U);
  }
  assert(fabsf(a.qekf.accel[0]) < 1.0e-6f);
  assert(fabsf(a.qekf.accel[1]) < 1.0e-6f);
  assert(fabsf(a.qekf.accel[2] - TEST_GRAVITY) < 1.0e-3f);

  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, accel_jump, TEST_DT_S, 1U));
  /* 0.03 s 时间常数 → 总截止约 5.3 Hz，二阶 IIR 每级 alpha≈0.2057。
   * 从 0 跳到 2 m/s² 一步后 y≈alpha²·2≈0.085，若仍接占位时间 0 则会是 2.0。 */
  y1 = a.qekf.accel[1];
  assert(y1 > 0.05f && y1 < 0.12f);
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, accel_jump, TEST_DT_S, 1U));
  y2 = a.qekf.accel[1];
  assert(y2 > y1 && y2 < 0.30f);
  for (i = 0; i < 400; ++i)
  {
    step(&a, zero, accel_jump, 1U);
  }
  assert(fabsf(a.qekf.accel[1] - 2.0f) < 0.01f);
  check_finite(&a);
  puts("QEKF attitude PASS: accel IIR uses HAL timebase (step 0.085 -> 0.219 -> 2.0 m/s^2)");
}

static void test_invalid_inputs_preserve_state(void)
{
  Attitude a, before;
  static const float accel_level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  float bad[3] = {0.0f, 0.0f, 0.0f};
  int i;

  now_ms = 1000U;
  Attitude_Init(&a, accel_level);
  for (i = 0; i < 20; ++i)
  {
    step(&a, zero, accel_level, 1U);
  }
  before = a;
  assert(!Attitude_UpdateMode(NULL, zero, accel_level, TEST_DT_S, 1U));
  assert(!Attitude_UpdateMode(&a, NULL, accel_level, TEST_DT_S, 1U));
  assert(!Attitude_UpdateMode(&a, zero, NULL, TEST_DT_S, 1U));
  assert(!Attitude_UpdateMode(&a, zero, accel_level, 0.0f, 1U));
  assert(!Attitude_UpdateMode(&a, zero, accel_level, -0.005f, 1U));
  assert(!Attitude_UpdateMode(&a, zero, accel_level, 0.020f, 1U));
  assert(!Attitude_UpdateMode(&a, zero, accel_level, NAN, 1U));
  assert(!Attitude_UpdateMode(&a, zero, accel_level, INFINITY, 1U));
  for (i = 0; i < 3; ++i)
  {
    bad[0] = bad[1] = bad[2] = 0.0f;
    bad[i] = NAN;
    assert(!Attitude_UpdateMode(&a, bad, accel_level, TEST_DT_S, 1U));
    assert(!Attitude_UpdateMode(&a, zero, bad, TEST_DT_S, 1U));
    bad[i] = INFINITY;
    assert(!Attitude_UpdateMode(&a, bad, accel_level, TEST_DT_S, 1U));
    assert(!Attitude_UpdateMode(&a, zero, bad, TEST_DT_S, 1U));
    bad[i] = -INFINITY;
    assert(!Attitude_UpdateMode(&a, bad, accel_level, TEST_DT_S, 1U));
    assert(!Attitude_UpdateMode(&a, zero, bad, TEST_DT_S, 1U));
  }
  /* 所有拒绝路径都必须在触碰 QEKF 之前返回，姿态与滤波器状态逐字节不变。 */
  assert(memcmp(&a, &before, sizeof(a)) == 0);
  /* 拒绝后仍能从原状态恢复推进。 */
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, accel_level, TEST_DT_S, 1U));
  assert(a.qekf.update_count == before.qekf.update_count + 1ULL);
  check_finite(&a);

  /* 未调用 Attitude_Init 时不得触发 QEKF_Update 内部的备用参数自动初始化。 */
  {
    Attitude raw;
    Attitude raw_before;
    memset(&raw, 0, sizeof(raw));
    raw_before = raw;
    assert(!Attitude_UpdateMode(&raw, zero, accel_level, TEST_DT_S, 1U));
    assert(memcmp(&raw, &raw_before, sizeof(raw)) == 0);
    assert(raw.qekf.update_count == 0ULL);
  }
  puts("QEKF attitude PASS: invalid/null/dt/non-finite inputs rejected without state change");
}

static void test_instance_isolation_and_wrapper(void)
{
  Attitude a, b, c, wrapper, mode;
  static const float level[3] = {0.0f, 0.0f, TEST_GRAVITY};
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  const float roll = 12.0f * TEST_DEG_TO_RAD;
  const float pitch = -7.0f * TEST_DEG_TO_RAD;
  float tilt[3];
  int i;

  tilt[0] = -sinf(pitch) * TEST_GRAVITY;
  tilt[1] = cosf(pitch) * sinf(roll) * TEST_GRAVITY;
  tilt[2] = cosf(pitch) * cosf(roll) * TEST_GRAVITY;

  /* 三个实例轮流初始化后再各自推进：后初始化的实例不得覆盖前一个的 QEKF。 */
  now_ms = 1000U;
  memset(&a, 0, sizeof(a));
  memset(&b, 0, sizeof(b));
  memset(&c, 0, sizeof(c));
  Attitude_Init(&a, zero);
  Attitude_Init(&b, level);
  Attitude_Init(&c, tilt);
  assert(a.qekf.q[1] == 0.0f && c.qekf.q[1] > 0.0f);
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, zero, TEST_DT_S, 1U));
  assert(fabsf(a.roll_deg) < 1.0e-4f && fabsf(a.pitch_deg) < 1.0e-4f);
  assert(fabsf(c.roll_deg - 12.0f) < 1.0e-3f);
  step(&b, zero, level, 1U);
  assert(fabsf(b.roll_deg) < 0.05f && fabsf(b.pitch_deg) < 0.05f);

  /* Attitude_Update 兼容接口等价于 gravity_feedback=1 的 QEKF 更新。 */
  memset(&wrapper, 0, sizeof(wrapper));
  memset(&mode, 0, sizeof(mode));
  Attitude_Init(&wrapper, level);
  Attitude_Init(&mode, level);
  for (i = 0; i < 100; ++i)
  {
    now_ms += 5U;
    Attitude_Update(&wrapper, zero, level, TEST_DT_S);
    assert(Attitude_UpdateMode(&mode, zero, level, TEST_DT_S, 1U));
  }
  assert(fabsf(wrapper.q0 - mode.q0) < 1.0e-6f);
  assert(fabsf(wrapper.q1 - mode.q1) < 1.0e-6f);
  assert(fabsf(wrapper.q2 - mode.q2) < 1.0e-6f);
  assert(fabsf(wrapper.q3 - mode.q3) < 1.0e-6f);
  assert(fabsf(wrapper.roll_deg - mode.roll_deg) < 1.0e-4f);
  assert(fabsf(wrapper.pitch_deg - mode.pitch_deg) < 1.0e-4f);
  check_finite(&wrapper);
  puts("QEKF attitude PASS: per-instance QEKF state isolation and Attitude_Update wrapper");
}

static void test_internal_reset_rejected_and_recovered(void)
{
  Attitude a;
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  const float roll = 12.0f * TEST_DEG_TO_RAD;
  const float pitch = -7.0f * TEST_DEG_TO_RAD;
  float tilt[3];
  float old_q[4], old_roll, old_pitch, old_yaw;
  int i;

  tilt[0] = -sinf(pitch) * TEST_GRAVITY;
  tilt[1] = cosf(pitch) * sinf(roll) * TEST_GRAVITY;
  tilt[2] = cosf(pitch) * cosf(roll) * TEST_GRAVITY;
  now_ms = 1000U;
  Attitude_Init(&a, tilt);
  for (i = 0; i < 40; ++i)
  {
    step(&a, zero, tilt, 1U);
  }
  old_q[0] = a.q0; old_q[1] = a.q1; old_q[2] = a.q2; old_q[3] = a.q3;
  old_roll = a.roll_deg; old_pitch = a.pitch_deg; old_yaw = a.yaw_deg;

  /* 把先验四元数破坏为零：QEKF 会走 q2sum 回退分支，内部用单位四元数继续并
   * 递增 update_count。上层必须凭 reset_count 识别为失败，保留原姿态并重播种。 */
  a.qekf.ekf.xhat_data[0] = 0.0f;
  a.qekf.ekf.xhat_data[1] = 0.0f;
  a.qekf.ekf.xhat_data[2] = 0.0f;
  a.qekf.ekf.xhat_data[3] = 0.0f;
  now_ms += 5U;
  assert(!Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  assert(a.filter_ready == 1U);
  assert(a.qekf.update_count == 0ULL && a.qekf.reset_count == 0U);
  assert(a.qekf.ekf.xhat_data[4] == 0.0f && a.qekf.ekf.xhat_data[5] == 0.0f);
  assert(fabsf(a.q0 - old_q[0]) < 1.0e-6f && fabsf(a.q1 - old_q[1]) < 1.0e-6f &&
         fabsf(a.q2 - old_q[2]) < 1.0e-6f && fabsf(a.q3 - old_q[3]) < 1.0e-6f);
  assert(fabsf(a.roll_deg - old_roll) < 1.0e-4f);
  assert(fabsf(a.pitch_deg - old_pitch) < 1.0e-4f);
  assert(fabsf(a.yaw_deg - old_yaw) < 1.0e-4f);
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  assert(fabsf(a.roll_deg - old_roll) < 0.05f);
  assert(fabsf(a.pitch_deg - old_pitch) < 0.05f);
  check_finite(&a);

  /* 有限但物理上不可能的偏置状态（1e38）不得被当成成功输出；若内部随后
   * 复位，reset_count 同样要能触发失败。 */
  for (i = 0; i < 400; ++i)
  {
    step(&a, zero, tilt, 1U);
  }
  old_q[0] = a.q0; old_q[1] = a.q1; old_q[2] = a.q2; old_q[3] = a.q3;
  old_roll = a.roll_deg; old_pitch = a.pitch_deg; old_yaw = a.yaw_deg;
  a.qekf.ekf.xhat_data[4] = 1.0e38f;
  now_ms += 5U;
  assert(!Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  assert(a.filter_ready == 1U);
  assert(a.qekf.update_count == 0ULL && a.qekf.reset_count == 0U);
  assert(a.qekf.ekf.xhat_data[4] == 0.0f && a.qekf.ekf.xhat_data[5] == 0.0f);
  assert(fabsf(a.q0 - old_q[0]) < 1.0e-6f && fabsf(a.q1 - old_q[1]) < 1.0e-6f);
  assert(fabsf(a.roll_deg - old_roll) < 1.0e-4f);
  assert(fabsf(a.pitch_deg - old_pitch) < 1.0e-4f);
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  check_finite(&a);

  /* 非有限偏置走提前返回的 ResetState 路径：update_count 不再递增，也必须拒绝。 */
  for (i = 0; i < 40; ++i)
  {
    step(&a, zero, tilt, 1U);
  }
  old_q[0] = a.q0; old_q[1] = a.q1; old_q[2] = a.q2; old_q[3] = a.q3;
  a.qekf.ekf.xhat_data[5] = INFINITY;
  now_ms += 5U;
  assert(!Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  assert(a.filter_ready == 1U);
  assert(a.qekf.update_count == 0ULL && a.qekf.reset_count == 0U);
  assert(a.qekf.ekf.xhat_data[4] == 0.0f && a.qekf.ekf.xhat_data[5] == 0.0f);
  assert(fabsf(a.q0 - old_q[0]) < 1.0e-6f && fabsf(a.q1 - old_q[1]) < 1.0e-6f);
  now_ms += 5U;
  assert(Attitude_UpdateMode(&a, zero, tilt, TEST_DT_S, 1U));
  check_finite(&a);
  puts("QEKF attitude PASS: internal reset/huge-bias states rejected, last valid attitude kept and reseeded");
}

int main(void)
{
  test_init_seed_and_parameters();
  test_static_hold();
  test_accel_fusion_vs_pure_prediction();
  test_accel_tracking_and_zero_guard();
  test_accel_iir_timebase();
  test_invalid_inputs_preserve_state();
  test_instance_isolation_and_wrapper();
  test_internal_reset_rejected_and_recovered();
  puts("QEKF attitude ALL PASS");
  return 0;
}
