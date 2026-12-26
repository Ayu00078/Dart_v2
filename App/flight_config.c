#include "flight_config.h"
#include "flight_math.h"
#include "servo_limits.h"
#include <string.h>
#include <math.h>

/* 四路默认中点与范围；索引顺序同 ServoPosition：RU、LU、LD、RD。
 * 中点由四个独立宏配置，幅度四路共用，范围由两者派生，不在这里另设数值。 */
static const float servo_center_us[SERVO_COUNT] = {
    (float)SERVO_PWM_RU_CENTER_US, (float)SERVO_PWM_LU_CENTER_US,
    (float)SERVO_PWM_LD_CENTER_US, (float)SERVO_PWM_RD_CENTER_US};
static const float servo_min_us[SERVO_COUNT] = {
    (float)SERVO_PWM_RU_MIN_US, (float)SERVO_PWM_LU_MIN_US,
    (float)SERVO_PWM_LD_MIN_US, (float)SERVO_PWM_RD_MIN_US};
static const float servo_max_us[SERVO_COUNT] = {
    (float)SERVO_PWM_RU_MAX_US, (float)SERVO_PWM_LU_MAX_US,
    (float)SERVO_PWM_LD_MAX_US, (float)SERVO_PWM_RD_MAX_US};

void FlightConfig_LoadExample(FlightConfig *c)
{
  /* 默认装配：串口三轴方向已核对；四路中点分别取各自宏（默认均 1620U），
   * 正负幅度共用 SERVO_PWM_MAX_DEVIATION_US；整机标定仍未完成。 */
  uint8_t i;
  if (c == 0) return;
  memset(c, 0, sizeof(*c));
  /* BMI088 原始轴到机体轴：X、Y 取反，Z 不变。用户核对的是变换后
   * USART2 显示的 R/P/Y，不能把它们当成传感器原始轴再翻转一次。 */
  c->sensor_to_body[0][0] = -1.0f;
  c->sensor_to_body[1][1] = -1.0f;
  c->sensor_to_body[2][2] = 1.0f;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    c->servo.trim_us[i] = servo_center_us[i];
    c->servo.min_us[i] = servo_min_us[i];
    c->servo.max_us[i] = servo_max_us[i];
    c->servo.us_per_rad_pos[i] = SERVO_US_PER_RAD;
    c->servo.us_per_rad_neg[i] = SERVO_US_PER_RAD;
    /* 从镖头朝镖尾看，四路脉宽增大时尾翼均逆时针转动。 */
    c->servo.direction[i] = 1.0f;
    c->servo.fin_min_rad[i] = SERVO_FIN_MIN_RAD;
    c->servo.fin_max_rad[i] = SERVO_FIN_MAX_RAD;
  }
  /* 用户已确认当前默认装配参数并要求按已标定处理，因此允许输出与布防。
   * 软件标记有效不代表机械端点、动态舵效或整机飞行已经完成验证。 */
  c->calibrated = 1U;
}

uint8_t FlightConfig_Validate(const FlightConfig *c)
{
  uint8_t i;
  /* 标定标志、安装矩阵和舵机映射必须整体有效，才允许启动和控制输出。 */
  if (!c || !c->calibrated || !FlightMath_IsRotationMatrix(c->sensor_to_body)) return 0U;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    float p0, p1;
    if (!FlightMath_IsFinite(c->servo.trim_us[i]) || !FlightMath_IsFinite(c->servo.min_us[i]) ||
        !FlightMath_IsFinite(c->servo.max_us[i]) || !FlightMath_IsFinite(c->servo.us_per_rad_pos[i]) ||
        !FlightMath_IsFinite(c->servo.us_per_rad_neg[i]) ||
        !FlightMath_IsFinite(c->servo.direction[i]) || !FlightMath_IsFinite(c->servo.fin_min_rad[i]) ||
        !FlightMath_IsFinite(c->servo.fin_max_rad[i]) ||
        c->servo.trim_us[i] != servo_center_us[i] ||
        c->servo.min_us[i] != servo_min_us[i] || c->servo.max_us[i] != servo_max_us[i] ||
        c->servo.min_us[i] < 1.0f || c->servo.max_us[i] >= 20000.0f ||
        c->servo.min_us[i] >= c->servo.max_us[i] || c->servo.trim_us[i] < c->servo.min_us[i] ||
        c->servo.trim_us[i] > c->servo.max_us[i] || c->servo.fin_min_rad[i] >= c->servo.fin_max_rad[i] ||
        c->servo.us_per_rad_pos[i] <= 0.0f || c->servo.us_per_rad_neg[i] <= 0.0f ||
        fabsf(c->servo.direction[i]) != 1.0f)
      return 0U;
    /* 正反方向可使用不同斜率；两端都要恰好映射到软件脉宽边界。 */
    p0 = c->servo.trim_us[i] +
         c->servo.direction[i] * c->servo.fin_min_rad[i] * c->servo.us_per_rad_neg[i];
    p1 = c->servo.trim_us[i] +
         c->servo.direction[i] * c->servo.fin_max_rad[i] * c->servo.us_per_rad_pos[i];
    if (fabsf(fminf(p0, p1) - c->servo.min_us[i]) > 0.05f ||
        fabsf(fmaxf(p0, p1) - c->servo.max_us[i]) > 0.05f)
      return 0U;
  }
  return 1U;
}

uint32_t FlightConfig_Fingerprint(const FlightConfig *c)
{
  const uint8_t *p = (const uint8_t *)c;
  uint32_t crc = 0xFFFFFFFFUL;
  uint32_t i;
  if (c == 0) return 0UL;
  /* 反射式 CRC-32。这里按结构体原始字节处理，作为同固件会话标记。 */
  for (i = 0U; i < (uint32_t)sizeof(*c); i++)
  {
    uint8_t b = p[i];
    uint8_t k;
    crc ^= b;
    for (k = 0U; k < 8U; k++)
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0UL);
  }
  return crc ^ 0xFFFFFFFFUL;
}
