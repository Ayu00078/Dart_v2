#include "wing.h"
#include "servo_limits.h"
#include <math.h>

/* 北理工移植：仅保留当前使用的平方根解码表，沿用原表长度和取整方式。 */
static float decode_func[WING_DECODE_SCALE];

void wing_init_decode_function(void)
{
  /* 预计算带符号平方根映射：输入约 [-10,10]，对应原开源代码的角度曲线。 */
  int i;
  float scale = 45.0f / sqrt(ALPHA_MAX);
  for (i = 0; i < WING_DECODE_SCALE; i++)
  {
    float alpha = i * ALPHA_RADIATION - ALPHA_MAX;
    decode_func[i] = alpha >= 0 ? sqrt(alpha) * scale : -sqrt(-alpha) * scale;
  }
}

static float wing_f(float alpha)
{
  /* 先限幅再按固定分辨率取样，避免数组越界；不在运行时调用 sqrt。 */
  if (alpha > ALPHA_MAX) alpha = ALPHA_MAX;
  if (alpha < -ALPHA_MAX) alpha = -ALPHA_MAX;
  return decode_func[(int)((alpha + ALPHA_MAX) / ALPHA_RADIATION)];
}

void wing_set_alpha(wing_typedef *wing, float alpha_yaw, float alpha_pitch, float alpha_roll)
{
  /*
   * 先逐轴查表得到三个控制分量，再按当前飞镖实测确认的符号表组合：
   *
   *   正 Pitch：RU/RD 为负，LU/LD 为正；
   *   正 Yaw  ：RU/LU 为负，LD/RD 为正；
   *   正 Roll ：四路都为正。
   *
   * 这里的输入正负统一采用“串口角度目标值 - 实际值”产生的控制方向，
   * 输出正角度统一表示从镖头朝镖尾看尾翼逆时针偏转。舵机模块随后
   * 使用 direction 和 1620 us 中位把软件角度换算成 PWM 脉宽。
   */
  const float max_angle_deg = SERVO_FIN_MAX_RAD * (180.0f / 3.14159265358979323846f);
  float yaw = wing_f(alpha_yaw);
  float pitch = wing_f(alpha_pitch);
  float roll = wing_f(alpha_roll);
  uint8_t i;

  /* 数组顺序固定为 RU、LU、LD、RD，与 PWM、日志和 DLG2 槽位一致。 */
  wing->angle[SERVO_RIGHT_UP]   = -pitch - yaw + roll;
  wing->angle[SERVO_LEFT_UP]    =  pitch - yaw + roll;
  wing->angle[SERVO_LEFT_DOWN]  =  pitch + yaw + roll;
  wing->angle[SERVO_RIGHT_DOWN] = -pitch + yaw + roll;
  for (i = 0; i < SERVO_COUNT; i++)
  {
    if (wing->angle[i] > max_angle_deg) wing->angle[i] = max_angle_deg;
    if (wing->angle[i] < -max_angle_deg) wing->angle[i] = -max_angle_deg;
  }
}
