#ifndef SERVO_LIMITS_H
#define SERVO_LIMITS_H

#include "flight_types.h"

/* 当前装配的四路机械中位已由用户确认。±200 us 是暂用的软件限制，
 * 不表示两个端点都已通过机械行程检查。 */
#define SERVO_PWM_CENTER_US          1620U
#define SERVO_PWM_MAX_DEVIATION_US   200U
#define SERVO_PWM_MIN_US             (SERVO_PWM_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_MAX_US             (SERVO_PWM_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
/* 脉宽到角度的换算仍用示例斜率，不能从中位或转动方向推算。 */
#define SERVO_US_PER_RAD             400.0f
#define SERVO_FIN_MAX_RAD            ((float)SERVO_PWM_MAX_DEVIATION_US / SERVO_US_PER_RAD)
#define SERVO_FIN_MIN_RAD            (-SERVO_FIN_MAX_RAD)

/* 以 ServoPosition 索引；方向只在脉宽和弧度互换时应用一次。 */
typedef struct
{
  /* trim 是中位脉宽；方向是 ±1；正反侧灵敏度分别以 us/rad 表示。 */
  float trim_us[SERVO_COUNT];
  float min_us[SERVO_COUNT];
  float max_us[SERVO_COUNT];
  float us_per_rad_pos[SERVO_COUNT];
  float us_per_rad_neg[SERVO_COUNT];
  float direction[SERVO_COUNT];
  float fin_min_rad[SERVO_COUNT];
  float fin_max_rad[SERVO_COUNT];
} ServoConfig;

#if (SERVO_PWM_MAX_DEVIATION_US == 0U) || \
    (SERVO_PWM_MAX_DEVIATION_US >= SERVO_PWM_CENTER_US) || \
    (SERVO_PWM_MAX_DEVIATION_US >= (20000U - SERVO_PWM_CENTER_US))
#error "Servo PWM deviation must keep all pulses within one 20 ms frame"
#endif

#endif
