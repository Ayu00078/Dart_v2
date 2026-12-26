#ifndef SERVO_LIMITS_H
#define SERVO_LIMITS_H

#include "flight_types.h"

/* ===== 舵机 PWM 参数调参区（统一在此修改，单位 µs）=====
 * 四路顺序/索引同 ServoPosition 与日志槽位：RU、LU、LD、RD。
 *
 * 1) 中点（零偏转基准）独立配置：只改对应舵机的 SERVO_PWM_<位置>_CENTER_US；
 *    四路默认均为 1620U。某一路中点变化只影响该路的初始化回中、PWM 换算与
 *    限幅，其他舵机仍使用自己的中点。
 * 2) 偏转幅度四路共用：SERVO_PWM_MAX_DEVIATION_US（保留现有配置 240U）为
 *    正负对称的幅度上限，SERVO_US_PER_RAD（400.0f）为共用脉宽-角度换算斜率；
 *    每路名义正/负偏转范围 = 本路中点 ± 共用幅度，不按舵机分别设置。
 * 3) 各路绝对脉宽范围 SERVO_PWM_<位置>_MIN_US / _MAX_US 由本路中点与共用幅度
 *    直接派生（勿单独改这里）；控制、台架和 F3 预设入口按本路范围检查/钳位。
 *    默认中点 1620U、当前共用幅度 240U 时范围为 1380–1860U，与改动前四路共用
 *    中点时一致。下方编译期 #if 检查每路范围都在一个 20 ms PWM 帧（<20000U）内；
 *    机械端点余量仍未核实，不得把软件范围当作机械安全行程已验证。
 */
#define SERVO_PWM_RU_CENTER_US       1620U
#define SERVO_PWM_LU_CENTER_US       1620U
#define SERVO_PWM_LD_CENTER_US       1620U
#define SERVO_PWM_RD_CENTER_US       1620U

/* 四路共用的正、负偏转幅度上限（µs，对称）；保留现有配置与默认值。 */
#define SERVO_PWM_MAX_DEVIATION_US   240U

/* 各路允许的绝对 PWM 脉宽范围（µs）= 本路中点 ± 共用幅度；随本路中点自动派生。 */
#define SERVO_PWM_RU_MIN_US          (SERVO_PWM_RU_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_RU_MAX_US          (SERVO_PWM_RU_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_LU_MIN_US          (SERVO_PWM_LU_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_LU_MAX_US          (SERVO_PWM_LU_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_LD_MIN_US          (SERVO_PWM_LD_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_LD_MAX_US          (SERVO_PWM_LD_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_RD_MIN_US          (SERVO_PWM_RD_CENTER_US - SERVO_PWM_MAX_DEVIATION_US)
#define SERVO_PWM_RD_MAX_US          (SERVO_PWM_RD_CENTER_US + SERVO_PWM_MAX_DEVIATION_US)
/* F3（FLIGHT_STATE_WAIT_LAUNCH）初始舵机姿态：进入 F3 时立即按下面四路绝对脉宽
 * 整帧输出并保持，直到飞行控制链第一次 ServoControl_Publish() 接管输出。
 * 单位 µs：直接写入 PWM 的脉宽，不是相对中位的偏移，也不经过 trim/方向/角度换算；
 * 四路彼此独立，调参时只改对应那一路；它们与上面的各舵机中点配置无关，校准
 * 中点时无需同步修改这里，当前值保留已调好的抬头补偿设置。
 * 实际输出在 ServoControl_PublishPulseUS() 内按该路 [MIN_US, MAX_US] 逐路钳位；
 * 本配置与 Stage1/Stage2 的切换时间无关。 */
#define SERVO_F3_RU_PULSE_US         1740U
#define SERVO_F3_LU_PULSE_US         1500U
#define SERVO_F3_LD_PULSE_US         1500U
#define SERVO_F3_RD_PULSE_US         1740U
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

#if (SERVO_PWM_MAX_DEVIATION_US == 0U) || (SERVO_PWM_MAX_DEVIATION_US >= 20000U) || \
    (SERVO_PWM_RU_CENTER_US <= SERVO_PWM_MAX_DEVIATION_US) || \
    (SERVO_PWM_LU_CENTER_US <= SERVO_PWM_MAX_DEVIATION_US) || \
    (SERVO_PWM_LD_CENTER_US <= SERVO_PWM_MAX_DEVIATION_US) || \
    (SERVO_PWM_RD_CENTER_US <= SERVO_PWM_MAX_DEVIATION_US) || \
    (SERVO_PWM_RU_CENTER_US >= (20000U - SERVO_PWM_MAX_DEVIATION_US)) || \
    (SERVO_PWM_LU_CENTER_US >= (20000U - SERVO_PWM_MAX_DEVIATION_US)) || \
    (SERVO_PWM_LD_CENTER_US >= (20000U - SERVO_PWM_MAX_DEVIATION_US)) || \
    (SERVO_PWM_RD_CENTER_US >= (20000U - SERVO_PWM_MAX_DEVIATION_US))
#error "Each servo center ± shared deviation must keep pulses within one 20 ms frame"
#endif

#endif
