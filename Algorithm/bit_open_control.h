#ifndef BIT_OPEN_CONTROL_H
#define BIT_OPEN_CONTROL_H
#include "flight_types.h"
/* Stage1 → Stage2 切换边界，单位 ms：发射确认后的 elapsed_ms 不大于该值仍按
 * Stage1 控制，大于该值后的第一个有效控制更新进入 Stage2。默认 500 与原逻辑
 * 一致（500 ms 仍 Stage1、501 ms 起 Stage2）。计时从发射确认起算，包含保护期与
 * 等待有效控制帧的时间；调整时须给两个阶段都留出有效控制帧：小于 4000 ms
 * 截止，并明显大于首个有效控制帧的 elapsed_ms（非失重路径约 100–110 ms）。 */
#define BIT_STAGE1_TO_STAGE2_MS 1000U
/* 北理工算法外围适配接口；开源算法内部使用静态实例，因此当前只支持一个控制器。 */
/* 移植算法使用内部静态滤波器，只支持一套实例。外围标定及 PWM 由应用和舵机模块管理。 */
typedef enum
{
  BIT_OPEN_PHASE_GUARD = 0,
  BIT_OPEN_PHASE_STAGE1,
  BIT_OPEN_PHASE_STAGE2,
  BIT_OPEN_PHASE_FINISHED
} BitOpenPhase;
typedef struct
{
  /*
   * 给遥测使用的角度单位统一为度，数组顺序为 roll、pitch、yaw，
   * 与 USART2 调试行中的 R/P/Y 语义一致。控制输出是内部角速度环输出。
   */
  float measured_deg[3];
  float target_deg[3];
  float error_deg[3];
  float output[3];
  float kp[3];
  float pid_dt_s;
} BitOpenControlLog;
typedef struct
{
  /* phase 描述控制律阶段；initial_* 是捕获的初始方向；fin_deg 为四路日志舵角。 */
  BitOpenPhase phase;
  uint8_t initialized;
  uint8_t target_captured;
  uint32_t last_sequence;
  uint32_t last_snapshot_ms;
  float initial_horizontal_deg;
  float initial_vertical_deg;
  float initial_roll_deg;
  float target_roll_deg;
  float fin_deg[SERVO_COUNT];
} BitOpenControl;
uint8_t BitOpenControl_Init(BitOpenControl *control);
/* 每次布防重新清空 PID、快照、控制目标和输出阶段。 */
void BitOpenControl_Reset(BitOpenControl *control);
/* 等待发射时只更新 INS/弹道方向估计，并低频保存可回滚快照，不驱动舵机。 */
void BitOpenControl_ObservePrelaunch(BitOpenControl *control, const IMU_Sample *sample);
/* elapsed_ms 从发射确认起算；control_dt_s 是相邻有效控制更新的实测间隔，
 * 不得复用 sample->dt_s。成功时输出整帧弧度值，失败时调用方不得发布。 */
uint8_t BitOpenControl_Update(BitOpenControl *control, const IMU_Sample *sample, uint32_t elapsed_ms,
                              float control_dt_s, uint8_t weightless, float fin_rad[SERVO_COUNT]);
void BitOpenControl_GetLogData(const BitOpenControl *control, BitOpenControlLog *data);
#endif
