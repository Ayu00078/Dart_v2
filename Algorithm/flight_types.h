#ifndef FLIGHT_TYPES_H
#define FLIGHT_TYPES_H

#include <stdint.h>

/* 全工程共享的数据词典。修改单位或编号时，要一起检查日志协议和上位机。 */
/* 从镖头往镖尾看。枚举值同时是混控和 DLG2 的固定槽位，禁止按名称排序。 */
typedef enum
{
  SERVO_RIGHT_UP = 0, /* RU: PA0, TIM2_CH1 */
  SERVO_LEFT_UP,      /* LU: PA1, TIM2_CH2 */
  SERVO_LEFT_DOWN,    /* LD: PA6, TIM3_CH1 */
  SERVO_RIGHT_DOWN,   /* RD: PA7, TIM3_CH2 */
  SERVO_COUNT
} ServoPosition;

/* 四元数采用 w + xi + yj + zk 排列；具体 q_nb 方向需与姿态实现一起核对。 */
typedef struct { float w, x, y, z; } FlightQuat;
/* 三轴向量，单位由字段上下文决定；控制核心中的角速度为 rad/s。 */
typedef struct { float x, y, z; } FlightVec3;

typedef enum
{
  /* 状态大体按启动、待机、等待触发、保护期、飞行、结束/故障推进。 */
  FLIGHT_STATE_BOOT_INIT = 0,
  FLIGHT_STATE_CALIBRATING,
  FLIGHT_STATE_BENCH,
  FLIGHT_STATE_WAIT_LAUNCH,
  FLIGHT_STATE_LAUNCH_GUARD,
  FLIGHT_STATE_FLIGHT,
  FLIGHT_STATE_FINISHED,
  FLIGHT_STATE_FAULT
} FlightStateCode;

typedef enum
{
  /* 错误编号会被写入日志；现有编号对应关系属于协议的一部分。 */
  FLIGHT_ERROR_NONE = 0,
  FLIGHT_ERROR_CONFIG,
  FLIGHT_ERROR_IMU_STALE,
  FLIGHT_ERROR_IMU_CLIPPED,
  FLIGHT_ERROR_MATH,
  FLIGHT_ERROR_SERVO, /* 5：舵机拒绝整帧提交，沿用原日志错误码。 */
  FLIGHT_ERROR_LOG_FULL,
  FLIGHT_ERROR_ACCEL_OVERLOAD
} FlightError;

typedef struct
{
  /* sequence 判定样本是否更新；dt_s 是实测采样间隔；time_us 是累计微秒。 */
  uint32_t sequence;
  uint32_t time_us;
  float dt_s;
  FlightQuat q_nb;
  FlightVec3 gyro_rps;
  FlightVec3 accel_mps2;
  uint32_t flags;
} IMU_Sample;

#define IMU_FLAG_VALID             (1UL << 0)
#define IMU_FLAG_GYRO_CLIPPED      (1UL << 1)
#define IMU_FLAG_ACCEL_CLIPPED     (1UL << 2)
#define IMU_FLAG_SAMPLE_GAP        (1UL << 3)
#define IMU_FLAG_CALIBRATED        (1UL << 4)

#endif
