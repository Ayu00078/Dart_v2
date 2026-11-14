#ifndef FLIGHT_TYPES_H
#define FLIGHT_TYPES_H

#include <stdint.h>

#define FLIGHT_AXIS_COUNT 3U
#define FLIGHT_SERVO_COUNT 4U
#define FLIGHT_PROFILE_MAX_POINTS 8U

/* 四元数采用 w + xi + yj + zk 排列；具体 q_nb 方向需与姿态实现一起核对。 */
typedef struct { float w, x, y, z; } FlightQuat;
/* 三轴向量，单位由字段上下文决定；控制核心中的角速度为 rad/s。 */
typedef struct { float x, y, z; } FlightVec3;

typedef enum
{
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
  FLIGHT_ERROR_NONE = 0,
  FLIGHT_ERROR_CONFIG,
  FLIGHT_ERROR_IMU_STALE,
  FLIGHT_ERROR_IMU_CLIPPED,
  FLIGHT_ERROR_MATH,
  FLIGHT_ERROR_ALLOCATOR,
  FLIGHT_ERROR_LOG_FULL
} FlightError;

typedef struct
{
  uint32_t sequence;
  uint32_t time_us;
  float dt_s;
  FlightQuat q_nb;
  FlightVec3 gyro_rps;
  FlightVec3 accel_mps2;
  uint32_t flags;
} IMU_Sample;

typedef struct
{
  FlightQuat q_nb;
  FlightVec3 omega_ref_rps;
} AttitudeReference;

typedef struct
{
  FlightVec3 omega_sp_rps;
  FlightVec3 accel_request;
} ControlRequest;

typedef struct
{
  float fin_command_rad[FLIGHT_SERVO_COUNT];
  FlightVec3 accel_command_model;
  FlightVec3 accel_applied_model;
  uint16_t pulse_applied_us[FLIGHT_SERVO_COUNT];
  uint32_t flags;
} ActuatorFeedback;

#define IMU_FLAG_VALID             (1UL << 0)
#define IMU_FLAG_GYRO_CLIPPED      (1UL << 1)
#define IMU_FLAG_ACCEL_CLIPPED     (1UL << 2)
#define IMU_FLAG_SAMPLE_GAP        (1UL << 3)
#define IMU_FLAG_CALIBRATED        (1UL << 4)

#endif
