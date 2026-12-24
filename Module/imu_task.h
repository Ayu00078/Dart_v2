#ifndef IMU_TASK_H
#define IMU_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bmi088.h"
#include "flight_types.h"

typedef enum
{
  /* 初始化→静止标定→运行；运行时错误可按策略恢复，启动标定错误会锁存。 */
  IMU_STATE_UNINITIALIZED = 0,
  IMU_STATE_CALIBRATING,
  IMU_STATE_RUNNING,
  IMU_STATE_ERROR
} IMU_State;

typedef struct
{
  /* 状态/诊断计数用于遥测；roll/pitch/yaw 是度；norm 单位由字段名给出。 */
  IMU_State state;
  BMI088_Status error;
  uint8_t accel_chip_id;
  uint8_t gyro_chip_id;
  char verify_device;
  uint8_t verify_reg;
  uint8_t verify_expected;
  uint8_t verify_actual;
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float accel_norm_mps2;
  float gyro_norm_rps;
  uint32_t gyro_drdy_count;
  uint32_t accel_drdy_count;
  uint32_t gyro_overrun_count;
  uint32_t accel_overrun_count;
  uint32_t spi_error_count;
  uint32_t attitude_update_count;
  uint32_t gyro_clip_count;
  uint32_t accel_clip_count;
  uint8_t accel_overload; /* 只代表本次 IMU_Task 新读到的加速度，不缓存旧过载峰值。 */
} IMU_Status;

/* 尝试初始化 BMI088，并开始收集静止陀螺零偏样本。 */
void IMU_Init(SPI_HandleTypeDef *spi);
/* 主循环轮询任务：按 DRDY 事件读取传感器、标定或更新姿态。 */
void IMU_Task(void);
/* GPIO EXTI 中断入口，只记录数据就绪序号和硬件计数器时刻。 */
void IMU_OnDataReady(uint16_t gpio_pin);
/* 读取 IMU 诊断状态快照。 */
const IMU_Status *IMU_GetStatus(void);
/* 原子复制最近完整样本；没有完成过有效样本时返回 0。 */
uint8_t IMU_CopyLatest(IMU_Sample *out);
/* 切换飞行阶段姿态反馈策略（发射前融合/发射后仅陀螺预测）；不清除 QEKF 状态。 */
void IMU_SetFlightMode(uint8_t flight_mode);
/* 设置传感器到机体坐标的旋转矩阵；矩阵必须为有效右手旋转。 */
uint8_t IMU_SetInstallMatrix(const float matrix[3][3]);

#ifdef __cplusplus
}
#endif

#endif
