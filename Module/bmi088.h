#ifndef BMI088_H
#define BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

typedef enum
{
  /* 初始化、SPI、芯片 ID、寄存器校验、DRDY 和传感器数据分别有独立状态码。 */
  BMI088_OK = 0,
  BMI088_ERROR_ARGUMENT,
  BMI088_ERROR_SPI,
  BMI088_ERROR_ACCEL_ID,
  BMI088_ERROR_GYRO_ID,
  BMI088_ERROR_VERIFY,
  BMI088_ERROR_DRDY_TIMEOUT,
  BMI088_ERROR_GYRO_CLIPPED,
  BMI088_ERROR_ATTITUDE
} BMI088_Status;

typedef struct
{
  /* 三轴有符号原始计数；量程比例和安装矩阵由 IMU 任务层换算。 */
  int16_t x;
  int16_t y;
  int16_t z;
} BMI088_RawVector;

typedef struct
{
  /* accel 与 gyro 通过独立 CS 管脚访问；共用一个 SPI 句柄。 */
  SPI_HandleTypeDef *spi;
  uint8_t accel_chip_id;
  uint8_t gyro_chip_id;
  char verify_device;
  uint8_t verify_reg;
  uint8_t verify_expected;
  uint8_t verify_actual;
} BMI088_Device;

BMI088_Status BMI088_Init(BMI088_Device *device, SPI_HandleTypeDef *spi);
/* 读取六个数据字节，并按芯片低字节在前的格式组合成三个 int16 坐标。 */
BMI088_Status BMI088_ReadAccel(BMI088_Device *device, BMI088_RawVector *raw);
BMI088_Status BMI088_ReadGyro(BMI088_Device *device, BMI088_RawVector *raw);

#ifdef __cplusplus
}
#endif

#endif
