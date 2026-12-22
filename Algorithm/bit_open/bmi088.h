#ifndef BIT_OPEN_BMI088_H
#define BIT_OPEN_BMI088_H
#include <stdint.h>
/* 把本项目 IMU 数据复制成开源 INS 所需布局的轻量兼容结构；不负责 SPI 访问。 */
typedef struct { struct { float x,y,z; } accel; struct { float pitch,roll,yaw; } gyro; } BMI088_DataTypeDef;
#endif
