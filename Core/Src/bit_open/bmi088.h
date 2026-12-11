#ifndef BIT_OPEN_BMI088_H
#define BIT_OPEN_BMI088_H
#include <stdint.h>
typedef struct { struct { float x,y,z; } accel; struct { float pitch,roll,yaw; } gyro; } BMI088_DataTypeDef;
#endif
