#ifndef BIT_OPEN_INS_H
#define BIT_OPEN_INS_H
#include <stdint.h>
#include "alg_qekf.h"
#include "bmi088.h"
typedef struct { uint8_t init_flag; float scale[3]; float yaw,pitch,roll; } INS_ParamTypeDef;
typedef struct { float roll,pitch,yaw; float yaw_consequent,roll_consequent,pitch_consequent; float gyro[3]; float accel[3]; Quaternion_DataTypeDef q; INS_ParamTypeDef ins_param; float update_dt,last_update_tick; uint32_t count; BMI088_DataTypeDef *bmi088; float Correction_Matrix[9]; } INS_DataTypeDef;
#endif
