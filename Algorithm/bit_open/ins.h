#ifndef BIT_OPEN_INS_H
#define BIT_OPEN_INS_H
#include <stdint.h>
/* 北理工控制器内部状态容器：保存连续欧拉角、机体系向量和 QEKF 实例。
 * Correction_Matrix 是开源 INS 轴向符号修正，不是传感器安装矩阵。 */
#include "alg_qekf.h"
#include "bmi088.h"
typedef struct { uint8_t init_flag; float scale[3]; float yaw,pitch,roll; } INS_ParamTypeDef;
typedef struct { float roll,pitch,yaw; float yaw_consequent,roll_consequent,pitch_consequent; float gyro[3]; float accel[3]; Quaternion_DataTypeDef q; INS_ParamTypeDef ins_param; float update_dt,last_update_tick; uint32_t count; BMI088_DataTypeDef *bmi088; float Correction_Matrix[9]; } INS_DataTypeDef;
#endif
