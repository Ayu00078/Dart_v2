#ifndef BIT_OPEN_CONFIG_H
#define BIT_OPEN_CONFIG_H
/* 北理工开源控制器移植时保留的编译参数。它们定义算法坐标和重力常数，
 * 不表示当前飞镖机构已完成安装方向、增益或行程标定。 */
#define IMU_NAN_DIAG 0
#define DART_ID_CONTROL 5
#define INS_CORRECION_MATRIX {-1,0,0,0,-1,0,0,0,1}
#define GRAVITY 9.80665f
#define X_AXIS 0
#define Y_AXIS 1
#define Z_AXIS 2
#endif
