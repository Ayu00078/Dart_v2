#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include "servo_limits.h"

/* 一组必须作为整体检查的安装参数；矩阵将传感器坐标变换到机体坐标。 */
typedef struct
{
  float sensor_to_body[3][3];
  ServoConfig servo;
  uint8_t calibrated;
} FlightConfig;

/* 装入当前装配已确认的默认配置；更换机构后须重新标定。 */
void FlightConfig_LoadExample(FlightConfig *config);
/* 校验标定标记、安装矩阵和每路舵机映射端点；成功返回非零。 */
uint8_t FlightConfig_Validate(const FlightConfig *config);
/* 对配置原始字节计算 CRC-32，用于导出会话追踪配置版本。 */
uint32_t FlightConfig_Fingerprint(const FlightConfig *config);

#endif
