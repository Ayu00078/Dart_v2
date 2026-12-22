#include "flight_math.h"
#include <math.h>

#define FLIGHT_EPSILON 1.0e-6f

/* 本文件只提供小型向量/四元数运算；不包含导航、传感器或执行器语义。 */

uint8_t FlightMath_IsFinite(float value)
{
  /* C99/AC5 兼容写法：NaN 与自身不等；有限 float 位于最大值范围内。 */
  return (value == value && value <= 3.4028234e+38f && value >= -3.4028234e+38f) ? 1U : 0U;
}

float FlightMath_VecNorm(FlightVec3 v)
{
  /* 直接计算平方和再开方；调用方需保证输入分量本身有效。 */
  return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

uint8_t FlightMath_QuatNormalize(FlightQuat *q)
{
  float n;
  if (q == 0 || !FlightMath_IsFinite(q->w) || !FlightMath_IsFinite(q->x) || !FlightMath_IsFinite(q->y) ||
      !FlightMath_IsFinite(q->z))
    return 0U;
  /* 单位四元数模长应为 1；极小模长没有可信方向，不能任意修补。 */
  n = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
  if (!FlightMath_IsFinite(n) || n < FLIGHT_EPSILON) return 0U;
  q->w /= n;
  q->x /= n;
  q->y /= n;
  q->z /= n;
  return 1U;
}

uint8_t FlightMath_IsRotationMatrix(const float m[3][3])
{
  float det, e = 0.0f;
  uint8_t i, j, k;
  if (m == 0) return 0U;
  /* 计算 MᵀM 与单位阵的误差，再用行列式确认是右手旋转而非镜像。 */
  for (i = 0U; i < 3U; i++)
    for (j = 0U; j < 3U; j++)
    {
      float dot = 0.0f;
      for (k = 0U; k < 3U; k++)
        dot += m[k][i] * m[k][j];
      e += fabsf(dot - ((i == j) ? 1.0f : 0.0f));
    }
  det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  return (e < 1.0e-3f && fabsf(det - 1.0f) < 1.0e-3f) ? 1U : 0U;
}
