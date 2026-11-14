#include "flight_math.h"
#include <math.h>

#define FLIGHT_PI 3.14159265358979323846f
#define FLIGHT_EPSILON 1.0e-6f

/* 本文件只提供小型向量/四元数运算；不包含导航、传感器或执行器语义。 */

uint8_t FlightMath_IsFinite(float value)
{
  return (value == value && value <= 3.4028234e+38f &&
          value >= -3.4028234e+38f) ? 1U : 0U;
}

float FlightMath_Clamp(float value, float low, float high)
{
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

float FlightMath_VecNorm(FlightVec3 v)
{
  return sqrtf(v.x*v.x + v.y*v.y + v.z*v.z);
}

FlightVec3 FlightMath_VecAdd(FlightVec3 a, FlightVec3 b)
{
  FlightVec3 r = {a.x+b.x, a.y+b.y, a.z+b.z}; return r;
}

FlightVec3 FlightMath_VecScale(FlightVec3 v, float s)
{
  FlightVec3 r = {v.x*s, v.y*s, v.z*s}; return r;
}

FlightVec3 FlightMath_VecCross(FlightVec3 a, FlightVec3 b)
{
  FlightVec3 r = {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
  return r;
}

FlightQuat FlightMath_QuatMultiply(FlightQuat a, FlightQuat b)
{
  FlightQuat q;
  q.w=a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z;
  q.x=a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y;
  q.y=a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x;
  q.z=a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w;
  return q;
}

FlightQuat FlightMath_QuatConjugate(FlightQuat q)
{
  FlightQuat r = {q.w,-q.x,-q.y,-q.z}; return r;
}

uint8_t FlightMath_QuatNormalize(FlightQuat *q)
{
  float n;
  if (q == 0 || !FlightMath_IsFinite(q->w) || !FlightMath_IsFinite(q->x) ||
      !FlightMath_IsFinite(q->y) || !FlightMath_IsFinite(q->z)) return 0U;
  n=sqrtf(q->w*q->w+q->x*q->x+q->y*q->y+q->z*q->z);
  if (!FlightMath_IsFinite(n) || n < FLIGHT_EPSILON) return 0U;
  q->w/=n; q->x/=n; q->y/=n; q->z/=n; return 1U;
}

FlightQuat FlightMath_QuatExp(FlightVec3 v)
{
  float a=FlightMath_VecNorm(v), h, k;
  FlightQuat q;
  h=0.5f*a;
  if (a < 1.0e-4f) k=0.5f-(a*a)/48.0f;
  else k=sinf(h)/a;
  q.w=cosf(h); q.x=k*v.x; q.y=k*v.y; q.z=k*v.z;
  return q;
}

uint8_t FlightMath_QuatLog(FlightQuat q, FlightVec3 *v, FlightVec3 axis)
{
  float n, a, scale;
  if (v == 0 || !FlightMath_QuatNormalize(&q)) return 0U;
  if (q.w < 0.0f) { q.w=-q.w; q.x=-q.x; q.y=-q.y; q.z=-q.z; }
  n=sqrtf(q.x*q.x+q.y*q.y+q.z*q.z);
  if (n < FLIGHT_EPSILON)
  {
    v->x=2.0f*q.x; v->y=2.0f*q.y; v->z=2.0f*q.z; return 1U;
  }
  a=2.0f*atan2f(n, FlightMath_Clamp(q.w,-1.0f,1.0f));
  if (fabsf(q.w) < 1.0e-6f &&
      (q.x*axis.x+q.y*axis.y+q.z*axis.z) < 0.0f) a=-a;
  scale=a/n; v->x=q.x*scale; v->y=q.y*scale; v->z=q.z*scale;
  return 1U;
}

FlightVec3 FlightMath_QuatRotate(FlightQuat q, FlightVec3 v)
{
  FlightQuat p={0.0f,v.x,v.y,v.z};
  FlightQuat r=FlightMath_QuatMultiply(FlightMath_QuatMultiply(q,p),
                                       FlightMath_QuatConjugate(q));
  FlightVec3 out={r.x,r.y,r.z}; return out;
}

FlightQuat FlightMath_QuatZYX(float yaw, float pitch, float roll)
{
  /* 按 Z(偏航)-Y(俯仰)-X(滚转)顺序构造欧拉角四元数。 */
  float cr=cosf(roll*0.5f), sr=sinf(roll*0.5f);
  float cp=cosf(pitch*0.5f), sp=sinf(pitch*0.5f);
  float cy=cosf(yaw*0.5f), sy=sinf(yaw*0.5f);
  FlightQuat q={cy*cp*cr+sy*sp*sr, cy*cp*sr-sy*sp*cr,
                cy*sp*cr+sy*cp*sr, sy*cp*cr-cy*sp*sr};
  return q;
}

uint8_t FlightMath_IsRotationMatrix(const float m[3][3])
{
  float det, e=0.0f; uint8_t i,j,k;
  if (m == 0) return 0U;
  for (i=0U;i<3U;i++) for (j=0U;j<3U;j++)
  {
    float dot=0.0f;
    for (k=0U;k<3U;k++) dot+=m[k][i]*m[k][j];
    e+=fabsf(dot-((i==j)?1.0f:0.0f));
  }
  det=m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1])-
      m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0])+
      m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0]);
  return (e<1.0e-3f && fabsf(det-1.0f)<1.0e-3f)?1U:0U;
}
