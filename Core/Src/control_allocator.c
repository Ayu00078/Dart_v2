#include "control_allocator.h"
#include "flight_math.h"
#include <math.h>

#define ALLOC_COMBINATIONS 81U
#define ALLOC_FREE 0U
#define ALLOC_LOW 1U
#define ALLOC_HIGH 2U

/*
 * 对四个舵面分别枚举“自由/下限/上限”三种状态，共 3^4 个组合。
 * 这是有界最小二乘分配，不代表 servo_e 已经由真实气动试验辨识。
 */

static uint8_t CholeskySolve(float a[4][4],float b[4],uint8_t n,float x[4])
{
  float l[4][4]={{0}}; uint8_t i,j,k;
  for(i=0U;i<n;i++) for(j=0U;j<=i;j++)
  {
    float sum=a[i][j];
    for(k=0U;k<j;k++) sum-=l[i][k]*l[j][k];
    if(i==j) { if(sum<1.0e-9f || !FlightMath_IsFinite(sum)) return 0U; l[i][j]=sqrtf(sum); }
    else l[i][j]=sum/l[j][j];
  }
  for(i=0U;i<n;i++) { float s=b[i]; for(k=0U;k<i;k++) s-=l[i][k]*x[k]; x[i]=s/l[i][i]; }
  for(i=n;i>0U;i--) { uint8_t r=(uint8_t)(i-1U); float s=x[r];
    for(k=(uint8_t)(r+1U);k<n;k++) s-=l[k][r]*x[k];
    x[r]=s/l[r][r]; }
  return 1U;
}

uint8_t ControlAllocator_Update(const FlightConfig *c,FlightVec3 req,float dt,
                                const float prev[4],float elapsed,
                                AllocationResult *out)
{
  float lo[4],hi[4],best[4]={0},best_cost=3.4028234e+38f;
  float r[3]={req.x,req.y,req.z}; uint32_t code;
  uint8_t i,j,k,found=0U;
  if(!c||!prev||!out||dt<=0.0f||elapsed<0.0f||
     !FlightMath_IsFinite(req.x)||!FlightMath_IsFinite(req.y)||!FlightMath_IsFinite(req.z)) return 0U;
  for(i=0U;i<4U;i++)
  {
    float move=c->fin_rate_max_rps[i]*elapsed;
    lo[i]=fmaxf(c->fin_min_rad[i],prev[i]-move);
    hi[i]=fminf(c->fin_max_rad[i],prev[i]+move);
    if(lo[i]>hi[i]) return 0U;
  }
  for(code=0U;code<ALLOC_COMBINATIONS;code++)
  {
    /* 固定触及边界的舵面后，对剩余自由变量求解加权最小二乘。 */
    uint8_t mode[4],free_index[4],nf=0U; uint32_t q=code;
    float fixed[4]={0}, x[4]={0}, a[4][4]={{0}},b[4]={0},cost=0.0f;
    uint8_t valid=1U;
    for(i=0U;i<4U;i++) { mode[i]=(uint8_t)(q%3U); q/=3U;
      if(mode[i]==ALLOC_LOW) fixed[i]=lo[i];
      else if(mode[i]==ALLOC_HIGH) fixed[i]=hi[i];
      else free_index[nf++]=i; }
    for(i=0U;i<nf;i++)
    {
      uint8_t ii=free_index[i];
      for(j=0U;j<nf;j++)
      {
        uint8_t jj=free_index[j];
        for(k=0U;k<3U;k++) a[i][j]+=c->servo_e[k][ii]*c->servo_e[k][jj]/
                                                     (c->axis_accel_scale[k]*c->axis_accel_scale[k]);
        if(i==j)
        {
          float usable=c->fin_max_rad[ii]-c->fin_min_rad[ii];
          a[i][j]+=c->allocator_lambda/(usable*usable);
        }
      }
      for(k=0U;k<3U;k++)
      {
        float remain=r[k]; uint8_t z;
        for(z=0U;z<4U;z++) if(mode[z]!=ALLOC_FREE) remain-=c->servo_e[k][z]*fixed[z];
        b[i]+=c->servo_e[k][ii]*remain/(c->axis_accel_scale[k]*c->axis_accel_scale[k]);
      }
    }
    if(nf && !CholeskySolve(a,b,nf,x)) continue;
    for(i=0U;i<4U;i++)
    {
      float u=(mode[i]==ALLOC_FREE)?x[0]:fixed[i];
      if(mode[i]==ALLOC_FREE)
      {
        uint8_t n; for(n=0U;n<nf;n++) if(free_index[n]==i) u=x[n];
        if(u<lo[i]-1.0e-5f||u>hi[i]+1.0e-5f) valid=0U;
      }
      fixed[i]=u;
    }
    if(!valid) continue;
    for(k=0U;k<3U;k++)
    {
      float e=-r[k]; for(i=0U;i<4U;i++) e+=c->servo_e[k][i]*fixed[i];
      cost+=(e/c->axis_accel_scale[k])*(e/c->axis_accel_scale[k]);
    }
    for(i=0U;i<4U;i++)
    {
      float usable=c->fin_max_rad[i]-c->fin_min_rad[i];
      cost+=c->allocator_lambda*(fixed[i]/usable)*(fixed[i]/usable);
    }
    if(cost<best_cost) { best_cost=cost; for(i=0U;i<4U;i++) best[i]=fixed[i]; found=1U; }
  }
  if(!found) return 0U;
  for(i=0U;i<4U;i++) out->fin_rad[i]=best[i];
  out->achieved.x=out->achieved.y=out->achieved.z=0.0f;
  for(i=0U;i<4U;i++)
  { out->achieved.x+=c->servo_e[0][i]*best[i]; out->achieved.y+=c->servo_e[1][i]*best[i]; out->achieved.z+=c->servo_e[2][i]*best[i]; }
  out->residual.x=out->achieved.x-req.x; out->residual.y=out->achieved.y-req.y; out->residual.z=out->achieved.z-req.z;
  out->flags=0UL;
  for(i=0U;i<4U;i++) if(best[i]<=lo[i]+1.0e-5f||best[i]>=hi[i]-1.0e-5f) out->flags|=1UL;
  return 1U;
}
