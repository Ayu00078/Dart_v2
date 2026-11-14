#ifndef CONTROL_ALLOCATOR_H
#define CONTROL_ALLOCATOR_H
#include "flight_config.h"

typedef struct
{
  /* 分配结果中的 residual 是模型实现值减请求值，不是实机测量误差。 */
  float fin_rad[4];
  FlightVec3 achieved;
  FlightVec3 residual;
  uint32_t flags;
} AllocationResult;

uint8_t ControlAllocator_Update(const FlightConfig *config,
                                FlightVec3 requested, float dt_s,
                                const float previous_fin_rad[4],
                                float since_previous_commit_s,
                                AllocationResult *out);

#endif
