#ifndef BIT_OPEN_CONTROL_H
#define BIT_OPEN_CONTROL_H
#include "flight_types.h"
#include "flight_config.h"
typedef enum { BIT_OPEN_PHASE_GUARD=0, BIT_OPEN_PHASE_STAGE1, BIT_OPEN_PHASE_STAGE2, BIT_OPEN_PHASE_FINISHED } BitOpenPhase;
typedef struct
{
  float measured_deg[3];
  float target_deg[3];
  float error_deg[3];
  float output[3];
  float kp[3];
} BitOpenControlLog;
typedef struct
{
  BitOpenPhase phase;
  uint8_t initialized;
  uint8_t target_captured;
  uint8_t snapshot_valid;
  uint32_t last_sequence;
  uint32_t last_snapshot_ms;
  float initial_horizontal_deg;
  float initial_vertical_deg;
  float initial_roll_deg;
  float target_roll_deg;
  float fin_deg[4];
} BitOpenControl;
uint8_t BitOpenControl_Init(BitOpenControl *control);
void BitOpenControl_Reset(BitOpenControl *control);
void BitOpenControl_ObservePrelaunch(BitOpenControl *control,const IMU_Sample *sample);
uint8_t BitOpenControl_Update(BitOpenControl *control,const IMU_Sample *sample,const FlightConfig *config,uint32_t elapsed_ms,uint8_t weightless,float fin_rad[4]);
uint8_t BitOpenControl_RollbackReady(const BitOpenControl *control);
void BitOpenControl_GetLogData(const BitOpenControl *control,BitOpenControlLog *data);
#endif
