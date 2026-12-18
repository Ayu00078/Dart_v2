#ifndef FLIGHT_LOG_CSV_H
#define FLIGHT_LOG_CSV_H

#include "flight_log.h"

#define FLIGHT_LOG_CSV_HEADER \
  "i,t_ms,time_us,imu_seq,dt_us,F_flags,error,roll10,vertical10,horizontal10,rollref10,verticalref10,horizontalref10,rollerr10,verticalerr10,horizontalerr10,rollout10,verticalout10,horizontalout10,gx10,gy10,gz10,ax_mg,ay_mg,az_mg,fin1_10,fin2_10,fin3_10,fin4_10,p1_us,p2_us,p3_us,p4_us,kp_roll100,kp_vertical100,kp_horizontal100,phase\r\n"

uint8_t FlightLogCsv_FormatRow(const FlightLogRecord *record, uint16_t index,
                               uint32_t launch_time_us, char *output,
                               uint16_t capacity, uint16_t *length);

#endif
