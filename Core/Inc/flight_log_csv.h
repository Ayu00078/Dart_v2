#ifndef FLIGHT_LOG_CSV_H
#define FLIGHT_LOG_CSV_H

#include "flight_log.h"

#define FLIGHT_LOG_CSV_HEADER \
  "i,t_ms,F,R10,P10,Y10,Rref10,Pref10,Yref10,p1_us,p2_us,p3_us,p4_us,gx10,gy10,gz10,ux10,uy10,uz10,mx10,my10,mz10\r\n"

uint8_t FlightLogCsv_FormatRow(const FlightLogRecord *record, uint16_t index,
                               uint32_t launch_time_us, char *output,
                               uint16_t capacity, uint16_t *length);

#endif
