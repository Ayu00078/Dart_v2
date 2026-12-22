#ifndef FLIGHT_LOG_CSV_H
#define FLIGHT_LOG_CSV_H

#include "flight_log.h"

#define FLIGHT_LOG_CSV_HEADER                                                                           \
  "i,t_ms,time_us,imu_seq,dt_us,F_flags,error,roll10,vertical10,horizontal10,"                          \
  "rollref10,verticalref10,horizontalref10,rollerr10,verticalerr10,horizontalerr10,"                    \
  "rollout10,verticalout10,horizontalout10,gx10,gy10,gz10,ax_mg,ay_mg,az_mg,"                           \
  "fin_RU_10,fin_LU_10,fin_LD_10,fin_RD_10,p_RU_us,p_LU_us,p_LD_us,p_RD_us,"                            \
  "kp_roll100,kp_vertical100,kp_horizontal100,phase\r\n"

/* 将内部定点记录格式化为一行 CSV；空间不足时返回失败，不截断输出。 */
uint8_t FlightLogCsv_FormatRow(const FlightLogRecord *record, uint16_t index, uint32_t launch_time_us,
                               char *output, uint16_t capacity, uint16_t *length);

#endif
